// The rest of the firmware, as far as the move planner looks at it. The planner itself is not in here.
#pragma once
#include "RepRapFirmware.h"
#include "MoveTiming.h"
#include "MovementError.h"
#include "DDARing.h"
#include "DDA.h"
enum class KinematicsType : uint8_t { cartesian, coreXY, coreXZ, linearDelta, scara, coreXYU, hangprinter, polar, coreXYUV, fiveBarScara, rotaryDelta, markForged, none };
struct DriverId { uint8_t localDriver = 0; bool IsRemote() const { return false; } bool IsLocal() const { return true; } };
struct AxisDriversConfig { size_t numDrivers = 1; DriverId driverNumbers[MaxDriversPerAxis]; };
struct AxisShaper { uint32_t time = 0; uint32_t GetShapingTime() const { return time; } };
struct MovementFlags { uint32_t checkEndstops = 0, noShaping = 0, nonPrintingMove = 0; void Clear() {} MovementFlags AddIsExtruder() const { return *this; } };
struct Matrix { float m[MaxAxes][MaxAxes]; float &operator()(size_t r, size_t c) { return m[r][c]; } float operator()(size_t r, size_t c) const { return m[r][c]; } void Fill(float f) { for (auto &r : m) for (float &x : r) x = f; } };
class Kinematics {
public:
	virtual ~Kinematics() {}
	virtual void LimitSpeedAndAcceleration(DDA& dda, const float *normalisedDirectionVector, size_t numVisibleAxes, bool continuousRotationShortcut) const noexcept;
	KinematicsType GetKinematicsType() const { return type; }
	KinematicsType GetLegacyType() const { return type; }
	float GetTiltCorrection(size_t) const { return 0.0; }
	bool IsContinuousRotationAxis(size_t) const { return false; }
	Bitmap GetControllingDrives(size_t, bool) const { return Bitmap(); }
	KinematicsType type = KinematicsType::cartesian;
};
class CoreKinematics : public Kinematics {
public:
	CoreKinematics(KinematicsType k);
	void LimitSpeedAndAcceleration(DDA& dda, const float *normalisedDirectionVector, size_t numVisibleAxes, bool continuousRotationShortcut) const noexcept override;
	bool HasSharedMotor(size_t axis) const { return sharedMotors.IsBitSet(axis); }
	void findShared();
	Matrix inverseMatrix; Bitmap sharedMotors;
};
class Move {
public:
	float maxFeedrates[MaxAxesPlusExtruders], accelerations[MaxAxesPlusExtruders], reduced[MaxAxesPlusExtruders], jerks[MaxAxesPlusExtruders];
	float printingInstantDvs[MaxAxesPlusExtruders], maxInstantDvs[MaxAxesPlusExtruders], pressureAdvance[MaxAxesPlusExtruders];
	float minimumMovementSpeed = ConvertSpeedFromMmPerSec(0.5);
	unsigned int jerkPolicy = 0;
	bool scurve = false;
	Kinematics *kinematics;
	AxisDriversConfig drivers; AxisShaper shaper;
	const float *Accelerations(bool r) const { return r ? reduced : accelerations; }
	float NormalAcceleration(size_t d) const { return accelerations[d]; }
	const float *MaxFeedrates() const { return maxFeedrates; }
	float MaxFeedrate(size_t d) const { return maxFeedrates[d]; }
	const float *Jerks() const { return jerks; }
	float GetMaxInstantDv(size_t d) const { return maxInstantDvs[d]; }
	float GetPrintingInstantDv(size_t d) const { return printingInstantDvs[d]; }
	float MinMovementSpeed() const { return minimumMovementSpeed; }
	unsigned int GetJerkPolicy() const { return jerkPolicy; }
	bool IsUsingSCurve() const { return scurve; }
	float GetPressureAdvanceClocksForLogicalDrive(size_t d) const { return pressureAdvance[d]; }
	float GetPressureAdvanceK0ClocksForLogicalDrive(size_t d) const { return pressureAdvance[d]; }
	const Kinematics &GetKinematics() const { return *kinematics; }
	bool IsAxisRotational(size_t) const { return false; }
	AxesBitmap GetLinearAxes() const { return AxesBitmap::MakeLowestNBits(3); }
	AxesBitmap GetRotationalAxes() const { return AxesBitmap(); }
	float DriveStepsPerMm(size_t) const { return 80.0; }
	MovementError CartesianToMotorSteps(const float p[], int32_t e[], bool) const { for (size_t i = 0; i < 3; ++i) e[i] = lrintf(p[i] * 80.0f); return MovementError::ok; }
	MovementError MotorMovementToSteps(size_t, float, int32_t &) const { return MovementError::ok; }
	void MotorStepsToCartesian(const int32_t *, size_t, size_t, float *) const {}
	void InverseAxisAndBedTransform(float *, const Tool *) const {}
	void MoveUpdated() {}
	const AxisShaper &GetAxisShaper() const { return shaper; }
	const AxisDriversConfig &GetAxisDriversConfig(size_t) const { return drivers; }
	DriverId GetExtruderDriver(size_t) const { return DriverId(); }
	int32_t ApplyBacklashCompensation(size_t, int32_t d) const { return d; }
	void EnableDrivers(size_t, bool) {}
	template <typename... A> void AddLinearSegments(A...) {}
	bool CheckEndstops(bool) { return false; }
	bool AreDrivesStopped(Bitmap) const { return true; }
	void CancelStepping() {} void WakeLaserTask() {} void AddPrepareHiccup() {}
};
enum class MachineType : uint8_t { fff, laser, cnc };
class GCodes { public:
	size_t GetTotalAxes() const { return 3; } size_t GetVisibleAxes() const { return 3; } size_t GetNumExtruders() const { return 1; }
	MachineType GetMachineType() const { return MachineType::fff; }
	bool LockAllMovementSystemsAndWaitForStandstill(GCodeBuffer &) { return true; }
	bool ReportMovementError(MovementError) { return true; }
};
class Tool { public:
	static AxesBitmap GetXAxes(const Tool *) { return AxesBitmap(1); } static AxesBitmap GetYAxes(const Tool *) { return AxesBitmap(2); }
	static bool ExtruderMovementAllowed(const Tool *, bool, unsigned int) { return true; }
	void SetFansPwm(float) {} float GetFeedForward() const { return 0; } void ApplyFeedForward(float) const {} void StopFeedForward() const {}
};
class Platform { public: void MessageF(MessageType, const char *, ...) {} void Message(MessageType, const char *) {} void SetLaserPwm(uint16_t) {} void ExtrudeOn() {} void ExtrudeOff() {} static bool EnableDrive(size_t) { return true; } };
class PortControl { public: bool UpdatePorts() { return false; } bool IsConfigured() const { return false; } uint32_t GetAdvanceClocks() const { return 0; } bool UpdatePorts(int) { return false; } };
class RepRap { public: Move move; GCodes gcodes; Platform platform; PortControl port;
	Move &GetMove() { return move; } GCodes &GetGCodes() { return gcodes; } Platform &GetPlatform() { return platform; } PortControl &GetPortControl() { return port; }
	Bitmap GetDebugFlags(Module) const { return Bitmap(); } void MoveUpdated() {} void StateUpdated() {} bool Debug(int) const { return false; } };
extern RepRap reprap;
