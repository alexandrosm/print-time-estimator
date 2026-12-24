// The types and helpers that RepRapFirmware's move planner needs around it to run on a computer.
#pragma once
#include <algorithm>
#include <cctype>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <new>
#define _ecv_array
#define _ecv_null
#define _ecv_from
#define _ecv_not_null(x) (x)
#define pre(...)
#define post(...)
#define THROWS(...)
#define SPEED_CRITICAL
#define INHERIT_OBJECT_MODEL
#define DECLARE_OBJECT_MODEL
#define DEFINE_GET_OBJECT_MODEL_TABLE(...)
#define SUPPORT_OBJECT_MODEL 0
#define SUPPORT_ASYNC_MOVES 0
#define SUPPORT_CAN_EXPANSION 0
#define SUPPORT_LASER 0
#define SUPPORT_IOBITS 0
#define SUPPORT_SCANNING_PROBES 0
#define SUPPORT_NONLINEAR_EXTRUSION 0
#define SUPPORT_PHASE_STEPPING 0
#define SUPPORT_REMOTE_COMMANDS 0
#define SUPPORT_LINEAR_DELTA 0
#ifndef SUPPORT_3RD_ORDER
#define SUPPORT_3RD_ORDER 0
#endif
#define HAS_VOLTAGE_MONITOR 0
#define HAS_STALL_DETECT 0
#define SAME70 1
#define function_ref_noexcept template_function
typedef double motioncalc_t;
typedef float float16_t;
typedef uint32_t FilePosition;
constexpr FilePosition noFilePosition = 0;
constexpr size_t MaxAxes = 15, MaxExtruders = 16, MaxAxesPlusExtruders = 25, MaxDriversPerAxis = 8, XYZ_AXES = 3, NumDirectDrivers = 10;
constexpr size_t X_AXIS = 0, Y_AXIS = 1, Z_AXIS = 2;
constexpr uint32_t StepClockRate = 48000000 / 64;
constexpr float MillisToSeconds = 0.001;
constexpr uint32_t DefaultGracePeriod = 10;
typedef uint8_t MovementSystemNumber;
template <typename A> inline A min(A a, A b) { return a < b ? a : b; }
template <typename A> inline A max(A a, A b) { return a > b ? a : b; }
template <typename A> inline A constrain(A v, A lo, A hi) { return v < lo ? lo : v > hi ? hi : v; }
inline float fsquare(float x) { return x * x; }
inline motioncalc_t msquare(motioncalc_t x) { return x * x; }
inline float fastSqrtf(float x) { return sqrtf(x); }
template <size_t N> struct BitsOf { uint32_t v = 0; };
class Bitmap {
public:
	uint32_t v;
	constexpr Bitmap(uint32_t p = 0) : v(p) {}
	static constexpr Bitmap MakeLowestNBits(size_t n) { return Bitmap((1u << n) - 1); }
	bool IsBitSet(size_t n) const { return (v >> n) & 1; }
	void SetBit(size_t n) { v |= 1u << n; }
	void ClearBit(size_t n) { v &= ~(1u << n); }
	void Clear() { v = 0; }
	bool IsNonEmpty() const { return v != 0; }
	size_t LowestSetBit() const { return __builtin_ctz(v); }
	Bitmap operator~() const { return Bitmap(~v); }
	void operator&=(Bitmap o) { v &= o.v; }
	void operator|=(Bitmap o) { v |= o.v; }
	template <typename F> void Iterate(F f) const { unsigned c = 0; for (unsigned i = 0; i < 32; ++i) if ((v >> i) & 1) f(i, c++); }
};
typedef Bitmap AxesBitmap; typedef Bitmap LogicalDrivesBitmap; typedef Bitmap ParameterLettersBitmap;
inline void memcpyf(float *d, const float *s, size_t n) { memmove(d, s, n * sizeof(float)); }
inline void memcpyu32(uint32_t *d, const uint32_t *s, size_t n) { memmove(d, s, n * 4); }
inline constexpr float ConvertSpeedFromMmPerSec(float s) { return s * 1.0 / (float)StepClockRate; }
inline constexpr float InverseConvertSpeedToMmPerSec(float s) { return s * StepClockRate; }
inline constexpr float ConvertAcceleration(float a) { return a * (1.0 / ((float)StepClockRate * (float)StepClockRate)); }
inline constexpr float InverseConvertAcceleration(float a) { return a * ((float)StepClockRate * (float)StepClockRate); }
inline size_t LogicalDriveToExtruder(size_t d) { return MaxAxesPlusExtruders - 1 - d; }
inline size_t ExtruderToLogicalDrive(size_t e) { return MaxAxesPlusExtruders - 1 - e; }
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
inline void debugPrintf(const char *f, ...) { va_list a; va_start(a, f); vfprintf(stderr, f, a); va_end(a); }
enum class GCodeResult : uint8_t { ok, error, notFinished };
enum class Module : uint8_t { Move };
enum MessageType { DebugMessage };
struct StringRef { void printf(const char *, ...) const {} void catf(const char *, ...) const {} void cat(const char *) const {} };
struct GCodeBuffer { void TryGetUIValue(char, uint32_t &, bool &) {} };
class Tool; class DDA; class DDARing; class Platform; class Move;
constexpr float StepClocksToSeconds = 1.0 / StepClockRate;
#define unlikely(x) (x)
// Only for S-curves, which these tests don't switch on.
inline double dsquare(double x) { return x * x; }
inline double dcube(double x) { return x * x * x; }
inline double fastSqrtd(double x) { return sqrt(x); }
inline double fastCubeRootd(double x) { return cbrt(x); }
template <typename... A> size_t SolveQuadratic(A...) { abort(); }
template <typename... A> size_t SolveCubic(A...) { abort(); }
template <typename... A> size_t SolveQuartic(A...) { abort(); }
struct AsyncMove;
inline uint32_t millis() { return 0; }
// The clock that main.cpp sets.
extern uint32_t virtualClock;
constexpr size_t NumVisibleRestorePoints = 6;
struct RestorePoint { float moveCoords[MaxAxesPlusExtruders]; };
class StepTimer { public: static uint32_t GetMovementTimerTicks() { return virtualClock; } static uint32_t GetTimerTicks() { return virtualClock; } };
class Tasks { public: static void *AllocPermanent(size_t n) { return calloc(1, n + 64); } static void *AllocPermanent(size_t n, std::align_val_t) { return calloc(1, n + 64); } static ptrdiff_t GetNeverUsedRam() { return 1 << 30; } };
struct TaskCriticalSectionLocker { TaskCriticalSectionLocker() {} ~TaskCriticalSectionLocker() {} };
struct AtomicCriticalSectionLocker { AtomicCriticalSectionLocker() {} ~AtomicCriticalSectionLocker() {} };
constexpr int NvicPriorityStep = 0;
struct BasePriorityBooster { BasePriorityBooster(int) {} ~BasePriorityBooster() {} };
inline void IrqDisable() {} inline void IrqEnable() {}
