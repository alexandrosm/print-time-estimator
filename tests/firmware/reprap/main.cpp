// Runs simple G-code through RepRapFirmware's own planner and move queue on a clock of its own, adding moves as fast
// as the queue takes them. Reads positions in mm, F in mm/min, and the limits that config.g sets.

#include "Move.h"
#include "arcs.inc"

uint32_t virtualClock = 0;
RepRap reprap;
static DDARing ring;
static double seconds = 0;
static unsigned long moves = 0;

// How far each motor goes, from CoreKinematics.cpp, and which axes share theirs.
CoreKinematics::CoreKinematics(KinematicsType k) {
	type = k;
#include "matrix.inc"
	findShared();
}
void CoreKinematics::findShared() {
	sharedMotors = Bitmap();
	for (size_t i = 0; i < MaxAxes; ++i) for (size_t j = 0; j < MaxAxes; ++j) {
		if (i != j && (inverseMatrix(i, j) != 0 || inverseMatrix(j, i) != 0)) sharedMotors.SetBit(i);
	}
}

// DDA::Prepare calls this once a move's speeds are final. A gap before a move is time lost, except at a full stop.
static bool running = false;
static uint32_t lastEnd = 0;
void moveIsFinal(uint32_t start, uint32_t clocks) {
	if (running) seconds += double(int32_t(start - lastEnd)) / StepClockRate;
	running = true;
	lastEnd = start + clocks;
	seconds += double(clocks) / StepClockRate;
	++moves;
}

// One turn of Move::MoveLoop. Returns whether it took the move.
static uint32_t whenLastAdded = 0;
static uint32_t milliseconds() { return virtualClock / (StepClockRate / 1000); }
static bool turn(const RawMove *next) {
	const bool canAdd = ring.CanAddMove(), taken = canAdd && next;
	if (taken && ring.AddStandardMove(*next, true) == MovementError::ok) whenLastAdded = milliseconds();
	const uint32_t shaping = reprap.move.shaper.time / 2 + MoveTiming::AbsoluteMinimumPreparedTime;
	const bool shouldStart = milliseconds() - whenLastAdded >= ring.GetGracePeriod();
	const uint32_t delay = ring.Spin(std::max(shaping, MoveTiming::UsualMinimumPreparedTime), SimulationMode::off, !canAdd, shouldStart);
	if (!taken) virtualClock += delay ? delay * (StepClockRate / 1000) : 75;
	return taken;
}

static void stop() {
	ring.SetWaitingToEmpty();
	while (!ring.IsIdle()) turn(nullptr);
	ring.SetWaitingToEmpty();	// once it is empty, this ends the wait
	running = false;
}

struct Words {
	float value[26] = {};
	bool has[26] = {};
	explicit Words(const char *s) {
		while (*s) {
			const char c = toupper(*s++);
			if (c < 'A' || c > 'Z') continue;
			char *end;
			value[c - 'A'] = strtof(s, &end);
			has[c - 'A'] = true;
			s = end;
		}
	}
	float operator[](char c) const { return value[c - 'A']; }
	bool operator()(char c) const { return has[c - 'A']; }
};

int main(int, char **argv) {
	constexpr size_t extruder = MaxAxesPlusExtruders - 1;
	const auto drive = [](char c) -> size_t { return c == 'E' ? extruder : c - 'X'; };
	Move &m = reprap.move;
	for (size_t d = 0; d < MaxAxesPlusExtruders; ++d) {
		const bool z = d == 2, e = d == extruder;
		m.maxFeedrates[d] = ConvertSpeedFromMmPerSec(z ? 20 : 100);
		m.accelerations[d] = m.reduced[d] = ConvertAcceleration(z ? 200 : e ? 500 : 1000);
		m.printingInstantDvs[d] = m.maxInstantDvs[d] = ConvertSpeedFromMmPerSec(z ? 10 : e ? 5 : 15);
		m.pressureAdvance[d] = 0;
	}
	m.kinematics = new CoreKinematics(KinematicsType::cartesian);
	unsigned int length = 40;
	RawMove move;
	memset(&move, 0, sizeof move);
	float print = ConvertAcceleration(50000), travel = print, feed = 3000, speedFactor = 1, flowFactor = 1, at[3] = {}, eAt = 0;
	float segmentsPerSecond = 0, minSegmentLength = 0;
	bool relative = false, relativeE = false, started = false;
	const auto start = [&] {
		if (started) return;
		started = true;
#if RRF37
		ring.Init(length);
#else
		ring.Init1(length);
		ring.Init2();
#endif
		for (size_t i = 0; i < 3; ++i) ring.SetStartCoordinate(i, 0);
	};

	// From GCodes::RetractFilament and the two states it goes into. These moves have the defaults of a RawMove.
	struct { float length = 2, extra = 0, speed = 1000, returnSpeed = 1000, hop = 0; } retraction;
	float hopped = 0;
	bool retracted = false;
	const auto simple = [&](float z, float e, float mmPerSec) {
		RawMove raw;
		memset(&raw, 0, sizeof raw);
		for (size_t i = 0; i < 3; ++i) raw.coords[i] = at[i];
		at[2] = raw.coords[2] += z;
		raw.coords[extruder] = e;
		raw.feedRate = ConvertSpeedFromMmPerSec(mmPerSec);
		raw.maxPrintingAcceleration = print;
		raw.maxTravelAcceleration = travel;
		raw.linearAxesMentioned = z != 0;
		while (!turn(&raw)) {}
	};
	const auto retract = [&](bool back) {
		if (retracted == back) return;
		start();
		retracted = back;
		if (back) simple(0, -retraction.length, retraction.speed / 60);
		const float z = back ? retraction.hop : -hopped;
		if (z != 0) simple(z, 0, 10000);
		hopped = back ? z : 0;
		if (!back) simple(0, retraction.length + retraction.extra, retraction.returnSpeed / 60);
	};

	FILE *in = fopen(argv[1], "r");
	char line[512];
	while (fgets(line, sizeof line, in)) {
		if (strstr(line, "6HC") || strstr(line, "6XD")) length = 60;
		line[strcspn(line, ";\r\n")] = 0;
		char letter;
		int code, n = 0;
		if (sscanf(line, " %c%d%n", &letter, &code, &n) < 2) continue;
		const Words w(line + n);
		const auto each = [&](auto set) { for (char c : {'X', 'Y', 'Z', 'E'}) if (w(c)) set(drive(c), w[c]); };
		if (letter == 'M') switch (code) {
			case 82: relativeE = false; break;
			case 83: relativeE = true; break;
			case 201: each([&](size_t d, float v) { m.accelerations[d] = m.reduced[d] = ConvertAcceleration(v); }); break;
			case 203: each([&](size_t d, float v) { m.maxFeedrates[d] = ConvertSpeedFromMmPerSec(v / 60); }); break;
			case 204:
				if (w('S')) print = travel = ConvertAcceleration(w['S']);
				if (w('P')) print = ConvertAcceleration(w['P']);
				if (w('T')) travel = ConvertAcceleration(w['T']);
				break;
			case 205:
				each([&](size_t d, float v) { m.printingInstantDvs[d] = std::min(ConvertSpeedFromMmPerSec(v), m.maxInstantDvs[d]); });
				break;
			case 207:
				if (w('S')) retraction.length = w['S'];
				if (w('R')) retraction.extra = w['R'];
				if (w('F')) retraction.returnSpeed = retraction.speed = w['F'];
				if (w('T')) retraction.returnSpeed = w['T'];
				if (w('Z')) retraction.hop = w['Z'];
				break;
			case 220: speedFactor = w['S'] / 100; break;
			case 221: flowFactor = w['S'] / 100; break;
			case 400: if (started) stop(); break;
			case 566:
				each([&](size_t d, float v) { m.printingInstantDvs[d] = m.maxInstantDvs[d] = ConvertSpeedFromMmPerSec(v / 60); });
				if (w('P')) m.jerkPolicy = (unsigned)w['P'];
				break;
			case 572:
				if (started) stop();
				m.pressureAdvance[extruder] = w['S'] * StepClockRate;
				break;
			case 593: m.shaper.time = lrintf(StepClockRate / (w['F'] * sqrtf(1 - w['S'] * w['S']))); break;	// for ZVD
			case 595: length = std::max(length, (unsigned)w['P']); break;
			case 665: case 669: {
				const KinematicsType kind = code == 665 ? KinematicsType::linearDelta : KinematicsType(int(w['K']));
				if (kind == KinematicsType::linearDelta) {
					m.kinematics = new Kinematics;
					m.kinematics->type = kind;
				} else m.kinematics = new CoreKinematics(kind);
				segmentsPerSecond = code == 669 && w('S') ? w['S'] : kind == KinematicsType::linearDelta ? 100 : 0;
				minSegmentLength = code == 669 && w('T') ? w['T'] : 0.2;
				if (code == 669 && w('X')) {	// a matrix of its own, as X1:1:0
					auto *core = static_cast<CoreKinematics *>(m.kinematics);
					for (size_t axis = 0; axis < 3; ++axis) {
						const char *from = strchr(line + n, 'X' + axis);
						for (size_t motor = 0; from && motor < 3; ++motor) {
							core->inverseMatrix(axis, motor) = strtof(from + 1, nullptr);
							from = strchr(from + 1, ':');
						}
					}
					core->findShared();
				}
				break;
			}
		} else if (letter == 'G') switch (code) {
			case 10: retract(true); break;
			case 11: retract(false); break;
			case 90: relative = false; break;
			case 91: relative = true; break;
			case 92: if (w('E')) eAt = w['E']; break;
			case 0: case 1: case 2: case 3: {
				start();
				const bool moved = w('X') || w('Y') || w('Z');
				float from[3];
				memcpy(from, at, sizeof at);
				for (size_t i = 0; i < 3; ++i) {
					const char c = 'X' + i;
					if (w(c)) at[i] = relative ? at[i] + w[c] : w[c] + (c == 'Z' ? hopped : 0);
				}
				if (w('F')) feed = w['F'];
				float e = 0;
				if (w('E')) {
					e = relativeE ? w['E'] : w['E'] - eAt;
					eAt = w['E'];
				}
				move.feedRate = ConvertSpeedFromMmPerSec(feed / 60) * (moved ? speedFactor : 1);
				move.maxPrintingAcceleration = print;
				move.maxTravelAcceleration = travel;
				move.linearAxesMentioned = moved;
				move.isCoordinated = move.canPauseAfter = move.usingStandardFeedrate = true;
				move.usePressureAdvance = e > 0 && (code > 1 || w('X') || w('Y'));
				// From GCodes::DoStraightMove, DoArcMove and ReadMove
				unsigned int segments = 1;
				const float speed = move.feedRate * StepClockRate;
				const float centre[2] = {from[0] + w['I'], from[1] + w['J']}, radius = fastSqrtf(fsquare(w['I']) + fsquare(w['J']));
				float angle = atan2f(-w['J'], -w['I']), step = 0;
				if (code > 1) {
					const float last = atan2f(at[1] - centre[1], at[0] - centre[0]);
					float total = code == 2 ? angle - last : last - angle;
					if (total < 0 || (at[0] == from[0] && at[1] == from[1])) total += float(2 * M_PI);
					const float wanted = min<float>(fastSqrtf(8 * radius * MaxArcDeviation), speed * (1.0 / MaxArcSegmentsPerSec));
					const float length = std::clamp<float>(wanted, MinArcSegmentLength, MaxArcSegmentLength);
					segments = std::max((unsigned int)((radius * total) / length + 0.8), 1u);
					step = (code == 2 ? -total : total) / segments;
				} else if (moved && segmentsPerSecond > 0 && minSegmentLength > 0) {
					const float moveLength = fastSqrtf(fsquare(at[0] - from[0]) + fsquare(at[1] - from[1]));
					const float moveTime = moveLength / speed;
					segments = max<long>(1, lrintf(min<float>(moveLength * (1.0f / minSegmentLength), moveTime * segmentsPerSecond)));
				}
				move.coords[extruder] = e * (moved ? flowFactor : 1) / segments;
				for (unsigned int left = segments; left; --left) {
					for (size_t i = 0; i < 3; ++i) move.coords[i] = left == 1 ? at[i] : (from[i] += (at[i] - from[i]) / left);
					if (code > 1 && left > 1) {
						angle += step;
						move.coords[0] = centre[0] + radius * cosf(angle);
						move.coords[1] = centre[1] + radius * sinf(angle);
					}
					while (!turn(&move)) {}
				}
				break;
			}
		}
	}
	if (started) stop();
	printf("{\"seconds\": %.9f, \"moves\": %lu}\n", seconds, moves);
}
