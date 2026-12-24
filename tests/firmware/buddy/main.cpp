// Runs G-code through Buddy's own planner, step generator and limit commands on a clock of its own, adding moves as
// fast as the queue takes them.
#include <cstdio>
#include <string>
#include "module/planner.h"
#include "feature/precise_stepping/internal.hpp"
#include "feature/input_shaper/input_shaper.hpp"
#include "feature/pressure_advance/pressure_advance.hpp"

Planner planner;
block_t Planner::block_buffer[BLOCK_BUFFER_SIZE];
volatile uint8_t Planner::block_buffer_head, Planner::block_buffer_nonbusy, Planner::block_buffer_planned, Planner::block_buffer_tail;
uint32_t Planner::delay_before_delivering;
std::atomic<bool> Planner::recalculating = false;
bool Planner::emptying_buffer, Planner::stealth_mode_;
planner_settings_t Planner::working_settings_;
user_planner_settings_t Planner::user_settings_;
const planner_settings_t &Planner::settings = working_settings_;
const user_planner_settings_t &Planner::user_settings = user_settings_;
uint32_t Planner::max_acceleration_msteps_per_s2[XYZE_N], Planner::cutoff_long;
float Planner::max_filament_acceleration_msteps_per_s2, Planner::mm_per_step[XYZE_N], Planner::mm_per_half_step[XYZE_N], Planner::mm_per_mstep[XYZE_N];
float Planner::previous_nominal_speed, Planner::max_printed_z;
#if DISABLED(CLASSIC_JERK)
float Planner::junction_deviation_mm = JUNCTION_DEVIATION_MM;
#endif
decltype(Planner::e_factor) Planner::e_factor{1.0f};
xyze_msteps_t Planner::position{0};
xyze_float_t Planner::previous_speed;
MachinePosXYZE Planner::position_float;
uint8_t Planner::g_uc_extruder_last_move[EXTRUDERS];
void Planner::manage_extruders(PhysicalToolIndex) {}
bool Planner::draining() { return false; }
xyze_pos_t current_position{};
feedRate_t feedrate_mm_s = 25;
int16_t feedrate_percentage = 100;
extern "C" {
float get_steps_per_unit_x() { return STEPS_XY; }
bool has_inverted_x() { return false; }
bool has_inverted_y() { return false; }
bool has_inverted_z() { return false; }
bool has_inverted_e() { return false; }
}

// The clock, in microseconds, and the two interrupts that run on it: one makes steps, and one prepares them, once a
// millisecond or when it is asked to.
static uint64_t now = 1000, step_at = 2000, prepare_at = 1000;
static uint16_t compare = 2000;
static bool asked = false, preparing = false;
TimerSlot TimerHandle[2];
uint32_t ticks_us() { return now; }
uint32_t ticks_ms() { return now / 1000; }
int64_t get_timestamp_us() { return now; }
uint16_t timer_compare() { return compare; }
void timer_set_compare(uint16_t v) {
  compare = v;
  step_at = now + uint16_t(v - uint16_t(now));
}
void timer_wake_moves() { asked = true; }
static void prepare() {
  if (preparing) return;
  preparing = true;
  do {
    asked = false;
    PreciseStepping::move_isr();
  } while (asked);
  preparing = false;
}
void HAL_timer_enable_interrupt(uint8_t n) { if (n == MOVE_TIMER_NUM && asked) prepare(); }
void HAL_timer_disable_interrupt(uint8_t) {}

// Phase stepping goes from one target to the next on time.
#if HAS_PHASE_STEPPING()
static uint64_t target_ends() {
  uint64_t first = UINT64_MAX;
  for (auto &a : phase_stepping::axis_states) if (a.has_current_target) first = std::min(first, a.ends);
  return first;
}
static void next_targets() {
  for (auto &a : phase_stepping::axis_states) while (a.has_current_target && a.ends <= now) {
    std::optional<phase_stepping::MoveTarget> next;
    if (a.pending_targets.isEmpty()) next = a.next_target.take();
    else { next = a.pending_targets.front(); a.pending_targets.pop_front(); }
    a.has_current_target = next.has_value();
    if (next) { a.current_target = *next; a.ends += next->duration; }
  }
}
#else
static uint64_t target_ends() { return UINT64_MAX; }
static void next_targets() {}
#endif

static void wait() {
  if (const uint64_t at = target_ends(); at <= step_at && at <= prepare_at) { now = std::max(now, at); next_targets(); }
  else if (step_at <= prepare_at) { now = std::max(now, step_at); PreciseStepping::step_isr(); }
  else { now = std::max(now, prepare_at); prepare_at = now + 1000; prepare(); }
  if (asked) prepare();
}
void idle(bool) { wait(); }

static double seconds = 0;
static unsigned long moves = 0;
static bool stopped = true;  // on purpose, or because nothing has moved yet
void Planner::synchronize() {
  delay_before_delivering = 0;
  while (processing()) ::wait();
  stopped = true;
}
void move_is_final(TimeTicks time) {
  // It can run out of moves that it may still change, even with more waiting. Then it stops and starts again.
  static double ends = 0;
  const TimeTicks delay = PreciseStepping::get_first_move_delay();
  if (PreciseStepping::total_print_time == delay) {
    const double starts = now * 1e-6 + delay.to_seconds();
    if (!stopped) seconds += starts - ends;
    ends = starts;
    stopped = false;
  }
  ends += time.to_seconds();
  seconds += time.to_seconds();
  ++moves;
}

static struct {
  std::string line;
  float value = 0;
  bool find(char c, bool number) {
    const auto at = line.find(c);
    if (at == std::string::npos) return false;
    const char *from = line.c_str() + at + 1;
    char *to;
    value = strtof(from, &to);
    return !number || to != from;
  }
  bool seen(char c) { return find(c, false); }
  bool seenval(char c) { return find(c, true); }
  bool seen(const char *any) { for (; *any; ++any) if (seen(*any)) return true; return false; }
  float value_linear_units() { return value; }
  float value_axis_units(int) { return value; }
  uint32_t value_ulong() { return uint32_t(value); }
} parser;
#include "limits.inc"

// M572_internal() in gcode/feature/pressure_advance/M572.cpp
static void set_advance(const pressure_advance::Config &config) {
  if (config == pressure_advance::get_axis_e_config()) return;
  Planner::synchronize();
  pressure_advance::set_axis_e_config(config);
}

static bool leveling = false;
// prepare_move_to() in module/motion.cpp
static void move(const xyze_pos_t &target) {
  const float fr_mm_s = MMS_SCALED(feedrate_mm_s);
  const xyze_float_t full_diff = target - current_position;
  const float xy_distance = HYPOT(full_diff.x, full_diff.y);
  uint16_t pieces = 1;
  if (leveling) pieces = std::max(pieces, uint16_t(std::round(xy_distance / float(LEVELED_SEGMENT_LENGTH))));
#ifdef HAS_DOOR
  pieces = std::max(pieces, uint16_t(std::abs(full_diff.z) / 0.05f));
  pieces = std::max(pieces, uint16_t(xy_distance / fr_mm_s / 0.1f));
#endif
  xyze_pos_t at = current_position;
  const xyze_pos_t piece = full_diff / pieces;
  while (--pieces) { at += piece; planner.buffer_segment(at, fr_mm_s, PhysicalToolIndex()); }
  planner.buffer_segment(target, fr_mm_s, PhysicalToolIndex());
  current_position = target;
}

int main(int argc, char **argv) {
  static const uint32_t accel[] = DEFAULT_MAX_ACCELERATION;
  static const float speed[] = DEFAULT_MAX_FEEDRATE, steps[] = {STEPS_XY, STEPS_XY, DEFAULT_AXIS_STEPS_PER_UNIT_Z, DEFAULT_AXIS_STEPS_PER_UNIT_E0};
  user_planner_settings_t s{};
  LOOP_XYZE(i) {
    s.max_acceleration_mm_per_s2[i] = accel[i];
    s.max_feedrate_mm_s[i] = speed[i];
    s.axis_steps_per_mm[i] = steps[i];
    s.axis_msteps_per_mm[i] = steps[i] * PLANNER_STEPS_MULTIPLIER;
    Planner::mm_per_step[i] = 1.f / steps[i];
    Planner::mm_per_half_step[i] = Planner::mm_per_step[i] / 2.f;
    Planner::mm_per_mstep[i] = 1.f / s.axis_msteps_per_mm[i];
  }
  s.acceleration = DEFAULT_ACCELERATION;
  s.retract_acceleration = DEFAULT_RETRACT_ACCELERATION;
  s.travel_acceleration = DEFAULT_TRAVEL_ACCELERATION;
  s.max_filament_acceleration_mm_per_s2 = DEFAULT_MAX_FILAMENT_ACCELERATION;
#if HAS_CLASSIC_JERK
  s.max_jerk.x = DEFAULT_XJERK;
  s.max_jerk.y = DEFAULT_YJERK;
  s.max_jerk.z = DEFAULT_ZJERK;
  s.max_jerk.e = DEFAULT_EJERK;
#endif
  Planner::apply_settings(s);
  if (std::string(argv[1]) == "--settings") {
    // What it answers to M115 and M503, as far as that matters here
    const auto &p = Planner::settings;
    const auto &v = p.max_feedrate_mm_s;
    const auto &a = p.max_acceleration_mm_per_s2;
    printf("FIRMWARE_NAME:Prusa-Firmware-Buddy 9.2.0 (Github) SOURCE_CODE_URL:https://github.com/prusa3d/Prusa-Firmware-Buddy PROTOCOL_VERSION:1.0 MACHINE_TYPE:Prusa-" MODEL " EXTRUDER_COUNT:1\n");
    printf("echo:  G21    ; Units in mm (mm)\necho:Steps per unit:\necho:  M92 X%.2f Y%.2f Z%.2f E%.2f\n", steps[0], steps[1], steps[2], steps[3]);
    printf("echo:Maximum feedrates (units/s):\necho:  M203 X%.2f Y%.2f Z%.2f E%.2f\n", v[0], v[1], v[2], v[3]);
    printf("echo:Maximum Acceleration (units/s2):\necho:  M201 X%u.00 Y%u.00 Z%u.00 E%u.00\n", a[0], a[1], a[2], a[3]);
    printf("echo:Acceleration (units/s2): P<print_accel> R<retract_accel> T<travel_accel> F<max_filament_accel>\necho:  M204 P%.2f R%.2f T%.2f F%.2f\n", p.acceleration, p.retract_acceleration, p.travel_acceleration, p.max_filament_acceleration_mm_per_s2);
#if HAS_CLASSIC_JERK
    printf("echo:  M205 B%u S%.2f T%.2f X%.2f Y%.2f Z%.2f E%.2f\n", p.min_segment_time_us, p.min_feedrate_mm_s, p.min_travel_feedrate_mm_s, p.max_jerk.x, p.max_jerk.y, p.max_jerk.z, p.max_jerk.e);
#else
    printf("echo:  M205 B%u S%.2f T%.2f J%.2f\n", p.min_segment_time_us, p.min_feedrate_mm_s, p.min_travel_feedrate_mm_s, Planner::junction_deviation_mm);
#endif
    return 0;
  }
  PreciseStepping::inverted_dirs_set = true;
  PreciseStepping::init();
  input_shaper::init();
  pressure_advance::set_axis_e_config({.pressure_advance = 0.036f});  // slicers turn it on
#if HAS_PHASE_STEPPING()
  PreciseStepping::physical_axis_step_generator_types |= PHASE_STEPPING_GENERATOR_X | PHASE_STEPPING_GENERATOR_Y;
#endif

  bool relative = false, relative_e = false;
  float origin[3] = {};
  FILE *in = fopen(argv[1], "r");
  static char line[1024];
  while (fgets(line, sizeof line, in)) {
    line[strcspn(line, ";\r\n")] = 0;
    char letter;
    int code, n = 0;
    if (sscanf(line, " %c%d%n", &letter, &code, &n) < 2) continue;
    parser.line = line + n;
    if (letter == 'G') switch (code) {
      case 0: case 1: case 2: case 3: {
        if (parser.seenval('F') && parser.value > 0) feedrate_mm_s = parser.value / 60.f;
        xyze_pos_t to = current_position;
        LOOP_XYZ(i) if (parser.seenval(axis_codes[i])) to[i] = (relative ? current_position[i] : origin[i]) + parser.value;
        if (parser.seenval('E')) to.e = (relative_e ? current_position.e : 0) + parser.value;
        if (code < 2) { move(to); break; }
        xy_float_t center{};
        if (parser.seenval('I')) center.x = parser.value;
        if (parser.seenval('J')) center.y = parser.value;
        plan_arc(to, center, code == 2, 0);
        break;
      }
      case 4:
        Planner::synchronize();
        seconds += parser.seenval('S') ? parser.value : parser.seenval('P') ? parser.value / 1000 : 0;
        break;
      case 90: relative = relative_e = false; break;
      case 91: relative = relative_e = true; break;
      case 92:
        LOOP_XYZ(i) if (parser.seenval(axis_codes[i])) origin[i] = current_position[i] - parser.value;
        if (parser.seenval('E') && !NEAR_ZERO(parser.value - current_position.e)) {
          current_position.e = parser.value;
          Planner::set_e_position_mm(current_position.e);
        }
        break;
    } else if (letter == 'M') switch (code) {
      case 82: relative_e = false; break;
      case 83: relative_e = true; break;
      case 201: M201(); break;
      case 203: M203(); break;
      case 204: M204(); break;
      case 205: M205(); break;
      case 220: if (parser.seenval('S')) feedrate_percentage = parser.value; break;
      case 221: if (parser.seenval('S')) Planner::e_factor[VirtualToolIndex()] = parser.value / 100; break;
      case 400: Planner::synchronize(); break;
      case 420: if (parser.seenval('S')) leveling = parser.value != 0; break;
      case 572: {
        auto config = pressure_advance::get_axis_e_config();
        if (parser.seenval('S')) config.pressure_advance = parser.value;
        if (parser.seenval('W')) config.smooth_time = parser.value;
        set_advance(config);
        break;
      }
      case 900:
        if (parser.seenval('K') && parser.value >= 0 && parser.value <= 10) set_advance({.pressure_advance = parser.value});
        break;
      case 9140: Planner::synchronize(); Planner::set_stealth_mode(false); break;
      case 9150: Planner::synchronize(); Planner::set_stealth_mode(true); break;
    }
  }
  Planner::synchronize();
  printf("{\"seconds\": %.9f, \"moves\": %lu}\n", seconds, moves);
}
