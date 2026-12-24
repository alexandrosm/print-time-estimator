// The part of phase stepping that decides how far ahead moves are read. main.cpp uses its targets up on time.
#pragma once
#include <array>
#include <atomic>
#include <deque>
#include <optional>
#include <option/has_phase_stepping.h>
#include "../precise_stepping/fwdecl.hpp"
#include "../../core/time_ticks.hpp"
#include "../../core/types.h"
struct step_generator_state_t;
struct move_t;
struct input_shaper_state_t;
struct move_segment_step_generator_t;
struct input_shaper_step_generator_t;
namespace phase_stepping {
#if HAS_PHASE_STEPPING()
struct MoveTarget {
  MoveTarget() = default;
  MoveTarget(float at) : initial_pos(at), target_pos(at) {}
  MoveTarget(float initial_pos, const move_t &move, int axis, uint64_t ticks);
  MoveTarget(float initial_pos, const input_shaper_state_t &is_state, uint64_t ticks);
  float initial_pos = 0, half_accel = 0, start_v = 0;
  uint32_t duration = 0;
  float target_pos = 0;

private:
  float target_position() const;
};
// An AtomicCircularQueue of 32, which holds one less.
struct Targets : std::deque<MoveTarget> {
  bool isFull() const { return size() >= 31; }
  bool isEmpty() const { return empty(); }
  bool enqueue(const MoveTarget &t) { push_back(t); return true; }
};
struct StealableTarget {
  std::optional<MoveTarget> value;
  MoveTarget last;
  void set(const MoveTarget &t) { value = last = t; }
  const MoveTarget &peek() const { return last; }
  std::optional<MoveTarget> take() { return std::exchange(value, std::nullopt); }
};
struct AxisState {
  AxisState(AxisEnum axis) : axis_index(axis) {}
  const int axis_index;
  std::atomic<bool> active = false;
  float last_position = 0;
  const move_t *last_processed_move = nullptr;
  uint64_t current_print_time_us = 0;
  uint32_t initial_time = 0;
  MoveTarget current_target;
  bool has_current_target = false;
  uint64_t ends = 0;  // when the current target is used up
  Targets pending_targets;
  StealableTarget next_target;
  TimeTicks next_target_end_time;
  int32_t initial_count_position = 0, initial_count_position_from_startup = 0;
};
namespace opts { constexpr size_t SUPPORTED_AXIS_COUNT = 2; }
extern std::array<AxisState, 2> axis_states;
inline bool is_enabled(int axis) { return axis < 2; }
inline bool any_axis_enabled() { return true; }
inline bool processing() {
  for (auto &a : axis_states)
    if (a.has_current_target || !a.pending_targets.isEmpty() || a.next_target.value) return true;
  return false;
}
inline void jump_to_position(int, float, bool) {}
#else
struct AxisState;
inline bool is_enabled(int) { return false; }
inline bool any_axis_enabled() { return false; }
inline bool processing() { return false; }
#endif
inline bool motion_pending() { return processing(); }
inline void clear_targets() {}
void init_step_generator_classic(const move_t &, move_segment_step_generator_t &, step_generator_state_t &);
void init_step_generator_input_shaping(const move_t &, input_shaper_step_generator_t &, step_generator_state_t &);
#if !HAS_PHASE_STEPPING()
inline void init_step_generator_classic(const move_t &, move_segment_step_generator_t &, step_generator_state_t &) {}
inline void init_step_generator_input_shaping(const move_t &, input_shaper_step_generator_t &, step_generator_state_t &) {}
#endif
}
