// What the functions taken from phase_stepping.cpp need.
#include "feature/precise_stepping/internal.hpp"
#include "feature/input_shaper/input_shaper.hpp"
namespace phase_stepping {
step_event_info_t next_step_event_classic(move_segment_step_generator_t &, step_generator_state_t &);
step_event_info_t next_step_event_input_shaping(input_shaper_step_generator_t &, step_generator_state_t &);
}
using namespace phase_stepping;
static constexpr int TICK_FREQ = 1000000;
static int32_t pos_to_steps(AxisEnum axis, float at) { return at * Planner::settings.axis_steps_per_mm[axis]; }
static float extract_physical_position(AxisEnum axis, const xyze_double_t &p) { return axis == X_AXIS ? p.x + p.y : p.x - p.y; }
float get_move_axis_r(const move_t &move, const int axis);
std::array<AxisState, 2> phase_stepping::axis_states = {X_AXIS, Y_AXIS};
