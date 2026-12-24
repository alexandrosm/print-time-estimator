// The rest of what planner.cpp and G2_G3.cpp need, at the end of planner.h.
extern Planner planner;
constexpr const int32_t MIN_MSTEPS_PER_SEGMENT = MIN_STEPS_PER_SEGMENT * PLANNER_STEPS_MULTIPLIER;
#define BLOCK_DELAY_FOR_1ST_MOVE 200
struct PlannerMoveTools {
  std::optional<VirtualToolIndex> virtual_tool = VirtualToolIndex();
  std::optional<PhysicalToolIndex> physical_tool = PhysicalToolIndex();
  uint8_t extruder = 0;
  explicit PlannerMoveTools(std::variant<PhysicalToolIndex, NoTool>) {}
};
static inline float get_move_e_factor(const PlannerMoveTools &tools, const MoveHints &) { return Planner::e_factor[*tools.virtual_tool]; }
inline struct { void G0_G1() {} } gcode;
void plan_arc(const xyze_pos_t &cart, const xy_float_t &offset, const bool clockwise, const uint8_t circles, bool last_segment = true);
