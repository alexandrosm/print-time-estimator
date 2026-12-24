// The printer's configuration, and what the rest of Marlin would make of it.
#pragma once
#include <cstdint>
#include <math.h>
#include "src/core/macros.h"
#include "options.h"
#include "model.h"
#define sq(x) ((x) * (x))
#define _BV(b) (1 << (b))
#define HAS_DRIVER(x) 0
#define BOARD_IS_DWARF() 0
#define BOARD_IS_XBUDDY() 1
extern "C" float get_steps_per_unit_x();
extern "C" bool has_inverted_x();
extern "C" bool has_inverted_y();
extern "C" bool has_inverted_z();
extern "C" bool has_inverted_e();
#include "basic.h"
#define NUM_AXES 3
#define XYZE_N 4
#define LOGICAL_AXES 4
#define HAS_Y_AXIS 1
#define HAS_Z_AXIS 1
#define HAS_EXTRUDERS 1
#define E_STEPPERS 1
#define E_AXIS_N(E) E_AXIS
#ifdef CLASSIC_JERK
#define HAS_CLASSIC_JERK 1
#endif
#define HAS_CLASSIC_E_JERK HAS_CLASSIC_JERK
#define HAS_LINEAR_E_JERK 0
#ifdef COREXY
#define CORE_IS_XY 1
#define IS_CORE 1
#endif
#include "advanced.h"
#undef ENABLE_LEVELING_FADE_HEIGHT
#undef AUTO_POWER_CONTROL
#undef PREVENT_COLD_EXTRUSION
// CoreXY printers take this from the belts they came with.
#ifdef DEFAULT_AXIS_STEPS_PER_UNIT_X
#define STEPS_XY DEFAULT_AXIS_STEPS_PER_UNIT_X
#else
#define STEPS_XY 100
#endif
