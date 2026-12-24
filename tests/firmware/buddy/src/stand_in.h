// What the planner and step generator expect around them, cut down to what decides a move's timing.
#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <optional>
#include <variant>
#include "bsod/bsod.h"
#include "inc/MarlinConfig.h"
#include "core/mtypes.hpp"
#include "core/millis_t.h"

// There is one tool, and it is in use.
struct NoTool {};
struct VirtualToolIndex {
  static constexpr int count = 1;
  static constexpr int to_raw_static(VirtualToolIndex) { return 0; }
};
struct PhysicalToolIndex {
  static PhysicalToolIndex currently_selected() { return {}; }
  int to_raw() const { return 0; }
};
template <class T, size_t N, class I, auto F> struct StrongIndexArray {
  T one;
  T &operator[](I) { return one; }
};

// From module/motion.h
struct MoveHints {
  bool is_printing_move : 1 = false;
  bool extrusion_safety_checks : 1 = true;
  bool ignore_e_factor : 1 = false;
  bool is_service_extruder_move : 1 = false;
};
extern xyze_pos_t current_position;
extern feedRate_t feedrate_mm_s;
extern int16_t feedrate_percentage;
#define MMS_SCALED(V) ((V) * 0.01f * feedrate_percentage)
inline MachinePosXYZE to_machine_pos(const xyze_pos_t &p) { return p; }
inline void set_current_position(const xyze_pos_t &p) { current_position = p; }
inline void apply_motion_limits(xyze_pos_t &) {}
constexpr char axis_codes[] = {'X', 'Y', 'Z', 'E'};

void idle(bool);
uint32_t ticks_us();
uint32_t ticks_ms();
int64_t get_timestamp_us();
inline int32_t ticks_diff(uint32_t a, uint32_t b) { return int32_t(a - b); }
inline millis_t millis() { return ticks_ms(); }
inline struct { int print_fan_speed = 0; void manage_heater() {} } thermalManager;
inline uint16_t stepper_microsteps(int) { return 16; }
inline uint16_t stepper_mscnt(int) { return 0; }
#define motor_prepare_move_xy()
#define motor_prepare_move_z()
#define motor_prepare_move_e()
#define enable_X()
#define enable_Y()
#define enable_Z()
#define enable_XY()
#define UNUSED(x) ((void)(x))
#define SERIAL_ECHOPAIR(...)
#define SERIAL_ECHOLNPAIR(...)
#define SERIAL_ECHOLNPGM(...)
#define SERIAL_ECHOPGM(...)
#define SERIAL_ERROR_MSG(...)

// The two timers, which main.cpp runs on its own clock.
#define STEP_TIMER_NUM 0
#define MOVE_TIMER_NUM 1
#define MOVE_TIMER_FREQUENCY 1000
#define STEPPER_TIMER_RATE 1000000
#define STEPPER_TIMER_TICKS_PER_US 1
#define TIM_CHANNEL_1 0
#define TIM_FLAG_CC1 0
#define TIM_IT_CC1 0
#define RESET 0
#define TIM8_BRK_TIM12_IRQn 0
struct TimerSlot { int handle; };
extern TimerSlot TimerHandle[2];
void HAL_timer_enable_interrupt(uint8_t);
void HAL_timer_disable_interrupt(uint8_t);
#define HAL_timer_start(n, rate)
#define HAL_timer_isr_prologue(n)
#define HAL_timer_isr_epilogue(n)
uint16_t timer_compare();
void timer_set_compare(uint16_t);
void timer_wake_moves();
#define __HAL_TIM_GET_COMPARE(h, c) timer_compare()
#define __HAL_TIM_SET_COMPARE(h, c, v) timer_set_compare(v)
#define __HAL_TIM_GET_COUNTER(h) uint16_t(ticks_us())
#define __HAL_TIM_SET_COUNTER(h, v) timer_wake_moves()
#define __HAL_TIM_GET_FLAG(h, f) 1
#define __HAL_TIM_CLEAR_IT(h, f)
#define NVIC_ClearPendingIRQ(n)
#define HAL_MOVE_TIMER_ISR() void move_timer_isr()
#define HAL_STEP_TIMER_ISR() void step_timer_isr()

struct Stepper {
  static inline uint8_t axis_did_move = 0, last_direction_bits = 0;
  static inline abce_steps_t count_position{}, count_direction{}, count_position_last_block{}, count_position_from_startup{};
  template <class T> static void _set_position(const T &) {}
  static void set_axis_position(int, int32_t) {}
  static int32_t get_axis_steps(int i) { return count_position[i]; }
  static int32_t get_axis_steps_from_startup(int i) { return count_position_from_startup[i]; }
};
inline Stepper stepper;
#define X_APPLY_DIR(v)
#define Y_APPLY_DIR(v)
#define Z_APPLY_DIR(v)
#define E_APPLY_DIR(v)
#define X_STEP_SET()
#define Y_STEP_SET()
#define Z_STEP_SET()
#define E_STEP_SET()
#define X_STEP_RESET()
#define Y_STEP_RESET()
#define Z_STEP_RESET()
#define E_STEP_RESET()
#include "feature/phase_stepping/phase_stepping.hpp"
