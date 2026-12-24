// What the planner, step interrupt and commands expect around them, cut down to what decides a move's timing.
#pragma once
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#define F_CPU 16000000UL
#define PROGMEM
#define PSTR(s) s
#define EEPROM_VERSION "V2"
#define TEMP_SENSOR_AMBIENT 0
#define OVERSAMPLENR 16
#include "Configuration.h"
#undef PREVENT_DANGEROUS_EXTRUDE
#undef FILAMENT_SENSOR
#undef PIDTEMP
#undef PIDTEMPBED
#undef THERMAL_MODEL
#define NUM_AXIS 4
enum AxisEnum { X_AXIS = 0, Y_AXIS = 1, Z_AXIS = 2, E_AXIS = 3 };
#define X_AXIS_MASK 1
#define FORCE_INLINE static inline
#define _BV(b) (1 << (b))
#define square(x) ((x) * (x))
#define sq(x) ((x) * (x))
template <class A, class B> auto min(A a, B b) { return a < b ? a : b; }
template <class A, class B> auto max(A a, B b) { return a > b ? a : b; }
#include "settings.h"
extern M500_conf cs;
extern float *max_feedrate;
extern uint32_t *max_acceleration_mm_per_s2;
#include "la10compat.h"

extern float current_position[NUM_AXIS], destination[NUM_AXIS], offset[3], feedrate, extruder_advance_K;
extern uint8_t axis_relative_modes;
extern int feedmultiply, extrudemultiply, saved_feedmultiply_mm;
constexpr char axis_codes[] = {'X', 'Y', 'Z', 'E'};
constexpr uint8_t active_extruder = 0;
inline float extruder_multiplier[1] = {1}, retract_length_swap, retract_recover_length_swap;
inline bool retracted[1];
inline int fanSpeed;
inline struct { void start() {} } previous_millis_cmd;
inline struct { bool active = true; float get_z(float, float) { return 0; } } mbl;
inline void set_current_to_destination() { memcpy(current_position, destination, sizeof(current_position)); }
inline void set_destination_to_current() { memcpy(destination, current_position, sizeof(destination)); }
inline float get_feedrate_mm_s(float per_minute) { return per_minute / 60.f; }
inline void clamp_to_software_endstops(float *) {}
inline void world2machine(float &, float &) {}

// From main.cpp
bool code_seen(char);
float code_value();
inline short code_value_short() { return short(code_value()); }
void st_synchronize();
void manage_inactivity(bool);
inline void manage_heater() {}
inline void lcd_update(int) {}
inline void st_set_position(const long *) {}
inline void st_set_e_position(long) {}

enum { TMC2130_MODE_NORMAL, TMC2130_MODE_SILENT };
extern uint8_t tmc2130_mode;
void update_mode_profile();
enum { SILENT_MODE_NORMAL, SILENT_MODE_AUTO };
constexpr int SilentModeMenu = SILENT_MODE_NORMAL;
inline void update_currents() {}
#define enable_x()
#define enable_y()
#define enable_z()
#define enable_e0()
#undef disable_x
void printf_P(const char *, ...);
#define SERIAL_ECHO_START
#define SERIAL_ECHO(x)
#define SERIAL_ECHOLN(x)
#define SERIAL_ECHOPGM(x)
#define SERIAL_ECHOLNPGM(x)
#define SERIAL_ECHOLNRPGM(x)
#define _n(x) x
#define CRITICAL_SECTION_START
#define CRITICAL_SECTION_END
#define ATOMIC_BLOCK(x)
#define ENABLE_STEPPER_DRIVER_INTERRUPT()
#define WRITE_NC(p, v)
#define WRITE(p, v)
#define STEP_NC_HI(a)
#define STEP_NC_LO(a)
inline struct { void checkRx() {} } MSerial;
extern uint16_t OCR1A;
#define _NEXT_ISR(T) OCR1A = T
inline void stepper_check_endstops() {}
inline void tmc2130_st_isr() {}

void plan_buffer_line(float x, float y, float z, const float &e, float feed_rate, const float *gcode_start_position = nullptr, uint16_t segment_idx = 0);
void plan_buffer_line_destinationXYZE(float feed_rate);
void plan_set_position(float x, float y, float z, const float &e);
void plan_set_position_curposXYZE();
void plan_set_e_position(const float &e);
void plan_reset_next_e();
void plan_init();
void planner_recalculate(bool);
void reset_acceleration_rates();
void prepare_move(uint16_t start_segment_idx = 0);
void mc_arc(const float *position, float *target, const float *offset, float feed_rate, float radius, bool isclockwise, uint16_t start_segment_idx);
#include "planner.h"
