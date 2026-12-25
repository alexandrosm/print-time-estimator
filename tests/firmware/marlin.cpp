// Runs G-code through Marlin on a clock of its own: its command handlers and planner, and its stepper interrupt,
// which fires as soon as the planner has to wait for it. Stands in for HAL/LINUX/main.cpp and timers.cpp.
#ifdef __PLAT_LINUX__
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#define private public
#define protected public
#include "../../inc/MarlinConfig.h"
#include "../../module/planner.h"
#include "../../module/stepper.h"
#include "../../module/temperature.h"
#include "../../module/settings.h"
#include "../../gcode/gcode.h"
#include "../../MarlinCore.h"

#ifndef MF_TIMER_STEP
  #define MF_TIMER_STEP STEP_TIMER_NUM  // in older versions
#endif

HAL_STEP_TIMER_ISR();
static hal_timer_t compare = 0, now = 0;  // both counted from the start of the interrupt
static double ticks = 0;                  // time with a move under way
static unsigned long moves = 0;
static bool ready = false;

void HAL_timer_init() {}
void HAL_timer_start(const uint8_t, const uint32_t) {}
void HAL_timer_enable_interrupt(const uint8_t) {}
void HAL_timer_disable_interrupt(const uint8_t) {}
bool HAL_timer_interrupt_enabled(const uint8_t) { return false; }
void HAL_timer_set_compare(const uint8_t timer, const hal_timer_t value) {
  if (timer != MF_TIMER_STEP) return;
  // This is how each interrupt begins. It lasts around 5 us, and does whatever falls due meanwhile.
  if (value == hal_timer_t(HAL_TIMER_TYPE_MAX)) now += 10;
  compare = value;
}
hal_timer_t HAL_timer_get_compare(const uint8_t) { return compare; }
hal_timer_t HAL_timer_get_count(const uint8_t) { return ++now; }

// Marlin is waiting: let the motors run until they finish a move.
void motors_run() {
  if (!ready || !planner.has_blocks_queued()) return;
  const uint8_t tail = planner.block_buffer_tail;
  while (planner.block_buffer_tail == tail) {
    const block_t *before = stepper.current_block;
    now = 0;
    TIMER0_IRQHandler();
    if (stepper.current_block) ticks += compare + 1;  // the timer counts from 0 up to this
    if (stepper.current_block && stepper.current_block != before) ++moves;
  }
}

static void run(const char *command) {
  char line[96];
  gcode.process_subcommands_now(strcpy(line, command));
}

int main(int, char **argv) {
  usb_serial.host_connected = false;  // nobody reads the replies, and a full buffer would block
#if HAS_KILL
  Gpio::set(KILL_PIN, !KILL_PIN_STATE);  // otherwise the emergency stop reads as pressed
#endif
  static char nothing[] = "";
  parser.parse(nothing);  // 2.1.2 goes back to the previous command after each one, so there has to be one
  run("M302 P1");
  settings.reset();
  planner.init();
  stepper.init();
  run("G90");  // Marlin 2.1.3 starts with part of its relative/absolute flag unset
  run("M211 S0");
  // It hasn't homed. G92 would only shift the bed, which matters on a delta.
#ifdef OLD_MOTION
  current_position.reset();
  sync_plan_position();
#else
  motion.position.reset();
  motion.sync_plan_position();
  marlin.setState(MF_RUNNING);
#endif
#ifdef HAS_MARLIN_STATE
  marlin_state = MF_RUNNING;
#endif
  ready = true;
  if (!strcmp(argv[1], "--settings")) {
    usb_serial.host_connected = true;
    run("M115");
    run("M503");
    fflush(stdout);
    _Exit(0);
  }
  FILE *in = fopen(argv[1], "r");
  char line[512];
  while (fgets(line, sizeof line, in)) {
    if (char *c = strpbrk(line, ";\r\n")) *c = 0;
    if (*line) gcode.process_subcommands_now(line);
  }
  planner.synchronize();
  printf("{\"seconds\": %.9f, \"moves\": %lu}\n", ticks / STEPPER_TIMER_RATE, moves);
  fflush(stdout);
  _Exit(0);
}
#endif
