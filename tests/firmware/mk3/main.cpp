// Runs G-code through the MK3 firmware's own commands, planner and step interrupt on a clock of its own, adding moves
// as fast as the queue takes them.
#include <cstdarg>
#include "stand_in.h"

float current_position[NUM_AXIS], destination[NUM_AXIS], offset[3], feedrate = 1500, extruder_advance_K = 0;
uint8_t axis_relative_modes = 0, tmc2130_mode = TMC2130_MODE_NORMAL;
int feedmultiply = 100, extrudemultiply = 100, saved_feedmultiply_mm = 100;
void isr();
void get_coordinates();
void prepare_arc_move(bool isclockwise, uint16_t start_segment_idx);
void do_g92();
void do_retract(bool);
void do_m900();
void do_m(int code);
extern block_t *current_block;

// Timer ticks, at 2 MHz.
uint16_t OCR1A = 2000;
static uint64_t ticks = 0;
static unsigned long moves = 0;
static void interrupt() {
  const bool moving = current_block || blocks_queued();
  if (moving && !current_block) ++moves;
  isr();
  if (moving) ticks += OCR1A + 1;  // the timer counts from 0 up to this
}
void manage_inactivity(bool) { interrupt(); }
void st_synchronize() { while (current_block || blocks_queued()) interrupt(); }

static char line[1024];
static const char *found;
bool code_seen(char c) { return (found = strchr(line, c)); }
float code_value() { return strtof(found + 1, nullptr); }

void printf_P(const char *format, ...) {
  va_list values;
  va_start(values, format);
  vprintf(format, values);
  va_end(values);
}

void Config_PrintSettings(uint8_t);
int main(int, char **argv) {
  plan_init();
  reset_acceleration_rates();
  if (!strcmp(argv[1], "--settings")) {
    printf("FIRMWARE_NAME:Prusa-Firmware " FW_VERSION "+" STR(FW_COMMITNR) "_" FW_COMMIT_HASH " based on Marlin FIRMWARE_URL:https://github.com/prusa3d/Prusa-Firmware PROTOCOL_VERSION:1.0 MACHINE_TYPE:" CUSTOM_MENDEL_NAME " EXTRUDER_COUNT:1\n");
    Config_PrintSettings(10);
    return 0;
  }
  FILE *in = fopen(argv[1], "r");
  while (fgets(line, sizeof line, in)) {
    line[strcspn(line, ";\r\n")] = 0;
    char letter;
    int code;
    if (sscanf(line, " %c%d", &letter, &code) < 2) continue;
    if (letter == 'G') switch (code) {
      case 0: case 1:
        get_coordinates();
        prepare_move(1);
        break;
      case 2: case 3:
        get_coordinates();
        offset[X_AXIS] = code_seen('I') ? code_value() : 0;
        offset[Y_AXIS] = code_seen('J') ? code_value() : 0;
        prepare_arc_move(code == 2, 1);
        break;
      case 4:
        st_synchronize();
        ticks += 2e6 * (code_seen('S') ? code_value() : code_seen('P') ? code_value() / 1000 : 0);
        break;
      case 10: case 11: do_retract(code == 10); break;
      case 90: axis_relative_modes &= 8; break;
      case 91: axis_relative_modes |= 7; break;
      case 92: do_g92(); break;
    } else if (letter == 'M') switch (code) {
      case 82: axis_relative_modes &= 7; break;
      case 83: axis_relative_modes |= 8; break;
      case 400: st_synchronize(); break;
      case 900: do_m900(); break;
#ifdef TMC2130
      case 914: case 915:
        st_synchronize();
        tmc2130_mode = code == 915 ? TMC2130_MODE_SILENT : TMC2130_MODE_NORMAL;
        update_mode_profile();
        break;
#endif
      default: do_m(code);
    }
  }
  st_synchronize();
  printf("{\"seconds\": %.9f, \"moves\": %lu}\n", ticks / 2e6, moves);
}
