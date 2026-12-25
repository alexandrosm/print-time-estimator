"""Ask Prusa's firmware for its 8-bit printers itself how long G-code takes, and compare with tests/data/mk3 and the tool.

This compiles its planner, step interrupt and limit commands for this computer, once with the settings of each kind of
printer. The headers in tests/firmware/mk3 stand in for the rest of the firmware, and main.cpp there reads the G-code
and runs the interrupt on a clock of its own. It needs g++ 13 and a checkout of Prusa-Firmware 3.14:

    python3 tests/firmware/mk3.py path/to/Prusa-Firmware [--random 200] [--write]
"""

import random
import re
import shutil
from pathlib import Path

from shared import DATA, RAISE, arguments, compiled, faster, functions, random_print, scale, try_printers

STAND_INS = Path(__file__).with_name("mk3")
MODELS = {"MK3S": "MK3S", "MK2.5S": "MK25S-RAMBo13a"}  # and the file with its settings
PLANNER = """
static inline uint8_t next_block_index(|static inline uint8_t prev_block_index(|void calculate_trapezoid_for_block(|
FORCE_INLINE float max_allowable_entry_speed(|void planner_recalculate(|void plan_init()|void plan_buffer_line(float x|
void plan_buffer_line_destinationXYZE(|void plan_set_position_curposXYZE()|void plan_set_position(|
void plan_set_e_position(|void plan_reset_next_e()|void reset_acceleration_rates()"""
STEPPER = """
FORCE_INLINE void stepper_next_block()|FORCE_INLINE void stepper_tick_lowres()|FORCE_INLINE void stepper_tick_highres()|
FORCE_INLINE void isr() {"""
COMMANDS = """
float calculate_extruder_multiplier(|void calculate_extruder_multipliers()|void get_coordinates()|void retract(bool|
static void gcode_G92()|inline void gcode_M900()"""


def print_like_slicers(seed, size=400):
    """The firmware forgets to retract if G10 comes right after G92 E0. Slicers put those the other way round."""
    gcode = random_print(seed, firmware_retraction=True, advance="M900 K", size=size)
    return re.sub(r"(?m)^G92 E0\n((?:M.*\n)*)G10\n", r"\1G10\nG92 E0\n", gcode)


# This one has every kind of command in it.
PRINT = print_like_slicers(1433, size=700)


def between(text, start, end):
    start = text.index(start)
    return text[start : text.index(end, start)]


def lay_out(folder, source, settings):
    """Write down the parts of the firmware that decide a move's timing."""
    read = lambda name: (source / "Firmware" / name).read_text(encoding="utf-8", errors="replace")
    shutil.copytree(STAND_INS, folder)

    def put(name, *parts):
        (folder / name).parent.mkdir(exist_ok=True)
        (folder / name).write_text("".join(parts), encoding="utf-8")

    # Its settings, with everything else that Configuration.h asks for left empty.
    for name in ("Configuration.h", "Configuration_adv.h", "boards.h", "printers.h", "la10compat.h"):
        put(name, read(name))
    for name in ("avr/pgmspace.h", "eeprom.h", "thermistortables.h", "thermal_model/e3d_v6.h", "Marlin.h"):
        put(name, "")
    variant = read(f"variants/{settings}.h")
    put("Configuration_var.h", variant, "#define TMC2130\n" if "BOARD_EINSY" in variant else "")  # from pins.h
    head, store = '#include "stand_in.h"\n', read("ConfigurationStore.cpp")
    put("settings.h", between(read("ConfigurationStore.h"), "typedef struct", "extern M500_conf cs;"))
    m503 = functions(store, "void Config_PrintSettings(").replace("%S", "%s").replace("%lu", "%u")  # as printf has them here
    put(
        "settings.cpp",
        head,
        between(store, "static const M500_conf default_conf", "\n};"),
        '\n};\nM500_conf cs = default_conf;\n#define echomagic "echo:"\n',
        m503,
    )

    planner = read("planner.h")
    put(
        "planner.h",
        "#pragma once\n",
        between(planner, "enum BlockFlag", "#ifdef LIN_ADVANCE\nextern float extruder_advance_K"),
        "extern bool planner_aborted;\n",
        between(planner, "extern block_t block_buffer[", "FORCE_INLINE bool planner_queue_full()"),
    )
    planner = read("planner.cpp")
    put(
        "planner.cpp",
        head,
        "#define MINIMAL_STEP_RATE 120\n",
        between(planner, "float* max_feedrate = cs.", "#ifdef AUTOTEMP"),
        between(planner, "block_t block_buffer[", "#ifdef PLANNER_DIAGNOSTICS"),
        "float position_float[NUM_AXIS];\nstatic bool plan_reset_next_e_queue, plan_reset_next_e_sched;\n",
        "bool planner_aborted;\n",
        functions(planner, PLANNER),
        "#ifdef TMC2130\n",
        functions(planner, "void update_mode_profile()"),
        "#endif\n",
    )
    stepper = read("stepper.cpp")
    put(
        "stepper.cpp",
        head,
        '#include "calc_timer.h"\n#undef LIN_ADVANCE  // makes the extruder catch up, which takes no time\n',
        between(stepper, "block_t *current_block;", "#ifdef VERBOSE_CHECK_HIT_ENDSTOPS"),
        "volatile long count_position[NUM_AXIS];\nvolatile signed char count_direction[NUM_AXIS];\n",
        functions(stepper, STEPPER).replace("FORCE_INLINE void isr()", "void isr()"),
    )
    tables = "speed_lookuptable_fast[256][2], speed_lookuptable_slow[256][2]"
    put("speed_lookuptable.h", f"#pragma once\n#define PROGMEM\nextern const uint16_t {tables};\n")
    for name in ("speed_lookuptable.cpp", "la10compat.cpp"):
        put(name, head, read(name))
    put("arcs.cpp", head, functions(read("motion_control.cpp"), "void mc_arc("))

    commands = read("Marlin_main.cpp")
    codes = (201, 203, 204, 205, 207, 208, 214, 220, 221)
    put(
        "commands.cpp",
        head,
        functions(commands, COMMANDS),
        between(commands, "#ifdef MESH_BED_LEVELING\nvoid mesh_plan_buffer_line(", "#if defined(CONTROLLERFAN_PIN)"),
        "void do_g92() { gcode_G92(); }\nvoid do_retract(bool on) { retract(on); }\nvoid do_m900() { gcode_M900(); }\n",
        "void do_m(int code) {\n  switch (code) {\n",
        *(between(commands, f"    case {code}:", "    /*!") for code in codes),
        "  }\n}\n",
    )


def build(folder, source, model):
    lay_out(folder, source, MODELS[model])
    sources = [path.name for path in folder.glob("*.cpp")]
    # The board has no double precision.
    flags = ["-std=gnu++20", "-O2", "-w", "-fpermissive", "-fsingle-precision-constant", "-I."]
    return compiled(folder, ["g++", *flags, *sources])


def random_limits(seed):
    r = random.Random(f"limits {seed}")
    n = r.randint
    # A factor of 10 or more is meant for linear advance 1.0.
    advance = r.choice([0, 0.02, 0.05, 0.08, 0.2, 10, 30, 45, 80])
    stealth = "M915\n" if r.random() < 0.2 else ""
    return (
        f"M203 X{n(60, 300)} Y{n(60, 300)} Z{n(4, 20)} E{n(25, 120)}\n"
        f"M201 X{n(500, 3500)} Y{n(500, 3500)} Z{n(80, 600)} E{n(1000, 6000)}\n"
        f"M204 P{n(300, 3000)} T{n(500, 3500)} R{n(500, 4000)}\n"
        f"M205 X{r.uniform(4, 14):.2f} Z{r.uniform(0.2, 1):.2f} E{r.uniform(1, 9):.2f}\n"
        f"M207 S{r.uniform(0.4, 4):.2f} F{n(1500, 3000)} Z{r.choice([0, 0.2])}\nM208 F{n(480, 3000)}\n"
        f"M900 K{advance}\n{stealth}"
    )


def changes(replies):
    """The print, with the settings and speeds that a user would change to raise each limit."""
    # It lists M203 and M201 again for silent mode.
    listed = {line[:4]: line for line in reversed(re.findall(r"(?m)^echo:\s*(M20[1345] .*)$", replies))}
    now = "".join(f"{line}\n" for line in listed.values())
    retraction = "M207 F2700\nM208 F480\n"
    return {
        "Print speed": now + faster(PRINT, "print"),
        "Travel speed": now + faster(PRINT, "travel"),
        "Acceleration": scale(now, M204="PT", M201="XYE") + faster(PRINT, accel=RAISE),
        "Corner speed": scale(now, M205="XY") + faster(PRINT, corner=RAISE),
        "Top speed": scale(now, M203="XY") + PRINT,
        "Z moves": scale(now, M203="Z", M201="Z", M205="Z") + faster(PRINT, "z"),
        "Retraction": scale(now + retraction, M204="R", M203="E", M207="F", M208="F") + faster(PRINT, "retraction"),
        "Extruder corner speed": scale(now, M205="E") + PRINT,
    }


def main():
    options = arguments(__doc__, "a folder with the source of Prusa-Firmware")
    random_file = lambda seed: random_limits(seed) + print_like_slicers(seed)
    try_printers(options, DATA / "mk3", MODELS, build, PRINT, changes, random_file)


if __name__ == "__main__":
    main()
