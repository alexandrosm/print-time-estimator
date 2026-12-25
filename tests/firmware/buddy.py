"""Ask Prusa's Buddy firmware itself how long G-code takes, and compare with tests/data/buddy and with the tool.

This compiles its planner, step generator, input shaper and pressure advance for this computer, once for each printer.
The headers in tests/firmware/buddy stand in for the rest of the firmware, and main.cpp there reads the G-code and
runs the firmware's two interrupts on a clock of its own. It needs g++ 13 and a checkout of Prusa-Firmware-Buddy 9.2:

    python3 tests/firmware/buddy.py path/to/Prusa-Firmware-Buddy [--random 200] [--write]
"""

import random
import re
import shutil
from pathlib import Path

from shared import DATA, RAISE, arguments, compiled, faster, functions, random_print, scale, try_printers

STAND_INS = Path(__file__).with_name("buddy")
# PRINTER_TYPE, VERSION and SUBVERSION in include/printers.h
MODELS = {
    "MINI": (2, 1, 0),
    "MK3.5": (1, 3, 5),
    "MK4": (1, 4, 0),
    "XL": (3, 1, 0),
    "COREONE": (7, 1, 0),
    "COREONEL": (8, 1, 0),
    "iX": (4, 1, 0),
}
# This one has every kind of command in it.
PRINT = random_print(16978, advance="M572 S", size=600)
MARLIN = "lib/Marlin/Marlin/src"
STEPPING = "feature/precise_stepping/"
SHAPER = "feature/input_shaper/input_shaper"
ADVANCE = "feature/pressure_advance/pressure_advance"
# Files that are used whole, and functions that are taken out of files that need too much else.
WHOLE = [f"core/{name}" for name in ("macros.h", "types.h", "mtypes.hpp", "vector.hpp", "time_ticks.hpp", "millis_t.h")]
WHOLE += [f"{STEPPING}{name}.hpp" for name in ("common", "fwdecl", "internal", "precise_stepping")]
WHOLE += [STEPPING + "precise_stepping.cpp"]
WHOLE += [part + end for part in (SHAPER, ADVANCE) for end in (".hpp", ".cpp", "_config.hpp", "_config.cpp")]
PLANNER = """
void Planner::set_e_position_mm(|void Planner::apply_settings(|void Planner::set_stealth_mode(|
void Planner::calculate_trapezoid_for_block(|void Planner::reverse_pass_kernel(|void Planner::reverse_pass()|
void Planner::forward_pass_kernel(|void Planner::forward_pass()|
void Planner::recalculate_trapezoids()|void Planner::recalculate()|void Planner::discard_current_unprocessed_block()|
bool Planner::_populate_block(|bool Planner::_buffer_msteps(|void Planner::buffer_sync_block()|bool Planner::buffer_segment(|
bool Planner::buffer_line(|void Planner::refresh_acceleration_rates()|void Planner::set_max_acceleration(|
void Planner::set_max_feedrate(|void Planner::set_max_jerk("""
PHASES = """
MoveTarget::MoveTarget(float initial_pos, const move_t|MoveTarget::MoveTarget(float initial_pos, const input_shaper_state_t|
float MoveTarget::target_position()|TimeTicks calc_move_segment_end_time(const move_t|
TimeTicks calc_move_segment_end_time(const input_shaper|
static void init_step_generator_internal(|void phase_stepping::init_step_generator_classic(|
void phase_stepping::init_step_generator_input_shaping(|step_event_info_t phase_stepping::next_step_event_classic(|
step_event_info_t phase_stepping::next_step_event_input_shaping("""


def without(text, start, end):
    """Leave out everything from `start` up to `end`."""
    before, rest = text.split(start, 1)
    return before + rest[rest.index(end) :]


def lay_out(folder, source, model):
    """Write down the parts of the firmware that decide a move's timing."""
    marlin = source / MARLIN
    read = lambda path: (marlin / path).read_text(encoding="utf-8")

    def put(path, text):
        (folder / path).parent.mkdir(parents=True, exist_ok=True)
        (folder / path).write_text(text, encoding="utf-8")

    # Every option of the build is off, except for these.
    on = {"HAS_PLANNER", "HAS_NEXTRUDER" if model == "COREONEL" else ""}
    on |= {"HAS_PHASE_STEPPING"} if model in ("XL", "COREONE", "COREONEL", "iX") else set()
    options = set()
    for path in [*marlin.rglob("*.[hc]*"), *(source / "include").rglob("*.h"), *(source / "src/common").rglob("*.hpp")]:
        options |= set(re.findall(r"option/(\w+)\.h", path.read_text(encoding="utf-8", errors="replace")))
    for option in options:
        put(f"option/{option}.h", f"#pragma once\n#define {option.upper()}() {int(option.upper() in on)}\n")
    put("options.h", "#pragma once\n" + "".join(f'#include "option/{option}.h"\n' for option in sorted(options)))

    for path in WHOLE:
        text = read(path).replace('__attribute__((optimize("-Ofast")))', "")
        if path.endswith("precise_stepping.cpp"):
            # Report how long each move takes, once it is final.
            final = "    PreciseStepping::total_print_time = print_time;\n"
            assert final in text
            report = "    move_is_final(print_time - PreciseStepping::total_print_time);\n"
            text = "class TimeTicks;\nvoid move_is_final(TimeTicks);\n" + text.replace(final, report + final)
        put(f"src/{path}", text)
    planner = read("module/planner.h")
    planner = planner[planner.index("// Value by which steps are multiplied") :].replace("  private:", "  public:")
    head = '#pragma once\n#include "../stand_in.h"\n#include "../feature/precise_stepping/precise_stepping.hpp"\n'
    put("src/module/planner.h", head + planner + '#include "../tools.h"\n')
    text = functions(read("module/planner.cpp"), PLANNER)
    text = without(text, "  if(!e_axis_index.has_value()) {", "  #if ENABLED(DISTINCT_E_FACTORS)")
    text = text.replace("*e_axis_index", "E_AXIS")
    text = without(text, "#if defined(Z_CEILING_CLEARANCE)", "  debug_assert(fr_mm_s > 0);\n\n  PlannerMoveTools")
    text = without(text, "#if HAS_CEILING_CLEARANCE()", "  // Queue the movement.")
    put("src/planner.cpp", '#include "module/planner.h"\n' + text)
    text = functions(read("feature/phase_stepping/phase_stepping.cpp"), PHASES)
    put("src/phases.cpp", f'#include "module/planner.h"\n#if HAS_PHASE_STEPPING()\n#include "phases.h"\n{text}#endif\n')
    arcs = read("gcode/motion/G2_G3.cpp")
    macros = "\n".join(re.findall(r"(?m)^#define ARC_LIJ.*$", arcs))
    arcs = functions(arcs, "void plan_arc(").replace("1ul)", "uint32_t(1))")
    put("src/arcs.cpp", f'#include "module/planner.h"\n#include "{STEPPING}internal.hpp"\n{macros}\n{arcs}')
    limits = functions(read("gcode/config/M200-M205.cpp"), "|".join(f"void GcodeSuite::M20{n}(" for n in "1345"))
    limits = re.sub(r"(std::optional<PhysicalToolIndex> tool) = .*", r"\1 = PhysicalToolIndex();", limits)
    put("limits.inc", limits.replace("void GcodeSuite::", "static void "))

    for name in (f"Configuration_{model}.h", f"Configuration_{model}_adv.h"):
        put(name, (source / "include/marlin" / name).read_text(encoding="utf-8"))
    kind = "".join(f"#define PRINTER_{name} {n}\n" for name, n in zip(("TYPE", "VERSION", "SUBVERSION"), MODELS[model]))
    put("printers.h", "#pragma once\n" + kind + (source / "include/printers.h").read_text(encoding="utf-8"))
    # HAS_EMERGENCY_STOP in ProjectOptions.cmake
    door = "#define HAS_DOOR\n" if model.startswith("COREONE") else ""
    put("model.h", f'#define MODEL "{model}"\n{door}')
    put("basic.h", f'#include "Configuration_{model}.h"\n')
    put("advanced.h", f'#include "Configuration_{model}_adv.h"\n')
    utils = source / "src/module/utils/buddy_utils/utils"
    put("src/utils/meta/meta_utils.hpp", (utils / "meta/meta_utils.hpp").read_text(encoding="utf-8"))
    put("src/cmath_ext.h", (source / "src/common/cmath_ext.h").read_text(encoding="utf-8"))
    put("utility_extensions.hpp", (source / "src/common/utils/utility_extensions.hpp").read_text(encoding="utf-8"))
    # Headers that only have to exist, and the one here that has what they would.
    forward = {
        "config.h": ["src/inc/MarlinConfig.h", "src/inc/MarlinConfigPre.h"],
        "src/module/planner.h": ["module/planner.h"],
        f"src/{SHAPER}_config.hpp": [f"{SHAPER}_config.hpp"],
        "src/core/macros.h": ["Marlin/src/core/macros.h"],
        "small.h": ["bsod/bsod.h", "bsod.h", "interrupt_disabler.hpp", "logging/log.hpp", "utils/enum_array.hpp"],
        "stored.h": ["config_store/store_instance.hpp"],
        "nothing.h": ["timing.h", "timing_precise.hpp", "sound.hpp", "config_store/store_c_api.h", "hw_configuration.hpp"]
        + ["device/board.h", "MarlinPin.h", "src/module/stepper.h", "src/module/endstops.h"],
    }
    for target, names in forward.items():
        for name in names:
            put(name, f'#pragma once\n#include "{"../" * name.count("/")}{target}"\n')
    put("nothing.h", "#pragma once\n")
    shutil.copytree(STAND_INS, folder, dirs_exist_ok=True)


def build(folder, source, model):
    lay_out(folder, source, model)
    sources = ["main.cpp", "src/planner.cpp", "src/arcs.cpp", "src/phases.cpp", f"src/{STEPPING}precise_stepping.cpp"]
    sources += [f"src/{part}{end}" for part in (SHAPER, ADVANCE) for end in (".cpp", "_config.cpp")]
    include = ["-I.", "-Isrc", "-include", "src/stand_in.h"]
    return compiled(folder, ["g++", "-std=gnu++23", "-O2", "-DNDEBUG", "-w", "-fpermissive", *include, *sources])


def random_limits(seed):
    r = random.Random(f"limits {seed}")
    n = r.randint
    filament = f"M204 F{n(20, 400)}\n" if r.random() < 0.5 else ""
    more = "M9150\n" if r.random() < 0.2 else ""  # stealth mode
    more += r.choice(["", "", "M572 W0.06\n", "M572 W0.02\n", "M900 K0.05\n"])
    corner = f"X{r.uniform(4, 14):.2f} Y{r.uniform(4, 14):.2f} Z{r.uniform(0.2, 3):.2f} E{r.uniform(2, 12):.2f}"
    return (
        f"M203 X{n(120, 500)} Y{n(120, 500)} Z{n(4, 30)} E{n(25, 120)}\n"
        f"M201 X{n(800, 9000)} Y{n(800, 9000)} Z{n(80, 600)} E{n(1000, 6000)}\n"
        f"M204 P{n(500, 7000)} T{n(700, 9000)} R{n(500, 6000)}\n{filament}"
        f"M205 {corner}\nM205 J{r.uniform(0.01, 0.05):.3f}\n{more}"
    )


def changes(replies):
    """The print, with the settings and speeds that a user would change to raise each limit."""
    now = "".join(f"{code}\n" for code in re.findall(r"(?m)^echo:\s*(M20[1345] .*)$", replies))
    classic = " J" not in now
    edits = {
        "Print speed": now + faster(PRINT, "print"),
        "Travel speed": now + faster(PRINT, "travel"),
        "Acceleration": scale(now, M204="PT", M201="XYE") + faster(PRINT, accel=RAISE),
        "Filament acceleration": scale(now, M204="F") + PRINT,
        "Corner speed": scale(now, M205="XY" if classic else "J") + faster(PRINT, corner=RAISE),
        "Top speed": scale(now, M203="XY") + PRINT,
        "Z moves": scale(now, M203="Z", M201="Z", M205="Z") + faster(PRINT, "z"),
        "Retraction": scale(now, M204="R", M203="E") + faster(PRINT, "retraction"),
    }
    if classic:
        edits["Extruder corner speed"] = scale(now, M205="E") + PRINT
    return edits


def main():
    options = arguments(__doc__, "a folder with the source of Prusa-Firmware-Buddy")
    random_file = lambda seed: random_limits(seed) + random_print(seed, advance="M572 S")
    try_printers(options, DATA / "buddy", MODELS, build, PRINT, changes, random_file)


if __name__ == "__main__":
    main()
