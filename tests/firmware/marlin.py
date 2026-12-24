"""Ask Marlin itself how long G-code takes, and compare with tests/data/marlin and with the tool.

This compiles Marlin for Linux with marlin.cpp in place of the hardware timers. Everything else is Marlin's own code.
It needs Linux, PlatformIO and checkouts of Marlin 2.0.7.2 or newer:

    python3 tests/firmware/marlin.py path/to/Marlin... [--random 200] [--write]
"""

import json
import random
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from shared import DATA, RAISE, arguments, centred, check, compare, faster, random_print, scale

BUILDS = Path.home() / ".cache/print-time-estimator"
# For printers where the motors for Z also move the others.
TALL = ["DEFAULT_AXIS_STEPS_PER_UNIT { 80, 80, 80, 500 }", "DEFAULT_MAX_FEEDRATE { 300, 300, 300, 25 }"]
TALL += ["DEFAULT_MAX_ACCELERATION { 3000, 3000, 3000, 10000 }", "DEFAULT_ZJERK 10.0"]
# Large enough for the random files. Marlin skips moves that leave the bed.
DELTA = ["DELTA", "DELTA_DIAGONAL_ROD 600.0", "DELTA_RADIUS 250.0", "DELTA_MAX_RADIUS 340.0", *TALL]
DELTA += ["DELTA_PRINTABLE_RADIUS 340.0", "PRINTABLE_RADIUS 340.0", *(f"{axis}_HOME_DIR 1" for axis in "XYZ")]
DELTA += [f"USE_{axis}MAX_PLUG" for axis in "XYZ"]
DELTA += [f"{axis}_{end}" for axis in "XY" for end in ("MIN_POS -340", "MAX_POS 340")]
OPTIONS = {
    "jd": ["FWRETRACT"],
    "jerk": ["FWRETRACT", "CLASSIC_JERK"],
    "jdla": ["LIN_ADVANCE"],
    "jerkla": ["CLASSIC_JERK", "LIN_ADVANCE", "DEFAULT_EJERK 10.0"],
    "corexy": ["COREXY"],
    "corexyjerk": ["COREXY", "CLASSIC_JERK"],
    "buf32": ["FWRETRACT", "BLOCK_BUFFER_SIZE 32"],
    "scurve": ["S_CURVE_ACCELERATION"],
    "corexz": ["COREXZ", *TALL],
    "markforged": ["MARKFORGED_XY", "CLASSIC_JERK"],
    "delta": [*DELTA, "CLASSIC_JERK", "LIN_ADVANCE", "DEFAULT_EJERK 10.0"],
}
KINDS = ("CORE", "MARKFORGED")
# The tool has to be told these, because M115 and M503 don't.
UNSEEN = (*KINDS, "BLOCK_BUFFER_SIZE", "S_CURVE_ACCELERATION")
# This one has every kind of command in it.
PRINT = centred(random_print(380, firmware_retraction=True, advance="M900 K", size=600))


def build(job):
    """Compile one variant, unless that was done before."""
    source, options = job
    version = re.search(r'SHORT_BUILD_VERSION "(.+)"', (source / "Marlin/src/inc/Version.h").read_text())[1]
    name = f"{version}-{options}"
    folder = BUILDS / f"marlin-{name}"
    program = folder / ".pio/build/linux_native/program"
    if program.exists():
        return name, program
    shutil.rmtree(folder, ignore_errors=True)
    shutil.copytree(source, folder, ignore=shutil.ignore_patterns(".git", ".pio"))

    def edit(path, change):
        path = folder / "Marlin" / path
        path.write_text(change(path.read_text()))

    simulated = "BOARD_SIMULATED" in (folder / "Marlin/src/core/boards.h").read_text()
    board = "BOARD_SIMULATED" if simulated else "BOARD_LINUX_RAMPS"
    for option in [f"MOTHERBOARD {board}", *OPTIONS[options]]:
        define = rf"(?m)^(\s*)(//\s*)?#define {option.split()[0]}\b.*$"
        for config in ("Configuration.h", "Configuration_adv.h"):
            edit(config, lambda text: re.sub(define, rf"\1#define {option}", text))
    hal = "src/HAL/LINUX"
    main = Path(__file__).with_name("marlin.cpp").read_text()
    if "extern MarlinState marlin_state" in (folder / "Marlin/src/MarlinCore.h").read_text():
        main = "#define HAS_MARLIN_STATE\n" + main
    edit(f"{hal}/main.cpp", lambda _: main)
    edit(f"{hal}/timers.cpp", lambda _: "")
    if "idletask" in (folder / "Marlin" / hal / "HAL.h").read_text():
        idle = "static void idletask() { extern void motors_run(); motors_run(); }"
        edit(f"{hal}/HAL.h", lambda text: text.replace("static void idletask() {}", idle))
    else:  # before 2.0.9.4
        idle = "#define HAL_IDLETASK 1\nvoid motors_run();\ninline void HAL_idletask() { motors_run(); }\n"
        edit(f"{hal}/HAL.h", lambda text: text + idle)
    # Newer compilers have something else by the name of _Os.
    for header in ("src/core/macros.h", "src/libs/nozzle.h"):
        edit(header, lambda text: re.sub(r"(?m)^#define _Os\b.*$| _Os(?=;)", "", text))
    # Marlin's own keeps its replies until someone reads them.
    write = "size_t write(const uint8_t c) { if (host_connected) putchar(c); return 1; }"
    old = r"(?s)size_t write\((?:const )?(?:char|uint8_t) c\) \{.*?\n  \}"
    direct = "transmit_buffer.write(buffer[i])"  # what older versions do in printf
    edit(f"{hal}/include/serial.h", lambda text: re.sub(old, write, text).replace(direct, "write(buffer[i])"))
    pins = "#pragma once\n#define VALID_PIN(p) isValidPin(p)\n"
    pins += "#define DIGITAL_PIN_TO_ANALOG_PIN(p) digitalPinToAnalogIndex(p)\n"
    edit(f"{hal}/include/pinmapping.h", lambda text: text if "VALID_PIN(const" in text else pins + text)
    out = subprocess.run(["pio", "run", "-s", "-e", "linux_native"], cwd=folder, capture_output=True, text=True)
    if not program.exists():
        errors = [line for line in out.stderr.splitlines() if "error" in line]
        sys.exit(f"{name} didn't compile\n" + "\n".join(errors[:30]))
    return name, program


def settings(name, program):
    """What a user would save: the replies to M115 and M503, and the options that those leave out."""
    replies = subprocess.run([program, "--settings"], capture_output=True, text=True, timeout=20).stdout
    options = [o for o in OPTIONS[name.split("-")[1]] if o.startswith(UNSEEN)]
    if "KINEMATICS:" in replies:
        options = [o for o in options if not o.startswith(KINDS)]
    return replies + "".join(f"#define {o}\n" for o in options)


def random_limits(seed, tall):
    r = random.Random(f"limits {seed}")
    n = r.randint
    jerk, speed, accel = ((4, 14), (120, 500), (800, 9000)) if tall else ((0.2, 1), (4, 30), (80, 600))
    corner = f"X{r.uniform(4, 14):.2f} Y{r.uniform(4, 14):.2f} Z{r.uniform(*jerk):.2f} E{r.uniform(2, 9):.2f}"
    return (
        f"M203 X{n(120, 500)} Y{n(120, 500)} Z{n(*speed)} E{n(25, 120)}\n"
        f"M201 X{n(800, 9000)} Y{n(800, 9000)} Z{n(*accel)} E{n(3000, 12000)}\n"
        f"M204 P{n(500, 7000)} T{n(700, 9000)} R{n(1000, 6000)}\n"
        f"M205 {corner}\nM205 J{r.uniform(0.01, 0.08):.3f}\n"
    )


def changes(replies, tall):
    """The print, with the settings and speeds that a user would change to raise each limit."""
    across = "XYZ" if tall else "XY"
    now = "".join(f"{code}\n" for code in re.findall(r"(?m)^echo:\s*(M20[134578] .*)$", replies))
    now = now.replace(" J0.01", " J0.013")  # M503 rounds it
    classic = " J0" not in now
    edits = {
        "Print speed": now + faster(PRINT, "print"),
        "Travel speed": now + faster(PRINT, "travel"),
        "Acceleration": scale(now, M204="PT", M201=across + "E") + faster(PRINT, accel=RAISE),
        "Corner speed": scale(now, M205=across if classic else "J") + faster(PRINT, corner=RAISE),
        "Top speed": scale(now, M203=across) + PRINT,
        "Z moves": (now if tall else scale(now, M203="Z", M201="Z", M205="Z")) + faster(PRINT, "z"),
        "Retraction": scale(now, M204="R", M203="E", M207="F", M208="F") + faster(PRINT, "retraction"),
    }
    if classic:
        edits["Extruder corner speed"] = scale(now, M205="E") + PRINT
    return edits


def main():
    options = arguments(__doc__, "folders with Marlin's source")
    # The first time it runs it sets itself up, which goes wrong if several do.
    subprocess.run(["pio", "settings", "get"], capture_output=True)
    with ThreadPoolExecutor(4) as pool:
        programs = dict(pool.map(build, [(source, name) for source in options.checkouts for name in OPTIONS]))
    replies = {name: settings(name, program) for name, program in programs.items()}
    jobs = {(name, None): PRINT for name in programs}
    for name in programs:
        tall = "delta" in name or name.endswith("corexz")
        if name.endswith(("-jd", "-jerk", "-delta", "-corexz")):
            jobs.update({(name, limit): gcode for limit, gcode in changes(replies[name], tall).items()})
        for seed in range(options.random):
            jobs[name, seed] = random_limits(seed, tall) + centred(random_print(seed, advance="M900 K"))

    with tempfile.TemporaryDirectory() as scratch, ThreadPoolExecutor() as pool:
        path = lambda job: Path(scratch) / "-".join(str(part) for part in job if part is not None).replace(" ", "_")

        def ask(job):
            gcode = path(job).with_name(path(job).name + ".gcode")
            gcode.write_text(jobs[job])
            out = subprocess.run([programs[job[0]], gcode], capture_output=True, text=True, timeout=120)
            answer = json.loads(out.stdout.splitlines()[-1])
            return gcode, (answer["seconds"], answer["moves"])

        answers = dict(zip(jobs, pool.map(ask, jobs)))
        results = {}
        for name in programs:
            seconds, moves = answers[name, None][1]
            results[name] = {"seconds": seconds, "moves": moves}
            saved = {limit: seconds - t for (n, limit), (_, (t, _)) in answers.items() if n == name and isinstance(limit, str)}
            if name.endswith("-jd"):
                saved["Look-ahead"] = seconds - answers[name[:-2] + "buf32", None][1][0]
            if saved:
                results[name]["savings"] = saved
        check(DATA / "marlin", results, options.write)
        if options.write:
            (DATA / "marlin/print.gcode").write_text(PRINT)
            for name, text in replies.items():
                (DATA / f"marlin/{name}.txt").write_text(text)
        for name in programs if options.random else []:
            saved = path((name, "settings"))
            saved.write_text(replies[name])
            compare(options.tool, name, [(saved, *answers[name, seed]) for seed in range(options.random)])


if __name__ == "__main__":
    main()
