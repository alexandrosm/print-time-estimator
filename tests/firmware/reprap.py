"""Ask RepRapFirmware itself how long G-code takes, and compare with tests/data/reprap and with the tool.

This compiles its planner and move queue for this computer. The headers in tests/firmware/reprap stand in for the rest
of the firmware, and main.cpp reads the G-code and keeps the time. It needs g++ and checkouts of 3.6 or newer:

    python3 tests/firmware/reprap.py path/to/RepRapFirmware... [--random 200] [--write]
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

from shared import DATA, RAISE, arguments, check, compare, faster, random_print, scale

STAND_INS = Path(__file__).with_name("reprap")
# Headers that only have to exist, and the one here that has what they would.
FORWARD = {
    "RepRapFirmware.h": ["StepTimer.h", "DriveMovement.h", "MoveSegment.h", "Platform/Tasks.h", "GCodes/RestorePoint.h"],
    "Move.h": ["Platform/Platform.h", "Platform/PortControl.h", "Platform/RepRap.h", "GCodes/GCodes.h", "Tools/Tool.h"]
    + ["GCodes/GCodeBuffer/GCodeBuffer.h", "Endstops/EndstopsManager.h"],
}
# This one has every kind of command in it.
PRINT = random_print(1433, firmware_retraction=True, advance="M572 D0 S", size=700)
KINDS = {"delta": "M665 R105 L215 B85 H250", "corexz": "M669 K2 S50 T0.5"}


def build(folder, source, has_s_curves):
    """Compile the planner. The 6HC board's has S-curves in it, though they are off here."""
    movement = source / "src/Movement"
    read = lambda path: (movement / path).read_text(encoding="utf-8")
    folder.mkdir()
    for path in ("DDA.h", "DDARing.h", "MoveTiming.h", "MovementError.h", "MoveDebugFlags.h", "MovementProfile.h"):
        if (movement / path).exists():
            shutil.copy(movement / path, folder)
    for path in STAND_INS.iterdir():
        shutil.copy(path, folder)
    for target, names in FORWARD.items():
        for name in names:
            (folder / name).parent.mkdir(parents=True, exist_ok=True)
            (folder / name).write_text(f'#include "{"../" * name.count("/")}{target}"\n')
    shutil.copy(source / "src/GCodes/SimulationMode.h", folder / "GCodes")
    arcs = re.findall(r"(?m)^constexpr float M\w+Arc\w+ = .*$", (source / "src/Config/Configuration.h").read_text())
    (folder / "arcs.inc").write_text("\n".join(arcs) + "\n")
    # Report each move once its speeds are final.
    final = "\tif (simMode < SimulationMode::normal)"
    report = "\textern void moveIsFinal(uint32_t, uint32_t); moveIsFinal(afterPrepare.moveStartTime, clocksNeeded);\n"
    dda = read("DDA.cpp")
    assert final in dda
    (folder / "DDA.cpp").write_text(dda.replace(final, report + final, 1))
    # The queue without its object model and pausing, the description of a move, and what shared motors add to the limits.
    ring = read("DDARing.cpp").split("bool DDARing::PauseMoves")[0]
    ring = re.sub(r"(?s)// Object model table and functions.*?\nDEFINE_GET_OBJECT_MODEL_TABLE\S*", "", ring)
    (folder / "DDARing.cpp").write_text(ring)
    (folder / "RawMove.h").write_text(read("RawMove.h").split("enum class SegmentedMoveState")[0] + "#endif\n")
    kinematics = read("Kinematics/Kinematics.cpp") + read("Kinematics/CoreKinematics.cpp")
    matrix = re.search(r"(?s)(\tinverseMatrix\.Fill\(0.*?)\n\tRecalc\(\);", kinematics)[1]
    (folder / "matrix.inc").write_text(matrix.replace(".RawValue()", ""))
    limits = re.findall(r"(?ms)^void (?:Core)?Kinematics::LimitSpeedAndAcceleration.*?^}", kinematics)
    (folder / "limits.cpp").write_text('#include "Move.h"\n' + "\n".join(limits))
    sources = ["main.cpp", "DDA.cpp", "DDARing.cpp", "limits.cpp"]
    if has_s_curves:
        for name in ("DDA_3rdOrder.cpp", "MovementProfile.cpp"):
            shutil.copy(movement / name, folder)
            sources.append(name)
    flags = [f"-DSUPPORT_3RD_ORDER={int(has_s_curves)}", f"-DRRF37={int((movement / 'MovementProfile.h').exists())}"]
    command = ["g++", "-std=gnu++20", "-O2", "-w", "-fpermissive", "-I.", *flags, *sources, "-o", "planner"]
    out = subprocess.run(command, cwd=folder, capture_output=True, text=True)
    if out.returncode:
        sys.exit(f"{folder.name} didn't compile\n{out.stderr[:3000]}")
    return folder / "planner"


def random_config(seed, about):
    r = random.Random(f"config {seed}")
    n = r.randint
    kind = r.choice(["M669 K0", "M669 K1", "M669 K2", "M669 K11", "M669 K0 X1:0:0 Y1:1:0 Z0:0:1", "M665 R105 L215 B85 H250"])
    if r.random() < 0.3 and "X" not in kind:
        kind += f"\n{'M669 K3' if 'M665' in kind else kind} S{n(40, 300)} T{r.uniform(0.1, 1):.2f}"
    # With K2 the motors for Z also move X.
    speed, accel = ((6000, 30000), (800, 9000)) if "K2" in kind else ((300, 1800), (80, 600))
    lines = [
        about,
        kind,
        f"M203 X{n(6000, 30000)} Y{n(6000, 30000)} Z{n(*speed)} E{n(1500, 7200)}",
        f"M201 X{n(800, 9000)} Y{n(800, 9000)} Z{n(*accel)} E{n(800, 9000)}",
        f"M204 P{n(500, 7000)} T{n(700, 9000)}",
        f"M566 X{n(300, 900)} Y{n(300, 900)} Z{n(12, 120)} E{n(60, 1200)} P{r.choice([0, 0, 1])}",
    ]
    back = f"M207 S{r.uniform(0.4, 4):.2f} R{r.choice([0, 0.1])} F{n(1200, 4800)} Z{r.choice([0, 0.2, 0.4])}"
    lines.append(back + r.choice(["", f" T{n(900, 3600)}"]))
    if r.random() < 0.4:
        lines.append(f"M572 D0 S{r.uniform(0.02, 0.1):.3f}")
    if r.random() < 0.3:
        lines.append(f'M593 P"zvd" F{r.uniform(20, 80):.1f} S{r.uniform(0.02, 0.2):.2f}')
    if r.random() < 0.3:
        lines.append(f"M595 P{r.choice([40, 60, 100])}")
    return "\n".join(lines) + "\n"


def changes(config):
    """The config and print that a user would change to raise each limit."""
    edits = {
        "Print speed": (config, faster(PRINT, "print")),
        "Travel speed": (config, faster(PRINT, "travel")),
        "Acceleration": (scale(config, M201="XY", M204="PT"), faster(PRINT, accel=RAISE)),
        "Corner speed": (scale(config, M566="XY"), faster(PRINT, corner=RAISE)),
        "Extruder corner speed": (scale(config, M566="E"), PRINT),
        "Top speed": (scale(config, M203="XY"), PRINT),
        "Z moves": (scale(config, M203="Z", M201="Z", M566="Z"), faster(PRINT, "z")),
        "Retraction": (scale(config, M203="E", M201="E", M207="FT"), faster(PRINT, "retraction")),
        "Look-ahead": (config + ("M595 P120\n" if "6HC" in config else "M595 P80\n"), PRINT),
    }
    if " P0" in config:
        edits["Stops between moves"] = (config.replace(" P0", " P1"), PRINT)
    if "M593" in config:
        edits["Input shaper waits"] = (re.sub("(?m)^M593.*$", "", config), PRINT)
    return edits


def main():
    options = arguments(__doc__, "folders with RepRapFirmware's source")
    data = DATA / "reprap"
    with tempfile.TemporaryDirectory() as scratch, ThreadPoolExecutor() as pool:
        scratch, programs = Path(scratch), {}
        for source in options.checkouts:
            version = re.search(r'MAIN_VERSION\s+"([\d.]+)', (source / "src/Version.h").read_text())[1]
            programs[version] = build(scratch / version, source, False)
            if (source / "src/Movement/DDA_3rdOrder.cpp").exists():
                programs[f"{version}-6HC"] = build(scratch / f"{version}-6HC", source, True)

        def ask(name, job, config, gcode):
            path = scratch / f"{name}-{job}".replace(" ", "_")
            files = [path.with_name(path.name + end) for end in (".g", ".gcode", ".both")]
            for file, text in zip(files, (config, gcode, config + gcode)):
                file.write_text(text)
            answer = json.loads(subprocess.run([programs[name], files[2]], capture_output=True, text=True, timeout=60).stdout)
            return files[0], files[1], (answer["seconds"], answer["moves"])

        results = {}
        for name in programs:
            # A newer version is timed with the config of the one that was stored.
            stored = [path for path in data.glob("*.g") if path.stem.endswith("6HC") == name.endswith("6HC")]
            stored = [path for path in stored if not path.stem.endswith(tuple(KINDS))]
            config = min(stored, key=lambda path: path.stem != name).read_text()
            seconds, moves = ask(name, "print", config, PRINT)[2]
            edits = changes(config)
            times = pool.map(lambda limit: ask(name, limit, *edits[limit])[2][0], edits)
            results[name] = {"seconds": seconds, "moves": moves, "savings": {k: seconds - t for k, t in zip(edits, times)}}
            for kind, line in KINDS.items() if not name.endswith("6HC") else ():
                # The config is for CoreXY. On CoreXZ the motors for Z also move X, so they get its limits.
                other = re.sub(r"(?m)^M669 K1.*$", line, config)
                if kind == "corexz":
                    other = re.sub(r"(?m)^(M20[13] X(\d+) .* Z)\d+", r"\1\2", other)
                results[f"{name}-{kind}"] = dict(zip(("seconds", "moves"), ask(name, kind, other, PRINT)[2]))
                if options.write:
                    (data / f"{name}-{kind}.g").write_text(other)
        check(data, results, options.write)
        if options.write:
            (data / "print.gcode").write_text(PRINT)
        for name in programs if options.random else []:
            board = "Duet 3 MB6HC" if name.endswith("6HC") else "Duet 2 WiFi"
            about = f"; FIRMWARE_NAME: RepRapFirmware for {board} FIRMWARE_VERSION: {name.split('-')[0]}"
            gcode = lambda seed: random_print(seed, firmware_retraction=True, advance="M572 D0 S")
            job = lambda seed: ask(name, seed, random_config(seed, about), gcode(seed))
            compare(options.tool, name, list(pool.map(job, range(options.random))))


if __name__ == "__main__":
    main()
