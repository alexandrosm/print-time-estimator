"""Ask Bambu Studio how long it thinks that G-code takes, and compare with tests/data/bambu and with the tool.

Bambu's firmware is closed, so this is as close as it gets. It compiles the part of Bambu Studio that estimates times,
for which it needs a checkout and these packages of Ubuntu 24.04:

    sudo apt install g++ libboost-all-dev libcereal-dev libcgal-dev libeigen3-dev libexpat1-dev libopencv-core-dev \\
        libpng-dev libssl-dev libtbb-dev libocct-data-exchange-dev libocct-modeling-algorithms-dev \\
        libocct-ocaf-dev libocct-visualization-dev
    python3 tests/firmware/bambu.py path/to/BambuStudio [--random 200] [--write]
"""

import os
import random
import re
import subprocess
import sys
import tempfile
import zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from shared import DATA, arguments, check, compare, random_print

SOURCES = """GCode/GCodeProcessor GCode/ThumbnailData GCodeReader PrintConfig Config utils LocalesUtils Circle
    MultiNozzleUtils ExtrusionEntity Extruder CustomGCode Preset PlaceholderParser Point Time Semver Log Flow Line
    MultiPoint Polygon Polyline Geometry BoundingBox ObjectID""".split()
INCLUDES = """. libslic3r eigen Shiny clipper clipper2/Clipper2Lib/include nlohmann fast_float libnest2d/include libigl
    admesh miniz semver ankerl earcut mcut/include qhull/src""".split()
BOOST = "log_setup log thread filesystem locale nowide iostreams regex date_time chrono atomic system".split()
VERSION = """#define SLIC3R_APP_NAME "BambuStudio"
#define SLIC3R_APP_KEY "BambuStudio"
#define SLIC3R_VERSION "{}"
#define SLIC3R_BUILD_ID "0"
#define BBL_RELEASE_TO_PUBLIC 1
#define BBL_INTERNAL_TESTING 0
"""


def build(studio, folder):
    """Compile the estimate and what it needs, without the program around it."""
    source, program = studio / "src", folder / "estimate"
    version = re.search(r'set\(SLIC3R_VERSION "(.+?)"\)', (studio / "version.inc").read_text())[1]
    (folder / "libslic3r_version.h").write_text(VERSION.format(version))
    flags = ["-O2", "-w", f"-I{folder}", *(f"-I{source / path}" for path in INCLUDES)]
    flags += ["-isystem", "/usr/include/opencascade", "-isystem", "/usr/include/opencv4", "-ffunction-sections"]
    ours = [Path(__file__).with_suffix(".cpp"), source / "semver/semver.c", source / "Shiny/ShinyManager.c"]
    files = [source / f"libslic3r/{name}.cpp" for name in SOURCES] + ours
    # Older and newer versions don't have all of these.
    files = [file for file in files if file.exists()]

    def compile(file):
        language = ["gcc"] if file.suffix == ".c" else ["g++", "-std=c++17", "-fpermissive", "-DNDEBUG"]
        command = [*language, *flags, "-c", file, "-o", folder / f"{file.stem}{file.suffix}.o"]
        return subprocess.run(command, capture_output=True, text=True)

    with ThreadPoolExecutor(os.cpu_count()) as pool:
        for result in pool.map(compile, files):
            if result.returncode:
                sys.exit("\n".join(line for line in result.stderr.splitlines() if "error" in line)[:3000])
    libraries = ["-Wl,-Bstatic", *(f"-lboost_{name}" for name in BOOST), "-Wl,-Bdynamic", "-lpthread", "-ldl"]
    command = ["g++", "-o", program, *folder.glob("*.o"), "-Wl,--gc-sections", *libraries]
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode:
        sys.exit(result.stderr[-3000:])
    return program


def random_file(seed, size=400):
    """A random print with settings and commands as in Bambu's files."""
    r = random.Random(f"bambu {seed}")
    two = r.random() < 0.4
    model = "H2D" if two else r.choice(["X1 Carbon", "P1S", "A1"])
    count = r.randint(1, 4)
    # Limits for each extruder and kind of nozzle, with a normal and a silent value for each.
    kinds = ["Standard", "High Flow"][: r.randint(1, 2)]
    rows = [(extruder, kind) for extruder in ((1, 2) if two else (1,)) for kind in kinds]
    limit = lambda low, high, digits=0: ",".join(f"{r.uniform(low, high):.{digits}f}" for _ in rows * 2)
    settings = {
        "printer_model": f"Bambu Lab {model}",
        "extruder_type": ",".join(["Direct Drive"] * (1 + two)),
        # When it reads a file, Bambu Studio takes every nozzle for this kind. The tool goes by what it says here.
        "nozzle_volume_type": ",".join(["Standard"] * (1 + two)),
        "printer_extruder_id": ",".join(str(extruder) for extruder, _ in rows),
        "printer_extruder_variant": ";".join(f'"Direct Drive {kind}"' for _, kind in rows),
        "nozzle_diameter": "0.4,0.4" if two else "0.4",
        "filament_colour": ";".join(["#FFFFFF"] * count),
        "filament_diameter": ",".join(["1.75"] * count),
        "filament_map": ",".join(str(r.randint(1, 2) if two else 1) for _ in range(count)),
        "machine_load_filament_time": r.randint(10, 40),
        "machine_unload_filament_time": r.randint(10, 40),
        "machine_switch_extruder_time": r.randint(3, 8),
        "machine_prepare_compensation_time": r.randint(100, 300),
        "machine_max_speed_x": limit(200, 1000),
        "machine_max_speed_y": limit(200, 1000),
        "machine_max_speed_z": limit(10, 30),
        "machine_max_speed_e": limit(25, 60),
        "machine_max_acceleration_x": limit(4000, 20000),
        "machine_max_acceleration_y": limit(4000, 20000),
        "machine_max_acceleration_z": limit(200, 1500),
        "machine_max_acceleration_e": limit(2000, 8000),
        "machine_max_acceleration_extruding": limit(4000, 20000),
        "machine_max_acceleration_retracting": limit(2000, 8000),
        "machine_max_jerk_x": limit(5, 15, 1),
        "machine_max_jerk_y": limit(5, 15, 1),
        "machine_max_jerk_z": limit(1, 4, 1),
        "machine_max_jerk_e": limit(1, 5, 1),
    }
    lines = random_print(seed, size=size).splitlines()
    n = r.randint
    for _ in range(size // 20):
        filament = r.randrange(count)
        levels = f"M622 J{n(0, 1)}\nG29 A X50 Y50 I30 J30\nM623"
        extra = [f"M400 S{n(1, 3)}", f"M400 P{n(50, 900)}", "M400 U1", f"G4 S{n(1, 3)}", f"G4 P{n(50, 900)}", levels]
        extra += [f"M204 P{n(500, 12000)} T{n(500, 12000)} R{n(500, 9000)}", "M221 S; push soft endstop status"]
        extra += [f"M201 X{n(3000, 20000)} Y{n(3000, 20000)} Z{n(100, 1500)} E{n(1000, 8000)}"]
        extra += [f"M203 X{n(200, 900)} Y{n(200, 900)} Z{n(10, 30)} E{n(20, 60)}", f"M205 X{n(5, 15)} Z{n(1, 4)}"]
        extra += [f"M620 S{filament}A\nT{filament}\nM621 S{filament}A", f"M191 S{n(30, 60)}", "G28 X"]
        lines.insert(n(5, len(lines)), r.choice(extra))
    config = "".join(f"; {key} = {value}\n" for key, value in settings.items())
    # It wants at least 80 settings, or it takes the file for broken.
    config += "; layer_height = 0.2\n" * 80
    header = "; HEADER_BLOCK_START\n; BambuStudio 02.09.02.65\n; HEADER_BLOCK_END\n\n"
    blocks = f"; CONFIG_BLOCK_START\n{config}; CONFIG_BLOCK_END\n\n; EXECUTABLE_BLOCK_START\n"
    return header + blocks + "\n".join(lines) + "\n; EXECUTABLE_BLOCK_END\n"


def main():
    options = arguments(__doc__, "a folder with Bambu Studio's source")
    with tempfile.TemporaryDirectory() as scratch, ThreadPoolExecutor() as pool:
        program = build(options.checkouts[0], Path(scratch))

        def ask(seed, size=400):
            gcode = Path(scratch) / f"bambu-{seed}.gcode"
            gcode.write_text(random_file(seed, size))
            out = subprocess.run([program, gcode], capture_output=True, text=True, check=True)
            return None, gcode, (float(out.stdout), None)

        if options.random:
            compare(options.tool, "bambu", list(pool.map(ask, range(options.random))))
        # This one has every kind of command in it.
        _, gcode, (seconds, _) = ask(351, size=600)
        if options.write:
            (DATA / "bambu").mkdir(exist_ok=True)
            (DATA / "bambu/print.gcode").write_text(gcode.read_text())
            # The way that Bambu Studio exports it
            with zipfile.ZipFile(DATA / "bambu/print.gcode.3mf", "w", zipfile.ZIP_DEFLATED) as file:
                file.writestr("Metadata/plate_1.gcode", gcode.read_text())
        check(DATA / "bambu", {"print": {"seconds": seconds}}, options.write)


if __name__ == "__main__":
    main()
