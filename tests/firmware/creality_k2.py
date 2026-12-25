"""Ask the Klipper of Creality's K2 how long G-code takes, and compare with tests/data/creality_k2 and with the tool.

The K2 plans moves in klippy/mymodule/mymovie.cpython-39.so, which is only published compiled for its ARM processor.
This runs it, and the Python around it, in the printer's own Python 3.9 with qemu. The folder with the printer's files
comes from a copy of its firmware, and only Python and its libraries get used from there:

    python3 tests/firmware/creality_k2.py path/to/K2_Series_Klipper path/to/root [--random 200] [--write]

qemu-arm-static has to be on the PATH, or in $QEMU.
"""

import configparser
import contextlib
import importlib
import json
import logging
import os
import random
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from shared import DATA, arguments, check, compare, random_print

# These have every kind of command that the K2 reads in them.
COMMANDS = {"firmware_retraction": True, "advance": "SET_PRESSURE_ADVANCE ADVANCE="}


def plan(klipper, root, config, gcode, scratch):
    """Seconds of motion and number of moves, from a process of its own."""
    folder = Path(tempfile.mkdtemp(dir=scratch))
    (folder / "printer.cfg").write_text(config)
    (folder / "in.gcode").write_text(gcode)
    python = [os.environ.get("QEMU", "qemu-arm-static"), "-L", root, f"{root}/usr/bin/python3.9"]
    command = [*python, __file__, "--inside", klipper, folder]
    # Without a compiler on the PATH, klippy/chelper keeps the c_helper.so that came with it.
    environment = {"PATH": "/nowhere", "PYTHONDONTWRITEBYTECODE": "1", "OPENBLAS_NUM_THREADS": "1"}
    out = subprocess.run([str(part) for part in command], capture_output=True, text=True, env=environment)
    if out.returncode or not out.stdout:
        sys.exit(out.stderr[-3000:])
    answer = json.loads(out.stdout.splitlines()[-1])
    return answer["seconds"], answer["moves"]


class Anything:
    """Stands in for the parts of the printer that don't plan moves."""

    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        return lambda *args, **options: None


class Printer:
    config_error = command_error = configparser.Error

    def __init__(self):
        self.objects, self.handlers = {}, {}

    def lookup_object(self, name, default=configparser.Error):
        if name not in self.objects and default is configparser.Error:
            raise default(f"no {name}")
        return self.objects.get(name, default)

    def lookup_objects(self, module=None):
        return [(name, self.objects[name]) for name in self.objects if name == module]

    def load_object(self, config, name, default=None):
        if name not in self.objects:
            real = name in ("gcode_move", "gcode_arcs", "firmware_retraction", "bed_mesh")
            load = lambda: importlib.import_module(f"extras.{name}").load_config(config.getsection(name))
            self.objects[name] = load() if real else Anything()
        return self.objects[name]

    def register_event_handler(self, event, handler):
        self.handlers.setdefault(event, []).append(handler)

    def send_event(self, event, *args):
        return [handler(*args) for handler in self.handlers.get(event, [])]

    def get_reactor(self):
        return self.objects["reactor"]

    def get_start_args(self):
        return {}

    def set_rollover_info(self, *args):
        pass

    def invoke_shutdown(self, message):
        raise RuntimeError(message)


def inside(klipper, folder):
    """Run the K2's gcode.py, gcode_move.py, toolhead.py, corexy.py, extruder.py and mymovie on one file."""
    said, sys.stdout = sys.stdout, open(os.devnull, "w")
    sys.path.insert(0, f"{klipper}/klippy")
    import chelper
    import configfile
    import gcode
    import numpy
    import stepper
    import toolhead
    from kinematics import extruder

    assert not chelper.should_compile, "this would replace the printer's c_helper.so"
    logging.disable(logging.CRITICAL)

    class Reactor(Anything):
        NOW, NEVER = 0.0, 9999999999999999.0
        monotonic = staticmethod(lambda: 0.0)
        mutex = staticmethod(contextlib.nullcontext)

    class Mcu(Anything):
        is_fileoutput = staticmethod(lambda: True)
        estimated_print_time = staticmethod(lambda eventtime: 0.0)

    class Rail(Anything):
        get_steppers = staticmethod(list)
        get_range = staticmethod(lambda: (-5000.0, 5000.0))

    class Heater(Anything):
        can_extrude = True
        # As in klippy/extras/heaters.py. mymovie looks here to see if the nozzle is hot.
        info_array = numpy.array([1], dtype=int)
        info_array_addr_int = info_array.ctypes.data

    class Heaters(Anything):
        setup_heater = staticmethod(lambda config, gcode_id: Heater())

    class Macro:
        qmode_flag = 0

    class Stepper(Anything):
        """The extruder's motor, so that pressure advance is there."""

        def __init__(self, config):
            pass

        def set_trapq(self, trapq):
            self.trapq = trapq

        def get_trapq(self):
            return self.trapq

    stepper.LookupMultiRail = lambda config: Rail()
    stepper.PrinterStepper = Stepper
    # When moves start and end on the printer's clock, which goes on while it waits, and how many at a time.
    times = []
    process = toolhead.ToolHead._process_moves

    def counted(head, queued):
        append = head.trapq_append_from_moveq

        def timed(kinematic, extruder, start, data, number):
            answer = append(kinematic, extruder, start, data, number)
            times.append((start, answer.next_move_time, number))
            return answer

        head.trapq_append_from_moveq = timed
        process(head, queued)
        head.trapq_append_from_moveq = append

    toolhead.ToolHead._process_moves = counted

    settings = configparser.RawConfigParser(strict=False, inline_comment_prefixes=(";", "#"))
    # What SAVE_CONFIG wrote sits behind this mark, the bed mesh among it.
    saved = re.sub(r"(?m)^#\*# (<-|DO NOT).*", "", Path(folder, "printer.cfg").read_text())
    settings.read_string(re.sub(r"(?m)^#\*# ?", "", saved))
    printer = Printer()
    section = lambda name: configfile.ConfigWrapper(printer, settings, {}, name)
    parts = {"reactor": Reactor(), "mcu": Mcu(), "heaters": Heaters(), "custom_macro": Macro()}
    printer.objects.update(parts, print_stats=Anything(), webhooks=Anything())
    printer.objects["gcode"] = commands = gcode.GCodeDispatch(printer)
    printer.objects["toolhead"] = head = toolhead.ToolHead(section("printer"))
    head.z_pos_filepath = f"{folder}/z_pos.json"
    printer.objects["extruder"] = extruder.PrinterExtruder(section("extruder"), 0)
    for name in ("gcode_arcs", "firmware_retraction", "bed_mesh"):
        if settings.has_section(name):
            printer.load_object(section("printer"), name)
    for event in ("klippy:connect", "klippy:ready"):
        printer.send_event(event)
    head.set_position([0.0, 0.0, 0.0, 0.0], homing_axes=(0, 1, 2))
    printer.objects["gcode_move"].reset_last_position()
    for line in Path(folder, "in.gcode").read_text().splitlines():
        commands.run_script(line)
    head.get_last_move_time()
    seconds, moves = times[-1][1] - times[0][0], sum(number for _, _, number in times)
    print(json.dumps({"seconds": seconds, "moves": moves}), file=said)
    said.flush()
    # The compiled module holds on to moves that Python has let go of, and can crash while Python closes.
    os._exit(0)


def random_config(seed, new):
    """`new` is for firmware from 2026, where [gcode_arcs] has other options and [printer] one more."""
    r = random.Random(f"config {seed}")
    n = r.randint
    arcs, reserve = f"resolution: {r.choice([1, 0.1])}\n", f"max_accel_to_decel: {n(1500, 30000)}\n"
    if new:
        arcs = f"resolution: {r.choice([0.012, 0.012, 0.004, 0.03])}\n"
        if r.random() < 0.3:
            arcs += f"max_mm_per_arc_segment: {r.uniform(0.5, 3):.2f}\nmin_mm_per_arc_segment: {r.uniform(0.05, 0.4):.2f}\n"
        if r.random() < 0.3:
            reserve = f"min_cruise_ratio: {r.uniform(0, 0.9):.2f}\n"
    # The K2 leaves these two out, so that they follow max_velocity and max_accel.
    limits = f"max_extrude_only_velocity: {n(40, 150)}\nmax_extrude_only_accel: {n(1000, 10000)}\n"
    return (
        f"[printer]\nkinematics: corexy\nmax_velocity: {n(150, 1000)}\nmax_accel: {n(2000, 30000)}\n"
        f"{reserve}square_corner_velocity: {r.choice([5, 10, r.uniform(1, 15)]):.2f}\n"
        f"max_z_velocity: {n(5, 40)}\nmax_z_accel: {n(80, 1000)}\n"
        f"[extruder]\nnozzle_diameter: 0.4\nfilament_diameter: 1.75\nmax_extrude_cross_section: 100\n"
        f"max_extrude_only_distance: 1000\nrotation_distance: 6.9\n{r.choice(['', limits])}"
        f"instantaneous_corner_velocity: {r.choice([1, 1, 0.5, 5])}\n"
        f"pressure_advance: {r.choice([0, 0.038])}\npressure_advance_smooth_time: 0.038\n"
        f"[gcode_arcs]\n{arcs}"
        f"[firmware_retraction]\nretract_length: {r.uniform(0.4, 4):.2f}\nretract_speed: {n(20, 80)}\n"
        f"unretract_extra_length: {r.choice([0, 0.05])}\nunretract_speed: {n(15, 60)}\n"
    )


def with_limits(seed, new):
    """A random print that also changes its limits the way Creality's slicer does."""
    r = random.Random(f"limits {seed}")
    lines = random_print(seed, **COMMANDS).splitlines(keepends=True)
    # The clock would count the wait there, which the tool leaves out.
    lines = [line for line in lines if line != "M400\n"]
    for _ in range(8):
        accel = r.randint(500, 20000)
        limits = [f"ACCEL={accel} ACCEL_TO_DECEL={accel}", f"SQUARE_CORNER_VELOCITY={r.choice([8, 12, 100])}"]
        limits += [f"ACCEL={accel}", f"VELOCITY={r.randint(100, 800)}"]
        limits += [f"MIN_CRUISE_RATIO={r.uniform(0, 0.9):.2f}"] * new
        lines.insert(r.randint(5, len(lines)), f"SET_VELOCITY_LIMIT {r.choice(limits)}\n")
    return "".join(lines)


def main():
    options = arguments(__doc__, "Creality's source, and a folder with the printer's files")
    (klipper, root), data = options.checkouts, DATA / "creality_k2"
    new = "min_mm_per_arc_segment" in (klipper / "klippy/extras/gcode_arcs.py").read_text()
    name = "since-2026" if new else "before-2026"
    with tempfile.TemporaryDirectory() as scratch, ThreadPoolExecutor() as pool:

        def ask(seed):
            files = [Path(scratch) / f"k2-{seed}.{end}" for end in ("cfg", "gcode")]
            for file, text in zip(files, (random_config(seed, new), with_limits(seed, new))):
                file.write_text(text)
            return *files, plan(klipper, root, *(file.read_text() for file in files), scratch)

        # These files have all of those.
        config, gcode = random_config(8, new), with_limits(1901 if new else 7193, new)
        results = {name: dict(zip(("seconds", "moves"), plan(klipper, root, config, gcode, scratch)))}
        if options.write:
            data.mkdir(exist_ok=True)
            (data / f"{name}.cfg").write_text(config)
            (data / f"{name}.gcode").write_text(gcode)
        if options.random:
            compare(options.tool, name, list(pool.map(ask, range(options.random))))
    check(data, results, options.write)


if __name__ == "__main__":
    inside(*sys.argv[2:]) if sys.argv[1:2] == ["--inside"] else main()
