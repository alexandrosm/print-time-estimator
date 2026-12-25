"""Ask Klipper itself how long G-code takes, and compare with tests/data/klipper and with the tool.

It needs Linux, Klipper's Python requirements and a checkout built for the host computer:

    cd klipper && echo CONFIG_MACH_LINUX=y > .config && make olddefconfig && make
    python3 tests/firmware/klipper.py path/to/klipper [--random 200] [--write]

The files for Kalico's limited_* kinematics are left alone, unless you copy those from its klippy/kinematics folder.
The kalico_hop file needs all of Kalico.
"""

import json
import math
import random
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from shared import DATA, RAISE, arguments, centred, check, compare, faster, random_print


# What the kinds of printers that aren't built around X, Y and Z have instead.
STEPPERS = {"delta": "abc", "rotary_delta": "abc", "winch": "abc"}
STEPPERS |= {"deltesian": ["left", "right", "y"], "polar": ["bed", "arm", "z"]}
TURNING = {("polar", "bed"), *(("rotary_delta", arm) for arm in "abc")}
PARTS = {
    "rotary_delta": "[printer]\nshoulder_radius: 100\nshoulder_height: 1200\n"
    "[stepper_a]\nupper_arm_length: 500\nlower_arm_length: 900\n",
    "winch": "[stepper_a]\nanchor_x: 0\nanchor_y: -2000\nanchor_z: -100\n"
    "[stepper_b]\nanchor_x: 2000\nanchor_y: 1000\nanchor_z: -100\n"
    "[stepper_c]\nanchor_x: -2000\nanchor_y: 1000\nanchor_z: 3000\n",
}


def kinematics_of(config):
    return re.search(r"(?m)^kinematics: (\w+)", config)[1]


def plan(klipper, config, gcode, scratch):
    """Seconds from the first move to the last and number of moves, from a Klipper process of its own."""
    kinematics = kinematics_of(config)
    pins = iter(range(100))
    pin = lambda: f"gpiochip0/gpio{next(pins)}"
    motor = lambda: f"step_pin: {pin()}\ndir_pin: {pin()}\nenable_pin: {pin()}\nmicrosteps: 16\n"
    rail = "position_endstop: -2000\nposition_min: -2000\nposition_max: 2000\n"
    hardware = "[mcu]\nserial: none\n[force_move]\nenable_force_move: True\n"
    if kinematics == "generic_cartesian":
        for axis in "xyz":
            hardware += f"[carriage {axis}]\nendstop_pin: {pin()}\n{rail}[stepper {axis}]\ncarriages: {axis}\n{motor()}"
            hardware += "rotation_distance: 40\n"
    else:
        for name in STEPPERS.get(kinematics, "xyz"):
            hardware += f"[stepper_{name}]\n{motor()}"
            hardware += "gear_ratio: 5:1\n" if (kinematics, name) in TURNING else "rotation_distance: 40\n"
            if kinematics != "winch" and name != "bed":
                sliding = kinematics in ("delta", "rotary_delta") or name in ("left", "right")
                hardware += f"endstop_pin: {pin()}\n" + ("position_endstop: 400\n" if sliding else rail)
    hardware += PARTS.get(kinematics, "") + f"[extruder]\n{motor()}rotation_distance: 40\nheater_pin: {pin()}\n"
    hardware += "sensor_type: EPCOS 100K B57560G104F\nsensor_pin: analog0\n"
    hardware += "control: watermark\nmin_temp: 0\nmax_temp: 300\n"
    scratch = Path(tempfile.mkdtemp(dir=scratch))
    (scratch / "printer.cfg").write_text(hardware + config)
    (scratch / "in.gcode").write_text("SET_KINEMATIC_POSITION X=0 Y=0 Z=0\n" + gcode)
    command = [sys.executable, __file__, "--inside", str(klipper), str(scratch)]
    # On a busy computer Klipper's threads can trip over each other, which stops it.
    for _ in range(3):
        out = subprocess.run(command, capture_output=True, text=True)
        if not out.returncode and out.stdout:
            break
    else:
        log = scratch / "log"
        sys.exit(out.stderr[-2000:] + (log.read_text()[-2000:] if log.exists() else ""))
    return json.loads(out.stdout.splitlines()[-1])


def inside(klipper, scratch):
    """Run Klipper in file output mode, and see how far the moves take the printer's clock."""
    sys.path.insert(0, f"{klipper}/klippy")
    import klippy
    import toolhead
    from extras import motion_queuing

    counts, start, end = [], None, 0.0
    flush, process = toolhead.LookAheadQueue.flush, toolhead.ToolHead._process_lookahead

    def counted(queue, lazy=False):
        moves = flush(queue, lazy)
        counts.append((sum(m.accel_t + m.cruise_t + m.decel_t for m in moves), len(moves)))
        return moves

    def timed(head, lazy=False):
        nonlocal start, end
        process(head, lazy)
        seconds, moves = counts[-1]
        if moves:
            end = head.print_time
            start = end - seconds if start is None else start

    def background(queuing, eventtime):
        # This mode's own version can empty the look-ahead queue in mid-file, which a printer never does.
        limit = queuing.need_flush_time - 1.5
        while queuing.last_step_gen_time < limit:
            queuing._advance_flush_time(0.0, min(limit, queuing.last_step_gen_time + 0.25))
        queuing.do_kick_flush_timer = True
        return queuing.reactor.NEVER

    toolhead.LookAheadQueue.flush, toolhead.ToolHead._process_lookahead = counted, timed
    motion_queuing.PrinterMotionQueuing._flush_handler_debug = background
    sys.argv = ["klippy.py", f"{scratch}/printer.cfg", "-i", f"{scratch}/in.gcode", "-o", "/dev/null"]
    sys.argv += ["-d", f"{klipper}/out/klipper.dict", "-l", f"{scratch}/log"]
    try:
        klippy.main()
    except SystemExit as stop:
        if stop.code:
            raise
    print("\n" + json.dumps((end - start, sum(moves for _, moves in counts))))


def scale(text, *keys):
    """Raise options that the config already has."""
    pattern = rf"(?m)^({'|'.join(keys)}): ([\d.]+)"
    return re.sub(pattern, lambda m: f"{m[1]}: {float(m[2]) * RAISE!r}", text)


def raise_retraction(config):
    number = lambda key: float(re.search(rf"(?m)^{key}: ([\d.]+)", config)[1])
    ratio = RAISE * 4 * number("nozzle_diameter") ** 2 / (math.pi * (number("filament_diameter") / 2) ** 2)
    limits = [f"max_extrude_only_{k}: {number(f'max_{k}') * ratio!r}\n" for k in ("velocity", "accel")]
    return config.replace("[extruder]\n", "[extruder]\n" + "".join(limits))


def changes(config, gcode):
    """The edits a user would make for each limit."""
    corner = "square_corner_velocity"
    extruder_corner = config.replace("[extruder]\n", f"[extruder]\ninstantaneous_corner_velocity: {RAISE}\n")
    no_reserve = config.replace("[printer]\n", "[printer]\nminimum_cruise_ratio: 0\n")
    # Extruder limits follow max_velocity and max_accel, so raising everything raises them twice.
    everything = scale(config, "max_velocity", "max_accel", corner, "max_z_velocity", "max_z_accel")
    everything = raise_retraction(everything).replace("[printer]\n", "[printer]\nminimum_cruise_ratio: 0\n")
    everything = everything.replace("[extruder]\n", f"[extruder]\ninstantaneous_corner_velocity: {RAISE}\n")
    kinds = ("print", "travel", "z", "retraction")
    return {
        "Print speed": (config, faster(gcode, "print")),
        "Travel speed": (config, faster(gcode, "travel")),
        "Acceleration": (scale(config, "max_accel"), faster(gcode, accel=RAISE)),
        "Corner speed": (scale(config, corner), gcode),
        "Extruder corner speed": (extruder_corner, gcode),
        "Z moves": (scale(config, "max_z_velocity", "max_z_accel"), faster(gcode, "z")),
        "Top speed": (scale(config, "max_velocity"), gcode),
        "Cruise reserve": (no_reserve, gcode),
        "Retraction": (raise_retraction(config), faster(gcode, "retraction")),
        "together": (everything, faster(gcode, *kinds, accel=RAISE)),
    }


def random_config(seed):
    r = random.Random(f"config {seed}")
    n = r.randint
    kinds = ["cartesian", "corexy", "corexz", "hybrid_corexy", "hybrid_corexz", "generic_cartesian", *STEPPERS]
    kind = r.choice(kinds)
    own = {
        "delta": "delta_radius: 300\n[stepper_a]\narm_length: 620\n",
        "deltesian": f"slow_ratio: {r.choice([0, 0.6, 3])}\n[stepper_left]\narm_length: 620\narm_x_length: 300\n",
        "polar": r.choice(["", f"max_angular_velocity: {n(1, 40)}\n"]),
    }
    # Klipper refuses options that a printer has no use for.
    z_speed = "" if kind == "winch" else f"max_z_velocity: {n(5, 40)}\n"
    z_accel = "" if kind in ("winch", "rotary_delta") else f"max_z_accel: {n(80, 1500)}\n"
    return (
        f"[printer]\nkinematics: {kind}\nmax_velocity: {n(100, 600)}\nmax_accel: {n(1500, 30000)}\n"
        f"square_corner_velocity: {r.choice([0, 1, 5, 5, 8, 15])}\nminimum_cruise_ratio: {r.choice([0, 0.5, 0.5, 0.9])}\n"
        f"{z_speed}{z_accel}{own.get(kind, '')}"
        f"[extruder]\nnozzle_diameter: 0.4\nfilament_diameter: 1.75\nmax_extrude_cross_section: 50\n"
        f"max_extrude_only_velocity: {n(25, 120)}\nmax_extrude_only_accel: {n(800, 20000)}\n"
        f"instantaneous_corner_velocity: {r.choice([0.5, 1, 1, 5])}\npressure_advance: {r.choice([0, 0.03])}\n"
        f"[gcode_arcs]\nresolution: {r.choice([0.1, 1])}\n"
        f"[firmware_retraction]\nretract_length: {r.uniform(0.4, 4):.2f}\nretract_speed: {n(20, 80)}\n"
        f"unretract_extra_length: {r.choice([0, 0.05])}\nunretract_speed: {n(15, 60)}\n"
    )


def random_job(seed):
    config = random_config(seed)
    gcode = random_print(seed, firmware_retraction=True, advance="SET_PRESSURE_ADVANCE ADVANCE=")
    if kinematics_of(config) == "polar":
        # Its bed can't jump to another angle, so it leaves the centre along X and stays well away from there.
        return config, centred(gcode, 60).replace("G1 X110.000 Y110.000 F9000", "G1 X110 F9000\nG1 Y110")
    return config, centred(gcode) if kinematics_of(config) in STEPPERS else gcode


def main():
    options = arguments(__doc__, "a folder with Klipper's source")
    klipper, data = options.checkouts[0], DATA / "klipper"
    read = lambda name: [(data / f"{name}.{kind}").read_text() for kind in ("cfg", "gcode")]
    known = lambda name: (klipper / f"klippy/kinematics/{kinematics_of(read(name)[0])}.py").exists()
    names = [path.stem for path in sorted(data.glob("*.cfg")) if path.stem != "kalico_hop" and known(path.stem)]
    jobs = {(name, None): read(name) for name in names}
    jobs.update({("sliced", limit): edit for limit, edit in changes(*read("sliced")).items()})
    with tempfile.TemporaryDirectory() as scratch, ThreadPoolExecutor() as pool:
        answers = dict(zip(jobs, pool.map(lambda job: plan(klipper, *job, scratch), jobs.values())))

        def ask(seed):
            files = [Path(scratch) / f"klipper-{seed}.{end}" for end in ("cfg", "gcode")]
            for file, text in zip(files, random_job(seed)):
                file.write_text(text)
            return *files, plan(klipper, *random_job(seed), scratch)

        if options.random:
            compare(options.tool, "klipper", list(pool.map(ask, range(options.random))))
    results = {name: dict(zip(("seconds", "moves"), answers[name, None])) for name in names}
    now = results["sliced"]["seconds"]
    results["sliced"]["savings"] = {limit: now - t for (_, limit), (t, _) in answers.items() if limit}
    check(data, results, options.write)


if __name__ == "__main__":
    inside(*sys.argv[2:]) if sys.argv[1] == "--inside" else main()
