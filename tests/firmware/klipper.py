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


def kinematics_of(config):
    return re.search(r"(?m)^kinematics: (\w+)", config)[1]


def plan(klipper, config, gcode, scratch):
    """Seconds of motion and number of moves, from a Klipper process of its own."""
    kinematics = kinematics_of(config)
    pins = iter(range(100))
    pin = lambda: f"gpiochip0/gpio{next(pins)}"
    motor = lambda: f"step_pin: {pin()}\ndir_pin: {pin()}\nenable_pin: {pin()}\nmicrosteps: 16\nrotation_distance: 40\n"
    rail = "position_endstop: -2000\nposition_min: -2000\nposition_max: 2000\n"
    hardware = "[mcu]\nserial: none\n[force_move]\nenable_force_move: True\n"
    if kinematics == "generic_cartesian":
        for axis in "xyz":
            hardware += f"[carriage {axis}]\nendstop_pin: {pin()}\n{rail}[stepper {axis}]\ncarriages: {axis}\n{motor()}"
    else:
        for axis in "abc" if kinematics == "delta" else "xyz":
            hardware += f"[stepper_{axis}]\nendstop_pin: {pin()}\n{motor()}"
            hardware += "position_endstop: 400\n" if kinematics == "delta" else rail
    hardware += f"[extruder]\n{motor()}heater_pin: {pin()}\nsensor_type: EPCOS 100K B57560G104F\nsensor_pin: analog0\n"
    hardware += "control: watermark\nmin_temp: 0\nmax_temp: 300\n"
    scratch = Path(tempfile.mkdtemp(dir=scratch))
    (scratch / "printer.cfg").write_text(hardware + config)
    (scratch / "in.gcode").write_text("SET_KINEMATIC_POSITION X=0 Y=0 Z=0\n" + gcode)
    command = [sys.executable, __file__, "--inside", str(klipper), str(scratch)]
    out = subprocess.run(command, capture_output=True, text=True)
    if out.returncode or not out.stdout:
        log = scratch / "log"
        sys.exit(out.stderr[-2000:] + (log.read_text()[-2000:] if log.exists() else ""))
    seconds, moves = json.loads(out.stdout.splitlines()[-1])
    return seconds + sum(float(ms) / 1000 for ms in re.findall(r"(?mi)^G4 P(\d+)", gcode)), moves


def inside(klipper, scratch):
    """Run Klipper in file output mode, adding up the moves it plans."""
    sys.path.insert(0, f"{klipper}/klippy")
    import klippy
    import toolhead
    from extras import motion_queuing

    total = [0.0, 0]
    flush = toolhead.LookAheadQueue.flush

    def counted(queue, lazy=False):
        moves = flush(queue, lazy)
        total[0] += sum(m.accel_t + m.cruise_t + m.decel_t for m in moves)
        total[1] += len(moves)
        return moves

    def background(queuing, eventtime):
        # This mode's own version can empty the look-ahead queue in mid-file, which a printer never does.
        limit = queuing.need_flush_time - 1.5
        while queuing.last_step_gen_time < limit:
            queuing._advance_flush_time(0.0, min(limit, queuing.last_step_gen_time + 0.25))
        queuing.do_kick_flush_timer = True
        return queuing.reactor.NEVER

    toolhead.LookAheadQueue.flush = counted
    motion_queuing.PrinterMotionQueuing._flush_handler_debug = background
    sys.argv = ["klippy.py", f"{scratch}/printer.cfg", "-i", f"{scratch}/in.gcode", "-o", "/dev/null"]
    sys.argv += ["-d", f"{klipper}/out/klipper.dict", "-l", f"{scratch}/log"]
    try:
        klippy.main()
    except SystemExit as stop:
        if stop.code:
            raise
    print("\n" + json.dumps(total))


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
    kinds = ["cartesian", "corexy", "corexz", "hybrid_corexy", "hybrid_corexz", "generic_cartesian", "delta"]
    kind = r.choice(kinds)
    towers = "delta_radius: 300\n[stepper_a]\narm_length: 620\n" if kind == "delta" else ""
    return (
        f"[printer]\nkinematics: {kind}\nmax_velocity: {n(100, 600)}\nmax_accel: {n(1500, 30000)}\n"
        f"square_corner_velocity: {r.choice([0, 1, 5, 5, 8, 15])}\nminimum_cruise_ratio: {r.choice([0, 0.5, 0.5, 0.9])}\n"
        f"max_z_velocity: {n(5, 40)}\nmax_z_accel: {n(80, 1500)}\n{towers}"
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
    return config, centred(gcode) if kinematics_of(config) == "delta" else gcode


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
