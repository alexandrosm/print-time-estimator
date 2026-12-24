"""Ask the Klipper of Creality's K1 and Snapmaker's U1 how long G-code takes, and compare with tests/data/old_klipper
and with the tool.

Both are older than what klipper.py can run. This takes their planner's classes by themselves, so nothing gets built:

    python3 tests/firmware/old_klipper.py path/to/K1_Series_Klipper path/to/u1-klipper [--random 200] [--write]
"""

import logging
import math
import random
import re
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from shared import DATA, arguments, check, compare, random_print

# This one has every kind of command in it.
PRINT = random_print(84, arcs=False, size=600)


def load(klipper):
    """The classes that plan moves, and only the methods of the others that limit them."""
    read = lambda path: (klipper / "klippy" / path).read_text()
    toolhead, names = read("toolhead.py"), {"math": math, "logging": logging, "Z_JUNCTION_MIN_Z_MOVE": 0.1}
    end = re.search(r"(?m)^(BUFFER_TIME_LOW|MIN_KIN_TIME) = ", toolhead).start()
    exec(toolhead[toolhead.index("# Class to track each move request") : end], names)
    for name, text, methods in (
        ("Toolhead", toolhead, ["_calc_junction_deviation"]),
        ("Extruder", read("kinematics/extruder.py"), ["check_move", "calc_junction"]),
        ("CoreXY", read("kinematics/corexy.py"), ["check_move"]),
    ):
        end = r"(?=\n    (?:def|cmd_)|\nclass |\ndef )"
        found = [re.search(rf"(?s)\n    def {method}\(.*?{end}", text)[0] for method in methods]
        exec(f"class {name}:{''.join(found)}\n", names)
    return names


def plan(klipper, config, gcode):
    """Seconds of motion and number of moves."""
    names, moves = load(klipper), []

    def option(key):
        found = re.search(rf"(?m)^{key}: (.*)$", config)
        return found and float(found[1])

    def make(name, **values):
        made = names[name]()
        vars(made).update(values)
        return made

    extruder = make(
        "Extruder",
        max_e_velocity=option("max_extrude_only_velocity"),
        max_e_accel=option("max_extrude_only_accel"),
        instant_corner_v=1.0,
        max_e_dist=1e9,
        max_extrude_ratio=1e9,
        heater=type("Heater", (), {"can_extrude": True}),
    )
    corexy = make(
        "CoreXY",
        max_z_velocity=option("max_z_velocity"),
        max_z_accel=option("max_z_accel"),
        limits=[(-1e9, 1e9)] * 3,
        ignore_check_move_limit=False,
        _check_endstops=lambda move: None,
    )
    same = ("max_velocity", "max_accel", "square_corner_velocity", "z_junction_dv", "z_junction_min_dz")
    toolhead = make(
        "Toolhead",
        **{key: option(key) for key in same},
        z_junction_dv_enable="z_junction_dv_enable: True" in config,
        requested_accel_to_decel=option("max_accel_to_decel"),
        min_cruise_ratio=0.5,
        extruder=extruder,
        print_file_line=None,
        is_calibrating_flow=False,
        _process_moves=moves.extend,
    )
    toolhead._calc_junction_deviation()
    queue = names.get("LookAheadQueue", names.get("MoveQueue"))(toolhead)

    at, e, speed, speed_factor, flow_factor, relative = [0.0] * 4, 0.0, 25.0, 1.0, 1.0, False
    for line in gcode.splitlines():
        code, words = line.split()[0], {k: float(v) for k, v in re.findall(r"([A-Z_]+)=?([-.\d]+)", line)}
        if code in ("G0", "G1"):
            to = [words.get(axis, now) for axis, now in zip("XYZ", at)] + [at[3]]
            if "E" in words:
                push = words["E"] - (0.0 if relative else e)
                e, to[3] = e + push, to[3] + push * flow_factor
            speed = words["F"] / 60 if "F" in words else speed
            move = names["Move"](toolhead, at, to, speed * speed_factor)
            if move.move_d:
                if move.is_kinematic_move:
                    corexy.check_move(move)
                if move.axes_d[3]:
                    extruder.check_move(move)
                at = list(move.end_pos)
                queue.add_move(move)
        elif code in ("M82", "M83"):
            relative = code == "M83"
        elif code == "G92":
            e = 0.0
        elif code == "M220":
            speed_factor = words["S"] / 100
        elif code == "M221":
            flow_factor = words["S"] / 100
        elif code == "M204":
            toolhead.max_accel = words["S"] if "S" in words else min(words["P"], words["T"])
            toolhead._calc_junction_deviation()
        elif code == "M400":
            queue.flush()
        elif code == "SET_Z_JUNCTION_DV":
            toolhead.z_junction_dv, toolhead.z_junction_dv_enable = words["DV"], bool(words["ENABLE"])
    queue.flush()
    return sum(m.accel_t + m.cruise_t + m.decel_t for m in moves), len(moves)


def random_config(seed, name):
    r = random.Random(f"config {seed}")
    n = r.randint
    own = f"max_accel_to_decel: {n(1500, 20000)}\n"
    if name == "snapmaker-u1":
        on, change, least = r.random() < 0.6, r.uniform(0.2, 8), r.choice([0, 0.1, 0.25])
        own = f"z_junction_dv_enable: {on}\nz_junction_dv: {change:.2f}\nz_junction_min_dz: {least}\n"
    return (
        f"[printer]\nkinematics: corexy\nmax_velocity: {n(150, 600)}\nmax_accel: {n(2000, 20000)}\n"
        f"square_corner_velocity: {r.uniform(3, 12):.2f}\nmax_z_velocity: {n(5, 40)}\nmax_z_accel: {n(100, 800)}\n{own}"
        f"[extruder]\nnozzle_diameter: 0.4\nfilament_diameter: 1.75\n"
        f"max_extrude_only_velocity: {n(40, 150)}\nmax_extrude_only_accel: {n(1000, 10000)}\n"
    )


def with_z_corners(gcode):
    """Change the U1's limit halfway."""
    half = gcode.index("\n", len(gcode) // 2) + 1
    return gcode[:half] + "SET_Z_JUNCTION_DV DV=2.5 ENABLE=1\n" + gcode[half:]


def main():
    options = arguments(__doc__, "folders with the source of their Klipper")
    data, results = DATA / "old_klipper", {}
    for klipper in options.checkouts:
        name = "snapmaker-u1" if "z_junction_dv" in (klipper / "klippy/toolhead.py").read_text() else "creality-k1"
        prepare = with_z_corners if name == "snapmaker-u1" else str
        config, gcode = random_config(8, name), prepare(PRINT)
        results[name] = dict(zip(("seconds", "moves"), plan(klipper, config, gcode)))
        if options.write:
            (data / f"{name}.cfg").write_text(config)
            (data / f"{name}.gcode").write_text(gcode)
        if options.random:
            with tempfile.TemporaryDirectory() as scratch, ProcessPoolExecutor() as pool:
                configs = [random_config(seed, name) for seed in range(options.random)]
                prints = [prepare(random_print(seed, arcs=False)) for seed in range(options.random)]
                answers = pool.map(plan, [klipper] * options.random, configs, prints)
                jobs = []
                for seed, (config, gcode, answer) in enumerate(zip(configs, prints, answers)):
                    files = [Path(scratch) / f"{name}-{seed}.{kind}" for kind in ("cfg", "gcode")]
                    for file, text in zip(files, (config, gcode)):
                        file.write_text(text)
                    jobs.append((*files, answer))
                compare(options.tool, name, jobs)
    check(data, results, options.write)


if __name__ == "__main__":
    main()
