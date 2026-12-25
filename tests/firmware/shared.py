"""What the scripts next to this one share: random prints, prints made faster the way a user would, and reports."""

import argparse
import json
import math
import random
import re
import statistics
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

DATA = Path(__file__).parents[1] / "data"
RAISE = 1.25


def random_print(seed, arcs=True, firmware_retraction=False, advance=None, size=400):
    """Slicer-like G-code: curves in short pieces, infill, travels, retractions, hops and changed limits. `advance` is
    how the firmware is told to change pressure advance, as "M900 K"."""
    r = random.Random(seed)
    relative = r.random() < 0.7
    x, y, z, e = 50.0, 50.0, 0.2, 0.0
    out = ["G90", "M83" if relative else "M82", "G92 E0", f"G1 Z{z} F600", f"G1 X{x} Y{y} F9000"]
    add = out.append

    def push(amount):
        nonlocal e
        e += amount
        return f"E{amount if relative else e:.5f}"

    def curve(speed):
        step = r.choice([0.05, 0.15, 0.3, 0.6, 1.2])
        heading, bend = r.uniform(0, math.tau), r.uniform(-0.6, 0.6) * min(1, step)
        add(f"G1 F{speed}")
        nonlocal x, y
        for _ in range(r.randint(5, 60)):
            heading += bend * r.uniform(0.5, 1.5)
            x, y = x + step * math.cos(heading), y + step * math.sin(heading)
            add(f"G1 X{x:.3f} Y{y:.3f} {push(step * 0.035)}")

    def infill(speed):
        width = r.uniform(3, 40)
        add(f"G1 F{speed}")
        nonlocal x, y
        for line in range(r.randint(3, 14)):
            x += width if line % 2 else -width
            add(f"G1 X{x:.3f} Y{y:.3f} {push(width * 0.035)}")
            y += 0.45
            add(f"G1 Y{y:.3f}" + (f" {push(0.45 * 0.035)}" if r.random() < 0.8 else ""))

    def travel(speed):
        nonlocal x, y
        back = r.uniform(0.4, 5) if r.random() < 0.75 else 0
        hop = r.choice([0, 0.2, 0.4])
        quick = firmware_retraction and back and r.random() < 0.5
        if quick:
            add("G10")
        elif back and r.random() < 0.3:
            x += 0.8  # wipe
            add(f"G1 X{x:.3f} Y{y:.3f} {push(-back * 0.4)} F{speed}")
            add(f"G1 {push(-back * 0.6)} F{r.choice([1500, 2400, 3600])}")
        elif back:
            add(f"G1 {push(-back)} F{r.choice([1500, 2400, 3600])}")
        if hop and arcs and r.random() < 0.3:
            # OrcaSlicer's spiral lift.
            add("G17")
            add(f"G{r.choice([2, 3])} Z{z + hop:.3f} I{r.uniform(-1.3, 1.3):.3f} J{r.uniform(0.1, 1.3):.3f} P1 F7200")
        elif hop:
            add(f"G1 Z{z + hop:.3f} F{r.choice([600, 1200])}")
        for _ in range(r.randint(1, 3)):
            x, y = r.uniform(20, 180), r.uniform(20, 180)
            add(f"G0 X{x:.3f} Y{y:.3f} F{r.choice([7200, 9000, 18000])}")
        if hop:
            add(f"G1 Z{z:.3f} F600")
        if quick:
            add("G11")
        elif back:
            add(f"G1 {push(back)} F{r.choice([1500, 2400])}")

    def arc(speed):
        nonlocal x, y
        size, turn = r.choice([2, 12]), r.uniform(0.2, 5) * r.choice([-1, 1])
        i, j = r.uniform(-size, size), r.uniform(-size, size)
        radius, angle = math.hypot(i, j), math.atan2(-j, -i) + turn
        x, y = x + i + radius * math.cos(angle), y + j + radius * math.sin(angle)
        length = radius * abs(turn)
        add(f"G{3 if turn > 0 else 2} X{x:.3f} Y{y:.3f} I{i:.3f} J{j:.3f} {push(length * 0.035)} F{speed}")

    while len(out) < size:
        kind, speed = r.random(), r.choice([25, 40, 60, 80, 120, 200, 300]) * 60
        if kind < 0.45:
            curve(speed)
        elif kind < 0.6:
            infill(speed)
        elif kind < 0.8:
            travel(speed)
        elif kind < 0.84:
            z += r.choice([0.1, 0.2, 0.3])
            add(f"G1 Z{z:.3f} F600")
        elif kind < 0.89:
            accel = r.randint(500, 7000)
            add(f"M204 S{accel}" if r.random() < 0.5 else f"M204 P{accel} T{r.randint(700, 9000)}")
        elif kind < 0.93 and arcs:
            arc(speed)
        elif kind < 0.95:
            changes = [f"M220 S{r.randint(50, 150)}", f"M221 S{r.randint(80, 120)}"]
            changes.append(f"M205 X{r.uniform(4, 14):.2f} Y{r.uniform(4, 14):.2f}")
            if advance:
                # PrusaSlicer writes M900 K30 for older printers. Newer ones ignore it.
                changes.append(f"{advance}{r.choice([0, 0.02, 0.05, 30 if advance == 'M900 K' else 0.08])}")
            add(r.choice(changes))
        elif kind < 0.97:
            add("M400")
        elif not relative:
            add("G92 E0")
            e = 0.0
    return "\n".join(out) + "\n"


def centred(gcode, shift=-100):
    """Move a print to around 0, 0, which is the middle of a delta's bed."""
    move = lambda m: f"{m[1]}{float(m[2]) + shift:.3f}"
    return re.sub(r"(?m)^G.*$", lambda line: re.sub(r"([XY])([-\d.]+)", move, line[0]), gcode)


def faster(gcode, *kinds, accel=1.0, corner=1.0):
    """Raise F by what each move does, M204 and M205. Written without borrowing from the tool."""
    speed, at, relative, out = 1500.0, {}, "M83" in gcode, []
    for line in gcode.splitlines():
        words = dict(re.findall(r"([A-Z])([-+.\d]+)", line.split(";")[0]))
        if re.match(r"G[0123] ", line):
            speed = float(words.get("F", speed))
            moved = {k: k in words and float(words[k]) != at.get(k, 0.0) for k in "XYZ"}
            e = float(words.get("E", 0.0 if relative else at.get("E", 0.0)))
            e -= 0.0 if relative else at.get("E", 0.0)
            at.update({k: float(words[k]) for k in "XYZE" if k in words})
            flat = moved["X"] or moved["Y"] or "I" in words
            kind = "print" if e > 0 and flat else "retraction" if e else "travel" if flat else "z"
            rest = " ".join(k + v for k, v in words.items() if k not in "GF")
            line = f"G{words['G']} {rest} F{speed * (RAISE if kind in kinds else 1.0):.9f}"
        elif line.startswith("G92"):
            at.update({k: float(v) for k, v in words.items() if k in "XYZE"})
        elif line.startswith(("M204 ", "M205 ")):
            factor = accel if words["M"] == "204" else corner
            line = f"M{words['M']} " + " ".join(f"{k}{float(v) * factor!r}" for k, v in words.items() if k != "M")
        out.append(line + "\n")
    return "".join(out)


def scale(settings, **codes):
    """Raise settings given as G-code. M201="XY" raises the X and Y of M201."""
    word = lambda m: f"{m[1]}{float(m[2]) * RAISE!r}"
    for code, letters in codes.items():
        line = lambda m: m[1] + re.sub(rf"([{letters}])([\d.]+)", word, m[2])
        settings = re.sub(rf"(?m)^({code} )(.*)$", line, settings)
    return settings


def functions(text, names):
    """The source of some functions, which all end at the first brace that isn't indented."""
    out = []
    for name in names.replace("\n", "").split("|"):
        start = text.rindex("\n", 0, text.index(name)) + 1
        out.append(text[start : text.index("\n}", start) + 2])
    return "\n\n".join(out) + "\n"


def compiled(folder, command):
    """Compile a planner, or stop with the first errors."""
    out = subprocess.run([*command, "-o", "planner"], cwd=folder, capture_output=True, text=True)
    if out.returncode:
        errors = [line for line in out.stderr.splitlines() if "error" in line or "undefined" in line]
        sys.exit(f"{folder.name} didn't compile\n" + "\n".join(errors[:30]))
    return folder / "planner"


def arguments(about, checkouts):
    """The command line of the scripts that build a firmware."""
    parser = argparse.ArgumentParser(description=about, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("checkouts", nargs="+", type=lambda p: Path(p).resolve(), help=checkouts)
    parser.add_argument("--random", type=int, default=0, metavar="N", help="also compare N random files per build")
    parser.add_argument("--write", action="store_true", help="store the new numbers")
    parser.add_argument("--tool", type=Path, default=DATA.parents[1] / "target/release/print-time-estimator")
    return parser.parse_args()


def check(folder, results, write):
    """Compare fresh times and savings with the stored ones, or replace those."""
    stored = folder / "times.json"
    old = json.loads(stored.read_text()) if stored.exists() else {}
    worst = 0.0
    for name, new in results.items():
        was = old.get(name, {})
        rows = [(new["seconds"], was.get("seconds"))]
        rows += [(new["savings"][k], was.get("savings", {}).get(k)) for k in new.get("savings", {})]
        worst = max([worst, *(abs(a - b) for a, b in rows if b is not None)])
    print(f"{len(results)} compared, largest difference from {folder.name}/times.json {worst:.6f} s")
    if write:
        stored.write_text(json.dumps({**old, **results}, indent=1) + "\n")


def compare(tool, name, jobs):
    """Plan random files with the tool too. Each job is a settings file, a G-code file, and the firmware's answer. Bambu
    Studio needs no settings, and doesn't count moves."""

    def one(job):
        settings, gcode, (seconds, moves) = job
        files = [file for file in (settings, gcode) if file]
        out = subprocess.run([tool, *files, "--json"], capture_output=True, text=True)
        if out.returncode:
            sys.exit(f"{gcode}: {out.stderr}")
        ours = json.loads(out.stdout)[0]
        return 100 * (ours["seconds"] / seconds - 1), moves not in (None, ours["moves"]), gcode.name

    with ThreadPoolExecutor() as pool:
        rows = list(pool.map(one, jobs))
    typical, (worst, _, where) = statistics.median(abs(r[0]) for r in rows), max(rows, key=lambda r: abs(r[0]))
    moves = sum(r[1] for r in rows)
    print(f"{name:20} typically {typical:.4f}%, at most {worst:+.3f}% in {where}, wrong number of moves in {moves}")


def try_printers(options, data, models, build, gcode, changes, random_file):
    """What the scripts for Prusa's firmwares do. Those need a build for each printer, which can tell its settings."""
    with tempfile.TemporaryDirectory() as scratch, ThreadPoolExecutor() as pool:
        scratch, source = Path(scratch), options.checkouts[0]
        programs = dict(zip(models, pool.map(lambda model: build(scratch / model, source, model), models)))
        replies = {model: subprocess.check_output([path, "--settings"], text=True) for model, path in programs.items()}

        def ask(model, job, text):
            path = scratch / f"{model}-{job}.gcode".replace(" ", "_")
            path.write_text(text)
            out = subprocess.run([programs[model], path], capture_output=True, text=True, timeout=120)
            answer = json.loads(out.stdout)
            return path, (answer["seconds"], answer["moves"])

        results = {}
        for model in models:
            seconds, moves = ask(model, "print", gcode)[1]
            edits = changes(replies[model])
            times = pool.map(lambda limit: ask(model, limit, edits[limit])[1][0], edits)
            savings = {limit: seconds - t for limit, t in zip(edits, times)}
            results[model] = {"seconds": seconds, "moves": moves, "savings": savings}
        check(data, results, options.write)
        if options.write:
            (data / "print.gcode").write_text(gcode)
            for model, text in replies.items():
                (data / f"{model}.txt").write_text(text)
        for model in models if options.random else []:
            saved = scratch / f"{model}.txt"
            saved.write_text(replies[model])
            job = lambda seed: (saved, *ask(model, seed, random_file(seed)))
            compare(options.tool, model, list(pool.map(job, range(options.random))))
