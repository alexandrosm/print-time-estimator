# print-time-estimator

Shows which limit is costing a 3D print time, and how much raising it would save. It works for printers running
Klipper, Kalico, Marlin 2, RepRapFirmware 3 and Prusa's own firmware, and for Bambu Lab's printers.

It plans your G-code the way your printer's firmware does, then plans it again with each limit raised. It runs on your
computer and never contacts the printer.

```
$ print-time-estimator printer.cfg benchy.gcode
benchy.gcode
47m 27s of planned motion on a corexy printer running Klipper

Raising one limit by 25% would save:
  Acceleration            2m 39s    5.6%   max_accel, and accelerations in the slicer
  Print speed             2m 07s    4.4%   speeds in the slicer
  Corner speed            1m 05s    2.3%   square_corner_velocity, and jerk in the slicer
  Cruise reserve          1m 02s    2.2%   minimum_cruise_ratio set to 0
  Retraction               40.9s    1.4%   retraction speed, max_extrude_only_velocity and _accel
  Z moves                  32.7s    1.1%   max_z_velocity, max_z_accel and Z speed in the slicer
  Top speed                 1.1s    0.0%   max_velocity
  Extruder corner speed     0.6s    0.0%   instantaneous_corner_velocity
  All of them together    8m 11s   17.2%
  Nothing to gain from travel speed.

Printing peaks at 12 mm³/s. Raising print speed would take that to 15.

Where the time goes         time   share   set mm/s   average  at set speed
  Inner wall             12m 06s   25.5%        117        73           34%
  Outer wall              9m 53s   20.8%         77        55           44%
  Retraction and wipes    6m 39s   14.0%
  ...
```

This boat was sliced with OrcaSlicer's stock Voron 2.4 profile. Faster travel would gain nothing, because the
printer never gets near the travel speed that is already set. In the second table, "set" is the speed the slicer
asked for, and the last column is how much of the time the printer reaches it.

It shows what a higher limit would save, not whether your printer can take it.

## Install

Download it, unpack it, and run it from a terminal. It is a single program that needs nothing else.

| | |
| --- | --- |
| Windows | [print-time-estimator-windows.zip](https://github.com/alexandrosm/print-time-estimator/releases/latest/download/print-time-estimator-windows.zip) |
| Mac | [print-time-estimator-mac.tar.gz](https://github.com/alexandrosm/print-time-estimator/releases/latest/download/print-time-estimator-mac.tar.gz) |
| Linux | [print-time-estimator-linux.tar.gz](https://github.com/alexandrosm/print-time-estimator/releases/latest/download/print-time-estimator-linux.tar.gz) |
| Raspberry Pi | [print-time-estimator-raspberry-pi.tar.gz](https://github.com/alexandrosm/print-time-estimator/releases/latest/download/print-time-estimator-raspberry-pi.tar.gz) |
| Raspberry Pi with a 32-bit system | [print-time-estimator-raspberry-pi-32bit.tar.gz](https://github.com/alexandrosm/print-time-estimator/releases/latest/download/print-time-estimator-raspberry-pi-32bit.tar.gz) |

macOS refuses programs it doesn't know when a browser downloaded them. To allow this one, run
`xattr -d com.apple.quarantine print-time-estimator` in its folder.

You can also build it yourself with [Rust](https://rustup.rs) 1.75 or newer:

```
cargo install --git https://github.com/alexandrosm/print-time-estimator
```

## Use

```
print-time-estimator [PRINTER] FILE.gcode... [--raise PERCENT] [--json]
```

`PRINTER` is a file with your printer's settings. The tool recognises the firmware from it. For a Prusa its name will
do, and a Bambu needs nothing.

| Firmware | `PRINTER` |
| --- | --- |
| Klipper, Kalico | `klippy.log`, or `printer.cfg` with any files it includes next to it |
| Marlin | a text file with the printer's replies to `M115` and `M503` |
| RepRapFirmware | `config.g`, in a copy of the SD card's folders if it runs other files with `M98` |
| Prusa | its name, such as `MK4S` or `"CORE One"`, or a text file as for Marlin |
| Bambu Lab | nothing, because the G-code has the settings in it |

- `FILE.gcode` can also be Prusa's binary `.bgcode`, or a `.gcode.3mf` with any number of plates.
- `--raise PERCENT` sets how much to raise each limit by. The default is 25.
- `--json` prints JSON instead of text.

**Klipper:** `klippy.log` is the better choice. It has the whole config in it, and it says which version you have. The
rules for short moves changed in March 2024, and with only a `printer.cfg` the tool goes by the newest ones. You can
download the log in Mainsail and in Fluidd.

**Marlin:** some things are only known when the firmware is built. The tool knows them for many printers and builds by
their reply to `M115`. If yours isn't one of them, copy these lines from `Configuration.h` and `Configuration_adv.h`
into the text file, as far as they are there and not commented out:

```
#define COREXY                       (or COREXZ, MARKFORGED_XY and so on, only needed before 2.1.3)
#define JUNCTION_DEVIATION_MM 0.01   (M503 rounds it)
#define BLOCK_BUFFER_SIZE 32         (16 is assumed)
#define MIN_STEPS_PER_SEGMENT 4      (6 is assumed)
#define S_CURVE_ACCELERATION
#define ADAPTIVE_STEP_SMOOTHING
```

**RepRapFirmware:** the tool assumes version 3.7, and a board with a queue of 40 moves unless a comment in `config.g`
says it is a 6HC or 6XD. To be sure, paste the printer's reply to `M115` into the file as a comment.

**Prusa:** most limits are built into the firmware, and the start of your slicer's G-code sets the rest. In stealth
mode the limits are lower. To plan for that, put a line `M9150` at the top of the G-code, or `M915` for an MK3. If your
MK4, XL, iX or CORE One has firmware older than 6.5.1, use the text file instead of the name. Those versions take
corners in another way.

**Bambu Lab:** the firmware is closed, so this goes by the rules that Bambu Studio estimates times with, and gets the
same times. The savings are what that estimate would drop by. Only Bambu knows whether a printer goes along with a limit
that you raise.

## What it supports

| Firmware | Printers |
| --- | --- |
| Klipper, Kalico | all kinds: Cartesian, CoreXY, CoreXZ, their hybrids, delta, deltesian, polar, rotary delta and winch |
| Marlin 2 | Cartesian, CoreXY, CoreXZ, Markforged and delta |
| RepRapFirmware 3 | Cartesian, CoreXY, CoreXZ, Markforged and delta |
| Prusa | the MINI, the MK2.5 to the MK4S, the XL, the iX, the CORE One and the CORE One L |
| Bambu Lab | all that Bambu Studio knows |

- **Makers' own Klippers:** Creality's K1 and K2 and Snapmaker's U1 plan some moves in their own way, which the tool
  copies. Creality changed the K2's in early 2026, and it knows both.
- **Makers' own Marlins:** nearly all makers left Marlin's planning alone, but put in version numbers of their own. The
  tool knows those of Creality, Anycubic, Artillery, Sovol, Voxelab, FLSUN and others, and shows which official version
  they plan like. For one that it doesn't know you get a warning.
- **Marlin 1** is read as 2.0, with a warning.
- **Not supported:** Snapmaker's J1 and Artisan, and AnkerMake's printers. They plan in ways of their own.

## How accurate it is

Each planner was compared with the firmware's own code, run on a computer, using random files with the kinds of moves
that slicers make.

| Firmware | Random files | Typical difference | Largest |
| --- | --- | --- | --- |
| Klipper, December 2026 | 200 | none | none |
| Klipper on the Creality K1 and Snapmaker U1 | 400 | none | 0.001% |
| Klipper on the Creality K2, before and since its change | 400 | none | 0.02% |
| Marlin, ten versions from 2.0.0 to 2.1.3, in up to 13 builds each | 13400 | 0.002% | 0.25% |
| Marlins as makers and others published them, 89 builds | 5340 | 0.001% | 1.3% |
| RepRapFirmware 3.6.4 and 3.7.1 | 600 | none | 0.08% |
| Prusa 3.14.1, for the MK2.5 and MK3 | 400 | 0.002% | 0.17% |
| Prusa Buddy 9.2.0: MINI, MK3.5 and MK4 | 600 | 0.05% | 1.5% |
| Prusa Buddy 9.2.0: XL, iX, CORE One and CORE One L | 800 | 0.001% | 0.17% |
| Bambu Studio 2.9.2, its estimate | 200 | none | 0.04% |

A whole Benchy came within 0.02% on each of them, or 0.12% with linear advance on Marlin. The savings were checked too,
by making each change for real and planning again.

- **Marlin** was at most 0.1% off without linear advance. The tool goes by the timer and processor of common 32-bit
  boards, and others can differ a little.
- **Makers' Marlins:** the tool only got the reply to `M115`, or the lines above if that doesn't name the printer. That
  was enough for 84 of the 89, which are typically within 0.06%. The others have settings that neither shows.
- **Prusa's MINI, MK3.5 and MK4** can't look far ahead on curves made of very short lines. They crawl there, and
  sometimes stop for a moment. The tool follows that less exactly.
- **Kalico, and Klipper from 2023,** plan ahead slightly differently, which moved the worst random file by 0.01%.
- **Marlin 2.0.6 to 2.0.9.5, and 2.1 to 2.1.1,** have a bug that slows prints down when linear advance and junction
  deviation are both on. The tool copies it, and shows what an update would save.
- **RepRapFirmware 3.4 and 3.5** have the same rules for speed, going by their source, except with input shaping on.

### Real prints

Others have put logs, settings and G-code of their prints online. This is how much longer those took than planned,
without heating, homing and the macros at the start and end:

| Printers | Prints | Hours | Typical | Range |
| --- | --- | --- | --- | --- |
| Klipper: Ender 3s, Vorons and others, versions from 2019 to 2025 | 331 | 380 | 0.00% | 317 of them within 0.05%, all within 1.6% |
| Prusa MK3S | 184 | 203 | 0.11% | 0.04 to 0.24% |
| Prusa MK3S, printing from OctoPrint | 42 | 53 | 0.12% | -0.02 to 3.5% |
| Prusa XL with old firmware | 2 | 1.5 | 0.5% | 0.1 and 0.9% |
| Marlin 2: an Anet A8 | 10 | 14 | 0.9% | 0.87 to 0.90% |
| Marlin 2: four others | 5 | 4.5 | -0.1% | -0.2 to 0.5% |
| Marlin 1: four printers | 7 | 4 | 0.07% | 0.04 to 0.6% |

- An MK3 falls behind where curves have more than about 45 moves a second. One dense print took 8% longer in all of
  seven repeats. OctoPrint reaches its limit at 60 to 80 moves a second.
- The Anet's ten prints were all off by the same share. The clock of its board probably runs slow.
- **Bambu:** on one P1S, prints of over an hour took 1% longer than Bambu Studio had said in one colour, and 4% in
  several, going by 146 prints. An A1 print took 21% less. Bambu Studio counts the moves for a timelapse there, even
  when that is off.
- **RepRapFirmware:** only one print could be found, and its settings aren't certain. It took 4% longer.
- **Our own printer,** a modified CoreXY running Kalico, took within 0.7% of the planned time on 91 prints, after allowing
  2.4 seconds for starting and stopping.

If your times are off, please [open an issue](https://github.com/alexandrosm/print-time-estimator/issues/new/choose)
with your settings, the G-code and the time your printer reported.

## What it leaves out

- Heating, homing, tool changes and macros. The output lists the commands it couldn't time. If a Klipper macro sets
  limits, those count.
- The wait at each `M400`. The stop itself is included.
- Bed mesh. It changed our own prints by less than 0.03 seconds, but on a K2 with a slanted bed it added 2%.
- A mainboard or a serial connection too slow to keep up.
- S-curves in RepRapFirmware 3.7 (`M201 T`), and fixed-time motion in Marlin 2.1.3 (`M493 S1`). You get a warning if
  they are on.
- Moves that leave the bed. Some firmwares skip those.

## Adding a firmware

A firmware is one type that implements `Firmware` in `src/lib.rs`. It reads the settings, handles the commands it
treats in its own way, lists the limits worth raising, and makes a `Planner` that decides how fast each move goes.
Reading G-code, adding up time and pricing each limit is shared. `src/reprap.rs` is an example.

## Tests

`cargo test` compares the tool with times from the firmwares, stored in `tests/data`. The scripts in `tests/firmware`
work those times out again from a copy of the firmware's source, which shows whether a newer version still plans the
same way. They also do the random files.

```
python3 tests/firmware/klipper.py path/to/klipper --random 200
python3 tests/firmware/old_klipper.py path/to/K1_Series_Klipper path/to/u1-klipper --random 200
python3 tests/firmware/creality_k2.py path/to/K2_Series_Klipper path/to/its/files --random 200
python3 tests/firmware/marlin.py path/to/Marlin --random 200
python3 tests/firmware/reprap.py path/to/RepRapFirmware --random 200
python3 tests/firmware/buddy.py path/to/Prusa-Firmware-Buddy --random 200
python3 tests/firmware/mk3.py path/to/Prusa-Firmware --random 200
python3 tests/firmware/bambu.py path/to/BambuStudio --random 200
```

## Licence and credits

GPL-3.0, because the planners follow the firmwares' own code: Klipper by Kevin O'Connor and contributors, Kalico,
Marlin by its contributors, RepRapFirmware by David Crocker and Duet3D, and Prusa Research's firmwares. The rules for
Bambu's printers come from Bambu Studio, which is under the AGPL-3.0 and shares its roots with PrusaSlicer.
[klipper_estimator](https://github.com/Annex-Engineering/klipper_estimator) came first and showed that this could be
done outside the firmware. It is archived now, but it can also write print times back into G-code files, which this
tool doesn't do.
