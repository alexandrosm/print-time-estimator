//! Marlin 2.
//!
//! Follows Marlin/src/module/planner.cpp and src/gcode/ from Marlin, copyright (c) 2020 MarlinFirmware and
//! contributors, based on Sprinter and grbl, GNU GPLv3. Variables holding a squared speed end in `2`.

use std::array::from_fn;
use std::collections::VecDeque;
use std::f64::consts::FRAC_1_SQRT_2;

use crate::gcode::{self, apply, Arc, Command, Reader, Retraction, Words, E, X, Y, Z};
use crate::plan::{Ask, Kind, Plan};
use crate::{Firmware, Planner, Raise};

/// Moves with fewer steps than this wait and join the next one.
const MIN_STEPS: f64 = 6.0;
/// Lines an arc is cut into: their shortest and longest length, and how many a full circle has at least.
const ARC_PIECE: [f64; 2] = [0.1, 1.0];
const CIRCLE_PIECES: f64 = 72.0;
/// The same before 2.0.9.2, which had no shortest length.
const OLD_CIRCLE_PIECES: f64 = 24.0;

/// Commands that stop the print for a time that isn't in the file. Any T does too.
pub(crate) const WAITS: [&str; 24] = [
    "G12", "G26", "G27", "G29", "G30", "G33", "G34", "G35", "G38", "G76", "G425", "M0", "M1",
    "M25", "M48", "M116", "M125", "M191", "M192", "M226", "M600", "M603", "M701", "M702",
];

/// How fast corners may be taken.
#[derive(Clone, Copy, PartialEq)]
pub enum Corner {
    /// `M205 J`, in mm.
    Deviation(f64),
    /// `M205 X Y Z E`, the speed each motor may gain or lose at once.
    Jerk([f64; 4]),
}

#[derive(Clone, Copy, PartialEq)]
pub struct Limits {
    motors: Motors,
    /// M203 and M201. Where axes share motors these hold for the motors, and on a delta for the towers.
    pub speed: [f64; 4],
    pub accel: [f64; 4],
    /// M204 P, T and R.
    pub print_accel: f64,
    pub travel_accel: f64,
    pub retract_accel: f64,
    pub corner: Corner,
    /// `M205 S`, `T` and `B`, the last one in seconds.
    pub min_speed: f64,
    pub min_travel_speed: f64,
    pub min_segment_time: f64,
    /// M900 K. `None` if the firmware was built without linear advance.
    pub advance: Option<f64>,
    /// With linear advance and junction deviation, the extruder may jump by what M201 allows this axis. That should be
    /// E, but some versions mixed them up.
    jump_axis: usize,
    /// Steps per mm, from M92.
    pub steps: [f64; 4],
    /// BLOCK_BUFFER_SIZE
    pub buffer: usize,
}

#[derive(Clone, Copy, PartialEq)]
enum Motors {
    Cartesian,
    CoreXy,
    CoreXz,
    CoreYz,
    /// One motor also moves when the other axis does, by this much.
    MarkforgedXy(f64),
    MarkforgedYx(f64),
    Delta(Delta),
}

impl Motors {
    /// The kinds that Marlin has a name for.
    fn named(name: &str) -> Option<Self> {
        Some(match name {
            "COREXY" | "COREYX" => Self::CoreXy,
            "COREXZ" | "COREZX" => Self::CoreXz,
            "COREYZ" | "COREZY" => Self::CoreYz,
            "MARKFORGED_XY" => Self::MarkforgedXy(1.0),
            "MARKFORGED_YX" => Self::MarkforgedYx(1.0),
            "DELTA" => Self::Delta(Delta::default()),
            "Cartesian" => Self::Cartesian,
            _ => return None,
        })
    }

    fn name(&self) -> &'static str {
        match self {
            Self::Cartesian => "cartesian",
            Self::CoreXy => "corexy",
            Self::CoreXz => "corexz",
            Self::CoreYz => "coreyz",
            Self::MarkforgedXy(_) | Self::MarkforgedYx(_) => "markforged",
            Self::Delta(_) => "delta",
        }
    }

    /// How far each motor goes, given how far each axis does. A delta's axes are its towers here.
    fn of(&self, [x, y, z, e]: [f64; 4]) -> [f64; 4] {
        match self {
            Self::Cartesian | Self::Delta(_) => [x, y, z, e],
            Self::CoreXy => [x + y, x - y, z, e],
            Self::CoreXz => [x + z, y, x - z, e],
            Self::CoreYz => [x, y + z, y - z, e],
            Self::MarkforgedXy(share) => [x + share * y, y, z, e],
            Self::MarkforgedYx(share) => [x, y + share * x, z, e],
        }
    }

    /// How Marlin sees the motors when it limits their speed. Before 2.1.3 it had the shared motor of a Markforged turn
    /// the wrong way there.
    fn as_limited(self, build: &Build) -> Self {
        match self {
            Self::MarkforgedXy(share) if !build.since_2_1_3() => Self::MarkforgedXy(-share),
            Self::MarkforgedYx(share) if !build.since_2_1_3() => Self::MarkforgedYx(-share),
            _ => self,
        }
    }

    /// Whether moves across the bed also use the motor that M201 Z and M203 Z are for.
    fn share_z(&self) -> bool {
        matches!(self, Self::CoreXz | Self::CoreYz | Self::Delta(_))
    }
}

/// A delta, as M665 describes it.
#[derive(Clone, Copy, PartialEq)]
struct Delta {
    /// L, and how much longer the rods of each tower are: A, B and C.
    rod: f64,
    longer: [f64; 3],
    /// R, and by how many degrees each tower is off: X, Y and Z.
    radius: f64,
    turned: [f64; 3],
    /// S, how many pieces moves are cut into each second.
    pieces: f64,
    /// Where that puts each tower, and the length of its rods squared.
    towers: [[f32; 3]; 3],
}

impl Default for Delta {
    fn default() -> Self {
        Self {
            rod: 250.0,
            longer: [0.0; 3],
            radius: 124.0,
            turned: [0.0; 3],
            pieces: 200.0,
            towers: [[0.0; 3]; 3],
        }
    }
}

impl Delta {
    /// M665
    fn set(&mut self, w: &Words) -> Result<(), String> {
        w.set('L', &mut self.rod)?;
        w.set('R', &mut self.radius)?;
        w.set('S', &mut self.pieces)?;
        for tower in 0..3 {
            w.set(['A', 'B', 'C'][tower], &mut self.longer[tower])?;
            w.set(['X', 'Y', 'Z'][tower], &mut self.turned[tower])?;
        }
        self.towers = from_fn(|i| {
            let angle = ([210.0, 330.0, 90.0][i] + self.turned[i]).to_radians();
            let rod = self.rod + self.longer[i];
            [
                self.radius * angle.cos(),
                self.radius * angle.sin(),
                rod * rod,
            ]
            .map(|v| v as f32)
        });
        Ok(())
    }

    /// How high the carriage on each tower is with the nozzle here, or NaN if the rods don't reach that far. In
    /// single precision, like Marlin, because it leaves out moves of just too few steps.
    fn carriages(&self, at: [f64; 4]) -> [f32; 4] {
        let [x, y, z, e] = at.map(|v| v as f32);
        let height =
            |[a, b, rod2]: [f32; 3]| z + (rod2 - ((a - x) * (a - x) + (b - y) * (b - y))).sqrt();
        let [a, b, c] = self.towers.map(height);
        [a, b, c, e]
    }
}

/// What the build decides.
#[derive(Clone, Copy)]
struct Build {
    /// 2.1.1 changed how moves set off, and 2.1.3 how corners and very low speeds work.
    version: [u32; 4],
    /// S_CURVE_ACCELERATION
    s_curves: bool,
}

#[derive(Clone)]
pub struct Marlin {
    /// Name and version, as M115 gives them.
    about: String,
    build: Build,
    limits: Limits,
    /// M207 and M208. `None` if the firmware was built without firmware retraction.
    retraction: Option<Retraction>,
    filament_diameter: f64,
    warnings: Vec<String>,
}

/// What Marlin answers to M503.
pub fn recognise(text: &str) -> bool {
    let said: Vec<_> = text.lines().filter_map(setting).collect();
    ["M201 ", "M203 ", "M205 "]
        .iter()
        .all(|code| said.iter().any(|s| s.starts_with(code)))
}

/// The version of a name such as `Marlin 2.1.2.5` or `Marlin bugfix-2.1.x`.
fn version(about: &str) -> Option<[u32; 4]> {
    let version = about.strip_prefix("Marlin ")?;
    let version = version.trim_start_matches("bugfix-");
    let mut numbers = version.split(['.', '-']).map(|n| n.parse().ok());
    let (major, minor) = (numbers.next()??, numbers.next()??);
    let patch = numbers.next().map_or(0, |n| n.unwrap_or(u32::MAX));
    let build = numbers.next().flatten().unwrap_or(0);
    Some([major, minor, patch, build])
}

/// The command in a line such as `echo:  M203 X500.00 Y500.00 Z5.00 E25.00`, whatever a terminal put before it.
pub(crate) fn setting(line: &str) -> Option<&str> {
    let bytes = line.as_bytes();
    let start = (0..bytes.len()).find(|&i| {
        bytes[i] == b'M'
            && (i == 0 || !bytes[i - 1].is_ascii_alphanumeric())
            && bytes.get(i + 1).is_some_and(u8::is_ascii_digit)
    })?;
    line[start..].split(';').next()
}

impl Limits {
    /// Where the motors stand with the nozzle here, in steps. Axes that share motors are only joined up later.
    fn place(&self, at: [f64; 4]) -> [f64; 4] {
        match &self.motors {
            Motors::Delta(delta) => {
                let at = delta.carriages(at);
                from_fn(|i| (at[i] * self.steps[i] as f32).round().into())
            }
            _ => from_fn(|i| (at[i] * self.steps[i]).round()),
        }
    }
}

impl Marlin {
    /// Read the replies to M115 and M503. Lines from Configuration.h add what those don't tell.
    pub fn read(text: &str) -> Result<Self, String> {
        let reply = text.lines().find(|l| l.contains("FIRMWARE_NAME:"));
        let after = |key: &str| reply.and_then(|l| l.split_once(key)).map(|(_, rest)| rest);
        let words = |s: &str, n: usize| {
            let words: Vec<_> = s.split_whitespace().take(n).collect();
            words.join(" ")
        };
        let define = |name: &str| {
            let mut words = text.lines().map(|l| l.split_whitespace());
            words.find_map(|mut w| {
                (w.next() == Some("#define") && w.next() == Some(name))
                    .then(|| w.next().unwrap_or_default())
            })
        };

        let mut codes: Vec<_> = text.lines().filter_map(setting).collect();
        let has = |code: &str| codes.iter().any(|c| c.starts_with(code));

        // Since 2.1.3 M115 names the kind of printer, as "COREXYCartesian" for one. Before that only the build knows,
        // except that deltas and SCARA arms list their own settings under M665.
        let kind = match after("KINEMATICS:").map(|s| words(s, 1)) {
            Some(kind) => kind,
            None if has("M665 L") => "DELTA".into(),
            None if has("M665 ") => "SCARA".into(),
            None => {
                let names = text
                    .lines()
                    .filter_map(|l| l.trim().strip_prefix("#define "));
                let mut names = names.filter_map(|l| l.split_whitespace().next());
                let known = names.find(|name| Motors::named(name).is_some());
                known.unwrap_or("Cartesian").into()
            }
        };
        let plain = kind.trim_end_matches("Cartesian");
        let mut motors = Motors::named(if plain.is_empty() { &kind } else { plain })
            .ok_or_else(|| format!("{kind} printers running Marlin aren't supported"))?;
        if let Motors::MarkforgedXy(share) | Motors::MarkforgedYx(share) = &mut motors {
            if define("MARKFORGED_INVERSE").is_some() {
                *share = -1.0;
            }
        }
        let mut warnings = Vec::new();
        let mut about = after("FIRMWARE_NAME:").map_or(String::new(), |s| words(s, 2));
        let version = version(&about).filter(|v| *v >= [2, 0, 0, 0]);
        if about.is_empty() {
            warnings.push("The settings don't say which Marlin this is, so it was read as 2.0. Add the reply to M115 to be sure.".into());
            about = "Marlin 2.0".into();
        } else if version.is_none() {
            warnings.push(format!(
                "{about} isn't plain Marlin 2, so its times may be off."
            ));
        }

        let deviation = codes
            .iter()
            .any(|c| c.starts_with("M205 ") && c.contains('J'));
        // M503 rounds this to two decimals, which turns Marlin's own 0.013 into 0.01.
        let exact = match define("JUNCTION_DEVIATION_MM") {
            Some(mm) => Some(format!("M205 J{mm}")),
            None if codes.iter().any(|c| c.contains(" J0.01")) => {
                warnings.push("Marlin rounds M205 J, so J0.01 was read as its default of 0.013. If you changed it, add a line such as #define JUNCTION_DEVIATION_MM 0.01 to the settings.".into());
                Some("M205 J0.013".into())
            }
            None => None,
        };
        let version = version.unwrap_or([2, 0, 0, 0]);
        let mixed_up = ([2, 0, 6, 0]..[2, 0, 9, 6]).contains(&version)
            || ([2, 1, 0, 0]..[2, 1, 2, 0]).contains(&version);
        let marlin = Self {
            about,
            build: Build {
                version,
                s_curves: define("S_CURVE_ACCELERATION").is_some(),
            },
            // Marlin's own defaults, for whatever the replies leave out.
            limits: Limits {
                motors,
                speed: [300.0, 300.0, 5.0, 25.0],
                accel: [3000.0, 3000.0, 100.0, 10000.0],
                print_accel: 3000.0,
                travel_accel: 3000.0,
                retract_accel: 3000.0,
                corner: match deviation {
                    true => Corner::Deviation(0.013),
                    false => Corner::Jerk([10.0, 10.0, 0.3, 5.0]),
                },
                min_speed: 0.0,
                min_travel_speed: 0.0,
                min_segment_time: 0.02,
                advance: has("M900 ").then_some(0.0),
                jump_axis: if mixed_up { X } else { E },
                steps: [80.0, 80.0, 400.0, 500.0],
                buffer: define("BLOCK_BUFFER_SIZE")
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(16),
            },
            retraction: has("M207 ").then_some(Retraction {
                length: 3.0,
                speed: 45.0,
                extra: 0.0,
                return_speed: 8.0,
                hop: 0.0,
                hop_speed: [0.0; 2],
                stops: false,
            }),
            filament_diameter: 1.75,
            warnings,
        };
        codes.extend(exact.as_deref());
        let (mut marlin, reader) = apply(&codes.join("\n"), marlin)?;
        marlin.warnings.extend(reader.warnings);
        Ok(marlin)
    }
}

impl Firmware for Marlin {
    type Limits = Limits;
    type Planner = Buffer;

    fn name(&self) -> String {
        let kind = self.limits.motors.name();
        format!("{kind} printer running {}", self.about)
    }

    fn filament_diameter(&self) -> f64 {
        self.filament_diameter
    }

    fn limits(&self) -> Limits {
        self.limits
    }

    fn planner(&self) -> Buffer {
        Buffer {
            build: self.build,
            limits: self.limits,
            position: self.limits.place([0.0; 4]),
            exact: [0.0; 4],
            piece: [0.0; 4],
            queue: VecDeque::new(),
            moving: false,
            eased: 0.0,
            last: None,
        }
    }

    fn begin(&self, r: &mut Reader) {
        for warning in &self.warnings {
            r.warn(warning);
        }
    }

    fn arc_pieces(&self, arc: &Arc) -> f64 {
        let length = arc.radius * arc.angle;
        let turn = arc.angle / std::f64::consts::TAU;
        let whole = (length / ARC_PIECE[1]).floor();
        if self.build.version < [2, 0, 9, 2] {
            return whole.max((OLD_CIRCLE_PIECES * turn).ceil());
        }
        let pieces = whole.max((CIRCLE_PIECES * turn).ceil());
        if length / pieces < ARC_PIECE[0] {
            (length / ARC_PIECE[0]).floor()
        } else if length / pieces > ARC_PIECE[1] {
            (length / ARC_PIECE[1]).ceil()
        } else {
            pieces
        }
    }

    fn raises(&self) -> Vec<Raise<Limits>> {
        let l = &self.limits;
        // With shared motors, a limit for Z holds up moves across the bed too.
        let share_z = l.motors.share_z();
        let across: &'static [usize] = if share_z { &[X, Y, Z] } else { &[X, Y] };
        let or = |with_z, without| if share_z { with_z } else { without };
        let (corner, extruder_corner) = match l.corner {
            Corner::Deviation(_) => ("M205 J", None),
            Corner::Jerk(_) => (
                or(
                    "M205 X, Y and Z, and jerk in the slicer",
                    "M205 X and Y, and jerk in the slicer",
                ),
                Some("M205 E"),
            ),
        };
        let mut raises: Vec<Raise<Limits>> = vec![
            Raise::slicer("Print speed", "speeds in the slicer", &[Kind::Print]),
            Raise::slicer(
                "Travel speed",
                "travel speed in the slicer",
                &[Kind::Travel],
            ),
            Raise::new(
                "Acceleration",
                or(
                    "M204 P and T, M201, and accelerations in the slicer",
                    "M204 P and T, M201 X, Y and E, and accelerations in the slicer",
                ),
                &[],
                move |l: &mut Limits, f| {
                    for a in [&mut l.print_accel, &mut l.travel_accel, &mut l.accel[E]] {
                        *a *= f;
                    }
                    for axis in across {
                        l.accel[*axis] *= f;
                    }
                },
            ),
            Raise::new(
                "Corner speed",
                corner,
                &[],
                move |l: &mut Limits, f| match &mut l.corner {
                    Corner::Deviation(mm) => *mm *= f,
                    Corner::Jerk(jerk) => {
                        for axis in across {
                            jerk[*axis] *= f;
                        }
                    }
                },
            ),
            Raise::new(
                "Top speed",
                or("M203 X, Y and Z", "M203 X and Y"),
                &[],
                move |l: &mut Limits, f| {
                    for axis in across {
                        l.speed[*axis] *= f;
                    }
                },
            ),
            Raise::new(
                "Z moves",
                or(
                    "Z speed in the slicer",
                    "M203 Z, M201 Z, M205 Z and Z speed in the slicer",
                ),
                &[Kind::Z],
                move |l: &mut Limits, f| {
                    if share_z {
                        return;
                    }
                    l.speed[Z] *= f;
                    l.accel[Z] *= f;
                    if let Corner::Jerk(jerk) = &mut l.corner {
                        jerk[Z] *= f;
                    }
                },
            ),
            Raise::new(
                "Retraction",
                "M204 R, M203 E and retraction speed",
                &[Kind::Retraction],
                |l: &mut Limits, f| {
                    l.retract_accel *= f;
                    l.speed[E] *= f;
                },
            ),
            Raise::new(
                "Look-ahead",
                "BLOCK_BUFFER_SIZE doubled when building Marlin",
                &[],
                |l: &mut Limits, _| l.buffer *= 2,
            ),
        ];
        if l.advance.is_some() && l.jump_axis != E && extruder_corner.is_none() {
            raises.push(Raise::new(
                "Linear advance bug",
                "fixed in Marlin 2.0.9.6 and 2.1.2",
                &[],
                |l: &mut Limits, _| l.jump_axis = E,
            ));
        }
        if let Some(setting) = extruder_corner {
            raises.push(Raise::new(
                "Extruder corner speed",
                setting,
                &[],
                |l: &mut Limits, f| {
                    if let Corner::Jerk(jerk) = &mut l.corner {
                        jerk[E] *= f;
                    }
                },
            ));
        }
        raises
    }

    fn command(&mut self, command: &Command, r: &mut Reader) -> Result<bool, String> {
        let Command::Code(letter, number, w) = command else {
            return Ok(true);
        };
        let l = &mut self.limits;
        let axes = [(X, 'X'), (Y, 'Y'), (Z, 'Z'), (E, 'E')];
        match (letter, *number) {
            ('G', "10") => {
                if let Some(mut retraction) = self.retraction {
                    retraction.hop_speed = [l.speed[Z]; 2];
                    r.retract(retraction, false);
                }
            }
            ('G', "11") => r.recover(false),
            // Marlin leaves other planes out unless it is built for milling.
            ('G', "17" | "18" | "19") => {}
            // This also undoes M82 and M83.
            ('G', "90" | "91") => {
                r.state.relative = *number == "91";
                r.state.relative_e = r.state.relative;
            }
            ('M', "92" | "201" | "203") if w.get('T')?.unwrap_or(0.0) == 0.0 => {
                let target = match *number {
                    "92" => &mut l.steps,
                    "201" => &mut l.accel,
                    _ => &mut l.speed,
                };
                for (axis, letter) in axes {
                    w.set(letter, &mut target[axis])?;
                }
                r.limits_changed();
            }
            ('M', "200") => {
                w.set('D', &mut self.filament_diameter)?;
                if w.get('S')?.unwrap_or(0.0) != 0.0 {
                    r.warn("M200 is on, which this tool doesn't support. E values are read as mm, not mm³.");
                }
            }
            ('M', "204") => {
                if w.set('S', &mut l.print_accel)? {
                    l.travel_accel = l.print_accel;
                }
                w.set('P', &mut l.print_accel)?;
                w.set('T', &mut l.travel_accel)?;
                w.set('R', &mut l.retract_accel)?;
                r.limits_changed();
            }
            ('M', "205") => {
                w.set('S', &mut l.min_speed)?;
                w.set('T', &mut l.min_travel_speed)?;
                if let Some(us) = w.get('B')? {
                    l.min_segment_time = us * 1e-6;
                }
                match &mut l.corner {
                    Corner::Deviation(mm) => {
                        *mm = w
                            .get('J')?
                            .filter(|j| (0.01..=0.3).contains(j))
                            .unwrap_or(*mm);
                    }
                    Corner::Jerk(jerk) => {
                        for (axis, letter) in axes {
                            w.set(letter, &mut jerk[axis])?;
                        }
                    }
                }
                r.limits_changed();
            }
            ('M', "207" | "208") => {
                if let Some(retraction) = &mut self.retraction {
                    let speed = w.get('F')?.map(|f| f / 60.0);
                    if *number == "207" {
                        w.set('S', &mut retraction.length)?;
                        w.set('Z', &mut retraction.hop)?;
                        retraction.speed = speed.unwrap_or(retraction.speed);
                    } else {
                        w.set('S', &mut retraction.extra)?;
                        retraction.return_speed = speed.unwrap_or(retraction.return_speed);
                    }
                }
            }
            ('M', "493") => {
                if w.get('S')?.unwrap_or(0.0) != 0.0 {
                    r.warn("Fixed-time motion (M493 S1) isn't supported. The times are for Marlin's standard motion.");
                }
            }
            ('M', "665") => {
                if let Motors::Delta(delta) = &mut l.motors {
                    delta.set(w)?;
                    r.limits_changed();
                }
            }
            ('M', "900") => {
                // Slicers write M900 K30 for older printers, and Marlin turns that down.
                let new = w.get('K')?.filter(|k| (0.0..=10.0).contains(k));
                if let (Some(k), Some(new)) = (&mut l.advance, new) {
                    if *k != new {
                        *k = new;
                        r.stop();
                        r.limits_changed();
                    }
                }
            }
            ('T', _) => {
                r.stop();
                r.untimed("tool changes");
            }
            _ => {
                let name = format!("{letter}{number}");
                if !WAITS.contains(&name.as_str()) {
                    return Ok(false);
                }
                r.stop();
                r.untimed(&name);
            }
        }
        Ok(true)
    }
}

struct Block {
    ask: Ask,
    dist: f64,
    /// Steps of the motor that takes the most.
    steps: f64,
    accel: f64,
    nominal2: f64,
    /// The slowest speed it can start or end at, squared.
    rest2: f64,
    /// How fast it may be entered, and how fast it will be given what is queued behind it.
    max_entry2: f64,
    entry2: f64,
}

impl Build {
    fn since_2_1_3(&self) -> bool {
        self.version >= [2, 1, 3, 0]
    }
}

impl Block {
    fn gain2(&self) -> f64 {
        2.0 * self.dist * self.accel
    }

    /// How long Marlin's stepper interrupt takes over the move, the speed it gets to, and how long it holds
    /// that. The interrupt sets the length of each step by the speed at which the step starts, which adds up at
    /// the slow ends of a move.
    fn step_through(&self, entry: f64, exit: f64, build: Build) -> (f64, f64, f64) {
        let since_2_1_3 = build.since_2_1_3();
        let per_mm = self.steps / self.dist;
        let (first, last) = (entry * per_mm, exit * per_mm);
        let nominal = self.nominal2.sqrt() * per_mm;
        let accel = self.accel * per_mm;
        // Older versions can plan a move to end faster than it goes. It doesn't speed up for that.
        let ramp = |slow: f64| ((nominal * nominal - slow * slow) / (2.0 * accel)).max(0.0);
        let (up, down) = (ramp(first), ramp(last));
        let (mut speeds_up, mut brakes) = match since_2_1_3 {
            true => (up.ceil(), down.ceil()),
            false => (up.ceil(), down.floor()),
        };
        if speeds_up + brakes > self.steps {
            let middle = (self.steps + up - down) * 0.5;
            let middle = match since_2_1_3 {
                true => middle.round(),
                false => middle.ceil(),
            };
            speeds_up = middle.clamp(0.0, self.steps);
            brakes = self.steps - speeds_up;
        }
        // An S-curve takes as long as a straight ramp, but has to know where it ends.
        let peak = match build.s_curves && speeds_up + brakes >= self.steps {
            true => (first * first + 2.0 * accel * speeds_up)
                .sqrt()
                .min(nominal),
            false => nominal,
        };
        let change = |from: f64, to: f64| {
            let pace = accel / (to - from).abs();
            move |elapsed: f64| {
                let t = (elapsed * pace).min(1.0);
                let done = match build.s_curves {
                    true => t * t * t * (10.0 - t * (15.0 - 6.0 * t)),
                    false => t,
                };
                from + (to - from) * done
            }
        };
        // The first step goes at the entry speed. Older versions go on speeding up for one step more.
        let speeds_up = match since_2_1_3 {
            true => (speeds_up - 1.0).max(0.0),
            false => speeds_up.min(self.steps - 1.0),
        };
        let brakes = match since_2_1_3 {
            true => brakes.min(self.steps - 1.0),
            false => (brakes - 1.0).max(0.0),
        };
        let cruises = self.steps - 1.0 - speeds_up - brakes;

        let mut time = 1.0 / first;
        let mut rate = first;
        let mut elapsed = match build.version {
            _ if since_2_1_3 => time * 0.5,
            v if v >= [2, 1, 1, 0] => time,
            _ => 0.0,
        };
        let speed_up = change(first, peak);
        for _ in 0..speeds_up as u64 {
            rate = speed_up(elapsed);
            time += 1.0 / rate;
            elapsed += 1.0 / rate;
        }
        let top = if cruises > 0.0 { nominal } else { rate };
        time += cruises / nominal;
        // The newer versions brake from the speed they cruise at, starting half a step in.
        elapsed = 0.0;
        if since_2_1_3 {
            rate = top;
            if cruises > 0.0 || speeds_up == 0.0 {
                elapsed = 0.5 / rate;
            }
        }
        let brake = change(if build.s_curves { peak } else { rate }, last);
        for _ in 0..brakes as u64 {
            rate = brake(elapsed);
            time += 1.0 / rate;
            elapsed += 1.0 / rate;
        }
        (time, top / per_mm, cruises / nominal)
    }
}

/// What the corner after a move depends on.
pub(crate) struct Last {
    /// Direction, including the extruder's.
    pub unit: [f64; 4],
    /// Speed of each motor.
    pub speed: [f64; 4],
    pub nominal: f64,
    /// Speed from which the motors can stop at once.
    pub safe: f64,
    /// Whether it printed. Only Prusa's firmware asks.
    pub prints: bool,
}

pub struct Buffer {
    build: Build,
    limits: Limits,
    /// Where the last queued move ends, in steps, and before rounding to those.
    position: [f64; 4],
    exact: [f64; 4],
    /// Where the last piece ends, even if it was too short to queue. Deltas measure from there.
    piece: [f64; 4],
    queue: VecDeque<Block>,
    /// Whether the first move is under way. The speed at its end can't change any more.
    moving: bool,
    /// How much more the extruder may jump to pull back after the last move, because pressure advance was easing
    /// off at its end already. Marlin adds that since 2.1.3.
    eased: f64,
    last: Option<Last>,
}

impl Buffer {
    /// Finish the first move, and start on the next.
    fn advance(&mut self, plan: &mut Plan) {
        if !self.moving {
            self.start();
        }
        let block = self.queue.pop_front().expect("something is queued");
        let exit2 = self.queue.front().map_or(block.rest2, |next| next.entry2);
        let (entry2, exit2) = (block.entry2.max(block.rest2), exit2.max(block.rest2));
        let (time, top, cruise) = block.step_through(entry2.sqrt(), exit2.sqrt(), self.build);
        plan.add(&block.ask, time, top, cruise);
        self.moving = !self.queue.is_empty();
        if self.moving {
            self.start();
        }
    }

    /// The first move sets off, which settles how fast it ends: it may have been too slow to reach the
    /// speed that the next one could start at. Marlin doesn't check that if it can get to its own top speed.
    fn start(&mut self) {
        let block = &self.queue[0];
        let (gain2, reach2) = (block.gain2(), block.entry2 + block.gain2());
        if block.nominal2 <= gain2 {
            return;
        }
        if let Some(next) = self.queue.get_mut(1) {
            next.entry2 = next.entry2.min(reach2);
        }
    }

    /// Queue a move, or a piece of one whose length is known already.
    fn push(&mut self, to: &gcode::Move, length: Option<f64>, plan: &mut Plan) {
        let l = self.limits;
        let exact: [f64; 4] = from_fn(|i| to.to[i] - self.exact[i]);
        let piece: [f64; 4] = from_fn(|i| to.to[i] - self.piece[i]);
        self.piece = to.to;
        let delta = matches!(l.motors, Motors::Delta(_));
        let target = l.place(to.to);
        let steps = from_fn(|i| target[i] - self.position[i]);
        let count = l.motors.of(steps).map(f64::abs);
        let most = count.iter().fold(0.0, |a: f64, b| a.max(*b));
        if most < MIN_STEPS {
            return;
        }
        self.position = target;
        self.exact = to.to;
        let d: [f64; 4] = from_fn(|i| steps[i] / l.steps[i]);
        let axes = count[X].max(count[Y]).max(count[Z]);
        let [x, y, z, _] = if delta { piece } else { d };
        let dist = match axes >= MIN_STEPS {
            true => length.unwrap_or((x * x + y * y + z * z).sqrt()),
            false => d[E].abs(),
        };
        let ask = plan.ask(&exact, dist, to.speed);
        // A move still has to wait until a place comes free.
        while self.queue.len() >= l.buffer - 1 {
            self.advance(plan);
        }
        let waiting = self.queue.len() - usize::from(self.moving);

        let slowest = match d[E] != 0.0 {
            true => l.min_speed,
            false => l.min_travel_speed,
        };
        let mut nominal = ask.speed.max(slowest);
        let time = dist / nominal;
        if !delta && (2..l.buffer / 2).contains(&waiting) && time < l.min_segment_time {
            // Slow short moves down while the buffer is still filling up. Deltas would do that all the time.
            nominal = dist / (time + 2.0 * (l.min_segment_time - time) / waiting as f64);
        }
        let rate = l.motors.as_limited(&self.build).of(d).map(|d| d / dist);
        nominal *= fit(&rate.map(|r| r * nominal), &l.speed);

        let mut accel = l.retract_accel;
        let mut advance = 0.0;
        if axes > 0.0 {
            accel = match d[E] != 0.0 {
                true => l.print_accel,
                false => l.travel_accel,
            };
            let k = l.advance.unwrap_or(0.0);
            let length = match delta {
                true => dist,
                false => (exact[X] * exact[X] + exact[Y] * exact[Y] + exact[Z] * exact[Z]).sqrt(),
            };
            let filament = exact[E] / to.flow_factor / length;
            if k > 0.0 && rate[E] > 0.0 && filament <= 3.0 {
                // The extruder has to jump to the speed that pressure advance adds.
                let jump = match l.corner {
                    Corner::Jerk(jerk) => jerk[E],
                    Corner::Deviation(mm) => {
                        let accel = l.accel[l.jump_axis];
                        (mm * accel * FRAC_1_SQRT_2 / (1.0 - FRAC_1_SQRT_2)).sqrt()
                    }
                };
                accel = accel.min(jump / (k * filament));
                advance = k;
            }
            for (i, most) in l.accel.iter().enumerate() {
                accel = accel.min(most * l.steps[i] * dist / count[i]);
            }
        }

        let steps_per_mm = most / dist;
        let nominal2 = nominal * nominal;
        // The older planner stops at 0.05 mm/s, but never steps slower than 120 times a second.
        let since_2_1_3 = self.build.since_2_1_3();
        let (stop2, rest2) = if since_2_1_3 {
            let first_step2 = (0.5 * accel / steps_per_mm).min(nominal2);
            (first_step2, first_step2)
        } else {
            (0.0025, (120.0 / steps_per_mm).powi(2))
        };
        let speed = rate.map(|r| r * nominal);
        let size = dot(&rate, &rate).sqrt();
        let unit = rate.map(|r| r / size);
        let safe = match l.corner {
            Corner::Jerk(jerk) => nominal * fit(&speed, &jerk),
            Corner::Deviation(_) => 0.0,
        };
        let max_entry2 = match (l.corner, &self.last) {
            (Corner::Deviation(mm), Some(last)) => {
                let corner = Corner2 {
                    dist,
                    unit,
                    accel,
                    rest2: stop2,
                    curve: to.curve.as_ref(),
                };
                let nominals = nominal2.min(last.nominal * last.nominal);
                self.deviation2(mm, &corner, last).min(nominals)
            }
            (Corner::Jerk(mut jerk), Some(last)) if since_2_1_3 => {
                if d[E] < 0.0 {
                    jerk[E] += self.eased;
                }
                let shared = nominal.min(last.nominal);
                let jump = from_fn(|i| rate[i] * shared - last.speed[i] * shared / last.nominal);
                (shared * fit(&jump, &jerk)).powi(2)
            }
            (Corner::Jerk(jerk), Some(last)) => {
                jerk_corner(&speed, nominal, safe, last, &jerk).0.powi(2)
            }
            (_, None) => 0.0,
        };
        self.eased = advance * accel * steps_per_mm / l.steps[E];
        self.last = Some(Last {
            unit,
            speed,
            nominal,
            safe,
            prints: d[E] > 0.0,
        });
        self.queue.push_back(Block {
            ask,
            dist,
            steps: most,
            accel,
            nominal2,
            rest2,
            max_entry2: max_entry2.max(stop2),
            entry2: stop2,
        });
        // Pieces of an arc know that more is coming.
        let exit2 = to.curve.filter(|c| c.left > 0.0).map_or(stop2, |c| {
            let accel = l.accel[X].min(l.accel[Y]);
            let speed = l.speed[X].min(l.speed[Y]).min(ask.speed);
            let turn2 = accel * c.radius as f64;
            (speed * speed)
                .min(turn2)
                .min(2.0 * accel * c.left as f64)
                .max(stop2)
        });
        self.look_back(exit2);
    }

    /// Walk back from the newest move, and raise how fast each can start as far as braking allows. Like Marlin,
    /// don't slow down a move that got to its top entry speed, even if an arc promised more room to brake than
    /// there is.
    fn look_back(&mut self, mut exit2: f64) {
        let settled = if self.moving { 2 } else { 1 };
        for block in self.queue.iter_mut().skip(settled).rev() {
            let entry2 = block.max_entry2.min(exit2 + block.gain2());
            if entry2 == block.entry2 || block.entry2 == block.max_entry2 {
                break;
            }
            block.entry2 = entry2;
            exit2 = entry2;
        }
    }

    /// Fastest corner by "junction deviation", squared.
    fn deviation2(&self, mm: f64, m: &Corner2, last: &Last) -> f64 {
        let cos = -dot(&last.unit, &m.unit);
        if cos > 0.999999 {
            return m.rest2;
        }
        let across: [f64; 4] = from_fn(|i| m.unit[i] - last.unit[i]);
        let size2 = dot(&across, &across);
        let mut accel = m.accel;
        // Since 2.1.3 a direction change too small to matter isn't checked against each axis.
        let since_2_1_3 = self.build.since_2_1_3();
        if !since_2_1_3 || size2 > 2e-6 {
            for (part, limit) in across.iter().zip(&self.limits.accel) {
                let part = part.abs() / size2.sqrt();
                if part > if since_2_1_3 { 1.5e-3 } else { 0.0 } {
                    accel = accel.min(limit / part);
                }
            }
        }
        if let Some(curve) = m.curve.filter(|c| !c.first && c.left > 0.0) {
            return accel * curve.radius as f64;
        }
        let cos = cos.max(-0.999999);
        let sin_half = (0.5 * (1.0 - cos)).sqrt();
        let corner2 = accel * mm * sin_half / (1.0 - sin_half);
        if m.dist >= 1.0 || cos >= -FRAC_1_SQRT_2 {
            return corner2;
        }
        // Short pieces of a curve: treat them as the arc they follow. Marlin gets the angle from a table, which
        // comes within 0.4% of the same speed.
        corner2.min(m.dist * accel / (-cos).acos())
    }
}

/// What a corner's speed depends on, besides the move before it.
struct Corner2<'a> {
    dist: f64,
    unit: [f64; 4],
    accel: f64,
    rest2: f64,
    curve: Option<&'a gcode::Curve>,
}

pub(crate) fn dot(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Largest factor up to 1 that keeps every speed within its limit.
pub(crate) fn fit(speeds: &[f64; 4], limits: &[f64; 4]) -> f64 {
    let ratios = speeds.iter().zip(limits).map(|(v, most)| most / v.abs());
    ratios.fold(1.0, f64::min)
}

/// The corner rule from Průša's firmware, which Marlin used until 2.1.2. Also says if it is as good as a stop.
pub(crate) fn jerk_corner(
    speed: &[f64; 4],
    nominal: f64,
    safe: f64,
    last: &Last,
    jerk: &[f64; 4],
) -> (f64, bool) {
    let shared = nominal.min(last.nominal);
    let slowdown = shared / last.nominal;
    let mut factor = 1.0;
    for i in 0..4 {
        let (exit, entry) = (last.speed[i] * slowdown * factor, speed[i] * factor);
        let jump = if exit * entry > 0.0 {
            (exit - entry).abs()
        } else {
            // A motor that turns around only counts its faster side.
            exit.abs().max(entry.abs())
        };
        if jump > jerk[i] {
            factor *= jerk[i] / jump;
        }
    }
    let corner = shared * factor;
    match last.safe > corner * 0.99 && safe > corner * 0.99 {
        true => (safe, true),
        false => (corner, false),
    }
}

impl Planner for Buffer {
    type Limits = Limits;

    fn set_limits(&mut self, limits: &Limits) {
        let old = self.limits;
        self.limits = *limits;
        if (old.motors, old.steps) != (limits.motors, limits.steps) {
            self.position = limits.place(self.exact);
        }
    }

    fn go(&mut self, to: &gcode::Move, plan: &mut Plan) {
        let Motors::Delta(delta) = &self.limits.motors else {
            return self.push(to, None, plan);
        };
        if delta.carriages(to.to).iter().any(|height| height.is_nan()) {
            plan.unreachable += 1;
            return;
        }
        // The towers have to bend each line, so it is cut up. Before 2.1.3 moves straight up weren't.
        let from = self.piece;
        let d: [f64; 4] = from_fn(|i| to.to[i] - from[i]);
        let across = d[X] != 0.0 || d[Y] != 0.0;
        let (mut pieces, mut length) = (1.0, None);
        if to.curve.is_none() && (across || self.build.since_2_1_3()) {
            // In single precision, like Marlin, because the last digit often decides if there is one piece more.
            let [x, y, z] = [X, Y, Z].map(|i| to.to[i] as f32 - from[i] as f32);
            let filament = (d[E] / to.flow_factor) as f32;
            let old = self.build.version < [2, 1, 1, 0];
            let mut dist =
                (x * x + y * y + z * z + if old { filament * filament } else { 0.0 }).sqrt();
            if dist < 1e-6 {
                dist = filament.abs();
            }
            let speed = plan.ask(&d, dist.into(), to.speed).speed as f32;
            let whole = (delta.pieces as f32 * (dist / speed)).floor().max(1.0);
            (pieces, length) = (whole.into(), Some((dist / whole).into()));
        }
        for n in 1..pieces as usize {
            let share = n as f64 / pieces;
            let piece = gcode::Move {
                to: from_fn(|i| from[i] + d[i] * share),
                ..*to
            };
            self.push(&piece, length, plan);
        }
        self.push(to, length, plan);
    }

    fn stop(&mut self, plan: &mut Plan) {
        while !self.queue.is_empty() {
            self.advance(plan);
        }
        self.last = None;
    }
}
