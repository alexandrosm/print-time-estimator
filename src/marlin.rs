//! Marlin 2.
//!
//! Follows Marlin/src/module/planner.cpp and src/gcode/ from Marlin, copyright (c) 2020 MarlinFirmware and
//! contributors, based on Sprinter and grbl, GNU GPLv3. Variables holding a squared speed end in `2`.

use std::array::from_fn;
use std::collections::VecDeque;
use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};

use crate::gcode::{self, apply, Arc, Command, Curve, Reader, Retraction, Words, E, X, Y, Z};
use crate::makers::{self, Version};
use crate::plan::{Ask, Kind, Plan};
use crate::{Firmware, Planner, Raise};

/// How often the timer behind the steps ticks each second. Most 32-bit boards have this one, and steps take whole ticks.
const TIMER: u64 = 2_000_000;
/// The speed of the processor, in Hz. Most boards have this one too.
const PROCESSOR: u64 = 72_000_000;
/// About how many ticks the interrupt behind the steps lasts. What falls due meanwhile doesn't need one of its own.
const INTERRUPT: f64 = 12.0;
/// In mm/s, how fast moves go before the file has set a speed. Since 2.1.2.1, and 25 until then.
const NEW_FIRST_SPEED: f64 = 4000.0 / 60.0;
/// The fewest steps a second, until 2.1.3.
const SLOWEST_RATE: u64 = 120;
/// Lines an arc is cut into: their shortest and longest length.
const ARC_PIECE: [f32; 2] = [0.1, 1.0];
/// How many a full circle has at least before 2.0.9.2, which had no shortest length.
const OLD_CIRCLE_PIECES: f32 = 24.0;
/// A full turn. Marlin works in single precision, and rounding can decide how many lines there are.
const CIRCLE: f32 = TAU as f32;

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
    version: Version,
    /// S_CURVE_ACCELERATION and ADAPTIVE_STEP_SMOOTHING
    s_curves: bool,
    smooth: bool,
    /// MIN_STEPS_PER_SEGMENT: moves with fewer steps wait and join the next one.
    min_steps: f64,
    /// How many processor cycles Marlin allows for each interrupt.
    cycles: u64,
    /// Whether it leaves out G2 and G3.
    no_arcs: bool,
    /// Whether pieces of an arc count with their real length.
    real_arcs: bool,
    /// MIN_CIRCLE_SEGMENTS: how many lines a full circle has at least, since 2.0.9.2.
    circle: f32,
    /// The lowest speed it takes from an F.
    lowest_speed: f64,
}

#[derive(Clone)]
pub struct Marlin {
    /// Name and version, as M115 gives them.
    about: String,
    build: Build,
    limits: Limits,
    /// M207 and M208. `None` if the firmware was built without firmware retraction.
    retraction: Option<Retraction>,
    /// What M501 goes back to, and whether the file has gone back to what Marlin was built with instead.
    saved: Option<(Limits, Option<Retraction>)>,
    reset: bool,
    filament_diameter: f64,
    warnings: Vec<String>,
}

/// The start and end of an arc and the angle between them, up to half a turn either way. In single precision like
/// Marlin, because rounding can decide if a full circle is anything at all.
fn single_angle(from: [f64; 2], centre: [f64; 2], to: [f64; 2]) -> ([[f32; 2]; 2], f32) {
    let [from, [i, j], to] = [from, centre, to].map(|at| at.map(|v| v as f32));
    let (x, y) = (to[0] - (from[0] + i), to[1] - (from[1] + j));
    ([from, to], (-i * y + j * x).atan2(-i * x - j * y))
}

/// [`Firmware::angle`] before Marlin 2.0.8. Because of rounding, a full circle clockwise can end up as one the other way.
pub(crate) fn old_angle(from: [f64; 2], centre: [f64; 2], to: [f64; 2], clockwise: bool) -> f64 {
    let ([from, to], angle) = single_angle(from, centre, to);
    let angle = if angle < 0.0 { angle + CIRCLE } else { angle };
    let angle = if clockwise { angle - CIRCLE } else { angle };
    let nothing = angle == 0.0 && from == to;
    if nothing { CIRCLE } else { angle }.into()
}

/// What Marlin answers to M503.
pub fn recognise(text: &str) -> bool {
    let said: Vec<_> = text.lines().filter_map(setting).collect();
    ["M201 ", "M203 ", "M205 "]
        .iter()
        .all(|code| said.iter().any(|s| s.starts_with(code)))
}

/// The version in a name such as `Marlin 2.1.2.5`.
fn version(about: &str) -> Option<Version> {
    let version = about.strip_prefix("Marlin ")?.split_whitespace().next()?;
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
            _ => from_fn(|i| gcode::nearest_step(at[i], self.steps[i])),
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

        let hidden = makers::find(reply.unwrap_or_default());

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
                let otherwise = if hidden.corexy { "COREXY" } else { "Cartesian" };
                known.unwrap_or(otherwise).into()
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
        // Such as Marlin 2.1.2.5 (Dec 5 2024 21:39:16) SOURCE_CODE_URL:..., or on a LulzBot
        // Marlin FIRMWARE_VERSION:1.1.8.4 EXTRUDER_TYPE:...
        let name = after("FIRMWARE_NAME:").unwrap_or_default();
        let name = name.replacen("FIRMWARE_VERSION:", "", 1);
        let name = name.split([',', '(']).next().unwrap_or_default();
        let name = name.split_whitespace().take_while(|w| !w.contains(':'));
        let mut about = name.collect::<Vec<_>>().join(" ");
        about = about.replace("Marlin Marlin", "Marlin");
        let own = version(&about).filter(|v| *v >= [2, 0, 0, 0]);
        let version = hidden.version.or(own);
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
        let rounded = format!("J{:.2}", hidden.deviation);
        let exact = match define("JUNCTION_DEVIATION_MM") {
            Some(mm) => Some(format!("M205 J{mm}")),
            None if codes
                .iter()
                .any(|c| c.split_whitespace().any(|w| w == rounded)) =>
            {
                let usual = hidden.deviation;
                warnings.push(format!("Marlin rounds M205 J, so J{usual:.2} was read as its default of {usual}. If you changed it, add a line such as #define JUNCTION_DEVIATION_MM {usual:.2} to the settings."));
                Some(format!("M205 J{usual}"))
            }
            None => None,
        };
        let version = version.unwrap_or([2, 0, 0, 0]);
        if own != Some(version) && hidden.version.is_some() {
            about += &match version {
                makers::EARLY_2021 => ", which plans like Marlin from early 2021".into(),
                [a, b, c, 0] => format!(", which plans like {a}.{b}.{c}"),
                [a, b, c, d] => format!(", which plans like {a}.{b}.{c}.{d}"),
            };
        }
        if about.contains("Marlin bugfix-2.0.x") && text.contains("MACHINE_TYPE:Anycubic") {
            warnings.push("If this is a Kobra Max or a Kobra Plus, it runs everything below 5 mm/s at 5 mm/s. This doesn't take that into account.".into());
        }
        let number = |name: &str| define(name).and_then(|v| v.parse().ok());
        let mixed_up = ([2, 0, 6, 0]..[2, 0, 9, 6]).contains(&version)
            || ([2, 1, 0, 0]..[2, 1, 2, 0]).contains(&version);
        let s_curves = hidden.s_curves || define("S_CURVE_ACCELERATION").is_some();
        let cycles = [
            (true, if version < [2, 1, 2, 0] { 940 } else { 1170 }),
            (s_curves, 40),
            (has("M900"), if version < [2, 1, 3, 0] { 208 } else { 164 }),
            (has("M593"), 384),
        ];
        let marlin = Self {
            about,
            build: Build {
                version,
                cycles: cycles.iter().filter(|(on, _)| *on).map(|(_, n)| n).sum(),
                s_curves,
                smooth: hidden.smooth || define("ADAPTIVE_STEP_SMOOTHING").is_some(),
                min_steps: number("MIN_STEPS_PER_SEGMENT").unwrap_or(hidden.min_steps as usize)
                    as f64,
                no_arcs: hidden.no_arcs || text.contains("Cap:ARCS:0"),
                real_arcs: hidden.real_arcs || version >= [2, 0, 6, 0],
                circle: hidden.circle,
                lowest_speed: hidden.lowest_speed,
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
                buffer: number("BLOCK_BUFFER_SIZE").unwrap_or(hidden.buffer),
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
            saved: None,
            reset: false,
            filament_diameter: 1.75,
            warnings,
        };
        codes.extend(exact.as_deref());
        let (mut marlin, reader) = apply(&codes.join("\n"), marlin)?;
        marlin.warnings.extend(reader.warnings);
        marlin.saved = Some((marlin.limits, marlin.retraction));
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
        if self.build.version >= [2, 1, 2, 1] {
            r.state.speed = NEW_FIRST_SPEED;
        }
    }

    fn angle(&self, from: [f64; 2], centre: [f64; 2], to: [f64; 2], clockwise: bool) -> f64 {
        if self.build.version < makers::EARLY_2021 {
            return old_angle(from, centre, to, clockwise);
        }
        let ([from, to], angle) = single_angle(from, centre, to);
        let side = if clockwise { -CIRCLE } else { CIRCLE };
        let same = (from[0] - to[0]).abs().max((from[1] - to[1]).abs()) <= 1e-6;
        match angle {
            _ if same => side,
            angle if (angle < 0.0) == clockwise => angle,
            angle => angle + side,
        }
        .into()
    }

    fn turn(&self, piece: f64, n: usize) -> (f64, f64) {
        let sine = match self.build.version < [2, 0, 6, 0] {
            true => piece,
            false => piece - piece.powi(3) / 6.0,
        };
        gcode::rough_turn(piece, n, 25, sine)
    }

    fn arc_pieces(&self, arc: &Arc) -> f64 {
        let (angle, [shortest, longest]) = (arc.angle as f32, ARC_PIECE);
        let length = arc.radius as f32 * angle;
        let version = self.build.version;
        if version < [2, 0, 9, 2] {
            let least = match version < makers::EARLY_2021 {
                // Clockwise arcs got the number that the rest of the circle needs.
                true if arc.clockwise => OLD_CIRCLE_PIECES * ((CIRCLE - angle) / CIRCLE),
                true => OLD_CIRCLE_PIECES * (angle / CIRCLE),
                false => OLD_CIRCLE_PIECES * angle / CIRCLE,
            };
            let whole = (length.hypot(arc.rise as f32) / longest).floor();
            return whole.max(least.ceil()).into();
        }
        let least = (self.build.circle * (angle / CIRCLE)).ceil();
        let pieces = (length / longest).floor().max(least);
        let piece = length / pieces;
        let size = piece.clamp(shortest, longest);
        let pieces = match length / size {
            _ if (shortest..=longest).contains(&piece) => pieces,
            // The last piece gets what is left over, unless that is next to nothing.
            pieces if version < [2, 0, 9, 5] && pieces.fract() * size > 1e-4 => pieces,
            pieces if version < [2, 0, 9, 5] || piece < shortest => pieces.floor(),
            pieces => pieces.ceil(),
        };
        pieces.into()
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
            ('G', "0" | "1" | "2" | "3") => {
                if self.reset {
                    r.warn("The file goes back to the limits that Marlin was built with (M502). This went by the ones in your settings.");
                }
                if self.build.no_arcs && matches!(*number, "2" | "3") {
                    r.warn("The file uses G2/G3 arcs, but this Marlin was built without them, so it would skip them.");
                }
                return Ok(false);
            }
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
            ('M', "501" | "502") => {
                self.reset = *number == "502";
                (*l, self.retraction) = self.saved.unwrap_or((*l, self.retraction));
                r.limits_changed();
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
    /// The same as whole steps a second.
    nominal_rate: u64,
    /// The slowest speed it can start or end at, squared.
    rest2: f64,
    /// How fast it may be entered, and how fast it will be given what is queued behind it.
    max_entry2: f64,
    entry2: f64,
    pressure: Pressure,
}

/// What linear advance needs more interrupts for.
#[derive(Clone, Copy)]
enum Pressure {
    Off,
    /// Each step of pressure, so many a second while the speed changes.
    Steps(f64),
    /// Since 2.1.1 a share of all steps, and of those a second that the pressure adds while the speed changes.
    Share {
        share: f64,
        added: f64,
    },
}

impl Pressure {
    /// How many more there are for each regular one. `change` is 1 while the speed goes up, and -1 while it goes down.
    fn interrupts(self, rate: u64, ticks: u64, change: f64) -> f64 {
        let a_second = match self {
            Self::Off => return 0.0,
            Self::Steps(a_second) => a_second * change.abs(),
            Self::Share { share, added } => share * (rate as f64 + change * added).abs(),
        };
        a_second / TIMER as f64 * (ticks as f64 - 2.0 * INTERRUPT).max(0.0)
    }
}

impl Build {
    fn since_2_1_3(&self) -> bool {
        self.version >= [2, 1, 3, 0]
    }

    /// 2.1.1 and 2.0.9.5 got a planner that was partly rewritten. It also gets to know the radius of an arc, and how much
    /// of it is still to come.
    fn reworked(&self) -> bool {
        self.version >= [2, 1, 1, 0] || ([2, 0, 9, 5]..[2, 1, 0, 0]).contains(&self.version)
    }

    /// Whether this version misses that a move speeds up too fast for one of its motors. Until 2.0.8 it checked that in
    /// 32 bits, which can overflow. `rate` is in steps a second squared, for the motor that takes the most steps.
    fn overlooks(&self, axis: usize, rate: f64, count: &[f64; 4], most: f64, l: &Limits) -> bool {
        const FULL: f64 = 4_294_967_296.0;
        let allowed = |axis: usize| (l.accel[axis] * l.steps[axis]).floor();
        let highest = (0..4).map(allowed).fold(1.0, f64::max);
        // It works out longer moves with fractions, which don't overflow.
        self.version < [2, 0, 8, 0]
            && most <= ((FULL - 1.0) / highest).floor()
            && rate.ceil() * count[axis] % FULL <= allowed(axis) * most
    }

    /// How many times the interrupt runs for each step, as a power of two.
    fn smoothing(&self, rate: u64) -> u32 {
        // As long as interrupts take less than half of the time, or all of it before 2.0.6.
        let share = if self.version < [2, 0, 6, 0] { 1 } else { 2 };
        let most = PROCESSOR / self.cycles / share;
        let mut times = 0;
        while self.smooth && rate << (times + 1) < most {
            times += 1;
        }
        times
    }
}

/// How the speed changes over time, in steps a second and ticks of the timer.
enum Ramp {
    Straight {
        from: u64,
        to: u64,
        /// Steps a second for each tick, times 2^24.
        pace: u64,
    },
    /// S_CURVE_ACCELERATION, in the numbers that Marlin has worked out for it.
    Curve {
        from: u64,
        to: u64,
        ticks: u64,
        inverse: u64,
    },
}

impl Ramp {
    /// The curve goes from one speed to the other in the time that a straight ramp would take.
    fn curve(from: u64, to: u64, accel: u64) -> Self {
        let ticks = (from.abs_diff(to) as f32 / accel as f32 * TIMER as f32) as u64;
        Self::Curve {
            from,
            to,
            ticks,
            inverse: u64::from(u32::MAX) / ticks.max(1),
        }
    }

    fn rate(&self, elapsed: u64) -> u64 {
        match *self {
            Self::Straight { from, to, pace } => {
                let change = (elapsed * pace + 0x80_0000) >> 24;
                match from < to {
                    true => (from + change).min(to),
                    false => from.saturating_sub(change).max(to),
                }
            }
            Self::Curve { to, ticks, .. } if elapsed >= ticks => to,
            Self::Curve {
                from, to, inverse, ..
            } => {
                let t = (elapsed * inverse) & 0xffff_ffff;
                let change = to as i64 - from as i64;
                let power = |f: u64| (f * t) >> 32;
                let cubed = power(power(t));
                let (fourth, fifth) = (power(cubed), power(power(cubed)));
                let half = |f: u64| (f >> 1) as i64;
                let rate = ((128 * from as i64) << 31)
                    + change * (1280 * half(cubed) - 1920 * half(fourth) + 768 * half(fifth));
                (rate >> 38) as u64
            }
        }
    }
}

impl Block {
    fn gain2(&self) -> f64 {
        2.0 * self.dist * self.accel
    }

    /// How long Marlin's stepper interrupt takes over the move, the speed it gets to, and how long it holds that. Each
    /// step takes a whole number of ticks, set by the speed at which it starts. That adds up at the slow ends of a move.
    fn step_through(&self, entry: f32, exit: f32, build: &Build) -> (f64, f64, f64) {
        let since_2_1_3 = build.since_2_1_3();
        let per_mm = self.steps / self.dist;
        let nominal = self.nominal_rate;
        let share = 1.0 / (self.nominal2 as f32).sqrt();
        let whole = |speed: f32| match since_2_1_3 {
            true => (speed * per_mm as f32).round().max(1.0) as u64,
            false => ((nominal as f32 * (speed * share)).ceil() as u64).max(SLOWEST_RATE),
        };
        let (first, last) = (whole(entry), whole(exit));
        let accel = (self.accel * per_mm).round().max(1.0);
        // In single precision like Marlin, because the last digit can decide about one step more.
        let (rises, steps) = (accel as f32, self.steps as f32);
        let square = |rate: u64| rate as f32 * rate as f32;
        let ramp = |slow: u64| match build.reworked() {
            true => (square(nominal) - square(slow)) * (0.5 / rises),
            false => (square(nominal) - square(slow)) / (rises * 2.0),
        };
        // Older versions can plan a move to end faster than it goes. It doesn't speed up for that.
        let (up, down) = (ramp(first), ramp(last).max(0.0));
        let (mut speeds_up, mut brakes) = match since_2_1_3 {
            true => (up.ceil().max(0.0), down.ceil()),
            false => (up.ceil().max(0.0), down.floor()),
        };
        let mut peak = nominal;
        if speeds_up + brakes > steps {
            let slower = square(last.min(nominal)) - square(first);
            let middle = match build.reworked() {
                true => (steps + up - down) * 0.5,
                false => (rises * 2.0 * steps + slower) / (rises * 4.0),
            };
            let middle = match since_2_1_3 {
                true => middle.round(),
                false => middle.ceil(),
            };
            speeds_up = middle.clamp(0.0, steps);
            brakes = steps - speeds_up;
            peak = (square(first) + 2.0 * rises * speeds_up).sqrt() as u64;
            if since_2_1_3 {
                peak = peak.min(nominal);
            }
        }
        let pace = (accel as f32 * (0x100_0000 as f32 / TIMER as f32)) as u64;
        let ramp = |from: u64, to: u64| match build.s_curves {
            true => Ramp::curve(from, to, accel as u64),
            false => Ramp::Straight { from, to, pace },
        };

        // From here on it counts runs of the interrupt instead of steps.
        let smoothing = build.smoothing(nominal);
        let ticks = |rate: u64| TIMER / (rate << smoothing);
        let runs = (steps as u64) << smoothing;
        // Older versions go on speeding up for one more, and start to brake one later.
        let late = u64::from(!since_2_1_3);
        let speeds_up = (((speeds_up as u64) << smoothing) + late).min(runs);
        let brakes_from = (((steps - brakes) as u64) << smoothing) + late;

        let mut rate = first;
        // The timer counts from 0 up to the number it gets, which takes a tick more than Marlin thinks.
        let mut total = ticks(first) + 1;
        let mut elapsed = match build.version {
            _ if since_2_1_3 => ticks(first) / 2,
            v if v >= [2, 1, 1, 0] => ticks(first),
            _ => 0,
        };
        let mut braked = elapsed;
        let mut more = self.pressure.interrupts(first, ticks(first), 1.0);
        let faster = ramp(first, if build.s_curves { peak } else { nominal });
        for _ in 1..speeds_up {
            rate = faster.rate(elapsed);
            let step = ticks(rate);
            total += step + 1;
            more += self.pressure.interrupts(rate, step, 1.0);
            elapsed += step;
            braked = 0;
        }
        let done = speeds_up.max(1);
        let cruises = brakes_from.clamp(done, runs) - done;
        let cruise_ticks = ticks(nominal);
        total += cruises * (cruise_ticks + 1);
        more += cruises as f64 * self.pressure.interrupts(nominal, cruise_ticks, 0.0);
        if cruises > 0 {
            braked = cruise_ticks / 2;
        }
        let top = if cruises > 0 { nominal } else { rate };
        // The newer versions brake from the speed they cruise at, starting half a step in.
        let from = match (build.s_curves, since_2_1_3) {
            (true, _) => peak,
            (_, true) => top,
            _ => rate,
        };
        let slower = ramp(from, last);
        elapsed = if since_2_1_3 { braked } else { 0 };
        for _ in done + cruises..runs {
            rate = slower.rate(elapsed);
            let step = ticks(rate);
            total += step + 1;
            elapsed += step;
            more += self.pressure.interrupts(rate, step, -1.0);
        }
        let seconds = |ticks: f64| ticks / TIMER as f64;
        (
            seconds(total as f64 + more),
            top as f64 / per_mm,
            seconds((cruises * (cruise_ticks + 1)) as f64),
        )
    }
}

/// What the corner after a move depends on. Speeds are in single precision, because they end up as a whole number of
/// steps a second. Corners at a round speed are common, and there the last digit decides about one more.
pub(crate) struct Last {
    /// Direction, including the extruder's.
    pub unit: [f64; 4],
    /// Speed of each motor.
    pub speed: [f32; 4],
    pub nominal: f32,
    /// Speed from which the motors can stop at once.
    pub safe: f32,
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
        let block = self.queue.pop_front().expect("something is queued");
        let exit2 = self.queue.front().map_or(block.rest2, |next| next.entry2);
        let [entry, exit] = [block.entry2, exit2].map(|v2| (v2 as f32).sqrt());
        let (time, top, cruise) = block.step_through(entry, exit, &self.build);
        plan.add(&block.ask, time, top, cruise);
        self.moving = !self.queue.is_empty();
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
        if most < self.build.min_steps {
            return;
        }
        self.position = target;
        self.exact = to.to;
        // In single precision like Marlin. At a round speed that can decide whether steps take a tick more or less.
        let single: [f32; 4] = from_fn(|i| steps[i] as f32 * (1.0 / l.steps[i] as f32));
        let d = single.map(f64::from);
        let axes = count[X].max(count[Y]).max(count[Z]);
        let [x, y, z, _] = if delta {
            piece.map(|d| d as f32)
        } else {
            single
        };
        let single = match axes >= self.build.min_steps {
            true => length.map_or((x * x + y * y + z * z).sqrt(), |mm| mm as f32),
            false => single[E].abs(),
        };
        let dist = f64::from(single);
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
        // This is how Marlin applies M220, and at 100% it can still change the last digit.
        let speed = ask.speed as f32 * 0.01 * 100.0;
        // How many moves like this one would fit in a second.
        let mut fit_in = speed.max(slowest.max(self.build.lowest_speed) as f32) * (1.0 / single);
        if !delta && (2..l.buffer / 2).contains(&waiting) {
            // Slow short moves down while the buffer is still filling up. Deltas would do that all the time.
            let time = (1e6 / fit_in).round() as i64;
            let short = (l.min_segment_time * 1e6).round() as i64 - time;
            if short > 0 {
                fit_in = 1e6 / (time + 2 * short / waiting as i64) as f32;
            }
        }
        let limited = l.motors.as_limited(&self.build).of(d);
        let rate = limited.map(|d| d / dist);
        let speed = limited.map(|d| d as f32 * fit_in);
        let slower = fit(&speed, &l.speed);
        let speed = speed.map(|v| v * slower);
        let nominal = single * fit_in * slower;
        let nominal_rate = (most as f32 * fit_in).ceil() * slower;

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
            for (i, limit) in l.accel.iter().enumerate() {
                let limit = limit * l.steps[i] * dist / count[i];
                let rate = accel * most / dist;
                if accel > limit && !self.build.overlooks(i, rate, &count, most, &l) {
                    accel = limit;
                }
            }
        }

        let steps_per_mm = most / dist;
        let nominal2 = f64::from(nominal).powi(2);
        // The older planner stops at 0.05 mm/s.
        let since_2_1_3 = self.build.since_2_1_3();
        let stop2 = match since_2_1_3 {
            true => (0.5 * accel / steps_per_mm).min(nominal2),
            false => 0.0025,
        };
        // Before 2.0.6 the extruder didn't count for the length of this.
        let cartesian = matches!(l.motors, Motors::Cartesian);
        let size = match cartesian && self.build.version < [2, 0, 6, 0] {
            true => 1.0,
            false => dot(&rate, &rate).sqrt(),
        };
        let unit = rate.map(|r| r / size);
        let safe = match l.corner {
            Corner::Jerk(jerk) => safe_speed(&speed, nominal, &jerk),
            Corner::Deviation(_) => 0.0,
        };
        let max_entry2 = match (l.corner, &self.last) {
            (Corner::Deviation(mm), Some(last)) => {
                let corner = Corner2 {
                    dist,
                    unit,
                    accel,
                    rest2: stop2,
                    curve: to.curve.as_ref().filter(|_| self.build.reworked()),
                };
                let nominals = nominal2.min(f64::from(last.nominal).powi(2));
                self.deviation2(mm, &corner, last).min(nominals)
            }
            (Corner::Jerk(mut jerk), Some(last)) if since_2_1_3 => {
                if d[E] < 0.0 {
                    jerk[E] += self.eased;
                }
                let shared = nominal.min(last.nominal);
                let (scale, old) = (shared / nominal, shared / last.nominal);
                let jump = from_fn(|i| speed[i] * scale - last.speed[i] * old);
                (shared * fit(&jump, &jerk)).powi(2).into()
            }
            (Corner::Jerk(jerk), Some(last)) => {
                let (corner, _) = jerk_corner(&speed, nominal, safe, last, &jerk);
                corner.powi(2).into()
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
        let pressure = match advance > 0.0 {
            false => Pressure::Off,
            true if self.build.version < [2, 1, 1, 0] => {
                Pressure::Steps(advance * rate[E] * accel * l.steps[E])
            }
            true => {
                // Four to eight times as often as the extruder steps, or as often as the busiest motor.
                let halved = (most / (8.0 * count[E])).log2().floor() + 1.0;
                Pressure::Share {
                    share: 0.5f64.powf(halved.max(0.0)),
                    added: advance * accel * steps_per_mm,
                }
            }
        };
        self.queue.push_back(Block {
            ask,
            pressure,
            dist,
            steps: most,
            accel,
            nominal2,
            nominal_rate: nominal_rate as u64,
            rest2: stop2,
            max_entry2: max_entry2.max(stop2),
            entry2: stop2,
        });
        // Pieces of an arc know that more is coming.
        let more = |c: &gcode::Curve| c.left > 0.0 && self.build.reworked();
        let exit2 = to.curve.filter(more).map_or(stop2, |c| {
            let accel = l.accel[X].min(l.accel[Y]);
            // Some versions took the acceleration of Y for its speed here.
            let version = self.build.version;
            let mixed_up = ([2, 1, 1, 0]..=[2, 1, 2, 0]).contains(&version);
            let y = match mixed_up || version == [2, 0, 9, 5] {
                true => l.accel[Y],
                false => l.speed[Y],
            };
            let speed = l.speed[X].min(y).min(ask.speed);
            let turn2 = accel * c.radius as f64;
            (speed * speed)
                .min(turn2)
                .min(2.0 * accel * c.left as f64)
                .max(stop2)
        });
        self.look_back(exit2);
    }

    /// Walk back from the newest move, and raise how fast each can start as far as braking allows. Then walk forward,
    /// because the one before may be too short to get that fast. Like Marlin, don't slow a move down again once
    /// either of its limits is reached, even if an arc promised more room to brake than there is.
    fn look_back(&mut self, mut exit2: f64) {
        let settled = if self.moving { 2 } else { 1 };
        let mut raised = self.queue.len();
        for block in self.queue.iter_mut().skip(settled).rev() {
            let entry2 = block.max_entry2.min(exit2 + block.gain2());
            if entry2 == block.entry2 || block.entry2 == block.max_entry2 {
                break;
            }
            block.entry2 = entry2;
            exit2 = entry2;
            raised -= 1;
        }
        for i in raised..self.queue.len() {
            let before = &self.queue[i - 1];
            let (gain2, reach2) = (before.gain2(), before.entry2 + before.gain2());
            // Marlin doesn't check this after a move that can get to its own top speed.
            let check = before.nominal2 > gain2;
            let block = &mut self.queue[i];
            if check && reach2 < block.entry2 {
                block.entry2 = reach2.max(block.rest2);
                block.max_entry2 = block.entry2;
            }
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
        if self.build.version < [2, 0, 6, 0] && m.dist < 1.0 {
            // What Marlin had for this angle back then, a bit on the safe side.
            let rough = (-40f64.to_radians() * cos * cos - 50f64.to_radians()) * cos + PI / 2.0;
            let left = PI - (rough - 0.18);
            return match left < PI / 4.0 {
                true => corner2.min(m.dist / left * accel),
                false => corner2,
            };
        }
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
    curve: Option<&'a Curve>,
}

pub(crate) fn dot(a: &[f64; 4], b: &[f64; 4]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Largest factor up to 1 that keeps every speed within its limit.
pub(crate) fn fit(speeds: &[f32; 4], limits: &[f64; 4]) -> f32 {
    let ratios = speeds.iter().zip(limits);
    let ratios = ratios.map(|(v, most)| *most as f32 / v.abs());
    ratios.fold(1.0, f32::min)
}

/// The speed from which all motors can stop at once, by the same steps as Marlin.
pub(crate) fn safe_speed(speed: &[f32; 4], nominal: f32, jerk: &[f64; 4]) -> f32 {
    let mut safe = nominal;
    for (v, most) in speed.iter().zip(jerk) {
        let (v, most) = (v.abs(), *most as f32);
        if v > most {
            safe = match safe < nominal {
                true => safe.min(nominal * most / v),
                false => nominal * (most / v),
            };
        }
    }
    safe
}

/// The corner rule from Průša's firmware, which Marlin used until 2.1.2. Also says if it is as good as a stop.
pub(crate) fn jerk_corner(
    speed: &[f32; 4],
    nominal: f32,
    safe: f32,
    last: &Last,
    jerk: &[f64; 4],
) -> (f32, bool) {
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
        let most = jerk[i] as f32;
        if jump > most {
            factor *= most / jump;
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
        // Before 2.0.6 pieces of an arc were planned as if they were 1 mm long. From 2.0.5.3 on, except for the last.
        let last = |c: &Curve| c.left == 0.0 && self.build.version >= [2, 0, 5, 3];
        let old = |c: &&Curve| !self.build.real_arcs && !last(c);
        let length = to.curve.as_ref().filter(old).map(|_| ARC_PIECE[1].into());
        let Motors::Delta(delta) = &self.limits.motors else {
            return self.push(to, length, plan);
        };
        if delta.carriages(to.to).iter().any(|height| height.is_nan()) {
            plan.unreachable += 1;
            return;
        }
        // The towers have to bend each line, so it is cut up. Before 2.1.3 moves straight up weren't.
        let from = self.piece;
        let d: [f64; 4] = from_fn(|i| to.to[i] - from[i]);
        let across = d[X] != 0.0 || d[Y] != 0.0;
        let (mut pieces, mut length) = (1.0f32, length);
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
            (pieces, length) = (whole, Some((dist / whole).into()));
        }
        // Marlin adds them up in single precision, which can decide if one is too short to count.
        let mut at = from.map(|v| v as f32);
        let part: [f32; 4] = from_fn(|i| (to.to[i] as f32 - at[i]) * (1.0 / pieces));
        for _ in 1..pieces as usize {
            at = from_fn(|i| at[i] + part[i]);
            let piece = gcode::Move {
                to: at.map(f64::from),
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
