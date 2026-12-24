//! RepRapFirmware 3, as on Duet boards.
//!
//! Follows src/Movement/{DDA,DDARing}.cpp and src/GCodes/ from RepRapFirmware, copyright (C) 2014-2026 David
//! Crocker and Duet3D, GNU GPLv3.

use std::array::from_fn;
use std::collections::VecDeque;
use std::path::Path;

use crate::gcode::{self, apply, Arc, Command, Reader, Retraction, Words, E, X, Y, Z};
use crate::plan::{Ask, Kind, Plan};
use crate::{load, Firmware, Planner, Raise};

/// A move's speeds become final this long before it starts, in seconds.
const PREPARE_AHEAD: f64 = 0.05;
/// More moves are let in while less than this is waiting, leaving out the first, or while less than
/// `MOST_WAITING` is waiting in all. In seconds.
const ENOUGH_WAITING: f64 = 0.5;
const MOST_WAITING: f64 = 2.0;
/// Speeding up or braking for less than this many seconds is left out.
const SHORTEST_RAMP: f64 = 10.0 / 750_000.0;

/// Commands that stop the print for a time that isn't in the file. Any T does too.
const WAITS: [&str; 15] = [
    "G29", "G30", "G31", "G32", "M0", "M1", "M25", "M116", "M191", "M226", "M291", "M600", "M701",
    "M702", "M703",
];

#[derive(Clone, Copy, PartialEq)]
pub struct Limits {
    /// M203 and M201, for X, Y, Z and E. Where axes share motors these hold for the motors too.
    pub speed: [f64; 4],
    pub min_speed: f64,
    pub accel: [f64; 4],
    /// M204 P and T.
    pub print_accel: f64,
    pub travel_accel: f64,
    /// Speed each axis may gain or lose at once. M205 can lower it from what M566 allows.
    pub jerk: [f64; 4],
    pub max_jerk: [f64; 4],
    /// `M566 P1`. Without it the printer stops between printing, travel and other moves.
    pub join_all: bool,
    /// M572 S, in seconds.
    pub advance: f64,
    /// M595 P, how many moves the queue holds.
    pub queue: usize,
    /// How long the input shaper of M593 takes. Moves that don't print wait for it after ones that do.
    pub shaper: f64,
}

/// How the motors move the nozzle, from M669 or M665.
#[derive(Clone, Copy)]
struct Motion {
    name: &'static str,
    /// How far each motor goes for a mm of each axis, as `motors[axis][motor]`. `None` is for deltas, which have one
    /// limit for any direction across the bed instead.
    motors: Option<[[f64; 3]; 3]>,
    /// Into how many pieces a second moves are cut, and how short those may get.
    pieces: Option<(f64, f64)>,
}

const UNSHARED: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const COREXY: [[f64; 3]; 3] = [[1.0, 1.0, 0.0], [1.0, -1.0, 0.0], [0.0, 0.0, 1.0]];
const COREXZ: [[f64; 3]; 3] = [[1.0, 0.0, 1.0], [0.0, 1.0, 0.0], [3.0, 0.0, -3.0]];
const MARKFORGED: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [-1.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

impl Motion {
    /// The kind that `M669 K` says, by number or name.
    fn new(kind: &str) -> Result<Self, String> {
        let plain = kind.trim_matches('"').to_ascii_lowercase();
        let (name, motors) = match plain.replace(['-', '_'], "").as_str() {
            "0" | "cartesian" => ("cartesian", Some(UNSHARED)),
            "1" | "corexy" => ("corexy", Some(COREXY)),
            "2" | "corexz" => ("corexz", Some(COREXZ)),
            "3" | "lineardelta" => ("delta", None),
            "5" | "corexyu" => ("corexyu", Some(COREXY)),
            "8" | "corexyuv" => ("corexyuv", Some(COREXY)),
            "11" | "markforged" => ("markforged", Some(MARKFORGED)),
            _ => {
                return Err(format!(
                    "printers with M669 K{kind} running RepRapFirmware aren't supported"
                ))
            }
        };
        Ok(Self {
            name,
            motors,
            pieces: motors.is_none().then_some((100.0, 0.2)),
        })
    }

    /// Whether moves across the bed also use the motor that M201 Z and M203 Z are for.
    fn shares_z(&self) -> bool {
        let motors = self.motors.unwrap_or(UNSHARED);
        motors[X][Z] != 0.0 || motors[Y][Z] != 0.0
    }
}

/// What versions and boards do differently.
#[derive(Clone, Copy)]
struct Build {
    since_3_7: bool,
    /// Made with S-curves in it, even if they are off. Then moves join up in another way.
    has_s_curves: bool,
}

#[derive(Clone)]
pub struct RepRap {
    build: Build,
    motion: Motion,
    limits: Limits,
    /// M207
    retraction: Retraction,
    filament_diameter: f64,
    /// M83 in config.g also holds for the files it prints.
    relative_e: bool,
    warnings: Vec<String>,
}

/// A config.g.
pub fn recognise(text: &str) -> bool {
    text.lines().any(|l| {
        let l = l.trim_start();
        l.starts_with("M566 ") || l.starts_with("M584 ") || l.starts_with("M98 P")
    })
}

/// Read config.g, with the files that it runs by M98 where it runs them. Names are looked up on the SD card, where
/// config.g is in the folder sys. `missing` gets the ones that aren't here.
fn read_all(
    path: &Path,
    sys: &Path,
    depth: usize,
    missing: &mut Vec<String>,
) -> Result<String, String> {
    let mut all = String::new();
    for line in load(path)?.lines() {
        let Some(name) = line.trim_start().strip_prefix("M98 P") else {
            all += line;
            all.push('\n');
            continue;
        };
        let name = match name.strip_prefix('"') {
            Some(quoted) => quoted.split('"').next().unwrap_or_default(),
            None => name.split([' ', ';']).next().unwrap_or_default(),
        };
        let from_root = name.trim_start_matches("0:").strip_prefix('/');
        let places = match (from_root, sys.parent()) {
            (Some(rest), Some(root)) => {
                [root.join(rest), sys.join(rest.trim_start_matches("sys/"))]
            }
            _ => [sys.join(name), sys.join(name)],
        };
        match places.iter().find(|file| file.is_file()) {
            Some(file) if depth < 8 => all += &read_all(file, sys, depth + 1, missing)?,
            _ => missing.push(name.into()),
        }
    }
    Ok(all)
}

/// Major and minor version, from the reply to M115.
fn version(config: &str) -> Option<(u32, u32)> {
    let version = config.split("FIRMWARE_VERSION:").nth(1)?.trim_start();
    let mut numbers = version.split('.').map(|n| n.parse().ok());
    Some((numbers.next()??, numbers.next()??))
}

/// The first extruder's value, in a list such as `E3000:3000`.
fn first(w: &Words, letter: char) -> Result<Option<f64>, String> {
    let read = |v: &str| {
        let v = v.split(':').next().unwrap_or_default();
        v.parse().map_err(|_| format!("can't read {letter}"))
    };
    w.text(letter).map(read).transpose()
}

impl RepRap {
    pub fn read(path: &Path) -> Result<Self, String> {
        let mut missing = Vec::new();
        let sys = path.parent().unwrap_or(Path::new(""));
        let config = &read_all(path, sys, 0, &mut missing)?;
        // The larger boards start with a longer queue. Comments in config.g usually name the board.
        let large = ["6HC", "6XD"].iter().any(|board| config.contains(board));
        let since_3_7 = version(config).map_or(true, |version| version >= (3, 7));
        let has_s_curves = since_3_7 && config.contains("6HC");
        // RepRapFirmware's own defaults, for whatever config.g leaves out.
        let printer = Self {
            build: Build {
                since_3_7,
                has_s_curves,
            },
            motion: Motion::new("0")?,
            limits: Limits {
                speed: [100.0, 100.0, 20.0, 100.0],
                min_speed: 0.5,
                accel: [1000.0, 1000.0, 200.0, 500.0],
                print_accel: 50_000.0,
                travel_accel: 50_000.0,
                jerk: [15.0, 15.0, 10.0, 5.0],
                max_jerk: [15.0, 15.0, 10.0, 5.0],
                join_all: false,
                advance: 0.0,
                queue: if large { 60 } else { 40 },
                shaper: 0.0,
            },
            retraction: Retraction {
                length: 2.0,
                speed: 1000.0 / 60.0,
                extra: 0.0,
                return_speed: 1000.0 / 60.0,
                hop: 0.0,
                hop_speed: [10_000.0; 2],
                stops: false,
            },
            filament_diameter: 1.75,
            relative_e: false,
            warnings: Vec::new(),
        };
        // Only M codes set limits. Moves and pauses in it can hold expressions, which aren't worth failing on.
        let settings = config.lines().map(|l| l.trim_start());
        let settings: Vec<_> = settings.filter(|l| !l.starts_with(['G', 'T'])).collect();
        let (mut printer, reader) = apply(&settings.join("\n"), printer)?;
        printer.relative_e = reader.state.relative_e;
        printer.warnings = reader.warnings;
        for name in missing {
            printer.warnings.push(format!(
                "{name} is run by the config but wasn't found, so limits set there are missing"
            ));
        }
        Ok(printer)
    }
}

/// How long an input shaper takes, from what M593 says.
fn shaper_time(w: &Words) -> Result<f64, String> {
    let kind = w.text('P').unwrap_or_default().trim_matches('"');
    // In periods of the vibration it cancels.
    let periods = match kind.to_lowercase().as_str() {
        "none" => 0.0,
        "mzv" => 0.75,
        "zvd" => 1.0,
        "zvdd" | "ei2" => 1.5,
        "zvddd" | "ei3" => 2.0,
        "custom" => match w.text('T') {
            Some(delays) => {
                let last = delays.rsplit(':').next().unwrap_or_default();
                return last.parse().map_err(|_| "can't read T".into());
            }
            None => 0.5 * w.text('H').map_or(0.0, |h| h.split(':').count() as f64),
        },
        _ => return Err(format!("{kind} isn't an input shaper this tool knows")),
    };
    let frequency = w.get('F')?.unwrap_or(40.0);
    let damping = w.get('S')?.unwrap_or(0.05);
    Ok(periods / (frequency * (1.0 - damping * damping).sqrt()))
}

impl Firmware for RepRap {
    type Limits = Limits;
    type Planner = Ring;

    fn name(&self) -> String {
        format!("{} printer running RepRapFirmware", self.motion.name)
    }

    fn filament_diameter(&self) -> f64 {
        self.filament_diameter
    }

    fn limits(&self) -> Limits {
        self.limits
    }

    fn planner(&self) -> Ring {
        Ring {
            build: self.build,
            motion: self.motion,
            limits: self.limits,
            position: [0.0; 4],
            moves: VecDeque::new(),
            settled: 0,
            waiting: 0.0,
            busy_until: 0.0,
            now: 0.0,
        }
    }

    fn begin(&self, r: &mut Reader) {
        r.state.relative_e = self.relative_e;
        for warning in &self.warnings {
            r.warn(warning);
        }
    }

    fn arc_pieces(&self, arc: &Arc) -> f64 {
        // At most 5 µm off the true arc, and at most 200 pieces a second.
        let piece = (8.0 * arc.radius * 0.005).sqrt().min(arc.speed / 200.0);
        (arc.radius * arc.angle / piece.clamp(0.02, 1.0) + 0.8).floor()
    }

    fn raises(&self) -> Vec<Raise<Limits>> {
        // With shared motors, a limit for Z holds up moves across the bed too.
        let shares_z = self.motion.shares_z();
        let across: &'static [usize] = if shares_z { &[X, Y, Z] } else { &[X, Y] };
        let or = |with_z, without| if shares_z { with_z } else { without };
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
                    "M201 X, Y and Z, M204, and accelerations in the slicer",
                    "M201 X and Y, M204, and accelerations in the slicer",
                ),
                &[],
                move |l: &mut Limits, f| {
                    for axis in across {
                        l.accel[*axis] *= f;
                    }
                    l.print_accel *= f;
                    l.travel_accel *= f;
                },
            ),
            Raise::new(
                "Corner speed",
                "M566 X and Y, and jerk in the slicer",
                &[],
                |l: &mut Limits, f| {
                    for axis in [X, Y] {
                        l.jerk[axis] *= f;
                        l.max_jerk[axis] *= f;
                    }
                },
            ),
            Raise::new(
                "Extruder corner speed",
                "M566 E",
                &[],
                |l: &mut Limits, f| {
                    l.jerk[E] *= f;
                    l.max_jerk[E] *= f;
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
                    "M566 Z and Z speed in the slicer",
                    "M203 Z, M201 Z, M566 Z and Z speed in the slicer",
                ),
                &[Kind::Z],
                move |l: &mut Limits, f| {
                    if !shares_z {
                        l.speed[Z] *= f;
                        l.accel[Z] *= f;
                    }
                    l.jerk[Z] *= f;
                    l.max_jerk[Z] *= f;
                },
            ),
            Raise::new(
                "Retraction",
                "M203 E, M201 E and retraction speed",
                &[Kind::Retraction],
                |l: &mut Limits, f| {
                    l.speed[E] *= f;
                    l.accel[E] *= f;
                },
            ),
        ];
        raises.push(Raise::new(
            "Look-ahead",
            "M595 P doubled, if the board has the memory",
            &[],
            |l: &mut Limits, _| l.queue *= 2,
        ));
        if !self.limits.join_all {
            raises.push(Raise::new(
                "Stops between moves",
                "M566 P1, so printing and travel can join up",
                &[],
                |l: &mut Limits, _| l.join_all = true,
            ));
        }
        if self.limits.shaper > 0.0 {
            raises.push(Raise::new(
                "Input shaper waits",
                "M593 off, or at a higher frequency",
                &[],
                |l: &mut Limits, _| l.shaper = 0.0,
            ));
        }
        raises
    }

    fn command(&mut self, command: &Command, r: &mut Reader) -> Result<bool, String> {
        let (letter, number, w) = match command {
            Command::Code(letter, number, w) => (*letter, *number, w),
            Command::Named(name, _) => {
                if matches!(name.as_str(), "IF" | "ELIF" | "ELSE" | "WHILE") {
                    r.warn("There are conditions in it. Every line was read as if it ran once.");
                }
                return Ok(true);
            }
        };
        let l = &mut self.limits;
        let axes = [(X, 'X'), (Y, 'Y'), (Z, 'Z'), (E, 'E')];
        match (letter, number) {
            // M220 and M221 leave moves of the extruder alone as they are.
            ('G', "0" | "1") => r.line(w, w.has('X') || w.has('Y') || w.has('Z'))?,
            ('G', "10")
                if !['L', 'P', 'R', 'S', 'X', 'Y', 'Z']
                    .iter()
                    .any(|c| w.has(*c)) =>
            {
                r.retract(self.retraction, false);
            }
            ('G', "10") => {}
            ('G', "11") => r.recover(false),
            ('M', "201" | "203" | "205" | "566") => {
                // M203 and M566 are in mm/min.
                let scale = match number {
                    "203" | "566" => 1.0 / 60.0,
                    _ => 1.0,
                };
                for (axis, letter) in axes {
                    let Some(value) = first(w, letter)?.map(|v| v * scale) else {
                        continue;
                    };
                    match number {
                        "201" => l.accel[axis] = value.max(0.1),
                        "203" => l.speed[axis] = value,
                        "205" => l.jerk[axis] = value.max(0.1).min(l.max_jerk[axis]),
                        _ => {
                            l.max_jerk[axis] = value.max(0.1);
                            l.jerk[axis] = l.max_jerk[axis];
                        }
                    }
                }
                if number == "201" && w.get('T')?.unwrap_or(0.0) > 0.0 {
                    r.warn("S-curve acceleration (M201 T) isn't supported. If it is on, the print takes longer than this.");
                }
                match number {
                    "203" => l.min_speed = w.get('I')?.map_or(l.min_speed, |i| i * scale),
                    "566" => l.join_all = w.get('P')?.map_or(l.join_all, |p| p != 0.0),
                    _ => {}
                }
                r.limits_changed();
            }
            ('M', "204") => {
                if w.set('S', &mut l.print_accel)? {
                    l.travel_accel = l.print_accel;
                }
                w.set('P', &mut l.print_accel)?;
                w.set('T', &mut l.travel_accel)?;
                r.limits_changed();
            }
            ('M', "207") => {
                let retraction = &mut self.retraction;
                w.set('S', &mut retraction.length)?;
                w.set('R', &mut retraction.extra)?;
                w.set('Z', &mut retraction.hop)?;
                if let Some(speed) = w.get('F')? {
                    (retraction.speed, retraction.return_speed) = (speed / 60.0, speed / 60.0);
                }
                retraction.return_speed = w.get('T')?.map_or(retraction.return_speed, |t| t / 60.0);
            }
            ('M', "404") => {
                w.set('N', &mut self.filament_diameter)?;
            }
            ('M', "572") => {
                if let Some(advance) = first(w, 'S')? {
                    l.advance = advance;
                    r.stop();
                    r.limits_changed();
                }
            }
            ('M', "593") => {
                l.shaper = shaper_time(w)?;
                r.stop();
                r.limits_changed();
            }
            ('M', "595") => {
                if let Some(moves) = w.get('P')? {
                    l.queue = l.queue.max(moves as usize);
                    r.stop();
                    r.limits_changed();
                }
            }
            ('M', "665") => self.motion = Motion::new("3")?,
            // From older configs.
            ('M', "667") => {
                if let Some(kind) = w.text('S') {
                    self.motion = Motion::new(kind)?;
                }
            }
            ('M', "669") => {
                let motion = &mut self.motion;
                if let Some(kind) = w.text('K') {
                    *motion = Motion::new(kind)?;
                }
                let (mut a_second, mut shortest) = motion.pieces.unwrap_or((100.0, 0.2));
                if w.set('S', &mut a_second)? | w.set('T', &mut shortest)? {
                    motion.pieces =
                        (a_second > 0.0 && shortest > 0.0).then_some((a_second, shortest));
                }
                // How far an axis turns each motor, as X1:1:0. On a delta X and Y are for extra towers.
                if let Some(motors) = &mut motion.motors {
                    for (row, letter) in motors.iter_mut().zip(['X', 'Y', 'Z']) {
                        if let Some(list) = w.text(letter) {
                            let mut shares = list.split(':').map(str::parse);
                            for share in row {
                                *share = shares
                                    .next()
                                    .unwrap_or(Ok(0.0))
                                    .map_err(|_| format!("can't read {letter}"))?;
                            }
                        }
                    }
                }
            }
            // Runs another file, which could do anything.
            ('M', "98") => r.untimed("M98"),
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

/// What a move does. By default moves only join up with others that do the same.
#[derive(Clone, Copy, PartialEq)]
struct Role {
    prints: bool,
    moves_xy: bool,
    /// Moves filament without printing.
    pushes: bool,
}

/// RepRapFirmware calls this a DDA.
struct Queued {
    ask: Ask,
    dist: f64,
    /// Travel along each axis per mm of move.
    rate: [f64; 4],
    role: Role,
    accel: f64,
    brake: f64,
    /// Speed it was asked for, within its limits.
    requested: f64,
    start: f64,
    top: f64,
    end: f64,
    accel_dist: f64,
    brake_dist: f64,
    /// Speed that the next move would like to start at.
    wanted: f64,
    time: f64,
    /// When it ends, once its speeds are final.
    ends_at: f64,
}

impl Queued {
    /// Work out the top speed and duration again after the speed at either end changed.
    fn recalculate(&mut self) {
        let (start2, end2) = (self.start * self.start, self.end * self.end);
        let requested2 = self.requested * self.requested;
        self.accel_dist = (requested2 - start2) / (2.0 * self.accel);
        self.brake_dist = (requested2 - end2) / (2.0 * self.brake);
        if self.accel_dist + self.brake_dist < self.dist {
            self.top = self.requested;
            let (nearest, ramp) = match self.start >= self.end {
                true => (self.start, self.accel),
                false => (self.end, self.brake),
            };
            if nearest + ramp * SHORTEST_RAMP > self.requested && nearest >= self.requested * 0.9 {
                self.top = nearest;
                if self.start >= self.end {
                    self.accel_dist = 0.0;
                } else {
                    self.brake_dist = 0.0;
                }
            }
        } else {
            let (a, b) = (2.0 * self.accel, 2.0 * self.brake);
            let top2 = (a * b * self.dist + a * end2 + b * start2) / (a + b);
            if top2 > start2 && top2 > end2 {
                self.accel_dist = (top2 - start2) / a;
                self.brake_dist = (top2 - end2) / b;
                self.top = top2.sqrt();
            } else if self.start < self.end {
                (self.accel_dist, self.brake_dist, self.top) = (self.dist, 0.0, self.end);
                self.accel = (end2 - start2) / (2.0 * self.dist);
            } else {
                (self.accel_dist, self.brake_dist, self.top) = (0.0, self.dist, self.start);
                self.brake = (start2 - end2) / (2.0 * self.dist);
            }
        }
        self.time = self.ramps() + self.steady();
    }

    fn ramps(&self) -> f64 {
        (self.top - self.start) / self.accel + (self.top - self.end) / self.brake
    }

    fn steady(&self) -> f64 {
        (self.dist - self.accel_dist - self.brake_dist).max(0.0) / self.top
    }

    /// Don't ask for more speed than accelerating all the way gives.
    fn cap_wanted(&mut self) {
        let reach2 = self.start * self.start + 2.0 * self.accel * self.dist;
        self.wanted = self.wanted.min(reach2.sqrt());
    }

    fn only_brakes(&self) -> bool {
        self.brake_dist == self.dist
            || (self.top < self.requested && self.brake_dist > 0.98 * self.dist)
    }
}

pub struct Ring {
    build: Build,
    motion: Motion,
    limits: Limits,
    position: [f64; 4],
    moves: VecDeque<Queued>,
    /// How many moves at the front have their final speeds.
    settled: usize,
    /// Duration of the moves behind those.
    waiting: f64,
    /// When the last settled move ends, on a clock that only runs while the printer moves.
    busy_until: f64,
    /// The time on that clock.
    now: f64,
}

impl Ring {
    /// Queue a move, or a piece of one.
    fn push(&mut self, to: &gcode::Move, plan: &mut Plan) {
        let d: [f64; 4] = from_fn(|i| to.to[i] - self.position[i]);
        let mut dist = (d[X] * d[X] + d[Y] * d[Y] + d[Z] * d[Z]).sqrt();
        if dist == 0.0 {
            dist = d[E].abs();
        }
        if dist == 0.0 {
            return;
        }
        while !self.has_room() {
            self.wait(plan);
        }
        self.position = to.to;
        let l = &self.limits;
        let ask = plan.ask(&d, dist, to.speed);
        let rate = d.map(|d| d / dist);
        let moves_xy = d[X] != 0.0 || d[Y] != 0.0;
        let prints = moves_xy && d[E] > 0.0;
        let role = Role {
            prints,
            moves_xy,
            pushes: d[E] != 0.0 && !prints,
        };

        let mut most = l.accel;
        if prints && l.advance > 0.0 {
            // The extruder has to jump to the speed that pressure advance adds.
            most[E] = most[E].min(l.max_jerk[E] / l.advance);
        }
        let mut accel = reach(&rate, &most);
        if moves_xy {
            accel = accel.min(match prints {
                true => l.print_accel,
                false => l.travel_accel,
            });
        }
        let mut speed = ask.speed.max(l.min_speed).min(reach(&rate, &l.speed));
        if let Some(motors) = &self.motion.motors {
            for motor in [X, Y, Z] {
                // Older versions ignored which way each axis goes.
                let way = |axis: usize| match self.build.since_3_7 {
                    true => rate[axis],
                    false => rate[axis].abs(),
                };
                let share = [X, Y, Z]
                    .iter()
                    .map(|axis| motors[*axis][motor] * way(*axis));
                let share = share.sum::<f64>().abs();
                speed = speed.min(l.speed[motor] / share);
                accel = accel.min(l.accel[motor] / share);
            }
        } else {
            let (x, y) = (rate[X].abs(), rate[Y].abs());
            if x + y > 0.05 {
                let share = (x + y) * x.hypot(y);
                speed = speed.min((l.speed[X] * x + l.speed[Y] * y) / share);
                accel = accel.min((l.accel[X] * x + l.accel[Y] * y) / share);
            }
        }
        let joins = self.moves.len() > self.settled
            && self
                .moves
                .back()
                .is_some_and(|prev| l.join_all || prev.role == role);
        self.moves.push_back(Queued {
            ask,
            dist,
            rate,
            role,
            accel,
            brake: accel,
            requested: speed,
            start: 0.0,
            top: 0.0,
            end: 0.0,
            accel_dist: 0.0,
            brake_dist: 0.0,
            wanted: 0.0,
            time: 0.0,
            ends_at: 0.0,
        });
        let newest = self.moves.len() - 1;
        if joins {
            let (most, faster) = match self.build.has_s_curves {
                true => self.steady_flow(&self.moves[newest - 1], &self.moves[newest]),
                false => (speed, 1.0),
            };
            if most > 0.0 {
                self.moves[newest - 1].wanted = (2.0 * accel * dist).sqrt().min(most);
                self.look_ahead(newest - 1);
                self.moves[newest].start = self.moves[newest - 1].end * faster;
            }
        }
        self.recalculate(newest);
        // If the whole queue is over soon, this one is due already.
        if self.settled > 0 {
            self.look(plan);
        }
    }

    fn has_room(&self) -> bool {
        let first = self.moves.get(self.settled).map_or(0.0, |m| m.time);
        self.moves.len() + 2 <= self.limits.queue
            && (self.waiting - first < ENOUGH_WAITING || self.waiting < MOST_WAITING)
    }

    /// Drop the moves that ended, and make the speeds final of those that start soon.
    fn look(&mut self, plan: &mut Plan) {
        while self.settled > 0 && self.moves[0].ends_at <= self.now {
            self.moves.pop_front();
            self.settled -= 1;
        }
        while self.settled < self.moves.len() && self.busy_until - self.now < PREPARE_AHEAD {
            self.settle(plan);
        }
    }

    /// Let time pass until the firmware looks at its queue again. It counts in whole milliseconds, which lets
    /// several short moves end in between.
    fn wait(&mut self, plan: &mut Plan) {
        self.look(plan);
        let until = |time: f64| ((time - self.now) * 1000.0).floor();
        let ends = self.moves.front().map_or(0.0, |m| until(m.ends_at) + 1.0);
        let settles = match self.settled < self.moves.len() {
            true => until(self.busy_until - PREPARE_AHEAD).max(2.0),
            false => f64::INFINITY,
        };
        self.now += ends.min(settles) / 1000.0;
    }

    /// Make the speeds of the next move final.
    fn settle(&mut self, plan: &mut Plan) {
        // Whether a move is one that the input shaper drags on after.
        let shaped = |role: Role| match self.build.since_3_7 {
            true => role.moves_xy,
            false => role.prints,
        };
        let after = self.settled > 0 && shaped(self.moves[self.settled - 1].role);
        let waits = after && !shaped(self.moves[self.settled].role);
        let shaper = if waits { self.limits.shaper } else { 0.0 };
        let m = &mut self.moves[self.settled];
        self.busy_until += shaper + m.time;
        m.ends_at = self.busy_until;
        self.waiting -= m.time;
        self.settled += 1;
        plan.add(&m.ask, shaper + m.time, m.top, m.steady());
    }

    fn recalculate(&mut self, i: usize) {
        let m = &mut self.moves[i];
        self.waiting -= m.time;
        m.recalculate();
        self.waiting += m.time;
    }

    /// Lower the speed that move `i` hands over to the next one until every axis can take the change.
    fn match_speeds(&mut self, i: usize) {
        let (rate, next) = (self.moves[i].rate, self.moves[i + 1].rate);
        let m = &mut self.moves[i];
        for axis in 0..4 {
            let change = (rate[axis] - next[axis]).abs();
            if change * m.wanted > self.limits.jerk[axis] {
                m.wanted = self.limits.jerk[axis] / change;
            }
        }
    }

    /// Builds with S-curves in them keep the extruder's speed steady where two printing moves meet. This is how
    /// fast the first may end for that, and how many times faster the second starts.
    fn steady_flow(&self, prev: &Queued, next: &Queued) -> (f64, f64) {
        let mut faster = 1.0;
        if next.role.prints && prev.role == next.role {
            faster = next.rate[E] / prev.rate[E];
            if faster < 0.2 {
                return (0.0, 0.0);
            }
        }
        let mut speed = prev.requested.min(next.requested / faster);
        for axis in [X, Y, Z] {
            let change = (faster * next.rate[axis] - prev.rate[axis]).abs();
            speed = speed.min(self.limits.max_jerk[axis] / change);
        }
        (speed, faster)
    }

    /// Move `i` has a wish for its end speed. Go back as far as earlier moves have to end faster for it, and
    /// come forward again setting speeds.
    fn look_ahead(&mut self, mut i: usize) {
        let newest = i;
        loop {
            let m = &mut self.moves[i];
            m.wanted = m.wanted.min(m.requested);
            if m.top >= m.requested {
                break;
            }
            if m.only_brakes() && i > self.settled {
                let (role, requested) = (m.role, m.requested);
                let prev = &self.moves[i - 1];
                let joins = self.limits.join_all
                    || (prev.role.moves_xy == role.moves_xy
                        && (prev.role.prints == role.prints
                            || (prev.role.prints && prev.requested == requested)));
                if prev.brake_dist > 0.0 && joins {
                    self.match_speeds(i);
                    let m = &self.moves[i];
                    let start = (m.wanted * m.wanted + 2.0 * m.brake * m.dist).sqrt();
                    self.moves[i - 1].wanted = start.min(requested);
                    i -= 1;
                    continue;
                }
            }
            self.moves[i].cap_wanted();
            break;
        }
        self.match_speeds(i);
        loop {
            let m = &mut self.moves[i];
            m.end = m.end.max(m.wanted);
            self.recalculate(i);
            if i == newest {
                return;
            }
            let start = self.moves[i].end;
            i += 1;
            self.moves[i].start = start;
            self.moves[i].cap_wanted();
        }
    }
}

/// Round like C's lrintf does, which takes halves to the even number.
fn even(number: f32) -> f64 {
    let half = number.fract() == 0.5;
    f64::from(if half {
        (0.5 * number).round() * 2.0
    } else {
        number.round()
    })
}

/// Length at which a vector in this direction touches one of the limits.
fn reach(direction: &[f64; 4], limits: &[f64; 4]) -> f64 {
    let each = direction.iter().zip(limits).map(|(d, most)| most / d.abs());
    each.fold(f64::INFINITY, f64::min)
}

impl Planner for Ring {
    type Limits = Limits;

    fn set_limits(&mut self, limits: &Limits) {
        self.limits = *limits;
    }

    fn go(&mut self, to: &gcode::Move, plan: &mut Plan) {
        let from = self.position;
        let mut pieces = 1.0;
        if let (Some((a_second, shortest)), None) = (self.motion.pieces, to.curve) {
            // In single precision, like the firmware, because the last digit often decides if there is one more.
            let [x, y] = [X, Y].map(|i| to.to[i] as f32 - from[i] as f32);
            let across = (x * x + y * y).sqrt();
            let d: [f64; 4] = from_fn(|i| to.to[i] - from[i]);
            let time = across / plan.ask(&d, across.into(), to.speed).speed as f32;
            pieces = even((across * (1.0 / shortest as f32)).min(time * a_second as f32));
        }
        for n in 1..pieces as usize {
            let share = n as f64 / pieces;
            let piece = gcode::Move {
                to: from_fn(|i| from[i] + (to.to[i] - from[i]) * share),
                ..*to
            };
            self.push(&piece, plan);
        }
        self.push(to, plan);
    }

    fn stop(&mut self, plan: &mut Plan) {
        while self.settled < self.moves.len() {
            self.settle(plan);
        }
        self.moves.clear();
        self.settled = 0;
        (self.waiting, self.busy_until, self.now) = (0.0, 0.0, 0.0);
    }
}
