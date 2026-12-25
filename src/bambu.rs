//! Bambu Lab's printers, by the rules that Bambu Studio estimates times with.
//!
//! The firmware of these printers is closed, so nothing can show that a plan is right. This follows what Bambu Studio
//! 2.9.2 does in src/libslic3r/GCode/GCodeProcessor.cpp, copyright (c) Bambu Lab and contributors, GNU AGPLv3. Its files
//! list the printer's settings, so nothing else has to be known. Variables holding a squared speed end in `2`.

use std::array::from_fn;
use std::collections::HashMap;

use crate::gcode::{self, above_zero, Arc, Command, Reader, Words, E, X, Y, Z};
use crate::plan::{Ask, Kind, Plan, GROUPS, PAUSES};
use crate::{Firmware, Planner, Raise};

/// The queue is planned when it holds more moves than this, and all but the last few of them leave it.
const QUEUE: usize = 256;
const STAY: usize = 64;
/// No corner is taken faster, in mm/s.
const FASTEST_CORNER: f64 = 10000.0;
/// Seconds that heating the chamber to more than 40 degrees counts for.
const CHAMBER: f64 = 720.0;

/// Commands that take time on the printer, which Bambu Studio leaves out. Anything after a dot belongs to them too.
const WAITS: [&str; 9] = [
    "G28", "G39", "G150", "G383", "M109", "M190", "M971", "M983", "M984",
];

#[derive(Clone, Copy, PartialEq)]
pub struct Limits {
    /// `machine_max_speed_*` and `machine_max_acceleration_*`, or M203 and M201.
    speed: [f64; 4],
    accel: [f64; 4],
    /// `machine_max_jerk_*`, or M205.
    corner: [f64; 4],
    /// M204
    print_accel: f64,
    travel_accel: f64,
    retract_accel: f64,
    /// M221, which only decides how fast the extruder has to turn.
    flow: f64,
}

#[derive(Clone)]
pub struct Bambu {
    model: String,
    limits: Limits,
    /// Speed and acceleration that are allowed, and which of these each extruder has.
    extruders: Vec<[[f64; 4]; 2]>,
    rows: Vec<usize>,
    /// The most that M204 can set for printing and travel, and for retracting.
    most: [f64; 2],
    filaments: Filaments,
    /// Seconds that levelling the bed counts for.
    levelling: f64,
    /// Whether the last M622 asked for its commands to be carried out.
    asked: bool,
    /// Moves since it last stood still.
    moves: usize,
    /// What for and how long it stands still before the next move. At the end of a print that doesn't count, unless
    /// moves came right before it.
    waits: Vec<(&'static str, f64)>,
    filament_diameter: f64,
}

/// Which filament sits where, and how long it takes to change that.
#[derive(Clone)]
struct Filaments {
    /// The extruder that each filament goes to.
    extruders: Vec<usize>,
    /// The nozzle each one uses, on printers that change nozzles instead of flushing them.
    nozzles: Option<Vec<usize>>,
    load: f64,
    unload: f64,
    switch: f64,
    /// The extruder in use.
    current: Option<usize>,
    /// The nozzle on each extruder, if those get changed.
    held: HashMap<usize, usize>,
    /// The filament in each nozzle, which stands for its extruder if it stays there.
    in_nozzle: HashMap<usize, usize>,
    last: Option<usize>,
}

/// A file from Bambu Studio or OrcaSlicer for one of these printers.
pub fn recognise(gcode: &str) -> bool {
    gcode.contains("\n; printer_model = Bambu Lab")
}

impl Bambu {
    /// Read the settings that the slicer writes at the top of its files.
    pub fn read(gcode: &str) -> Result<Self, String> {
        let block = gcode
            .split_once("; CONFIG_BLOCK_START")
            .and_then(|(_, rest)| rest.split_once("; CONFIG_BLOCK_END"));
        let (block, _) = block.ok_or("the printer's settings are missing from it")?;
        let settings: HashMap<_, _> = block
            .lines()
            .filter_map(|line| line.strip_prefix("; ")?.split_once(" = "))
            .collect();
        let list = |key: &str| -> Vec<f64> {
            let values = settings.get(key).map(|v| v.split(','));
            let values = values.into_iter().flatten();
            values.filter_map(|v| v.trim().parse().ok()).collect()
        };
        let first = |key: &str, default: f64| list(key).first().copied().unwrap_or(default);
        let places = |key: &str| -> Vec<usize> { list(key).iter().map(|v| *v as usize).collect() };
        let most = |key: &str| above_zero(key, first(key, 1500.0));

        // Each extruder has a normal and a silent value. Nothing uses the silent ones.
        let allowed = |what: &str, extruder: usize, defaults: [f64; 4]| {
            from_fn(|axis| {
                let values = list(&format!(
                    "machine_max_{what}_{}",
                    ["x", "y", "z", "e"][axis]
                ));
                let own = values.get(2 * extruder).or(values.last());
                own.copied().unwrap_or(defaults[axis])
            })
        };
        // The settings have a row of limits for each kind of nozzle that an extruder can have.
        let texts = |key: &str, by: char| -> Vec<&str> {
            let values = settings.get(key).into_iter().flat_map(|v| v.split(by));
            values.map(|v| v.trim_matches([' ', '"'])).collect()
        };
        let owners = places("printer_extruder_id");
        let kinds = texts("printer_extruder_variant", ';');
        let (types, nozzles) = (
            texts("extruder_type", ','),
            texts("nozzle_volume_type", ','),
        );
        let row = |extruder: usize| {
            let kind = types.get(extruder).zip(nozzles.get(extruder));
            let kind = kind.map(|(own, nozzle)| format!("{own} {nozzle}"));
            let mut own = (0..owners.len()).filter(|&row| owners[row] == extruder + 1);
            let first = own.clone().next();
            let exact = own.find(|&row| kinds.get(row).copied() == kind.as_deref());
            exact.or(first).unwrap_or(0)
        };
        let rows = (0..types.len()).map(row).collect();
        let extruders: Vec<_> = (0..owners.len().max(1))
            .map(|extruder| {
                [
                    allowed("speed", extruder, [500.0, 500.0, 12.0, 120.0]),
                    allowed("acceleration", extruder, [1000.0, 1000.0, 500.0, 5000.0]),
                ]
            })
            .collect();
        let most = [
            most("machine_max_acceleration_extruding")?,
            most("machine_max_acceleration_retracting")?,
        ];

        let changes = |what: &str| {
            let feeder = match first("default_ams_type", -1.0) as i64 {
                1 => "ams",
                2 => "ams_lite",
                3 => "n3f_s",
                _ => return first(&format!("machine_{what}_filament_time"), 0.0),
            };
            first(&format!("ams_filament_{what}_time_{feeder}"), 0.0)
        };
        let count = list("filament_diameter").len().max(1);
        let mut to_extruder = places("filament_map");
        to_extruder.resize(count, to_extruder.first().copied().unwrap_or(1));
        let own_nozzles = first("handle_hotend_as_extruder", 0.0) != 0.0;
        let filaments = Filaments {
            extruders: to_extruder.iter().map(|e| e.saturating_sub(1)).collect(),
            nozzles: own_nozzles.then(|| places("filament_nozzle_map")),
            load: changes("load"),
            unload: changes("unload"),
            switch: first("machine_switch_extruder_time", 5.0),
            current: None,
            held: HashMap::new(),
            in_nozzle: HashMap::new(),
            last: None,
        };
        Ok(Self {
            model: settings
                .get("printer_model")
                .map_or("Bambu Lab printer", |m| m)
                .into(),
            limits: Limits {
                speed: extruders[0][0],
                accel: extruders[0][1],
                corner: allowed("jerk", 0, [10.0, 10.0, 0.2, 2.5]),
                print_accel: most[0],
                travel_accel: most[0],
                retract_accel: most[1],
                flow: 1.0,
            },
            extruders,
            rows,
            most,
            filaments,
            levelling: first("machine_prepare_compensation_time", 260.0),
            asked: false,
            moves: 0,
            waits: Vec::new(),
            filament_diameter: first("filament_diameter", 1.75),
        })
    }

    fn wait(&mut self, what: &'static str, seconds: f64, r: &mut Reader) {
        if self.moves > 1 {
            r.pause_for(what, seconds);
        } else {
            self.waits.push((what, seconds));
        }
        self.moves = 0;
    }

    fn change_filament(&mut self, filament: usize, nozzle: Option<usize>, r: &mut Reader) {
        let Some(seconds) = self.filaments.change(filament, nozzle) else {
            return;
        };
        self.wait("Filament changes", seconds, r);
        [self.limits.speed, self.limits.accel] = self.extruders[self.row()];
        r.limits_changed();
    }

    /// Which limits the extruder in use has. Until the first filament is in, that is the first row.
    fn row(&self) -> usize {
        let extruder = self.filaments.current;
        let row = extruder.and_then(|extruder| self.rows.get(extruder));
        row.copied().unwrap_or(0)
    }
}

impl Filaments {
    /// Bring a filament to the nozzle. Returns how long that takes, or `None` if nothing changes.
    fn change(&mut self, filament: usize, nozzle: Option<usize>) -> Option<f64> {
        let mut extruder = *self.extruders.get(filament)?;
        if let Some(nozzle) = nozzle.filter(|n| self.extruders.contains(n)) {
            extruder = nozzle;
        }
        if self.last == Some(filament) && nozzle.is_none() {
            return None;
        }
        let mut switches = self.current.is_some_and(|e| e != extruder);
        let (place, was) = match &self.nozzles {
            // Only a nozzle that held another filament has to be flushed.
            Some(nozzles) => {
                let own = nozzles.get(filament).copied().unwrap_or(0);
                let nozzle = nozzle.unwrap_or(own);
                let old = self.held.insert(extruder, nozzle);
                switches |= self.current.is_some() && old != Some(nozzle);
                (nozzle, old.and_then(|old| self.in_nozzle.get(&old)))
            }
            None => (extruder, self.in_nozzle.get(&extruder)),
        };
        let mut seconds = if switches { self.switch } else { 0.0 };
        if self.in_nozzle.get(&place) != Some(&filament) {
            seconds += self.load + was.map_or(0.0, |_| self.unload);
        }
        self.in_nozzle.insert(place, filament);
        (self.current, self.last) = (Some(extruder), Some(filament));
        Some(seconds)
    }
}

/// Bambu Studio takes a missing number for 0. That way `M221 S; push soft endstop status`, which many of these files
/// have at the start, switches off all limits of the extruder.
fn number(w: &Words, letter: char) -> Option<f64> {
    match w.text(letter)? {
        "" => Some(0.0),
        number => number.parse().ok(),
    }
}

impl Firmware for Bambu {
    type Limits = Limits;
    type Planner = Queue;

    fn name(&self) -> String {
        self.model.clone()
    }

    fn filament_diameter(&self) -> f64 {
        self.filament_diameter
    }

    fn limits(&self) -> Limits {
        self.limits
    }

    fn planner(&self) -> Queue {
        Queue {
            limits: self.limits,
            position: [0.0; 4],
            queue: Vec::with_capacity(QUEUE + 1),
            last: Last::default(),
        }
    }

    fn begin(&self, r: &mut Reader) {
        r.warn("Bambu's firmware is closed, so this follows the rules that Bambu Studio estimates times with. A printer may take longer, and may not go along with a limit you raise.");
        if ["A1", "A2"].iter().any(|kind| self.model.contains(kind)) {
            r.warn("Bambu Studio counts the moves for a timelapse on this printer, even if you don't record one.");
        }
    }

    /// An arc is one move.
    fn arc_pieces(&self, _arc: &Arc) -> f64 {
        1.0
    }

    /// Printers with two extruders get the moves they flush with as comments.
    fn hidden<'a>(&self, comment: &'a str) -> Option<&'a str> {
        comment.strip_prefix('V').filter(|c| c.starts_with("G1 "))
    }

    fn raises(&self) -> Vec<Raise<Limits>> {
        const SETTINGS: &str = "the printer's settings in the slicer";
        vec![
            Raise::slicer("Print speed", "speeds in the slicer", &[Kind::Print]),
            Raise::slicer(
                "Travel speed",
                "travel speed in the slicer",
                &[Kind::Travel],
            ),
            Raise::new(
                "Acceleration",
                "accelerations in the slicer, and their limits in the printer's settings",
                &[],
                |l: &mut Limits, f| {
                    let [x, y, _, e] = &mut l.accel;
                    for a in [&mut l.print_accel, &mut l.travel_accel, x, y, e] {
                        *a *= f;
                    }
                },
            ),
            Raise::new("Corner speed", SETTINGS, &[], |l: &mut Limits, f| {
                l.corner[X] *= f;
                l.corner[Y] *= f;
            }),
            Raise::new("Top speed", SETTINGS, &[], |l: &mut Limits, f| {
                l.speed[X] *= f;
                l.speed[Y] *= f;
            }),
            Raise::new("Z moves", SETTINGS, &[Kind::Z], |l: &mut Limits, f| {
                for limits in [&mut l.speed, &mut l.accel, &mut l.corner] {
                    limits[Z] *= f;
                }
            }),
            Raise::new(
                "Retraction",
                "retraction speed, and the extruder's limits in the printer's settings",
                &[Kind::Retraction],
                |l: &mut Limits, f| {
                    l.retract_accel *= f;
                    l.speed[E] *= f;
                },
            ),
        ]
    }

    fn command(&mut self, command: &Command, r: &mut Reader) -> Result<bool, String> {
        let (letter, code, w) = match command {
            Command::Named(name, p) => {
                if name == "SYNC" {
                    let seconds = number(&p.words(), 'T').unwrap_or(0.0);
                    self.wait(GROUPS[PAUSES], seconds, r);
                }
                return Ok(true);
            }
            Command::Code(letter, code, w) => (*letter, *code, w),
        };
        if letter == 'G' && ["0", "1", "2", "3", "28"].contains(&code) {
            for (what, seconds) in self.waits.drain(..) {
                r.pause_for(what, seconds);
            }
            self.moves += 1;
        }
        let l = &mut self.limits;
        let axes = [(X, 'X'), (Y, 'Y'), (Z, 'Z'), (E, 'E')];
        match (letter, code) {
            ('G', "0" | "1" | "17" | "90" | "91") | ('M', "82" | "83") => return Ok(false),
            ('G', "2" | "3") => return Ok(!w.has('I') && !w.has('J')),
            // The only part of homing that counts is going there.
            ('G', "28") => {
                let all = !['X', 'Y', 'Z'].iter().any(|axis| w.has(*axis));
                for (axis, letter) in &axes[..E] {
                    if (all || w.has(*letter)) && !r.state.relative {
                        r.state.at[*axis] = r.state.origin[*axis];
                    }
                }
                r.go(r.state.speed);
                r.untimed("G28");
            }
            ('G', "29") if self.asked => self.wait("Levelling the bed", self.levelling, r),
            ('G', "29") => r.untimed("G29"),
            ('G', "92") => {
                if !w.has('E') {
                    r.stop();
                }
                return Ok(false);
            }
            ('G', "4") | ('M', "400") => {
                let seconds = number(w, 'S').or(number(w, 'P').map(|ms| ms / 1000.0));
                if let Some(seconds) = seconds {
                    self.wait(GROUPS[PAUSES], seconds, r);
                } else if w.has('U') {
                    r.untimed("M400 U1");
                }
            }
            ('M', "191") if number(w, 'S').is_some_and(|s| s > 40.0) => {
                self.wait("Heating the chamber", CHAMBER, r);
            }
            ('M', "622") => self.asked = number(w, 'J') == Some(1.0),
            ('M', "623") => self.asked = false,
            ('M', "201" | "203") => {
                // This changes the first half of the extruders, going by twos.
                let half = self.extruders.len().div_ceil(2);
                for limits in &mut self.extruders[..half] {
                    let limits = &mut limits[usize::from(code == "201")];
                    for (axis, letter) in axes {
                        limits[axis] = number(w, letter).unwrap_or(limits[axis]);
                    }
                }
                [self.limits.speed, self.limits.accel] = self.extruders[self.row()];
                r.limits_changed();
            }
            ('M', "204") => {
                let [print, retract] = self.most;
                let set = |letter: char, limit: &mut f64, most: f64| {
                    *limit = number(w, letter).map_or(*limit, |a| a.min(most));
                };
                let before = *l;
                if w.has('S') {
                    set('S', &mut l.print_accel, print);
                    set('S', &mut l.travel_accel, print);
                    set('T', &mut l.retract_accel, retract);
                } else {
                    set('P', &mut l.print_accel, print);
                    set('R', &mut l.retract_accel, retract);
                    set('T', &mut l.travel_accel, print);
                }
                if *l != before {
                    r.limits_changed();
                }
            }
            ('M', "205" | "566") => {
                let a_minute = if code == "566" { 60.0 } else { 1.0 };
                let across = number(w, 'X').filter(|_| code == "205");
                for (axis, letter) in axes {
                    let new = number(w, letter).or(across.filter(|_| axis == Y));
                    l.corner[axis] = new.map_or(l.corner[axis], |v| v / a_minute);
                }
                r.limits_changed();
            }
            ('M', "221") => {
                if let (Some(percent), false) = (number(w, 'S'), w.has('T')) {
                    l.flow = percent / 100.0;
                    r.limits_changed();
                }
            }
            ('M', "1020") => {
                if let Some(filament) = number(w, 'S') {
                    let nozzle = number(w, 'H').filter(|h| *h >= 0.0).map(|h| h as usize);
                    self.change_filament(filament as usize, nozzle, r);
                }
            }
            ('T', _) => {
                if let Ok(filament) = code.parse() {
                    let nozzle = number(w, 'H').filter(|h| *h >= 0.0).map(|h| h as usize);
                    self.change_filament(filament, nozzle, r);
                }
            }
            _ => {
                let name = code.split('.').next().unwrap_or_default();
                let name = format!("{letter}{name}");
                if WAITS.contains(&name.as_str()) {
                    r.untimed(&name);
                }
            }
        }
        Ok(true)
    }
}

/// A move whose speed can still change.
struct Block {
    ask: Ask,
    dist: f64,
    accel: f64,
    cruise: f64,
    /// Speed at its start, and the most that the corner there allows.
    start: f64,
    corner: f64,
    /// Speed that it could stop from at any time.
    safe: f64,
    /// Whether it could reach `cruise` from `safe`.
    long: bool,
}

/// What the next corner depends on.
#[derive(Clone, Copy, Default)]
struct Last {
    speed: f64,
    safe: f64,
    e_speed: f64,
    /// The way it was going at its end. Zero for the extruder alone.
    heading: [f64; 3],
}

pub struct Queue {
    limits: Limits,
    position: [f64; 4],
    queue: Vec<Block>,
    last: Last,
}

impl Queue {
    /// Settle the speeds of all but the last `stay` moves.
    fn settle(&mut self, stay: usize, plan: &mut Plan) {
        let count = self.queue.len();
        if count < 2 {
            return;
        }
        // Planning backwards comes last here, which can undo what planning forwards found.
        for i in 1..count {
            let before = &self.queue[i - 1];
            if !before.long && before.start < self.queue[i].start {
                let reach = reach(before.start, before);
                self.queue[i].start = self.queue[i].start.min(reach);
            }
        }
        for i in (0..count - 1).rev() {
            let next = self.queue[i + 1].start;
            let block = &mut self.queue[i];
            if block.start != block.corner {
                block.start = match !block.long && block.corner > next {
                    true => block.corner.min(reach(next, block)),
                    false => block.corner,
                };
            }
        }
        for i in 0..count - stay {
            let block = &self.queue[i];
            let end = self.queue.get(i + 1).map_or(block.safe, |next| next.start);
            let (time, peak, cruise_time) = block.time(end);
            plan.add(&block.ask, time, peak, cruise_time);
        }
        self.queue.drain(..count - stay);
    }
}

/// The speed that accelerating over a whole move leads to.
fn reach(from: f64, block: &Block) -> f64 {
    (from * from + 2.0 * block.accel * block.dist).sqrt()
}

impl Block {
    /// How long it takes, its highest speed, and how long it holds that. Starting faster than `cruise` costs nothing.
    fn time(&self, end: f64) -> (f64, f64, f64) {
        let (start, a, dist) = (self.start, self.accel, self.dist);
        let (start2, cruise2, end2) = (start * start, self.cruise * self.cruise, end * end);
        let up = ((cruise2 - start2) / (2.0 * a)).max(0.0);
        let down = ((cruise2 - end2) / (2.0 * a)).max(0.0);
        let flat = dist - up - down;
        let (up, flat, peak) = if flat < 0.0 {
            let up = ((2.0 * a * dist - start2 + end2) / (4.0 * a)).clamp(0.0, dist);
            (up, 0.0, (start2 + 2.0 * a * up).sqrt())
        } else {
            (up, flat, self.cruise)
        };
        let rising = ((start2 + 2.0 * a * up).sqrt() - start) / a;
        let left = (peak * peak - 2.0 * a * (dist - up - flat)).max(0.0);
        let falling = (peak - left.sqrt()) / a;
        (rising + flat / peak + falling, peak, flat / peak)
    }
}

impl Planner for Queue {
    type Limits = Limits;

    fn set_limits(&mut self, limits: &Limits) {
        self.limits = *limits;
    }

    fn go(&mut self, to: &gcode::Move, plan: &mut Plan) {
        let d: [f64; 4] = from_fn(|axis| to.to[axis] - self.position[axis]);
        self.position = to.to;
        let across = d[X].hypot(d[Y]);
        let straight = across.hypot(d[Z]);
        // Along an arc, both X and Y are taken to move this far.
        let around = to.curve.map(|c| f64::from(c.length));
        let dist = match around {
            Some(length) => length.hypot(d[Z]),
            None if straight > 0.0 => straight,
            None => d[E].abs(),
        };
        if dist == 0.0 {
            return;
        }
        let l = &self.limits;
        let ask = plan.ask(&d, dist, to.speed);
        let extruder_only = around.is_none() && straight == 0.0;
        let prints = d[E] > 0.0 && (across > 0.0 || around.is_some());
        let mut accel = match (extruder_only, prints) {
            (true, _) => l.retract_accel,
            (_, true) => l.print_accel,
            _ => l.travel_accel,
        };
        let mut speed = ask.speed;

        let headings = match to.curve {
            Some(c) => c.headings.map(|angle| {
                let (sin, cos) = f64::from(angle).sin_cos();
                [cos, sin, 0.0]
            }),
            None if extruder_only => [[0.0; 3]; 2],
            None => [[d[X] / dist, d[Y] / dist, d[Z] / dist]; 2],
        };
        // On curves made of short lines, treat those as the arc they follow.
        let last = self.last;
        let last_across = last.heading[X].hypot(last.heading[Y]);
        match (to.curve, around) {
            (Some(curve), Some(length)) => {
                let limit = (l.print_accel * f64::from(curve.radius)).sqrt();
                speed = speed.min(limit * dist / length);
            }
            _ if across > 0.0 && last_across > 0.0 => {
                let turn = (d[X] / across - last.heading[X] / last_across)
                    .hypot(d[Y] / across - last.heading[Y] / last_across);
                if turn > 1e-5 && turn < 0.5 {
                    speed = speed.min((accel * across / turn).sqrt());
                }
            }
            _ => {}
        }

        // Travel along each axis per mm of move.
        let share = match around {
            Some(length) => [length / dist, length / dist, d[Z].abs() / dist, 0.0],
            None => d.map(|d| d.abs() / dist),
        };
        let mut each = share.map(|share| share * speed);
        each[E] = match around {
            Some(_) => last.e_speed * l.flow,
            None => each[E] * l.flow,
        };
        let over = each.iter().zip(l.speed).filter(|(v, most)| *v > most);
        let slower = over.map(|(v, most)| most / v).fold(1.0, f64::min);
        speed *= slower;
        each = each.map(|v| v * slower);

        let asked_accel = accel;
        for (share, most) in share.iter().zip(l.accel) {
            if accel * share > most {
                accel = most / share;
            }
        }
        // An arc takes this over from the move before it, and only ever lowers it.
        let mut safe = if around.is_some() { last.safe } else { speed };
        for (speed, most) in each.iter().zip(l.corner) {
            if *speed > most {
                safe = safe.min(most);
            }
        }

        let mut corner = safe;
        if !self.queue.is_empty() && last.speed > 1e-4 {
            corner = (0..3)
                .map(|axis| (axis, (headings[0][axis] - last.heading[axis]).abs()))
                .filter(|(_, change)| *change > 0.0)
                .map(|(axis, change)| l.corner[axis] / change)
                .min_by(f64::total_cmp)
                .map_or(last.speed.min(speed), |v| v.min(FASTEST_CORNER));
            if last.safe.min(safe) > 0.99 * corner {
                corner = safe;
            }
        }
        let reaching = if around.is_some() { asked_accel } else { accel };
        let reach = (safe * safe + 2.0 * reaching * dist).sqrt();
        self.last = Last {
            speed,
            safe,
            e_speed: each[E],
            heading: headings[1],
        };
        self.queue.push(Block {
            ask,
            dist,
            accel,
            cruise: speed,
            start: corner.min(reach),
            corner,
            safe,
            long: speed <= reach,
        });
        if self.queue.len() > QUEUE {
            self.settle(STAY, plan);
        }
    }

    fn stop(&mut self, plan: &mut Plan) {
        self.settle(0, plan);
    }
}
