//! Prusa's firmware for the 8-bit printers: MK2.5, MK2.5S, MK3, MK3S and MK3S+.
//!
//! Follows Firmware/{planner,stepper,motion_control,la10compat,Marlin_main}.cpp from Prusa-Firmware, copyright (C)
//! Prusa Research and the Marlin contributors, GNU GPLv3. The step timing is copied down to its 16-bit arithmetic,
//! because that is what decides how long moves take.

use std::array::from_fn;
use std::collections::VecDeque;

use crate::gcode::{self, apply, Arc, Command, Reader, Retraction, E, X, Y, Z};
use crate::marlin::{fit, jerk_corner, old_angle, setting, Last, WAITS};
use crate::plan::{Ask, Kind, Plan};
use crate::{Firmware, Planner, Raise};

/// How many moves fit in the queue, counting the one under way.
const QUEUE: usize = 15;
/// Moves with this many steps or fewer join the next one.
const DROP_STEPS: f64 = 5.0;
/// Moves are cut into pieces of at most this many mm, X and Y added up, to follow the mesh of the bed.
const MESH_PIECE: f64 = 30.0;
/// Ticks of the step timer in a second.
const TICKS: f64 = 2e6;
/// Steps per second that every move starts and ends with at least.
const MIN_RATE: u32 = 120;
/// Linear advance factors from here on are for its first version.
const ADVANCE_1_0: f64 = 10.0;

/// What is built in for a printer.
#[derive(Clone, Copy)]
struct Model {
    /// Steps per mm of filament.
    e_steps: f64,
    /// The most that M203 and M201 can be set to for X and Y, normally and in silent mode.
    most: [[f64; 2]; 2],
}

/// The MK3 and MK3S, and the MK2.5 and MK2.5S.
const MODELS: [Model; 2] = [
    Model {
        e_steps: 280.0,
        most: [[200.0, 2500.0], [100.0, 960.0]],
    },
    Model {
        e_steps: 133.0,
        most: [[f64::INFINITY; 2]; 2],
    },
];

#[derive(Clone, Copy, PartialEq)]
pub struct Limits {
    /// M203 and M201 as they were set.
    pub speed: [f64; 4],
    pub accel: [f64; 4],
    /// The most that those can be for X and Y.
    most: [f64; 2],
    /// M204 P, T and R.
    pub print_accel: f64,
    pub travel_accel: f64,
    pub retract_accel: f64,
    /// M205 X, Y, Z and E, the speed each axis may gain or lose at once.
    pub jerk: [f64; 4],
    /// `M205 S`, `T` and `B`, the last one in seconds.
    pub min_speed: f64,
    pub min_travel_speed: f64,
    pub min_segment_time: f64,
    /// M900 K, the way that linear advance 1.5 counts it.
    pub advance: f64,
    /// Steps per mm, from M92.
    pub steps: [f64; 4],
}

/// Which version of linear advance the file was made for. The first M900 that isn't 0 tells.
#[derive(Clone, Copy, PartialEq)]
enum Advance {
    Unknown,
    V10,
    V15,
}

#[derive(Clone)]
pub struct Mk3 {
    model: Model,
    /// As M115 or the user gives it.
    name: String,
    limits: Limits,
    /// M205 E as it was set. Files made for linear advance 1.0 get more than that.
    e_jerk: f64,
    advance: Advance,
    /// M214 P, S, R and F, how arcs are cut up.
    arc: [f64; 4],
    /// M207 and M208
    retraction: Retraction,
}

/// The replies to M115 and M503. The newer printers call themselves Prusa-Firmware-Buddy.
pub fn recognise(text: &str) -> bool {
    text.contains("FIRMWARE_NAME:Prusa-Firmware ")
}

impl Mk3 {
    /// A printer as it comes from the factory, by its name.
    pub fn named(name: &str) -> Option<Self> {
        let kept = name.chars().filter(char::is_ascii_alphanumeric);
        let plain = kept.collect::<String>().to_ascii_uppercase();
        let plain = plain
            .trim_start_matches("ORIGINAL")
            .trim_start_matches("PRUSA");
        let plain = plain.trim_start_matches("I3");
        let model = match plain.trim_end_matches("MMU2S").trim_end_matches("MMU3") {
            "MK3S" | "MK3" => MODELS[0],
            "MK25S" | "MK25" => MODELS[1],
            _ => return None,
        };
        Some(Self {
            model,
            name: name.trim().into(),
            limits: Limits {
                speed: [200.0, 200.0, 12.0, 120.0],
                accel: [1000.0, 1000.0, 200.0, 5000.0],
                most: model.most[0],
                print_accel: 1250.0,
                travel_accel: 1250.0,
                retract_accel: 1250.0,
                jerk: [10.0, 10.0, 0.4, 4.5],
                min_speed: 0.0,
                min_travel_speed: 0.0,
                min_segment_time: 0.02,
                advance: 0.0,
                steps: [100.0, 100.0, 400.0, model.e_steps],
            },
            e_jerk: 4.5,
            advance: Advance::Unknown,
            arc: [1.0, 0.5, 20.0, 0.0],
            retraction: Retraction {
                length: 3.0,
                speed: 45.0,
                extra: 0.0,
                return_speed: 8.0,
                hop: 0.0,
                hop_speed: [45.0, 8.0],
                stops: true,
            },
        })
    }

    /// Read the replies to M115 and M503.
    pub fn read(text: &str) -> Result<Self, String> {
        // The MK3 lists these limits twice, the second time for silent mode. Its name is up to the owner.
        let mut codes: Vec<&str> = text.lines().filter_map(setting).collect();
        let listed = codes.len();
        for code in ["M203 ", "M201 "] {
            if let Some(again) = codes.iter().rposition(|c| c.starts_with(code)) {
                if codes[..again].iter().any(|c| c.starts_with(code)) {
                    codes.remove(again);
                }
            }
        }
        let model = if codes.len() < listed {
            "MK3S"
        } else {
            "MK2.5S"
        };
        let mut printer = Self::named(model).expect("it is in MODELS");
        let name = text.split("MACHINE_TYPE:").nth(1).unwrap_or(model);
        let name = name.split(" EXTRUDER_COUNT").next().unwrap_or_default();
        printer.name = name.trim_start_matches("Prusa i3 ").trim().into();
        Ok(apply(&codes.join("\n"), printer)?.0)
    }

    /// The jump that the extruder gets. The firmware makes up for how linear advance 1.0 used it.
    fn set_e_jerk(&mut self) {
        let set = self.e_jerk;
        self.limits.jerk[E] = match self.advance {
            Advance::V10 if set < 4.5 && self.limits.accel[E] >= 2000.0 => match set < 0.3 {
                true => set * 11.5,
                false => set * 0.25 + 3.375,
            },
            _ => set,
        };
    }
}

impl Firmware for Mk3 {
    type Limits = Limits;
    type Planner = Buffer;

    fn name(&self) -> String {
        format!("cartesian printer running Prusa firmware 3 ({})", self.name)
    }

    fn limits(&self) -> Limits {
        self.limits
    }

    fn planner(&self) -> Buffer {
        Buffer {
            limits: self.limits,
            position: [0.0; 4],
            exact: [0.0; 4],
            queue: VecDeque::new(),
            end: None,
            last: None,
        }
    }

    fn begin(&self, r: &mut Reader) {
        r.state.flow_moves_e = true;
    }

    fn angle(&self, from: [f64; 2], centre: [f64; 2], to: [f64; 2], clockwise: bool) -> f64 {
        old_angle(from, centre, to, clockwise)
    }

    fn turn(&self, piece: f64, n: usize) -> (f64, f64) {
        gcode::rough_turn(piece, n, 26, piece - piece.powi(3) / 6.0)
    }

    fn arc_pieces(&self, arc: &Arc) -> f64 {
        let [most, least, per_circle, per_second] = self.arc;
        let mut piece = most;
        if per_circle > 0.0 {
            piece = arc.radius * std::f64::consts::TAU / per_circle;
        }
        if per_second > 0.0 {
            piece = piece.min(arc.speed / (60.0 * per_second));
        }
        let piece = if piece < least {
            least
        } else {
            piece.min(most)
        };
        ((arc.radius * arc.angle).hypot(arc.rise) / piece).ceil()
    }

    fn raises(&self) -> Vec<Raise<Limits>> {
        vec![
            Raise::slicer("Print speed", "speeds in the slicer", &[Kind::Print]),
            Raise::slicer(
                "Travel speed",
                "travel speed in the slicer",
                &[Kind::Travel],
            ),
            Raise::new(
                "Acceleration",
                "M204 P and T, M201 X, Y and E, and accelerations in the slicer",
                &[],
                |l: &mut Limits, f| {
                    l.print_accel *= f;
                    l.travel_accel *= f;
                    for axis in [X, Y, E] {
                        l.accel[axis] *= f;
                    }
                },
            ),
            Raise::new(
                "Corner speed",
                "M205 X and Y, and jerk in the slicer",
                &[],
                |l: &mut Limits, f| {
                    l.jerk[X] *= f;
                    l.jerk[Y] *= f;
                },
            ),
            Raise::new("Top speed", "M203 X and Y", &[], |l: &mut Limits, f| {
                l.speed[X] *= f;
                l.speed[Y] *= f;
            }),
            Raise::new(
                "Z moves",
                "M203 Z, M201 Z, M205 Z and Z speed in the slicer",
                &[Kind::Z],
                |l: &mut Limits, f| {
                    l.speed[Z] *= f;
                    l.accel[Z] *= f;
                    l.jerk[Z] *= f;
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
                "Extruder corner speed",
                "M205 E",
                &[],
                |l: &mut Limits, f| {
                    l.jerk[E] *= f;
                },
            ),
        ]
    }

    fn command(&mut self, command: &Command, r: &mut Reader) -> Result<bool, String> {
        let Command::Code(letter, number, w) = command else {
            return Ok(true);
        };
        let l = &mut self.limits;
        let axes = [(X, 'X'), (Y, 'Y'), (Z, 'Z'), (E, 'E')];
        match (letter, *number) {
            // M220 leaves moves of only Z or the extruder alone.
            ('G', "0" | "1" | "10" | "11") => {
                let speed_factor = r.state.speed_factor;
                if !w.has('X') && !w.has('Y') {
                    r.state.speed_factor = 1.0;
                }
                let mut read = Ok(());
                match *number {
                    "10" => r.retract(self.retraction, true),
                    "11" => r.recover(true),
                    _ => read = r.line(w, true),
                }
                r.state.speed_factor = speed_factor;
                read?;
            }
            ('G', "17" | "18" | "19") => {}
            // Anything but G92 E0 stops it first.
            ('G', "92") => {
                if w.has('X') || w.has('Y') || w.has('Z') || w.get('E')?.unwrap_or(0.0) != 0.0 {
                    r.stop();
                }
                return Ok(false);
            }
            ('M', "92" | "201" | "203") => {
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
            ('M', "204") => {
                // With S, T is for the extruder.
                if w.set('S', &mut l.print_accel)? {
                    l.travel_accel = l.print_accel;
                    w.set('T', &mut l.retract_accel)?;
                } else {
                    w.set('P', &mut l.print_accel)?;
                    w.set('T', &mut l.travel_accel)?;
                    w.set('R', &mut l.retract_accel)?;
                }
                r.limits_changed();
            }
            ('M', "205") => {
                w.set('S', &mut l.min_speed)?;
                w.set('T', &mut l.min_travel_speed)?;
                if let Some(us) = w.get('B')? {
                    l.min_segment_time = us * 1e-6;
                }
                if w.set('X', &mut l.jerk[X])? {
                    l.jerk[Y] = l.jerk[X];
                }
                w.set('Y', &mut l.jerk[Y])?;
                w.set('Z', &mut l.jerk[Z])?;
                if w.set('E', &mut self.e_jerk)? {
                    self.set_e_jerk();
                }
                r.limits_changed();
            }
            ('M', "207" | "208") => {
                let retraction = &mut self.retraction;
                let speed = w.get('F')?.map(|f| f / 60.0);
                if *number == "207" {
                    w.set('S', &mut retraction.length)?;
                    w.set('Z', &mut retraction.hop)?;
                    retraction.speed = speed.unwrap_or(retraction.speed);
                } else {
                    w.set('S', &mut retraction.extra)?;
                    retraction.return_speed = speed.unwrap_or(retraction.return_speed);
                }
                retraction.hop_speed = [retraction.speed, retraction.return_speed];
            }
            ('M', "214") => {
                for (value, letter) in self.arc.iter_mut().zip(['P', 'S', 'R', 'F']) {
                    w.set(letter, value)?;
                }
            }
            ('M', "900") => {
                if let Some(k) = w.get('K')?.filter(|k| *k >= 0.0) {
                    if k == 0.0 {
                        self.advance = Advance::Unknown;
                        l.advance = 0.0;
                    } else {
                        if self.advance == Advance::Unknown {
                            self.advance = match k < ADVANCE_1_0 {
                                true => Advance::V15,
                                false => Advance::V10,
                            };
                        }
                        l.advance = match self.advance {
                            Advance::V10 => (k * 0.002 - 0.01).max(0.0),
                            // It turns down factors that belong to the other version.
                            _ if k < ADVANCE_1_0 => k,
                            _ => l.advance,
                        };
                    }
                    self.set_e_jerk();
                    r.limits_changed();
                }
            }
            // Silent mode off and on. With R it goes back to what the menu says.
            ('M', "914" | "915") if !w.has('R') => {
                let most = self.model.most[usize::from(*number == "915")];
                if l.most != most {
                    l.most = most;
                    r.stop();
                    r.limits_changed();
                }
            }
            ('T', _) => {
                r.stop();
                r.untimed("tool changes");
            }
            _ => {
                let name = format!("{letter}{number}");
                if !WAITS.contains(&name.as_str()) && name != "G80" {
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
    steps: u32,
    /// In mm/s², and in steps.
    accel: f64,
    accel_steps: u32,
    nominal: f32,
    nominal_rate: u32,
    /// The speed from which it can stop at once, which is how it ends if nothing follows.
    safe: f32,
    /// It starts from a stop, or as good as one. Moves before it don't change any more.
    from_halt: bool,
    /// How fast it may be entered, and how fast it will be given what is queued behind it.
    max_entry: f32,
    entry: f32,
}

/// How long the step timer waits at a step rate, for a table that goes up in this many steps per second.
const fn waits(step: u32) -> [[u16; 2]; 256] {
    let mut table = [[0; 2]; 256];
    let mut i = 0;
    while i < 256 {
        let at = 2_000_000 / (32 + step * i as u32);
        let next = 2_000_000 / (32 + step * (i as u32 + 1));
        table[i] = [at as u16, (at - next) as u16];
        i += 1;
    }
    table
}

static FAST: [[u16; 2]; 256] = waits(256);
static SLOW: [[u16; 2]; 256] = waits(8);

/// Timer ticks until the next interrupt at this step rate, and how many steps each one takes.
fn wait(rate: u16) -> (u16, u32) {
    let (rate, steps) = match rate.min(40_000) {
        rate if rate > 20_000 => (rate >> 2, 4),
        rate if rate > 10_000 => (rate >> 1, 2),
        rate => (rate, 1),
    };
    let rate = rate.max(32) - 32;
    let ticks = if rate >= 2048 {
        let [at, gain] = FAST[usize::from(rate >> 8)];
        at - ((u32::from(rate & 255) * u32::from(gain) + 128) >> 8) as u16
    } else {
        let [at, gain] = SLOW[usize::from(rate >> 3)];
        at - (gain.wrapping_mul(rate & 7) >> 3)
    };
    (ticks.max(100), steps)
}

/// Multiply two 24-bit numbers and drop the lowest 24 bits, as its assembler does it.
fn multiply(x: u32, y: u32) -> u16 {
    let (a, b, c) = (x & 255, (x >> 8) & 255, (x >> 16) & 255);
    let (d, e, f) = (y & 255, (y >> 8) & 255, (y >> 16) & 255);
    let low = ((a * e) >> 8) + a * f + b * e + c * d + ((b * d) >> 8);
    let high = ((b * f + c * e) << 8).wrapping_add(((c * f) & 255) << 16);
    (low.wrapping_add(high).wrapping_add(128) >> 8) as u16
}

impl Block {
    /// The fastest speed it can get to over its length.
    fn reach(&self, entry: f32) -> f32 {
        (entry * entry + 2.0 * self.accel as f32 * self.dist as f32).sqrt()
    }

    /// How long the step interrupt takes over it, the speed it gets to, and how long it holds that.
    fn step_through(&self, entry: f32, exit: f32) -> (f64, f64, f64) {
        let per_mm = self.nominal_rate as f32 / self.nominal;
        let rate = |speed: f32| {
            ((speed * per_mm).ceil() as u32)
                .max(MIN_RATE)
                .min(self.nominal_rate)
        };
        let (first, last) = (rate(entry), rate(exit));
        let squared = |rate: u32| u64::from(rate) * u64::from(rate);
        let (first2, last2, nominal2) = (squared(first), squared(last), squared(self.nominal_rate));
        let accel = u64::from(self.accel_steps.max(1));
        let steps = u64::from(self.steps);
        let speeds_up = (nominal2 - first2).div_ceil(2 * accel);
        let brakes = (nominal2 - last2) / (2 * accel);
        // The last step that still speeds up, and the last before it brakes.
        let (up_to, down_from) = if speeds_up + brakes < steps {
            (speeds_up, steps - brakes)
        } else {
            let odd = if steps % 2 == 1 { 2 * accel } else { 0 };
            let speeds_up = if last2 >= first2 {
                let up = (last2 - first2 + 4 * accel - 1 + odd) / (4 * accel) + steps / 2;
                up.min(steps)
            } else {
                let down = (first2 - last2 + odd) / (4 * accel) + steps / 2;
                steps - down.min(steps)
            };
            (speeds_up, speeds_up)
        };

        let pace = (f64::from(self.accel_steps) * f64::from(1 << 24) / TICKS) as u32;
        let (first, last, nominal) = (first as u16, last as u16, self.nominal_rate as u16);
        // The timer counts from 0 up to the number it gets, which takes a tick more than the firmware thinks.
        let (mut ticks, mut held) = (0u64, 0u64);
        let mut top = first;
        let (start, mut at_once) = wait(first);
        let (mut rising, mut falling) = (u32::from(start), 0u32);
        let mut done = 0u64;
        loop {
            done += u64::from(at_once);
            let ends = done >= steps;
            let done_now = done.min(steps);
            let ticks_now = if done_now <= up_to {
                top = multiply(rising, pace).wrapping_add(first).min(nominal);
                let (t, n) = wait(top);
                at_once = n;
                rising += u32::from(t);
                u64::from(t) + 1
            } else if done_now > down_from {
                let lost = multiply(falling, pace);
                let rate = if lost > top {
                    last
                } else {
                    (top - lost).max(last)
                };
                let (t, n) = wait(rate);
                at_once = n;
                falling += u32::from(t);
                u64::from(t) + 1
            } else {
                // Steady from here until it brakes.
                let (t, n) = wait(nominal);
                at_once = n;
                let rest = (down_from.min(steps - 1).saturating_sub(done_now)) / u64::from(n);
                done += rest * u64::from(n);
                let steady = (rest + 1) * (u64::from(t) + 1);
                held += steady;
                steady
            };
            ticks += ticks_now;
            if ends {
                break;
            }
        }
        let top = if held > 0 {
            self.nominal
        } else {
            f32::from(top) / per_mm
        };
        (ticks as f64 / TICKS, top.into(), held as f64 / TICKS)
    }
}

pub struct Buffer {
    limits: Limits,
    /// In steps, and before rounding to those.
    position: [f64; 4],
    exact: [f64; 4],
    queue: VecDeque<Block>,
    /// How fast the first move ends, once it is under way.
    end: Option<f32>,
    last: Option<Last>,
}

impl Buffer {
    /// The first move sets off. That settles how fast it ends, even if the next could start faster later on.
    fn start(&mut self) {
        let Some(first) = self.queue.front() else {
            return;
        };
        let reach = first.reach(first.entry);
        let mut end = first.safe;
        if let Some(next) = self.queue.get_mut(1) {
            next.entry = next.entry.min(reach);
            end = next.entry;
        }
        self.end = Some(end);
    }

    /// Finish the first move, and start on the next.
    fn advance(&mut self, plan: &mut Plan) {
        if self.end.is_none() {
            self.start();
        }
        let exit = self.end.take().expect("it is under way");
        let block = self.queue.pop_front().expect("something is queued");
        let (time, top, held) = block.step_through(block.entry, exit);
        plan.add(&block.ask, time, top, held);
        if let Some(next) = self.queue.front_mut() {
            next.entry = next.entry.min(block.reach(block.entry));
        }
        self.start();
    }

    fn push(&mut self, to: &gcode::Move, plan: &mut Plan) {
        while self.queue.len() >= QUEUE {
            self.advance(plan);
        }
        let l = self.limits;
        let target: [f64; 4] = from_fn(|i| gcode::nearest_step(to.to[i], l.steps[i]));
        let count: [f64; 4] = from_fn(|i| (target[i] - self.position[i]).abs());
        let most = count.iter().fold(0.0, |a: f64, b| a.max(*b));
        if most <= DROP_STEPS {
            return;
        }
        // In single precision, like the firmware, because rounding decides about the steps a second.
        let single: [f32; 4] =
            from_fn(|i| (target[i] - self.position[i]) as f32 / l.steps[i] as f32);
        let d = single.map(f64::from);
        self.position = target;
        let exact: [f64; 4] = from_fn(|i| to.to[i] - self.exact[i]);
        self.exact = to.to;
        let flat = count[..3].iter().any(|n| *n > DROP_STEPS);
        let [x, y, z, e] = single;
        let single = match flat {
            true => (x * x + y * y + z * z).sqrt(),
            false => e.abs(),
        };
        let dist = f64::from(single);
        let ask = plan.ask(&exact, dist, to.speed);
        let slowest = if count[E] > 0.0 {
            l.min_speed
        } else {
            l.min_travel_speed
        };
        // How many moves like this one would fit in a second. Those across the bed go by M220, even at 100%.
        let speed = match d[X] != 0.0 || d[Y] != 0.0 {
            true => (ask.speed * 60.0) as f32 * 100.0 * (1.0 / 6000.0),
            false => ask.speed as f32,
        };
        let mut fit_in = speed.max(slowest as f32) * (1.0 / single);
        let queued = self.queue.len();
        if queued > 1 && queued < 8 {
            // Slow short moves down while the buffer is still filling up.
            let time = (1e6 / fit_in).round() as i64;
            let short = (l.min_segment_time * 1e6).round() as i64 - time;
            if short > 0 {
                fit_in = 1e6 / (time + 2 * short / queued as i64) as f32;
            }
        }
        let rate = d.map(|d| d / dist);
        let steps_per_mm = most / dist;
        let speed = d.map(|d| d as f32 * fit_in);
        let factor = fit(&speed, &l.speed);
        let speed = speed.map(|v| v * factor);
        let nominal = single * fit_in * factor;
        let asked = (most as f32 * fit_in).ceil();

        let mut accel = (l.retract_accel * steps_per_mm).ceil();
        if count[..3].iter().any(|n| *n > 0.0) {
            let set = if count[E] > 0.0 {
                l.print_accel
            } else {
                l.travel_accel
            };
            accel = (set * steps_per_mm).ceil();
            let flat = (exact[X] * exact[X] + exact[Y] * exact[Y] + exact[Z] * exact[Z]).sqrt();
            let filament = exact[E] / flat;
            if l.advance > 0.0
                && d[E] >= 0.0
                && d[Z].abs() < 0.5
                && filament > 0.0
                && filament <= 3.0
            {
                // The extruder has to jump to the speed that pressure advance adds.
                accel = accel.min((l.jerk[E] / (l.advance * filament) * steps_per_mm).ceil());
            }
            for (i, n) in count.iter().enumerate() {
                accel = accel.min((l.accel[i] * l.steps[i] * most / n).floor());
            }
        }

        // The first axis that is too fast to stop at once sets this to its own limit, whatever the others do.
        let mut safe = nominal;
        let mut limited = false;
        for (speed, jerk) in speed.iter().zip(&l.jerk) {
            let jerk = *jerk as f32;
            if speed.abs() > jerk {
                safe = match limited {
                    true => safe.min(jerk * nominal / speed.abs()),
                    false => jerk,
                };
                limited = true;
            }
        }
        let (max_entry, from_halt) = match self.last.as_ref().filter(|_| queued > 1) {
            Some(last) => jerk_corner(&speed, nominal, safe, last, &l.jerk),
            None => (safe, true),
        };
        let accel_mm = accel / steps_per_mm;
        let entry = max_entry.min((safe * safe + 2.0 * accel_mm as f32 * single).sqrt());
        self.last = Some(Last {
            unit: rate,
            speed,
            nominal,
            safe,
            prints: d[E] > 0.0,
        });
        self.queue.push_back(Block {
            ask,
            dist,
            steps: most as u32,
            accel: accel_mm,
            accel_steps: accel as u32,
            nominal,
            nominal_rate: (asked * factor) as u32,
            safe,
            from_halt,
            max_entry,
            entry,
        });
        // Walk back from here, and raise how fast each move can start as far as braking allows.
        let mut exit = entry;
        for m in self.queue.iter_mut().skip(1).rev().skip(1) {
            if m.from_halt {
                break;
            }
            if m.entry != m.max_entry {
                let entry = m.max_entry.min(m.reach(exit));
                if entry == m.entry {
                    break;
                }
                m.entry = entry;
            }
            exit = m.entry;
        }
    }
}

impl Planner for Buffer {
    type Limits = Limits;

    fn set_limits(&mut self, limits: &Limits) {
        self.limits = *limits;
        for axis in [X, Y] {
            let l = &mut self.limits;
            l.speed[axis] = l.speed[axis].min(l.most[0]);
            l.accel[axis] = l.accel[axis].min(l.most[1]);
        }
    }

    fn go(&mut self, to: &gcode::Move, plan: &mut Plan) {
        let from = self.exact;
        let mut pieces = 1.0;
        if to.curve.is_none() {
            let flat = (to.to[X] - from[X]).abs() + (to.to[Y] - from[Y]).abs();
            pieces = (flat / MESH_PIECE).ceil();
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
        while !self.queue.is_empty() {
            self.advance(plan);
        }
        self.end = None;
        self.last = None;
    }
}
