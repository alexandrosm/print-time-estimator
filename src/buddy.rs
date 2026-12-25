//! Prusa's Buddy firmware, which runs the MINI, MK3.5, MK3.9, MK4, XL, iX and CORE One.
//!
//! Follows Prusa-Firmware-Buddy, copyright (C) Prusa Research and the Marlin contributors, GNU GPLv3: in
//! lib/Marlin/Marlin/src, module/planner.cpp, module/motion.cpp, feature/precise_stepping/precise_stepping.cpp and
//! gcode/. Variables holding a squared speed end in `2`.

use std::array::from_fn;
use std::collections::VecDeque;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};

use crate::gcode::{self, apply, Arc, Command, Reader, E, X, Y, Z};
use crate::marlin::{dot, fit, jerk_corner, safe_speed, setting, Corner, Last, WAITS};
use crate::plan::{ramp, Ask, Kind, Plan, PAUSES};
use crate::{Firmware, Planner, Raise};

/// How many moves fit in the queue, counting those under way.
const QUEUE: usize = 31;
/// It takes at least this many motor steps to make a move. Shorter ones join the next.
const MIN_STEPS: f64 = 6.0;
/// The planner counts in quarters of a step.
const PER_STEP: f64 = 4.0;
/// Moves start and stop at 0.05 mm/s.
const REST2: f64 = 0.0025;
/// How far an arc's pieces may be off the true arc, their longest and shortest length in mm, and how many there
/// are in a second at most.
const ARC_ERROR: f64 = 0.02;
const ARC_PIECE: [f64; 2] = [0.1, 2.0];
const ARC_PIECES_PER_SECOND: f64 = 50.0;
/// Printers with a door cut moves into pieces of at most this many mm of Z, and this many seconds, so that opening
/// it stops them soon.
const DOOR_PIECE: [f32; 2] = [0.05, 0.1];

// Motor steps are worked out ahead of time. That settles the speeds of the moves they belong to, so there is less of
// the queue left to look ahead in.

/// How many steps are worked out ahead. CoreXY printers drive X and Y by phase stepping, which goes by changes of
/// speed instead.
const STEPS_AHEAD: f64 = 1023.0;
const CHANGES_AHEAD: f64 = 32.0;
/// The input shaper turns one change of speed into this many, for X and Y together.
const SHAPED: f64 = 6.0;
/// It also makes a move last this much longer, in seconds.
const SHAPER_TAIL: f64 = 0.012;
/// Pressure advance and how many seconds it is smoothed over, unless M572 or M900 says otherwise.
const ADVANCE: [f64; 2] = [0.036, 0.04];
/// Work is only done every millisecond, so on average it is this late.
const POLL: f64 = 0.0005;

/// The most that M203 and M201 can be set to.
#[derive(Clone, Copy, PartialEq)]
struct Most {
    speed: [f64; 4],
    accel: [f64; 4],
}

/// What is built in for a printer.
#[derive(Clone, Copy)]
struct Model {
    /// As M115 gives it.
    name: &'static str,
    corexy: bool,
    door: bool,
    steps: [f64; 4],
    speed: [f64; 4],
    accel: [f64; 4],
    /// M204 P, R, T and F.
    accels: [f64; 4],
    /// M205 X, Y, Z and E, on printers that don't use M205 J.
    jerk: Option<[f64; 4]>,
    /// Normally, and in stealth mode.
    most: [Most; 2],
}

/// The most that M205 can be set to, normally and in stealth mode.
const MOST_JERK: [[f64; 4]; 2] = [[10.0, 10.0, 2.0, 10.0], [8.0, 8.0, 2.0, 10.0]];

/// Before 6.5.1 the others took corners by M205 X, Y, Z and E too.
const OLD_JERK: [f64; 4] = [8.0, 8.0, 2.0, 5.0];

/// From include/marlin/Configuration_*.h.
const MODELS: [Model; 7] = [
    Model {
        name: "MINI",
        corexy: false,
        door: false,
        steps: [100.0, 100.0, 400.0, 325.0],
        speed: [180.0, 180.0, 12.0, 80.0],
        accel: [1250.0, 1250.0, 400.0, 4000.0],
        accels: [1250.0, 1250.0, 1250.0, 50.0],
        jerk: Some([8.0, 8.0, 2.0, 10.0]),
        most: [
            Most {
                speed: [400.0, 400.0, 12.0, 80.0],
                accel: [7000.0, 7000.0, 400.0, 5000.0],
            },
            Most {
                speed: [180.0, 180.0, 12.0, 80.0],
                accel: [2500.0, 2500.0, 400.0, 5000.0],
            },
        ],
    },
    Model {
        name: "MK3.5",
        corexy: false,
        door: false,
        steps: [100.0, 100.0, 400.0, 266.0],
        speed: [200.0, 200.0, 40.0, 45.0],
        accel: [1250.0, 1250.0, 400.0, 4000.0],
        accels: [1250.0, 1250.0, 1250.0, 120.0],
        jerk: Some([8.0, 8.0, 2.0, 5.0]),
        most: [
            Most {
                speed: [300.0, 300.0, 12.0, 120.0],
                accel: [7000.0, 7000.0, 750.0, 6000.0],
            },
            Most {
                speed: [160.0, 160.0, 40.0, 100.0],
                accel: [2500.0, 2500.0, 200.0, 2500.0],
            },
        ],
    },
    Model {
        name: "MK4",
        corexy: false,
        door: false,
        steps: [100.0, 100.0, 400.0, 380.0],
        speed: [400.0, 400.0, 40.0, 50.0],
        accel: [1250.0, 1250.0, 200.0, 1500.0],
        accels: [1250.0, 800.0, 1250.0, 120.0],
        jerk: None,
        most: [
            Most {
                speed: [300.0, 300.0, 40.0, 100.0],
                accel: [7000.0, 7000.0, 750.0, 6000.0],
            },
            Most {
                speed: [160.0, 160.0, 40.0, 100.0],
                accel: [2500.0, 2500.0, 200.0, 2500.0],
            },
        ],
    },
    Model {
        name: "XL",
        corexy: true,
        door: false,
        steps: [100.0, 100.0, 800.0, 380.0],
        speed: [550.0, 550.0, 12.0, 45.0],
        accel: [5000.0, 5000.0, 200.0, 1500.0],
        accels: [1800.0, 1200.0, 5000.0, 120.0],
        jerk: None,
        most: [
            Most {
                speed: [460.0, 460.0, 20.0, 100.0],
                accel: [7000.0, 7000.0, 200.0, 6000.0],
            },
            Most {
                speed: [140.0, 140.0, 12.0, 100.0],
                accel: [2500.0, 2500.0, 200.0, 2500.0],
            },
        ],
    },
    Model {
        name: "COREONE",
        corexy: true,
        door: true,
        steps: [100.0, 100.0, 400.0, 380.0],
        speed: [350.0, 350.0, 30.0, 50.0],
        accel: [10000.0, 10000.0, 1000.0, 1500.0],
        accels: [1250.0, 1250.0, 1500.0, 120.0],
        jerk: None,
        most: [
            Most {
                speed: [350.0, 350.0, 35.0, 100.0],
                accel: [10000.0, 10000.0, 1000.0, 6000.0],
            },
            Most {
                speed: [160.0, 160.0, 12.0, 100.0],
                accel: [2500.0, 2500.0, 200.0, 2500.0],
            },
        ],
    },
    Model {
        name: "COREONEL",
        corexy: true,
        door: true,
        steps: [100.0, 100.0, 800.0, 380.0],
        speed: [500.0, 500.0, 15.0, 50.0],
        accel: [10000.0, 10000.0, 500.0, 1500.0],
        accels: [1250.0, 1250.0, 1500.0, 120.0],
        jerk: None,
        most: [
            Most {
                speed: [500.0, 500.0, 15.0, 50.0],
                accel: [10000.0, 10000.0, 1000.0, 6000.0],
            },
            Most {
                speed: [160.0, 160.0, 8.0, 50.0],
                accel: [2500.0, 2500.0, 200.0, 2500.0],
            },
        ],
    },
    Model {
        name: "iX",
        corexy: true,
        door: false,
        steps: [79.01, 79.01, 800.0, 380.0],
        speed: [500.0, 500.0, 12.0, 60.0],
        accel: [7500.0, 7500.0, 1000.0, 5000.0],
        accels: [1250.0, 1250.0, 1500.0, 120.0],
        jerk: None,
        most: [
            Most {
                speed: [700.0, 700.0, 20.0, 100.0],
                accel: [15000.0, 15000.0, 200.0, 6000.0],
            },
            Most {
                speed: [140.0, 140.0, 12.0, 100.0],
                accel: [2500.0, 2500.0, 200.0, 2500.0],
            },
        ],
    },
];

#[derive(Clone, Copy, PartialEq)]
pub struct Limits {
    /// M203 and M201 as they were set. The printer won't go above `most`.
    pub speed: [f64; 4],
    pub accel: [f64; 4],
    /// M204 P, T and R.
    pub print_accel: f64,
    pub travel_accel: f64,
    pub retract_accel: f64,
    /// `M204 F`, how fast the filament may speed up while printing. 0 turns it off.
    pub filament_accel: f64,
    pub corner: Corner,
    /// `M205 S` and `T`.
    pub min_speed: f64,
    pub min_travel_speed: f64,
    /// Steps per mm, from M92.
    pub steps: [f64; 4],
    /// `M572 S` and `W`.
    pub advance: [f64; 2],
    most: Most,
    most_jerk: [f64; 4],
}

#[derive(Clone)]
pub struct Buddy {
    model: Model,
    /// As M115 or the user gives it.
    name: String,
    limits: Limits,
}

/// Capitals, letters and digits only, so that "CORE One" and "COREONE" are the same.
fn plain(name: &str) -> String {
    let kept = name.chars().filter(char::is_ascii_alphanumeric);
    kept.collect::<String>().to_ascii_uppercase()
}

fn find(name: &str) -> Option<Model> {
    let name = plain(name);
    let name = name
        .trim_start_matches("ORIGINAL")
        .trim_start_matches("PRUSA");
    // The MK3.9 is an MK4 with other motors. The rest of a name says what comes with the printer.
    let extras = [
        "", "S", "P", "IS", "HF", "SHF", "INDX", "OAK", "MMU3", "SMMU3",
    ];
    let is = |model: &str| {
        name.strip_prefix(model)
            .is_some_and(|s| extras.contains(&s))
    };
    if is("MK39") {
        return find("MK4");
    }
    MODELS.into_iter().find(|m| is(&plain(m.name)))
}

/// The replies to M115 and M503.
pub fn recognise(text: &str) -> bool {
    text.contains("FIRMWARE_NAME:Prusa-Firmware-Buddy")
}

impl Buddy {
    /// A printer as it comes from the factory, by its name.
    pub fn named(name: &str) -> Option<Self> {
        let model = find(name)?;
        Some(Self {
            model,
            name: name.trim().into(),
            limits: Limits {
                speed: model.speed,
                accel: model.accel,
                print_accel: model.accels[0],
                retract_accel: model.accels[1],
                travel_accel: model.accels[2],
                filament_accel: model.accels[3],
                corner: model.jerk.map_or(Corner::Deviation(0.01), Corner::Jerk),
                min_speed: 0.0,
                min_travel_speed: 0.0,
                steps: model.steps,
                advance: ADVANCE,
                most: model.most[0],
                most_jerk: MOST_JERK[0],
            },
        })
    }

    /// Read the replies to M115 and M503.
    pub fn read(text: &str) -> Result<Self, String> {
        let name = text.split("MACHINE_TYPE:").nth(1).unwrap_or_default();
        let name = name.split_whitespace().next().unwrap_or_default();
        let name = name.trim_start_matches("Prusa-");
        let mut printer = Self::named(name)
            .ok_or_else(|| format!("this tool doesn't know the Prusa {name} yet"))?;
        printer.name = name.into();
        let codes: Vec<_> = text.lines().filter_map(setting).collect();
        let mut corners = codes.iter().filter(|c| c.starts_with("M205 "));
        let version = text.split("Prusa-Firmware-Buddy ").nth(1);
        let version: Vec<u32> = version
            .unwrap_or_default()
            .split(|c: char| !c.is_ascii_digit())
            .map_while(|n| n.parse().ok())
            .collect();
        let old = !version.is_empty() && version < vec![6, 5, 1];
        if printer.model.jerk.is_none() && corners.next().map_or(old, |c| !c.contains('J')) {
            printer.limits.corner = Corner::Jerk(OLD_JERK);
        }
        // Older versions don't have this limit.
        if !codes
            .iter()
            .any(|c| c.starts_with("M204 ") && c.contains('F'))
        {
            printer.limits.filament_accel = 0.0;
        }
        Ok(apply(&codes.join("\n"), printer)?.0)
    }
}

impl Limits {
    /// How many seconds ahead moves have to be known, and how many it takes to start again after running out of
    /// them, which was measured. The input shaper and pressure advance both look ahead.
    fn lead(&self) -> (f64, f64) {
        match self.advance {
            [k, smoothing] if k > 0.0 => (
                (0.5 * smoothing + 0.0015).max(0.008),
                (1.35 * smoothing - 0.002).max(0.029),
            ),
            _ => (0.008, 0.02),
        }
    }
}

impl Firmware for Buddy {
    type Limits = Limits;
    type Planner = Ring;

    fn name(&self) -> String {
        let kind = if self.model.corexy {
            "corexy"
        } else {
            "cartesian"
        };
        format!(
            "{kind} printer running Prusa Buddy firmware ({})",
            self.name
        )
    }

    fn limits(&self) -> Limits {
        self.limits
    }

    fn planner(&self) -> Ring {
        Ring {
            corexy: self.model.corexy,
            door: self.model.door,
            limits: self.limits,
            position: [0.0; 4],
            exact: [0.0; 4],
            open: VecDeque::new(),
            settled: VecDeque::new(),
            done: Mark::default(),
            stalled: false,
            last: None,
        }
    }

    fn arc_pieces(&self, arc: &Arc) -> f64 {
        // It goes by the speed that F set, even if M220 changed it since.
        let piece = (8.0 * arc.radius * ARC_ERROR)
            .sqrt()
            .min(arc.speed / arc.speed_factor / ARC_PIECES_PER_SECOND);
        (arc.radius * arc.angle / piece.clamp(ARC_PIECE[0], ARC_PIECE[1]) + 0.8).floor()
    }

    fn raises(&self) -> Vec<Raise<Limits>> {
        let corner = match self.limits.corner {
            Corner::Deviation(_) => "M205 J",
            Corner::Jerk(_) => "M205 X and Y, and jerk in the slicer",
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
                "Filament acceleration",
                "M204 F",
                &[],
                |l: &mut Limits, f| {
                    l.filament_accel *= f;
                },
            ),
            Raise::new(
                "Corner speed",
                corner,
                &[],
                |l: &mut Limits, f| match &mut l.corner {
                    Corner::Deviation(mm) => *mm *= f,
                    Corner::Jerk(jerk) => {
                        jerk[X] *= f;
                        jerk[Y] *= f;
                    }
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
        ];
        if let Corner::Jerk(_) = self.limits.corner {
            raises.push(Raise::new(
                "Extruder corner speed",
                "M205 E",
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
            // It doesn't have firmware retraction, or other planes for arcs.
            ('G', "10" | "11" | "17" | "18" | "19") => {}
            // This also undoes M82 and M83.
            ('G', "90" | "91") => {
                r.state.relative = *number == "91";
                r.state.relative_e = r.state.relative;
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
                if w.set('S', &mut l.print_accel)? {
                    l.travel_accel = l.print_accel;
                }
                w.set('P', &mut l.print_accel)?;
                w.set('T', &mut l.travel_accel)?;
                w.set('R', &mut l.retract_accel)?;
                w.set('F', &mut l.filament_accel)?;
                r.limits_changed();
            }
            ('M', "205") => {
                w.set('S', &mut l.min_speed)?;
                w.set('T', &mut l.min_travel_speed)?;
                match &mut l.corner {
                    Corner::Deviation(mm) => {
                        let given = w.get('J')?.filter(|j| (0.01..=0.3).contains(j));
                        *mm = given.unwrap_or(*mm);
                    }
                    Corner::Jerk(jerk) => {
                        for (axis, letter) in axes {
                            w.set(letter, &mut jerk[axis])?;
                        }
                    }
                }
                r.limits_changed();
            }
            ('M', "572" | "900") => {
                let mut advance = l.advance;
                if *number == "572" {
                    w.set('S', &mut advance[0])?;
                    w.set('W', &mut advance[1])?;
                } else if let Some(k) = w.get('K')?.filter(|k| (0.0..=10.0).contains(k)) {
                    advance = [k, ADVANCE[1]];
                }
                if advance != l.advance {
                    l.advance = advance;
                    r.stop();
                    r.limits_changed();
                }
            }
            // Stealth mode off and on.
            ('M', "9140" | "9150") => {
                let stealth = usize::from(*number == "9150");
                l.most = self.model.most[stealth];
                l.most_jerk = MOST_JERK[stealth];
                r.stop();
                r.limits_changed();
            }
            ('T' | 'P', _) => {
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

/// Prusa calls this a block.
struct Block {
    ask: Ask,
    dist: f64,
    /// Steps of all motors together.
    steps: f64,
    accel: f64,
    nominal2: f64,
    /// How fast it may be entered, and how fast it will be given what is queued behind it.
    max_entry2: f64,
    entry2: f64,
}

/// A point in the motion that has been worked out: how much time and work lead up to it. Work is counted in steps or
/// in changes of speed, whichever limits how far ahead the printer can get.
#[derive(Clone, Copy, Default)]
struct Mark {
    time: f64,
    work: f64,
}

pub struct Ring {
    corexy: bool,
    door: bool,
    limits: Limits,
    /// In quarters of a step, and before rounding to those.
    position: [f64; 4],
    exact: [f64; 4],
    /// Moves whose speeds can still change.
    open: VecDeque<Block>,
    /// The ends of moves that are settled but not over yet.
    settled: VecDeque<Mark>,
    /// The end of the last move that is over.
    done: Mark,
    /// Whether it ran out of moves that it could still change. It finishes the settled ones, and starts again.
    stalled: bool,
    last: Option<Last>,
}

impl Ring {
    /// Settle the speeds of the first open move.
    fn settle(&mut self, plan: &mut Plan) {
        let Some(m) = self.open.pop_front() else {
            return;
        };
        let reach2 = m.entry2 + 2.0 * m.accel * m.dist;
        let exit2 = match self.open.front_mut() {
            // It may have been too slow to reach the speed that the next one could start at.
            Some(next) => {
                next.entry2 = next.entry2.min(reach2);
                next.entry2
            }
            None => REST2,
        };
        // Jerk may let the next move start faster than this one ever goes.
        let exit2 = exit2.min(m.nominal2);
        let cruise2 = (0.5 * (reach2 + exit2)).min(m.nominal2);
        let cruise2 = cruise2.max(m.entry2).max(exit2);
        let time = plan.add_trapezoid(&m.ask, m.accel, m.entry2, cruise2, exit2);
        let ramps = usize::from(cruise2 > m.entry2) + usize::from(cruise2 > exit2);
        let cruises = ramp(m.entry2, cruise2, m.accel).0 + ramp(exit2, cruise2, m.accel).0;
        let changes = (ramps + usize::from(cruises < m.dist - 1e-6)) as f64;
        let work = match self.corexy {
            true => SHAPED * changes,
            false => m.steps + (SHAPED + 2.0) * changes,
        };
        let end = self.end();
        self.settled.push_back(Mark {
            time: end.time + time,
            work: end.work + work,
        });
    }

    /// The end of the last settled move.
    fn end(&self) -> Mark {
        self.settled.back().copied().unwrap_or(self.done)
    }

    fn work_at(&self, time: f64) -> f64 {
        let mut from = self.done;
        for to in &self.settled {
            if time < to.time {
                let share = (time - from.time) / (to.time - from.time);
                return from.work + (to.work - from.work) * share.max(0.0);
            }
            from = *to;
        }
        from.work
    }

    /// Wait until the first move is over. By then the printer has worked out more of what comes next.
    fn advance(&mut self, plan: &mut Plan) {
        if self.settled.is_empty() {
            self.settle(plan);
        }
        self.done = self.settled.pop_front().expect("something is settled");
        if self.stalled {
            if self.settled.is_empty() {
                self.stalled = false;
                self.done = Mark::default();
                plan.pause(PAUSES, self.limits.lead().1);
            }
            return;
        }
        let lead = self.limits.lead().0;
        // CoreXY printers drive X and Y by phase stepping, which goes by changes of speed instead of steps.
        let ahead = match self.corexy {
            true => CHANGES_AHEAD,
            false => STEPS_AHEAD,
        };
        let known = self.work_at(self.done.time + SHAPER_TAIL - POLL) + ahead;
        loop {
            let runs_dry = self.work_at(self.end().time - lead) <= known;
            let fills_up = self.corexy && self.settled.len() < QUEUE / 2;
            if !(runs_dry || fills_up) {
                break;
            }
            if self.open.is_empty() {
                // Nothing came in time, so it stops.
                self.stalled = runs_dry;
                break;
            }
            self.settle(plan);
        }
    }

    /// Fastest corner by "junction deviation", squared.
    fn deviation2(&self, mm: f64, dist: f64, unit: &[f64; 4], accel: f64, last: &Last) -> f64 {
        let cos = -dot(&last.unit, unit);
        if cos > 0.999999 {
            return REST2;
        }
        let across: [f64; 4] = from_fn(|i| unit[i] - last.unit[i]);
        let size = dot(&across, &across).sqrt();
        let mut accel = accel;
        // Where a straight move was cut up, what's left of the angle is rounding.
        if size > 1e-6 {
            for (part, most) in across.iter().zip(&self.limits.accel) {
                accel = accel.min(most * size / part.abs());
            }
            // Filament speeds up and slows down where a line starts and ends, too.
            if last.prints || self.prints(unit) {
                accel = accel.min(self.limits.filament_accel * size / across[E].abs());
            }
        }
        let cos = cos.max(-0.999999);
        let sin_half = (0.5 * (1.0 - cos)).sqrt();
        let corner2 = accel * mm * sin_half / (1.0 - sin_half);
        if dist >= 1.0 || cos >= -FRAC_1_SQRT_2 {
            return corner2;
        }
        // Short pieces of a curve: treat them as the arc they follow. This is how the firmware gets the angle.
        let powers = [
            0.032843707,
            -1.451838349,
            29.66153956,
            -131.1123477,
            262.8130562,
            -242.7199627,
            84.31466202,
        ];
        let asin = powers.iter().rev().fold(0.0, |sum, p| sum * -cos + p);
        corner2.min(dist * accel / (FRAC_PI_2 - asin))
    }

    /// Whether a move in this direction prints, for the limit on filament acceleration.
    fn prints(&self, unit: &[f64; 4]) -> bool {
        self.limits.filament_accel > 0.0 && unit[E] > 0.0 && (unit[X] != 0.0 || unit[Y] != 0.0)
    }

    fn push(&mut self, to: &gcode::Move, plan: &mut Plan) {
        let l = self.limits;
        let target: [f64; 4] = from_fn(|i| gcode::nearest_step(to.to[i], l.steps[i] * PER_STEP));
        let count: [f64; 4] = from_fn(|i| target[i] - self.position[i]);
        if count.iter().all(|n| n.abs() < MIN_STEPS * PER_STEP) {
            return;
        }
        self.position = target;
        let mut exact: [f64; 4] = from_fn(|i| to.to[i] - self.exact[i]);
        self.exact = to.to;
        let d: [f64; 4] = from_fn(|i| count[i] / (l.steps[i] * PER_STEP));
        let flat2 = d[X] * d[X] + d[Y] * d[Y] + d[Z] * d[Z];
        let dist = if flat2 > 0.0 {
            flat2.sqrt()
        } else {
            d[E].abs()
        };
        let ask = plan.ask(&exact, dist, to.speed);
        while self.settled.len() + self.open.len() >= QUEUE {
            self.advance(plan);
        }

        let slowest = match d[E] != 0.0 {
            true => l.min_speed,
            false => l.min_travel_speed,
        };
        let mut nominal = ask.speed.max(slowest);
        let rate = d.map(|d| d / dist);
        let mut speeds = rate.map(|r| r * nominal);
        if self.corexy {
            speeds[X] = speeds[X].abs() + speeds[Y].abs();
            speeds[Y] = 0.0;
        }
        nominal *= f64::from(fit(&speeds.map(|v| v as f32), &l.speed));
        let speed = rate.map(|r| (r * nominal) as f32);
        let nominal2 = nominal * nominal;

        let mut accel = l.retract_accel;
        if flat2 > 0.0 {
            accel = match d[E] != 0.0 {
                true => l.print_accel,
                false => l.travel_accel,
            };
            for (rate, most) in rate.iter().zip(&l.accel) {
                accel = accel.min(most / rate.abs());
            }
            if self.prints(&d) {
                accel = accel.min(l.filament_accel / rate[E]);
            }
        }

        // Corners go by the filament that the file asks for, before M221.
        exact[E] /= to.flow_factor;
        let size = match self.corexy {
            true => dot(&exact, &exact).sqrt(),
            false => dist,
        };
        let unit = exact.map(|d| d / size);
        let safe = match l.corner {
            Corner::Jerk(jerk) => safe_speed(&speed, nominal as f32, &jerk),
            Corner::Deviation(_) => 0.0,
        };
        // With nothing left that can still change, it has to start from rest.
        let last = self.last.as_ref().filter(|_| !self.open.is_empty());
        let max_entry2 = match (l.corner, last) {
            (Corner::Deviation(mm), Some(last)) => self
                .deviation2(mm, dist, &unit, accel, last)
                .min(nominal2)
                .min(f64::from(last.nominal).powi(2)),
            (Corner::Jerk(jerk), Some(last)) => {
                let (corner, _) = jerk_corner(&speed, nominal as f32, safe, last, &jerk);
                corner.powi(2).into()
            }
            (Corner::Jerk(_), None) => f64::from(safe * safe),
            (Corner::Deviation(_), None) => 0.0,
        };
        self.last = Some(Last {
            unit,
            speed,
            nominal: nominal as f32,
            safe,
            prints: self.prints(&d),
        });
        self.open.push_back(Block {
            ask,
            dist,
            steps: count.iter().map(|n| n.abs()).sum::<f64>() / PER_STEP,
            accel,
            nominal2,
            max_entry2: max_entry2.max(REST2),
            entry2: REST2,
        });
        // Walk back from here, and raise how fast each move can start as far as braking allows. The first one
        // can't change, because the move before it is settled.
        let mut exit2 = REST2;
        for m in self.open.iter_mut().skip(1).rev() {
            let entry2 = m.max_entry2.min(exit2 + 2.0 * m.accel * m.dist);
            if entry2 == m.entry2 {
                break;
            }
            m.entry2 = entry2;
            exit2 = entry2;
        }
    }
}

impl Planner for Ring {
    type Limits = Limits;

    fn set_limits(&mut self, limits: &Limits) {
        let mut l = *limits;
        for i in 0..4 {
            l.speed[i] = l.speed[i].min(l.most.speed[i]);
            l.accel[i] = l.accel[i].min(l.most.accel[i]);
            if let Corner::Jerk(jerk) = &mut l.corner {
                jerk[i] = jerk[i].min(l.most_jerk[i]);
            }
        }
        self.limits = l;
    }

    fn go(&mut self, to: &gcode::Move, plan: &mut Plan) {
        let from = self.exact;
        let mut pieces = 1.0;
        if self.door && to.curve.is_none() {
            // A hop of 0.4 mm can make 7 pieces or 8, going by how the firmware rounds.
            let d: [f32; 3] = from_fn(|i| to.to[i] as f32 - from[i] as f32);
            let seconds = d[X].hypot(d[Y]) / to.speed as f32;
            let most = (d[Z].abs() / DOOR_PIECE[0]).max(seconds / DOOR_PIECE[1]);
            pieces = f64::from(most).floor().max(1.0);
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
        while !self.open.is_empty() {
            self.settle(plan);
        }
        self.settled.clear();
        self.done = Mark::default();
        self.stalled = false;
        self.last = None;
    }
}
