//! Adds up where the time goes, whichever firmware planned the moves.

/// Groups that time is counted under. The file's own features follow these.
pub const TRAVEL: usize = 0;
pub const Z_MOVES: usize = 1;
pub const RETRACTION: usize = 2;
pub const PAUSES: usize = 3;
pub const UNLABELLED: usize = 4;
pub const GROUPS: [&str; 5] = [
    "Travel",
    "Z moves",
    "Retraction and wipes",
    "Pauses",
    "Unlabelled",
];

/// What a move is for. Slicers set a speed for each of these.
#[derive(Clone, Copy, PartialEq)]
pub enum Kind {
    Print,
    Travel,
    Z,
    Retraction,
}

/// What the file asked of a move, kept until the planner has settled how fast it really goes.
#[derive(Clone, Copy)]
pub struct Ask {
    group: usize,
    pub dist: f64,
    pub speed: f64,
    /// Filament pushed out, in mm.
    filament: f64,
}

/// Time and motion counted under one group.
#[derive(Clone, Default)]
pub struct Tally {
    pub time: f64,
    pub dist: f64,
    /// Time the same distance would take at the requested speeds.
    pub ideal: f64,
    /// Time spent cruising at the requested speed.
    pub at_speed: f64,
}

pub struct Plan {
    pub groups: Vec<Tally>,
    pub moves: usize,
    /// Moves that were left out, because they go where the printer can't.
    pub unreachable: usize,
    /// What-if factors on the slicer's speeds, in the order of `Kind`.
    pub(crate) speeds: [f64; 4],
    /// Group of the feature being printed.
    pub(crate) feature: usize,
    filament_area: f64,
    /// Printing time by flow, in steps of a quarter mm³/s.
    flow: Vec<f64>,
    /// Plastic printed, in mm³.
    volume: f64,
}

impl Plan {
    pub(crate) fn new(filament_diameter: f64) -> Self {
        Self {
            groups: vec![Tally::default(); GROUPS.len()],
            moves: 0,
            unreachable: 0,
            speeds: [1.0; 4],
            feature: UNLABELLED,
            filament_area: std::f64::consts::PI * (filament_diameter * 0.5).powi(2),
            flow: Vec::new(),
            volume: 0.0,
        }
    }

    /// Sort a move by what it does. `d` is how far the file sends each axis, exactly 0 for the ones that stay put.
    /// Rounded to motor steps, a short print move can look like travel.
    pub fn ask(&self, d: &[f64; 4], dist: f64, speed: f64) -> Ask {
        let still = d[0] == 0.0 && d[1] == 0.0;
        let (group, kind) = if d[3] < 0.0 || (still && d[2] == 0.0) {
            (RETRACTION, Kind::Retraction)
        } else if d[3] > 0.0 {
            (self.feature, Kind::Print)
        } else if still {
            (Z_MOVES, Kind::Z)
        } else {
            (TRAVEL, Kind::Travel)
        };
        Ask {
            group,
            dist,
            speed: speed * self.speeds[kind as usize],
            filament: d[3],
        }
    }

    /// Count a move that takes `time`, `cruise_time` of it at its top speed `cruise`.
    pub fn add(&mut self, ask: &Ask, time: f64, cruise: f64, cruise_time: f64) {
        let group = &mut self.groups[ask.group];
        group.time += time;
        group.dist += ask.dist;
        group.ideal += ask.dist / ask.speed;
        if cruise >= 0.99 * ask.speed {
            group.at_speed += cruise_time;
        }
        if ask.group >= UNLABELLED {
            let volume = ask.filament * self.filament_area;
            self.volume += volume;
            let step = (volume / time * 4.0) as usize;
            if step >= self.flow.len() {
                self.flow.resize(step + 1, 0.0);
            }
            self.flow[step] += time;
        }
        self.moves += 1;
    }

    /// Count time in which nothing moves.
    pub fn pause(&mut self, group: usize, seconds: f64) {
        self.make_room(group);
        self.groups[group].time += seconds;
    }

    /// Groups are made while the file is read.
    pub(crate) fn make_room(&mut self, group: usize) {
        if group >= self.groups.len() {
            self.groups.resize(group + 1, Tally::default());
        }
    }

    /// Count a move that speeds up, cruises and brakes at one acceleration. Speeds are given squared. Returns how
    /// long it takes.
    pub fn add_trapezoid(
        &mut self,
        ask: &Ask,
        accel: f64,
        start2: f64,
        cruise2: f64,
        end2: f64,
    ) -> f64 {
        let (up_dist, up_time) = ramp(start2, cruise2, accel);
        let (down_dist, down_time) = ramp(end2, cruise2, accel);
        let cruise = cruise2.sqrt();
        let cruise_time = (ask.dist - up_dist - down_dist) / cruise;
        let time = up_time + cruise_time + down_time;
        self.add(ask, time, cruise, cruise_time);
        time
    }

    pub fn time(&self) -> f64 {
        self.groups.iter().map(|g| g.time).sum()
    }

    /// In mm³/s, over the time spent printing.
    pub fn average_flow(&self) -> f64 {
        let time: f64 = self.flow.iter().sum();
        self.volume / time.max(f64::MIN_POSITIVE)
    }

    /// Flow in mm³/s that only 1% of printing time exceeds.
    pub fn peak_flow(&self) -> f64 {
        let mut above = 0.01 * self.flow.iter().sum::<f64>();
        let top = self.flow.iter().rposition(|t| {
            above -= t;
            above < 0.0
        });
        top.map_or(0.0, |i| (i + 1) as f64 * 0.25)
    }
}

/// Distance and time needed to change between two speeds, given squared.
pub fn ramp(slow2: f64, fast2: f64, accel: f64) -> (f64, f64) {
    let dist = (fast2 - slow2) * (0.5 / accel);
    (dist, dist / ((slow2.sqrt() + fast2.sqrt()) * 0.5))
}
