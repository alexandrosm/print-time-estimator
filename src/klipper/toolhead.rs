//! Plans moves the way Klipper does.
//!
//! Follows klippy/toolhead.py and klippy/kinematics/ from Klipper and Kalico, copyright (C) 2016-2025 Kevin
//! O'Connor and others, GNU GPLv3. Like them, it works in speed squared, which changes linearly with distance
//! under constant acceleration. Variables holding a squared speed end in `2`.

use super::{Kinematics, Limits};
use crate::gcode;
use crate::plan::{Ask, Plan};

/// Seconds of queued motion that trigger a planning pass.
const LOOKAHEAD: f64 = 0.150;
/// The same for the first pass after standing still.
const LOOKAHEAD_FROM_REST: f64 = 1.0;

struct Move {
    ask: Ask,
    dist: f64,
    /// Travel along each axis per mm of move.
    rate: [f64; 4],
    /// Moves of the extruder alone always start and end at rest.
    extruder_only: bool,
    max_cruise2: f64,
    min_time: f64,
    accel: f64,
    /// The same with `minimum_cruise_ratio` holding some back.
    smooth_accel: f64,
    junction_deviation: f64,
    max_start2: f64,
    max_smooth_start2: f64,
}

impl Move {
    fn limit(&mut self, speed: f64, accel: f64) {
        if speed * speed < self.max_cruise2 {
            self.max_cruise2 = speed * speed;
            self.min_time = self.dist / speed;
        }
        self.accel = self.accel.min(accel);
    }

    /// How much the squared speed can change over the move.
    fn gain2(&self) -> f64 {
        2.0 * self.dist * self.accel
    }

    fn smooth_gain2(&self) -> f64 {
        2.0 * self.dist * self.smooth_accel
    }

    /// Set how fast the corner before this move can be taken.
    fn join(&mut self, prev: &Move, limits: &Limits) {
        if self.extruder_only || prev.extruder_only {
            return;
        }
        let mut start2 = self
            .max_cruise2
            .min(prev.max_cruise2)
            .min(prev.max_start2 + prev.gain2());
        let extruder_jump = self.rate[3] - prev.rate[3];
        if extruder_jump != 0.0 {
            start2 = start2.min((limits.extruder_corner / extruder_jump.abs()).powi(2));
        }
        if let Some([change, least]) = limits.z_corner {
            let jump = (self.rate[2] - prev.rate[2]).abs();
            let furthest = |m: &Move| m.rate[2].abs() * m.dist;
            if furthest(self).max(furthest(prev)) > least && jump > 1e-12 {
                start2 = start2.min((change / jump).powi(2));
            }
        }
        let cos = -(self.rate[0] * prev.rate[0]
            + self.rate[1] * prev.rate[1]
            + self.rate[2] * prev.rate[2]);
        let sin_half = (0.5 * (1.0 - cos)).max(0.0).sqrt();
        let cos_half = (0.5 * (1.0 + cos)).max(0.0).sqrt();
        if sin_half < 1.0 && cos_half > 0.0 {
            // "Junction deviation", with the approximated circle reaching no further than the middle of a move.
            let radius = sin_half / (1.0 - sin_half);
            let quarter_tan = 0.25 * sin_half / cos_half;
            for m in [&*self, prev] {
                start2 = start2
                    .min(radius * m.junction_deviation * m.accel)
                    .min(quarter_tan * m.gain2());
            }
        }
        self.max_start2 = start2;
        self.max_smooth_start2 = start2.min(prev.max_smooth_start2 + prev.smooth_gain2());
    }
}

/// How close to the centre a move gets.
fn nearest(from: &[f64; 4], to: &[f64; 4]) -> f64 {
    let (x, y) = (to[0] - from[0], to[1] - from[1]);
    let length = (x * x + y * y).sqrt();
    let along = -(x * from[0] + y * from[1]);
    if along <= 0.0 {
        (from[0] * from[0] + from[1] * from[1]).sqrt()
    } else if along >= length * length {
        (to[0] * to[0] + to[1] * to[1]).sqrt()
    } else {
        (y * from[0] - x * from[1]).abs() / length
    }
}

pub struct Toolhead {
    kinematics: Kinematics,
    limits: Limits,
    position: [f64; 4],
    queue: Vec<Move>,
    /// Requested motion left to queue before the next planning pass.
    until_pass: f64,
    /// Start, cruise and end speed of each queued move. The cruise is unknown for moves that can't gain speed.
    speeds: Vec<(f64, Option<f64>, f64)>,
}

impl Toolhead {
    pub fn new(kinematics: Kinematics, limits: Limits) -> Self {
        Self {
            kinematics,
            limits,
            position: [0.0; 4],
            queue: Vec::new(),
            until_pass: LOOKAHEAD_FROM_REST,
            speeds: Vec::new(),
        }
    }

    fn limit_axes(&self, m: &mut Move, d: &[f64; 4], from: &[f64; 4], to: &[f64; 4]) {
        let l = &self.limits;
        let [ax, ay, az] = l.axis_accel;
        let [vx, vy, vz] = l.axis_velocity;
        let z = if d[2] != 0.0 {
            m.dist / d[2].abs()
        } else {
            f64::INFINITY
        };
        match self.kinematics {
            Kinematics::Free => {}
            Kinematics::Plain => m.limit(vz * z, az * z),
            Kinematics::K2 if d[0] == 0.0 && d[1] == 0.0 => {
                let short = m.dist < 0.5;
                m.limit(vz * z, if short { az.min(200.0) } else { az * z });
            }
            Kinematics::K2 => {
                let z = match m.dist {
                    short if short < 2.0 => (z * (0.25 + 0.125 * short * short)).max(1.0),
                    _ => z,
                };
                m.limit(vz * z, az * z);
            }
            Kinematics::RotaryDelta => {
                if d[2] != 0.0 {
                    m.limit(vz, f64::INFINITY);
                }
            }
            Kinematics::Polar => {
                m.limit(vz * z, az * z);
                let turning = m.max_cruise2.sqrt() / nearest(from, to);
                if turning > l.turning && turning.is_finite() && (d[0] != 0.0 || d[1] != 0.0) {
                    let r = l.turning / turning;
                    m.limit(l.config_velocity * r, l.config_accel * r);
                }
            }
            Kinematics::Delta { slow, very_slow } | Kinematics::Deltesian { slow, very_slow } => {
                m.limit(vz * z, az * z);
                let by_x = matches!(self.kinematics, Kinematics::Deltesian { .. });
                let edge = |at: &[f64; 4]| match by_x {
                    true if d[0] == 0.0 => 0.0,
                    true => at[0] * at[0],
                    false => at[0] * at[0] + at[1] * at[1],
                };
                let edge = edge(to).max(edge(from));
                if edge > slow {
                    let r = if edge > very_slow { 0.25 } else { 0.5 };
                    m.limit(l.config_velocity * r, l.config_accel * r);
                }
            }
            Kinematics::PerAxis => {
                let [x, y, z, _] = m.rate.map(|r| r.abs().max(f64::EPSILON));
                let mut a = (ax / x).min(ay / y);
                if l.scale_xy {
                    a *= l.accel / ax.hypot(ay);
                }
                let mut v = (vx / x).min(vy / y);
                if d[2] != 0.0 {
                    (v, a) = (v.min(vz / z), a.min(az / z));
                }
                m.limit(v, a);
            }
            Kinematics::PerMotor => {
                let (v, a) = l.per_motor(d, m.dist);
                m.limit(v.min(vz * z), a.min(az * z));
            }
        }
    }

    /// Klipper's look-ahead: walk back from a full stop after the last queued move, then settle cruise speeds
    /// going forward. A lazy pass keeps the moves whose speeds could still change.
    fn pass(&mut self, lazy: bool, plan: &mut Plan) {
        self.until_pass = LOOKAHEAD;
        let mut settled = self.queue.len();
        let mut searching = lazy;
        let (mut next2, mut next_smooth2, mut peak2) = (0.0, 0.0, 0.0);
        let mut waiting = 0;
        self.speeds.clear();
        self.speeds.resize(settled, (0.0, None, 0.0));
        for (i, m) in self.queue.iter().enumerate().rev() {
            let reach2 = next2 + m.gain2();
            let start2 = m.max_start2.min(reach2);
            let smooth_reach2 = next_smooth2 + m.smooth_gain2();
            let smooth2 = m.max_smooth_start2.min(smooth_reach2);
            let mut cruise2 = None;
            waiting += 1;
            if smooth2 < smooth_reach2 {
                // This move can gain speed.
                if waiting > 1 || smooth2 + m.smooth_gain2() > next_smooth2 {
                    if searching && peak2 != 0.0 {
                        settled = i + waiting;
                        searching = false;
                    }
                    peak2 = (smooth2 + smooth_reach2) * 0.5;
                }
                cruise2 = Some(((start2 + reach2) * 0.5).min(m.max_cruise2).min(peak2));
                waiting = 0;
            }
            self.speeds[i] = (start2, cruise2, next2);
            (next2, next_smooth2) = (start2, smooth2);
        }
        if searching {
            return;
        }
        let mut prev2: f64 = 0.0;
        for (m, &(start2, cruise2, end2)) in self.queue.drain(..settled).zip(&self.speeds) {
            let cruise2 = cruise2.unwrap_or(prev2.min(start2));
            plan.add_trapezoid(
                &m.ask,
                m.accel,
                start2.min(cruise2),
                cruise2,
                end2.min(cruise2),
            );
            prev2 = cruise2;
        }
    }
}

impl crate::Planner for Toolhead {
    type Limits = Limits;

    fn set_limits(&mut self, limits: &Limits) {
        self.limits = *limits;
    }

    fn go(&mut self, to: &gcode::Move, plan: &mut Plan) {
        let from = self.position;
        let mut d: [f64; 4] = std::array::from_fn(|i| to.to[i] - from[i]);
        let mut dist = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        let mut end = to.to;
        let extruder_only = dist < 1e-9;
        if extruder_only {
            end[..3].copy_from_slice(&from[..3]);
            d[..3].fill(0.0);
            dist = d[3].abs();
            if dist == 0.0 {
                return;
            }
        }
        self.position = end;
        let l = &self.limits;
        let ask = plan.ask(&d, dist, to.speed);
        let (velocity, accel) = match extruder_only {
            true => (ask.speed, 99999999.9),
            false => (ask.speed.min(l.velocity), l.accel),
        };
        // Dividing by `dist` could give another last digit than Klipper gets. With a square_corner_velocity of 0
        // that decides between stopping at a corner and not slowing down at all.
        let per_mm = 1.0 / dist;
        let mut m = Move {
            ask,
            dist,
            rate: d.map(|d| d * per_mm),
            extruder_only,
            max_cruise2: velocity * velocity,
            min_time: dist / velocity,
            accel,
            smooth_accel: 0.0,
            junction_deviation: l.junction_deviation(),
            max_start2: 0.0,
            max_smooth_start2: 0.0,
        };
        if !extruder_only {
            self.limit_axes(&mut m, &d, &from, &end);
        }
        if (d[3] != 0.0 && d[0] == 0.0 && d[1] == 0.0) || d[3] < 0.0 {
            let ratio = 1.0 / m.rate[3].abs();
            m.limit(
                self.limits.extruder_velocity * ratio,
                self.limits.extruder_accel * ratio,
            );
        }
        m.smooth_accel = m.accel.min(self.limits.smooth_accel());
        if let Some(prev) = self.queue.last() {
            m.join(prev, &self.limits);
            self.until_pass -= m.min_time;
        }
        self.queue.push(m);
        if self.queue.len() > 1 && self.until_pass <= 0.0 {
            self.pass(true, plan);
        }
    }

    fn stop(&mut self, plan: &mut Plan) {
        self.pass(false, plan);
        self.until_pass = LOOKAHEAD_FROM_REST;
    }
}
