//! Prices each limit by planning the whole file again with that limit raised.

use std::fmt::Write;
use std::thread;

use serde_json::json;

use crate::gcode::{Op, Source};
use crate::plan::{Plan, Tally, PAUSES, RETRACTION};
use crate::{Firmware, Planner, Raise};

/// Savings below this many seconds aren't worth a line.
const NOTHING: f64 = 0.1;

pub struct Saving {
    pub limit: &'static str,
    /// Where to change it.
    pub setting: &'static str,
    pub seconds: f64,
}

pub struct Report {
    pub now: Plan,
    /// Largest first.
    pub savings: Vec<Saving>,
    /// Everything at once. Less than the sum, because limits hide behind each other.
    pub together: f64,
    percent: f64,
    printer: String,
    /// Names of the groups in `now`.
    groups: Vec<String>,
    untimed: Vec<(String, usize)>,
    warnings: Vec<String>,
}

/// One pass through the file with some limits raised.
struct Run<'a, F: Firmware> {
    raises: &'a [Raise<F::Limits>],
    factor: f64,
    planner: F::Planner,
    plan: Plan,
}

impl<'a, F: Firmware> Run<'a, F> {
    fn new(firmware: &F, raises: &'a [Raise<F::Limits>], factor: f64) -> Self {
        let mut plan = Plan::new(firmware.filament_diameter());
        for kind in raises.iter().flat_map(|r| r.speeds) {
            plan.speeds[*kind as usize] = factor;
        }
        let mut run = Self {
            raises,
            factor,
            planner: firmware.planner(),
            plan,
        };
        run.set_limits(&firmware.limits());
        run
    }

    fn set_limits(&mut self, limits: &F::Limits) {
        let mut limits = limits.clone();
        for raise in self.raises {
            (raise.raise)(&mut limits, self.factor);
        }
        self.planner.set_limits(&limits);
    }

    fn follow(&mut self, ops: &[Op], limits: &[F::Limits]) {
        for op in ops {
            match op {
                Op::Move(to) => self.planner.go(to, &mut self.plan),
                Op::Feature(group) => {
                    self.plan.feature = *group;
                    if *group >= self.plan.groups.len() {
                        self.plan.groups.resize(group + 1, Tally::default());
                    }
                }
                Op::Limits(i) => self.set_limits(&limits[*i]),
                Op::Stop => self.planner.stop(&mut self.plan),
                Op::Pause(seconds) => {
                    self.planner.stop(&mut self.plan);
                    self.plan.pause(*seconds);
                }
            }
        }
    }
}

impl Report {
    pub fn new<F: Firmware>(firmware: &F, gcode: &str, percent: f64) -> Result<Self, String> {
        let factor = 1.0 + percent / 100.0;
        let raises = firmware.raises();
        let mut runs: Vec<Run<F>> = [&[], &raises[..]]
            .into_iter()
            .chain(raises.chunks(1))
            .map(|raises| Run::new(firmware, raises, factor))
            .collect();
        let mut source = Source::new(gcode, firmware)?;
        loop {
            let (ops, limits) = source.read()?;
            if ops.is_empty() {
                break;
            }
            thread::scope(|s| {
                for run in &mut runs {
                    s.spawn(|| run.follow(ops, limits));
                }
            });
        }
        let mut plans = runs.into_iter().map(|mut run| {
            run.planner.stop(&mut run.plan);
            run.plan
        });
        let (now, together) = (
            plans.next().expect("planned"),
            plans.next().expect("planned"),
        );
        let total = now.time();
        let mut savings: Vec<Saving> = raises
            .iter()
            .zip(plans)
            .map(|(raise, plan)| Saving {
                limit: raise.name,
                setting: raise.setting,
                seconds: total - plan.time(),
            })
            .collect();
        savings.sort_by(|a, b| b.seconds.total_cmp(&a.seconds));
        if now.unreachable > 0 {
            source.reader.warn(&format!(
                "Moves to places this printer can't reach were left out: {}.",
                now.unreachable
            ));
        }
        Ok(Self {
            now,
            savings,
            together: total - together.time(),
            percent,
            printer: firmware.name(),
            groups: source.reader.groups,
            untimed: source.reader.untimed,
            warnings: source.reader.warnings,
        })
    }

    pub fn text(&self, name: &str) -> String {
        let total = self.now.time();
        let mut out = format!(
            "{name}\n{} of planned motion on a {}\n\n",
            clock(total),
            self.printer
        );
        let (worth, nothing): (Vec<_>, Vec<_>) =
            self.savings.iter().partition(|s| s.seconds >= NOTHING);

        let _ = writeln!(out, "Raising one limit by {}% would save:", self.percent);
        let mut row = |name: &str, seconds: f64, note: &str| {
            let share = 100.0 * seconds / total;
            let line = format!("  {name:<22}{:>8}{share:>7.1}%   {note}", clock(seconds));
            let _ = writeln!(out, "{}", line.trim_end());
        };
        for s in &worth {
            row(s.limit, s.seconds, s.setting);
        }
        row("All of them together", self.together, "");
        if !nothing.is_empty() {
            let names: Vec<_> = nothing.iter().map(|s| s.limit.to_lowercase()).collect();
            let names = names.join(", ").replace("z moves", "Z moves");
            let _ = writeln!(out, "  Nothing to gain from {names}.");
        }
        let flow = self.now.peak_flow();
        let faster = flow * (1.0 + self.percent / 100.0);
        let _ = writeln!(
            out,
            "\nPrinting peaks at {flow:.0} mm³/s. Raising print speed would take that to {faster:.0}.\n"
        );

        let _ = writeln!(
            out,
            "{:<24}{:>8}{:>8}{:>11}{:>10}{:>14}",
            "Where the time goes", "time", "share", "set mm/s", "average", "at set speed"
        );
        let mut groups: Vec<_> = self.groups().enumerate().collect();
        groups.sort_by(|a, b| b.1 .0.time.total_cmp(&a.1 .0.time));
        for (i, (g, name)) in groups.into_iter().filter(|(_, (g, _))| g.time > 0.0) {
            let _ = write!(
                out,
                "  {name:<22}{:>8}{:>7.1}%",
                clock(g.time),
                100.0 * g.time / total
            );
            if i != RETRACTION && i != PAUSES {
                let reached = 100.0 * g.at_speed / g.time;
                let _ = write!(
                    out,
                    "{:>11.0}{:>10.0}{reached:>13.0}%",
                    g.dist / g.ideal,
                    g.dist / g.time
                );
            }
            out.push('\n');
        }

        if !self.untimed.is_empty() {
            let names = self.untimed.iter().map(|(name, n)| match n {
                1 => name.clone(),
                _ => format!("{name} ×{n}"),
            });
            let names: Vec<_> = names.collect();
            let _ = writeln!(out, "\nNot counted: {}", names.join(", "));
        }
        for warning in &self.warnings {
            let _ = writeln!(out, "Warning: {warning}");
        }
        out
    }

    pub fn json(&self, name: &str) -> serde_json::Value {
        let groups = self.groups().filter(|(g, _)| g.time > 0.0);
        json!({
            "file": name,
            "printer": self.printer,
            "seconds": self.now.time(),
            "moves": self.now.moves,
            "average_flow_mm3_s": self.now.average_flow(),
            "peak_flow_mm3_s": self.now.peak_flow(),
            "raise_percent": self.percent,
            "savings": self.savings.iter().map(|s| json!({
                "limit": s.limit, "setting": s.setting, "seconds": s.seconds,
            })).collect::<Vec<_>>(),
            "together_seconds": self.together,
            "time": groups.map(|(g, name)| json!({
                "name": name, "seconds": g.time, "distance_mm": g.dist,
                "at_set_speed_seconds": g.at_speed, "seconds_at_set_speeds": g.ideal,
            })).collect::<Vec<_>>(),
            "not_counted": self.untimed.iter().map(|(n, c)| json!({"command": n, "count": c})).collect::<Vec<_>>(),
            "warnings": self.warnings,
        })
    }

    fn groups(&self) -> impl Iterator<Item = (&Tally, &String)> {
        self.now.groups.iter().zip(&self.groups)
    }
}

fn clock(seconds: f64) -> String {
    let whole = seconds.round() as u64;
    match whole {
        0..=59 => format!("{seconds:.1}s"),
        60..=3599 => format!("{}m {:02}s", whole / 60, whole % 60),
        _ => format!("{}h {:02}m", whole / 3600, whole % 3600 / 60),
    }
}
