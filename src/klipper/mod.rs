//! Klipper and Kalico.
//!
//! Commands follow klippy/extras/{gcode_move,gcode_arcs,firmware_retraction}.py from Klipper, copyright (C)
//! 2016-2025 Kevin O'Connor and others, GNU GPLv3.

mod settings;
mod toolhead;

use std::collections::{HashMap, HashSet};
use std::f64::consts::{PI, SQRT_2};
use std::path::Path;

use crate::gcode::{above_zero, Arc, Command, Params, Reader, Retraction, State, E, X, Y, Z};
use crate::plan::Kind;
use crate::{Firmware, Raise};

pub use settings::Settings;
pub use toolhead::Toolhead;

/// Commands that take no time of their own.
const QUIET: [&str; 19] = [
    "BED_MESH_PROFILE",
    "EXCLUDE_OBJECT",
    "EXCLUDE_OBJECT_DEFINE",
    "EXCLUDE_OBJECT_END",
    "EXCLUDE_OBJECT_START",
    "RESPOND",
    "SET_DISPLAY_TEXT",
    "SET_E_ROTATION_DISTANCE",
    "SET_FAN_SPEED",
    "SET_GCODE_VARIABLE",
    "SET_HEATER_TEMPERATURE",
    "SET_IDLE_TIMEOUT",
    "SET_LED",
    "SET_PIN",
    "SET_PRINT_STATS_INFO",
    "SET_TEMPERATURE_FAN_TARGET",
    "SET_TMC_CURRENT",
    "SET_TMC_FIELD",
    "TURN_OFF_HEATERS",
];

#[derive(Clone, Copy, PartialEq)]
pub struct Limits {
    pub velocity: f64,
    pub accel: f64,
    /// `max_velocity` and `max_accel` in the config, whatever the G-code has set since.
    pub config_velocity: f64,
    pub config_accel: f64,
    pub corner: f64,
    pub cruise_ratio: f64,
    /// Used instead of `cruise_ratio` by firmware from before August 2025.
    pub accel_to_decel: Option<f64>,
    pub axis_velocity: [f64; 3],
    pub axis_accel: [f64; 3],
    pub scale_xy: bool,
    pub extruder_velocity: f64,
    pub extruder_accel: f64,
    pub extruder_corner: f64,
    /// How fast Z may change at a corner on Snapmaker's printers, if at least one of the moves takes it further than
    /// the second number. `None` if that is off.
    pub z_corner: Option<[f64; 2]>,
    /// Whether the config leaves the speed and acceleration of Z and of the extruder alone out, so that they
    /// follow `max_velocity` and `max_accel`.
    pub z_follows: [bool; 2],
    pub extruder_follows: [bool; 2],
}

impl Limits {
    /// "Junction deviation" that takes a square corner at `corner`.
    pub fn junction_deviation(&self) -> f64 {
        self.corner * self.corner * (SQRT_2 - 1.0) / self.accel
    }

    /// Acceleration for short bursts of speed, with `minimum_cruise_ratio` holding some back.
    pub fn smooth_accel(&self) -> f64 {
        self.accel_to_decel
            .unwrap_or(self.accel * (1.0 - self.cruise_ratio))
            .min(self.accel)
    }

    /// Speed and acceleration that limited_corexy allows, leaving out Z.
    pub fn per_motor(&self, d: &[f64; 4], dist: f64) -> (f64, f64) {
        let busiest = (d[0] + d[1]).abs().max((d[0] - d[1]).abs());
        if busiest <= 2.0 * f64::EPSILON {
            return (self.velocity, self.accel);
        }
        let [ax, ay, _] = self.axis_accel;
        let (x, y) = (d[0] / ax, d[1] / ay);
        let load = (x + y).abs().max((x - y).abs());
        let accel = if self.scale_xy {
            self.accel * (dist / (load * ax.max(ay)))
        } else {
            dist / load
        };
        (self.velocity * dist / busiest, accel)
    }
}

#[derive(Clone, Copy)]
pub enum Kinematics {
    /// Cartesian and core machines, where only Z has limits of its own.
    Plain,
    /// Kalico's limited_cartesian and limited_corexz.
    PerAxis,
    /// Kalico's limited_corexy.
    PerMotor,
    /// Slows down past two distances from the centre (squared), where the towers must move much faster than
    /// the nozzle.
    Delta { slow: f64, very_slow: f64 },
}

#[derive(Clone)]
pub struct Klipper {
    /// The config's name for the kinematics.
    pub kind: String,
    kinematics: Kinematics,
    config: Limits,
    pub limits: Limits,
    filament_diameter: f64,
    /// What `z_corner` is once it is on.
    z_corner: [f64; 2],
    /// Pressure advance and its smoothing time. Changing the smoothing makes the firmware stop.
    pressure_advance: (f64, f64),
    /// Length of the lines that G2 and G3 arcs are cut into. `None` without `[gcode_arcs]`.
    arc_segment: Option<f64>,
    retraction: Option<Retraction>,
    /// Names of the `[gcode_macro]` sections, in capitals.
    macros: HashSet<String>,
    warnings: Vec<String>,
    /// What M82 and M83 said. After G91, E is relative either way.
    absolute_e: bool,
    /// SET_GCODE_OFFSET
    offset: [f64; 4],
    saved: HashMap<String, Saved>,
}

/// What SAVE_GCODE_STATE saves.
#[derive(Clone)]
struct Saved {
    state: State,
    absolute_e: bool,
    offset: [f64; 4],
}

/// A printer.cfg, or what Moonraker answers when asked for the config.
pub fn recognise(text: &str) -> bool {
    // Terminal logs can start their lines with a time in brackets, but don't end them there.
    let is_section = |line: &str| {
        let line = line.split(['#', ';']).next().unwrap_or_default().trim();
        line.starts_with('[') && line.ends_with(']')
    };
    text.trim_start().starts_with('{') || text.lines().any(is_section)
}

impl Klipper {
    pub fn read(path: &Path) -> Result<Self, String> {
        Self::from_settings(&Settings::read(path)?)
    }

    pub fn from_settings(s: &Settings) -> Result<Self, String> {
        let kind = s
            .get("printer", "kinematics")
            .ok_or("no kinematics in [printer]; is this a printer.cfg?")?;
        let velocity = s.required("printer", "max_velocity")?;
        let accel = s.required("printer", "max_accel")?;
        let printer = |key: &str, default: f64| s.number("printer", key, default);

        let kinematics = match kind {
            "cartesian" | "corexy" | "corexz" | "hybrid_corexy" | "hybrid_corexz"
            | "generic_cartesian" => Kinematics::Plain,
            "limited_cartesian" | "limited_corexz" => Kinematics::PerAxis,
            "limited_corexy" => Kinematics::PerMotor,
            "delta" => {
                let radius = s.required("printer", "delta_radius")?;
                let first = s.required("stepper_a", "arm_length")?;
                let arm = first
                    .min(s.number("stepper_b", "arm_length", first)?)
                    .min(s.number("stepper_c", "arm_length", first)?);
                let motor = |key: &str, default: f64| s.number("stepper_a", key, default);
                let steps = motor("full_steps_per_rotation", 200.0)? * motor("microsteps", 16.0)?;
                let half_step = motor("rotation_distance", 0.0)? / steps * 0.5;
                // Distance from the centre where a tower moves `ratio` times as fast as the nozzle.
                let edge = |ratio: f64| {
                    let reach = arm * arm / (ratio * ratio + 1.0) - half_step * half_step;
                    (ratio * reach.sqrt() + half_step - radius).powi(2)
                };
                Kinematics::Delta {
                    slow: edge(3.0),
                    very_slow: edge(6.0),
                }
            }
            other => return Err(format!("{other} printers aren't supported")),
        };
        let axis_default = if kind == "limited_cartesian" {
            SQRT_2 * velocity
        } else {
            velocity
        };
        let filament_diameter = s.required("extruder", "filament_diameter")?;
        // Klipper derives missing extruder-only limits from the widest line it expects to print.
        let widest = 4.0 * s.required("extruder", "nozzle_diameter")?.powi(2);
        let ratio = widest / (PI * (filament_diameter * 0.5).powi(2));
        let missing =
            |section: &str, keys: [&str; 2]| keys.map(|key| s.get(section, key).is_none());
        let axis_velocity = [
            printer("max_x_velocity", axis_default)?,
            printer("max_y_velocity", axis_default)?,
            printer("max_z_velocity", axis_default)?,
        ];
        let z_corner = [
            printer("z_junction_dv", f64::INFINITY)?,
            printer("z_junction_min_dz", 0.1)?,
        ];
        let limits = Limits {
            velocity,
            accel,
            config_velocity: velocity,
            config_accel: accel,
            corner: printer("square_corner_velocity", 5.0)?,
            cruise_ratio: printer("minimum_cruise_ratio", 0.5)?,
            accel_to_decel: s.optional("printer", "max_accel_to_decel")?,
            axis_velocity,
            axis_accel: [
                printer("max_x_accel", accel)?,
                printer("max_y_accel", accel)?,
                printer("max_z_accel", accel)?,
            ],
            scale_xy: s.flag("printer", "scale_xy_accel"),
            extruder_velocity: s.number(
                "extruder",
                "max_extrude_only_velocity",
                velocity * ratio,
            )?,
            extruder_accel: s.number("extruder", "max_extrude_only_accel", accel * ratio)?,
            extruder_corner: s.number("extruder", "instantaneous_corner_velocity", 1.0)?,
            z_corner: s
                .flag("printer", "z_junction_dv_enable")
                .then_some(z_corner),
            z_follows: missing("printer", ["max_z_velocity", "max_z_accel"]),
            extruder_follows: missing(
                "extruder",
                ["max_extrude_only_velocity", "max_extrude_only_accel"],
            ),
        };

        let retraction = |key: &str, default: f64| s.number("firmware_retraction", key, default);
        let mut warnings: Vec<String> = s
            .missing
            .iter()
            .map(|f| format!("{f} is included by the config but wasn't found, so limits set there are missing"))
            .collect();
        if s.has("motor_control") {
            warnings.push("Creality's K2 decides its speeds in a part of its firmware that isn't public. This assumes that it does so as Klipper does.".into());
        }
        Ok(Self {
            kind: kind.to_string(),
            kinematics,
            config: limits,
            limits,
            filament_diameter,
            z_corner,
            pressure_advance: (
                s.number("extruder", "pressure_advance", 0.0)?,
                s.number("extruder", "pressure_advance_smooth_time", 0.040)?,
            ),
            arc_segment: match s.has("gcode_arcs") {
                true => Some(s.number("gcode_arcs", "resolution", 1.0)?),
                false => None,
            },
            retraction: match s.has("firmware_retraction") {
                true => Some(Retraction {
                    length: retraction("retract_length", 0.0)?,
                    speed: retraction("retract_speed", 20.0)?,
                    extra: retraction("unretract_extra_length", 0.0)?,
                    return_speed: retraction("unretract_speed", 10.0)?,
                    hop: retraction("z_hop_height", 0.0)?,
                    hop_speed: [0.8 * axis_velocity[Z]; 2],
                    stops: false,
                }),
                false => None,
            },
            macros: s
                .sections()
                .filter_map(|k| k.strip_prefix("gcode_macro "))
                .map(|m| m.trim().to_ascii_uppercase())
                .collect(),
            warnings,
            absolute_e: true,
            offset: [0.0; 4],
            saved: HashMap::new(),
        })
    }

    fn set_e_mode(&self, r: &mut Reader) {
        r.state.relative_e = r.state.relative || !self.absolute_e;
    }

    fn named(&mut self, name: &str, p: &Params, r: &mut Reader) -> Result<(), String> {
        match name {
            "SET_VELOCITY_LIMIT" => {
                let l = &mut self.limits;
                set(p, "VELOCITY", &mut l.velocity)?;
                set(p, "ACCEL", &mut l.accel)?;
                l.corner = p.number("SQUARE_CORNER_VELOCITY")?.unwrap_or(l.corner);
                if let Some(ratio) = p.number("MINIMUM_CRUISE_RATIO")? {
                    (l.cruise_ratio, l.accel_to_decel) = (ratio, None);
                }
                // Kalico takes axis limits here too, but its per-axis printers don't use them.
                if !matches!(self.kinematics, Kinematics::PerAxis) {
                    set(p, "Z_VELOCITY", &mut l.axis_velocity[Z])?;
                    set(p, "Z_ACCEL", &mut l.axis_accel[Z])?;
                }
                if matches!(self.kinematics, Kinematics::PerMotor) {
                    set(p, "X_ACCEL", &mut l.axis_accel[X])?;
                    set(p, "Y_ACCEL", &mut l.axis_accel[Y])?;
                }
                if let Some(a) = p.number("ACCEL_TO_DECEL")? {
                    if self.config.accel_to_decel.is_some() {
                        l.accel_to_decel = Some(a);
                    } else {
                        r.warn("Ignored ACCEL_TO_DECEL in the file, as firmware does since August 2025.");
                    }
                }
                r.limits_changed();
            }
            "RESET_VELOCITY_LIMIT" => {
                self.limits = self.config;
                r.limits_changed();
            }
            "SET_KINEMATICS_LIMIT"
                if matches!(self.kinematics, Kinematics::PerAxis | Kinematics::PerMotor) =>
            {
                let l = &mut self.limits;
                for (i, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
                    set(p, &format!("{axis}_VELOCITY"), &mut l.axis_velocity[i])?;
                    set(p, &format!("{axis}_ACCEL"), &mut l.axis_accel[i])?;
                }
                l.scale_xy = p.number("SCALE")?.map_or(l.scale_xy, |v| v != 0.0);
                r.limits_changed();
            }
            "SET_PRESSURE_ADVANCE" => {
                let (advance, smooth) = self.pressure_advance;
                let new = (
                    p.number("ADVANCE")?.unwrap_or(advance),
                    p.number("SMOOTH_TIME")?.unwrap_or(smooth),
                );
                let window =
                    |(advance, smooth): (f64, f64)| if advance == 0.0 { 0.0 } else { smooth };
                // Firmware old enough to use max_accel_to_decel stops for every change.
                let old = self.config.accel_to_decel.is_some();
                if old || window(new) != window(self.pressure_advance) {
                    r.stop();
                }
                self.pressure_advance = new;
            }
            "SET_Z_JUNCTION_DV" => {
                let [change, least] = self.z_corner;
                self.z_corner = [
                    p.number("DV")?.unwrap_or(change),
                    p.number("MIN_DZ")?.unwrap_or(least),
                ];
                let was_on = self.limits.z_corner.is_some();
                let on = p.number("ENABLE")?.map_or(was_on, |v| v != 0.0);
                self.limits.z_corner = on.then_some(self.z_corner);
                r.limits_changed();
            }
            "SET_INPUT_SHAPER" => r.stop(),
            "SET_RETRACTION" => {
                if let Some(retraction) = &mut self.retraction {
                    let number = |name: &str, old: f64| p.number(name).map(|v| v.unwrap_or(old));
                    retraction.length = number("RETRACT_LENGTH", retraction.length)?;
                    set(p, "RETRACT_SPEED", &mut retraction.speed)?;
                    retraction.extra = number("UNRETRACT_EXTRA_LENGTH", retraction.extra)?;
                    set(p, "UNRETRACT_SPEED", &mut retraction.return_speed)?;
                    retraction.hop = number("Z_HOP_HEIGHT", retraction.hop)?;
                }
            }
            "SET_GCODE_OFFSET" => {
                let mut shift = [0.0; 4];
                for (axis, letter) in ["X", "Y", "Z", "E"].into_iter().enumerate() {
                    let old = self.offset[axis];
                    let adjusted = p.number(&format!("{letter}_ADJUST"))?.map(|v| v + old);
                    if let Some(offset) = p.number(letter)?.or(adjusted) {
                        shift[axis] = offset - old;
                        self.offset[axis] = offset;
                    }
                }
                for (origin, shift) in r.state.origin.iter_mut().zip(shift) {
                    *origin += shift;
                }
                r.state.e -= shift[E] / r.state.flow_factor;
                if p.number("MOVE")?.unwrap_or(0.0) != 0.0 {
                    for (at, shift) in r.state.at.iter_mut().zip(shift) {
                        *at += shift;
                    }
                    r.state.e += shift[E] / r.state.flow_factor;
                    let speed = move_speed(p, r)?;
                    r.go(speed);
                }
            }
            "SAVE_GCODE_STATE" => {
                let saved = Saved {
                    state: r.state.clone(),
                    absolute_e: self.absolute_e,
                    offset: self.offset,
                };
                let name = p.text("NAME").unwrap_or("default");
                self.saved.insert(name.to_string(), saved);
            }
            "RESTORE_GCODE_STATE" => {
                let name = p.text("NAME").unwrap_or("default");
                let saved = self
                    .saved
                    .get(name)
                    .ok_or_else(|| format!("no saved state {name}"))?;
                r.state = State {
                    at: r.state.at,
                    ..saved.state.clone()
                };
                (self.absolute_e, self.offset) = (saved.absolute_e, saved.offset);
                if p.number("MOVE")?.unwrap_or(0.0) != 0.0 {
                    r.state.at[..3].copy_from_slice(&saved.state.at[..3]);
                    let speed = move_speed(p, r)?;
                    r.go(speed);
                }
            }
            _ if QUIET.contains(&name) => {}
            _ => r.untimed(name),
        }
        Ok(())
    }
}

/// Set `target` if the parameter is there. Klipper stops the print if it isn't above zero.
pub fn set(p: &Params, name: &str, target: &mut f64) -> Result<(), String> {
    if let Some(value) = p.number(name)? {
        *target = above_zero(name, value)?;
    }
    Ok(())
}

fn move_speed(p: &Params, r: &Reader) -> Result<f64, String> {
    let mut speed = r.state.speed * r.state.speed_factor;
    set(p, "MOVE_SPEED", &mut speed)?;
    Ok(speed)
}

impl Firmware for Klipper {
    type Limits = Limits;
    type Planner = Toolhead;

    fn name(&self) -> String {
        format!("{} printer running Klipper", self.kind)
    }

    fn filament_diameter(&self) -> f64 {
        self.filament_diameter
    }

    fn limits(&self) -> Limits {
        self.limits
    }

    fn planner(&self) -> Toolhead {
        Toolhead::new(self.kinematics, self.limits)
    }

    fn arc_pieces(&self, arc: &Arc) -> f64 {
        let length = (arc.radius * arc.angle).hypot(arc.rise);
        (length / self.arc_segment.unwrap_or(1.0)).floor()
    }

    fn begin(&self, r: &mut Reader) {
        for warning in &self.warnings {
            r.warn(warning);
        }
    }

    fn raises(&self) -> Vec<Raise<Limits>> {
        let mut raises = vec![
            Raise::slicer("Print speed", "speeds in the slicer", &[Kind::Print]),
            Raise::slicer(
                "Travel speed",
                "travel speed in the slicer",
                &[Kind::Travel],
            ),
            Raise::new(
                "Acceleration",
                "max_accel, and accelerations in the slicer",
                &[],
                |l: &mut Limits, f| {
                    for a in [&mut l.accel, &mut l.config_accel]
                        .into_iter()
                        .chain(&mut l.axis_accel[..Z])
                        .chain(&mut l.accel_to_decel)
                    {
                        *a *= f;
                    }
                    if l.z_follows[1] {
                        l.axis_accel[Z] *= f;
                    }
                    if l.extruder_follows[1] {
                        l.extruder_accel *= f;
                    }
                },
            ),
            Raise::new(
                "Corner speed",
                "square_corner_velocity, and jerk in the slicer",
                &[],
                |l: &mut Limits, f| l.corner *= f,
            ),
            Raise::new(
                "Extruder corner speed",
                "instantaneous_corner_velocity",
                &[],
                |l: &mut Limits, f| l.extruder_corner *= f,
            ),
            Raise::new("Top speed", "max_velocity", &[], |l: &mut Limits, f| {
                for v in [&mut l.velocity, &mut l.config_velocity]
                    .into_iter()
                    .chain(&mut l.axis_velocity[..Z])
                {
                    *v *= f;
                }
                if l.z_follows[0] {
                    l.axis_velocity[Z] *= f;
                }
                if l.extruder_follows[0] {
                    l.extruder_velocity *= f;
                }
            }),
            Raise::new(
                "Z moves",
                "max_z_velocity, max_z_accel and Z speed in the slicer",
                &[Kind::Z],
                |l: &mut Limits, f| {
                    // Klipper refuses a Z limit above the overall one, so raising it can only go that far.
                    for (own, most, follows) in [
                        (&mut l.axis_velocity[Z], l.config_velocity, l.z_follows[0]),
                        (&mut l.axis_accel[Z], l.config_accel, l.z_follows[1]),
                    ] {
                        if !follows {
                            *own = (*own * f).min(most).max(*own);
                        }
                    }
                },
            ),
            Raise::new(
                "Retraction",
                "retraction speed, max_extrude_only_velocity and _accel",
                &[Kind::Retraction],
                |l: &mut Limits, f| {
                    l.extruder_velocity *= f;
                    l.extruder_accel *= f;
                },
            ),
            Raise::new(
                "Cruise reserve",
                "minimum_cruise_ratio set to 0",
                &[],
                |l: &mut Limits, _| (l.cruise_ratio, l.accel_to_decel) = (0.0, None),
            ),
        ];
        if self.config.z_corner.is_some() {
            raises.push(Raise::new(
                "Z corner speed",
                "z_junction_dv",
                &[],
                |l: &mut Limits, f| {
                    if let Some([change, _]) = &mut l.z_corner {
                        *change *= f;
                    }
                },
            ));
        }
        raises
    }

    fn command(&mut self, command: &Command, r: &mut Reader) -> Result<bool, String> {
        let (letter, number, w) = match command {
            Command::Named(name, p) => {
                self.named(name, p, r)?;
                return Ok(true);
            }
            Command::Code(letter, number, w) => (*letter, *number, w),
        };
        match (letter, number) {
            ('G', "0" | "1" | "2" | "3") => {
                if let Some(f) = w.get('F')? {
                    above_zero("F", f)?;
                }
                if matches!(number, "2" | "3") {
                    if r.state.relative {
                        return Err("Klipper doesn't allow arcs after G91".into());
                    }
                    if w.has('R') {
                        return Err("Klipper needs I and J for an arc, not R".into());
                    }
                    if self.arc_segment.is_none() {
                        r.warn("The file uses G2/G3 arcs, but the config has no [gcode_arcs], so Klipper would skip them.");
                    }
                }
                return Ok(false);
            }
            ('G', "4") => r.pause(w.get('P')?.unwrap_or(0.0) / 1000.0),
            ('G', "10") => {
                if let Some(mut retraction) = self.retraction {
                    // Klipper runs this as a G1 command, with a whole number for F.
                    for speed in [&mut retraction.speed, &mut retraction.return_speed] {
                        *speed = (*speed * 60.0).trunc() / 60.0;
                    }
                    r.retract(retraction, true);
                }
            }
            ('G', "11") => r.recover(true),
            ('G', "90" | "91") => {
                r.state.relative = number == "91";
                self.set_e_mode(r);
            }
            ('M', "82" | "83") => {
                self.absolute_e = number == "82";
                self.set_e_mode(r);
            }
            ('M', "204") => {
                let both = w.get('P')?.zip(w.get('T')?).map(|(p, t)| p.min(t));
                if let Some(accel) = w.get('S')?.or(both) {
                    self.limits.accel = above_zero("M204 acceleration", accel)?;
                    r.limits_changed();
                }
            }
            // Often replaced by macros, but those only set fans and heaters.
            ('M', "104" | "106" | "107" | "140") => {}
            // The shared rules already list these.
            ('G', "28" | "92") | ('M', "109" | "190" | "400") => return Ok(false),
            _ => {
                let name = format!("{letter}{number}");
                if self.macros.contains(&name) {
                    r.untimed(&name);
                }
                return Ok(false);
            }
        }
        Ok(true)
    }
}
