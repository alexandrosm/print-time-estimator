//! Shows which limit is costing a 3D print time, and how much raising it would save.
//!
//! Reading G-code, adding up time and pricing each limit work the same for every printer. A firmware plugs in
//! by implementing [`Firmware`]: its settings, the commands it treats in its own way, the limits that can be
//! raised, and a [`Planner`] that decides how fast each move goes. [`run`] takes the function that picks a
//! firmware, so another crate can add its own in front of the ones here.

pub mod bgcode;
pub mod buddy;
pub mod gcode;
pub mod klipper;
pub mod marlin;
pub mod mk3;
pub mod plan;
pub mod report;
pub mod reprap;

use std::fs;
use std::path::Path;

use gcode::{Arc, Command, Move, Reader};
use plan::{Kind, Plan};
use report::Report;

/// A printer and what the G-code has changed on it so far.
pub trait Firmware: Clone {
    /// What decides how fast moves go.
    type Limits: Clone + Send + Sync;
    type Planner: Planner<Limits = Self::Limits> + Send;

    /// For the report, such as "corexy printer running Klipper".
    fn name(&self) -> String;

    /// The limits in force now.
    fn limits(&self) -> Self::Limits;

    /// The limits worth raising. "All together" raises them in this order.
    fn raises(&self) -> Vec<Raise<Self::Limits>>;

    /// A planner for a print that is about to start. It gets its limits before its first move.
    fn planner(&self) -> Self::Planner;

    /// Act on a command, or return false to leave it to the rules that all firmware shares.
    /// Call [`Reader::limits_changed`] if it changed any.
    fn command(&mut self, command: &Command, reader: &mut Reader) -> Result<bool, String>;

    /// How many straight lines a G2 or G3 arc becomes.
    fn arc_pieces(&self, arc: &Arc) -> f64;

    /// Set how the printer reads G-code before the file has said anything, and pass on warnings.
    fn begin(&self, _reader: &mut Reader) {}

    fn filament_diameter(&self) -> f64 {
        1.75
    }
}

/// Decides how fast each move goes.
pub trait Planner {
    type Limits;

    /// Use these limits from the next move on.
    fn set_limits(&mut self, limits: &Self::Limits);

    /// Queue a move, and add the moves whose speeds that settles to the plan.
    fn go(&mut self, to: &Move, plan: &mut Plan);

    /// Come to rest, and add everything that was still queued.
    fn stop(&mut self, plan: &mut Plan);
}

/// A limit someone could raise.
pub struct Raise<L> {
    pub name: &'static str,
    /// Where to change it.
    pub setting: &'static str,
    /// The slicer's speeds that have to go up with it.
    pub speeds: &'static [Kind],
    /// Multiplies the limit by a factor.
    #[allow(clippy::type_complexity)]
    pub raise: Box<dyn Fn(&mut L, f64) + Send + Sync>,
}

impl<L> Raise<L> {
    pub fn new(
        name: &'static str,
        setting: &'static str,
        speeds: &'static [Kind],
        raise: impl Fn(&mut L, f64) + Send + Sync + 'static,
    ) -> Self {
        Self {
            name,
            setting,
            speeds,
            raise: Box::new(raise),
        }
    }

    /// A speed that only the slicer sets.
    pub fn slicer(name: &'static str, setting: &'static str, speeds: &'static [Kind]) -> Self {
        Self::new(name, setting, speeds, |_, _| {})
    }
}

/// A printer whose settings have been read, whatever its firmware.
pub trait Printer {
    /// Plan a file, and price every limit by raising it this many percent.
    fn report(&self, gcode: &str, percent: f64) -> Result<Report, String>;
}

impl<F: Firmware> Printer for F {
    fn report(&self, gcode: &str, percent: f64) -> Result<Report, String> {
        Report::new(self, gcode, percent)
    }
}

/// Read a printer's settings, telling its firmware from what the file looks like.
pub fn open(path: &Path) -> Result<Box<dyn Printer>, String> {
    if !path.exists() {
        let name = path.to_str().unwrap_or_default();
        if let Some(printer) = buddy::Buddy::named(name) {
            return Ok(Box::new(printer));
        }
        if let Some(printer) = mk3::Mk3::named(name) {
            return Ok(Box::new(printer));
        }
        return Err(format!(
            "{name} is neither a file nor a Prusa printer that this tool knows"
        ));
    }
    let text = load(path)?;
    if klipper::recognise(&text) {
        Ok(Box::new(klipper::Klipper::read(path)?))
    } else if buddy::recognise(&text) {
        Ok(Box::new(buddy::Buddy::read(&text)?))
    } else if mk3::recognise(&text) {
        Ok(Box::new(mk3::Mk3::read(&text)?))
    } else if reprap::recognise(&text) {
        Ok(Box::new(reprap::RepRap::read(path)?))
    } else if marlin::recognise(&text) {
        Ok(Box::new(marlin::Marlin::read(&text)?))
    } else {
        Err(format!(
            "{}: this isn't a Klipper printer.cfg, a RepRapFirmware config.g, or a printer's replies to M115 and M503",
            path.display()
        ))
    }
}

/// Read settings or G-code. Slicer comments aren't always valid UTF-8.
pub fn load(path: &Path) -> Result<String, String> {
    let about = |e: String| format!("{}: {e}", path.display());
    let mut bytes = fs::read(path).map_err(|e| about(e.to_string()))?;
    if bytes.starts_with(bgcode::MAGIC) {
        bytes = bgcode::decode(&bytes).map_err(about)?;
    }
    Ok(String::from_utf8(bytes)
        .unwrap_or_else(|e| String::from_utf8_lossy(e.as_bytes()).into_owned()))
}

const HELP: &str = "\
Shows which limit is costing a 3D print time, and how much raising it would save.

Usage: print-time-estimator PRINTER FILE.gcode... [--raise PERCENT] [--json]

  PRINTER           your printer's settings:
                      Klipper          printer.cfg
                      Marlin           a text file with its replies to M115 and M503
                      RepRapFirmware   config.g
                      Prusa            the same as Marlin, or just its name, such as MK4S
  --raise PERCENT   how much to raise each limit by (default 25)
  --json            print JSON instead of text

It runs on your computer and never contacts the printer. It shows what a higher limit
would save, not whether your printer can take it.";

/// The command line. `open` reads the printer's settings.
pub fn run(
    args: impl IntoIterator<Item = String>,
    open: impl Fn(&Path) -> Result<Box<dyn Printer>, String>,
) -> Result<String, String> {
    let (mut files, mut percent, mut as_json) = (Vec::new(), 25.0, false);
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => return Ok(HELP.into()),
            "-V" | "--version" => {
                return Ok(concat!("print-time-estimator ", env!("CARGO_PKG_VERSION")).into())
            }
            "--json" => as_json = true,
            "--raise" => {
                let value = args
                    .next()
                    .and_then(|v| v.parse().ok())
                    .filter(|v: &f64| *v > 0.0 && v.is_finite());
                percent = value.ok_or("--raise needs a percentage above 0")?;
            }
            option if option.starts_with('-') => {
                return Err(format!("unknown option {option}; try --help"))
            }
            _ => files.push(arg),
        }
    }
    let [printer, files @ ..] = files.as_slice() else {
        return Ok(HELP.into());
    };
    if files.is_empty() {
        return Err("give your printer's settings and at least one G-code file; try --help".into());
    }
    let printer = open(Path::new(printer))?;
    let (mut text, mut json) = (Vec::new(), Vec::new());
    for file in files {
        let source = load(Path::new(file))?;
        let report = printer
            .report(&source, percent)
            .map_err(|e| format!("{file}, {e}"))?;
        if report.now.moves == 0 {
            return Err(format!("{file} has no moves in it"));
        }
        if as_json {
            json.push(report.json(file));
        } else {
            text.push(report.text(file));
        }
    }
    if as_json {
        Ok(serde_json::Value::Array(json).to_string())
    } else {
        Ok(text.join("\n"))
    }
}
