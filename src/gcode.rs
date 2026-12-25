//! Turns a G-code file into absolute moves, limit changes and stops.
//!
//! What G0 to G3, G90 to G92 and the like mean is the same for every firmware. A firmware sees each command
//! first, and handles the ones where it differs.

use std::f64::consts::TAU;
use std::iter::Enumerate;
use std::str::Lines;

use crate::plan::{GROUPS, PAUSES};
use crate::Firmware;

pub const X: usize = 0;
pub const Y: usize = 1;
pub const Z: usize = 2;
pub const E: usize = 3;

/// How much to read at a time. Arcs can turn a small file into very many moves, so they are never all in
/// memory at once.
const BATCH: usize = 1 << 16;

#[derive(Clone, Copy)]
pub enum Op {
    Move(Move),
    /// The moves that follow belong to this group.
    Feature(usize),
    /// New limits, by their place in the batch's list.
    Limits(usize),
    Stop,
    /// Seconds that count under this group.
    Pause(usize, f64),
}

#[derive(Clone, Copy)]
pub struct Move {
    /// X, Y, Z and all the filament so far, in mm.
    pub to: [f64; 4],
    /// Requested speed, in mm/s.
    pub speed: f64,
    /// M221, which `to` already includes.
    pub flow_factor: f64,
    /// Set if this is a piece of an arc.
    pub curve: Option<Curve>,
}

#[derive(Clone, Copy)]
pub struct Curve {
    pub radius: f32,
    /// How much of the arc comes after this piece.
    pub left: f32,
    pub first: bool,
    /// Of the whole arc, across its plane.
    pub length: f32,
    /// Which way the whole arc starts and ends, as angles in its plane.
    pub headings: [f32; 2],
}

/// An arc that is about to be cut into straight pieces.
pub struct Arc {
    pub radius: f64,
    /// In radians, always positive.
    pub angle: f64,
    pub clockwise: bool,
    /// Travel across the arc's plane.
    pub rise: f64,
    pub speed: f64,
    /// M220, which `speed` already includes.
    pub speed_factor: f64,
}

// Only one exists at a time, for the line being read.
#[allow(clippy::large_enum_variant)]
pub enum Command<'a> {
    /// A letter and a number, such as G1 or M204.
    Code(char, &'a str, Words<'a>),
    /// A name, in capitals, such as Klipper's SET_VELOCITY_LIMIT.
    Named(String, Params<'a>),
}

/// The values of a `G1 X10 F3000` command. Only the ones that get used have to be numbers.
pub struct Words<'a>([Option<&'a str>; 26]);

impl<'a> Words<'a> {
    fn new(args: &'a str) -> Self {
        let mut words = [None; 26];
        let bytes = args.as_bytes();
        let mut i = 0;
        while i < bytes.len() {
            let letter = bytes[i].to_ascii_uppercase();
            i += 1;
            if letter.is_ascii_uppercase() {
                let start = i;
                let mut quoted = false;
                while i < bytes.len() && (quoted || !bytes[i].is_ascii_alphabetic()) {
                    quoted ^= bytes[i] == b'"';
                    i += 1;
                }
                words[(letter - b'A') as usize] = Some(args[start..i].trim());
            }
        }
        Self(words)
    }

    pub fn text(&self, letter: char) -> Option<&'a str> {
        self.0[(letter as u8 - b'A') as usize]
    }

    pub fn has(&self, letter: char) -> bool {
        self.text(letter).is_some()
    }

    pub fn get(&self, letter: char) -> Result<Option<f64>, String> {
        let read = |v: &str| v.parse().map_err(|_| format!("can't read {letter}"));
        self.text(letter).map(read).transpose()
    }

    /// Change `target` if the letter is there. Returns whether it was.
    pub fn set(&self, letter: char, target: &mut f64) -> Result<bool, String> {
        let value = self.get(letter)?;
        *target = value.unwrap_or(*target);
        Ok(value.is_some())
    }
}

/// The values of a `NAME KEY=value` command.
pub struct Params<'a>(&'a str);

impl<'a> Params<'a> {
    /// The same read as letters and numbers.
    pub fn words(&self) -> Words<'a> {
        Words::new(self.0)
    }

    pub fn text(&self, name: &str) -> Option<&'a str> {
        let mut pairs = self.0.split_whitespace().filter_map(|p| p.split_once('='));
        let (_, value) = pairs.rfind(|(k, _)| k.eq_ignore_ascii_case(name))?;
        Some(value.trim_matches(['"', '\'']))
    }

    pub fn number(&self, name: &str) -> Result<Option<f64>, String> {
        let read = |v: &str| v.parse().map_err(|_| format!("can't read {name}={v}"));
        self.text(name).map(read).transpose()
    }
}

/// Where the print is, and how the next coordinates are to be read.
#[derive(Clone)]
pub struct State {
    pub relative: bool,
    pub relative_e: bool,
    pub at: [f64; 4],
    /// Where the file's zero is, for X, Y and Z.
    pub origin: [f64; 3],
    /// E as the file counts it.
    pub e: f64,
    /// The last F, in mm/s.
    pub speed: f64,
    /// M220 and M221.
    pub speed_factor: f64,
    pub flow_factor: f64,
    /// Whether `e` also moves by M221. That way it stops doing anything soon when E is absolute.
    pub flow_moves_e: bool,
}

/// How G10 and G11 retract.
#[derive(Clone, Copy, PartialEq)]
pub struct Retraction {
    pub length: f64,
    pub speed: f64,
    /// Filament to add when it goes back.
    pub extra: f64,
    pub return_speed: f64,
    pub hop: f64,
    /// For going up, and for coming back down.
    pub hop_speed: [f64; 2],
    /// Whether the printer comes to a stop before each part of it.
    pub stops: bool,
}

pub struct Reader {
    /// Names of the groups that time is counted under.
    pub groups: Vec<String>,
    /// Commands whose time can't be known from the file, and how often they appear.
    pub untimed: Vec<(String, usize)>,
    pub warnings: Vec<String>,
    pub state: State,
    ops: Vec<Op>,
    limits_changed: bool,
    /// Axes of the plane arcs lie in, then the axis across it.
    plane: [usize; 3],
    /// What the next G11 has to undo.
    retracted: Option<Retraction>,
}

impl Reader {
    pub(crate) fn new() -> Self {
        Self {
            groups: GROUPS.map(String::from).to_vec(),
            untimed: Vec::new(),
            warnings: Vec::new(),
            state: State {
                relative: false,
                relative_e: false,
                at: [0.0; 4],
                origin: [0.0; 3],
                e: 0.0,
                speed: 25.0,
                speed_factor: 1.0,
                flow_factor: 1.0,
                flow_moves_e: false,
            },
            ops: Vec::new(),
            limits_changed: false,
            plane: [X, Y, Z],
            retracted: None,
        }
    }

    /// Pass the limits as they are after this command on to the planner.
    pub fn limits_changed(&mut self) {
        self.limits_changed = true;
    }

    /// Move to where `state.at` says.
    pub fn go(&mut self, speed: f64) {
        self.go_curved(speed, None);
    }

    fn go_curved(&mut self, speed: f64, curve: Option<Curve>) {
        let mut to = self.state.at;
        to[Z] += self.retracted.map_or(0.0, |r| r.hop);
        self.ops.push(Op::Move(Move {
            to,
            speed,
            flow_factor: self.state.flow_factor,
            curve,
        }));
    }

    pub fn stop(&mut self) {
        self.ops.push(Op::Stop);
    }

    pub fn pause(&mut self, seconds: f64) {
        self.ops.push(Op::Pause(PAUSES, seconds));
    }

    /// Stand still for something that is worth its own line in the report.
    pub fn pause_for(&mut self, what: &str, seconds: f64) {
        let group = self.group(what);
        self.ops.push(Op::Pause(group, seconds));
    }

    /// The group with this name, which may be new.
    fn group(&mut self, name: &str) -> usize {
        let place = self.groups.iter().position(|g| g == name);
        place.unwrap_or_else(|| {
            self.groups.push(name.to_string());
            self.groups.len() - 1
        })
    }

    /// List a command that takes time this tool can't know.
    pub fn untimed(&mut self, name: &str) {
        match self.untimed.iter_mut().find(|(n, _)| n == name) {
            Some((_, count)) => *count += 1,
            None => self.untimed.push((name.to_string(), 1)),
        }
    }

    pub fn warn(&mut self, text: &str) {
        if !self.warnings.iter().any(|w| w == text) {
            self.warnings.push(text.to_string());
        }
    }

    /// G0 and G1. `factors` is whether M220 and M221 apply.
    pub fn line(&mut self, w: &Words, factors: bool) -> Result<(), String> {
        let s = &mut self.state;
        for (axis, letter) in ['X', 'Y', 'Z'].into_iter().enumerate() {
            if let Some(v) = w.get(letter)? {
                s.at[axis] = v + if s.relative {
                    s.at[axis]
                } else {
                    s.origin[axis]
                };
            }
        }
        if let Some(v) = w.get('E')? {
            let flow = if factors { s.flow_factor } else { 1.0 };
            s.extrude(v, flow);
        }
        s.feed(w)?;
        let speed = s.speed * if factors { s.speed_factor } else { 1.0 };
        self.go(speed);
        Ok(())
    }

    fn arc(&mut self, clockwise: bool, w: &Words, firmware: &impl Firmware) -> Result<(), String> {
        self.state.feed(w)?;
        let s = &self.state;
        let from: [f64; 3] = std::array::from_fn(|i| s.at[i]);
        let mut end = from;
        for (axis, letter) in ['X', 'Y', 'Z'].into_iter().enumerate() {
            if let Some(v) = w.get(letter)? {
                end[axis] = v + if s.relative {
                    from[axis]
                } else {
                    s.origin[axis]
                };
            }
        }
        let [a, b, across] = self.plane;
        let (da, db) = (end[a] - from[a], end[b] - from[b]);
        let (i, j) = match w.get('R')? {
            // Marlin and RepRapFirmware also take a radius. A negative one means the long way round.
            Some(r) => {
                let half = (da * da + db * db) * 0.25;
                if half == 0.0 {
                    return Err("arc with a radius needs somewhere to go".into());
                }
                let mut h = (r * r - half).max(0.0).sqrt() / (4.0 * half).sqrt();
                if clockwise == (r < 0.0) {
                    h = -h;
                }
                (da * 0.5 + db * h, db * 0.5 - da * h)
            }
            None => {
                let center = |axis: usize| w.get(['I', 'J', 'K'][axis]).map(|v| v.unwrap_or(0.0));
                (center(a)?, center(b)?)
            }
        };
        if i == 0.0 && j == 0.0 {
            return Err("arc without a centre".into());
        }
        let (ca, cb) = (from[a] + i, from[b] + j);
        let (ra, rb) = (end[a] - ca, end[b] - cb);
        let angle = firmware.angle([from[a], from[b]], [i, j], [end[a], end[b]], clockwise);
        let radius = i.hypot(j);
        let rise = end[across] - from[across];
        let speed = s.speed * s.speed_factor;
        let arc = Arc {
            radius,
            angle: angle.abs(),
            clockwise: angle < 0.0,
            rise,
            speed,
            speed_factor: s.speed_factor,
        };
        let pieces = firmware.arc_pieces(&arc).max(1.0);

        let e = w
            .get('E')?
            .map_or(0.0, |v| if s.relative_e { v } else { v - s.e });
        let flow = s.flow_factor;
        let side = if clockwise { -1.0 } else { 1.0 };
        let heading = |out: [f64; 2]| (side * out[0]).atan2(-side * out[1]) as f32;
        let headings = [heading([-i, -j]), heading([ra, rb])];
        let last = pieces.ceil() as usize;
        let mut done = 0.0;
        for n in 1..=last {
            let mut to = end;
            if n < last {
                let (sin, cos) = firmware.turn(angle / pieces, n);
                to[a] = ca - i * cos + j * sin;
                to[b] = cb - i * sin - j * cos;
                to[across] = from[across] + n as f64 * (rise / pieces);
            }
            self.state.at[..3].copy_from_slice(&to);
            let share = (n as f64 / pieces).min(1.0);
            self.state.at[E] += e * (share - done) * flow;
            done = share;
            let curve = Curve {
                radius: radius as f32,
                left: (radius * angle.abs() * (1.0 - share)) as f32,
                first: n == 1,
                length: (radius * angle.abs()) as f32,
                headings,
            };
            self.go_curved(speed, Some(curve));
        }
        self.state.e += if self.state.flow_moves_e { e * flow } else { e };
        Ok(())
    }

    /// G10. `factors` is whether M220 and M221 apply.
    pub fn retract(&mut self, r: Retraction, factors: bool) {
        if self.retracted.is_none() {
            self.stop_if(r.stops);
            self.push_filament(-r.length, r.speed, factors);
            self.retracted = Some(r);
            if r.hop > 0.0 {
                self.stop_if(r.stops);
                self.hop(r.hop_speed[0], factors);
            }
        }
    }

    /// G11.
    pub fn recover(&mut self, factors: bool) {
        if let Some(r) = self.retracted.take() {
            self.stop_if(r.stops);
            if r.hop > 0.0 {
                self.hop(r.hop_speed[1], factors);
                self.stop_if(r.stops);
            }
            self.push_filament(r.length + r.extra, r.return_speed, factors);
        }
    }

    /// Go to the height that `retracted` calls for by now.
    fn hop(&mut self, speed: f64, factors: bool) {
        let factor = if factors {
            self.state.speed_factor
        } else {
            1.0
        };
        self.go(speed * factor);
    }

    fn stop_if(&mut self, stops: bool) {
        if stops {
            self.stop();
        }
    }

    fn push_filament(&mut self, length: f64, speed: f64, factors: bool) {
        let s = &mut self.state;
        let (flow, pace) = match factors {
            true => (s.flow_factor, s.speed_factor),
            false => (1.0, 1.0),
        };
        s.at[E] += length * flow;
        let speed = speed * pace;
        self.go(speed);
    }
}

impl State {
    fn extrude(&mut self, value: f64, flow: f64) {
        let to = if self.relative_e {
            self.e + value
        } else {
            value
        };
        let push = (to - self.e) * flow;
        self.at[E] += push;
        self.e = if self.flow_moves_e { self.e + push } else { to };
    }

    fn feed(&mut self, w: &Words) -> Result<(), String> {
        if let Some(f) = w.get('F')?.filter(|f| *f > 0.0) {
            self.speed = f / 60.0;
        }
        Ok(())
    }
}

/// On which step a motor stands, in Marlin and in firmware based on it. Those use single precision, and that can decide
/// about half a step, and so about a move that is only just long enough to count.
pub(crate) fn nearest_step(at: f64, steps_per_mm: f64) -> f64 {
    (at as f32 * steps_per_mm as f32).round().into()
}

/// [`Firmware::turn`] in Marlin and in firmware based on it. It takes a rough sine and cosine to turn by one piece at a
/// time, which is far off in small circles of few pieces. Only one in `every` is worked out in full.
pub(crate) fn rough_turn(piece: f64, n: usize, every: usize, sine: f64) -> (f64, f64) {
    let rough = n % every;
    let cosine = 1.0 - 0.5 * piece * piece;
    let grown = sine.hypot(cosine).powi(rough as i32);
    let angle = (n - rough) as f64 * piece + rough as f64 * sine.atan2(cosine);
    (grown * angle.sin(), grown * angle.cos())
}

/// Absolute E values keep growing, while relative ones go up and down.
fn looks_relative(text: &str) -> bool {
    let (mut last, mut up, mut down) = (0.0, 0, 0);
    for line in text.lines().filter(|l| l.starts_with("G1 ")).take(20_000) {
        let code = line.split(';').next().unwrap_or_default();
        if let Ok(Some(e)) = Words::new(code).get('E') {
            if e < last {
                down += 1;
            } else {
                up += 1;
            }
            last = e;
        }
    }
    down * 4 > up
}

/// A G-code file being read for one printer.
pub struct Source<'a, F: Firmware> {
    pub reader: Reader,
    firmware: F,
    lines: Enumerate<Lines<'a>>,
    limits: Vec<F::Limits>,
}

/// Read settings that are G-code themselves. Returns the printer they make, and what the reader learnt.
pub fn apply<F: Firmware>(settings: &str, firmware: F) -> Result<(F, Reader), String> {
    let mut source = Source::start(settings, firmware);
    while !source.read()?.0.is_empty() {}
    Ok((source.firmware, source.reader))
}

impl<'a, F: Firmware> Source<'a, F> {
    fn start(text: &'a str, firmware: F) -> Self {
        Self {
            reader: Reader::new(),
            firmware,
            lines: text.lines().enumerate(),
            limits: Vec::new(),
        }
    }

    pub fn new(text: &'a str, firmware: &F) -> Result<Self, String> {
        let mut source = Self::start(text, firmware.clone());
        source.firmware.begin(&mut source.reader);
        let says_mode = |l: &str| l.starts_with("M82") || l.starts_with("M83");
        if !source.reader.state.relative_e && !text.lines().any(says_mode) && looks_relative(text) {
            source.line("M83")?;
            source.reader.warn("The file never says M82 or M83. Its E values look relative, so they were read that way.");
        }
        Ok(source)
    }

    /// Read the next batch, and the limits it refers to. An empty one means the end of the file.
    pub fn read(&mut self) -> Result<(&[Op], &[F::Limits]), String> {
        self.reader.ops.clear();
        self.limits.clear();
        while self.reader.ops.len() < BATCH {
            let Some((i, line)) = self.lines.next() else {
                break;
            };
            self.line(line)
                .map_err(|e| format!("line {}: {e} in '{}'", i + 1, line.trim()))?;
        }
        Ok((&self.reader.ops, &self.limits))
    }

    fn line(&mut self, line: &str) -> Result<(), String> {
        let (code, comment) = line.split_once(';').unwrap_or((line, ""));
        // Files recorded from a host can have line numbers and checksums: "N12 G1 X5*83".
        let code = code.split('*').next().unwrap_or_default().trim();
        let code = match code.strip_prefix('N') {
            Some(rest) if rest.starts_with(|c: char| c.is_ascii_digit()) => {
                rest.trim_start_matches(|c: char| c.is_ascii_digit()).trim()
            }
            _ => code,
        };
        let code = match code {
            "" => self.firmware.hidden(comment).unwrap_or(code),
            _ => code,
        };
        if code.is_empty() {
            let name = comment
                .strip_prefix("TYPE:")
                .or_else(|| comment.strip_prefix(" FEATURE: "));
            if let Some(name) = name {
                let name = name.split(" (").next().unwrap_or_default().trim();
                let group = self.reader.group(name);
                self.reader.ops.push(Op::Feature(group));
            }
            return Ok(());
        }
        let command = parse(code);
        if !self.firmware.command(&command, &mut self.reader)? {
            self.shared(&command)?;
        }
        if std::mem::take(&mut self.reader.limits_changed) {
            self.reader.ops.push(Op::Limits(self.limits.len()));
            self.limits.push(self.firmware.limits());
        }
        Ok(())
    }

    /// Commands that every firmware reads the same way.
    fn shared(&mut self, command: &Command) -> Result<(), String> {
        let Command::Code(letter, number, w) = command else {
            return Ok(());
        };
        let r = &mut self.reader;
        match (letter, *number) {
            ('G', "0" | "1") => r.line(w, true)?,
            ('G', "2" | "3") => {
                r.arc(*number == "2", w, &self.firmware)?;
            }
            ('G', "4") => {
                let seconds = match w.get('S')? {
                    Some(s) => s,
                    None => w.get('P')?.unwrap_or(0.0) / 1000.0,
                };
                r.pause(seconds);
            }
            ('G', "17") => r.plane = [X, Y, Z],
            ('G', "18") => r.plane = [X, Z, Y],
            ('G', "19") => r.plane = [Y, Z, X],
            ('G', "90") => r.state.relative = false,
            ('G', "91") => r.state.relative = true,
            ('G', "92") => {
                let s = &mut r.state;
                let bare = !['X', 'Y', 'Z', 'E'].iter().any(|l| w.has(*l));
                for (axis, letter) in ['X', 'Y', 'Z'].into_iter().enumerate() {
                    if let Some(v) = w.get(letter)?.or(bare.then_some(0.0)) {
                        s.origin[axis] = s.at[axis] - v;
                    }
                }
                s.e = w.get('E')?.or(bare.then_some(0.0)).unwrap_or(s.e);
            }
            ('M', "82") => r.state.relative_e = false,
            ('M', "83") => r.state.relative_e = true,
            ('M', "220") => {
                r.state.speed_factor = above_zero("M220 S", w.get('S')?.unwrap_or(100.0))? / 100.0;
            }
            ('M', "221") => {
                r.state.flow_factor = above_zero("M221 S", w.get('S')?.unwrap_or(100.0))? / 100.0;
            }
            // Homing and heating stop the printer for a time that isn't in the file.
            ('G', "28") | ('M', "109" | "190" | "400") => {
                r.stop();
                r.untimed(&format!("{letter}{number}"));
            }
            _ => {}
        }
        Ok(())
    }
}

pub(crate) fn parse(code: &str) -> Command<'_> {
    let bytes = code.as_bytes();
    if bytes.len() > 1 && bytes[1].is_ascii_digit() {
        let end = 1 + bytes[1..]
            .iter()
            .take_while(|b| !b.is_ascii_alphabetic() && !b.is_ascii_whitespace())
            .count();
        let number = &code[1..end];
        let trimmed = number.trim_start_matches('0');
        let bare = !trimmed.starts_with(|c: char| c.is_ascii_digit());
        // G01 is G1, but G0 is still G0.
        let number = if bare {
            &number[number.len() - trimmed.len() - 1..]
        } else {
            trimmed
        };
        let letter = bytes[0].to_ascii_uppercase() as char;
        Command::Code(letter, number, Words::new(&code[end..]))
    } else {
        let (name, args) = code.split_once(char::is_whitespace).unwrap_or((code, ""));
        let args = args.split('#').next().unwrap_or_default();
        Command::Named(name.to_ascii_uppercase(), Params(args))
    }
}

/// How far an arc turns, the way Klipper works it out. A full circle can come out as nothing at all by rounding.
pub fn angle(from: [f64; 2], centre: [f64; 2], to: [f64; 2], clockwise: bool) -> f64 {
    let [i, j] = centre;
    let (x, y) = (to[0] - (from[0] + i), to[1] - (from[1] + j));
    let mut angle = (-i * y + j * x).atan2(-i * x - j * y);
    if angle < 0.0 {
        angle += TAU;
    }
    if clockwise {
        angle -= TAU;
    }
    if angle == 0.0 && from == to {
        angle = TAU;
    }
    angle
}

pub fn above_zero(name: &str, value: f64) -> Result<f64, String> {
    if value > 0.0 {
        Ok(value)
    } else {
        Err(format!("{name} must be above 0"))
    }
}
