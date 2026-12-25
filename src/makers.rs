//! What makers of printers and others have built into their own Marlins.
//!
//! They put a number of their own where Marlin has its version, and the replies to M115 and M503 leave out some of the
//! settings that matter. This comes from the source code they published. Their planners turned out to be Marlin's, so
//! all it takes is to know which one.

pub type Version = [u32; 4];

/// Stands for the Marlin of early 2021, which several makers started from. It has the arcs of 2.0.8, but still lets
/// some long moves go past M201 like 2.0.7.2.
pub const EARLY_2021: Version = [2, 0, 7, 3];

/// When planning changed between the releases of 2.0: year, month and day, and what builds from before that plan like.
const CHANGES: [([u32; 3], Version); 5] = [
    ([2020, 4, 1], [2, 0, 0, 0]),
    ([2020, 5, 10], [2, 0, 5, 3]),
    ([2020, 11, 26], [2, 0, 7, 2]),
    ([2021, 4, 13], EARLY_2021),
    ([2021, 8, 29], [2, 0, 8, 0]),
];
/// The day that corners and very low speeds changed, which went into 2.1.3.
const CORNERS_CHANGED: [u32; 3] = [2024, 5, 17];

/// What the replies don't tell.
#[derive(Clone, Copy)]
pub struct Hidden {
    /// The official version that plans the same way. `None` if the number it gives is right.
    pub version: Option<Version>,
    pub s_curves: bool,
    /// ADAPTIVE_STEP_SMOOTHING
    pub smooth: bool,
    /// BLOCK_BUFFER_SIZE
    pub buffer: usize,
    /// MIN_STEPS_PER_SEGMENT
    pub min_steps: u32,
    /// JUNCTION_DEVIATION_MM, which M503 rounds.
    pub deviation: f64,
    pub corexy: bool,
    /// Whether it leaves out G2 and G3.
    pub no_arcs: bool,
    /// Whether pieces of an arc count with their real length, as in Marlin since 2.0.6.
    pub real_arcs: bool,
    /// MIN_CIRCLE_SEGMENTS
    pub circle: f32,
    /// The lowest speed in mm/s that it takes from an F.
    pub lowest_speed: f64,
}

const PLAIN: Hidden = Hidden {
    version: None,
    s_curves: false,
    smooth: false,
    buffer: 16,
    min_steps: 6,
    deviation: 0.013,
    corexy: false,
    no_arcs: false,
    real_arcs: false,
    circle: 72.0,
    lowest_speed: 0.0,
};

const fn like(version: Version) -> Hidden {
    Hidden {
        version: Some(version),
        ..PLAIN
    }
}

impl Hidden {
    const fn s_curves(self) -> Self {
        Self {
            s_curves: true,
            ..self
        }
    }

    const fn smooth(self) -> Self {
        Self {
            smooth: true,
            ..self
        }
    }

    const fn buffer(self, buffer: usize) -> Self {
        Self { buffer, ..self }
    }

    const fn min_steps(self, min_steps: u32) -> Self {
        Self { min_steps, ..self }
    }

    const fn deviation(self, deviation: f64) -> Self {
        Self { deviation, ..self }
    }

    const fn corexy(self) -> Self {
        Self {
            corexy: true,
            ..self
        }
    }

    const fn no_arcs(self) -> Self {
        Self {
            no_arcs: true,
            ..self
        }
    }

    const fn real_arcs(self) -> Self {
        Self {
            real_arcs: true,
            ..self
        }
    }
}

/// Something in what M115 gives as MACHINE_TYPE, and something in its FIRMWARE_NAME. The first that fits counts.
#[rustfmt::skip]
const MAKERS: [(&str, &str, Hidden); 50] = [
    // Creality
    ("Ender-3 V3 SE", "Marlin V", like([2, 0, 8, 2]).s_curves().smooth().buffer(8).min_steps(4)),
    ("Ender-3 V3 SE", "Marlin 2.0.8", like([2, 0, 8, 2]).s_curves().smooth().buffer(8).min_steps(4)),
    ("Ender-3 S1 P", "Marlin 2.0.8", like([2, 0, 8, 2]).s_curves().smooth()),
    ("Ender-3 S1", "Marlin 2.0.8", like([2, 0, 8, 2]).s_curves().smooth().buffer(8)),
    ("Ender-3 S1", "Marlin V", like([2, 0, 8, 2]).s_curves().smooth().buffer(8)),
    ("Ender-5 S1", "Marlin 2.0.8", like([2, 0, 8, 2]).s_curves()),
    ("Ender-3 V2", "Marlin 2.0.8.3", like([2, 0, 8, 2]).s_curves().smooth().buffer(8)),
    ("Ender-3 V2", "Marlin V", like([2, 0, 0, 0]).no_arcs()),
    ("Ender-3", "Marlin 2.0.8.21", like([2, 0, 8, 2]).s_curves()),
    ("Ender-2 Pro", "Marlin 2.0.6", like([2, 0, 7, 2]).s_curves()),
    ("", "Marlin 2.2.41", like([2, 0, 8, 0])),
    ("CR-10 Smart Pro", "Marlin 2.0.6", like([2, 0, 7, 2]).s_curves()),
    ("Sermoon V1", "Marlin Creality 3D", like([2, 0, 7, 2]).s_curves().no_arcs()),
    ("Sermoon D1", "Marlin V", like([2, 0, 0, 0])),
    ("", "Marlin Creality 3D", like([2, 0, 0, 0]).no_arcs()),
    ("3DPrintMill", "Marlin 2.0.6", like([2, 0, 7, 2]).corexy()),
    ("Ender-6", "", PLAIN.corexy()),
    // Anycubic. All of these call themselves a Viper.
    ("Anycubic", "Marlin bugfix-2.0.x", like(EARLY_2021).s_curves()),
    ("Anycubic", "Marlin bugfix-2.1.x", Hidden { lowest_speed: 5.0, ..like([2, 1, 2, 0]).s_curves() }),
    ("Vyper", "Vyper Community", Hidden { circle: 24.0, ..like([2, 1, 2, 1]).buffer(32) }),
    ("Knutwurst", "Marlin 2.1.3", PLAIN.s_curves()),
    // Artillery
    ("Artillery Sidewinder X2", "2.0.", like([2, 0, 8, 2]).s_curves().deviation(0.032)),
    ("Artillery Genius Pro", "2.0.", like([2, 0, 8, 2]).s_curves().deviation(0.032)),
    ("Artillery Hornet", "2.0.", like([2, 0, 7, 2]).s_curves().smooth().deviation(0.032)),
    // Sovol
    ("SOVOL SV03", "Marlin 2.0.0", PLAIN.real_arcs()),
    ("", "Marlin 2.0.0-l", PLAIN.real_arcs()),
    ("SV0", "Marlin V1.", like([2, 0, 9, 2])),
    // Voxelab
    ("Voxlab-S2", "Marlin 1.0.1", like([2, 0, 7, 2]).s_curves().smooth()),
    ("Voxlab", "", like([2, 0, 7, 2]).smooth()),
    ("Voxelab", "", like([2, 0, 7, 2]).smooth()),
    // LulzBot
    ("", "FIRMWARE_VERSION:2.", PLAIN.smooth()),
    // Others
    ("FLSUN SuperRacer", "Marlin bugfix-2.0.x", like(EARLY_2021).s_curves().smooth().buffer(32).min_steps(1)),
    ("MD D301", "Marlin 1.6", like([2, 0, 7, 2]).s_curves().buffer(32)),
    ("BIQU-BX", "Marlin 2.0.6", like([2, 0, 7, 2]).s_curves()),
    ("Longer3D LK5", "Marlin V1.0-Marlin2", like([2, 0, 5, 3])),
    ("Tronxy X5S", "", PLAIN.corexy()),
    ("Thinker", "Marlin 2.0.x", like([2, 0, 0, 0])),
    ("", "Marlin SM2-", like([2, 0, 0, 0]).s_curves()),
    // Builds that owners put on their printers
    ("Ender-3 V2", "Marlin bugfix-2.0.x", PLAIN.s_curves().smooth()),
    ("Ender-3", "Marlin bugfix-2.0.8.2.x", PLAIN.s_curves()),
    ("Ender-3", "Marlin Creality_2.1.11", like([2, 1, 0, 0])),
    ("Anycubic i3 Mega", "davidramiro", PLAIN.s_curves()),
    ("Aquila", "Marlin-JyersUI", like([2, 0, 8, 2]).s_curves().smooth()),
    ("", "CR-6 community", like([2, 0, 8, 2])),
    ("", "Marlin-JyersUI", like([2, 0, 9, 2]).s_curves().smooth()),
    ("", "JyersUI", like([2, 0, 9, 2]).smooth()),
    ("", "MRiscoC", PLAIN.s_curves().smooth().min_steps(4)),
    ("", "(Marlin 2.1.3)", like([2, 1, 3, 0]).buffer(32)),
    ("", "TH3D UFW", like([2, 1, 2, 0]).buffer(32)),
    ("Aquila", "Marlin 2.1.3", PLAIN.s_curves().smooth().buffer(32).min_steps(4)),
];

/// Look up a Marlin by its reply to M115.
pub fn find(reply: &str) -> Hidden {
    let after = |key: &str| reply.split_once(key).map_or("", |(_, rest)| rest);
    let machine = after("MACHINE_TYPE:");
    let name = after("FIRMWARE_NAME:")
        .split("MACHINE_TYPE:")
        .next()
        .unwrap_or_default();
    let fits = |printer: &str, marlin: &str| machine.contains(printer) && name.contains(marlin);
    let known = MAKERS
        .iter()
        .find(|(printer, marlin, _)| fits(printer, marlin));
    let hidden = known.map_or(PLAIN, |(_, _, hidden)| *hidden);
    Hidden {
        version: hidden.version.or_else(|| by_age(name)),
        ..hidden
    }
}

/// A build from between two releases plans like the one before or after it.
fn by_age(name: &str) -> Option<Version> {
    let built = built(name).unwrap_or([u32::MAX; 3]);
    if name.contains("2.1.x") {
        let new = built >= CORNERS_CHANGED;
        return Some(if new { [2, 1, 3, 0] } else { [2, 1, 2, 0] });
    }
    let older = CHANGES.iter().find(|(day, _)| built < *day);
    let version = older.map_or([2, 0, 9, 2], |(_, version)| *version);
    name.contains("2.0.x").then_some(version)
}

/// The day in a name such as `bugfix-2.0.x (Dec 22 2021 14:30:26)`.
fn built(name: &str) -> Option<[u32; 3]> {
    const MONTHS: &str = "JanFebMarAprMayJunJulAugSepOctNovDec";
    let day = |text: &str| {
        let mut words = text.split_whitespace();
        let month = MONTHS.find(words.next()?)? as u32 / 3 + 1;
        let day = words.next()?.parse().ok()?;
        Some([words.next()?.parse().ok()?, month, day])
    };
    name.split('(').skip(1).find_map(day)
}
