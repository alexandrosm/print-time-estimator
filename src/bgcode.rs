//! Prusa's binary G-code, as described in doc/specifications.md of github.com/prusa3d/libbgcode.

/// What such a file starts with.
pub const MAGIC: &[u8] = b"GCDE";
const VERSION: usize = 1;

/// Kinds of blocks. The others hold settings and descriptions.
const GCODE: usize = 1;
const THUMBNAIL: usize = 5;

/// What MeatPack squeezes into half a byte. A half of 15 means that the character follows in full.
const COMMON: &[u8; 15] = b"0123456789. \nGX";

/// The G-code in a binary file, as text.
pub fn decode(file: &[u8]) -> Result<Vec<u8>, String> {
    let mut file = Input(&file[MAGIC.len()..]);
    let version = file.number(4)?;
    if version != VERSION {
        return Err(format!(
            "binary G-code of version {version} isn't supported"
        ));
    }
    let checksum = if file.number(2)? == 0 { 0 } else { 4 };
    let mut text = Vec::new();
    while !file.0.is_empty() {
        let kind = file.number(2)?;
        if kind > THUMBNAIL {
            return Err("it is encrypted, or newer than this tool".into());
        }
        let compression = file.number(2)?;
        let size = file.number(4)?;
        let stored = match compression {
            0 => size,
            _ => file.number(4)?,
        };
        let encoding = file.number(2)?;
        if kind == THUMBNAIL {
            file.take(4)?;
        }
        let data = file.take(stored)?;
        file.take(checksum)?;
        if kind != GCODE {
            continue;
        }
        let unshrunk;
        let data = match compression {
            0 => data,
            2 | 3 => {
                unshrunk = unshrink(data, size, compression as u32 + 9).ok_or("damaged G-code")?;
                &unshrunk
            }
            _ => return Err("its compression isn't one that Prusa's printers read".into()),
        };
        match encoding {
            0 => text.extend_from_slice(data),
            _ => unpack(data, &mut text),
        }
    }
    Ok(text)
}

/// What is left of the file.
struct Input<'a>(&'a [u8]);

impl<'a> Input<'a> {
    fn take(&mut self, size: usize) -> Result<&'a [u8], String> {
        if size > self.0.len() {
            return Err("the end of the file is missing".into());
        }
        let (taken, rest) = self.0.split_at(size);
        self.0 = rest;
        Ok(taken)
    }

    fn number(&mut self, size: usize) -> Result<usize, String> {
        let bytes = self.take(size)?.iter().rev();
        Ok(bytes.fold(0, |n, byte| n << 8 | usize::from(*byte)))
    }
}

/// Undo Heatshrink. A set bit is followed by a byte. Any other is followed by how far to go back and how much to
/// repeat from there.
fn unshrink(data: &[u8], size: usize, window: u32) -> Option<Vec<u8>> {
    let mut data = data.iter();
    let (mut held, mut bits) = (0u32, 0);
    let mut take = |count: u32| {
        while bits < count {
            held = held << 8 | u32::from(*data.next()?);
            bits += 8;
        }
        bits -= count;
        Some((held >> bits) as usize & ((1 << count) - 1))
    };
    let mut out = Vec::with_capacity(size);
    while out.len() < size {
        if take(1)? == 1 {
            out.push(take(8)? as u8);
        } else {
            let start = out.len().checked_sub(take(window)? + 1)?;
            for i in start..=start + take(4)? {
                out.push(out[i]);
            }
        }
    }
    Some(out)
}

/// Undo MeatPack. Each byte holds two characters, the first one in its lower half.
fn unpack(mut data: &[u8], out: &mut Vec<u8>) {
    let (mut packed, mut no_spaces) = (false, false);
    loop {
        match *data {
            [0xff, 0xff, command, ref rest @ ..] => {
                match command {
                    251 => packed = true,
                    249 | 250 => packed = false,
                    247 => no_spaces = true,
                    246 => no_spaces = false,
                    _ => {}
                }
                data = rest;
            }
            [byte, ref rest @ ..] => {
                data = rest;
                if !packed {
                    out.push(byte);
                    continue;
                }
                for half in [byte & 15, byte >> 4] {
                    let character = match COMMON.get(usize::from(half)) {
                        Some(b' ') if no_spaces => b'E',
                        Some(common) => *common,
                        None => {
                            let [full, ref rest @ ..] = *data else {
                                return;
                            };
                            data = rest;
                            full
                        }
                    };
                    out.push(character);
                    // A line that ends in the first half leaves the second one empty.
                    if character == b'\n' {
                        break;
                    }
                }
            }
            [] => return,
        }
    }
}
