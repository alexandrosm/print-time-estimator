//! Takes the G-code out of a .gcode.3mf file, which is a zip archive.

/// What such a file starts with.
pub const MAGIC: &[u8] = b"PK\x03\x04";
/// What starts its list of contents, and what ends that.
const ENTRY: &[u8] = b"PK\x01\x02";
const END: &[u8] = b"PK\x05\x06";

/// The number and the G-code of each plate that was sliced.
pub fn plates(file: &[u8]) -> Result<Vec<(usize, Vec<u8>)>, String> {
    let mut plates = read(file).ok_or("this zip file is damaged")?;
    if plates.is_empty() {
        return Err("no G-code in it; export the sliced plate from the slicer".into());
    }
    plates.sort_by_key(|(number, _)| *number);
    Ok(plates)
}

fn read(file: &[u8]) -> Option<Vec<(usize, Vec<u8>)>> {
    let end = file.windows(END.len()).rposition(|w| w == END)?;
    let mut entry = number(file, end + 16, 4)?;
    let mut plates = Vec::new();
    while file.get(entry..)?.starts_with(ENTRY) {
        let name = file
            .get(entry + 46..)?
            .get(..number(file, entry + 28, 2)?)?;
        let plate = std::str::from_utf8(name).ok().and_then(|name| {
            let number = name.strip_prefix("Metadata/plate_")?;
            number.strip_suffix(".gcode")?.parse().ok()
        });
        if let Some(plate) = plate {
            // The names have lengths of their own in front of the data.
            let start = number(file, entry + 42, 4)?;
            let start = start + 30 + number(file, start + 26, 2)? + number(file, start + 28, 2)?;
            let data = file.get(start..)?.get(..number(file, entry + 20, 4)?)?;
            let size = number(file, entry + 24, 4)?;
            plates.push((
                plate,
                match number(file, entry + 10, 2)? {
                    0 => data.to_vec(),
                    8 => miniz_oxide::inflate::decompress_to_vec_with_limit(data, size).ok()?,
                    _ => return None,
                },
            ));
        }
        let [name, extra, comment] = [28, 30, 32].map(|at| number(file, entry + at, 2));
        entry += 46 + name? + extra? + comment?;
    }
    Some(plates)
}

fn number(file: &[u8], at: usize, size: usize) -> Option<usize> {
    let bytes = file.get(at..at + size)?.iter().rev();
    Some(bytes.fold(0, |n, byte| n << 8 | usize::from(*byte)))
}
