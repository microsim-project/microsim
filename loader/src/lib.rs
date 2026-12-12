//! Firmware image loading: Intel HEX and ELF.
//!
//! Both parsers return segments addressed by load address. Deciding which
//! memory a segment belongs to is up to the chip.

use std::fmt;

/// A contiguous run of bytes to be placed at a load address.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Segment {
    pub addr: u32,
    pub data: Vec<u8>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LoadError {
    /// Malformed Intel HEX, with the 1-based line number.
    Hex { line: usize, reason: &'static str },
    /// Malformed or unsupported ELF.
    Elf(&'static str),
    /// A segment does not fit in the target memory.
    OutOfRange { addr: u32, len: usize },
}

impl fmt::Display for LoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LoadError::Hex { line, reason } => write!(f, "Intel HEX line {line}: {reason}"),
            LoadError::Elf(reason) => write!(f, "ELF: {reason}"),
            LoadError::OutOfRange { addr, len } => {
                write!(f, "segment of {len} bytes at {addr:#x} does not fit in memory")
            }
        }
    }
}

impl std::error::Error for LoadError {}

/// Parse an Intel HEX file.
pub fn parse_ihex(text: &str) -> Result<Vec<Segment>, LoadError> {
    let mut segments: Vec<Segment> = Vec::new();
    let mut base: u32 = 0;

    for (index, line) in text.lines().enumerate() {
        let err = |reason| LoadError::Hex { line: index + 1, reason };
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        let digits = line.strip_prefix(':').ok_or(err("missing ':'"))?;
        if !digits.is_ascii() || digits.len() % 2 != 0 {
            return Err(err("not an even number of hex digits"));
        }
        let bytes = (0..digits.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&digits[i..i + 2], 16))
            .collect::<Result<Vec<u8>, _>>()
            .map_err(|_| err("invalid hex digit"))?;
        if bytes.len() < 5 || bytes.len() != usize::from(bytes[0]) + 5 {
            return Err(err("record length does not match"));
        }
        if bytes.iter().fold(0u8, |sum, &b| sum.wrapping_add(b)) != 0 {
            return Err(err("bad checksum"));
        }
        let offset = u32::from(u16::from_be_bytes([bytes[1], bytes[2]]));
        let payload = &bytes[4..bytes.len() - 1];

        match bytes[3] {
            0x00 => {
                // An extended linear address of 0xFFFF leaves room for at
                // most 0x10000 bytes before the 32-bit address space ends.
                let addr = base + offset;
                if !fits(addr, payload.len()) {
                    return Err(err("data runs past the end of the 32-bit address space"));
                }
                match segments.last_mut() {
                    Some(last) if end(last) == u64::from(addr) => {
                        last.data.extend_from_slice(payload);
                    }
                    _ => segments.push(Segment { addr, data: payload.to_vec() }),
                }
            }
            0x01 => return Ok(segments),
            0x02 | 0x04 => {
                let &[high, low] = payload else {
                    return Err(err("address record must carry two bytes"));
                };
                let value = u32::from(u16::from_be_bytes([high, low]));
                base = if bytes[3] == 0x02 { value << 4 } else { value << 16 };
            }
            // Start address records carry nothing we load.
            0x03 | 0x05 => {}
            _ => return Err(err("unknown record type")),
        }
    }
    Err(LoadError::Hex { line: text.lines().count(), reason: "missing end-of-file record" })
}

/// Parse a 32-bit little-endian ELF executable and return its loadable
/// segments at their physical (load) addresses.
///
/// `machine` is the expected `e_machine` value, for example [`EM_AVR`].
pub fn parse_elf(bytes: &[u8], machine: u16) -> Result<Vec<Segment>, LoadError> {
    const PT_LOAD: u32 = 1;

    let u16_at = |offset: usize| -> Result<u16, LoadError> {
        let b = bytes.get(offset..offset + 2).ok_or(LoadError::Elf("truncated file"))?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    };
    let u32_at = |offset: usize| -> Result<u32, LoadError> {
        let b = bytes.get(offset..offset + 4).ok_or(LoadError::Elf("truncated file"))?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    };

    if bytes.get(..4) != Some(b"\x7fELF") {
        return Err(LoadError::Elf("not an ELF file"));
    }
    if bytes.get(4) != Some(&1) || bytes.get(5) != Some(&1) {
        return Err(LoadError::Elf("only 32-bit little-endian ELF is supported"));
    }
    if u16_at(18)? != machine {
        return Err(LoadError::Elf("ELF is for a different CPU architecture"));
    }

    let ph_offset = u32_at(28)? as usize;
    let ph_entry_size = usize::from(u16_at(42)?);
    let ph_count = usize::from(u16_at(44)?);

    let mut segments = Vec::new();
    for i in 0..ph_count {
        let ph = ph_offset + i * ph_entry_size;
        let file_size = u32_at(ph + 16)? as usize;
        if u32_at(ph)? != PT_LOAD || file_size == 0 {
            continue;
        }
        let offset = u32_at(ph + 4)? as usize;
        let data = bytes
            .get(offset..offset.saturating_add(file_size))
            .ok_or(LoadError::Elf("segment extends past end of file"))?;
        let addr = u32_at(ph + 12)?;
        if !fits(addr, data.len()) {
            return Err(LoadError::Elf("segment runs past the end of the 32-bit address space"));
        }
        segments.push(Segment { addr, data: data.to_vec() });
    }
    Ok(segments)
}

/// Whether `len` bytes from `addr` stay inside the 32-bit address space.
fn fits(addr: u32, len: usize) -> bool {
    u64::from(addr) + len as u64 <= 1 << 32
}

/// The address just past a segment, which may be 2^32.
fn end(segment: &Segment) -> u64 {
    u64::from(segment.addr) + segment.data.len() as u64
}

/// `e_machine` value for AVR.
pub const EM_AVR: u16 = 83;

/// `e_machine` value for 32-bit ARM.
pub const EM_ARM: u16 = 40;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ihex_joins_adjacent_records() {
        let text = ":100000000C9434000C943E000C943E000C943E0082\n\
                    :040010000C943E000E\n\
                    :00000001FF\n";
        let segments = parse_ihex(text).unwrap();
        assert_eq!(segments.len(), 1);
        assert_eq!(segments[0].addr, 0);
        assert_eq!(segments[0].data.len(), 20);
        assert_eq!(&segments[0].data[..4], &[0x0C, 0x94, 0x34, 0x00]);
    }

    #[test]
    fn ihex_rejects_bad_checksum_and_missing_eof() {
        assert_eq!(
            parse_ihex(":040010000C943E000F\n:00000001FF\n"),
            Err(LoadError::Hex { line: 1, reason: "bad checksum" })
        );
        assert!(parse_ihex(":040010000C943E000E\n").is_err());
    }

    #[test]
    fn ihex_data_up_to_the_end_of_the_address_space_loads() {
        // Base 0xFFFF0000, offset 0xFFFE, two bytes: ends exactly at 2^32.
        // Before the check, joining the next record added to the end
        // address and overflowed.
        let text = ":02000004FFFFFC
:02FFFE00AABB9C
:0100000011EE
:00000001FF
";
        let segments = parse_ihex(text).unwrap();
        assert_eq!(
            segments,
            vec![
                Segment { addr: 0xFFFF_FFFE, data: vec![0xAA, 0xBB] },
                Segment { addr: 0xFFFF_0000, data: vec![0x11] }
            ]
        );
    }

    #[test]
    fn ihex_data_past_the_end_of_the_address_space_is_an_error() {
        let text = ":02000004FFFFFC
:02FFFF00AABB9B
:00000001FF
";
        assert_eq!(
            parse_ihex(text),
            Err(LoadError::Hex {
                line: 2,
                reason: "data runs past the end of the 32-bit address space"
            })
        );
    }

    #[test]
    fn ihex_extended_linear_address() {
        let text = ":020000040001F9\n:0100100055 9A\n:00000001FF\n".replace(' ', "");
        let segments = parse_ihex(&text).unwrap();
        assert_eq!(segments, vec![Segment { addr: 0x1_0010, data: vec![0x55] }]);
    }

    /// Build a minimal ELF with one program header.
    fn tiny_elf(machine: u16, paddr: u32, payload: &[u8]) -> Vec<u8> {
        let mut elf = vec![0u8; 52 + 32];
        elf[..4].copy_from_slice(b"\x7fELF");
        elf[4] = 1; // 32-bit
        elf[5] = 1; // little-endian
        elf[18..20].copy_from_slice(&machine.to_le_bytes());
        elf[28..32].copy_from_slice(&52u32.to_le_bytes()); // e_phoff
        elf[42..44].copy_from_slice(&32u16.to_le_bytes()); // e_phentsize
        elf[44..46].copy_from_slice(&1u16.to_le_bytes()); // e_phnum
        let ph = 52;
        elf[ph..ph + 4].copy_from_slice(&1u32.to_le_bytes()); // PT_LOAD
        elf[ph + 4..ph + 8].copy_from_slice(&84u32.to_le_bytes()); // p_offset
        elf[ph + 8..ph + 12].copy_from_slice(&0x80_0100u32.to_le_bytes()); // p_vaddr
        elf[ph + 12..ph + 16].copy_from_slice(&paddr.to_le_bytes());
        elf[ph + 16..ph + 20].copy_from_slice(&(payload.len() as u32).to_le_bytes());
        elf.extend_from_slice(payload);
        elf
    }

    #[test]
    fn elf_segments_use_the_load_address() {
        let elf = tiny_elf(EM_AVR, 0x1234, &[1, 2, 3]);
        let segments = parse_elf(&elf, EM_AVR).unwrap();
        assert_eq!(segments, vec![Segment { addr: 0x1234, data: vec![1, 2, 3] }]);
    }

    #[test]
    fn elf_rejects_wrong_architecture_and_truncation() {
        let elf = tiny_elf(40, 0, &[1, 2, 3]); // EM_ARM
        assert!(parse_elf(&elf, EM_AVR).is_err());
        let elf = tiny_elf(EM_AVR, 0, &[1, 2, 3]);
        assert!(parse_elf(&elf[..elf.len() - 1], EM_AVR).is_err());
        assert!(parse_elf(b"hello", EM_AVR).is_err());
    }
}
