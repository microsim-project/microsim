//! Firmware image loading: Intel HEX and ELF.
//!
//! Both parsers return segments addressed by load address. Deciding which
//! memory a segment belongs to is up to the chip. An ELF file's symbols are
//! read on their own, for tests that find their programs' labels.
//!
//! The ELF layouts are those of the TIS ELF specification, version 1.2.

use std::fmt;

/// A contiguous run of bytes to be placed at a load address.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Segment {
    pub addr: u32,
    pub data: Vec<u8>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum LoadError {
    /// Malformed Intel HEX, with the 1-based line number.
    Hex { line: usize, reason: &'static str },
    /// Malformed or unsupported ELF.
    Elf(&'static str),
    /// A segment does not fit in the target memory.
    OutOfRange { addr: u32, len: usize },
    /// The image is not for the chip as it is built, or asks for something the
    /// chip's model does not do. The message says why.
    Refused(String),
    /// The ELF file has no symbol of this name, or more than one.
    Symbol { name: String, reason: &'static str },
}

impl fmt::Display for LoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            LoadError::Hex { line, reason } => write!(f, "Intel HEX line {line}: {reason}"),
            LoadError::Elf(reason) => write!(f, "ELF: {reason}"),
            LoadError::OutOfRange { addr, len } => {
                write!(f, "segment of {len} bytes at {addr:#x} does not fit in memory")
            }
            LoadError::Refused(why) => write!(f, "{why}"),
            LoadError::Symbol { name, reason } => write!(f, "ELF symbol `{name}`: {reason}"),
        }
    }
}

impl std::error::Error for LoadError {}

/// Parse an Intel HEX file.
pub fn ihex_parse(text: &str) -> Result<Vec<Segment>, LoadError> {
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
pub fn elf_parse(bytes: &[u8], machine: u16) -> Result<Vec<Segment>, LoadError> {
    const PT_LOAD: u32 = 1;

    let elf = Elf::new(bytes, machine)?;

    let ph_offset = elf.u32_at(28)? as usize;
    let ph_entry_size = usize::from(elf.u16_at(42)?);
    let ph_count = usize::from(elf.u16_at(44)?);

    let mut segments = Vec::new();
    for i in 0..ph_count {
        let ph = ph_offset + i * ph_entry_size;
        let file_size = elf.u32_at(ph + 16)? as usize;
        if elf.u32_at(ph)? != PT_LOAD || file_size == 0 {
            continue;
        }
        let offset = elf.u32_at(ph + 4)? as usize;
        let data = bytes
            .get(offset..offset.saturating_add(file_size))
            .ok_or(LoadError::Elf("segment extends past end of file"))?;
        let addr = elf.u32_at(ph + 12)?;
        if !fits(addr, data.len()) {
            return Err(LoadError::Elf("segment runs past the end of the 32-bit address space"));
        }
        segments.push(Segment { addr, data: data.to_vec() });
    }
    Ok(segments)
}

/// The sections of a 32-bit little-endian ELF file that the program has in
/// memory, with contents of their own.
///
/// Each is at the address that the running program has it at. They are in the
/// order of the file's table. A section is in memory if its header says so, or
/// has an address other than 0. Some of those of Espressif's boot ROMs only
/// have the address.
///
/// That is not where a section is loaded to, which [`elf_parse`] gives: the
/// initial values of the data are in the RAM here, and not in the flash or ROM
/// that the program copies them from.
///
/// `machine` is the expected `e_machine` value, as for [`elf_parse`].
pub fn elf_sections_parse(bytes: &[u8], machine: u16) -> Result<Vec<Segment>, LoadError> {
    const SHT_PROGBITS: u32 = 1;
    const SHF_ALLOC: u32 = 2;

    let elf = Elf::new(bytes, machine)?;
    let mut sections = Vec::new();
    for header in elf.sections()? {
        let size = elf.u32_at(header + 20)? as usize;
        let addr = elf.u32_at(header + 12)?;
        let is_in_memory = elf.u32_at(header + 8)? & SHF_ALLOC != 0 || addr != 0;
        if elf.u32_at(header + 4)? != SHT_PROGBITS || !is_in_memory || size == 0 {
            continue;
        }
        let offset = elf.u32_at(header + 16)? as usize;
        let data = bytes
            .get(offset..offset.saturating_add(size))
            .ok_or(LoadError::Elf("section extends past end of file"))?;
        if !fits(addr, size) {
            return Err(LoadError::Elf("section runs past the end of the 32-bit address space"));
        }
        sections.push(Segment { addr, data: data.to_vec() });
    }
    Ok(sections)
}

/// A named symbol of an ELF file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Symbol {
    pub name: String,
    /// What the symbol stands for, usually an address.
    pub value: u32,
}

/// Parse the symbol table of a 32-bit little-endian ELF file, and return
/// its defined symbols that have a name, in the table's order.
///
/// A file without a symbol table, such as a stripped one, has none.
/// `machine` is the expected `e_machine` value, as for [`elf_parse`].
pub fn elf_symbols_parse(bytes: &[u8], machine: u16) -> Result<Vec<Symbol>, LoadError> {
    const SHT_SYMTAB: u32 = 2;
    const SYMBOL_SIZE: usize = 16;
    const SHN_UNDEF: u16 = 0;

    let elf = Elf::new(bytes, machine)?;
    let sections = elf.sections()?;
    let mut symbols = Vec::new();
    for &header in &sections {
        if elf.u32_at(header + 4)? != SHT_SYMTAB {
            continue;
        }
        let offset = elf.u32_at(header + 16)? as usize;
        let size = elf.u32_at(header + 20)? as usize;
        // The symbol table's string table, Book III figure 1-1.
        let strings = sections
            .get(elf.u32_at(header + 24)? as usize)
            .ok_or(LoadError::Elf("symbol table links to a missing string table"))?;
        let strings = (elf.u32_at(strings + 16)? as usize, elf.u32_at(strings + 20)? as usize);
        for entry in (offset..offset + size).step_by(SYMBOL_SIZE) {
            let name = elf.string(strings, elf.u32_at(entry)? as usize)?;
            if name.is_empty() || elf.u16_at(entry + 14)? == SHN_UNDEF {
                continue;
            }
            symbols.push(Symbol { name, value: elf.u32_at(entry + 4)? });
        }
    }
    Ok(symbols)
}

/// The value of the symbol `name` in a 32-bit little-endian ELF file, such
/// as the address of a label in a test's program. `machine` is the
/// expected `e_machine` value, as for [`elf_parse`].
///
/// A name that is not defined, or defined more than once, is an error.
pub fn elf_symbol(bytes: &[u8], machine: u16, name: &str) -> Result<u32, LoadError> {
    let symbols = elf_symbols_parse(bytes, machine)?;
    let mut found = symbols.iter().filter(|symbol| symbol.name == name);
    let error = |reason| LoadError::Symbol { name: name.into(), reason };
    let symbol = found.next().ok_or(error("not defined"))?;
    match found.next() {
        Some(_) => Err(error("defined more than once")),
        None => Ok(symbol.value),
    }
}

/// The bytes of a 32-bit little-endian ELF file whose header was checked.
struct Elf<'a> {
    bytes: &'a [u8],
}

impl<'a> Elf<'a> {
    fn new(bytes: &'a [u8], machine: u16) -> Result<Self, LoadError> {
        if bytes.get(..4) != Some(b"\x7fELF") {
            return Err(LoadError::Elf("not an ELF file"));
        }
        if bytes.get(4) != Some(&1) || bytes.get(5) != Some(&1) {
            return Err(LoadError::Elf("only 32-bit little-endian ELF is supported"));
        }
        let elf = Elf { bytes };
        if elf.u16_at(18)? != machine {
            return Err(LoadError::Elf("ELF is for a different CPU architecture"));
        }
        Ok(elf)
    }

    /// Where the headers of its sections are, in the table's order.
    fn sections(&self) -> Result<Vec<usize>, LoadError> {
        const SECTION_HEADER_SIZE: usize = 40;

        // Zero when there is no section header table, Book I figure 1-3.
        let offset = self.u32_at(32)? as usize;
        let count = if offset == 0 { 0 } else { usize::from(self.u16_at(48)?) };
        Ok((0..count).map(|index| offset + index * SECTION_HEADER_SIZE).collect())
    }

    fn u16_at(&self, offset: usize) -> Result<u16, LoadError> {
        let b = self.bytes.get(offset..offset + 2).ok_or(LoadError::Elf("truncated file"))?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }

    fn u32_at(&self, offset: usize) -> Result<u32, LoadError> {
        let b = self.bytes.get(offset..offset + 4).ok_or(LoadError::Elf("truncated file"))?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }

    /// The string at `index` in the string table at `(offset, size)`.
    fn string(&self, (offset, size): (usize, usize), index: usize) -> Result<String, LoadError> {
        let table = self
            .bytes
            .get(offset..offset.saturating_add(size))
            .ok_or(LoadError::Elf("string table extends past end of file"))?;
        let text = table.get(index..).ok_or(LoadError::Elf("name outside its string table"))?;
        let end = text.iter().position(|&b| b == 0).ok_or(LoadError::Elf("unterminated name"))?;
        String::from_utf8(text[..end].to_vec()).map_err(|_| LoadError::Elf("name is not UTF-8"))
    }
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

/// `e_machine` value for RISC-V.
pub const EM_RISCV: u16 = 243;

/// `e_machine` value for the MSP430.
pub const EM_MSP430: u16 = 105;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ihex_joins_adjacent_records() {
        let text = ":100000000C9434000C943E000C943E000C943E0082\n\
                    :040010000C943E000E\n\
                    :00000001FF\n";
        let segments = ihex_parse(text).unwrap();
        assert_eq!(segments.len(), 1);
        assert_eq!(segments[0].addr, 0);
        assert_eq!(segments[0].data.len(), 20);
        assert_eq!(&segments[0].data[..4], &[0x0C, 0x94, 0x34, 0x00]);
    }

    #[test]
    fn ihex_rejects_bad_checksum_and_missing_eof() {
        assert_eq!(
            ihex_parse(":040010000C943E000F\n:00000001FF\n"),
            Err(LoadError::Hex { line: 1, reason: "bad checksum" })
        );
        assert!(ihex_parse(":040010000C943E000E\n").is_err());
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
        let segments = ihex_parse(text).unwrap();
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
            ihex_parse(text),
            Err(LoadError::Hex {
                line: 2,
                reason: "data runs past the end of the 32-bit address space"
            })
        );
    }

    #[test]
    fn ihex_extended_linear_address() {
        let text = ":020000040001F9\n:0100100055 9A\n:00000001FF\n".replace(' ', "");
        let segments = ihex_parse(&text).unwrap();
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
        let segments = elf_parse(&elf, EM_AVR).unwrap();
        assert_eq!(segments, vec![Segment { addr: 0x1234, data: vec![1, 2, 3] }]);
    }

    #[test]
    fn elf_rejects_wrong_architecture_and_truncation() {
        let elf = tiny_elf(40, 0, &[1, 2, 3]); // EM_ARM
        assert!(elf_parse(&elf, EM_AVR).is_err());
        let elf = tiny_elf(EM_AVR, 0, &[1, 2, 3]);
        assert!(elf_parse(&elf[..elf.len() - 1], EM_AVR).is_err());
        assert!(elf_parse(b"hello", EM_AVR).is_err());
    }

    /// Labels are symbols whose value is their address, Book I figure 1-15.
    #[test]
    fn elf_symbols_give_each_label_its_address() {
        let elf = microsim_asm::avr_asm!(
            "
            start:
                nop
            middle:
                nop
                nop
            end:
            "
        );
        assert_eq!(elf_symbol(elf, EM_AVR, "start"), Ok(0));
        assert_eq!(elf_symbol(elf, EM_AVR, "middle"), Ok(2));
        assert_eq!(elf_symbol(elf, EM_AVR, "end"), Ok(6));
        let symbols = elf_symbols_parse(elf, EM_AVR).unwrap();
        assert!(symbols.iter().all(|symbol| !symbol.name.is_empty()));
    }

    /// A section with contents is SHT_PROGBITS, Book I figure 1-10, and one in
    /// memory has SHF_ALLOC, figure 1-12.
    #[test]
    fn the_sections_in_memory_are_at_their_addresses_in_the_program() {
        let elf = microsim_asm::avr_asm!(
            "
                .word 0x1234
                .section .data, \"aw\"
                .byte 1, 2, 3, 4
                .section .notes, \"\"
                .byte 5
            "
        );
        let mut sections = elf_sections_parse(elf, EM_AVR).unwrap();
        sections.sort_by_key(|section| section.addr);
        let [text, data] = &sections[..] else { panic!("{sections:?}") };
        assert_eq!((text.addr, &text.data[..]), (0, &[0x34, 0x12][..]));
        // The data is in the SRAM, and is loaded to the flash.
        assert!(data.addr >= 0x80_0000, "{:#x}", data.addr);
        assert_eq!(data.data, [1, 2, 3, 4]);
        assert!(elf_sections_parse(elf, EM_ARM).is_err(), "the wrong architecture");
    }

    /// A file symbol, STT_FILE in Book I figure 1-17, has the name of its
    /// file, which a label can have too.
    #[test]
    fn a_symbol_is_found_only_if_it_is_defined_once() {
        let elf = microsim_asm::avr_asm!(
            "
                .file \"twice\"
            start:
                nop
            twice:
            "
        );
        let error = elf_symbol(elf, EM_AVR, "middle").unwrap_err();
        assert_eq!(error.to_string(), "ELF symbol `middle`: not defined");
        let error = elf_symbol(elf, EM_AVR, "twice").unwrap_err();
        assert_eq!(error.to_string(), "ELF symbol `twice`: defined more than once");
        assert!(elf_symbol(elf, EM_ARM, "start").is_err(), "the wrong architecture");
    }

    /// Book I figure 1-3: without a section header table, `e_shoff` is
    /// zero, and there is no symbol table.
    #[test]
    fn an_elf_file_without_sections_has_no_symbols() {
        let elf = tiny_elf(EM_AVR, 0, &[1, 2, 3]);
        assert_eq!(elf_symbols_parse(&elf, EM_AVR), Ok(Vec::new()));
    }

    #[test]
    fn elf_symbols_reject_wrong_architecture_and_truncation() {
        let elf = microsim_asm::avr_asm!("start: nop");
        assert!(elf_symbols_parse(elf, EM_ARM).is_err());
        // Cut short in the section headers, which are at the end.
        assert!(elf_symbols_parse(&elf[..elf.len() - 100], EM_AVR).is_err());
    }
}
