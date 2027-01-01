//! The image of the boot ROM, which the user gives.

use microsim_loader::{EM_RISCV, elf_sections_parse};

/// Where a ROM is on the buses, and its size.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Place {
    /// On the instruction bus.
    pub start: u32,
    pub size: usize,
    /// What its end is called on the data bus: the address there, and that on
    /// the instruction bus.
    pub data: (u32, u32),
}

impl Place {
    /// The offset in the ROM of `address`, which is on either bus.
    fn offset(&self, address: u32) -> Option<usize> {
        let (data, code) = self.data;
        let on = |start: u32, offset: u32| {
            let offset = address.checked_sub(start)? as usize + offset as usize;
            (offset < self.size).then_some(offset)
        };
        on(self.start, 0).or_else(|| on(data, code - self.start))
    }
}

/// The contents of the ROM at `place` from `image`: an ELF file, or the bytes
/// themselves.
///
/// Espressif's ELF files do not say where the ROM has the initial values of its
/// data. They have them at the addresses in the SRAM, and the program headers
/// that would say it are empty. But the ROM copies them as it starts, by a
/// table of its own: see [`source`].
pub(crate) fn contents(image: &[u8], place: Place) -> Result<Vec<u8>, String> {
    let size = place.size;
    if !image.starts_with(b"\x7FELF") {
        return match image.len() == size {
            true => Ok(image.to_vec()),
            false => Err(format!("its boot ROM's image has {} bytes, and not {size}", image.len())),
        };
    }
    let sections = elf_sections_parse(image, EM_RISCV)
        .map_err(|error| format!("its boot ROM's image: {error}"))?;
    let (own, elsewhere): (Vec<_>, Vec<_>) =
        sections.iter().partition(|section| place.offset(section.addr).is_some());
    if own.is_empty() {
        return Err(format!("its boot ROM's image has nothing at {:#010x}", place.start));
    }
    let mut contents = vec![0; size];
    for section in own {
        put(&mut contents, place.offset(section.addr), &section.data)?;
    }
    for section in elsewhere {
        let (start, end) = (section.addr, section.addr + section.data.len() as u32);
        match source(&contents, place, start, end) {
            Some(source) => put(&mut contents, Some(source), &section.data)?,
            None if section.data.iter().all(|&byte| byte == 0) => {}
            None => {
                return Err(format!(
                    "its boot ROM's image has data at {start:#010x} that the ROM does not copy"
                ));
            }
        }
    }
    Ok(contents)
}

/// Put `data` into `contents` at `offset`.
fn put(contents: &mut [u8], offset: Option<usize>, data: &[u8]) -> Result<(), String> {
    let place = offset.and_then(|offset| contents.get_mut(offset..offset + data.len()));
    let place = place.ok_or("its boot ROM's image has more than the ROM has room for")?;
    place.copy_from_slice(data);
    Ok(())
}

/// The offset in the ROM with `contents` at `place` from which it copies the
/// initial values of its data from `start` to `end`. Its table has the start
/// and the end of each range, and then the address to copy from.
fn source(contents: &[u8], place: Place, start: u32, end: u32) -> Option<usize> {
    let (words, _) = contents.as_chunks();
    words.windows(3).find_map(|entry| {
        let entry = [entry[0], entry[1], entry[2]].map(u32::from_le_bytes);
        if entry[..2] == [start, end] { place.offset(entry[2]) } else { None }
    })
}

/// The version of Espressif's boot ROM with `contents`, if it is one.
///
/// The three that Espressif publishes have the number of the chip, 5, at 0x10,
/// and at 0x14 their version: 0 in `esp32c3_rev0_rom.elf`, 3 in
/// `esp32c3_rev3_rom.elf` and 7 in `esp32c3_rev101_rom.elf`.
pub(crate) fn version(contents: &[u8]) -> Option<u32> {
    let word = |at: usize| Some(u32::from_le_bytes(*contents.get(at..)?.first_chunk()?));
    word(0x14).filter(|_| word(0x10) == Some(5))
}

/// Whether the boot ROM of `version` is that of the silicon revision
/// `revision`, which has its major number in bits 15 to 8 and its minor number
/// below.
pub(crate) fn is_for(version: u32, revision: u32) -> bool {
    match revision {
        0..3 => version < 3,
        3..0x100 => version == 3,
        _ => version == 7,
    }
}

#[cfg(test)]
mod tests {
    use microsim_asm::riscv_asm;

    use super::*;

    /// A ROM of 32 bytes, whose second half is at 0x3FF0_0000 on the data bus.
    const PLACE: Place = Place { start: 0x4000_0000, size: 32, data: (0x3FF0_0000, 0x4000_0010) };

    #[test]
    fn an_elf_file_is_taken_by_its_addresses() {
        let elf = riscv_asm!(
            march = "rv32imc_zicsr",
            base = "0x40000000",
            "
            .org 8
            .word 0x12345678
            "
        );
        let contents = contents(elf, PLACE).unwrap();
        let word = |at| *contents[at..].first_chunk().unwrap();
        assert_eq!((contents.len(), u32::from_le_bytes(word(8))), (32, 0x1234_5678));
    }

    /// The table of the ROM has the range in the SRAM and where its initial
    /// values are, as in `esp32c3_rev3_rom.elf` at 0x4005_91F4.
    #[test]
    fn the_initial_data_is_where_the_rom_copies_it_from() {
        let mut rom = vec![0; 32];
        let table = [0x3FCD_F060_u32, 0x3FCD_F064, 0x4000_0014, 0];
        for (place, word) in rom.chunks_mut(4).zip(table) {
            place.copy_from_slice(&word.to_le_bytes());
        }
        assert_eq!(source(&rom, PLACE, 0x3FCD_F060, 0x3FCD_F064), Some(0x14));
        assert_eq!(source(&rom, PLACE, 0x3FCD_F060, 0x3FCD_F068), None);
        // The data bus has the second half of the ROM elsewhere.
        assert_eq!(PLACE.offset(0x3FF0_0004), Some(0x14));
        assert_eq!(PLACE.offset(0x3FF0_0010), None);
    }

    #[test]
    fn a_plain_image_has_the_size_of_the_rom() {
        let place = Place { size: 4, ..PLACE };
        assert_eq!(contents(&[1, 2, 3, 4], place), Ok(vec![1, 2, 3, 4]));
        let error = contents(&[1, 2, 3], place).unwrap_err();
        assert_eq!(error, "its boot ROM's image has 3 bytes, and not 4");
    }

    #[test]
    fn an_elf_file_of_something_else_is_refused() {
        let elf = riscv_asm!(march = "rv32imc_zicsr", base = "0x42000000", ".word 0x12345678\n");
        let error = contents(elf, PLACE).unwrap_err();
        assert_eq!(error, "its boot ROM's image has nothing at 0x40000000");
    }
}
