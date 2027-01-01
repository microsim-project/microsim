//! The image of the boot ROM, which the user gives.

use microsim_loader::{EM_RISCV, elf_parse};

/// The contents of a ROM of `size` bytes at `start` from `image`: an ELF file,
/// or the bytes themselves. What an ELF file has elsewhere, such as the ROM's
/// stack, is left out.
pub(crate) fn contents(image: &[u8], start: u32, size: usize) -> Result<Vec<u8>, String> {
    if !image.starts_with(b"\x7FELF") {
        return match image.len() == size {
            true => Ok(image.to_vec()),
            false => Err(format!("its boot ROM's image has {} bytes, and not {size}", image.len())),
        };
    }
    let segments =
        elf_parse(image, EM_RISCV).map_err(|error| format!("its boot ROM's image: {error}"))?;
    let mut contents = vec![0; size];
    let mut is_empty = true;
    for segment in segments {
        let Some(offset) = segment.addr.checked_sub(start) else { continue };
        if offset as usize >= size {
            continue;
        }
        let place = contents.get_mut(offset as usize..offset as usize + segment.data.len());
        let place =
            place.ok_or_else(|| "its boot ROM's image is larger than the ROM".to_owned())?;
        place.copy_from_slice(&segment.data);
        is_empty = false;
    }
    match is_empty {
        true => Err(format!("its boot ROM's image has nothing at {start:#010x}")),
        false => Ok(contents),
    }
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

    const START: u32 = 0x4000_0000;

    #[test]
    fn an_elf_file_is_taken_by_its_addresses() {
        let elf =
            riscv_asm!(march = "rv32imc_zicsr", base = "0x40000000", ".org 8\n.word 0x12345678\n");
        let contents = contents(elf, START, 16).unwrap();
        assert_eq!(contents, [0, 0, 0, 0, 0, 0, 0, 0, 0x78, 0x56, 0x34, 0x12, 0, 0, 0, 0]);
    }

    #[test]
    fn a_plain_image_has_the_size_of_the_rom() {
        assert_eq!(contents(&[1, 2, 3, 4], START, 4), Ok(vec![1, 2, 3, 4]));
        let error = contents(&[1, 2, 3], START, 4).unwrap_err();
        assert_eq!(error, "its boot ROM's image has 3 bytes, and not 4");
    }

    #[test]
    fn an_elf_file_of_something_else_is_refused() {
        let elf = riscv_asm!(march = "rv32imc_zicsr", base = "0x42000000", ".word 0x12345678\n");
        let error = contents(elf, START, 16).unwrap_err();
        assert_eq!(error, "its boot ROM's image has nothing at 0x40000000");
    }
}
