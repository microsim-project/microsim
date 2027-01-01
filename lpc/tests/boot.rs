//! Images with a CRC and their TrustZone preset, against the user manual,
//! UM11126 rev 2.8 section 7.5.3.2.
//!
//! NXP's SPSDK, whose images the boot ROM takes, is a witness for two things:
//! the CRC is CRC-32/MPEG-2, and the last words of the image are the preset. It
//! also gives each word the value that [`preset`] starts from.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, Segment, elf_parse};
use microsim_lpc::lpc55s69::Standalone;

use crate::bench::config;

/// The types of an image with a CRC, without and with a preset (table 188).
const CRC: u32 = 0x0005;
const CRC_PRESET: u32 = 0x2005;

/// Offsets in the preset.
const VTOR: usize = 0x000;
const MPU_CTRL: usize = 0x014;
const SAU_CTRL: usize = 0x0AC;
const SAU_REGION0: usize = 0x0B0;
const FLASH_AND_ROM_RULES: usize = 0x0F4;
const RAM0_RULES: usize = 0x118;
const RAM3_RULES: usize = 0x13C;
const GPIO_MASKS: usize = 0x198;
const CONTROLS: usize = 0x1C4;
const SETTINGS: usize = 0x1CC;
const SIZE: usize = 0x1D0;

/// Where the program of [`DUMP`] finds its list.
const LIST: usize = 0x200;
const RAM: u32 = 0x3000_8000;

/// MISC_CTRL_REG with the checking on (table 950).
const CHECKED: u32 = 0xAAA6;

/// A program that loads the words at the addresses of a list, and stores them
/// in RAM. An address with bit 0 set gets the next word of the list instead.
const DUMP: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    base = "0x10000000",
    "
        .word 0x30010000, main
        .fill 62, 4, 0
        .thumb_func
    main:
        ldr r0, =0x10000200
        ldr r1, =0x30008000
    next:
        ldr r2, [r0], #4
        cbz r2, done
        lsls r3, r2, #31
        bne set
        ldr r3, [r2]
        str r3, [r1], #4
        b next
    set:
        ldr r3, [r0], #4
        bic r2, #1
        str r3, [r2]
        b next
    done:
        ldr r1, =0x30007FFC
        ldr r2, [r1]
        add r2, #1
        str r2, [r1]
        b .
    "
);

/// The preset that changes nothing, but for the vector table.
fn preset() -> Vec<u32> {
    let mut words = vec![0; SIZE / 4];
    words[VTOR / 4] = 0x1000_0000;
    words[GPIO_MASKS / 4..][..6].fill(!0);
    let locks = [0xAAA, 0x8000_0000, 0xBFFF_FFFF, 0x8000_02AA, 0x8000_000A, 0xAAAA, 0xAAAA];
    words[0x1B0 / 4..][..7].copy_from_slice(&locks);
    words
}

/// The image of `program` with `list` at [`LIST`], of type `kind`, with the
/// length and the CRC.
fn image(program: &[u8], list: &[u32], kind: u32, preset: &[u32]) -> Vec<u8> {
    let mut image = elf_parse(program, EM_ARM).unwrap().remove(0).data;
    image.resize(LIST, 0);
    image.extend(list.iter().chain(&[0]).flat_map(|word| word.to_le_bytes()));
    image.extend(preset.iter().flat_map(|word| word.to_le_bytes()));
    let length = image.len() as u32;
    set(&mut image, 0x20, length);
    set(&mut image, 0x24, kind);
    seal(&mut image);
    image
}

fn set(image: &mut [u8], offset: usize, value: u32) {
    image[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}

/// Give `image` its CRC, of all but the word that has it (section 6.3.1).
fn seal(image: &mut [u8]) {
    let mut crc = u32::MAX;
    for byte in image[..0x28].iter().chain(&image[0x2C..]) {
        for bit in (0..8).rev() {
            let feedback = crc >> 31 ^ u32::from(byte >> bit & 1);
            crc = (crc << 1) ^ (feedback * 0x04C1_1DB7);
        }
    }
    set(image, 0x28, crc);
}

fn load(image: Vec<u8>) -> Standalone {
    let mut mcu = Standalone::new(config()).unwrap();
    mcu.load(&[Segment { addr: 0, data: image }]).unwrap();
    mcu
}

/// What stops a chip with this image.
fn fault_of(image: Vec<u8>) -> String {
    load(image).advance_to(Time::from_us(200)).unwrap_err().to_string()
}

fn word(mcu: &Standalone, addr: u32) -> u32 {
    mcu.mem.peek(addr, Size::Word).unwrap()
}

/// Section 6.3.1: "The CRC calculation begins at offset 0x0 from the beginning
/// of the image sector and continues up to the number of bytes specified by the
/// length", and "the CRC calculated skips the CRC value field".
#[test]
fn an_image_starts_with_the_right_crc() {
    let good = image(DUMP, &[0xE000_ED08], CRC, &[]);
    let mut mcu = load(good.clone());
    mcu.advance_to(Time::from_us(100)).unwrap();
    assert_eq!(word(&mcu, RAM), 0, "VTOR");
    assert_eq!(word(&mcu, RAM - 4), 1);

    for at in [0x28, 0x100, good.len() - 1] {
        let mut bad = good.clone();
        bad[at] ^= 1;
        let fault = fault_of(bad);
        assert!(fault.contains("does not have the CRC of its header"), "{at:#x}: {fault}");
    }
}

/// An image of an odd length has a CRC up to its last byte.
#[test]
fn a_crc_ends_with_the_length() {
    let mut odd = image(DUMP, &[], CRC, &[]);
    odd.extend([1, 2, 3]);
    let length = odd.len() as u32;
    set(&mut odd, 0x20, length);
    seal(&mut odd);
    // What is after it does not count.
    odd.push(4);
    load(odd).advance_to(Time::from_us(100)).unwrap();
}

/// As large as the flash for programs is, 630 kB without the last page.
#[test]
fn the_largest_image_starts() {
    let mut large = image(DUMP, &[], CRC, &[]);
    large.resize(0x9_D600, 0x55);
    set(&mut large, 0x20, 0x9_D600);
    seal(&mut large);
    let mut mcu = load(large);
    mcu.advance_to(Time::from_us(200)).unwrap();
    assert_eq!(word(&mcu, RAM - 4), 1);
}

/// The first instruction needs what the code for the preset leaves in a
/// register, which is zero at a reset. It would be a fault if it ran before.
#[test]
fn the_program_waits_for_its_preset() {
    let program = thumb_asm!(
        cpu = "cortex-m33",
        base = "0x10000000",
        "
            .word 0x30010000, main
            .fill 62, 4, 0
            .thumb_func
        main:
            str r7, [r7, #-4]
            b .
        "
    );
    let mut mcu = load(image(program, &[], CRC_PRESET, &preset()));
    mcu.advance_to(Time::from_us(500)).unwrap();
    assert_eq!(word(&mcu, 0x3000_FFFC), 0x3001_0000);
    assert!(load(image(program, &[], CRC, &[])).advance_to(Time::from_us(100)).is_err());
}

/// Table 177: "imageLength", and "imageExecutionAddress", which is where the
/// image is.
#[test]
fn an_image_with_a_crc_has_to_be_in_the_flash() {
    for (offset, value, what) in [
        (0x20, 0, "shorter than its header"),
        (0x20, 0x9_D800, "goes into erased pages or past the flash"),
        (0x20, 0xFFFF_FFFC, "goes into erased pages or past the flash"),
        (0x34, 0x2000_0000, "for another address"),
    ] {
        let mut image = image(DUMP, &[], CRC, &[]);
        set(&mut image, offset, value);
        seal(&mut image);
        let fault = fault_of(image);
        assert!(fault.contains(what), "{offset:#x}: {fault}");
    }
    let mut image = image(DUMP, &[], CRC, &[]);
    set(&mut image, 0x34, 0x1000_0000);
    seal(&mut image);
    load(image).advance_to(Time::from_us(100)).unwrap();
}

/// The offset of a word in the preset, the address of its register, and the
/// address and the value of that which selects its region.
type Word = (usize, u32, Option<(u32, u32)>);

/// What the words of a preset go to, from their offset on: "The configuration
/// data are copied one to one into appropriate registers".
fn registers() -> Vec<Word> {
    let mut all = Vec::new();
    let mut add = |offset: usize, addrs: &[u32], region| {
        for (word, &addr) in addrs.iter().enumerate() {
            all.push((offset + 4 * word, addr, region));
        }
    };
    add(0x000, &[0xE000_ED08, 0xE002_ED08, 0xE000_E380, 0xE000_E384, 0x5000_0804], None);
    for (offset, base) in [(0x014, 0xE000_E000), (0x060, 0xE002_E000)] {
        add(offset, &[base + 0xD94, base + 0xDC0, base + 0xDC4], None);
        for n in 0..8 {
            let region = Some((base + 0xD98, n));
            add(offset + 12 + 8 * n as usize, &[base + 0xD9C, base + 0xDA0], region);
        }
    }
    add(SAU_CTRL, &[0xE000_EDD0], None);
    for n in 0..8 {
        let region = Some((0xE000_EDD8, n));
        add(SAU_REGION0 + 8 * n as usize, &[0xE000_EDDC, 0xE000_EDE0], region);
    }
    // The offsets of table 873.
    let rules: [(usize, &[u32]); 8] = [
        (0x0F0, &[0x00, 0x10, 0x14, 0x18, 0x20, 0x24, 0x28, 0x2C, 0x30, 0x40]),
        (0x118, &[0x50, 0x60, 0x64, 0x70, 0x80, 0x84, 0x90, 0xA0, 0xA4, 0xB0, 0xC0, 0xC4]),
        (0x148, &[0xD0, 0xE0, 0xF0, 0x100, 0x104, 0x108]),
        (0x164, &[0x110, 0x114, 0x118, 0x11C, 0x120, 0x124, 0x130, 0x134, 0x140, 0x144]),
        (0x18C, &[0x150, 0x160, 0x170]),
        (0x198, &[0xF80, 0xF84]),
        (0x1A8, &[0xF90, 0xF94, 0xFBC, 0xFD0, 0xFD4, 0xFEC, 0xFF0]),
        (0x1C4, &[0xFF8, 0xFFC]),
    ];
    for (offset, registers) in rules {
        let addrs: Vec<u32> = registers.iter().map(|register| 0x500A_C000 + register).collect();
        add(offset, &addrs, None);
    }
    all
}

/// A preset whose words all differ where their registers let them.
fn varied_preset() -> Vec<u32> {
    let mut words = preset();
    words[1] = 0x0002_0000;
    (words[2], words[3], words[4]) = (0x8421_0005, 0x0420_0003, 0x2001_0000);
    for (offset, base) in [(0x014, 0x3002_0000), (0x060, 0x2003_0000)] {
        let at = offset / 4;
        (words[at], words[at + 1], words[at + 2]) = (0b101, 0x4400_0000 | base >> 16, 0xFF);
        for n in 0..8 {
            words[at + 3 + 2 * n] = (base + 0x100 * n as u32) | 0b010;
            words[at + 4 + 2 * n] = (base + 0x100 * n as u32) | 0xE1;
        }
    }
    words[SAU_CTRL / 4] = 1;
    for n in 0..8 {
        words[SAU_REGION0 / 4 + 2 * n] = 0x2001_0000 + 0x100 * n as u32;
        words[SAU_REGION0 / 4 + 2 * n + 1] = (0x2001_0000 + 0x100 * n as u32) | 0xE1;
    }
    // Rules of two bits, but for that of 0x160, which has no register.
    for (n, offset) in (0x0F0..0x198).step_by(4).enumerate().filter(|&(_, at)| at != 0x160) {
        words[offset / 4] = [0x0, 0x1, 0x2, 0x3][n % 4] | [0x0, 0x10, 0x20, 0x30][n / 4 % 4];
    }
    words[GPIO_MASKS / 4] = 0xFFFF_0F0F;
    words[GPIO_MASKS / 4 + 1] = 0x1234_5678;
    words[0x1A8 / 4] = 0x0F0F_FFFF;
    words[0x1AC / 4] = 0x8765_4321;
    words[0x1B0 / 4] = 0xAA9;
    words[0x1B4 / 4] = 0x8000_0210;
    words[0x1B8 / 4] = 0xBFFF_FDEF;
    words[SETTINGS / 4] = 1;
    words
}

/// Section 7.5.3.2.1: the data at the end of the image are in the registers as
/// the program starts.
#[test]
fn a_preset_is_in_the_registers() {
    let preset = varied_preset();
    let mut list = Vec::new();
    for (_, addr, region) in registers() {
        if let Some((number, n)) = region {
            list.extend([number | 1, n]);
        }
        list.push(addr);
    }
    list.push(0xE000_ED24);
    let mut mcu = load(image(DUMP, &list, CRC_PRESET, &preset));
    mcu.advance_to(Time::from_us(500)).unwrap();
    assert_eq!(word(&mcu, RAM - 4), 1, "the program has run");
    for (n, (offset, addr, region)) in registers().into_iter().enumerate() {
        let found = word(&mcu, RAM + 4 * n as u32);
        assert_eq!(found, preset[offset / 4], "{offset:#x} to {addr:#x} {region:?}");
    }
    // Table 196: SHCSR.SECUREFAULTENA, whose bit is 19.
    let shcsr = word(&mcu, RAM + 4 * registers().len() as u32);
    assert_eq!(shcsr, 1 << 19);
    // Every word goes to a register but the last and the three for which the
    // manual has none.
    assert_eq!(registers().len(), SIZE / 4 - 4);
}

/// A program that has the SAU and the rules from its preset alone: Non-secure
/// code may not use SRAM 3, and its access is a bus error. The program counts
/// its starts, and resets the chip the first time.
#[test]
fn a_preset_is_applied_at_each_start() {
    let mut preset = preset();
    // The flash, the ROM, SRAM 0 and SRAM 3 are for Secure privileged code.
    preset[FLASH_AND_ROM_RULES / 4..][..7].fill(0x3333_3333);
    preset[RAM0_RULES / 4] = 3;
    preset[RAM3_RULES / 4] = 3;
    preset[CONTROLS / 4..][..2].fill(CHECKED);
    preset[SAU_CTRL / 4] = 1;
    (preset[SAU_REGION0 / 4], preset[SAU_REGION0 / 4 + 1]) = (0x2000_0000, 0x2FFF_FFE1);
    let program = thumb_asm!(
        cpu = "cortex-m33",
        base = "0x10000000",
        "
            .word 0x30010000, main, 0, fault
            .fill 60, 4, 0
            .thumb_func
        fault:
            ldr r1, =0x30008000
            ldr r0, [r1]
            add r0, #1
            str r0, [r1]
            ldr r2, =0xE000ED28
            ldr r3, [r2] // CFSR
            str r3, [r1, #4]
            cmp r0, #2
            beq .
            ldr r2, =0xE000ED0C
            ldr r3, =0x05FA0004 // SYSRESETREQ
            str r3, [r2]
            dsb
            b .
            .thumb_func
        main:
            ldr r0, =0x30038000 // Secure
            str r0, [r0]
            ldr r0, =0x20038000 // Non-secure
            ldr r0, [r0]
            b .
        "
    );
    let mut mcu = load(image(program, &[], CRC_PRESET, &preset));
    mcu.advance_to(Time::from_us(500)).unwrap();
    assert_eq!(word(&mcu, RAM), 2, "the starts");
    assert_eq!(word(&mcu, RAM + 4), 0x8200, "PRECISERR and BFARVALID");
}

/// Section 7.5.3.2.1 has what a preset must leave to the ROM, and what else is
/// not in the manual.
#[test]
fn a_preset_that_the_manual_does_not_decide_is_a_fault() {
    let rom = "with which the boot ROM cannot run";
    let nowhere = "for registers that the manual does not have";
    for (changes, what) in [
        (&[(VTOR, 0x1000_0200)][..], "a vector table other than the image's"),
        (&[(0x160, 1)], nowhere),
        (&[(0x1A0, 0)], nowhere),
        (&[(0x1A4, 0)], nowhere),
        (&[(SETTINGS, 2)], "reserved bits of misc_tzm_settings"),
        (&[(CONTROLS, 0xAAA9), (CONTROLS + 4, 0xAAA9)], "locks the secure AHB controller"),
        (&[(CONTROLS, CHECKED), (CONTROLS + 4, CHECKED)], rom),
        (&[(MPU_CTRL, 1)], rom),
        // The model has no locks of the CPUs' registers.
        (&[(0x1BC, 0x8000_02A9)], "locking the registers of a CPU"),
    ] {
        let mut preset = preset();
        for &(offset, value) in changes {
            preset[offset / 4] = value;
        }
        let fault = fault_of(image(DUMP, &[], CRC_PRESET, &preset));
        assert!(fault.contains(what), "{changes:x?}: {fault}");
    }
}

/// The addresses of the ROM of revision 0A are others, and the code that
/// applies a preset is at those of revision 1B.
#[test]
fn revision_0a_does_not_apply_a_preset() {
    let mut mcu = Standalone::new(config().revision("0A").unwrap()).unwrap();
    let data = image(DUMP, &[], CRC_PRESET, &preset());
    mcu.load(&[Segment { addr: 0, data }]).unwrap();
    let fault = mcu.advance_to(Time::from_us(100)).unwrap_err().to_string();
    assert!(fault.contains("presets TrustZone on revision 0A"), "{fault}");
}
