//! PRINCE on the LPC55S69 against the user manual, UM11126 rev 2.8 sections
//! 47.17 and 47.18, and NXP's `fsl_prince.c`.

use microsim_core::sim::Time;

use crate::bench::Bench;
use crate::flash_controller::{
    BLANK_CHECK, DATAW0, DONE, ERASE_RANGE, FAIL, MARGIN_CHECK, PROGRAM, READ_SINGLE_WORD,
    SET_READ_MODE, STARTA, WORDS, WRITE, command_fault, data_write, page_program, range,
    read_fault, run, word,
};
use crate::puf::{KEYRESET, started};

const PRINCE: u32 = 0x4003_5000;
const ENC_ENABLE: u32 = PRINCE;
const MASK_LSB: u32 = PRINCE + 0x04;
const MASK_MSB: u32 = PRINCE + 0x08;
const LOCK: u32 = PRINCE + 0x0C;
const IV_LSB: [u32; 3] = [PRINCE + 0x10, PRINCE + 0x20, PRINCE + 0x30];
const BASE_ADDR: [u32; 3] = [PRINCE + 0x18, PRINCE + 0x28, PRINCE + 0x38];
const SR_ENABLE: [u32; 3] = [PRINCE + 0x1C, PRINCE + 0x2C, PRINCE + 0x3C];

/// The regions that the manual has at reset (table 1016).
const BASES: [u32; 3] = [0, 0x4_0000, 0x8_0000];
const SUBREGION: u32 = 0x2000;
const PAGE: u32 = 512;

/// The fields of KEYENABLE and KEYRESET for the key of each region.
const KEYS: [u32; 3] = [0x59, 0x65, 0x95];

const HIDDEN: &str = "a page of the flash that PRINCE does not decrypt as it was encrypted";

/// A chip with a key for each region, and the base addresses of the manual.
fn prince() -> Bench {
    let mut b = started();
    for (n, base) in (0..).zip(BASES) {
        b.key_hide(KEYS[n], &[n as u32 + 1; 4]);
        b.write(BASE_ADDR[n], base);
        b.write(IV_LSB[n], 0x1000 + n as u32);
        b.write(IV_LSB[n] + 4, 0x2000);
    }
    b
}

/// Program the page at `addr`, each word after its address.
fn program(b: &mut Bench, addr: u32) {
    for column in 0..WORDS {
        b.write(STARTA, addr / 16 + column);
        data_write(b, word(column));
        assert_eq!(run(b, WRITE), DONE);
    }
    assert_eq!(run(b, PROGRAM), DONE);
}

/// Program the page at `addr` with EN of ENC_ENABLE set.
fn encrypt(b: &mut Bench, addr: u32) {
    b.write(ENC_ENABLE, 1);
    program(b, addr);
    b.write(ENC_ENABLE, 0);
}

fn page_read(b: &mut Bench, addr: u32) -> Vec<[u32; 4]> {
    let word = |n| [0, 4, 8, 12].map(|offset| addr + 16 * n + offset);
    (0..WORDS).map(|n| word(n).map(|addr| b.read(addr))).collect()
}

fn programmed() -> Vec<[u32; 4]> {
    (0..WORDS).map(word).collect()
}

/// Table 1016, and sections 47.18.12 and 47.18.16 for the base addresses of the
/// regions 1 and 2: "Value is 0x0 after ROM code execution". The tables have
/// them as 0x40000 and 0x80000 after reset.
#[test]
fn the_registers_are_as_the_boot_rom_leaves_them() {
    let mut b = Bench::new();
    for register in [ENC_ENABLE, LOCK].into_iter().chain(BASE_ADDR).chain(SR_ENABLE) {
        assert_eq!(b.read(register), 0, "{register:#x}");
    }
}

/// Table 1016 has these as written only.
#[test]
fn the_masks_and_the_ivs_are_only_written() {
    let mut b = Bench::new();
    for register in [MASK_LSB, MASK_MSB, IV_LSB[0], IV_LSB[2] + 4] {
        b.write(register, 0x1234_5678);
        let fault = read_fault(&mut b, register);
        assert!(fault.contains("PRINCE") && fault.contains("only written"), "{fault}");
    }
}

/// Section 47.17.2: the flash data is encrypted with EN and the bit of the
/// sub-region, and a read decrypts it by the latter alone. Section 47.17.1 has
/// the regions.
#[test]
fn a_program_reads_what_it_has_encrypted() {
    let mut b = prince();
    for (region, n) in [(0, 1), (0, 31), (1, 0), (1, 31), (2, 13)] {
        let addr = BASES[region] + n * SUBREGION + PAGE;
        b.write(SR_ENABLE[region], 1 << n);
        encrypt(&mut b, addr);
        assert_eq!(page_read(&mut b, addr), programmed(), "{addr:#x}");
        b.write(SR_ENABLE[region], 0);
    }
}

/// The program gets the cipher text without the decryption. What that is is not
/// in the manual.
#[test]
fn an_encrypted_page_cannot_be_read_without_its_subregion() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    let addr = 0x4_4000;
    encrypt(&mut b, addr);
    b.write(SR_ENABLE[1], 0b010);
    let fault = read_fault(&mut b, addr);
    assert!(fault.contains(HIDDEN), "{fault}");
}

/// Section 47.17.1: "Each crypto region has a dedicated key and IV." The page
/// can be read again once they are back.
#[test]
fn an_encrypted_page_needs_its_key_and_its_iv() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    let addr = 0x4_4000;
    encrypt(&mut b, addr);
    for iv in [IV_LSB[1], IV_LSB[1] + 4] {
        b.write(iv, 7);
        b.write(iv, if iv == IV_LSB[1] { 0x1001 } else { 0x2000 });
        assert_eq!(page_read(&mut b, addr), programmed());
    }
    b.write(KEYRESET, KEYS[1]);
    b.key_hide(KEYS[1], &[2; 4]);
    assert_eq!(page_read(&mut b, addr), programmed());

    let changes: [&dyn Fn(&mut Bench); 4] = [
        &|b| b.write(IV_LSB[1], 7),
        &|b| b.write(IV_LSB[1] + 4, 7),
        &|b| b.write(KEYRESET, KEYS[1]),
        &|b| {
            b.write(KEYRESET, KEYS[1]);
            b.key_hide(KEYS[1], &[9; 4]);
        },
    ];
    for (n, change) in changes.iter().enumerate() {
        let mut b = prince();
        b.write(SR_ENABLE[1], 0b100);
        encrypt(&mut b, addr);
        change(&mut b);
        let fault = read_fault(&mut b, addr);
        assert!(fault.contains(HIDDEN), "{n}: {fault}");
    }
}

/// Table 1024: "flash reads from sub-region n will be decrypted", also those of
/// what was not encrypted.
#[test]
fn a_plain_page_in_an_enabled_subregion_cannot_be_read() {
    let mut b = prince();
    let addr = 0x4_4000;
    program(&mut b, addr);
    b.write(SR_ENABLE[1], 0b100);
    b.write(SR_ENABLE[1], 0);
    assert_eq!(page_read(&mut b, addr), programmed());
    b.write(SR_ENABLE[1], 0b100);
    let fault = read_fault(&mut b, addr);
    assert!(fault.contains(HIDDEN), "{fault}");

    // And one that is programmed there without EN.
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    program(&mut b, addr);
    let fault = read_fault(&mut b, addr);
    assert!(fault.contains(HIDDEN), "{fault}");
}

/// The core runs from the first sub-region of the flash, which is not
/// encrypted.
#[test]
fn a_program_that_has_itself_decrypted_stops() {
    let mut b = prince();
    b.write(SR_ENABLE[0], 1);
    let fault = b.wait(Time::from_us(10)).unwrap_err().to_string();
    assert!(fault.contains(HIDDEN), "{fault}");
}

/// Section 47.17.2: EN is for "sub-regions that have their corresponding
/// SR_ENABLE bit set".
#[test]
fn a_page_outside_the_enabled_subregions_stays_plain() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    encrypt(&mut b, 0x4_6000);
    assert_eq!(page_read(&mut b, 0x4_6000), programmed());
    b.write(SR_ENABLE[1], 0);
    assert_eq!(page_read(&mut b, 0x4_6000), programmed());
}

/// Table 171: an encrypted page is not blank, and it has no ECC error.
#[test]
fn the_checks_of_the_controller_see_a_page_that_cannot_be_read() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    encrypt(&mut b, 0x4_4000);
    b.write(SR_ENABLE[1], 0);
    range(&mut b, 0x4400, 0x441F);
    assert_eq!(run(&mut b, MARGIN_CHECK), DONE);
    assert_eq!(run(&mut b, BLANK_CHECK), DONE | FAIL);
}

#[test]
fn an_erased_page_is_plain_again() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    encrypt(&mut b, 0x4_4000);
    b.write(SR_ENABLE[1], 0);
    range(&mut b, 0x4400, 0x441F);
    assert_eq!(run(&mut b, ERASE_RANGE), DONE);
    page_program(&mut b, 0x4_4000 / PAGE);
    assert_eq!(page_read(&mut b, 0x4_4000), programmed());
}

/// Figure 13 has the settings with which the boot ROM sets PRINCE up, which are
/// faults at the start. Without them the registers and the keys are as after
/// power-on.
#[test]
fn a_reset_ends_the_decryption() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    encrypt(&mut b, 0x4_4000);
    program(&mut b, 0x4_8000);
    b.write(SR_ENABLE[1], 0b1_0100);
    b.chip_reset();
    assert_eq!(b.read(SR_ENABLE[1]), 0);
    assert_eq!(page_read(&mut b, 0x4_8000), programmed());
    let fault = read_fault(&mut b, 0x4_4000);
    assert!(fault.contains(HIDDEN), "{fault}");
}

/// Section 47.17.2: "STARTA should always be written before DATAW0-DATA3 when
/// programming the flash with encrypted data."
#[test]
fn another_starta_after_the_data_is_a_fault() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    b.write(ENC_ENABLE, 1);
    b.write(STARTA, 0x4400);
    data_write(&mut b, word(0));
    b.write(STARTA, 0x4401);
    let fault = command_fault(&mut b, WRITE);
    assert!(fault.contains("a STARTA other than"), "{fault}");

    // The page register is for another page.
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    b.write(ENC_ENABLE, 1);
    for column in 0..WORDS {
        b.write(STARTA, 0x4400 + column);
        data_write(&mut b, word(column));
        assert_eq!(run(&mut b, WRITE), DONE);
    }
    b.write(STARTA, 0x4420);
    let fault = command_fault(&mut b, PROGRAM);
    assert!(fault.contains("has encrypted for another"), "{fault}");
}

#[test]
fn data_that_is_encrypted_in_part_is_a_fault() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    b.write(STARTA, 0x4400);
    b.write(DATAW0, 0);
    b.write(ENC_ENABLE, 1);
    b.write(DATAW0 + 4, 0);
    let fault = command_fault(&mut b, WRITE);
    assert!(fault.contains("a word for the flash of which PRINCE"), "{fault}");

    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    for column in 0..WORDS {
        b.write(ENC_ENABLE, u32::from(column > 3));
        b.write(STARTA, 0x4400 + column);
        data_write(&mut b, word(column));
        assert_eq!(run(&mut b, WRITE), DONE);
    }
    let fault = command_fault(&mut b, PROGRAM);
    assert!(fault.contains("a page of the flash of which PRINCE"), "{fault}");
}

/// Section 47.17.2: EN is to be "cleared for all other flash operations", which
/// have their parameters in DATAWx.
#[test]
fn an_encrypted_parameter_of_a_command_is_a_fault() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    b.write(ENC_ENABLE, 1);
    b.write(STARTA, 0x4400);
    b.write(DATAW0, 2);
    let fault = read_fault(&mut b, DATAW0);
    assert!(fault.contains("a DATAWx that PRINCE has encrypted"), "{fault}");
    let fault = command_fault(&mut b, SET_READ_MODE);
    assert!(fault.contains("a parameter of a flash command that PRINCE"), "{fault}");
}

/// The manual does not say whether PRINCE decrypts what the command reads.
#[test]
fn a_command_that_reads_an_encrypted_word_is_a_fault() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    encrypt(&mut b, 0x4_4000);
    b.write(STARTA, 0x4400);
    b.write(DATAW0, 0);
    let fault = command_fault(&mut b, READ_SINGLE_WORD);
    assert!(fault.contains("CMD_READ_SINGLE_WORD"), "{fault}");
}

/// Section 47.11.5: "PRINCE requires a 128-bit key."
#[test]
fn an_encryption_without_a_key_of_128_bits_is_a_fault() {
    for key in [None, Some([1; 8])] {
        let mut b = started();
        if let Some(key) = key {
            b.key_hide(KEYS[0], &key);
        }
        b.write(SR_ENABLE[0], 0b100);
        b.write(ENC_ENABLE, 1);
        b.write(STARTA, 0x400);
        let fault = b.refusal(DATAW0, 0);
        assert!(fault.contains("an encryption by PRINCE without a key"), "{fault}");
    }
}

/// Table 1020: a locked region's "SR_ENABLE0 is not writable".
#[test]
fn a_locked_region_keeps_its_subregions() {
    let mut b = prince();
    b.write(SR_ENABLE[1], 0b100);
    b.write(LOCK, 1 << 8 | 1 << 1);
    b.write(SR_ENABLE[1], 0);
    b.write(SR_ENABLE[2], 0b1000);
    assert_eq!((b.read(SR_ENABLE[1]), b.read(SR_ENABLE[2])), (0b100, 0b1000));
    assert_eq!(b.read(LOCK), 0x102);
    let fault = b.refusal(IV_LSB[1], 0);
    assert!(fault.contains("a region that LOCK has"), "{fault}");
    let mut b = prince();
    b.write(LOCK, 1);
    let fault = b.refusal(LOCK, 0);
    assert!(fault.contains("the end of a lock"), "{fault}");
}

/// Section 47.17.1: the third region is 128 kB. Table 1023 has the base address
/// in the bits 19 and 18.
#[test]
fn a_subregion_that_makes_no_sense_is_a_fault() {
    let mut b = prince();
    b.write(SR_ENABLE[2], 1 << 14);
    for n in [15, 16, 31] {
        let fault = prince().refusal(SR_ENABLE[2], 1 << n);
        assert!(fault.contains("past the flash"), "{n}: {fault}");
    }
    let mut b = Bench::new();
    b.write(SR_ENABLE[1], 1 << 5);
    let fault = b.refusal(SR_ENABLE[2], 3 << 5);
    assert!(fault.contains("two regions of PRINCE at one address"), "{fault}");
    for (register, value) in [(BASE_ADDR[0], 0x2_0000), (ENC_ENABLE, 2), (LOCK, 8)] {
        let fault = Bench::new().refusal(register, value);
        assert!(fault.contains("PRINCE"), "{fault}");
    }
}
