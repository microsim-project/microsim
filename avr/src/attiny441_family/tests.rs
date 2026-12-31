//! Where the ATtiny441 and the ATtiny841 differ, from doc8495H. What they share
//! is tested on the ATtiny841.

use super::*;
use crate::chip::{Avr, Stop};
use crate::device::{Device, Model};
use crate::testing::{Board, build_for};
use crate::{attiny441, attiny841};

// The registers' I/O addresses, chapter 27.
const EECR: u16 = 0x1C;
const EEDR: u16 = 0x1D;
const EEARL: u16 = 0x1E;
const EEARH: u16 = 0x1F;
const SPMCSR: u16 = 0x37;

const DEVICES: [fn() -> &'static Device; 2] = [attiny441::device, attiny841::device];

fn board(device: &'static Device) -> Board {
    Board::new(device).unprogram("CKDIV8").skip_start_up()
}

/// Sections 29.1 and 29.2 have the parts, tables 5-1 to 5-3 the memories, and
/// table 24-1 the pages.
#[test]
fn every_part_is_built_with_its_chips_memories() {
    let chips =
        [(attiny441().unwrap(), 0x0800, 0x01FF, 256), (attiny841().unwrap(), 0x1000, 0x02FF, 512)];
    for (chip, flash_words, ram_end, eeprom) in chips {
        assert_eq!(chip.parts.len(), 3, "{}", chip.name);
        for part in &chip.parts {
            let device = Device::new(&chip, &part.name).unwrap();
            assert_eq!(device.flash_words, flash_words, "{}", part.name);
            assert_eq!((device.ram_start, device.ram_end), (0x100, ram_end), "{}", part.name);
            for planned in &device.models {
                match &planned.model {
                    Model::Eeprom { size, .. } => assert_eq!(*size, eeprom, "{}", part.name),
                    Model::Spm { flash, .. } => {
                        assert_eq!((flash.words, flash.page_words), (flash_words, 8));
                    }
                    _ => {}
                }
            }
        }
    }
}

/// Section 5.1: the program counter is 11 or 12 bits wide, so that RJMP before
/// the start of the flash is one to its end.
#[test]
fn the_program_counter_wraps_at_the_end_of_the_flash() {
    for device in DEVICES.map(|device| device()) {
        let mut mcu = build_for(board(device), |a| {
            // rjmp .-4
            a.word(0xCFFE);
        });
        mcu.step().unwrap();
        assert_eq!(mcu.cpu.pc, device.flash_words - 1, "{}", device.name);
    }
}

/// Section 4.6: the stack starts at the end of SRAM and grows down.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    for device in DEVICES.map(|device| device()) {
        let mut mcu = build_for(board(device), |a| {
            a.ldi(16, 0xA5).push(16).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.mem.peek(device.ram_end), Some(0xA5), "{}", device.name);
        assert_eq!(mcu.cpu.sp, device.ram_end - 1);
    }
}

/// Section 5.4.1: EEAR8 "is not implemented in ATtiny441", and the rest of
/// EEARH "will always read zero".
#[test]
fn eear_has_the_bits_that_address_the_eeprom() {
    for (device, expected) in DEVICES.iter().zip([0x00FF, 0x01FF]) {
        let mut mcu = build_for(board(device()), |a| {
            a.ldi(16, 0xFF).out(EEARH, 16).out(EEARL, 16);
            a.input(1, EEARL).input(2, EEARH).halt();
        });
        assert_eq!(mcu.run(20), Ok(Stop::Halted));
        assert_eq!(u16::from_le_bytes([mcu.cpu.r[1], mcu.cpu.r[2]]), expected);
    }
}

/// Table 5-3: 256 and 512 bytes of EEPROM. The last one is written.
#[test]
fn the_last_byte_of_the_eeprom_is_written() {
    for (device, size) in DEVICES.iter().zip([256, 512]) {
        let mut mcu = build_for(board(device()), |a| {
            a.ldi(16, 0xFF).out(EEARH, 16).out(EEARL, 16).ldi(16, 0x3C).out(EEDR, 16);
            // EEMPE, and EEPE within four cycles.
            a.ldi(16, 0).out(EECR, 16).sbi(EECR, 2).sbi(EECR, 1);
            let wait = a.here();
            // sbic EECR, EEPE
            a.word(0x9900 | EECR << 3 | 1).rjmp(wait).halt();
        });
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
        let contents = mcu.eeprom().contents();
        assert_eq!((contents.len(), contents[size - 1]), (size, 0x3C));
    }
}

/// Table 23-7, read by SPM's RSIG and LPM.
#[test]
fn each_chip_has_the_signature_of_table_23_7() {
    for (device, expected) in DEVICES.iter().zip([[0x1E, 0x92, 0x15], [0x1E, 0x93, 0x15]]) {
        let mut mcu = build_for(board(device()), |a| {
            for n in 0..3 {
                a.ldi(30, 2 * n).ldi(31, 0).ldi(16, 1 << 5 | 1).out(SPMCSR, 16);
                // lpm r0 to r2, Z
                a.word(0x9004 | u16::from(n) << 4);
            }
            a.halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[..3], expected);
    }
}

/// Section 23.4: LPM after RWFLB and SPMEN reads the fuse bytes, low, extended
/// and high at Z 0, 2 and 3, and the lock bits at 1. Tables 23-1 and 23-3 to
/// 23-5 have the values as shipped.
#[test]
fn lpm_reads_the_fuses_and_lock_bits() {
    for device in DEVICES.map(|device| device()) {
        let mut mcu = build_for(Board::new(device).skip_start_up(), |a| {
            for z in 0..4 {
                a.ldi(30, z).ldi(31, 0).ldi(16, 1 << 3 | 1).out(SPMCSR, 16);
                // lpm r0 to r3, Z
                a.word(0x9004 | u16::from(z) << 4);
            }
            a.halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[..4], [0x62, 0xFF, 0xFF, 0xDF], "{}", device.name);
    }
}
