//! Where the ATtiny2313A and the ATtiny4313 differ, from doc8246B. What they
//! share is tested on the ATtiny4313.

use microsim_core::ComponentFault;

use super::*;
use crate::chip::{Avr, Stop};
use crate::device::{Device, Model};
use crate::testing::{Board, build_for, in_u1};
use crate::{attiny2313a, attiny4313};

// The registers' I/O addresses, chapter 24.
const EECR: u16 = 0x1C;
const EEDR: u16 = 0x1D;
const EEAR: u16 = 0x1E;
const SPMCSR: u16 = 0x37;
const SPL: u16 = 0x3D;
const SPH: u16 = 0x3E;

const DEVICES: [fn() -> &'static Device; 2] = [attiny2313a::device, attiny4313::device];

fn board(device: &'static Device) -> Board {
    Board::new(device).unprogram("CKDIV8").skip_start_up()
}

/// Sections 26.1 and 26.2 have the parts, tables 5-1 to 5-3 the memories, and
/// table 21-1 the pages.
#[test]
fn every_part_is_built_with_its_chips_memories() {
    let chips = [
        (attiny2313a().unwrap(), 0x0400, 0x00DF, 128, 16),
        (attiny4313().unwrap(), 0x0800, 0x015F, 256, 32),
    ];
    for (chip, flash_words, ram_end, eeprom, page) in chips {
        assert_eq!(chip.parts.len(), 4, "{}", chip.name);
        for part in &chip.parts {
            let device = Device::new(&chip, &part.name).unwrap();
            assert_eq!(device.flash_words, flash_words, "{}", part.name);
            assert_eq!((device.ram_start, device.ram_end), (0x60, ram_end), "{}", part.name);
            for planned in &device.models {
                match &planned.model {
                    Model::Eeprom { size, .. } => assert_eq!(*size, eeprom, "{}", part.name),
                    Model::Spm { flash, .. } => {
                        assert_eq!((flash.words, flash.page_words), (flash_words, page));
                    }
                    _ => {}
                }
            }
        }
    }
}

/// Section 5.1: the program counter is 10 or 11 bits wide, so that RJMP before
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

/// Section 4.5: the stack pointer starts at the end of SRAM and counts down.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    for device in DEVICES.map(|device| device()) {
        let mut mcu = build_for(board(device), |a| {
            a.ldi(16, 0xA5).push(16).pop(17).word(0xD001).halt();
            a.pop(20).pop(21).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.mem.peek(device.ram_end), Some(4), "{}: the low byte", device.name);
        assert_eq!((mcu.cpu.r[17], mcu.cpu.r[20], mcu.cpu.r[21]), (0xA5, 0, 4));
        assert_eq!(mcu.cpu.sp, device.ram_end);
    }
}

/// Section 4.5: "The Stack Pointer is implemented as one 8-bit register", and
/// chapter 24 has 0x3E reserved.
#[test]
fn the_attiny2313a_has_no_sph() {
    let mut mcu = build_for(board(attiny2313a::device()), |a| {
        a.input(1, SPL).input(2, SPH).halt();
    });
    let fault = ComponentFault::Unmodelled { what: "a reserved I/O register" };
    assert_eq!(mcu.run(10), Err(in_u1(attiny2313a::PART, fault)));
    assert_eq!(mcu.cpu.r[1], 0xDF);
}

/// Section 5.4.1: EEAR7 "is reserved and will always read as zero" on the
/// ATtiny2313A. Section 5.3: 128 and 256 bytes of EEPROM, whose last one is
/// written here.
#[test]
fn eear_addresses_every_byte_of_the_eeprom() {
    for (device, size) in DEVICES.iter().zip([128, 256]) {
        let mut mcu = build_for(board(device()), |a| {
            a.ldi(16, 0xFF).out(EEAR, 16).input(20, EEAR).ldi(16, 0x3C).out(EEDR, 16);
            // EEMPE, and EEPE within four cycles.
            a.ldi(16, 0).out(EECR, 16).sbi(EECR, 2).sbi(EECR, 1);
            let wait = a.here();
            // sbic EECR, EEPE
            a.word(0x9900 | EECR << 3 | 1).rjmp(wait).halt();
        });
        assert_eq!(mcu.run(100_000), Ok(Stop::Halted));
        assert_eq!(usize::from(mcu.cpu.r[20]), size - 1);
        let contents = mcu.eeprom().contents();
        assert_eq!((contents.len(), contents[size - 1]), (size, 0x3C));
    }
}

/// Section 20.3.2, read by SPM's RSIG and LPM as section 20.4.3 has it.
#[test]
fn each_chip_has_the_signature_of_section_20_3_2() {
    let signatures = [[0x1E, 0x91, 0x0A], [0x1E, 0x92, 0x0D]];
    for (device, expected) in DEVICES.iter().zip(signatures) {
        let mut mcu = build_for(board(device()).program("SELFPRGEN"), |a| {
            for byte in 0..3 {
                a.ldi(30, 2 * byte).ldi(31, 0).ldi(16, 1 << 5 | 1).out(SPMCSR, 16);
                // lpm r0 to r2, Z
                a.word(0x9004 | u16::from(byte) << 4);
            }
            a.halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[..3], expected);
    }
}
