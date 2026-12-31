//! Where the ATtiny48 and the ATtiny88 differ, from doc8008H. What they share
//! is tested on the ATtiny88.

use super::*;
use crate::chip::Stop;
use crate::device::{Device, Model};
use crate::testing::{Board, build_for};
use crate::{attiny48, attiny88};

/// SPMCSR's I/O address, chapter 24.
const SPMCSR: u16 = 0x37;

const DEVICES: [fn() -> &'static Device; 2] = [attiny48::device, attiny88::device];

fn board(device: &'static Device) -> Board {
    Board::new(device).unprogram("CKDIV8").skip_start_up()
}

/// Sections 26.1 and 26.2 have the parts, tables 5-1 to 5-3 the memories, and
/// table 21-1 the pages.
#[test]
fn every_part_is_built_with_its_chips_memories() {
    for (chip, flash_words, ram_end) in
        [(attiny48().unwrap(), 0x0800, 0x01FF), (attiny88().unwrap(), 0x1000, 0x02FF)]
    {
        assert_eq!(chip.parts.len(), 6, "{}", chip.name);
        for part in &chip.parts {
            let device = Device::new(&chip, &part.name).unwrap();
            assert_eq!(device.flash_words, flash_words, "{}", part.name);
            assert_eq!((device.ram_start, device.ram_end), (0x0100, ram_end), "{}", part.name);
            for planned in &device.models {
                match &planned.model {
                    Model::Eeprom { size, .. } => assert_eq!(*size, 64, "{}", part.name),
                    Model::Spm { flash, .. } => {
                        assert_eq!((flash.words, flash.page_words), (flash_words, 32));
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

/// Section 4.9.1: the stack pointer starts at the end of SRAM and counts down.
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

/// Section 19.1.2: LPM after RFLB and SELFPRGEN reads the fuse bytes, low,
/// extended and high at Z 0, 2 and 3, and the lock bits at 1. Tables 20-1 and
/// 20-3 to 20-5 have the values as shipped.
#[test]
fn lpm_reads_the_fuses_and_lock_bits_after_rflb() {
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
        assert_eq!(mcu.cpu.r[..4], [0x6E, 0xFF, 0xFF, 0xDF], "{}", device.name);
    }
}

/// Section 19.2.1: bit 5 of SPMCSR is reserved. It is RSIG on other chips,
/// whose programs would read the flash here and not the signature.
#[test]
fn a_write_of_rsig_faults() {
    for device in DEVICES.map(|device| device()) {
        let mut mcu = build_for(board(device), |a| {
            a.ldi(16, 1 << 5 | 1).out(SPMCSR, 16).halt();
        });
        assert!(mcu.run(100).is_err(), "{}", device.name);
    }
}

/// Figures 23-57 and 23-114: at OSCCAL 0 and 255 the RC oscillator typically
/// runs at 3.2 and 12.23 MHz in the ATtiny48, and at 3.98 and 14.12 MHz in the
/// ATtiny88.
#[test]
fn the_rc_oscillators_run_as_in_figures_23_57_and_23_114() {
    let ends = |chip: Chip| {
        let microsim_desc::Core::Avr(core) = &chip.core else { panic!("not an AVR") };
        let points = &core.clocks.as_ref().unwrap().rc_by_osccal;
        (points[0], points[points.len() - 1])
    };
    assert_eq!(ends(attiny48().unwrap()), ((0, 3_200_000), (255, 12_230_000)));
    assert_eq!(ends(attiny88().unwrap()), ((0, 3_980_000), (255, 14_120_000)));
}
