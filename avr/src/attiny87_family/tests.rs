//! Where the ATtiny87 and the ATtiny167 differ, from DS40002167A. What they
//! share is tested on the ATtiny167.

use super::*;
use crate::chip::Stop;
use crate::device::{Device, Model};
use crate::testing::{Board, build_for, step_to};
use crate::{attiny87, attiny167};

/// SPMCSR's I/O address, chapter 24.
const SPMCSR: u16 = 0x37;

const DEVICES: [fn() -> &'static Device; 2] = [attiny87::device, attiny167::device];

fn board(device: &'static Device) -> Board {
    Board::new(device).unprogram("CKDIV8").skip_start_up()
}

/// Sections 26.1 and 26.2 have the parts, table 3-1 the memories, and table
/// 21-7 the pages.
#[test]
fn every_part_is_built_with_its_chips_memories() {
    for (chip, parts, flash_words) in
        [(attiny87().unwrap(), 3, 0x1000), (attiny167().unwrap(), 4, 0x2000)]
    {
        assert_eq!(chip.parts.len(), parts, "{}", chip.name);
        for part in &chip.parts {
            let device = Device::new(&chip, &part.name).unwrap();
            assert_eq!(device.flash_words, flash_words, "{}", part.name);
            assert_eq!((device.ram_start, device.ram_end), (0x0100, 0x02FF), "{}", part.name);
            for planned in &device.models {
                match &planned.model {
                    Model::Eeprom { size, .. } => assert_eq!(*size, 512, "{}", part.name),
                    Model::Spm { flash, .. } => {
                        assert_eq!((flash.words, flash.page_words), (flash_words, 64));
                    }
                    _ => {}
                }
            }
        }
    }
}

/// Section 3.1: the program counter is 12 or 13 bits wide, so that RJMP before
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

/// Section 2.5.1: the stack pointer starts at the end of SRAM and counts down.
#[test]
fn the_stack_starts_at_the_end_of_sram() {
    for device in DEVICES.map(|device| device()) {
        let mut mcu = build_for(board(device), |a| {
            a.ldi(16, 0xA5).push(16).halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.mem.peek(0x02FF), Some(0xA5), "{}", device.name);
        assert_eq!(mcu.cpu.sp, 0x02FE);
    }
}

/// Table 7-1: a vector is one word on the ATtiny87 and two on the ATtiny167.
/// TIMER0_OVF is number 12, at 0x000B and 0x0016.
#[test]
fn a_vector_is_one_word_or_two() {
    for (device, vector) in DEVICES.map(|device| device()).into_iter().zip([0x000B, 0x0016]) {
        let mut mcu = build_for(board(device), |a| {
            a.rjmp(0x30);
            while a.here() < 0x30 {
                a.nop();
            }
            // TIMSK0 and TCCR0B.
            a.ldi(16, 1).sts(0x6E, 16).sts(0x46, 16).sei();
            let here = a.here();
            a.nop().rjmp(here);
        });
        step_to(&mut mcu, vector);
    }
}

/// Section 20.2.3: LPM after RFLB and SPMEN reads the fuse bytes, low, extended
/// and high at Z 0, 2 and 3, and the lock bits at 1. Tables 21-1 and 21-3 to
/// 21-5 have the values as shipped.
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
        assert_eq!(mcu.cpu.r[..4], [0x62, 0xFF, 0xFF, 0xDF], "{}", device.name);
    }
}

/// Table 20-1: LPM after SIGRD reads the signature, whose bytes are those of
/// table 21-6: 0x1E, 0x93 or 0x94, and 0x87.
#[test]
fn lpm_reads_the_signature_of_table_21_6() {
    for (device, second) in DEVICES.map(|device| device()).into_iter().zip([0x93, 0x94]) {
        let mut mcu = build_for(board(device), |a| {
            for (d, z) in [(0, 0), (1, 2), (2, 4)] {
                a.ldi(30, z).ldi(31, 0).ldi(16, 1 << 5 | 1).out(SPMCSR, 16);
                a.word(0x9004 | d << 4);
            }
            a.halt();
        });
        assert_eq!(mcu.run(100), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[..3], [0x1E, second, 0x87], "{}", device.name);
    }
}
