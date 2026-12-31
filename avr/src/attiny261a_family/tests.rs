//! Where the ATtiny261A, the ATtiny461A and the ATtiny861A differ, from
//! doc8197C. What they share is tested on the ATtiny861A.

use microsim_core::ComponentFault;

use super::*;
use crate::chip::{Avr, Stop};
use crate::device::{Device, Model};
use crate::testing::{Board, build_for, in_u1};
use crate::{attiny261a, attiny461a, attiny861a};

// The registers' I/O addresses, chapter 21.
const EECR: u16 = 0x1C;
const EEDR: u16 = 0x1D;
const EEARL: u16 = 0x1E;
const EEARH: u16 = 0x1F;
const SPMCSR: u16 = 0x37;
const SPL: u16 = 0x3D;
const SPH: u16 = 0x3E;

const DEVICES: [fn() -> &'static Device; 3] =
    [attiny261a::device, attiny461a::device, attiny861a::device];

fn board(device: &'static Device) -> Board {
    Board::new(device).unprogram("CKDIV8").skip_start_up()
}

/// Sections 24.1 to 24.3 have the parts, sections 5.1 to 5.3 and figure 5-2 the
/// memories, and table 18-7 the pages.
#[test]
fn every_part_is_built_with_its_chips_memories() {
    let chips = [
        (attiny261a().unwrap(), 5, 0x0400, 0x00DF, 128, 16),
        (attiny461a().unwrap(), 4, 0x0800, 0x015F, 256, 32),
        (attiny861a().unwrap(), 4, 0x1000, 0x025F, 512, 32),
    ];
    for (chip, parts, flash_words, ram_end, eeprom, page) in chips {
        assert_eq!(chip.parts.len(), parts, "{}", chip.name);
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

/// Section 5.1: the program counter is 10, 11 or 12 bits wide, so that RJMP
/// before the start of the flash is one to its end.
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

/// Section 4.5: the stack pointer starts at the end of SRAM and counts down,
/// also over the bytes that SPL and SPH have.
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

/// Section 4.5: where the data space is small enough for SPL, "the SPH Register
/// will not be present". That is the ATtiny261A, whose ATDF has no SPH. Section
/// 4.5.1 and chapter 21 give SPH without telling the chips apart.
#[test]
fn the_attiny261a_has_no_sph() {
    for write in [false, true] {
        let mut mcu = build_for(board(attiny261a::device()), |a| {
            if write {
                a.out(SPH, 1);
            } else {
                a.input(1, SPH);
            }
            a.halt();
        });
        let fault = ComponentFault::Unmodelled { what: "a reserved I/O register" };
        assert_eq!(mcu.run(10), Err(in_u1(attiny261a::PART, fault)));
    }
    let mut mcu = build_for(board(attiny461a::device()), |a| {
        a.input(1, SPL).input(2, SPH).halt();
    });
    assert_eq!(mcu.run(10), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[1], mcu.cpu.r[2]), (0x5F, 0x01));
}

/// Section 4.5: PUSH, POP, and SPL written and read, on SPL alone.
#[test]
fn the_attiny261as_stack_pointer_is_spl() {
    let mut mcu = build_for(board(attiny261a::device()), |a| {
        a.input(1, SPL).ldi(16, 0x90).out(SPL, 16).push(16).input(2, SPL).halt();
    });
    assert_eq!(mcu.run(20), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.sp), (0xDF, 0x8F, 0x008F));
    assert_eq!(mcu.mem.peek(0x90), Some(0x90));
}

/// Sections 5.5.1 and 5.5.2: EEAR8 is that of the ATtiny861A alone, and on the
/// ATtiny261A EEAR7 is reserved too: "this bit is reserved and will always read
/// zero".
#[test]
fn eear_has_the_bits_that_address_the_eeprom() {
    for (device, expected) in DEVICES.iter().zip([0x007F, 0x00FF, 0x01FF]) {
        let mut mcu = build_for(board(device()), |a| {
            a.ldi(16, 0xFF).out(EEARH, 16).out(EEARL, 16);
            a.input(1, EEARL).input(2, EEARH).halt();
        });
        assert_eq!(mcu.run(20), Ok(Stop::Halted));
        assert_eq!(u16::from_le_bytes([mcu.cpu.r[1], mcu.cpu.r[2]]), expected);
    }
}

/// Section 5.3: 128, 256 and 512 bytes of EEPROM. The last one is written.
#[test]
fn the_last_byte_of_the_eeprom_is_written() {
    for (device, size) in DEVICES.iter().zip([128, 256, 512]) {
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

/// Table 18-7: a page of the ATtiny261A has 16 words, which PCWORD counts in
/// Z4:1. So the words 0 and 15 of the page at 0x0420 are Z = 0x0420 and 0x043E,
/// and the pages beside it stay as they are.
#[test]
fn a_page_of_the_attiny261a_has_16_words() {
    let device = board(attiny261a::device()).program("SELFPRGEN");
    let mut mcu = build_for(device, |a| {
        let mut spm = |z: u16, word: u8, bits: u8| {
            a.ldi(30, z as u8).ldi(31, (z >> 8) as u8).ldi(24, word).ldi(25, 0).movw(0, 24);
            a.ldi(16, bits).out(SPMCSR, 16).word(0x95E8);
        };
        spm(0x0420, 0x11, 1);
        spm(0x043E, 0x22, 1);
        spm(0x0420, 0, 1 << 1 | 1);
        spm(0x0420, 0, 1 << 2 | 1);
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    let words: Vec<_> = (0x0200..0x0230).map(|at| mcu.mem.flash_word(at).unwrap()).collect();
    let mut expected = vec![0xFFFF; 0x30];
    (expected[0x10], expected[0x1F]) = (0x0011, 0x0022);
    assert_eq!(words, expected);
}

/// Table 18-6. SPMCSR has no RSIG to read them with, so that only a programmer
/// sees them.
#[test]
fn each_chip_has_the_signature_of_table_18_6() {
    let signatures = [[0x1E, 0x91, 0x0C], [0x1E, 0x92, 0x08], [0x1E, 0x93, 0x0D]];
    for (device, expected) in DEVICES.iter().zip(signatures) {
        assert_eq!(device().signature, expected);
    }
}

/// Section 17.5: LPM after RFLB and SPMEN reads the fuse bytes, low, extended
/// and high at Z 0, 2 and 3, and the lock bits at 1. Tables 18-1 and 18-3 to
/// 18-5 have the values as shipped.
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

/// Figures 20-51, 20-102 and 20-153: the ends of each chip's typical curve of
/// its RC oscillator over OSCCAL.
#[test]
fn the_rc_oscillators_run_as_in_figures_20_51_20_102_and_20_153() {
    let ends = DEVICES.map(|device| {
        let points = device().clocks.rc_by_osccal;
        (points[0], points[points.len() - 1])
    });
    let expected = [
        ((0, 3_990_000), (255, 14_350_000)),
        ((0, 3_470_000), (255, 12_580_000)),
        ((0, 3_850_000), (255, 13_090_000)),
    ];
    assert_eq!(ends, expected);
}
