//! Self-programming on the ATtiny84A, whose flash is one section, from
//! DS40002269A chapter 18.

use microsim_core::{ComponentFault, Fault, PeripheralFault};

use super::T_SPM;
use crate::asm::Asm;
use crate::attiny84a::{PART, device};
use crate::chip::{Standalone, Stop};
use crate::testing::{Board, build_for, in_peripheral, in_u1, run_to_halt, step_to};

/// SPMCSR in the I/O space (section 18.9.1).
const SPMCSR: u16 = 0x37;
/// The registers of the EEPROM in the I/O space.
const EECR: u16 = 0x1C;
const EEDR: u16 = 0x1D;
const EEARL: u16 = 0x1E;
const EEARH: u16 = 0x1F;

const RSIG: u8 = 1 << 5;
const CTPB: u8 = 1 << 4;
const RFLB: u8 = 1 << 3;
const PGWRT: u8 = 1 << 2;
const PGERS: u8 = 1 << 1;
const SPMEN: u8 = 1 << 0;

/// The byte address of a page of 32 words that the programs leave alone.
const PAGE: u16 = 0x0800;

/// An ATtiny84A as it is shipped, but at 8 MHz, with SPM enabled and tSPM
/// pinned.
fn board() -> Board {
    Board::new(device())
        .unprogram("CKDIV8")
        .program("SELFPRGEN")
        .skip_start_up()
        .param("tSPM", T_SPM)
        .unwrap()
}

/// Point Z at the byte address `addr`.
fn z(a: &mut Asm, addr: u16) {
    a.ldi(30, addr as u8).ldi(31, (addr >> 8) as u8);
}

/// Write `bits` to SPMCSR, and SPM.
fn spm(a: &mut Asm, bits: u8) {
    a.ldi(16, bits).out(SPMCSR, 16).word(0x95E8);
}

/// Load `word` into the page buffer for the byte address `addr`.
fn load(a: &mut Asm, addr: u16, word: u16) {
    z(a, addr);
    a.ldi(24, word as u8).ldi(25, (word >> 8) as u8).movw(0, 24);
    spm(a, SPMEN);
}

/// Erase the page at `addr`, and write the buffer to it.
fn erase_and_write(a: &mut Asm, addr: u16) {
    z(a, addr);
    spm(a, PGERS | SPMEN);
    spm(a, PGWRT | SPMEN);
}

/// Read the byte `addr` of the flash, or what `bits` in SPMCSR ask for, into
/// the register `d`.
fn lpm(a: &mut Asm, d: u16, addr: u16, bits: u8) {
    z(a, addr);
    a.ldi(16, bits).out(SPMCSR, 16).word(0x9004 | d << 4);
}

/// The words of [`PAGE`] once `program` has halted.
fn page_after(board: Board, program: impl FnOnce(&mut Asm)) -> Vec<u16> {
    let mut mcu = build_for(board, |a| {
        program(a);
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    page(&mcu)
}

fn page(mcu: &Standalone) -> Vec<u16> {
    (0..32).map(|n| mcu.mem.flash_word(u32::from(PAGE) / 2 + n).unwrap()).collect()
}

/// A page that is erased but for `words`, by their number.
fn erased_but(words: &[(usize, u16)]) -> Vec<u16> {
    let mut page = vec![0xFFFF; 32];
    for &(at, word) in words {
        page[at] = word;
    }
    page
}

/// What `program` faults with.
fn fault_of(board: Board, program: impl FnOnce(&mut Asm)) -> Fault {
    let mut mcu = build_for(board, |a| {
        program(a);
        a.halt();
    });
    mcu.run(1_000_000).unwrap_err()
}

fn in_spm(what: &'static str) -> Fault {
    in_u1(PART, in_peripheral("SPM", PeripheralFault::Undefined { what }))
}

/// Section 18, alternative 1: "Fill temporary page buffer. Perform a Page
/// Erase. Perform a Page Write". SPM acts from the start of the flash.
#[test]
fn a_page_is_written_from_the_buffer_filled_before_its_erase() {
    let page = page_after(board(), |a| {
        load(a, PAGE, 0x1234);
        load(a, PAGE + 62, 0xABCD);
        erase_and_write(a, PAGE);
    });
    assert_eq!(page, erased_but(&[(0, 0x1234), (31, 0xABCD)]));
}

/// Section 18, alternative 2: the buffer is filled between the erase and the
/// write.
#[test]
fn a_page_is_written_from_the_buffer_filled_after_its_erase() {
    let page = page_after(board(), |a| {
        z(a, PAGE);
        spm(a, PGERS | SPMEN);
        load(a, PAGE + 2, 0x1234);
        z(a, PAGE);
        spm(a, PGWRT | SPMEN);
    });
    assert_eq!(page, erased_but(&[(1, 0x1234)]));
}

/// Section 18: "The SPM instruction is disabled by default but it can be
/// enabled by programming the SELFPRGEN fuse".
#[test]
fn spm_does_nothing_with_selfprgen_unprogrammed() {
    let mut mcu = build_for(board().unprogram("SELFPRGEN"), |a| {
        load(a, PAGE, 0x1234);
        erase_and_write(a, PAGE);
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
    assert_eq!(page(&mcu), erased_but(&[]));
    assert!(mcu.cycles() < 100, "{}", mcu.cycles());
}

/// Sections 18.1 and 18.3: "The CPU is halted during the Page Erase
/// operation", and the page write. Table 18-1 has tSPM for each, 32,000 cycles
/// here.
#[test]
fn the_cpu_is_halted_during_a_page_erase_and_a_page_write() {
    for bits in [PGERS | SPMEN, PGWRT | SPMEN] {
        let mut mcu = build_for(board(), |a| {
            z(a, PAGE);
            spm(a, bits);
            a.input(20, SPMCSR).halt();
        });
        let start = step_to(&mut mcu, 4);
        let took = step_to(&mut mcu, 5) - start;
        assert!((32_000..32_010).contains(&took), "{bits:#04x}: {took}");
        run_to_halt(&mut mcu);
        assert_eq!(mcu.cpu.r[20], 0, "{bits:#04x}");
    }
}

/// Section 18.1: "Other bits in the Z-pointer will be ignored" by a page erase.
#[test]
fn a_page_erase_ignores_the_word_and_the_bits_beyond_the_flash() {
    let page = page_after(board(), |a| {
        load(a, PAGE, 0x1234);
        erase_and_write(a, PAGE);
        z(a, PAGE + 0x2000 + 7);
        spm(a, PGERS | SPMEN);
    });
    assert_eq!(page, erased_but(&[]));
}

/// Section 18.3: "Other bits in the Z-pointer must be written to zero during
/// this operation".
#[test]
fn a_page_write_with_other_bits_of_z_set_faults() {
    for (addr, what) in [
        (PAGE + 2, "a page write with Z not zero below the page"),
        (PAGE + 0x2000, "a page write with Z beyond the flash"),
    ] {
        let fault = fault_of(board(), |a| {
            z(a, addr);
            spm(a, PGWRT | SPMEN);
        });
        assert_eq!(fault, in_spm(what), "{addr:#x}");
    }
}

/// Section 18.2: "it is not possible to write more than one time to each
/// address without erasing the temporary buffer".
#[test]
fn a_second_write_of_a_word_of_the_buffer_faults() {
    let fault = fault_of(board(), |a| {
        load(a, PAGE, 0x1234);
        load(a, PAGE, 0x5678);
    });
    assert_eq!(fault, in_spm("a second write of a word of the temporary page buffer"));
}

/// Section 18.2: "The temporary buffer will auto-erase after a Page Write
/// operation".
#[test]
fn a_page_write_erases_the_buffer() {
    let page = page_after(board(), |a| {
        load(a, PAGE + 64, 0x1234);
        erase_and_write(a, PAGE + 64);
        load(a, PAGE + 2, 0x5678);
        erase_and_write(a, PAGE);
    });
    assert_eq!(page, erased_but(&[(1, 0x5678)]));
}

/// Section 18.9.1: "If the CTPB bit is written while filling the temporary page
/// buffer, the temporary page buffer will be cleared". It is written with
/// SPMEN and SPM, with SPMEN, and alone.
// TODO: measure on hardware what CTPB does with SPMEN clear, and without an SPM
// after it. The datasheet does not name either as a condition.
#[test]
fn a_write_of_ctpb_erases_the_buffer() {
    let nops = |a: &mut Asm| {
        a.nop().nop().nop().nop();
    };
    for case in 0..3 {
        let page = page_after(board(), |a| {
            load(a, PAGE, 0x1234);
            load(a, PAGE + 4, 0x1234);
            match case {
                0 => spm(a, CTPB | SPMEN),
                1 => nops(a.ldi(16, CTPB | SPMEN).out(SPMCSR, 16)),
                _ => nops(a.ldi(16, CTPB).out(SPMCSR, 16)),
            }
            load(a, PAGE, 0x5678);
            erase_and_write(a, PAGE);
        });
        assert_eq!(page, erased_but(&[(0, 0x5678)]), "{case}");
    }
}

/// Section 18.2: "If the EEPROM is written in the middle of an SPM Page Load
/// operation, all data loaded will be lost". Section 18.5: the write "will
/// block all software programming to Flash" while it lasts.
#[test]
fn an_eeprom_write_loses_the_words_loaded_and_blocks_spm() {
    let page = page_after(board(), |a| {
        load(a, PAGE, 0x1234);
        a.ldi(17, 0).out(EEARL, 17).out(EEARH, 17).out(EEDR, 17);
        // EEMPE and EEPE.
        a.sbi(EECR, 2).sbi(EECR, 1);
        load(a, PAGE + 2, 0x1234);
        // SBIC EECR, EEPE.
        let wait = a.here();
        a.word(0x9900 | EECR << 3 | 1).rjmp(wait);
        load(a, PAGE + 4, 0x5678);
        erase_and_write(a, PAGE);
    });
    assert_eq!(page, erased_but(&[(2, 0x5678)]));
}

/// Section 18.9.1: bits 7 and 6 "are reserved" and "will always read as
/// zero". SPMEN reads as one for four cycles.
#[test]
fn the_reserved_bits_of_spmcsr_read_as_zero() {
    let mut mcu = build_for(board(), |a| {
        a.ldi(16, 0xC0 | SPMEN).out(SPMCSR, 16).input(20, SPMCSR);
        a.nop().nop().nop().input(21, SPMCSR).halt();
    });
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[20..22], [SPMEN, 0]);
}

/// Sections 18.6.1 and 18.6.2: the low fuse byte at 0, the lock bits at 1, the
/// extended fuse byte at 2 and the high one at 3. That needs no SELFPRGEN,
/// which section 18 has enable only SPM.
#[test]
fn lpm_reads_the_fuses_and_lock_bits_after_rflb() {
    for (board, extended) in [(board(), 0xFE), (board().unprogram("SELFPRGEN"), 0xFF)] {
        let mut mcu = build_for(board, |a| {
            for at in 0..4 {
                lpm(a, 21 + at, at, RFLB | SPMEN);
            }
            a.halt();
        });
        run_to_halt(&mut mcu);
        assert_eq!(mcu.cpu.r[21..25], [0xE2, 0xFF, extended, 0xDF]);
    }
}

/// Section 18.6.3 and tables 19-6 and 19-7: the signature 0x1E930C at 0, 2 and
/// 4, and the oscillator's calibration at 1.
#[test]
fn lpm_reads_the_imprint_table_after_rsig() {
    let mut mcu = build_for(board().calibration(0x5A), |a| {
        for (n, at) in [0, 1, 2, 4].into_iter().enumerate() {
            lpm(a, 21 + n as u16, at, RSIG | SPMEN);
        }
        a.halt();
    });
    run_to_halt(&mut mcu);
    assert_eq!(mcu.cpu.r[21..25], [0x1E, 0x5A, 0x93, 0x0C]);
}

/// Table 19-6: 3 and 5 to 0x2A are "Reserved for internal use".
#[test]
fn a_read_of_a_reserved_address_of_the_imprint_table_faults() {
    let what = "a read of a reserved address of the fuses, lock bits or signature";
    for at in [3, 5, 0x2A] {
        let fault = fault_of(board(), |a| lpm(a, 20, at, RSIG | SPMEN));
        assert_eq!(fault, in_u1(PART, ComponentFault::Undefined { what }), "{at}");
    }
}

/// Section 18.6.1: an LPM reads the lock bits "within three CPU cycles", and
/// otherwise "LPM functions normally". Where one stops and the other starts is
/// not measured.
#[test]
fn an_lpm_reads_the_fuses_only_within_three_cycles() {
    let read = |nops: usize| {
        let mut mcu = build_for(board(), |a| {
            z(a, 0);
            a.ldi(16, RFLB | SPMEN).out(SPMCSR, 16);
            for _ in 0..nops {
                a.nop();
            }
            a.word(0x9144).halt();
        });
        mcu.run(100).map(|_| mcu.cpu.r[20])
    };
    assert_eq!(read(2), Ok(0xE2));
    let late = ComponentFault::Undefined { what: super::LATE_READ };
    assert_eq!(read(3), Err(in_u1(PART, late.clone())));
    assert_eq!(read(6), Err(in_u1(PART, late)));
    // The first byte of the program: LDI r30, 0.
    assert_eq!(read(7), Ok(0xE0));
}

/// Section 18.9.1 describes RFLB and RSIG for an LPM only.
#[test]
fn an_spm_after_rflb_or_rsig_faults() {
    for bits in [RFLB, RSIG] {
        let fault = fault_of(board(), |a| spm(a, bits | SPMEN));
        assert_eq!(fault, in_spm("an SPM after a write of SPMCSR with RFLB or RSIG"));
    }
}

/// Section 18.9.1 describes each command bit alone with SPMEN.
#[test]
fn a_write_of_two_commands_to_spmcsr_faults() {
    let fault = fault_of(board(), |a| spm(a, PGWRT | PGERS | SPMEN));
    assert_eq!(fault, in_spm("a write of SPMCSR with SPMEN and more than one command"));
}
