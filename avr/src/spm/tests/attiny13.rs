//! Self-programming on the ATtiny13A where it differs from the ATtiny84A's,
//! from DS40002307A chapter 16.

use microsim_core::{Fault, PeripheralFault};

use super::T_SPM;
use crate::asm::Asm;
use crate::attiny13a::{PART, device};
use crate::chip::Stop;
use crate::testing::{Board, build_for, in_peripheral, in_u1};

/// SPMCSR in the I/O space (section 16.9.1).
const SPMCSR: u16 = 0x37;

const CTPB: u8 = 1 << 4;
const RFLB: u8 = 1 << 3;
const PGWRT: u8 = 1 << 2;
const PGERS: u8 = 1 << 1;
const SELFPRGEN: u8 = 1 << 0;

/// The byte address of a page of 16 words that the programs leave alone.
const PAGE: u16 = 0x03C0;

/// An ATtiny13A as it is shipped, but at 9.6 MHz, with SPM enabled and tSPM
/// pinned.
fn board() -> Board {
    Board::new(device())
        .unprogram("CKDIV8")
        .program("SELFPRGEN")
        .skip_start_up()
        .param("tSPM", T_SPM)
        .unwrap()
}

/// Load `word` into the page buffer for the byte address `addr`, or do with it
/// what `bits` of SPMCSR say.
fn spm(a: &mut Asm, addr: u16, word: u8, bits: u8) {
    a.ldi(30, addr as u8).ldi(31, (addr >> 8) as u8).ldi(24, word).ldi(25, 0).movw(0, 24);
    a.ldi(16, bits).out(SPMCSR, 16).word(0x95E8);
}

/// The words of [`PAGE`] and of the one after it once `program` has halted, or
/// its fault.
fn pages_after(program: impl FnOnce(&mut Asm)) -> Result<Vec<u16>, Fault> {
    let mut mcu = build_for(board(), |a| {
        program(a);
        a.halt();
    });
    assert_eq!(mcu.run(1_000_000)?, Stop::Halted);
    let first = u32::from(PAGE) / 2;
    Ok((first..first + 32).map(|at| mcu.mem.flash_word(at).unwrap()).collect())
}

/// Two pages that are erased but for `words`, by their number.
fn erased_but(words: &[(usize, u16)]) -> Vec<u16> {
    let mut pages = vec![0xFFFF; 32];
    for &(at, word) in words {
        pages[at] = word;
    }
    pages
}

fn undefined(what: &'static str) -> Fault {
    in_u1(PART, in_peripheral("SPM", PeripheralFault::Undefined { what }))
}

/// Table 17-5: a page has 16 words, which PCWORD counts in Z4:1.
#[test]
fn a_page_has_16_words() {
    let pages = pages_after(|a| {
        spm(a, PAGE, 0x11, SELFPRGEN);
        spm(a, PAGE + 30, 0x22, SELFPRGEN);
        spm(a, PAGE, 0, PGERS | SELFPRGEN);
        spm(a, PAGE, 0, PGWRT | SELFPRGEN);
    });
    assert_eq!(pages, Ok(erased_but(&[(0, 0x11), (15, 0x22)])));
}

/// Sections 16.6.1 and 16.6.2: with RFLB an LPM reads the low fuse byte at 0,
/// the lock bits at 1 and the high fuse byte at 3.
#[test]
fn lpm_reads_the_fuses_and_lock_bits_after_rflb() {
    let mut mcu = build_for(board(), |a| {
        for (register, at) in [(21, 0), (22, 1), (23, 3)] {
            a.ldi(30, at).ldi(31, 0).ldi(16, RFLB | SELFPRGEN).out(SPMCSR, 16);
            a.word(0x9004 | register << 4);
        }
        a.halt();
    });
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[21..24], [0x7A, 0xFF, 0xEF]);
}

/// Section 16.6 has no extended fuse byte, and nothing at 2.
#[test]
fn a_read_of_the_missing_extended_fuse_byte_faults() {
    let mut mcu = build_for(board(), |a| {
        a.ldi(30, 2).ldi(31, 0).ldi(16, RFLB | SELFPRGEN).out(SPMCSR, 16).word(0x9004).halt();
    });
    let fault = format!("{:?}", mcu.run(100).unwrap_err());
    assert!(fault.contains("a reserved address of the fuses, lock bits or signature"), "{fault}");
}

/// Section 16.9.1: "Writing any other combination than “10001”, “01001”,
/// “00101”, “00011” or “00001” in the lower five bits will have no effect." So
/// the SPM after it does nothing, and the page buffer keeps its words.
#[test]
fn other_combinations_of_spmcsrs_bits_have_no_effect() {
    let others = [0, PGERS, PGWRT, RFLB, PGERS | PGWRT | SELFPRGEN, RFLB | PGERS | SELFPRGEN];
    for bits in others {
        let pages = pages_after(|a| {
            spm(a, PAGE, 0x11, SELFPRGEN);
            spm(a, PAGE, 0x22, bits);
            spm(a, PAGE, 0, PGWRT | SELFPRGEN);
        });
        assert_eq!(pages, Ok(erased_but(&[(0, 0x11)])), "{bits:#07b}");
    }
}

/// Section 16.9.1: "If the CTPB bit is written while filling the temporary page
/// buffer, the temporary page buffer will be cleared and the data will be
/// lost."
#[test]
fn ctpb_with_selfprgen_clears_the_page_buffer() {
    let pages = pages_after(|a| {
        spm(a, PAGE, 0x11, SELFPRGEN);
        spm(a, PAGE, 0, CTPB | SELFPRGEN);
        spm(a, PAGE + 2, 0x22, SELFPRGEN);
        spm(a, PAGE, 0, PGWRT | SELFPRGEN);
    });
    assert_eq!(pages, Ok(erased_but(&[(1, 0x22)])));
}

/// Section 16.9.1 has a write of CTPB clear the buffer, without a condition,
/// and every combination with it but "10001" have no effect.
// TODO: measure on hardware what CTPB does with SELFPRGEN clear.
#[test]
fn ctpb_in_another_combination_faults() {
    let fault = undefined("a write of SPMCSR with CTPB and not SELFPRGEN alone");
    for bits in [CTPB, CTPB | PGWRT | SELFPRGEN] {
        assert_eq!(pages_after(|a| spm(a, PAGE, 0, bits)), Err(fault.clone()), "{bits:#07b}");
    }
}

/// Section 16.9.1: bits 7 to 5 "are reserved bits in the ATtiny13A". Bit 5 is
/// RSIG on other chips, whose programs would read the flash here and not the
/// signature.
#[test]
fn a_write_of_rsig_faults() {
    let pages = pages_after(|a| spm(a, 0, 0, 1 << 5 | SELFPRGEN));
    assert_eq!(pages, Err(undefined("a write of a reserved bit of SPMCSR")));
}
