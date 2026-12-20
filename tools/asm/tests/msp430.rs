//! `msp430_asm!` against the encodings of the MSP430F2xx, MSP430G2xx family
//! user's guide, SLAU144K.

use microsim_asm::msp430_asm;
use microsim_loader::{EM_MSP430, Segment, parse_elf};

/// The segments of the program that hold anything.
fn segments(elf: &[u8]) -> Vec<Segment> {
    parse_elf(elf, EM_MSP430).unwrap().into_iter().filter(|s| !s.data.is_empty()).collect()
}

/// The words of the segment at `addr`.
fn words_at(elf: &[u8], addr: u32) -> Vec<u16> {
    let segments = segments(elf);
    let segment = segments.iter().find(|s| s.addr == addr).expect("a segment there");
    segment.data.chunks(2).map(|w| u16::from_le_bytes([w[0], w[1]])).collect()
}

/// The word at `addr`, in whichever segment has it.
fn word(elf: &[u8], addr: u32) -> u16 {
    let segments = segments(elf);
    let segment = segments
        .iter()
        .find(|s| (s.addr..s.addr + s.data.len() as u32).contains(&addr))
        .expect("a segment with the address");
    let at = (addr - segment.addr) as usize;
    u16::from_le_bytes([segment.data[at], segment.data[at + 1]])
}

/// The program goes at 0C000h, the start of the MSP430G2553's flash, and
/// the reset vector at 0FFFEh points to it.
///
/// MOV X(Rn),Y(Rm) is 4596h for MOV 2(R5),6(R6), with X and Y in the words
/// after it. SLAU144K section 3.3.2, table 3-5, and section 2.1.2.
#[test]
fn msp430_asm_links_at_the_base_and_points_the_reset_vector_there() {
    let elf = msp430_asm!("mov 2(r5), 6(r6)");
    assert_eq!(words_at(elf, 0xC000), [0x4596, 0x0002, 0x0006]);
    assert_eq!(words_at(elf, 0xFFFE), [0xC000]);
}

/// The base can move.
#[test]
fn msp430_asm_takes_a_base() {
    let elf = msp430_asm!(base = "0xe000", "mov &0xf016, &0x1114");
    // MOV &EDE,&TONI is 4292h. SLAU144K section 3.3.4, table 3-7.
    assert_eq!(words_at(elf, 0xE000), [0x4292, 0xF016, 0x1114]);
    assert_eq!(words_at(elf, 0xFFFE), [0xE000]);
}

/// gas takes #1 from the constant generator: R3 with As = 01, without a
/// word after the instruction. SLAU144K section 3.2.4, table 3-2.
#[test]
fn msp430_asm_uses_the_constant_generator() {
    let elf = msp430_asm!("mov #1, r5");
    assert_eq!(words_at(elf, 0xC000), [0x4315]);
}

/// A dot in an operand is the address of the instruction, so `jmp .` has
/// an offset of -1 word. SLAU144K section 3.4.3.
#[test]
fn a_dot_in_an_operand_is_the_address_of_the_instruction() {
    let elf = msp430_asm!("jmp .");
    assert_eq!(words_at(elf, 0xC000), [0x3FFF]);
}

/// The section `.vectors` starts at vector 0, 0FFC0h, so vector 26, the
/// watchdog timer's, is at offset 52. SLAU144K section 2.2.4, table 2-1.
#[test]
fn the_vectors_section_starts_at_vector_0() {
    let elf = msp430_asm!(
        "
        jmp .
    handler:
        reti
        .section .vectors, \"a\"
        .org 2 * 26
        .word handler
        "
    );
    // RETI is 1300h. SLAU144K figure 3-12.
    assert_eq!(words_at(elf, 0xC000), [0x3FFF, 0x1300]);
    assert_eq!(word(elf, 0xFFF4), 0xC002);
}

/// The base can be anywhere below the vectors, such as at 4000h, where the
/// largest MSP430G2xx's flash starts.
#[test]
fn msp430_asm_takes_a_base_low_in_memory() {
    let elf = msp430_asm!(base = "0x4000", "jmp .");
    assert_eq!(words_at(elf, 0x4000), [0x3FFF]);
    assert_eq!(words_at(elf, 0xFFFE), [0x4000]);
}

/// `.org` reaches vector 0, at 0FFC0h. SLAU144K section 2.2.4, table 2-1.
#[test]
fn the_vectors_section_reaches_vector_0() {
    let elf = msp430_asm!(
        "
        jmp .
    handler:
        reti
        .section .vectors, \"a\"
        .word handler
        "
    );
    assert_eq!(word(elf, 0xFFC0), 0xC002);
}

/// gas does not ask for a NOP after EINT: tests change GIE on purpose.
#[test]
fn eint_needs_no_nop_after_it() {
    let elf = msp430_asm!("eint\n jmp .");
    // EINT is BIS #8,SR: D232h. SLAU144K section 3.4.6.20.
    assert_eq!(words_at(elf, 0xC000), [0xD232, 0x3FFF]);
}
