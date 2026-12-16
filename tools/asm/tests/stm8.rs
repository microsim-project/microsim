//! `stm8_asm!` against the opcodes of the STM8 CPU programming manual.

use microsim_asm::stm8_asm;
use microsim_loader::parse_ihex;

/// The bytes of a program, which has to be one segment at `base`.
fn bytes_at(hex: &str, base: u32) -> Vec<u8> {
    let segments = parse_ihex(hex).unwrap();
    assert_eq!(segments.len(), 1, "the program is one segment");
    assert_eq!(segments[0].addr, base, "the program starts at the base");
    segments[0].data.clone()
}

/// LD A,#byte is A6, LD longmem,A is C7 and LDW X,#word is AE, with the
/// most significant byte first.
///
/// PM0044 rev 3 section 7.4, LD and LDW.
#[test]
fn stm8_asm_gives_intel_hex_of_the_program() {
    let hex = stm8_asm!(
        "
            ld a, #0x2A
            ld 0x5005, a
            ldw x, #0x1234
        "
    );
    assert_eq!(bytes_at(hex, 0x8000), [0xA6, 0x2A, 0xC7, 0x50, 0x05, 0xAE, 0x12, 0x34]);
}

/// A vector is INT, 0x82, and the 24-bit address of its routine. The table
/// is at 0x8000.
///
/// PM0044 rev 3 section 4.1, and section 7.4, INT.
#[test]
fn a_program_at_the_default_base_starts_with_its_vectors() {
    let hex = stm8_asm!(
        "
            int start
        start:
            nop
        "
    );
    assert_eq!(bytes_at(hex, 0x8000), [0x82, 0x00, 0x80, 0x04, 0x9D]);
}

/// An address under 0x100 is short direct, B6, and one above long direct,
/// C6.
///
/// PM0044 rev 3 section 7.4, LD.
#[test]
fn an_address_under_0x100_takes_the_short_form() {
    let hex = stm8_asm!(
        "
            ld a, 0x0010
            ld a, 0x1000
        "
    );
    assert_eq!(bytes_at(hex, 0x8000), [0xB6, 0x10, 0xC6, 0x10, 0x00]);
}

/// JRA is 20 and an offset from the address after it, so `jra .`, to
/// itself, is 20 FE.
///
/// PM0044 rev 3 section 7.4, JRA.
#[test]
fn the_dot_is_the_address_of_the_instruction() {
    let hex = stm8_asm!("jra .");
    assert_eq!(bytes_at(hex, 0x8000), [0x20, 0xFE]);
}

/// JP longmem is CC, with the address most significant byte first.
///
/// PM0044 rev 3 section 7.4, JP.
#[test]
fn the_base_option_moves_the_program() {
    let hex = stm8_asm!(
        base = "0x9000",
        "
        here:
            jp here
        "
    );
    assert_eq!(bytes_at(hex, 0x9000), [0xCC, 0x90, 0x00]);
}
