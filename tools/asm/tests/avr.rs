//! `avr_asm!` against the encodings of the AVR Instruction Set Manual.

use microsim_asm::avr_asm;
use microsim_loader::{EM_AVR, Segment, parse_elf};

/// The program's flash, as 16-bit words.
fn words(elf: &[u8]) -> Vec<u16> {
    let segments = parse_elf(elf, EM_AVR).unwrap();
    let flash: Vec<&Segment> = segments.iter().filter(|s| !s.data.is_empty()).collect();
    assert_eq!(flash.len(), 1, "one segment of code");
    assert_eq!(flash[0].addr, 0, "linked at address zero");
    flash[0].data.chunks(2).map(|w| u16::from_le_bytes([w[0], w[1]])).collect()
}

/// LDI is `1110 KKKK dddd KKKK` with d counted from r16, and RJMP to itself
/// is an offset of -1. DS40002198B sections 6.69 and 6.90.
#[test]
fn avr_asm_gives_an_elf_file_of_the_program() {
    let elf = avr_asm!(
        "
            ldi r16, 0x2A
        done:
            rjmp done
        "
    );
    assert_eq!(words(elf), [0xE20A, 0xCFFF]);
}

/// PORTB is I/O address 0x05 and CLKPR has only the data address 0x61,
/// DS40002061B section 36. OUT is `1011 1AAr rrrr AAAA` and STS is
/// `1001 001d dddd 0000` followed by the address, DS40002198B sections 6.84
/// and 6.117.
#[test]
fn register_names_give_the_address_the_instruction_takes() {
    let elf = avr_asm!(
        "
        out PORTB, r16
        sts CLKPR, r16
        "
    );
    assert_eq!(words(elf), [0xB905, 0x9300, 0x0061]);
}

/// The chip decides the register addresses: PORTB is elsewhere on the
/// ATtiny13.
#[test]
fn the_mcu_option_chooses_the_chip() {
    let mega = avr_asm!("out PORTB, r16");
    let tiny = avr_asm!(mcu = "attiny13", "out PORTB, r16");
    assert_ne!(words(mega), words(tiny));
}

/// In an operand, `.` is the address after the instruction, as avr-gcc's
/// listings show it. `rjmp .` goes on to the next instruction.
#[test]
fn a_dot_in_an_operand_is_the_address_after_the_instruction() {
    let elf = avr_asm!(
        "
        rjmp .
        rjmp .-2
        "
    );
    assert_eq!(words(elf), [0xC000, 0xCFFF]);
}

/// Labels, directives and comments are the assembler's own.
#[test]
fn the_assembler_handles_labels_and_directives() {
    let elf = avr_asm!(
        "
        ; a comment
        loop:
            rjmp loop
        .rept 2
            nop
        .endr
        .word 0xBEEF
        "
    );
    assert_eq!(words(elf), [0xCFFF, 0x0000, 0x0000, 0xBEEF]);
}
