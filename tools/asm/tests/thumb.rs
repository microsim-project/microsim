//! `thumb_asm!` against the encodings of the ARMv6-M Architecture Reference
//! Manual, DDI 0419E.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, Segment, elf_parse};

/// The program's flash at 0x0800_0000, as halfwords.
fn halfwords(elf: &[u8]) -> Vec<u16> {
    let segments = elf_parse(elf, EM_ARM).unwrap();
    let flash: Vec<&Segment> = segments.iter().filter(|s| !s.data.is_empty()).collect();
    assert_eq!(flash.len(), 1, "one segment of code");
    assert_eq!(flash[0].addr, 0x0800_0000, "linked at the start of flash");
    flash[0].data.chunks(2).map(|h| u16::from_le_bytes([h[0], h[1]])).collect()
}

/// MOVS is `00100 Rd imm8` and BX is `010001110 Rm 000`, DDI 0419E sections
/// A6.7.39 and A6.7.15.
#[test]
fn thumb_asm_gives_an_elf_file_linked_at_the_start_of_flash() {
    let elf = thumb_asm!(
        "
        movs r0, #1
        bx lr
        "
    );
    assert_eq!(halfwords(elf), [0x2001, 0x4770]);
}

/// B to itself is encoding T2, `11100 imm11`, with an offset of -4 from the
/// PC, which is the instruction's address plus 4. DDI 0419E section A6.7.10.
#[test]
fn a_dot_in_an_operand_is_the_address_of_the_instruction() {
    let elf = thumb_asm!("b .");
    assert_eq!(halfwords(elf), [0xE7FE]);
}

/// A vector table holds the addresses of Thumb code with bit 0 set.
#[test]
fn a_thumb_func_label_in_data_has_bit_0_set() {
    let elf = thumb_asm!(
        "
            .word reset
            .thumb_func
        reset:
            bx lr
        "
    );
    assert_eq!(halfwords(elf), [0x0005, 0x0800, 0x4770]);
}

/// gas assembles `nop` for ARMv6-M as `mov r8, r8`, an encoding of MOV
/// (register), DDI 0419E section A6.7.40. The NOP hint of section A6.7.47
/// takes `.inst.n`.
#[test]
fn nop_is_mov_r8_r8_and_the_hint_takes_inst() {
    let elf = thumb_asm!(
        "
        nop
        .inst.n 0xbf00
        "
    );
    assert_eq!(halfwords(elf), [0x46C0, 0xBF00]);
}

/// LDR (literal) works from the PC rounded down to a word, so it needs a
/// word-aligned section, and gas pads that to a whole word with `mov r8,
/// r8`. `01001 Rt imm8`, DDI 0419E section A6.7.27.
#[test]
fn a_pc_relative_load_needs_a_word_aligned_section() {
    let elf = thumb_asm!(
        "
        .p2align 2
        ldr r0, [pc, #0]
        "
    );
    assert_eq!(halfwords(elf), [0x4800, 0x46C0]);
}

/// MOVW is not in ARMv6-M, but the Cortex-M3 has it, as a 32-bit
/// instruction.
#[test]
fn the_cpu_option_chooses_the_core() {
    let elf = thumb_asm!(cpu = "cortex-m3", "movw r0, #0x1234");
    assert_eq!(halfwords(elf).len(), 2);
}

/// The literal is the address of the label, which is that of the program.
#[test]
fn the_base_option_chooses_the_address() {
    let elf = thumb_asm!(base = "0x1000", "start: .word start");
    let segments = elf_parse(elf, EM_ARM).unwrap();
    let flash: Vec<&Segment> = segments.iter().filter(|s| !s.data.is_empty()).collect();
    assert_eq!((flash.len(), flash[0].addr), (1, 0x1000));
    assert_eq!(flash[0].data, 0x1000u32.to_le_bytes());
}
