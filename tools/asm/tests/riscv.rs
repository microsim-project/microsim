//! `riscv_asm!` against the encodings of the RISC-V unprivileged ISA manual,
//! version 20191213.

use microsim_asm::riscv_asm;
use microsim_loader::{EM_RISCV, Segment, elf_parse};

/// The program's flash at 0x0000_0000, as bytes.
fn code(elf: &[u8]) -> Vec<u8> {
    let segments = elf_parse(elf, EM_RISCV).unwrap();
    let flash: Vec<&Segment> = segments.iter().filter(|s| !s.data.is_empty()).collect();
    assert_eq!(flash.len(), 1, "one segment of code");
    assert_eq!(flash[0].addr, 0x0000_0000, "linked at the start of flash");
    flash[0].data.clone()
}

/// The program's flash as 32-bit instructions.
fn words(elf: &[u8]) -> Vec<u32> {
    code(elf).chunks(4).map(|w| u32::from_le_bytes([w[0], w[1], w[2], w[3]])).collect()
}

/// The program's flash as halfwords, for compressed instructions.
fn halfwords(elf: &[u8]) -> Vec<u16> {
    code(elf).chunks(2).map(|h| u16::from_le_bytes([h[0], h[1]])).collect()
}

/// The program is in an ELF file, linked at the start of flash.
///
/// ADDI is the I-type `imm[11:0] rs1 000 rd 0010011`, and JALR is
/// `offset[11:0] rs1 000 rd 1100111`. RISC-V unprivileged ISA 20191213,
/// sections 2.4 and 2.5.
#[test]
fn riscv_asm_gives_an_elf_file_linked_at_the_start_of_flash() {
    let elf = riscv_asm!(
        march = "rv32i",
        "
        addi a0, zero, 1
        jalr zero, 0(ra)
        "
    );
    assert_eq!(words(elf), [0x0010_0513, 0x0000_8067]);
}

/// A dot in an operand is the address of the instruction.
///
/// JAL to itself has an offset of zero: `imm[20|10:1|11|19:12] rd 1101111`
/// with every immediate bit clear. RISC-V unprivileged ISA 20191213, section
/// 2.5.
#[test]
fn a_dot_in_an_operand_is_the_address_of_the_instruction() {
    let elf = riscv_asm!(march = "rv32i", "jal zero, .");
    assert_eq!(words(elf), [0x0000_006F]);
}

/// gas compresses what it can, until `.option norvc`.
///
/// C.ADDI is the CI format `000 nzimm[5] rd nzimm[4:0] 01`. RISC-V
/// unprivileged ISA 20191213, section 16.5.
#[test]
fn gas_compresses_what_it_can_unless_told_not_to() {
    let elf = riscv_asm!(
        "
        addi a0, a0, 1
        .option norvc
        addi a0, a0, 1
        "
    );
    assert_eq!(halfwords(elf), [0x0505, 0x0513, 0x0015]);
}

/// The linker does not relax CALL into JAL.
///
/// CALL stays AUIPC, `imm[31:12] rd 0010111`, and JALR. RISC-V unprivileged
/// ISA 20191213, sections 2.4 and 2.5.
#[test]
fn call_is_not_relaxed() {
    let elf = riscv_asm!(
        march = "rv32i",
        "
            call target
        target:
            jal zero, .
        "
    );
    assert_eq!(words(elf), [0x0000_0097, 0x0080_80E7, 0x0000_006F]);
}

/// The default takes every extension of the RP2350's Hazard3.
///
/// Here SH1ADD from Zba, PACK from Zbkb and CM.PUSH from Zcmp, the last one
/// 16 bits long. RP2350 datasheet f6dffdf503a8, section 3.8.1.2, gives the
/// -march.
#[test]
fn the_default_is_the_rp2350s_set_of_extensions() {
    let elf = riscv_asm!(
        "
        sh1add a0, a1, a2
        pack a0, a1, a2
        cm.push {ra, s0}, -16
        "
    );
    assert_eq!(code(elf).len(), 4 + 4 + 2);
}

/// `base` is the address the program is linked at, which absolute addresses
/// in it follow.
#[test]
fn a_program_is_linked_at_its_base() {
    let elf = riscv_asm!(march = "rv32i", base = "0x08000000", "here: .word here");
    let segments = elf_parse(elf, EM_RISCV).unwrap();
    let flash: Vec<&Segment> = segments.iter().filter(|s| !s.data.is_empty()).collect();
    assert_eq!(flash.len(), 1, "one segment of code");
    assert_eq!(flash[0].addr, 0x0800_0000);
    assert_eq!(flash[0].data, 0x0800_0000_u32.to_le_bytes());
}

/// RV32E takes the ABI ilp32e, without which GCC refuses it.
///
/// C.ADDI is the CI format `000 nzimm[5] rd nzimm[4:0] 01`. RISC-V
/// unprivileged ISA 20191213, section 16.5.
#[test]
fn rv32e_assembles_with_its_own_abi() {
    let elf = riscv_asm!(march = "rv32ec", "addi a5, a5, 1");
    assert_eq!(halfwords(elf), [0x0785]);
}
