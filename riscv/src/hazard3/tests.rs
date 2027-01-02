//! Unit tests of the core on the bare machine: what instructions do, how
//! long they take, and what stops the run.
//!
//! Programs are written with `riscv_asm!` for RV32I, and RV32IM where they
//! multiply or divide, so that gas compresses nothing, unless a test is
//! about another extension.

use microsim_asm::riscv_asm;
use microsim_core::ComponentFault;
use microsim_loader::{EM_RISCV, elf_parse};

use super::bare::{Machine, RAM_BASE, Stop};
use super::compressed::expand;
use super::{Answer, Bus, Config, Cpu, Cycles, Exclusive, Progress};
use crate::Size;

const RA: usize = 1;
const SP: usize = 2;
const T0: usize = 5;
const T1: usize = 6;
const T2: usize = 7;
const S0: usize = 8;
const S1: usize = 9;
const T3: usize = 28;
const T4: usize = 29;
const T5: usize = 30;
const T6: usize = 31;
const A0: usize = 10;
const A1: usize = 11;
const A2: usize = 12;
const A3: usize = 13;
const A4: usize = 14;
const A5: usize = 15;
const A6: usize = 16;
const A7: usize = 17;

/// `j .`, which ends every test program: 32 bits for RV32I.
const HALT: u32 = 0x0000_006F;

/// A core that starts at 0, with mtvec at 0x7ffc as after reset on the
/// RP2350.
const CONFIG: Config =
    Config { reset_vector: 0, mtvec_reset: 0x7FFC, hart_id: 0, irqs: 52, power_up: None };

/// `j .` as gas compresses it, `c.j .`.
const HALT_COMPRESSED: u16 = 0xA001;

/// The most instructions a test program runs.
const MAX_STEPS: usize = 10_000;

/// Whether the instruction at the machine's PC is the `j .` that ends the
/// program.
fn halted(machine: &Machine) -> bool {
    let pc = machine.cpu.pc;
    machine.mem.peek(pc, Size::Word) == Some(HALT)
        || machine.mem.peek(pc, Size::Half) == Some(u32::from(HALT_COMPRESSED))
}

/// A machine with the program in flash, reset and ready.
fn machine(elf: &[u8]) -> Machine {
    let segments = elf_parse(elf, EM_RISCV).unwrap();
    let mut machine = Machine::new();
    machine.load(&segments).unwrap();
    machine.reset();
    machine
}

/// The machine after it ran the program to its end.
fn run(elf: &[u8]) -> Machine {
    let mut machine = machine(elf);
    assert_eq!(machine.run(MAX_STEPS as u64).unwrap(), Stop::Halted);
    machine
}

/// Run to the `j .` that ends the program, and return the address of each
/// instruction executed and the cycles it took.
fn trace(elf: &[u8]) -> Vec<(u32, Cycles)> {
    let mut machine = machine(elf);
    let mut trace = Vec::new();
    while !halted(&machine) {
        assert!(trace.len() < MAX_STEPS, "the program did not reach its end");
        let at = machine.cpu.pc;
        trace.push((at, machine.step().unwrap()));
    }
    trace
}

/// The cycles each instruction took, run to the `j .` at the end.
fn cycles(elf: &[u8]) -> Vec<Cycles> {
    trace(elf).into_iter().map(|(_, cycles)| cycles).collect()
}

/// The fault the program stops with.
fn fault(elf: &[u8]) -> ComponentFault {
    let mut machine = machine(elf);
    for _ in 0..MAX_STEPS {
        if let Err(fault) = machine.step() {
            return fault;
        }
    }
    panic!("the program ran without a fault");
}

// ---- reset ----

/// Reset clears every register and starts at the reset vector.
///
/// RP2350 datasheet f6dffdf503a8, table 387: RESET_REGFILE is 1.
#[test]
fn reset_clears_the_registers_and_starts_at_the_reset_vector() {
    let mut machine = run(riscv_asm!(
        march = "rv32i",
        "
        addi a0, zero, 5
        j .
        "
    ));
    let before = machine.cycles();
    machine.reset();
    assert!((0..32).all(|n| machine.cpu.x(n) == 0));
    assert_eq!(machine.cpu.pc, 0);
    assert_eq!(machine.cycles(), before, "time does not go back");
}

// ---- integer instructions ----

/// Addition and subtraction ignore overflow, keeping the low 32 bits.
///
/// RISC-V unprivileged ISA 20191213, section 2.4.
#[test]
fn addition_and_subtraction_wrap_around() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        addi a0, zero, -1
        addi a1, a0, 1
        lui a2, 0x80000
        addi a3, a2, -1
        sub a4, a2, a0
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A1), 0);
    assert_eq!(machine.cpu.x(A3), 0x7FFF_FFFF);
    assert_eq!(machine.cpu.x(A4), 0x8000_0001);
}

/// SLT and SLTI compare as signed numbers, SLTU and SLTIU as unsigned
/// ones, with the immediate sign-extended first.
///
/// RISC-V unprivileged ISA 20191213, section 2.4.
#[test]
fn set_less_than_compares_signed_or_unsigned() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        addi a0, zero, -1
        slt t0, a0, zero
        sltu t1, a0, zero
        slti t2, a0, 0
        sltiu a1, zero, -1
        sltiu a2, a0, 1
        j .
        "
    ));
    assert_eq!(machine.cpu.x(T0), 1);
    assert_eq!(machine.cpu.x(T1), 0);
    assert_eq!(machine.cpu.x(T2), 1);
    assert_eq!(machine.cpu.x(A1), 1, "0 is below 0xFFFF_FFFF");
    assert_eq!(machine.cpu.x(A2), 0);
}

/// ANDI, ORI and XORI take the immediate sign-extended, and AND, OR and
/// XOR take a register.
///
/// RISC-V unprivileged ISA 20191213, section 2.4.
#[test]
fn logical_operations_take_a_sign_extended_immediate() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        addi a0, zero, 0xF0
        xori a1, a0, -1
        ori a2, a0, -0x800
        andi a3, a1, 0x7FF
        and a4, a1, a2
        or a5, a0, a3
        xor a6, a2, a1
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A1), 0xFFFF_FF0F);
    assert_eq!(machine.cpu.x(A2), 0xFFFF_F8F0);
    assert_eq!(machine.cpu.x(A3), 0x0000_070F);
    assert_eq!(machine.cpu.x(A4), 0xFFFF_F800);
    assert_eq!(machine.cpu.x(A5), 0x0000_07FF);
    assert_eq!(machine.cpu.x(A6), 0x0000_07FF);
}

/// Shifts by a register take the amount from its low five bits.
///
/// SRA and SRAI copy the sign bit in, SRL and SRLI zeros. RISC-V unprivileged
/// ISA 20191213, section 2.4.
#[test]
fn shifts_take_the_low_five_bits_of_the_amount() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        addi a0, zero, -16
        addi a1, zero, 33
        sll a2, a0, a1
        srl a3, a0, a1
        sra a4, a0, a1
        srai a5, a0, 4
        srli a6, a0, 28
        slli a7, a0, 31
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 0xFFFF_FFE0);
    assert_eq!(machine.cpu.x(A3), 0x7FFF_FFF8);
    assert_eq!(machine.cpu.x(A4), 0xFFFF_FFF8);
    assert_eq!(machine.cpu.x(A5), 0xFFFF_FFFF);
    assert_eq!(machine.cpu.x(A6), 0x0000_000F);
    assert_eq!(machine.cpu.x(A7), 0);
}

/// x0 reads as zero, and what is written to it is lost.
///
/// RISC-V unprivileged ISA 20191213, section 2.1.
#[test]
fn x0_reads_as_zero_and_ignores_writes() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        addi zero, zero, 5
        lui zero, 0x12345
        add a0, zero, zero
        j .
        "
    ));
    assert_eq!(machine.cpu.x(0), 0);
    assert_eq!(machine.cpu.x(A0), 0);
}

/// LUI sets the upper 20 bits and AUIPC adds them to its own address.
///
/// LUI clears the lower 12 bits. RISC-V unprivileged ISA 20191213, section 2.4.
#[test]
fn lui_and_auipc_build_upper_immediates() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        lui a0, 0x12345
        auipc a1, 0x1
        auipc a2, 0
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x1234_5000);
    assert_eq!(machine.cpu.x(A1), 0x0000_1004);
    assert_eq!(machine.cpu.x(A2), 0x0000_0008);
}

// ---- control transfer ----

/// JAL writes the address of the next instruction to rd and jumps.
///
/// RISC-V unprivileged ISA 20191213, section 2.5.
#[test]
fn jal_links_the_next_address_and_jumps() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
            jal ra, target
            addi a0, zero, 1
        target:
            addi a1, zero, 2
            j .
        "
    ));
    assert_eq!(machine.cpu.x(RA), 4);
    assert_eq!(machine.cpu.x(A0), 0, "skipped");
    assert_eq!(machine.cpu.x(A1), 2);
}

/// JALR clears bit 0 of the target, and takes rs1 before it writes rd,
/// even where they are the same register.
///
/// RISC-V unprivileged ISA 20191213, section 2.5.
#[test]
fn jalr_clears_bit_0_of_the_target_and_reads_rs1_before_writing_rd() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        addi ra, zero, 13
        jalr ra, 0(ra)
        addi a0, zero, 1
        addi a1, zero, 2
        j .
        "
    ));
    assert_eq!(machine.cpu.x(RA), 8);
    assert_eq!(machine.cpu.x(A0), 0, "skipped");
    assert_eq!(machine.cpu.x(A1), 2);
}

/// BLT and BGE compare as signed numbers, BLTU and BGEU as unsigned ones.
///
/// Each branch skips an ORI when it is taken, so A2 collects a bit for
/// each branch not taken. RISC-V unprivileged ISA 20191213, section 2.5.
#[test]
fn branches_compare_as_signed_or_unsigned() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
            addi a0, zero, -1
            addi a1, zero, 1
            blt a0, a1, 1f
            ori a2, a2, 1
        1:  bltu a0, a1, 2f
            ori a2, a2, 2
        2:  bge a1, a0, 3f
            ori a2, a2, 4
        3:  bgeu a1, a0, 4f
            ori a2, a2, 8
        4:  beq a0, a0, 5f
            ori a2, a2, 16
        5:  bne a0, a0, 6f
            ori a2, a2, 32
        6:  j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 2 | 8 | 32);
}

// ---- loads and stores ----

/// Memory is little-endian: a word's least significant byte is at its
/// lowest address.
///
/// The example of RP2350 datasheet f6dffdf503a8, section 3.8.2.1.
#[test]
fn memory_is_little_endian() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        lui a0, 0x0d0c1
        addi a0, a0, -0x4f6
        lui a4, 0x20000
        sw a0, 0(a4)
        lbu a0, 0(a4)
        lbu a1, 1(a4)
        lbu a2, 2(a4)
        lbu a3, 3(a4)
        j .
        "
    ));
    assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(0x0d0c_0b0a));
    let bytes = [A0, A1, A2, A3].map(|reg| machine.cpu.x(reg));
    assert_eq!(bytes, [0x0a, 0x0b, 0x0c, 0x0d]);
}

/// LB and LH sign-extend, LBU and LHU zero-extend, and SB and SH store
/// the low bits of rs2.
///
/// RISC-V unprivileged ISA 20191213, section 2.6.
#[test]
fn loads_extend_and_stores_take_the_low_bits() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        lui a4, 0x20000
        addi a0, zero, -16
        sh a0, 0(a4)
        lb a1, 0(a4)
        lbu a2, 0(a4)
        lh a3, 0(a4)
        lhu a5, 0(a4)
        lw a6, 0(a4)
        sb zero, 1(a4)
        lw a7, 0(a4)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A1), 0xFFFF_FFF0);
    assert_eq!(machine.cpu.x(A2), 0x0000_00F0);
    assert_eq!(machine.cpu.x(A3), 0xFFFF_FFF0);
    assert_eq!(machine.cpu.x(A5), 0x0000_FFF0);
    assert_eq!(machine.cpu.x(A6), 0x0000_FFF0);
    assert_eq!(machine.cpu.x(A7), 0x0000_00F0);
}

/// A misaligned load raises the load-alignment exception, cause 4.
///
/// RP2350 datasheet f6dffdf503a8, table 378.
#[test]
fn a_misaligned_load_raises_the_load_alignment_exception() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        lui a4, 0x20000
        lh a0, 2(a4)
        lw a0, 2(a4)
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (4, 20));
}

/// A misaligned store raises the store/AMO-alignment exception, cause 6.
///
/// RP2350 datasheet f6dffdf503a8, table 378.
#[test]
fn a_misaligned_store_raises_the_store_alignment_exception() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        lui a4, 0x20000
        sb a0, 1(a4)
        sh a0, 1(a4)
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (6, 20));
}

/// FENCE changes nothing, as Hazard3 has no store buffer.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.21.
#[test]
fn fence_is_a_no_op() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        addi a0, zero, 1
        fence
        fence rw, rw
        fence.tso
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 1);
    assert_eq!(machine.cpu.pc, 16);
}

// ---- multiplication and division ----

/// MUL gives the low 32 bits of the product, and MULH, MULHSU and MULHU
/// the high 32 bits, for signed, signed by unsigned, and unsigned operands.
///
/// RISC-V unprivileged ISA 20191213, section 7.1.
#[test]
fn multiplies_give_either_half_of_the_product() {
    let machine = run(riscv_asm!(
        march = "rv32im",
        "
        addi a0, zero, -2
        addi a1, zero, 3
        addi t0, zero, -1
        mul a2, a0, a1
        mulh a3, a0, a1
        mulhsu a4, a0, t0
        mulhu a5, a0, t0
        lui t1, 0x80000
        mulh a6, t1, t1
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 0xFFFF_FFFA, "-6");
    assert_eq!(machine.cpu.x(A3), 0xFFFF_FFFF, "-6 >> 32");
    assert_eq!(machine.cpu.x(A4), 0xFFFF_FFFE, "-2 * 0xFFFF_FFFF >> 32");
    assert_eq!(machine.cpu.x(A5), 0xFFFF_FFFD, "0xFFFF_FFFE * 0xFFFF_FFFF >> 32");
    assert_eq!(machine.cpu.x(A6), 0x4000_0000, "-2^31 * -2^31 >> 32");
}

/// Division rounds towards zero, and the remainder has the sign of the
/// dividend.
///
/// RISC-V unprivileged ISA 20191213, section 7.2.
#[test]
fn division_rounds_towards_zero() {
    let machine = run(riscv_asm!(
        march = "rv32im",
        "
        addi a0, zero, -7
        addi a1, zero, 2
        div a2, a0, a1
        rem a3, a0, a1
        div a4, a1, a0
        addi t0, zero, 7
        addi t1, zero, -2
        div a5, t0, t1
        rem a6, t0, t1
        divu a7, t0, a1
        remu t2, t0, a1
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), -3i32 as u32);
    assert_eq!(machine.cpu.x(A3), -1i32 as u32);
    assert_eq!(machine.cpu.x(A4), 0);
    assert_eq!(machine.cpu.x(A5), -3i32 as u32);
    assert_eq!(machine.cpu.x(A6), 1);
    assert_eq!(machine.cpu.x(A7), 3);
    assert_eq!(machine.cpu.x(T2), 1);
}

/// Division by zero gives all ones and leaves the dividend as remainder,
/// and the most negative number divided by -1 gives itself and remainder
/// zero, without a trap.
///
/// RISC-V unprivileged ISA 20191213, table 7.1.
#[test]
fn division_by_zero_and_overflow_give_fixed_results() {
    let machine = run(riscv_asm!(
        march = "rv32im",
        "
        addi a0, zero, -7
        divu a1, a0, zero
        remu a2, a0, zero
        div a3, a0, zero
        rem a4, a0, zero
        lui t0, 0x80000
        addi t1, zero, -1
        div a5, t0, t1
        rem a6, t0, t1
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A1), 0xFFFF_FFFF);
    assert_eq!(machine.cpu.x(A2), -7i32 as u32);
    assert_eq!(machine.cpu.x(A3), 0xFFFF_FFFF);
    assert_eq!(machine.cpu.x(A4), -7i32 as u32);
    assert_eq!(machine.cpu.x(A5), 0x8000_0000);
    assert_eq!(machine.cpu.x(A6), 0);
}

// ---- compressed instructions ----

/// Each 16-bit instruction stands for the 32-bit one that the manual
/// expands it into.
///
/// The program has the compressed instructions first and then, uncompressed,
/// what each expands into. RISC-V unprivileged ISA 20191213, sections 16.3
/// to 16.5, and the encodings of tables 16.5 to 16.7.
#[test]
fn compressed_instructions_expand_into_base_instructions() {
    let elf = riscv_asm!(
        "
        c.addi4spn s0, sp, 1020
        c.lw a0, 124(a5)
        c.sw a1, 64(s1)
        c.nop
        c.addi a0, -32
        c.jal .+2046
        c.li a1, 31
        c.addi16sp sp, -512
        c.lui a2, 0xfffff
        c.srli s0, 31
        c.srai s1, 1
        c.andi a3, -1
        c.sub a4, a5
        c.xor s0, s1
        c.or a2, a3
        c.and a4, s0
        c.j .-2048
        c.beqz a0, .-256
        c.bnez s1, .+254
        c.slli t0, 31
        c.lwsp ra, 252(sp)
        c.jr t1
        c.mv a0, t2
        c.ebreak
        c.jalr a1
        c.add s0, t3
        c.swsp t4, 252(sp)

        .option norvc
        addi s0, sp, 1020
        lw a0, 124(a5)
        sw a1, 64(s1)
        addi zero, zero, 0
        addi a0, a0, -32
        jal ra, .+2046
        addi a1, zero, 31
        addi sp, sp, -512
        lui a2, 0xfffff
        srli s0, s0, 31
        srai s1, s1, 1
        andi a3, a3, -1
        sub a4, a4, a5
        xor s0, s0, s1
        or a2, a2, a3
        and a4, a4, s0
        jal zero, .-2048
        beq a0, zero, .-256
        bne s1, zero, .+254
        slli t0, t0, 31
        lw ra, 252(sp)
        jalr zero, 0(t1)
        add a0, zero, t2
        ebreak
        jalr ra, 0(a1)
        add s0, s0, t3
        sw t4, 252(sp)
        "
    );
    let segments = elf_parse(elf, EM_RISCV).unwrap();
    let code = &segments[0].data;
    let count = code.len() / 6;
    let (short, long) = code.split_at(2 * count);
    for (c, word) in short.chunks(2).zip(long.chunks(4)) {
        let c = u16::from_le_bytes([c[0], c[1]]);
        let word = u32::from_le_bytes([word[0], word[1], word[2], word[3]]);
        assert_eq!(expand(c), Ok(word), "{c:#06x} expands into {word:#010x}");
    }
}

/// Each instruction of Zcb stands for the 32-bit one it is an alias of.
///
/// zext.h is pack with rs2 = x0. Zc v1.0.3-1, sections 2.1 to 2.12, and
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.7.
#[test]
fn zcb_instructions_expand_into_base_instructions() {
    let elf = riscv_asm!(
        "
        c.lbu a0, 3(a1)
        c.lhu a2, 2(a3)
        c.lh a4, 0(a5)
        c.sb s0, 1(s1)
        c.sh a0, 2(a1)
        c.zext.b a2
        c.sext.b a3
        c.zext.h a4
        c.sext.h a5
        c.not s0
        c.mul s1, a0
        .option norvc
        lbu a0, 3(a1)
        lhu a2, 2(a3)
        lh a4, 0(a5)
        sb s0, 1(s1)
        sh a0, 2(a1)
        andi a2, a2, 0xff
        sext.b a3, a3
        zext.h a4, a4
        sext.h a5, a5
        xori s0, s0, -1
        mul s1, s1, a0
        "
    );
    let segments = elf_parse(elf, EM_RISCV).unwrap();
    let code = &segments[0].data;
    let count = code.len() / 6;
    let (short, long) = code.split_at(2 * count);
    for (c, word) in short.chunks(2).zip(long.chunks(4)) {
        let c = u16::from_le_bytes([c[0], c[1]]);
        let word = u32::from_le_bytes([word[0], word[1], word[2], word[3]]);
        assert_eq!(expand(c), Ok(word), "{c:#06x} expands into {word:#010x}");
    }
}

/// cm.push stores ra and the saved registers just below sp, ra lowest and
/// the last register highest, and lowers sp by the registers' size rounded
/// up to 16 bytes, plus 16 bytes for each step of spimm.
///
/// Zc v1.0.3-1, sections 3.4.1, 3.6.1 and 3.7.
#[test]
fn cm_push_stores_its_registers_below_sp_and_lowers_it() {
    let machine = run(riscv_asm!(
        "
        li sp, 0x20000100
        li ra, 1
        li s0, 2
        li s1, 3
        li s2, 4
        li s3, 5
        cm.push {ra, s0-s2}, -64
        j .
        "
    ));
    assert_eq!(machine.cpu.x(2), RAM_BASE + 0x100 - 64);
    let stored: Vec<u32> = (0..5)
        .map(|i| machine.mem.peek(RAM_BASE + 0x100 - 20 + 4 * i, Size::Word).unwrap())
        .collect();
    assert_eq!(stored, [0, 1, 2, 3, 4], "s3 is not in the list");
}

/// cm.pop loads what cm.push stored, from the top of the frame, and
/// raises sp by the frame's size.
///
/// All twelve saved registers come with {ra, s0-s11}.
///
/// Zc v1.0.3-1, sections 3.4.2, 3.7 and 3.8.
#[test]
fn cm_pop_restores_what_cm_push_stored() {
    let machine = run(riscv_asm!(
        "
        li sp, 0x20000100
        li ra, 1
        li s0, 2
        li s1, 3
        li s2, 4
        li s3, 5
        li s4, 6
        li s5, 7
        li s6, 8
        li s7, 9
        li s8, 10
        li s9, 11
        li s10, 12
        li s11, 13
        cm.push {ra, s0-s11}, -112
        li ra, 0
        li s0, 0
        li s1, 0
        li s2, 0
        li s11, 0
        cm.pop {ra, s0-s11}, 112
        cm.push {ra, s0-s1}, -32
        li s1, 0
        cm.pop {ra, s0-s1}, 32
        j .
        "
    ));
    assert_eq!(machine.cpu.x(2), RAM_BASE + 0x100);
    let regs = [1, 8, 9, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27];
    let values: Vec<u32> = regs.iter().map(|&reg| machine.cpu.x(reg)).collect();
    assert_eq!(values, (1..=13).collect::<Vec<u32>>());
}

/// cm.popret returns through the ra it loads, and cm.popretz also clears
/// a0.
///
/// Zc v1.0.3-1, sections 3.9 and 3.10.
#[test]
fn cm_popret_returns_and_cm_popretz_also_clears_a0() {
    let machine = run(riscv_asm!(
        "
        li sp, 0x20000100
        li a0, 5
        call 1f
        mv a1, a0
        call 2f
        j .
    1:  cm.push {ra, s0}, -16
        li ra, 0
        cm.popret {ra, s0}, 16
    2:  cm.push {ra}, -16
        li ra, 0
        cm.popretz {ra}, 16
        "
    ));
    assert_eq!(machine.cpu.x(A1), 5, "cm.popret leaves a0");
    assert_eq!(machine.cpu.x(A0), 0, "cm.popretz clears a0");
    assert_eq!(machine.cpu.x(2), RAM_BASE + 0x100);
}

/// cm.mvsa01 moves a0 and a1 into two of s0 to s7, and cm.mva01s moves two
/// of them into a0 and a1.
///
/// Zc v1.0.3-1, sections 3.11 and 3.12.
#[test]
fn cm_mvsa01_and_cm_mva01s_move_argument_registers() {
    let machine = run(riscv_asm!(
        "
        li a0, 1
        li a1, 2
        cm.mvsa01 s7, s0
        li s1, 3
        li s2, 4
        cm.mva01s s2, s1
        j .
        "
    ));
    assert_eq!(machine.cpu.x(23), 1, "s7");
    assert_eq!(machine.cpu.x(8), 2, "s0");
    assert_eq!(machine.cpu.x(A0), 4);
    assert_eq!(machine.cpu.x(A1), 3);
}

/// cm.mvsa01 with the same register twice is reserved, but Hazard3 runs
/// it: the register ends up with a1.
///
/// Zc v1.0.3-1, section 3.11, calls the encoding reserved. Hazard3's
/// hdl/hazard3_instr_decompress.v at commit 86fc4e3 moves a0 and then a1
/// into it. No test on hardware settles it yet.
#[test]
fn cm_mvsa01_into_one_register_leaves_a1_there() {
    let machine = run(riscv_asm!(
        "
        li a0, 1
        li a1, 2
        .2byte 0xac22
        j .
        "
    ));
    assert_eq!(machine.cpu.x(8), 2);
}

/// cm.push and cm.pop with sp not word-aligned raise the alignment
/// exception of their first store or load, and leave sp as it was.
///
/// Hazard3 runs them as stores and loads. Zc v1.0.3-1, section 3.3.
#[test]
fn cm_push_and_cm_pop_on_a_misaligned_sp_raise_alignment_exceptions() {
    let push = run(riscv_asm!(
        "
        la t0, trap
        csrw mtvec, t0
        li sp, 0x20000102
        cm.push {ra}, -16
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!((push.cpu.x(T5), push.cpu.x(2)), (6, 0x2000_0102));
    let pop = run(riscv_asm!(
        "
        la t0, trap
        csrw mtvec, t0
        li sp, 0x20000102
        cm.pop {ra}, 16
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!((pop.cpu.x(T5), pop.cpu.x(2)), (4, 0x2000_0102));
}

/// Reserved encodings of Zcb and Zcmp are no instructions.
///
/// Zc v1.0.3-1, sections 1.10, 2 and 3.7, and Hazard3's hdl/rv_opcodes.vh
/// at commit 86fc4e3.
#[test]
fn reserved_zcb_and_zcmp_encodings_are_no_instructions() {
    let cases: [(&[u8], u32); 4] = [
        // Quadrant 0, funct3 100, bits 12 to 10 1xx.
        (riscv_asm!(".2byte 0x9000"), 0x9000),
        // c.sh with bit 6 set.
        (riscv_asm!(".2byte 0x8c40"), 0x8C40),
        // The unary instruction after c.sext.h, between it and c.not.
        (riscv_asm!(".2byte 0x9c71"), 0x9C71),
        // cm.push with rlist 0, which is for an EABI variant.
        (riscv_asm!(".2byte 0xb802"), 0xB802),
    ];
    for (elf, opcode) in cases {
        assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode });
    }
}

/// cm.push and cm.pop take one cycle and one for each register, ra
/// included.
///
/// cm.popret takes two and cm.popretz three, and one for each register
/// but at least two. The moves take two.
///
/// RP2350 datasheet f6dffdf503a8, table 386 and section 3.8.7.9, footnote
/// 5.
#[test]
fn zcmp_instructions_take_the_cycles_of_their_sequences() {
    // Uncompressed, so that the calls and what they return to are 32-bit
    // aligned.
    let trace = trace(riscv_asm!(
        "
        .option push
        .option norvc
        li sp, 0x20000100
        .option pop
        cm.push {ra, s0-s2}, -16
        cm.pop {ra, s0-s2}, 16
        cm.mvsa01 s0, s1
        cm.mva01s s0, s1
        call 1f
        call 2f
        call 3f
        call 4f
        j .
    1:  cm.push {ra}, -16
        cm.popret {ra}, 16
    2:  cm.push {ra, s0-s2}, -16
        cm.popret {ra, s0-s2}, 16
    3:  cm.push {ra}, -16
        cm.popretz {ra}, 16
    4:  cm.push {ra, s0-s2}, -16
        cm.popretz {ra, s0-s2}, 16
        "
    ));
    // Each call is auipc and jalr.
    let cycles: Vec<Cycles> = trace.iter().map(|&(_, cycles)| cycles).collect();
    assert_eq!(cycles[2..6], [5, 5, 2, 2]);
    let returns: Vec<Cycles> = cycles[6..].chunks(4).map(|call| call[3]).collect();
    assert_eq!(returns, [4, 6, 5, 7]);
}

/// A Zcmp instruction waits a cycle for a load just before it of the
/// register its first step reads: sp for a push or pop, a0 for cm.mvsa01.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.9, footnote 2, with the
/// steps of Hazard3's hdl/hazard3_instr_decompress.v at commit 86fc4e3.
#[test]
fn zcmp_instructions_wait_for_a_load_of_what_they_read_first() {
    let cycles = cycles(riscv_asm!(
        "
        li sp, 0x20000100
        lw a1, 0(sp)
        cm.mvsa01 s0, s1
        lw a0, 0(sp)
        cm.mvsa01 s0, s1
        lw sp, 0(sp)
        li sp, 0x20000100
        lw a0, 0(sp)
        cm.push {ra}, -16
        j .
        "
    ));
    assert_eq!(cycles[3..], [2, 1, 3, 1, 1, 1, 1, 2]);
}

/// Reserved encodings, those of the F and D extensions, and the all-zero
/// halfword are no instructions.
///
/// RISC-V unprivileged ISA 20191213, tables 16.5 to 16.7, and RP2350
/// datasheet f6dffdf503a8, table 387, which has no F or D.
#[test]
fn reserved_compressed_encodings_are_no_instructions() {
    let cases: [(&[u8], u32); 9] = [
        (riscv_asm!(".2byte 0x0000"), 0x0000),
        // C.LWSP with rd = 0.
        (riscv_asm!(".2byte 0x4002"), 0x4002),
        // C.JR with rs1 = 0.
        (riscv_asm!(".2byte 0x8002"), 0x8002),
        // C.LUI with nzimm = 0.
        (riscv_asm!(".2byte 0x6501"), 0x6501),
        // C.ADDI16SP with nzimm = 0.
        (riscv_asm!(".2byte 0x6101"), 0x6101),
        // C.SLLI by 32 or more, for custom extensions on RV32.
        (riscv_asm!(".2byte 0x1502"), 0x1502),
        // C.FLW.
        (riscv_asm!(".2byte 0x6000"), 0x6000),
        // C.FLDSP.
        (riscv_asm!(".2byte 0x2002"), 0x2002),
        // C.SUBW, which is RV64 only.
        (riscv_asm!(".2byte 0x9C01"), 0x9C01),
    ];
    for (elf, opcode) in cases {
        assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode });
    }
}

/// C.ADDI4SPN with nzuimm = 0 is reserved, but Hazard3 runs it as a copy
/// of sp.
///
/// RISC-V unprivileged ISA 20191213, section 16.5, calls the encoding
/// reserved. Hazard3's hdl/hazard3_instr_decompress.v at commit 86fc4e3
/// refuses only the all-zero halfword. No test on hardware settles it yet.
#[test]
fn c_addi4spn_with_a_zero_immediate_copies_sp() {
    let machine = run(riscv_asm!(
        "
        li sp, 0x20000100
        .2byte 0x0014
        j .
        "
    ));
    assert_eq!(machine.cpu.x(13), 0x2000_0100, "a3");
}

/// C.JAL and C.JALR link the address of the next instruction, two bytes on.
///
/// RISC-V unprivileged ISA 20191213, section 16.4.
#[test]
fn compressed_jumps_link_the_next_address() {
    let machine = run(riscv_asm!(
        "
            c.jal 1f
            c.li a0, 1
        1:  c.li a1, 2
            la t0, 2f
            c.jalr t0
            c.li a2, 3
        2:  j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0, "skipped");
    assert_eq!(machine.cpu.x(A1), 2);
    assert_eq!(machine.cpu.x(RA), 16, "after the C.JALR at 14");
    assert_eq!(machine.cpu.x(A2), 0, "skipped");
}

/// A compressed instruction takes the cycles of its 32-bit counterpart.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.4.
#[test]
fn compressed_instructions_take_the_cycles_of_their_counterparts() {
    let cycles = cycles(riscv_asm!(
        "
            lui a4, 0x20000
            c.li a0, 1
            c.lw a5, 0(a4)
            c.add a5, a0
            c.j 1f
            c.nop
        1:  j .
        "
    ));
    assert_eq!(cycles, [1, 1, 1, 2, 2]);
}

/// Only a jump to a 32-bit instruction that is not 32-bit aligned takes a
/// cycle more: a 16-bit one there takes none.
///
/// The second jump here is to a 32-bit one.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.4 and section 3.8.7.9,
/// footnote 1.
#[test]
fn a_jump_to_a_misaligned_16_bit_instruction_takes_no_cycle_more() {
    let cycles = cycles(riscv_asm!(
        "
            c.j 1f
            c.nop
            c.nop
        1:  c.li a0, 1
            c.j 2f
            c.nop
            c.nop
        2:
            .option push
            .option norvc
            addi a0, a0, 1
            .option pop
            j .
        "
    ));
    assert_eq!(cycles, [2, 1, 3, 1]);
}

/// The branch predictor does not engage for a loop of one 16-bit
/// instruction that is 32-bit aligned, which then takes three cycles per
/// iteration.
///
/// The datasheet's delay loop that should not be copied. RP2350 datasheet
/// f6dffdf503a8, section 3.8.7.10.1.
#[test]
fn a_loop_of_one_aligned_16_bit_instruction_is_not_predicted() {
    let trace = trace(riscv_asm!(
        "
            c.li a0, 3
            c.nop
        1:  addi a0, a0, -1
            bgez a0, 1b
            j .
        "
    ));
    assert_eq!(trace[2].0, 4, "the loop is 32-bit aligned");
    let iterations: Vec<Cycles> = trace[2..].chunks(2).map(|pair| pair[0].1 + pair[1].1).collect();
    assert_eq!(iterations, [3, 3, 3, 2]);
}

/// The datasheet's delay loop to copy, with a 32-bit instruction, takes two
/// cycles per iteration once its branch is predicted.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.10.1.
#[test]
fn the_datasheets_delay_loop_takes_two_cycles_per_iteration() {
    let trace = trace(riscv_asm!(
        "
            c.li a0, 3
            c.nop
        delay_cycles:
            .option push
            .option norvc
            addi a0, a0, -1
            .option pop
            bgez a0, delay_cycles
            j .
        "
    ));
    assert_eq!(trace[2].0, 4, "the loop is 32-bit aligned");
    let iterations: Vec<Cycles> = trace[2..].chunks(2).map(|pair| pair[0].1 + pair[1].1).collect();
    assert_eq!(iterations, [3, 2, 2, 3]);
}

/// A loop of one 16-bit instruction that is not 32-bit aligned is
/// predicted as any other.
///
/// Its entry and its branch are in different words. RP2350 datasheet
/// f6dffdf503a8, section 3.8.7.10.1.
#[test]
fn a_loop_of_one_misaligned_16_bit_instruction_is_predicted() {
    let trace = trace(riscv_asm!(
        "
            c.li a0, 3
            c.nop
            c.nop
        1:  addi a0, a0, -1
            bgez a0, 1b
            j .
        "
    ));
    assert_eq!(trace[3].0, 6, "the loop is not 32-bit aligned");
    let iterations: Vec<Cycles> = trace[3..].chunks(2).map(|pair| pair[0].1 + pair[1].1).collect();
    assert_eq!(iterations, [3, 2, 2, 3]);
}

/// A predicted loop takes a cycle more per iteration when the frontend
/// cannot fetch it as fast as it runs.
///
/// Its two misaligned 32-bit instructions and branch run in three cycles
/// but span four words, which take four cycles to fetch.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.10, does not describe it.
/// Hazard3's hdl/hazard3_frontend.v at commit 86fc4e3 fetches a word a
/// cycle, which the differential tests run.
#[test]
fn a_loop_the_frontend_cannot_keep_up_with_takes_a_cycle_more() {
    let trace = trace(riscv_asm!(
        "
            .option norvc
            li a0, 3
            .2byte 0x0001 # c.nop
        1:  addi a1, a1, 1
            addi a0, a0, -1
            bgez a0, 1b
            j .
        "
    ));
    assert_eq!(trace[2].0, 6, "the loop is not 32-bit aligned");
    let iterations: Vec<Cycles> =
        trace[2..].chunks(3).map(|run| run.iter().map(|&(_, c)| c).sum()).collect();
    assert_eq!(iterations, [5, 4, 4, 5]);
}

/// FENCE.I just after a loop clears the branch target buffer while the
/// loop runs, as the frontend fetches it ahead: the loop's branch is
/// predicted only every other time.
///
/// A no-op there leaves it predicted.
///
/// Hazard3's hdl/hazard3_decode.v at commit 86fc4e3 decodes FENCE.I from
/// whatever the current instruction register holds, and
/// hdl/hazard3_core.v clears the buffer on it. RP2350 datasheet
/// f6dffdf503a8, section 3.8.1.21, says only that FENCE.I clears it.
#[test]
fn a_fence_i_just_after_a_loop_keeps_its_branch_from_being_predicted() {
    let branch = |after: &[u8]| -> Vec<Cycles> {
        let trace = trace(after);
        trace.iter().filter(|&&(at, _)| at == 12).map(|&(_, cycles)| cycles).collect()
    };
    let fence_i = branch(riscv_asm!(
        march = "rv32i_zifencei",
        "
            li a0, 4
            nop
        1:  addi a0, a0, -1
            bgez a0, 1b
            fence.i
            j .
        "
    ));
    let nop = branch(riscv_asm!(
        march = "rv32i_zifencei",
        "
            li a0, 4
            nop
        1:  addi a0, a0, -1
            bgez a0, 1b
            nop
            j .
        "
    ));
    assert_eq!(fence_i, [2, 1, 2, 1, 1]);
    assert_eq!(nop, [2, 1, 1, 1, 2]);
}

/// An instruction stored over a predicted branch, and fetched without
/// FENCE.I, goes on at the branch's target, whatever it is.
///
/// The loop in RAM runs once to put its branch in the branch target
/// buffer. With the branch replaced by an addi, the addi runs once per
/// pass, and the loop goes round until its exit, where it would otherwise
/// fall through to the exit at once. Hazard3's hdl/hazard3_decode.v at
/// commit 86fc4e3 sends any instruction marked as a predicted branch to
/// the target. RP2350 datasheet f6dffdf503a8, section 3.8.1.21, asks for
/// FENCE.I after changing code.
#[test]
fn an_instruction_stored_over_a_predicted_branch_goes_to_its_target() {
    let machine = run(riscv_asm!(
        "
        .option norvc
        li s0, 0x20000100
        la t0, template
        lw t1, 0(t0)
        sw t1, 0(s0)
        lw t1, 4(t0)
        sw t1, 4(s0)
        lw t1, 8(t0)
        sw t1, 8(s0)
        lw t1, 12(t0)
        sw t1, 12(s0)
        lw t1, 16(t0)
        sw t1, 16(s0)
        li a0, 2
        jalr s0
        lw t1, 20(t0)
        sw t1, 8(s0)
        li a0, 5
        jalr s0
        j .

        .balign 4
    template:
        addi a0, a0, -1
        beqz a0, 1f
        bgez a0, template
        nop
    1:  ret
        addi a1, a1, 5
        "
    ));
    assert_eq!(machine.cpu.x(A1), 4 * 5);
}

/// A 32-bit instruction whose second halfword is the first of a predicted
/// 32-bit branch jumps to itself, to be fetched anew, and the frontend
/// marks the halfword again: it jumps to itself for ever, in three cycles
/// each time.
///
/// Hazard3's hdl/hazard3_decode.v at commit 86fc4e3 jumps to itself on a
/// "partial_predicted_branch", and the differential tests against its RTL
/// show it going round. It takes running code at two alignments. RP2350
/// datasheet f6dffdf503a8, section 3.8.7.10, does not mention it. No test
/// on hardware settles it yet.
#[test]
fn an_instruction_over_half_a_predicted_branch_jumps_to_itself_for_ever() {
    let mut machine = machine(riscv_asm!(
        "
        .option norvc
            li t2, -2
            jal overlap
            la t0, overlap + 2
            jr t0

            .balign 4
            nop
        1:  bgez t2, 2f
        overlap:
            addi t2, t2, 1
            beq zero, zero, 1b
        2:  ret
        "
    ));
    for _ in 0..MAX_STEPS {
        if machine.cpu.pc == 0x1E {
            break;
        }
        machine.step().unwrap();
    }
    assert_eq!(machine.cpu.pc, 0x1E, "the program reached the overlapping instruction");
    for _ in 0..5 {
        assert_eq!(machine.step(), Ok(3));
        assert_eq!(machine.cpu.pc, 0x1E);
    }
}

// ---- bit manipulation ----

/// sh1add, sh2add and sh3add add rs2 to rs1 shifted left by 1, 2 or 3.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.15.
#[test]
fn zba_adds_a_shifted_operand() {
    let machine = run(riscv_asm!(
        march = "rv32im_zba",
        "
        li a1, 0x80000010
        li a2, 3
        sh1add a3, a1, a2
        sh2add a4, a1, a2
        sh3add a5, a1, a2
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A3), 0x23);
    assert_eq!(machine.cpu.x(A4), 0x43);
    assert_eq!(machine.cpu.x(A5), 0x83);
}

/// andn, orn and xnor invert their second operand.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.16.
#[test]
fn zbb_logic_inverts_the_second_operand() {
    let machine = run(riscv_asm!(
        march = "rv32im_zbb",
        "
        li a1, 0x0F0F00FF
        li a2, 0x00FF0F0F
        andn a3, a1, a2
        orn a4, a1, a2
        xnor a5, a1, a2
        j .
        "
    ));
    let (a, b) = (0x0F0F_00FFu32, 0x00FF_0F0Fu32);
    assert_eq!(machine.cpu.x(A3), a & !b);
    assert_eq!(machine.cpu.x(A4), a | !b);
    assert_eq!(machine.cpu.x(A5), a ^ !b);
}

/// clz, ctz and cpop count bits, and give 32, 32 and 0 for zero.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.16.
#[test]
fn zbb_counts_bits() {
    let machine = run(riscv_asm!(
        march = "rv32im_zbb",
        "
        li a1, 0x00108000
        clz a2, a1
        ctz a3, a1
        cpop a4, a1
        clz a5, zero
        ctz a6, zero
        cpop a7, zero
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 11);
    assert_eq!(machine.cpu.x(A3), 15);
    assert_eq!(machine.cpu.x(A4), 2);
    assert_eq!(machine.cpu.x(A5), 32);
    assert_eq!(machine.cpu.x(A6), 32);
    assert_eq!(machine.cpu.x(A7), 0);
}

/// min and max compare as signed, minu and maxu as unsigned.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.16.
#[test]
fn zbb_min_and_max_compare_as_signed_or_unsigned() {
    let machine = run(riscv_asm!(
        march = "rv32im_zbb",
        "
        li a1, -1
        li a2, 1
        min a3, a1, a2
        minu a4, a1, a2
        max a5, a1, a2
        maxu a6, a1, a2
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A3), u32::MAX);
    assert_eq!(machine.cpu.x(A4), 1);
    assert_eq!(machine.cpu.x(A5), 1);
    assert_eq!(machine.cpu.x(A6), u32::MAX);
}

/// rol and ror rotate by the low five bits of rs2, and rori by its
/// immediate.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.16.
#[test]
fn zbb_rotates() {
    let machine = run(riscv_asm!(
        march = "rv32im_zbb",
        "
        li a1, 0x12345678
        li a2, 36
        rol a3, a1, a2
        ror a4, a1, a2
        rori a5, a1, 8
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A3), 0x2345_6781);
    assert_eq!(machine.cpu.x(A4), 0x8123_4567);
    assert_eq!(machine.cpu.x(A5), 0x7812_3456);
}

/// orc.b marks the nonzero bytes, rev8 reverses the bytes, and sext.b,
/// sext.h and zext.h extend the low byte or halfword.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.16.
#[test]
fn zbb_rearranges_bytes_and_extends() {
    let machine = run(riscv_asm!(
        march = "rv32im_zbb",
        "
        li a1, 0x01008000
        orc.b a2, a1
        li a1, 0x12345678
        rev8 a3, a1
        li a1, 0x12348780
        sext.b a4, a1
        sext.h a5, a1
        zext.h a6, a1
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 0xFF00_FF00);
    assert_eq!(machine.cpu.x(A3), 0x7856_3412);
    assert_eq!(machine.cpu.x(A4), 0xFFFF_FF80);
    assert_eq!(machine.cpu.x(A5), 0xFFFF_8780);
    assert_eq!(machine.cpu.x(A6), 0x8780);
}

/// bclr, bset, binv and bext clear, set, invert and extract the bit that
/// the low five bits of rs2 or the immediate name.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.17.
#[test]
fn zbs_manipulates_single_bits() {
    let machine = run(riscv_asm!(
        march = "rv32im_zbs",
        "
        li a1, 0xF0
        li a2, 36
        bclr t0, a1, a2
        bset t1, a1, zero
        binv t2, a1, a2
        bext t3, a1, a2
        bclri t4, a1, 7
        bseti t5, a1, 31
        binvi t6, a1, 0
        bexti a3, a1, 3
        j .
        "
    ));
    assert_eq!(machine.cpu.x(T0), 0xE0);
    assert_eq!(machine.cpu.x(T1), 0xF1);
    assert_eq!(machine.cpu.x(T2), 0xE0);
    assert_eq!(machine.cpu.x(T3), 1);
    assert_eq!(machine.cpu.x(T4), 0x70);
    assert_eq!(machine.cpu.x(T5), 0x8000_00F0);
    assert_eq!(machine.cpu.x(T6), 0xF1);
    assert_eq!(machine.cpu.x(A3), 0);
}

/// pack and packh join the low halfwords or bytes of rs1 and rs2, brev8
/// reverses the bits of each byte, and zip and unzip interleave and
/// deinterleave the halves.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.18.
#[test]
fn zbkb_packs_and_permutes_bits() {
    let machine = run(riscv_asm!(
        march = "rv32im_zbkb",
        "
        li a1, 0x111122AB
        li a2, 0x333344CD
        pack t0, a1, a2
        packh t1, a1, a2
        li a1, 0x010280F0
        brev8 t2, a1
        li a1, 0x0000FFFF
        zip t3, a1
        li a1, 0xFFFF0000
        zip t4, a1
        li a1, 0x55555555
        unzip t5, a1
        li a1, 0x00000003
        zip t6, a1
        unzip a3, t6
        j .
        "
    ));
    assert_eq!(machine.cpu.x(T0), 0x44CD_22AB);
    assert_eq!(machine.cpu.x(T1), 0xCDAB);
    assert_eq!(machine.cpu.x(T2), 0x8040_010F);
    assert_eq!(machine.cpu.x(T3), 0x5555_5555);
    assert_eq!(machine.cpu.x(T4), 0xAAAA_AAAA);
    assert_eq!(machine.cpu.x(T5), 0x0000_FFFF);
    assert_eq!(machine.cpu.x(T6), 0b101);
    assert_eq!(machine.cpu.x(A3), 3);
}

/// h3.bextm and h3.bextmi shift right by rs2 or the immediate, and keep 1
/// to 8 low bits.
///
/// The size field holds the number of bits less one. RP2350 datasheet
/// f6dffdf503a8, section 3.8.6.4.
#[test]
fn xh3bextm_extracts_bit_fields() {
    let machine = run(riscv_asm!(
        march = "rv32im",
        "
        li a1, 0x8000ABCD
        li a2, 36
        .insn r CUSTOM_0, 0, (8 - 1) << 1, a3, a1, a2
        .insn r CUSTOM_0, 0, (1 - 1) << 1, a4, a1, zero
        .insn i CUSTOM_0, 4, a5, a1, 12 | (4 - 1) << 6
        .insn i CUSTOM_0, 4, a6, a1, 31 | (8 - 1) << 6
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A3), 0xBC);
    assert_eq!(machine.cpu.x(A4), 1);
    assert_eq!(machine.cpu.x(A5), 0xA);
    assert_eq!(machine.cpu.x(A6), 1);
}

/// Encodings near the bit-manipulation instructions that are none are no
/// instructions: Zbc's clmul, which Hazard3 does not have, a unary code
/// that is not assigned, and Xh3bextm with a reserved bit set.
///
/// RP2350 datasheet f6dffdf503a8, table 372 and section 3.8.6.4, and
/// Hazard3's hdl/rv_opcodes.vh at commit 86fc4e3.
#[test]
fn reserved_bit_manipulation_encodings_are_no_instructions() {
    let cases: [(&[u8], u32); 6] = [
        // clmul a0, a1, a2.
        (riscv_asm!(march = "rv32i", ".insn r OP, 1, 5, a0, a1, a2"), 0x0AC5_9533),
        // The code after sext.h among the unary instructions.
        (riscv_asm!(march = "rv32i", ".insn i OP_IMM, 1, a0, a1, 0x606"), 0x6065_9513),
        // h3.bextm with bit 25 or bit 29 set, and funct3 1.
        (riscv_asm!(march = "rv32i", ".insn r CUSTOM_0, 0, 1, a0, a1, a2"), 0x02C5_850B),
        (riscv_asm!(march = "rv32i", ".insn r CUSTOM_0, 0, 0x10, a0, a1, a2"), 0x20C5_850B),
        (riscv_asm!(march = "rv32i", ".insn r CUSTOM_0, 1, 0, a0, a1, a2"), 0x00C5_950B),
        // h3.bextmi with bit 25 set.
        (riscv_asm!(march = "rv32i", ".insn i CUSTOM_0, 4, a0, a1, 0x20"), 0x0205_C50B),
    ];
    for (elf, opcode) in cases {
        assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode });
    }
}

/// The bit-manipulation instructions take one cycle.
///
/// RP2350 datasheet f6dffdf503a8, table 385. It does not list Xh3bextm's,
/// which take one here too. The differential tests against Hazard3 check
/// them.
#[test]
fn bit_manipulation_instructions_take_one_cycle() {
    let cycles = cycles(riscv_asm!(
        march = "rv32im_zba_zbb_zbs_zbkb",
        "
        sh3add a0, a1, a2
        clz a0, a1
        ror a0, a1, a2
        bseti a0, a1, 3
        zip a0, a1
        .insn r CUSTOM_0, 0, 0, a0, a1, a2
        .insn i CUSTOM_0, 4, a0, a1, 0
        j .
        "
    ));
    assert_eq!(cycles, [1; 7]);
}

/// h3.bextm and h3.bextmi wait a cycle for a load of their operand just
/// before them, as any instruction does that reads it in stage 2.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.9, footnote 2.
#[test]
fn xh3bextm_waits_for_a_load_of_its_operand() {
    let cycles = cycles(riscv_asm!(
        march = "rv32im",
        "
        lui a4, 0x20000
        lw a1, 0(a4)
        .insn r CUSTOM_0, 0, 0, a0, a1, a2
        lw a2, 0(a4)
        .insn r CUSTOM_0, 0, 0, a0, a1, a2
        lw a1, 0(a4)
        .insn i CUSTOM_0, 4, a0, a1, 0
        j .
        "
    ));
    assert_eq!(cycles, [1, 1, 2, 1, 2, 1, 2]);
}

// ---- the A extension ----

/// A bare machine whose global monitor answers the first exclusive writes
/// as it is told, as it would with other cores around.
struct Rigged {
    mem: super::bare::Memory,
    /// The answers to give, last first.
    answers: Vec<Exclusive>,
}

impl Rigged {
    /// The bare machine with the program, after it ran `steps` instructions.
    fn after(elf: &[u8], steps: usize, mut answers: Vec<Exclusive>) -> (Cpu, Rigged) {
        let mut machine = machine(elf);
        for _ in 0..steps {
            machine.step().unwrap();
        }
        answers.reverse();
        (machine.cpu, Rigged { mem: machine.mem, answers })
    }
}

impl Bus for Rigged {
    type Io = std::convert::Infallible;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
        self.mem.fetch(addr)
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, Self::Io>, ComponentFault> {
        self.mem.read(addr, size, cycle)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), Self::Io>, ComponentFault> {
        self.mem.write(addr, size, value, cycle)
    }

    fn reserve(&mut self, addr: u32) -> bool {
        self.mem.reserve(addr)
    }

    fn exclusive_write(&mut self, addr: u32) -> Exclusive {
        let exclusive = self.mem.exclusive_write(addr);
        self.answers.pop().unwrap_or(exclusive)
    }
}

/// LR.W loads and reserves a word, and SC.W then stores to it and sets rd
/// to 0 for success.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.13.
#[test]
fn lr_and_sc_store_while_the_reservation_holds() {
    let machine = run(riscv_asm!(
        "
        lui a4, 0x20000
        li a1, 5
        sw a1, 0(a4)
        lr.w a0, (a4)
        addi a0, a0, 1
        sc.w a2, a0, (a4)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 6);
    assert_eq!(machine.cpu.x(A2), 0, "success");
    assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(6));
}

/// SC.W without a reservation stores nothing and sets rd to 1 for
/// failure.
///
/// Every SC.W ends the reservation, so a second one after a success
/// fails.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.13.
#[test]
fn sc_without_a_reservation_fails_and_stores_nothing() {
    let machine = run(riscv_asm!(
        "
        lui a4, 0x20000
        li a1, 5
        sc.w a2, a1, (a4)
        lr.w a0, (a4)
        addi a5, a4, 4
        sc.w a3, a1, (a5)
        sc.w a5, a1, (a4)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 1, "no reservation");
    assert_eq!(machine.cpu.x(A3), 0, "the reservation holds");
    assert_eq!(machine.cpu.x(A5), 1, "the first SC.W ended the reservation");
    assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(0));
    assert_eq!(machine.mem.peek(RAM_BASE + 4, Size::Word), Some(5));
}

/// An LR.W reserves the 16-byte granule its word is in: SC.W succeeds
/// anywhere in it, and fails outside it.
///
/// RP2350 datasheet f6dffdf503a8, section 2.1.6.1.
#[test]
fn sc_succeeds_within_the_reserved_granule_only() {
    let machine = run(riscv_asm!(
        "
        lui a4, 0x20000
        li a1, 5
        addi a5, a4, 4
        lr.w a0, (a5)
        addi a5, a4, 12
        sc.w a2, a1, (a5)
        lr.w a0, (a5)
        addi a5, a4, 16
        sc.w a3, a1, (a5)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 0, "the same granule");
    assert_eq!(machine.cpu.x(A3), 1, "the next granule");
    assert_eq!(machine.mem.peek(RAM_BASE + 12, Size::Word), Some(5));
    assert_eq!(machine.mem.peek(RAM_BASE + 16, Size::Word), Some(0));
}

/// An ordinary store by the core itself keeps its reservation, even to the
/// reserved word.
///
/// RP2350 datasheet f6dffdf503a8, section 2.1.6.1.
#[test]
fn an_ordinary_store_keeps_the_reservation() {
    let machine = run(riscv_asm!(
        "
        lui a4, 0x20000
        li a1, 5
        lr.w a0, (a4)
        sw a1, 0(a4)
        sc.w a2, a1, (a4)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 0);
}

/// An AMO between LR.W and SC.W ends the local monitor's reservation, so
/// the SC.W fails even where the global monitor would let it succeed.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.13.
#[test]
fn an_amo_between_lr_and_sc_makes_sc_fail() {
    let elf = riscv_asm!(
        "
        lui a4, 0x20000
        li a1, 5
        lr.w a0, (a4)
        addi a5, a4, 32
        amoadd.w a3, a1, (a5)
        sc.w a2, a1, (a4)
        "
    );
    let (mut cpu, mut bus) = Rigged::after(elf, 3, vec![Exclusive::Succeeds; 2]);
    cpu.step(&mut bus).unwrap();
    cpu.step(&mut bus).unwrap();
    cpu.step(&mut bus).unwrap();
    assert_eq!(cpu.x(A2), 1);
    assert_eq!(bus.mem.peek(RAM_BASE, Size::Word), Some(0));
}

/// LR.W outside memory with exclusive support loads the word but reserves
/// nothing, so the SC.W after it fails without storing.
///
/// On the bare machine, flash has no exclusive support. RP2350 datasheet
/// f6dffdf503a8, section 2.1.6.2.
#[test]
fn lr_without_exclusive_support_reserves_nothing() {
    let machine = run(riscv_asm!(
        "
        lr.w a0, (zero)
        sc.w a2, a0, (zero)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), machine.mem.peek(0, Size::Word).unwrap());
    assert_eq!(machine.cpu.x(A2), 1);
}

/// An SC.W to memory without exclusive support stores even though it
/// fails.
///
/// On the bare machine, the store to flash stops the run.
///
/// The reservation comes from an LR.W of RAM. RP2350 datasheet
/// f6dffdf503a8, section 2.1.6.2.
#[test]
fn sc_without_exclusive_support_stores_regardless() {
    let fault = fault(riscv_asm!(
        "
        lui a4, 0x20000
        lr.w a0, (a4)
        sc.w a2, a0, (zero)
        "
    ));
    assert_eq!(fault, ComponentFault::ReadOnly { addr: 0 });
}

/// The AMOs store the result of their operation on the word and rs2, and
/// load the word as it was.
///
/// MIN and MAX compare as signed, MINU and MAXU as unsigned. RISC-V
/// unprivileged ISA 20191213, section 8.4, and RP2350 datasheet
/// f6dffdf503a8, section 3.8.1.13.
#[test]
fn amos_load_the_old_word_and_store_the_result() {
    let machine = run(riscv_asm!(
        "
        lui a4, 0x20000
        li a1, -16
        li a2, 5
        sw a1, 0(a4)
        sw a1, 4(a4)
        sw a1, 8(a4)
        sw a1, 12(a4)
        sw a1, 16(a4)
        sw a1, 20(a4)
        sw a1, 24(a4)
        sw a1, 28(a4)
        sw a1, 32(a4)
        amoswap.w t0, a2, (a4)
        addi a4, a4, 4
        amoadd.w t1, a2, (a4)
        addi a4, a4, 4
        amoxor.w t2, a2, (a4)
        addi a4, a4, 4
        amoand.w t3, a2, (a4)
        addi a4, a4, 4
        amoor.w t4, a2, (a4)
        addi a4, a4, 4
        amomin.w t5, a2, (a4)
        addi a4, a4, 4
        amomax.w t6, a2, (a4)
        addi a4, a4, 4
        amominu.w a6, a2, (a4)
        addi a4, a4, 4
        amomaxu.w a7, a2, (a4)
        j .
        "
    ));
    let old = (-16i32) as u32;
    let results = [5, old.wrapping_add(5), old ^ 5, old & 5, old | 5, old, 5, 5, old];
    for (i, (reg, result)) in
        [T0, T1, T2, T3, T4, T5, T6, A6, A7].into_iter().zip(results).enumerate()
    {
        assert_eq!(machine.cpu.x(reg), old, "AMO {i} loads the old word");
        assert_eq!(machine.mem.peek(RAM_BASE + 4 * i as u32, Size::Word), Some(result), "AMO {i}");
    }
}

/// An AMO whose rd is its rs2 stores the result of rs2 as it was.
///
/// RISC-V unprivileged ISA 20191213, section 8.4.
#[test]
fn an_amo_reads_rs2_before_writing_rd() {
    let machine = run(riscv_asm!(
        "
        lui a4, 0x20000
        li a1, 7
        sw a1, 0(a4)
        li a0, 5
        amoadd.w a0, a0, (a4)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 7);
    assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(12));
}

/// A misaligned LR.W raises the load-alignment exception, and a misaligned
/// SC.W or AMO the store/AMO-alignment exception.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.13.
#[test]
fn misaligned_atomics_raise_alignment_exceptions() {
    let cases: [(&[u8], u32); 3] = [
        (
            riscv_asm!(
                "
                la t0, trap
                csrw mtvec, t0
                li a4, 0x20000002
                lr.w a0, (a4)
                j .
                .p2align 2
            trap:
                csrr t5, mcause
                j .
                "
            ),
            4,
        ),
        (
            riscv_asm!(
                "
                la t0, trap
                csrw mtvec, t0
                li a4, 0x20000002
                sc.w a0, a1, (a4)
                j .
                .p2align 2
            trap:
                csrr t5, mcause
                j .
                "
            ),
            6,
        ),
        (
            riscv_asm!(
                "
                la t0, trap
                csrw mtvec, t0
                li a4, 0x20000002
                amoor.w a0, a1, (a4)
                j .
                .p2align 2
            trap:
                csrr t5, mcause
                j .
                "
            ),
            6,
        ),
    ];
    for (elf, cause) in cases {
        assert_eq!(run(elf).cpu.x(T5), cause);
    }
}

/// An AMO on memory without exclusive support raises the store/AMO-fault
/// exception, cause 7, as its write could never succeed.
///
/// On the bare machine, flash has no exclusive support. RP2350 datasheet
/// f6dffdf503a8, sections 2.1.6.2 and 3.8.1.13.
#[test]
fn an_amo_without_exclusive_support_raises_the_store_amo_fault_exception() {
    let machine = run(riscv_asm!(
        "
        la t0, trap
        csrw mtvec, t0
        amoadd.w a0, a1, (zero)
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (7, 12));
}

/// A misaligned AMO raises its exception in four cycles, a cycle more than
/// a misaligned LR.W, and one without exclusive support in five, two more
/// after its read.
///
/// That is Hazard3's RTL at commit 86fc4e3, which the differential tests
/// run. RP2350 datasheet f6dffdf503a8 does not give them.
#[test]
fn exceptions_of_amos_take_four_and_five_cycles() {
    let cycles = cycles(riscv_asm!(
        march = "rv32ia_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li a4, 0x20000002
        lr.w a0, (a4)
        amoor.w a0, a1, (a4)
        amoadd.w a0, a1, (zero)
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
        "
    ));
    // auipc, addi, csrw and lui+addi, then each with its handler.
    let at: Vec<Cycles> = cycles[5..].iter().step_by(5).copied().collect();
    assert_eq!(at, [3, 4, 5]);
}

/// Encodings in the AMO opcode that are no RV32A instruction stop the run
/// with their opcode: LR.W with an rs2, an unassigned funct5, and the RV64
/// doubleword AMOs.
///
/// RISC-V unprivileged ISA 20191213, chapter 24.
#[test]
fn reserved_atomic_encodings_are_no_instructions() {
    let cases: [(&[u8], u32); 3] = [
        (riscv_asm!(".word 0x1015a52f"), 0x1015_A52F),
        (riscv_asm!(".word 0x28c5a52f"), 0x28C5_A52F),
        (riscv_asm!(".word 0x00c5b52f"), 0x00C5_B52F),
    ];
    for (elf, opcode) in cases {
        assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode });
    }
}

/// LR.W and SC.W take one cycle.
///
/// RP2350 datasheet f6dffdf503a8, table 383.
#[test]
fn lr_and_sc_take_one_cycle() {
    let cycles = cycles(riscv_asm!(
        "
        lui a4, 0x20000
        lr.w a0, (a4)
        addi a1, a1, 1
        sc.w a2, a1, (a4)
        addi a3, a3, 1
        j .
        "
    ));
    assert_eq!(cycles, [1, 1, 1, 1, 1]);
}

/// An instruction that reads the result of LR.W or SC.W in stage 2 right
/// after it waits a cycle, as after a load.
///
/// SC.W's data is not read in stage 2.
///
/// RP2350 datasheet f6dffdf503a8, table 383 and section 3.8.7.9, footnote
/// 2, which names `sc.w -> beqz`.
#[test]
fn an_instruction_using_the_result_of_lr_or_sc_waits_a_cycle() {
    let cycles = cycles(riscv_asm!(
        "
        lui a4, 0x20000
        lr.w a0, (a4)
        addi a0, a0, 1
        sc.w a1, a0, (a4)
        beqz a1, 1f
        nop
    1:  j .
        "
    ));
    assert_eq!(cycles, [1, 1, 2, 1, 3]);
}

/// LR.W, SC.W or an AMO right after LR.W or SC.W waits a cycle, as the bus
/// does not pipeline exclusive accesses.
///
/// RP2350 datasheet f6dffdf503a8, table 383 and section 3.8.7.9, footnote
/// 4.
#[test]
fn an_exclusive_access_right_after_lr_or_sc_waits_a_cycle() {
    let cycles = cycles(riscv_asm!(
        "
        lui a4, 0x20000
        lr.w a0, (a4)
        sc.w a1, a2, (a4)
        lr.w a3, (a4)
        amoadd.w a5, a2, (a4)
        lr.w a3, (a4)
        j .
        "
    ));
    assert_eq!(cycles, [1, 1, 2, 2, 5, 1]);
}

/// An AMO takes four cycles, two for each of its accesses.
///
/// Its result is ready for the next instruction.
///
/// RP2350 datasheet f6dffdf503a8, table 383 and section 3.8.7.9, footnote
/// 3. The table notes a dependent instruction's bubble for LR.W and SC.W
/// but not for the AMOs. The differential tests against Hazard3 check it.
#[test]
fn an_amo_takes_four_cycles() {
    let cycles = cycles(riscv_asm!(
        "
        lui a4, 0x20000
        amoadd.w a0, a1, (a4)
        addi a0, a0, 1
        j .
        "
    ));
    assert_eq!(cycles, [1, 4, 1]);
}

/// An AMO whose write the monitor shoots down tries again, four cycles a
/// try, until the write succeeds.
///
/// RP2350 datasheet f6dffdf503a8, table 383 and section 3.8.7.9, footnote
/// 3.
#[test]
fn an_amo_tries_again_while_the_monitor_shoots_its_write_down() {
    let elf = riscv_asm!(
        "
        lui a4, 0x20000
        li a1, 5
        amoadd.w a0, a1, (a4)
        "
    );
    let (mut cpu, mut bus) = Rigged::after(elf, 2, vec![Exclusive::ShotDown; 2]);
    assert_eq!(cpu.step(&mut bus), Ok(Progress::Done(12)));
    assert_eq!(cpu.x(A0), 0);
    assert_eq!(bus.mem.peek(RAM_BASE, Size::Word), Some(5), "added once");
}

// ---- timing ----

/// Register-register, register-immediate and large-immediate instructions
/// take one cycle, and so do loads and stores without a dependency.
///
/// RP2350 datasheet f6dffdf503a8, table 381.
#[test]
fn integer_instructions_loads_and_stores_take_one_cycle() {
    let cycles = cycles(riscv_asm!(
        march = "rv32i",
        "
        addi a0, zero, 1
        add a1, a0, a0
        sra a2, a1, a0
        lui a4, 0x20000
        auipc a3, 0
        sw a0, 0(a4)
        sb a0, 4(a4)
        lw a5, 0(a4)
        lbu a6, 4(a4)
        j .
        "
    ));
    assert_eq!(cycles, [1; 9]);
}

/// Multiplies take one cycle, and their result is ready for the next
/// instruction.
///
/// MUL_FAST, MULH_FAST and MUL_FASTER are 1. MUL_FASTER retires fast
/// multiply results to stage 2. RP2350 datasheet f6dffdf503a8, tables 382
/// and 387, and Hazard3 documentation 86fc4e3, section 2.3.7.
#[test]
fn multiplies_take_one_cycle() {
    let cycles = cycles(riscv_asm!(
        march = "rv32im",
        "
        mul a0, a1, a2
        add a3, a0, a0
        mulh a4, a0, a3
        mulhsu a5, a4, a4
        mulhu a6, a5, a5
        add a7, a6, a6
        j .
        "
    ));
    assert_eq!(cycles, [1; 6]);
}

/// Divides take 19 cycles, and DIV and REM 20 for a negative dividend.
///
/// That is Hazard3's RTL at commit 86fc4e3, which the differential tests
/// run. RP2350 datasheet f6dffdf503a8, table 382, and Hazard3's manual,
/// section A.2, give a cycle less: 18 for DIVU and REMU, and 18 or 19 for
/// DIV and REM "depending on sign correction".
#[test]
fn division_takes_19_cycles_and_20_for_a_negative_dividend() {
    let cycles = cycles(riscv_asm!(
        march = "rv32im",
        "
        addi a0, zero, 7
        addi a1, zero, -7
        addi a2, zero, 2
        addi a3, zero, -2
        divu a4, a1, a2
        remu a4, a1, a3
        div a4, a0, a2
        div a4, a0, a3
        div a4, a0, zero
        rem a4, a0, a3
        div a4, a1, a2
        div a4, a1, a3
        div a4, a1, zero
        rem a4, a1, a2
        j .
        "
    ));
    assert_eq!(cycles, [1, 1, 1, 1, 19, 19, 19, 19, 19, 19, 20, 20, 20, 20]);
}

/// JAL and JALR take two cycles.
///
/// RP2350 datasheet f6dffdf503a8, table 381.
#[test]
fn jumps_take_two_cycles() {
    let cycles = cycles(riscv_asm!(
        march = "rv32i",
        "
            jal ra, 1f
        1:  addi t0, zero, 16
            jalr zero, 0(t0)
            addi zero, zero, 0
            j .
        "
    ));
    assert_eq!(cycles, [2, 1, 2]);
}

/// A jump to a 32-bit instruction that is not 32-bit aligned takes a cycle
/// more, and running into one does not.
///
/// The instruction is fetched in two halves. RP2350 datasheet f6dffdf503a8,
/// section 3.8.7.9, footnote 1.
#[test]
fn a_jump_to_a_misaligned_32_bit_instruction_takes_a_cycle_more() {
    let cycles = cycles(riscv_asm!(
        march = "rv32i",
        "
            jal zero, 1f
            .2byte 0
        1:  addi a0, zero, 1
            addi a0, a0, 1
            j .
        "
    ));
    assert_eq!(cycles, [3, 1, 1]);
}

/// A branch predicted not taken takes one cycle when it is not taken, and
/// two when it is.
///
/// RP2350 datasheet f6dffdf503a8, table 381 and section 3.8.7.10.
#[test]
fn a_branch_predicted_not_taken_takes_two_cycles_when_taken() {
    let cycles = cycles(riscv_asm!(
        march = "rv32i",
        "
            addi a0, zero, 1
            beq a0, zero, 1f
            bne a0, zero, 1f
            addi zero, zero, 0
        1:  j .
        "
    ));
    assert_eq!(cycles, [1, 1, 2]);
}

/// The datasheet's copy loop: 10 bytes in 52 cycles.
///
/// Five cycles per iteration, as the backward branch is predicted taken
/// from its second time on. The first, taken, and the last, not taken, are
/// mispredicted and cost one cycle each. A store of a loaded value does
/// not wait for it. RP2350 datasheet f6dffdf503a8, section 3.8.7.10.
#[test]
fn the_datasheets_copy_loop_takes_52_cycles_for_10_bytes() {
    let elf = riscv_asm!(
        march = "rv32i",
        "
            lui a0, 0x20000
            la a1, src
            addi a2, zero, 10
        copy_data:
            beqz a2, 2f
            add a2, a2, a1
        1:
            lbu a3, (a1)
            sb a3, (a0)
            addi a0, a0, 1
            addi a1, a1, 1
            bltu a1, a2, 1b
        2:
            j .
        src:
            .ascii \"0123456789\"
        "
    );
    // The loop runs from 24 to 44.
    let in_loop: u32 = trace(elf)
        .into_iter()
        .filter(|&(at, _)| (24..44).contains(&at))
        .map(|(_, cycles)| cycles)
        .sum();
    assert_eq!(in_loop, 52);
    assert_eq!(&run(elf).mem.ram()[..10], b"0123456789");
}

/// A delay loop of a 32-bit ADDI and a backward branch takes two cycles
/// per iteration, once the branch is predicted.
///
/// The first iteration takes three, with the branch mispredicted taken,
/// and so does the last, with it mispredicted not taken. RP2350 datasheet
/// f6dffdf503a8, section 3.8.7.10.1.
#[test]
fn a_delay_loop_takes_two_cycles_per_iteration() {
    let trace = trace(riscv_asm!(
        march = "rv32i",
        "
            addi a0, zero, 3
        1:  addi a0, a0, -1
            bgez a0, 1b
            j .
        "
    ));
    let iterations: Vec<Cycles> = trace[1..].chunks(2).map(|pair| pair[0].1 + pair[1].1).collect();
    assert_eq!(iterations, [3, 2, 2, 3]);
}

/// A predicted branch that is not taken clears the branch target buffer,
/// so it is predicted not taken the next time.
///
/// The branch at 16 runs taken, not taken, taken and not taken. Each time
/// it is mispredicted. RP2350 datasheet f6dffdf503a8, section 3.8.7.10.
#[test]
fn a_predicted_branch_not_taken_is_forgotten() {
    let trace = trace(riscv_asm!(
        march = "rv32i",
        "
            addi a2, zero, 1
            addi a0, zero, 0
            jal zero, 2f
        1:  addi a0, a0, 1
        2:  bltu a0, a2, 1b
            bnez a3, 3f
            addi a3, zero, 1
            addi a0, zero, 0
            jal zero, 2b
        3:  j .
        "
    ));
    let branch: Vec<Cycles> =
        trace.iter().filter(|&&(at, _)| at == 16).map(|&(_, cycles)| cycles).collect();
    assert_eq!(branch, [2, 2, 2, 2]);
}

/// Only backward branches go into the branch target buffer: a forward
/// branch taken twice is mispredicted both times.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.10.
#[test]
fn a_forward_branch_is_not_predicted_taken() {
    let trace = trace(riscv_asm!(
        march = "rv32i",
        "
            addi a1, zero, 2
        1:  bnez a1, 2f
            addi zero, zero, 0
        2:  addi a1, a1, -1
            beqz a1, 3f
            jal zero, 1b
        3:  j .
        "
    ));
    let branch: Vec<Cycles> =
        trace.iter().filter(|&&(at, _)| at == 4).map(|&(_, cycles)| cycles).collect();
    assert_eq!(branch, [2, 2]);
}

/// An instruction that uses a load's result in stage 2, as an operand or
/// an address, waits a cycle for it when it comes right after the load.
///
/// RP2350 datasheet f6dffdf503a8, table 381 and section 3.8.7.9, footnote
/// 2.
#[test]
fn an_instruction_that_needs_a_load_just_before_it_waits_a_cycle() {
    let cycles = cycles(riscv_asm!(
        march = "rv32i",
        "
            lui a4, 0x20000
            sw a4, 8(a4)
            lw a0, 0(a4)
            addi a1, a0, 1
            lw a2, 0(a4)
            addi a3, a1, 1
            lw a6, 8(a4)
            lw a7, 0(a6)
            lw t0, 0(a4)
            bnez t0, 1f
        1:  j .
        "
    ));
    assert_eq!(cycles, [1, 1, 1, 2, 1, 1, 1, 2, 1, 2]);
}

/// A store of a value just loaded does not wait for it: the load's result
/// and the store's data are both in stage 3.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.9, footnote 2.
#[test]
fn a_store_of_a_value_just_loaded_does_not_wait() {
    let cycles = cycles(riscv_asm!(
        march = "rv32i",
        "
        lui a4, 0x20000
        lw a5, 0(a4)
        sw a5, 4(a4)
        j .
        "
    ));
    assert_eq!(cycles, [1, 1, 1]);
}

/// An AMO waits a cycle for a load just before it of its operand in rs2,
/// and SC.W for one of the value it stores, unlike a store.
///
/// That is Hazard3's RTL at commit 86fc4e3, which the differential tests
/// run. RP2350 datasheet f6dffdf503a8, section 3.8.7.9, footnote 2, has a
/// store's data used in stage 3, and says nothing of these.
#[test]
fn an_amo_and_sc_w_wait_for_a_load_of_their_operand() {
    let cycles = cycles(riscv_asm!(
        march = "rv32ia",
        "
        lui a4, 0x20000
        lw a5, 0(a4)
        amoadd.w a3, a5, (a4)
        lw a5, 0(a4)
        sc.w a3, a5, (a4)
        j .
        "
    ));
    assert_eq!(cycles, [1, 1, 5, 1, 2]);
}

/// A CSR instruction with an immediate waits a cycle for a load just before
/// it into the register the immediate's bits would name as rs1.
///
/// That is Hazard3's RTL at commit 86fc4e3, which the differential tests
/// run. RP2350 datasheet f6dffdf503a8, section 3.8.7.9, footnote 2, does
/// not say.
#[test]
fn a_csr_immediate_waits_for_a_load_of_the_register_it_names() {
    let cycles = cycles(riscv_asm!(
        march = "rv32i_zicsr",
        "
        lui a4, 0x20000
        lw t1, 0(a4)
        csrrsi a2, mscratch, 6
        lw t1, 0(a4)
        csrrsi a2, mscratch, 7
        j .
        "
    ));
    assert_eq!(cycles, [1, 1, 2, 1, 1]);
}

/// FENCE with rs1 or rd other than x0 is an illegal instruction, and so is
/// FENCE.I with any of its immediate, rs1 and rd set.
///
/// That is Hazard3's RTL at commit 86fc4e3, which the differential tests
/// run: hdl/rv_opcodes.vh. RISC-V unprivileged ISA 20191213, section 2.7
/// and chapter 3, reserves those fields, and has base implementations
/// ignore them.
#[test]
fn fences_with_reserved_fields_set_are_illegal() {
    for opcode in [0x0003_000F_u32, 0x0000_008F, 0x0010_100F, 0x0000_108F, 0x0001_900F] {
        let image: Vec<u8> = opcode.to_le_bytes().into_iter().chain(HALT.to_le_bytes()).collect();
        let mut machine = Machine::new();
        machine.load(&[microsim_loader::Segment { addr: 0, data: image }]).unwrap();
        machine.reset();
        assert_eq!(
            machine.step(),
            Err(ComponentFault::InvalidOpcode { pc: 0, opcode }),
            "{opcode:#010x}"
        );
    }
}

// ---- CSRs and traps ----

/// CSRRW writes a CSR, CSRRS sets bits and CSRRC clears them, each
/// returning the old value.
///
/// The immediate forms take a 5-bit value.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.22.
#[test]
fn csr_instructions_write_set_and_clear() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li a1, 0xF0F0
        csrrw zero, mscratch, a1
        li a2, 0x0F00
        csrrs a3, mscratch, a2
        li a2, 0x00F0
        csrrc a4, mscratch, a2
        csrrwi a5, mscratch, 0x1F
        csrrsi a6, mscratch, 0x0
        csrrci a7, mscratch, 0x3
        csrr t0, mscratch
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A3), 0xF0F0);
    assert_eq!(machine.cpu.x(A4), 0xFFF0);
    assert_eq!(machine.cpu.x(A5), 0xFF00);
    assert_eq!(machine.cpu.x(A6), 0x1F);
    assert_eq!(machine.cpu.x(A7), 0x1F);
    assert_eq!(machine.cpu.x(T0), 0x1C);
}

/// The CSRs that identify the core read as the RP2350's: misa for RV32IMAC
/// with U-mode and custom extensions, Raspberry Pi's vendor ID, Hazard3's
/// architecture ID, its implementation ID, the hart ID, and no
/// configuration pointer.
///
/// RP2350 datasheet f6dffdf503a8, tables 390 and 439 to 443.
#[test]
fn the_identification_csrs_read_as_the_rp2350s() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        csrr a0, misa
        csrr a1, mvendorid
        csrr a2, marchid
        csrr a3, mimpid
        csrr a4, mhartid
        csrr a5, mconfigptr
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x4090_1105);
    assert_eq!(machine.cpu.x(A1), 0x493);
    assert_eq!(machine.cpu.x(A2), 27);
    assert_eq!(machine.cpu.x(A3), 0x86FC_4E3F);
    assert_eq!(machine.cpu.x(A4), 0);
    assert_eq!(machine.cpu.x(A5), 0);
}

/// After reset, mstatus has machine mode in MPP and interrupts disabled,
/// mtvec is 0x7ffc, and both counters are inhibited.
///
/// RP2350 datasheet f6dffdf503a8, tables 389, 394 and 399.
#[test]
fn the_trap_csrs_reset_as_the_datasheet_says() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        csrr a0, mstatus
        csrr a1, mtvec
        csrr a2, mcountinhibit
        csrr a3, mcycle
        csrr a4, minstret
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x1800);
    assert_eq!(machine.cpu.x(A1), 0x7FFC);
    assert_eq!(machine.cpu.x(A2), 0b101);
    assert_eq!(machine.cpu.x(A3), 0, "mcycle does not count");
    assert_eq!(machine.cpu.x(A4), 0, "minstret does not count");
}

/// Only the implemented bits of the trap CSRs take writes: mstatus's TW,
/// MPRV, MPP, MPIE and MIE, with MPP rounded to M or U-mode by its high
/// bit, all of mtvec but bit 1, all of mepc but bit 0, and mcause's
/// interrupt bit and 4-bit code.
///
/// RP2350 datasheet f6dffdf503a8, tables 389, 394 and 403. For mepc, table
/// 402 calls bits 1 and 0 reserved, but Hazard3's hdl/hazard3_csr.v at
/// commit 86fc4e3 keeps bit 1, as the C extension needs. No test on
/// hardware settles it yet.
#[test]
fn trap_csrs_keep_only_their_implemented_bits() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li a0, -1
        csrw mstatus, a0
        csrr a1, mstatus
        li a0, 0x0800
        csrw mstatus, a0
        csrr a2, mstatus
        li a0, -1
        csrw mtvec, a0
        csrr a3, mtvec
        csrw mepc, a0
        csrr a4, mepc
        csrw mcause, a0
        csrr a5, mcause
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A1), 0x0022_1888);
    assert_eq!(machine.cpu.x(A2), 0, "MPP 1 rounds to U-mode");
    assert_eq!(machine.cpu.x(A3), 0xFFFF_FFFD);
    assert_eq!(machine.cpu.x(A4), 0xFFFF_FFFE);
    assert_eq!(machine.cpu.x(A5), 0x8000_000F);
}

/// The CSRs that Hazard3 hardwires to zero read as zero and ignore
/// writes.
///
/// RP2350 datasheet f6dffdf503a8, tables 396, 397, 400, 404 and 422.
#[test]
fn hardwired_csrs_read_as_zero() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li a0, -1
        csrrw a1, mtval, a0
        csrr a1, mtval
        csrrw a2, mstatush, a0
        csrr a2, mstatush
        csrrw a3, mhpmcounter3, a0
        csrr a3, mhpmcounter3
        csrrw a4, mhpmevent31, a0
        csrr a4, mhpmevent31
        csrrw a5, menvcfg, a0
        csrr a5, menvcfg
        j .
        "
    ));
    for reg in [A1, A2, A3, A4, A5] {
        assert_eq!(machine.cpu.x(reg), 0);
    }
}

/// Once mcountinhibit allows them, mcycle counts cycles and minstret
/// retired instructions, from the instruction after the write to
/// mcountinhibit.
///
/// The instruction that reads a counter is not yet counted in what it
/// reads, and a write sets the counter.
///
/// RP2350 datasheet f6dffdf503a8, tables 399 and 435 to 438. Hazard3's
/// hdl/hazard3_csr.v at commit 86fc4e3 gives a write precedence over the
/// count.
#[test]
fn mcycle_and_minstret_count_once_allowed() {
    let machine = run(riscv_asm!(
        march = "rv32im_zicsr",
        "
        csrw mcountinhibit, zero
        csrr a0, mcycle
        csrr a1, minstret
        divu t0, t0, t1
        csrr a2, cycle
        csrr a3, instret
        li t2, -2
        csrw mcycleh, t2
        csrr a4, mcycleh
        csrr a5, cycleh
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0);
    assert_eq!(machine.cpu.x(A1), 1, "after the csrr of mcycle");
    assert_eq!(machine.cpu.x(A2), 1 + 1 + 19, "two csrrs and a DIVU");
    assert_eq!(machine.cpu.x(A3), 4);
    assert_eq!(machine.cpu.x(A4), 0xFFFF_FFFE);
    assert_eq!(machine.cpu.x(A5), 0xFFFF_FFFE);
}

/// A write to one half of mcycle or minstret leaves the other half
/// counting the instruction that writes.
///
/// Hazard3's hdl/hazard3_csr.v at commit 86fc4e3 counts the whole counter
/// and then sets the half written, in the same cycle. RP2350 datasheet
/// f6dffdf503a8, tables 435 to 438, does not say.
#[test]
fn a_write_to_one_half_of_a_counter_leaves_the_other_counting() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        csrw mcountinhibit, zero
        csrw mcycleh, zero
        csrr a0, mcycle
        csrw minstreth, zero
        csrr a1, minstret
        csrw mcycle, zero
        csrr a2, mcycle
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 1, "the write to mcycleh");
    assert_eq!(machine.cpu.x(A1), 3, "the csrws after mcountinhibit, and the csrr");
    assert_eq!(machine.cpu.x(A2), 0, "the write wins over the count");
}

/// A read of mcycle counts the cycles the instruction reading it waited in
/// stage 2, which it reads at the end of: here for a load before it.
///
/// Hazard3's hdl/hazard3_csr.v at commit 86fc4e3. RP2350 datasheet
/// f6dffdf503a8, section 3.8.7.9, footnote 2, gives the wait.
#[test]
fn a_read_of_mcycle_counts_the_cycles_it_waited_for() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li s0, 0x20000000
        csrw mcountinhibit, zero
        lw t0, 0(s0)
        csrrs a0, mcycle, t0
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 1 + 1, "the lw, and the wait for it");
}

/// ECALL and EBREAK count in minstret, though they trap.
///
/// A misaligned load does not.
///
/// That is Hazard3's RTL at commit 86fc4e3, which the differential tests
/// run: hdl/hazard3_core.v counts them as "x_except_counts_as_retire".
/// RISC-V privileged architecture 20211203, section 3.3.1, says they "are
/// not considered to retire, and should not increment the minstret CSR".
#[test]
fn ecall_and_ebreak_count_as_retired() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        csrw mcountinhibit, zero
        ecall
        csrr a0, minstret
        ebreak
        csrr a1, minstret
        lw t1, 1(zero)
        csrr a2, minstret
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
        "
    ));
    // Each trap, the csrr after it, which the trap counts though it throws
    // it away, its handler's four instructions, and the csrr when it runs.
    // The handler's MRET is followed by erased flash, which is illegal and
    // not counted.
    assert_eq!(machine.cpu.x(A0), 6);
    assert_eq!(machine.cpu.x(A1), 6 + 1 + 6);
    assert_eq!(machine.cpu.x(A2), 13 + 1 + 5);
}

/// A trap counts the instruction after the one that raised it as retired,
/// though it throws it away, even a division.
///
/// That is Hazard3's RTL at commit 86fc4e3, which the differential tests
/// run: hdl/hazard3_core.v counts an instruction as it leaves stage 2, and
/// the next one leaves it as the trap enters, which keeps the divider from
/// starting. RISC-V privileged
/// architecture 20211203, section 3.3.1, counts only instructions that
/// retire. No test on hardware settles it yet.
#[test]
fn a_trap_counts_the_instruction_after_it() {
    let machine = run(riscv_asm!(
        march = "rv32im_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        csrw mcountinhibit, zero
        ecall
        csrr a0, minstret
        ecall
        div a1, a1, a1
        csrr a1, minstret
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
        "
    ));
    // ECALL, the csrr it throws away, and the handler.
    assert_eq!(machine.cpu.x(A0), 6);
    // The csrr, ECALL, the division it throws away, the handler, and the
    // division once it runs.
    assert_eq!(machine.cpu.x(A1), 6 + 1 + 1 + 5 + 1);
}

/// A write to a read-only CSR is an illegal instruction, and so is an
/// access to a CSR Hazard3 does not have, such as time, medeleg, an
/// S-mode one, or a debug CSR outside Debug Mode.
///
/// Reading a read-only CSR is fine.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.4.1 and tables 388, 391
/// and 435.
#[test]
fn illegal_csr_accesses_are_illegal_instructions() {
    let cases: [(&[u8], u32); 6] = [
        (riscv_asm!(march = "rv32i_zicsr", "csrw cycle, a0"), 0xC005_1073),
        (riscv_asm!(march = "rv32i_zicsr", "csrrsi a0, mhartid, 1"), 0xF140_E573),
        (riscv_asm!(march = "rv32i_zicsr", "csrr a0, time"), 0xC010_2573),
        (riscv_asm!(march = "rv32i_zicsr", "csrr a0, medeleg"), 0x3020_2573),
        (riscv_asm!(march = "rv32i_zicsr", "csrr a0, sstatus"), 0x1000_2573),
        (riscv_asm!(march = "rv32i_zicsr", "csrr a0, dcsr"), 0x7B00_2573),
    ];
    for (elf, opcode) in cases {
        assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode });
    }
    let machine = run(riscv_asm!(march = "rv32i_zicsr", "csrr a0, cycle\nj ."));
    assert_eq!(machine.cpu.pc, 4);
}

/// An illegal instruction, where the test allows it, traps with mcause 2
/// and mepc at the instruction, so that a handler can emulate it and
/// return after it.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.4 and 3.8.4.1.
#[test]
fn an_allowed_illegal_instruction_traps() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        .word 0
        li a1, 1
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        addi t1, t6, 4
        csrw mepc, t1
        mret
        "
    ));
    machine.allow_illegal = true;
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (2, 12));
    assert_eq!(machine.cpu.x(A1), 1, "returned after it");
}

/// Without the test's leave, an illegal instruction stops the run, after
/// the core took the trap.
#[test]
fn an_illegal_instruction_stops_the_run_unless_allowed() {
    let mut machine = machine(riscv_asm!(march = "rv32i", ".word 0"));
    assert_eq!(machine.step(), Err(ComponentFault::InvalidOpcode { pc: 0, opcode: 0 }));
    assert_eq!(machine.cpu.pc, 0x7FFC, "at mtvec");
}

/// An instruction that waits a cycle for a load before it, and then raises
/// an exception, takes that cycle too.
///
/// The second lw uses the address the first loads, and is misaligned.
/// RP2350 datasheet f6dffdf503a8, section 3.8.7.9, footnote 2, and
/// Hazard3's hdl/hazard3_core.v at commit 86fc4e3, which the differential
/// tests run, for the exception.
#[test]
fn an_exception_after_a_stall_takes_the_stall() {
    let trace = trace(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        lui a0, 0x20000
        lw a1, 0(a0)
        lw a2, 1(a1)
        lw a2, 1(zero)
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
        "
    ));
    let stalled = trace.iter().find(|&&(at, _)| at == 20).unwrap().1;
    let unstalled = trace.iter().find(|&&(at, _)| at == 24).unwrap().1;
    assert_eq!(stalled, unstalled + 1);
}

/// When a trap squashes the instruction in stage 2, it counts in minstret
/// though it never runs: here the li after ECALL, and the nop after each
/// MRET. So does a CSR instruction that would be illegal, as the core turns
/// CSR accesses off while a trap enters, and an SC.W only if the PMP lets
/// its store through, judged with the reservation the trap ends.
///
/// That is Hazard3's hdl/hazard3_core.v and hdl/hazard3_csr.v at commit
/// 86fc4e3, which the differential tests run: "x_instr_ret" does not look
/// at the trap. The RISC-V privileged architecture 20211203, section 3.3.1,
/// counts only instructions that retire. No test on hardware settles it
/// yet.
#[test]
fn a_trap_counts_the_instruction_it_squashes() {
    let mut machine = machine(riscv_asm!(
        march = "rv32ia_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x080001ff
        csrw pmpaddr0, t0
        li t0, 0x1c
        csrw pmpcfg0, t0
        csrwi 0xbd0, 1
        lui s0, 0x20000
        csrw mcountinhibit, zero
        csrr s1, minstret
        ecall
        li a0, 1
        csrr s2, minstret
        csrr a1, 0x7b0
        csrr a1, 0x7b0
        csrr s3, minstret
        lr.w a2, (s0)
        sc.w a3, a2, (s0)
        sc.w a3, a2, (s0)
        csrr s4, minstret
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
        nop
        "
    ));
    machine.allow_illegal = true;
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    let x = |n| machine.cpu.x(n);
    // The handler's four instructions and the nop its MRET squashes.
    const HANDLER: u32 = 5;
    // The csrr, ECALL, the squashed li, the handler and the li.
    assert_eq!(x(18) - x(9), 1 + 1 + 1 + HANDLER + 1, "ECALL");
    // The csrr, the squashed csrr after each illegal one, and the handler
    // after each.
    assert_eq!(x(19) - x(18), 1 + 1 + HANDLER + 1 + HANDLER, "illegal instructions");
    // The csrr, LR.W, the handler after the first SC.W, and the second
    // SC.W, without a reservation. The squashed SC.W does not count.
    assert_eq!(x(20) - x(19), 1 + 1 + HANDLER + 1, "SC.W");
}

/// When a trap squashes cm.push or cm.pop, the next of its micro-ops is
/// in stage 2, and counts in minstret if it is the last: here after a
/// fault at the last store of a cm.push, but not at the first.
///
/// The nop after the handler's MRET counts as the MRET squashes it.
///
/// Hazard3's hdl/hazard3_core.v and hdl/hazard3_instr_decompress.v at
/// commit 86fc4e3, which the differential tests run. No test on hardware
/// settles it yet.
#[test]
fn a_trap_counts_the_last_micro_op_it_squashes() {
    let machine = run(riscv_asm!(
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x0800000b
        csrw pmpaddr0, t0
        li t0, 0x080001ff
        csrw pmpaddr1, t0
        li t0, 0x1c1e
        csrw pmpcfg0, t0
        csrwi 0xbd0, 3
        csrw mcountinhibit, zero
        csrr s4, minstret
        li sp, 0x20000044
        cm.push {ra, s0-s2}, -16
        csrr s5, minstret
        li sp, 0x20000050
        cm.push {ra, s0-s2}, -16
        csrr s6, minstret
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        addi t6, t6, 2
        csrw mepc, t6
        mret
        nop
        "
    ));
    let x = |n| machine.cpu.x(n);
    // The handler's four instructions and the nop its MRET squashes.
    const HANDLER: u32 = 5;
    // The csrr, the li's two, the squashed last micro-op and the handler.
    assert_eq!(x(21) - x(20), 1 + 2 + 1 + HANDLER, "the last store faults");
    // The csrr, the li's two and the handler.
    assert_eq!(x(22) - x(21), 1 + 2 + HANDLER, "the first store faults");
}

/// ECALL raises cause 11 in machine mode, and EBREAK and C.EBREAK cause 3,
/// each with mepc at the instruction.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.23.
#[test]
fn ecall_and_ebreak_raise_their_exceptions() {
    let ecall = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        ecall
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    assert_eq!((ecall.cpu.x(T5), ecall.cpu.x(T6)), (11, 12));
    let ebreak = run(riscv_asm!(
        march = "rv32ic_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        c.ebreak
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    assert_eq!((ebreak.cpu.x(T5), ebreak.cpu.x(T6)), (3, 12));
}

/// A trap saves mstatus.MIE in MPIE, clears MIE and saves machine mode in
/// MPP. MRET restores MIE from MPIE, sets MPIE and puts U-mode in MPP.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.4.
#[test]
fn traps_and_mret_save_and_restore_the_interrupt_enable() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        csrsi mstatus, 8
        ecall
        csrr a1, mstatus
        j .
        .p2align 2
    trap:
        csrr a0, mstatus
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x1880, "MPP M-mode, MPIE set, MIE clear");
    assert_eq!(machine.cpu.x(A1), 0x0088, "MPP U-mode, MPIE and MIE set");
}

/// Exceptions go to mtvec's base even when mtvec is vectored.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.4.1.
#[test]
fn exceptions_ignore_vectoring() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        ori t0, t0, 1
        csrw mtvec, t0
        ecall
        .p2align 6
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!(machine.cpu.x(T5), 11);
}

/// A trap between LR.W and SC.W ends the reservation, so the SC.W fails.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.13.
#[test]
fn a_trap_ends_the_reservation() {
    let machine = run(riscv_asm!(
        march = "rv32ia_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        lui a4, 0x20000
        lr.w a0, (a4)
        ecall
        sc.w a2, a0, (a4)
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
        "
    ));
    assert_eq!(machine.cpu.x(A2), 1);
}

/// MRET ends the reservation too, so an SC.W after it fails.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.13, names only interrupts
/// and exceptions. Hazard3's hdl/hazard3_core.v at commit 86fc4e3 clears
/// the local monitor on "trap entry/exit". No test on hardware settles it
/// yet.
#[test]
fn mret_ends_the_reservation() {
    let machine = run(riscv_asm!(
        march = "rv32ia_zicsr",
        "
        lui a4, 0x20000
        lr.w a0, (a4)
        la t0, back
        csrw mepc, t0
        mret
    back:
        sc.w a2, a0, (a4)
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 1);
}

/// FENCE.I clears the branch target buffer, so a backward branch taken
/// again after it is mispredicted again, and takes two cycles, as a jump to
/// the next instruction.
///
/// The branch at 12 runs taken, taken and not taken. Without FENCE.I, the
/// second time would be predicted and the third mispredicted. RP2350
/// datasheet f6dffdf503a8, sections 3.8.1.21 and 3.8.7.10. Table 384 does
/// not give FENCE.I's cycles. The differential tests against Hazard3 check
/// them.
#[test]
fn fence_i_clears_the_branch_target_buffer() {
    let trace = trace(riscv_asm!(
        march = "rv32i_zifencei",
        "
            addi a0, zero, 2
        1:  fence.i
            addi a0, a0, -1
            bgez a0, 1b
            j .
        "
    ));
    let at = |pc| -> Vec<Cycles> {
        trace.iter().filter(|&&(at, _)| at == pc).map(|&(_, cycles)| cycles).collect()
    };
    assert_eq!(at(4), [2, 2, 2]);
    assert_eq!(at(12), [2, 2, 1]);
}

/// CSR instructions take one cycle, ECALL and EBREAK three up to the jump
/// to mtvec, and MRET three.
///
/// RP2350 datasheet f6dffdf503a8, table 384, gives MRET "21": 2 with the
/// marker of footnote 1, as in its other tables. Hazard3's RTL at commit
/// 86fc4e3, which the differential tests run, takes 3.
#[test]
fn csr_instructions_traps_and_mret_take_their_cycles() {
    let cycles = cycles(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        ecall
        ebreak
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
        "
    ));
    // auipc, addi, csrw, then ECALL and its handler, then EBREAK and its.
    assert_eq!(cycles[2..], [1, 3, 1, 1, 1, 3, 3, 1, 1, 1, 3]);
}

// ---- U-mode and memory protection ----

/// MRET with U-mode in mstatus.MPP enters U-mode and sets MPP to U-mode.
///
/// ECALL there raises cause 8, and the trap returns to M-mode with U-mode
/// in MPP. MRET to U-mode clears MPRV.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.4 and 3.8.4.1, and the
/// RISC-V privileged architecture 20211203, section 3.1.6.3.
#[test]
fn mret_enters_u_mode_where_ecall_raises_cause_8() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        la t0, user
        csrw mepc, t0
        li t0, 0x20000
        csrw mstatus, t0
        csrr a0, mstatus
        mret
    user:
        ecall
        .p2align 2
    trap:
        csrr t4, mstatus
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x20000, "MPRV with MPP in U-mode");
    assert_eq!(machine.cpu.x(T5), 8);
    assert_eq!(machine.cpu.x(T4), 0, "MPP in U-mode, MPRV clear");
}

/// U-mode may not run MRET, access M-mode's CSRs, or run WFI, h3.block or
/// h3.unblock with mstatus.TW set: each is an illegal instruction.
///
/// It may read cycle and instret, and their high halves, only where
/// mcounteren allows, and write none of them.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.1.22, 3.8.1.23 and
/// 3.8.6.3, and tables 389 and 395.
#[test]
fn u_mode_is_refused_what_needs_m_mode() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t0, -1
        csrw mcounteren, t0
        csrr s2, mcounteren
        li t0, 0b100
        csrw mcounteren, t0
        la t0, user
        csrw mepc, t0
        li t0, 0x200000
        csrw mstatus, t0
        mret
    user:
        mret
        csrr a0, mstatus
        wfi
        slt x0, x0, x0
        slt x0, x0, x1
        csrr a1, cycle
        csrr a2, instret
        csrr a3, instreth
        csrw instret, zero
        ecall
        .p2align 2
    trap:
        slli s1, s1, 4
        csrr t5, mcause
        add s1, s1, t5
        li t6, 8
        beq t5, t6, done
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
    done:
        j .
        "
    ));
    machine.allow_illegal = true;
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    assert_eq!(machine.cpu.x(18), 0b111, "mcounteren keeps CY, TM and IR");
    // MRET, mstatus, WFI, h3.block, h3.unblock, cycle and the write are
    // illegal, then ECALL.
    assert_eq!(machine.cpu.x(9), 0x2222_2228);
}

/// In U-mode, interrupts are taken only with mstatus.MIE set.
///
/// Erratum RP2350-E7, RP2350 datasheet f6dffdf503a8, appendix D.6.3. The
/// RISC-V privileged architecture 20211203, section 3.1.6.1, has M-mode's
/// interrupts always enabled in U-mode, whatever MIE is.
#[test]
fn u_mode_takes_interrupts_only_with_mie_set() {
    for (mstatus, taken) in [(0, false), (0x80, true)] {
        let mut machine = machine(riscv_asm!(
            march = "rv32i_zicsr",
            "
            la t0, trap
            csrw mtvec, t0
            li t0, 0x80
            csrw mie, t0
            la t0, user
            csrw mepc, t0
            csrw mstatus, a0
            mret
        user:
            j .
            .p2align 2
        trap:
            csrr t5, mcause
            j .
            "
        ));
        machine.cpu.set_x(A0, mstatus);
        machine.cpu.timer_interrupt_set(true);
        assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
        assert_eq!(machine.cpu.x(T5) == 0x8000_0007, taken, "mstatus {mstatus:#x}");
    }
}

/// The PMP's registers keep only what the RP2350 implements: regions 0 to
/// 7 take writes, with A only off or NAPOT and the address's top two bits
/// zero.
///
/// Regions 8 to 10 are hardwired, 11 to 15 read as zero, and PMPCFGM0 has
/// a bit for each of regions 0 to 7.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.3, 3.8.3.1 and 3.8.8.1.
#[test]
fn pmp_registers_keep_only_what_the_rp2350_implements() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t0, -1
        csrw pmpaddr0, t0
        csrr a0, pmpaddr0
        csrw pmpaddr8, zero
        csrr a1, pmpaddr8
        csrw pmpaddr11, t0
        csrr a2, pmpaddr11
        csrw pmpcfg2, zero
        csrr a3, pmpcfg2
        csrw pmpcfg3, t0
        csrr a4, pmpcfg3
        li t0, 0x7f7f1008
        csrw pmpcfg1, t0
        csrr a5, pmpcfg1
        li t0, -1
        csrw 0xbd0, t0
        csrr a6, 0xbd0
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x3FFF_FFFF);
    assert_eq!(machine.cpu.x(A1), 0x01FF_FFFF, "ROM, hardwired");
    assert_eq!(machine.cpu.x(A2), 0);
    assert_eq!(machine.cpu.x(A3), 0x001F_1F1F, "NAPOT, RWX and unlocked");
    assert_eq!(machine.cpu.x(A4), 0);
    assert_eq!(machine.cpu.x(A5), 0x1F1F_0000, "TOR and NA4 turn the region off");
    assert_eq!(machine.cpu.x(A6), 0xFF);
}

/// A PMP address register reads its two bits below the 32-byte grain as
/// ones while its region is off, and as zeros once it is enabled.
///
/// That is Hazard3's hdl/hazard3_pmp.v at commit 86fc4e3, which the
/// differential tests run. RP2350 datasheet f6dffdf503a8, section 3.8.3.1,
/// says they are "hardwired to all-ones when the region is enabled". No
/// test on hardware settles it yet.
#[test]
fn an_enabled_regions_address_reads_its_grain_bits_as_zeros() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t0, 0x08000000
        csrw pmpaddr0, t0
        csrr a0, pmpaddr0
        li t0, 0x18
        csrw pmpcfg0, t0
        csrr a1, pmpaddr0
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x0800_0003);
    assert_eq!(machine.cpu.x(A1), 0x0800_0000);
}

/// A PMP configuration byte has R, W and X in the order of erratum RP2350-E6:
/// X in bit 0 and R in bit 2.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.3.2. The RISC-V privileged
/// architecture 20211203, section 3.7.1, has R in bit 0.
#[test]
fn pmp_permissions_are_in_the_order_of_erratum_e6() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x080001ff
        csrw pmpaddr0, t0
        li t0, 0x1c
        csrw pmpcfg0, t0
        la t0, user
        csrw mepc, t0
        csrw mstatus, zero
        mret
    user:
        lui a0, 0x20000
        lw a1, 0(a0)
        li a2, 1
        sw a2, 0(a0)
        li a3, 1
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!((machine.cpu.x(A2), machine.cpu.x(A3)), (1, 0), "the load, not the store");
    assert_eq!(machine.cpu.x(T5), 7);
}

/// U-mode has no permissions where no region matches, but the hardwired
/// regions give it ROM, here the program, and the peripherals.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.3.2 and 3.8.8.1.
#[test]
fn u_mode_has_no_permissions_where_no_region_matches() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        la t0, user
        csrw mepc, t0
        csrw mstatus, zero
        mret
    user:
        lw a0, 0(zero)
        li a1, 1
        lui a2, 0x20000
        lw a3, 0(a2)
        li a4, 1
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!((machine.cpu.x(A1), machine.cpu.x(A4)), (1, 0));
    assert_eq!(machine.cpu.x(T5), 5);
}

/// Where regions overlap, the lowest-numbered one decides: here a 32-byte
/// hole without permissions in a 4 kB region with them.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.3.
#[test]
fn the_lowest_numbered_matching_region_decides() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x0800000b
        csrw pmpaddr0, t0
        li t0, 0x080001ff
        csrw pmpaddr1, t0
        li t0, 0x1e18
        csrw pmpcfg0, t0
        la t0, user
        csrw mepc, t0
        csrw mstatus, zero
        mret
    user:
        lui a0, 0x20000
        li a1, 1
        sw a1, 0x1c(a0)
        sw a1, 0x40(a0)
        sw a1, 0x20(a0)
        li a2, 1
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 0);
    assert_eq!(machine.cpu.x(T5), 7);
    assert_eq!(machine.mem.peek(RAM_BASE + 0x40, Size::Word), Some(1));
    assert_eq!(machine.mem.peek(RAM_BASE + 0x20, Size::Word), Some(0));
}

/// A region's permissions apply to M-mode only once it is locked or its
/// PMPCFGM0 bit is set.
///
/// A locked region ignores writes to its registers.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.3.2.
#[test]
fn m_mode_obeys_only_locked_regions_and_those_in_pmpcfgm0() {
    let cfgm = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x080001ff
        csrw pmpaddr0, t0
        li t0, 0x18
        csrw pmpcfg0, t0
        lui a0, 0x20000
        lw a1, 0(a0)
        li a2, 1
        csrwi 0xbd0, 1
        lw a1, 0(a0)
        li a3, 1
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!((cfgm.cpu.x(A2), cfgm.cpu.x(A3)), (1, 0));
    assert_eq!(cfgm.cpu.x(T5), 5);
    let locked = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x080001ff
        csrw pmpaddr0, t0
        li t0, 0x98
        csrw pmpcfg0, t0
        csrw pmpcfg0, zero
        csrw pmpaddr0, zero
        csrr a4, pmpcfg0
        csrr a5, pmpaddr0
        lui a0, 0x20000
        sw a0, 0(a0)
        li a3, 1
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!((locked.cpu.x(A4), locked.cpu.x(A5)), (0x98, 0x0800_01FC));
    assert_eq!(locked.cpu.x(A3), 0);
    assert_eq!(locked.cpu.x(T5), 7);
}

/// With mstatus.MPRV set, M-mode's loads and stores have the privilege in
/// mstatus.MPP, but its fetches keep M-mode's.
///
/// RP2350 datasheet f6dffdf503a8, table 389, and the RISC-V privileged
/// architecture 20211203, section 3.1.6.3.
#[test]
fn mprv_gives_loads_and_stores_the_privilege_in_mpp() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        lui a0, 0x20000
        lw a1, 0(a0)
        li t0, 0x20000
        csrw mstatus, t0
        li a2, 1
        lw a1, 0(a0)
        li a3, 1
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!((machine.cpu.x(A2), machine.cpu.x(A3)), (1, 0));
    assert_eq!(machine.cpu.x(T5), 5);
}

/// A fetch from a region without X raises the instruction access fault
/// exception, with mepc at the instruction.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.3.2 and 3.8.4.1.
#[test]
fn a_fetch_without_execute_permission_faults() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x080001ff
        csrw pmpaddr0, t0
        li t0, 0x1e
        csrw pmpcfg0, t0
        lui t0, 0x20000
        csrw mepc, t0
        csrw mstatus, zero
        mret
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (1, RAM_BASE));
}

/// A 16-bit instruction just before a region that matches it with a lower
/// number than its own faults, if that region does not allow execution:
/// the check takes the halfword after it too.
///
/// That is Hazard3's hdl/hazard3_pmp.v at commit 86fc4e3, which the
/// differential tests run. RP2350 datasheet f6dffdf503a8, section 3.8.3.3,
/// does not say. No test on hardware settles it yet.
#[test]
fn a_16_bit_instruction_before_a_region_is_checked_against_it() {
    let machine = run(riscv_asm!(
        march = "rv32ic_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        la t0, region
        srli t0, t0, 2
        ori t0, t0, 3
        csrw pmpaddr0, t0
        li t0, 0x18
        csrw pmpcfg0, t0
        la t0, edge
        csrw mepc, t0
        csrw mstatus, zero
        mret
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        la t4, edge
        j .
        .balign 32
        .space 30
    edge:
        c.nop
    region:
        c.j .
        "
    ));
    assert_eq!(machine.cpu.x(T5), 1);
    assert_eq!(machine.cpu.x(T6), machine.cpu.x(T4), "at the c.nop");
}

/// A 32-bit instruction that a region only half covers faults, in M-mode
/// too and though the region and the one after it allow execution.
///
/// Region 0 covers bytes 0 to 63, and the instruction is at 62. RP2350
/// datasheet f6dffdf503a8, section 3.8.3.3.
#[test]
fn an_instruction_across_a_region_edge_faults_in_any_mode() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        .option norelax
        la t0, trap
        csrw mtvec, t0
        li t0, 7
        csrw pmpaddr0, t0
        li t0, 0x1f
        csrw pmpcfg0, t0
        j 1f
        .org 0x3e
    1:  li a0, 1
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0);
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (1, 0x3E));
}

/// LR.W raises the load access fault exception where the PMP refuses the
/// read.
///
/// SC.W raises the store/AMO one where it refuses the write, but only
/// with a reservation: without one, it makes no access.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.1.13 and 3.8.3.2.
#[test]
fn lr_and_sc_fault_where_the_pmp_refuses_them() {
    let lr = run(riscv_asm!(
        march = "rv32ia_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        la t0, user
        csrw mepc, t0
        csrw mstatus, zero
        mret
    user:
        lui a0, 0x20000
        sc.w a1, a1, (a0)
        lr.w a2, (a0)
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!(lr.cpu.x(A1), 1, "the SC.W failed without a fault");
    assert_eq!(lr.cpu.x(T5), 5);
    let sc = run(riscv_asm!(
        march = "rv32ia_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x080001ff
        csrw pmpaddr0, t0
        li t0, 0x1c
        csrw pmpcfg0, t0
        la t0, user
        csrw mepc, t0
        csrw mstatus, zero
        mret
    user:
        lui a0, 0x20000
        lr.w a2, (a0)
        li a1, 1
        sc.w a1, a1, (a0)
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!(sc.cpu.x(T5), 7);
    assert_eq!(sc.mem.peek(RAM_BASE, Size::Word), Some(0));
}

/// An AMO whose read or write the PMP refuses locks the core up, and
/// changes nothing.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.3.2 and 3.8.4.1, has it
/// raise the store/AMO access fault exception. Hazard3's
/// hdl/hazard3_core.v at commit 86fc4e3 waits for ever for the access the
/// PMP stopped, which Hazard3 fixed in commit 7c0c401, after the RP2350's.
/// The differential tests check it. No test on hardware settles it yet.
#[test]
fn an_amo_the_pmp_refuses_locks_the_core_up() {
    for cfg in [0x18, 0x1C] {
        let mut machine = machine(riscv_asm!(
            march = "rv32ia_zicsr",
            "
            la t0, trap
            csrw mtvec, t0
            li t0, 0x080001ff
            csrw pmpaddr0, t0
            csrw pmpcfg0, a0
            la t0, user
            csrw mepc, t0
            csrw mstatus, zero
            mret
        user:
            lui a0, 0x20000
            li a1, 1
            amoadd.w a2, a1, (a0)
            .p2align 2
        trap:
            csrr t5, mcause
            j .
            "
        ));
        machine.cpu.set_x(A0, cfg);
        let Err(ComponentFault::Lockup { pc, .. }) = machine.run(MAX_STEPS as u64) else {
            panic!("cfg {cfg:#x}: no lockup");
        };
        assert_eq!(machine.mem.peek(pc, Size::Word), Some(0x00B5_262F), "at the AMO");
        assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(0));
    }
}

/// cm.push raises the store/AMO access fault exception at the first store
/// the PMP refuses, and leaves sp as it was, though earlier stores are
/// done.
///
/// The stores go to 0x38 to 0x44, and region 0 allows writes below 0x40
/// only. PMPCFGM0 applies the regions to M-mode. Zc v1.0.3-1, section 3.4,
/// and RP2350 datasheet f6dffdf503a8, section 3.8.3.2.
#[test]
fn cm_push_faults_where_the_pmp_refuses_a_store() {
    let machine = run(riscv_asm!(
        "
        la t0, trap
        csrw mtvec, t0
        li t0, 0x0800000b
        csrw pmpaddr0, t0
        li t0, 0x080001ff
        csrw pmpaddr1, t0
        li t0, 0x1c1e
        csrw pmpcfg0, t0
        csrwi 0xbd0, 3
        li sp, 0x20000048
        li ra, 1
        li s0, 2
        li s1, 3
        li s2, 4
        cm.push {ra, s0-s2}, -16
        .p2align 2
    trap:
        csrr t5, mcause
        j .
        "
    ));
    assert_eq!(machine.cpu.x(T5), 7);
    assert_eq!(machine.cpu.x(2), RAM_BASE + 0x48);
    let stored: Vec<u32> =
        (0..4).map(|i| machine.mem.peek(RAM_BASE + 0x38 + 4 * i, Size::Word).unwrap()).collect();
    assert_eq!(stored, [1, 2, 0, 0]);
}

// ---- interrupts ----

/// The interrupt CSRs reset with every interrupt disabled and none
/// pending, and MEICONTEXT.NOIRQ set.
///
/// RP2350 datasheet f6dffdf503a8, tables 393, 405, 427, 429, 430, 432 and
/// 433.
#[test]
fn the_interrupt_csrs_reset_disabled() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        csrr a0, mie
        csrr a1, mip
        csrr a2, 0xbe0
        csrr a3, 0xbe2
        csrr a4, 0xbe3
        csrr a5, 0xbe5
        csrr a6, 0xbf0
        csrr a7, 0xbe4
        j .
        "
    ));
    for reg in [A0, A1, A2, A3, A4, A6] {
        assert_eq!(machine.cpu.x(reg), 0);
    }
    assert_eq!(machine.cpu.x(A5), 0x8000, "MEICONTEXT.NOIRQ");
    assert_eq!(machine.cpu.x(A7), 0x8000_0000, "MEINEXT.NOIRQ");
}

/// mie keeps MEIE, MTIE and MSIE. mip follows the interrupts, and writes
/// to it are ignored. msleep keeps its three bits.
///
/// RP2350 datasheet f6dffdf503a8, tables 393, 405 and 433. Table 405 calls
/// mip.MTIP and mip.MSIP RW, but Hazard3's hdl/hazard3_csr.v at commit
/// 86fc4e3 ignores writes to mip, and drives both from their lines. No test
/// on hardware settles it yet.
#[test]
fn mie_mip_and_msleep_keep_their_bits() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, -1
        csrw mie, t1
        csrr a0, mie
        csrw mip, t1
        csrr a1, mip
        csrw 0xbf0, t1
        csrr a2, 0xbf0
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x888);
    assert_eq!(machine.cpu.x(A1), 0);
    assert_eq!(machine.cpu.x(A2), 0b111);
}

/// An external interrupt is taken only once it is enabled in MEIEA, in
/// mie.MEIE and in mstatus.MIE. MEIPA shows it pending all along, and mip.MEIP
/// once MEIEA enables it.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.4.2 and 3.8.6.1.2.
#[test]
fn an_external_interrupt_needs_all_three_enables() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        csrr a0, mip
        csrrsi a1, 0xbe1, 0
        li t1, 1 << 21
        csrs 0xbe0, t1
        csrr a2, mip
        csrsi mstatus, 8
        li t1, 0x800
        csrs mie, t1
        li a3, 1
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    machine.cpu.irq_lines_set(1 << 5);
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    assert_eq!(machine.cpu.x(A0), 0, "not enabled in MEIEA");
    assert_eq!(machine.cpu.x(A1), 1 << 21, "pending in MEIPA");
    assert_eq!(machine.cpu.x(A2), 0x800, "MEIP");
    assert_eq!(machine.cpu.x(A3), 0, "taken before the li");
    assert_eq!(machine.cpu.x(T5), 0x8000_000B);
    assert_eq!(machine.cpu.x(T6), 48, "the li's address");
}

/// An interrupt is taken between instructions, with mepc at the next one.
///
/// Its entry takes two cycles, and the instruction in stage 2 as it
/// enters counts as retired, though it does not run.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.4, does not give the cycles.
/// They and the count are Hazard3's hdl/hazard3_core.v at commit 86fc4e3,
/// which the differential tests run: its trap enters in the first cycle,
/// and "x_instr_ret" does not look at the trap. The RISC-V privileged
/// architecture 20211203, section 3.3.1, counts only instructions that
/// retire. No test on hardware settles it yet.
#[test]
fn an_interrupt_is_taken_between_instructions() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        csrw mcountinhibit, zero
        li t1, 0x80
        csrs mie, t1
        csrsi mstatus, 8
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        csrr a0, minstret
        j .
        "
    ));
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    let wait = machine.cpu.pc;
    let retired = machine.cpu.x(A0);
    machine.cpu.timer_interrupt_set(true);
    assert_eq!(machine.step(), Ok(2));
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (0x8000_0007, wait));
    // The csrr of minstret counts the csrws, the csrs, the csrsi, the li,
    // one j and two csrrs, and the j the entry squashed.
    assert_eq!(machine.cpu.x(A0), retired + 7);
}

/// An interrupt that an instruction enables is taken in the cycle after the
/// one it changes the CSR in: after csrsi on mstatus, at once, and after
/// MRET, before the instruction it returns to reaches stage 2.
///
/// Hazard3's hdl/hazard3_csr.v at commit 86fc4e3, which the differential
/// tests run. RP2350 datasheet f6dffdf503a8, section 3.8.4.2, does not give
/// the cycles. No test on hardware settles it yet.
#[test]
fn an_interrupt_an_instruction_enables_is_taken_the_cycle_after() {
    let mut csrsi = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 0x80
        csrs mie, t1
        csrsi mstatus, 8
        j .
        "
    ));
    csrsi.cpu.timer_interrupt_set(true);
    let cycles: Vec<_> = (0..4).map(|_| csrsi.step()).collect();
    assert_eq!(cycles, [Ok(1), Ok(1), Ok(1), Ok(2)], "li, csrs, csrsi, the entry");
    let mut mret = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 0x80
        csrs mie, t1
        la t0, back
        csrw mepc, t0
        li t0, 0x1880
        csrw mstatus, t0
        mret
    back:
        j .
        "
    ));
    mret.cpu.timer_interrupt_set(true);
    let cycles: Vec<_> = (0..10).map(|_| mret.step()).collect();
    assert_eq!(cycles[8..], [Ok(2), Ok(2)], "MRET, the entry");
    assert_eq!(mret.cpu.pc, 0x7FFC, "at mtvec");
}

/// With mtvec vectored, an interrupt goes to 4 times its cause past the
/// base.
///
/// When several are ready, the external one goes first, then the software
/// one, then the timer.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.4.2.
#[test]
fn vectored_interrupts_go_to_their_entry_in_priority_order() {
    let elf = riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, vectors
        ori t0, t0, 1
        csrw mtvec, t0
        li t1, 1 << 16
        csrs 0xbe0, t1
        li t1, 0x888
        csrs mie, t1
        csrsi mstatus, 8
        j .
        .p2align 6
    vectors:
        j .
        .org vectors + 12
        li a3, 3
        j .
        .org vectors + 28
        li a3, 7
        j .
        .org vectors + 44
        li a3, 11
        j .
        "
    );
    let taken = |timer, software, external| {
        let mut machine = machine(elf);
        machine.cpu.timer_interrupt_set(timer);
        machine.cpu.software_interrupt_set(software);
        machine.cpu.irq_lines_set(u64::from(external));
        assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
        machine.cpu.x(A3)
    };
    assert_eq!(taken(true, false, false), 7);
    assert_eq!(taken(false, true, false), 3);
    assert_eq!(taken(true, true, false), 3);
    assert_eq!(taken(true, true, true), 11);
}

/// MEINEXT shows the highest-priority interrupt that is pending and
/// enabled, the lowest-numbered on a tie, shifted left by two.
///
/// Writing MEINEXT.UPDATE loads MEICONTEXT from it, with PREEMPT one
/// above its priority, after which mip.MEIP ignores interrupts below
/// that.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.6.1.3 to 3.8.6.1.5.
#[test]
fn meinext_shows_the_highest_priority_interrupt() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 0b1110 << 16
        csrs 0xbe0, t1
        li t1, 2 << 20 | 5 << 24 | 5 << 28
        csrw 0xbe3, t1
        csrr a0, 0xbe4
        csrr a1, mip
        csrrsi a2, 0xbe4, 1
        csrr a3, 0xbe5
        csrr a4, mip
        j .
        "
    ));
    machine.cpu.irq_lines_set(0b1110);
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    assert_eq!(machine.cpu.x(A0), 2 << 2, "IRQ 2 and 3 tie at priority 5");
    assert_eq!(machine.cpu.x(A1), 0x800);
    assert_eq!(machine.cpu.x(A2), 2 << 2);
    assert_eq!(machine.cpu.x(A3), 6 << 16 | 2 << 4, "PREEMPT 6, IRQ 2");
    assert_eq!(machine.cpu.x(A4), 0, "nothing reaches priority 6");
}

/// A force bit in MEIFA makes its interrupt pending, until a read of
/// MEINEXT shows that interrupt.
///
/// A CSRRW with rd x0 does not read, so it leaves the bit. An update from
/// MEINEXT with no interrupt to show sets MEICONTEXT.PREEMPT to 0x10,
/// which no interrupt reaches.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.6.1.2 and 3.8.6.1.5 and
/// table 429, and RISC-V unprivileged ISA 20191213, section 9.1.
#[test]
fn reading_meinext_clears_the_force_bit_it_shows() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 1 << 30 | 2
        csrs 0xbe0, t1
        csrs 0xbe2, t1
        csrrsi a0, 0xbe1, 2
        csrw 0xbe4, zero
        csrrsi a1, 0xbe2, 2
        csrr a2, 0xbe4
        csrrsi a3, 0xbe2, 2
        csrr a4, 0xbe4
        csrrsi zero, 0xbe4, 1
        csrr a5, 0xbe5
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 1 << 30, "IRQ 46 pending");
    assert_eq!(machine.cpu.x(A1), 1 << 30, "still forced");
    assert_eq!(machine.cpu.x(A2), 46 << 2);
    assert_eq!(machine.cpu.x(A3), 0);
    assert_eq!(machine.cpu.x(A4), 0x8000_0000);
    assert_eq!(machine.cpu.x(A5), 0x10 << 16 | 0x8000, "no interrupt: no preemption");
}

/// The array CSRs cover the RP2350's 52 interrupts: bits for interrupts
/// past them do not stick, and their windows read as zero.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.6.1.2 and tables 387 and
/// 427.
#[test]
fn the_interrupt_arrays_end_at_the_last_interrupt() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 0xFFFF0003
        csrw 0xbe0, t1
        csrrsi a0, 0xbe0, 3
        csrrsi a1, 0xbe1, 3
        li t1, 0xFFFF000D
        csrw 0xbe3, t1
        csrrsi a2, 0xbe3, 13
        csrrsi a3, 0xbe0, 4
        j .
        "
    ));
    machine.cpu.irq_lines_set(u64::MAX);
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    assert_eq!(machine.cpu.x(A0), 0xF << 16, "IRQ 48 to 51");
    assert_eq!(machine.cpu.x(A1), 0xF << 16);
    assert_eq!(machine.cpu.x(A2), 0, "IRQ 52 to 55");
    assert_eq!(machine.cpu.x(A3), 0);
}

/// MEIPRA's window index has seven bits, so index 32 is not index 0.
///
/// RP2350 datasheet f6dffdf503a8, table 430, gives MEIPRA.INDEX five bits,
/// as for the other arrays. Hazard3's hdl/hazard3_irq_ctrl.v at commit
/// 86fc4e3 uses seven, for 128 windows of four priorities. No test on
/// hardware settles it yet.
#[test]
fn meipra_takes_a_seven_bit_index() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 0xFFFF0020
        csrw 0xbe3, t1
        csrr a0, 0xbe3
        li t1, 0xFFFF0000
        csrw 0xbe3, t1
        csrr a1, 0xbe3
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0);
    assert_eq!(machine.cpu.x(A1), 0xFFFF_0000);
}

/// Entry to the external interrupt vector pushes MEICONTEXT's priority
/// stack, with PREEMPT one above the interrupt's priority, and sets
/// MRETEIRQ. MRET then pops it.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.6.1.5.
#[test]
fn an_external_interrupt_pushes_the_priority_stack() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t1, 1 << 19
        csrs 0xbe0, t1
        li t1, 7 << 28
        csrw 0xbe3, t1
        li t1, 0x800
        csrs mie, t1
        csrsi mstatus, 8
        li t1, 1 << 19
        csrs 0xbe2, t1
        csrr a1, 0xbe5
        j .
        .p2align 2
    trap:
        csrr a0, 0xbe5
        csrr t4, 0xbe4
        mret
        "
    ));
    assert_eq!(machine.cpu.x(A0), 8 << 16 | 0x8000 | 1, "PREEMPT 8, MRETEIRQ");
    assert_eq!(machine.cpu.x(T4), 3 << 2);
    assert_eq!(machine.cpu.x(A1), 0x8000, "popped");
}

/// MRET pops the priority stack only with MRETEIRQ set, which any trap
/// other than the external interrupt clears.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.6.1.5 and table 432.
#[test]
fn mret_pops_the_priority_stack_only_after_an_external_interrupt() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t1, 0x25030001
        csrw 0xbe5, t1
        ecall
        csrr a1, 0xbe5
        li t1, 0x25030001
        csrw 0xbe5, t1
        la t0, popped
        csrw mepc, t0
        li t1, 0x1800
        csrs mstatus, t1
        mret
    popped:
        csrr a2, 0xbe5
        j .
        .p2align 2
    trap:
        csrr a0, 0xbe5
        csrr t6, mepc
        addi t6, t6, 4
        csrw mepc, t6
        mret
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x2503_0000, "ECALL cleared MRETEIRQ");
    assert_eq!(machine.cpu.x(A1), 0x2503_0000, "nothing popped");
    assert_eq!(machine.cpu.x(A2), 0x0205_0000, "popped");
}

/// MEICONTEXT.CLEARTS clears mie.MTIE and mie.MSIE and reads them in
/// MTIESAVE and MSIESAVE. Writing those back sets them again.
///
/// A CSRRC does not act on CLEARTS.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.6.1.5 and table 432, and
/// Hazard3's hdl/hazard3_irq_ctrl.v at commit 86fc4e3 for the CSRRC.
#[test]
fn meicontext_saves_and_restores_the_timer_and_software_enables() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 0x88
        csrs mie, t1
        csrrsi a0, 0xbe5, 2
        csrr a1, mie
        csrw 0xbe5, a0
        csrr a2, mie
        csrrci a3, 0xbe5, 2
        csrr a4, mie
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0x8000 | 0b1100);
    assert_eq!(machine.cpu.x(A1), 0);
    assert_eq!(machine.cpu.x(A2), 0x88);
    assert_eq!(machine.cpu.x(A3), 0x8000);
    assert_eq!(machine.cpu.x(A4), 0x88);
}

/// WFI sleeps until an interrupt is pending and enabled in mie, even with
/// mstatus.MIE clear.
///
/// Then it carries on without taking it. mcycle counts while the core
/// sleeps.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.1.23 and 3.8.6.3.
#[test]
fn wfi_sleeps_until_an_enabled_interrupt_is_pending() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        csrw mcountinhibit, zero
        li t1, 0x80
        csrs mie, t1
        wfi
        csrr a0, mcycle
        j .
        "
    ));
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Asleep));
    assert_eq!(machine.step(), Ok(0));
    machine.cpu.software_interrupt_set(true);
    assert_eq!(machine.step(), Ok(0), "MSIE is clear");
    let now = machine.cycles();
    machine.cpu.skip_until(now + 100);
    machine.cpu.timer_interrupt_set(true);
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    // The li, the csrs and the WFI's two cycles, then the sleep.
    assert_eq!(machine.cpu.x(A0), 1 + 1 + 2 + 100);
}

/// An interrupt that wakes WFI with mstatus.MIE set is taken, with mepc at
/// the instruction after the WFI.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.23.
#[test]
fn an_interrupt_that_wakes_wfi_returns_after_it() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        li t1, 0x8
        csrs mie, t1
        csrsi mstatus, 8
        wfi
        j .
        .p2align 2
    trap:
        csrr t6, mepc
        j .
        "
    ));
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Asleep));
    machine.cpu.software_interrupt_set(true);
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    assert_eq!(machine.cpu.x(T6), 28);
}

/// WFI with an interrupt already pending and enabled falls through at
/// once, in two cycles.
///
/// The second is a stall, in which the instruction after it waits.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.23 and table 384. Hazard3's
/// hdl/hazard3_core.v at commit 86fc4e3 stalls stage 3 while the WFI is
/// there, and the differential tests check where the cycle falls.
#[test]
fn wfi_with_an_interrupt_ready_falls_through_in_two_cycles() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 0x80
        csrs mie, t1
        wfi
        addi a0, a0, 1
        j .
        "
    ));
    machine.cpu.timer_interrupt_set(true);
    let cycles = [machine.step(), machine.step(), machine.step(), machine.step()];
    assert_eq!(cycles, [Ok(1), Ok(1), Ok(1), Ok(2)]);
    assert!(!machine.cpu.sleeping());
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
}

/// A jump just after WFI goes out in the cycle it waits for the WFI, so
/// that it takes no longer than it would without.
///
/// Hazard3's hdl/hazard3_core.v at commit 86fc4e3, which the differential
/// tests run. RP2350 datasheet f6dffdf503a8, table 384, gives WFI two
/// cycles, and does not say how they overlap.
#[test]
fn a_jump_after_wfi_goes_out_while_it_waits() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 0x80
        csrs mie, t1
        wfi
        j 1f
    1:  j .
        "
    ));
    machine.cpu.timer_interrupt_set(true);
    let cycles = [machine.step(), machine.step(), machine.step(), machine.step()];
    assert_eq!(cycles, [Ok(1), Ok(1), Ok(1), Ok(2)]);
    assert_eq!(machine.cpu.pc, 16);
}

/// WFI with msleep.POWERDOWN stops the run on a chip that does not say how long
/// it takes to give the core its power back.
///
/// RP2350 datasheet f6dffdf503a8, table 433.
#[test]
fn wfi_without_power_on_a_chip_that_does_not_model_it_stops_the_run() {
    for elf in [
        riscv_asm!(march = "rv32i_zicsr", "csrwi 0xbf0, 2\nwfi"),
        riscv_asm!(march = "rv32i_zicsr", "csrwi 0xbf0, 3\nwfi"),
    ] {
        let what = "WFI with msleep.POWERDOWN";
        assert_eq!(fault(elf), ComponentFault::Unsupported { pc: 4, what });
    }
}

/// With msleep.DEEPSLEEP the core has no clock while it sleeps, so that mcycle
/// stands still, and wakes a cycle later.
///
/// RP2350 datasheet f6dffdf503a8, table 433: "This adds one cycle to the wakeup
/// latency."
#[test]
fn a_core_without_its_clock_does_not_count_cycles() {
    let elf = riscv_asm!(
        march = "rv32i_zicsr",
        "
        csrw mcountinhibit, zero
        csrw 0xbf0, a0
        slt x0, x0, x0
        csrr a0, mcycle
        j .
        "
    );
    for (msleep, counted, wake) in [(4, 100, 1), (5, 0, 2), (1, 100, 1)] {
        let mut machine = machine(elf);
        machine.cpu.set_x(A0, msleep);
        assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Asleep));
        let now = machine.cycles();
        machine.cpu.skip_until(now + 100);
        machine.cpu.unblock();
        assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
        // The cycles before the sleep, and the one that a plain wake takes.
        assert_eq!(machine.cpu.x(A0), 3 + counted + 1, "{msleep}");
        // The wake, the read of mcycle and the jump to itself.
        assert_eq!(machine.cycles() - now, 100 + wake + 4, "{msleep}");
    }
}

/// h3.block sleeps until an unblock signal comes, which wakes it a cycle
/// after it comes. mcycle counts while the core sleeps.
///
/// h3.block is `slt x0, x0, x0`. RP2350 datasheet f6dffdf503a8, section
/// 3.8.6.3.1. The cycle is Hazard3's hdl/hazard3_power_ctrl.v at commit
/// 86fc4e3, which latches the signal before it wakes the core.
#[test]
fn h3_block_sleeps_until_an_unblock_signal() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        csrw mcountinhibit, zero
        slt x0, x0, x0
        csrr a0, mcycle
        j .
        "
    ));
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Asleep));
    assert_eq!(machine.step(), Ok(0));
    let now = machine.cycles();
    machine.cpu.skip_until(now + 100);
    machine.cpu.unblock();
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
    // h3.block's two cycles, the sleep, and the cycle the wake takes.
    assert_eq!(machine.cpu.x(A0), 2 + 100 + 1);
    assert_eq!(machine.cpu.pc, 12);
}

/// With msleep.POWERDOWN, and SLEEPONBLOCK for h3.block, the core wakes later,
/// by a cycle and those that the chip takes to give it its power.
///
/// RP2350 datasheet f6dffdf503a8, table 433. The cycles are those of Hazard3's
/// hdl/hazard3_power_ctrl.v at commit 86fc4e3.
#[test]
fn a_core_that_released_its_power_wakes_once_it_has_it_back() {
    for (msleep, late) in [(0, 0), (2, 0), (6, 1 + 5)] {
        let elf = riscv_asm!(
            march = "rv32i_zicsr",
            "
            csrw mcountinhibit, zero
            csrw 0xbf0, a0
            slt x0, x0, x0
            csrr a0, mcycle
            j .
            "
        );
        let mut machine = machine(elf);
        machine.cpu = Cpu::new(Config { power_up: Some(5), ..CONFIG });
        machine.cpu.set_x(A0, msleep);
        assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Asleep));
        assert_eq!(machine.step(), Ok(0));
        let now = machine.cycles();
        machine.cpu.skip_until(now + 100);
        machine.cpu.unblock();
        assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
        // As in the test above, with the write of msleep.
        assert_eq!(machine.cpu.x(A0), 3 + 100 + 1 + late, "{msleep}");
    }
}

/// h3.block wakes, or falls through, for an interrupt that would end a
/// WFI: one pending and enabled in mie, whatever mstatus.MIE says.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.1.23 and 3.8.6.3.1.
#[test]
fn h3_block_wakes_for_an_interrupt_as_wfi_does() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        li t1, 0x80
        csrs mie, t1
        slt x0, x0, x0
        slt x0, x0, x0
        j .
        "
    ));
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Asleep));
    machine.cpu.timer_interrupt_set(true);
    assert_eq!(machine.step(), Ok(2), "the second h3.block falls through");
    assert!(!machine.cpu.sleeping());
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Halted));
}

/// The unblock signal is sticky: the next h3.block falls through, and
/// takes the signal, so the one after it sleeps.
///
/// An h3.block that an interrupt makes fall through takes it too.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.4 and 3.8.6.3.1.
#[test]
fn an_unblock_signal_lets_one_h3_block_through() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i_zicsr",
        "
        slt x0, x0, x0
        li t1, 0x80
        csrs mie, t1
        slt x0, x0, x0
        csrc mie, t1
        slt x0, x0, x0
        j .
        "
    ));
    machine.cpu.unblock();
    assert_eq!(machine.step(), Ok(1));
    assert!(!machine.cpu.sleeping());
    machine.cpu.unblock();
    machine.cpu.timer_interrupt_set(true);
    assert_eq!(machine.run(MAX_STEPS as u64), Ok(Stop::Asleep));
    assert_eq!(machine.cpu.pc, 24, "the last h3.block, at 20, sleeps");
}

/// h3.unblock sends an unblock signal, which the RP2350 feeds back to the
/// core that sent it, as the bare machine does: the next h3.block falls
/// through. h3.unblock takes a cycle, and h3.block two as WFI does, the
/// second while what comes next waits.
///
/// h3.unblock is `slt x0, x0, x1`. RP2350 datasheet f6dffdf503a8, sections
/// 3.4 and 3.8.6.3.2.
#[test]
fn h3_unblock_unblocks_the_core_that_runs_it() {
    let mut machine = machine(riscv_asm!(
        march = "rv32i",
        "
        slt x0, x0, x1
        slt x0, x0, x0
        slt x0, x0, x0
        "
    ));
    assert_eq!([machine.step(), machine.step(), machine.step()], [Ok(1), Ok(1), Ok(2)]);
    assert!(machine.cpu.sleeping(), "the second h3.block sleeps");
    // A core on its own sends the signal to whoever runs it.
    let mut cpu = machine.cpu.clone();
    cpu.reset();
    assert!(!cpu.unblock_take());
    let mut mem = machine.mem;
    assert_eq!(cpu.step(&mut mem), Ok(Progress::Done(1)));
    assert!(cpu.unblock_take());
    assert!(!cpu.unblock_take(), "the signal is a pulse");
}

/// SLTs to x0 other than h3.block and h3.unblock are no-ops.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.6.3.
#[test]
fn other_slts_to_x0_are_no_ops() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        slt x0, x1, x0
        slt x0, x0, x2
        j .
        "
    ));
    assert_eq!(machine.cpu.pc, 8);
}

/// h3.block is a plain stall unless msleep.SLEEPONBLOCK is set.
///
/// With it set, h3.block with msleep.POWERDOWN stops the run on a chip that
/// does not model that.
///
/// RP2350 datasheet f6dffdf503a8, table 433.
#[test]
fn h3_block_without_power_on_a_chip_that_does_not_model_it_stops_the_run() {
    for msleep in [2, 3] {
        let elf = riscv_asm!(
            march = "rv32i_zicsr",
            "
            csrw 0xbf0, a0
            slt x0, x0, x1
            slt x0, x0, x0
            j .
            "
        );
        let mut stall = machine(elf);
        stall.cpu.set_x(A0, msleep);
        assert_eq!(stall.run(MAX_STEPS as u64), Ok(Stop::Halted));
        let mut deep = machine(elf);
        deep.cpu.set_x(A0, msleep | 4);
        let what = "h3.block with msleep.SLEEPONBLOCK and msleep.POWERDOWN";
        assert_eq!(deep.run(MAX_STEPS as u64), Err(ComponentFault::Unsupported { pc: 8, what }));
    }
}

// ---- what stops the run ----

/// Instructions and CSRs for hardware the core does not model yet stop the
/// run, named.
#[test]
fn instructions_outside_rv32imac_stop_the_run() {
    let tselect = fault(riscv_asm!(march = "rv32i_zicsr", "csrr a0, tselect"));
    assert_eq!(tselect, ComponentFault::Unsupported { pc: 0, what: "a trigger CSR (debug)" });
}

/// An encoding that is no instruction stops the run with its opcode.
///
/// LD, funct3 3 of LOAD, is RV64 only. RISC-V unprivileged ISA 20191213,
/// chapter 24.
#[test]
fn an_encoding_that_is_no_instruction_stops_the_run() {
    let fault = fault(riscv_asm!(march = "rv32i", ".word 0x00003003"));
    assert_eq!(fault, ComponentFault::InvalidOpcode { pc: 0, opcode: 0x0000_3003 });
}

// ---- the bus ----

/// A bus that leaves every data access to whoever runs the core.
struct Deferred {
    code: Vec<u8>,
    /// Whether the global monitor grants reservations, which then hold.
    reserves: bool,
}

impl Bus for Deferred {
    /// The access: its address, size, and the value of a write.
    type Io = (u32, Size, Option<u32>);

    /// The code, from address 0, and illegal instructions up to 0x100.
    ///
    /// A fetch past them fails.
    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
        let at = addr as usize;
        match self.code.get(at..at + 2) {
            Some(half) => Ok(Answer::Now(u16::from_le_bytes([half[0], half[1]]))),
            None if addr < 0x100 => Ok(Answer::Now(0)),
            None => Err(ComponentFault::BadProgramAddress { word_addr: addr }),
        }
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        _: Cycles,
    ) -> Result<Answer<u32, Self::Io>, ComponentFault> {
        Ok(Answer::Io((addr, size, None)))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: Cycles,
    ) -> Result<Answer<(), Self::Io>, ComponentFault> {
        Ok(Answer::Io((addr, size, Some(value))))
    }

    fn reserve(&mut self, _: u32) -> bool {
        self.reserves
    }

    fn exclusive_write(&mut self, _: u32) -> Exclusive {
        Exclusive::Succeeds
    }
}

fn deferred(elf: &[u8]) -> Deferred {
    let segments = elf_parse(elf, EM_RISCV).unwrap();
    let code = segments.into_iter().flat_map(|segment| segment.data).collect();
    Deferred { code, reserves: true }
}

/// A load the bus leaves to whoever runs the core waits for the value,
/// then finishes with it.
#[test]
fn a_load_waits_for_an_access_the_bus_leaves_to_others() {
    let mut bus = deferred(riscv_asm!(march = "rv32i", "lb a0, 3(zero)"));
    let mut cpu = Cpu::new(CONFIG);
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting((3, Size::Byte, None))));
    assert_eq!(cpu.now(), 0, "the load has not finished");
    assert_eq!(cpu.resume(&mut bus, Ok(0x80)), Ok(Progress::Done(1)));
    assert_eq!(cpu.x(A0), 0xFFFF_FF80);
    assert_eq!(cpu.now(), 1);
    assert_eq!(cpu.pc, 4);
}

/// A store the bus leaves to whoever runs the core waits until it is done.
///
/// One that fails for another reason than a bus error stops the run.
#[test]
fn a_store_waits_for_an_access_the_bus_leaves_to_others() {
    let mut bus = deferred(riscv_asm!(
        march = "rv32i",
        "
        sw zero, 8(zero)
        sw zero, 12(zero)
        "
    ));
    let mut cpu = Cpu::new(CONFIG);
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting((8, Size::Word, Some(0)))));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Progress::Done(1)));
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting((12, Size::Word, Some(0)))));
    let fault = ComponentFault::ReadOnly { addr: 12 };
    assert_eq!(cpu.resume(&mut bus, Err(fault.clone())), Err(fault));
}

/// A load and a store that wait for their access raise the load and the
/// store/AMO access fault exception if it comes to a bus error, as those the
/// bus fails at once do, and SC.W then leaves rd as it was.
///
/// RP2350 datasheet f6dffdf503a8, table 378 and section 3.8.1.13.
#[test]
fn an_access_that_waits_raises_an_access_fault_on_a_bus_error() {
    let faulted = |elf: &[u8], done: usize, cause: u32| {
        let mut bus = deferred(elf);
        let mut cpu = Cpu::new(Config { mtvec_reset: 0x40, ..CONFIG });
        cpu.set_x(A0, 7);
        for _ in 0..done {
            assert!(matches!(cpu.begin(&mut bus), Ok(Progress::Waiting(_))));
            cpu.resume(&mut bus, Ok(0)).unwrap();
        }
        let at = cpu.pc;
        assert!(matches!(cpu.begin(&mut bus), Ok(Progress::Waiting(_))));
        let error = Err(ComponentFault::BadDataAddress { addr: 0 });
        cpu.resume(&mut bus, error).unwrap();
        assert_eq!(cpu.pc, 0x40);
        assert_eq!(cpu.x(A0), 7, "rd");
        cpu.begin(&mut bus).unwrap();
        cpu.begin(&mut bus).unwrap();
        assert_eq!((cpu.x(T1), cpu.x(T2)), (at, cause), "mepc and mcause");
    };
    faulted(riscv_asm!("lw a0, 0(zero)\n.org 0x40\ncsrr t1, mepc\ncsrr t2, mcause"), 0, 5);
    faulted(riscv_asm!("sw a0, 0(zero)\n.org 0x40\ncsrr t1, mepc\ncsrr t2, mcause"), 0, 7);
    faulted(riscv_asm!("lr.w a0, (a4)\n.org 0x40\ncsrr t1, mepc\ncsrr t2, mcause"), 0, 5);
    faulted(
        riscv_asm!("lr.w a1, (a4)\nsc.w a0, a2, (a4)\n.org 0x40\ncsrr t1, mepc\ncsrr t2, mcause"),
        1,
        7,
    );
}

/// LR.W and SC.W wait for accesses the bus leaves to whoever runs the
/// core, as a load and a store do.
#[test]
fn lr_and_sc_wait_for_accesses_the_bus_leaves_to_others() {
    let mut bus = deferred(riscv_asm!(
        "
        lr.w a0, (a4)
        sc.w a1, a2, (a4)
        "
    ));
    let mut cpu = Cpu::new(CONFIG);
    cpu.set_x(A1, 7);
    cpu.set_x(A2, 9);
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting((0, Size::Word, None))));
    assert_eq!(cpu.resume(&mut bus, Ok(3)), Ok(Progress::Done(1)));
    assert_eq!(cpu.x(A0), 3);
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting((0, Size::Word, Some(9)))));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Progress::Done(2)), "after LR.W");
    assert_eq!(cpu.x(A1), 0, "success");
}

/// cm.push waits for each of its stores, and cm.pop for each of its loads,
/// and sp moves once the last is done. They take the cycles that they take
/// without a wait, which whoever runs the core adds.
///
/// Zc v1.0.3-1, sections 3.3 and 3.4, and the RP2350 datasheet
/// f6dffdf503a8, table 386.
#[test]
fn a_push_and_a_pop_wait_for_each_access_the_bus_leaves_to_others() {
    let mut bus = deferred(riscv_asm!(
        march = "rv32i_zcmp",
        "
        cm.push {ra, s0-s1}, -16
        cm.pop {ra, s0-s1}, 16
        "
    ));
    let mut cpu = Cpu::new(CONFIG);
    cpu.set_x(SP, 0x100);
    for (reg, value) in [(RA, 1), (S0, 2), (S1, 3)] {
        cpu.set_x(reg, value);
    }
    let store = |addr, value| Ok(Progress::Waiting((addr, Size::Word, Some(value))));
    assert_eq!(cpu.begin(&mut bus), store(0xF4, 1));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), store(0xF8, 2));
    assert_eq!(cpu.resume(&mut bus, Ok(0)), store(0xFC, 3));
    assert_eq!((cpu.x(SP), cpu.now()), (0x100, 0), "before the last store is done");
    assert_eq!(cpu.resume(&mut bus, Ok(0)), Ok(Progress::Done(4)));
    assert_eq!((cpu.x(SP), cpu.pc), (0xF0, 2));

    let load = |addr| Ok(Progress::Waiting((addr, Size::Word, None)));
    assert_eq!(cpu.begin(&mut bus), load(0xF4));
    assert_eq!(cpu.resume(&mut bus, Ok(4)), load(0xF8));
    assert_eq!(cpu.resume(&mut bus, Ok(5)), load(0xFC));
    assert_eq!(cpu.x(SP), 0xF0, "before the last load is done");
    assert_eq!(cpu.resume(&mut bus, Ok(6)), Ok(Progress::Done(4)));
    assert_eq!((cpu.x(SP), cpu.pc), (0x100, 4));
    assert_eq!((cpu.x(RA), cpu.x(S0), cpu.x(S1)), (4, 5, 6));
}

/// cm.popret and cm.popretz return through the ra that they waited for, and
/// cm.popretz clears a0.
///
/// Zc v1.0.3-1, section 3.4.
#[test]
fn a_popret_returns_after_it_waited_for_its_loads() {
    let popped = |elf: &[u8]| {
        let mut bus = deferred(elf);
        let mut cpu = Cpu::new(CONFIG);
        cpu.set_x(SP, 0x100);
        cpu.set_x(A0, 7);
        assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting((0x10C, Size::Word, None))));
        assert!(matches!(cpu.resume(&mut bus, Ok(0x40)), Ok(Progress::Done(_))));
        (cpu.pc, cpu.x(SP), cpu.x(A0))
    };
    assert_eq!(popped(riscv_asm!(march = "rv32i_zcmp", "cm.popret {ra}, 16")), (0x40, 0x110, 7));
    assert_eq!(popped(riscv_asm!(march = "rv32i_zcmp", "cm.popretz {ra}, 16")), (0x40, 0x110, 0));
}

/// A push or pop whose access comes to a bus error raises the store/AMO or
/// the load access fault exception, and leaves sp as it was. The registers
/// loaded before keep their values.
///
/// RP2350 datasheet f6dffdf503a8, table 378, and Zc v1.0.3-1, sections 3.3
/// and 3.4.
#[test]
fn a_push_or_pop_that_waits_raises_an_access_fault_on_a_bus_error() {
    let faulted = |elf: &[u8], cause: u32| {
        let mut bus = deferred(elf);
        let mut cpu = Cpu::new(Config { mtvec_reset: 0x40, ..CONFIG });
        cpu.set_x(SP, 0x100);
        cpu.set_x(S0, 7);
        assert!(matches!(cpu.begin(&mut bus), Ok(Progress::Waiting(_))));
        assert!(matches!(cpu.resume(&mut bus, Ok(9)), Ok(Progress::Waiting(_))));
        let error = Err(ComponentFault::BadDataAddress { addr: 0 });
        assert!(matches!(cpu.resume(&mut bus, error), Ok(Progress::Done(_))));
        assert_eq!((cpu.pc, cpu.x(SP), cpu.x(S0)), (0x40, 0x100, 7));
        cpu.begin(&mut bus).unwrap();
        cpu.begin(&mut bus).unwrap();
        assert_eq!((cpu.x(T1), cpu.x(T2)), (0, cause), "mepc and mcause");
        cpu.x(RA)
    };
    faulted(riscv_asm!("cm.push {ra, s0}, -16\n.org 0x40\ncsrr t1, mepc\ncsrr t2, mcause"), 7);
    let ra =
        faulted(riscv_asm!("cm.pop {ra, s0}, 16\n.org 0x40\ncsrr t1, mepc\ncsrr t2, mcause"), 5);
    assert_eq!(ra, 9);
}

/// An AMO where the global monitor grants no reservation reads, and then
/// raises the store/AMO access fault exception. It does not write.
///
/// RP2350 datasheet f6dffdf503a8, table 378 and section 2.1.6.2.
#[test]
fn an_amo_without_a_reservation_waits_for_its_read_and_traps() {
    let answers = [Ok(3), Err(ComponentFault::BadDataAddress { addr: 0 })];
    for answer in answers {
        let mut bus = deferred(riscv_asm!(
            "amoswap.w a0, a1, (a4)\n.org 0x40\ncsrr t1, mepc\ncsrr t2, mcause"
        ));
        bus.reserves = false;
        let mut cpu = Cpu::new(Config { mtvec_reset: 0x40, ..CONFIG });
        cpu.set_x(A0, 7);
        assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting((0, Size::Word, None))));
        assert!(matches!(cpu.resume(&mut bus, answer), Ok(Progress::Done(_))));
        assert_eq!((cpu.pc, cpu.x(A0)), (0x40, 7));
        cpu.begin(&mut bus).unwrap();
        cpu.begin(&mut bus).unwrap();
        assert_eq!((cpu.x(T1), cpu.x(T2)), (0, 7), "mepc and mcause");
    }
}

/// An AMO with a reservation does not wait: an access that the bus leaves to
/// whoever runs the core stops the run.
#[test]
fn an_amo_with_a_reservation_that_would_wait_stops_the_run() {
    let mut bus = deferred(riscv_asm!("amoswap.w a0, a1, (a4)"));
    let mut cpu = Cpu::new(CONFIG);
    let what = "an AMO the bus does not answer at once";
    assert_eq!(cpu.begin(&mut bus), Err(ComponentFault::Unsupported { pc: 0, what }));
}

// ---- the bare machine ----

/// The bare machine's flash only reads: a store to it stops the run.
#[test]
fn a_store_to_the_bare_machines_flash_stops_the_run() {
    let fault = fault(riscv_asm!(march = "rv32i", "sw zero, 0(zero)"));
    assert_eq!(fault, ComponentFault::ReadOnly { addr: 0 });
}

/// A load the bus fails raises the load access fault exception, cause 5,
/// and leaves its register as it was.
///
/// Outside its flash and RAM, a bare machine has no memory to answer. RP2350
/// datasheet f6dffdf503a8, table 378 and section 2.1.
#[test]
fn a_load_the_bus_fails_raises_the_load_access_fault() {
    let elf = riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        csrw mcountinhibit, zero
        lui a4, 0x10000
        li a0, 7
        lw a0, 0(a4)
        addi a0, a0, 1
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        csrr t4, minstret
        j .
        "
    );
    let machine = run(elf);
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (5, 24));
    assert_eq!(machine.cpu.x(A0), 7);
    // From the csrw on, the lui, the li, the load, which has left stage 2 by
    // then, and the handler's two instructions. The addi waits in stage 2 for
    // the load, and so does not count, though the next test's does.
    assert_eq!(machine.cpu.x(T4), 5);
    // A cycle in stage 2, two for the error response, in the second of which
    // the trap enters, and one to fetch the handler. The differential tests
    // against Hazard3 check it.
    assert_eq!(cycles(elf)[6], 4);
}

/// A store the bus fails raises the store/AMO access fault exception, cause
/// 7, and the trap counts the instruction after it as retired.
///
/// RP2350 datasheet f6dffdf503a8, table 378. minstret is Hazard3's RTL at
/// commit 86fc4e3, which the differential tests run.
#[test]
fn a_store_the_bus_fails_raises_the_store_access_fault() {
    let elf = riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        csrw mcountinhibit, zero
        lui a4, 0x10000
        li a0, 7
        sw a0, 0(a4)
        addi a0, a0, 1
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        csrr t4, minstret
        j .
        "
    );
    let machine = run(elf);
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (7, 24));
    assert_eq!(machine.cpu.x(T4), 6);
    assert_eq!(machine.cpu.x(A0), 7, "the addi is squashed");
    assert_eq!(cycles(elf)[6], 4);
}

/// An AMO whose read the bus fails raises the store/AMO access fault
/// exception, cause 7.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.13.
#[test]
fn an_amo_the_bus_fails_raises_the_store_access_fault() {
    let elf = riscv_asm!(
        march = "rv32ima_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        csrw mcountinhibit, zero
        lui a4, 0x10000
        li a0, 7
        amoadd.w a0, a0, (a4)
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        csrr t4, minstret
        j .
        "
    );
    let machine = run(elf);
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (7, 24));
    assert_eq!(machine.cpu.x(A0), 7);
    // The error response's first cycle comes on top of the 5 of an AMO the
    // global monitor refuses. The differential tests against Hazard3 check
    // it.
    assert_eq!(cycles(elf)[6], 6);
}

/// A cm.push that runs off the start of RAM raises the store/AMO access
/// fault exception, and a cm.pop that runs off the end the load one. Both
/// leave sp as it was.
///
/// Zc v1.0.3-1, sections 3.3 and 3.4.
#[test]
fn a_push_or_pop_the_bus_fails_leaves_sp() {
    let machine = run(riscv_asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui s0, 0x20000
        addi sp, s0, 4
        cm.push {ra, s0}, -16
        c.nop
        mv a0, t5
        mv a1, sp
        li sp, 0x2000fff4
        cm.pop {ra, s0}, 16
        c.nop
        mv a2, t5
        mv a3, sp
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        addi t6, t6, 2
        csrw mepc, t6
        mret
        "
    ));
    assert_eq!((machine.cpu.x(A0), machine.cpu.x(A1)), (7, 0x2000_0004));
    assert_eq!((machine.cpu.x(A2), machine.cpu.x(A3)), (5, 0x2000_FFF4));
}

/// An instruction whose fetch the bus failed raises the instruction access
/// fault exception, cause 1, once it would execute.
///
/// RP2350 datasheet f6dffdf503a8, table 378.
#[test]
fn an_instruction_the_bus_could_not_fetch_raises_the_instruction_access_fault() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        csrw mcountinhibit, zero
        lui a4, 0x10000
        li a0, 7
        jr a4
        j .
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        csrr t4, minstret
        j .
        "
    ));
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (1, 0x1000_0000));
}

/// A failed fetch past a jump away raises nothing.
///
/// The frontend fetches ahead. RP2350 datasheet f6dffdf503a8, section
/// 3.8.7.
#[test]
fn a_failed_fetch_that_does_not_execute_raises_nothing() {
    let machine = run(riscv_asm!(
        march = "rv32i",
        "
        lui a4, 0x20010
        lui a5, 0x8
        addi a5, a5, 0x067
        sw a5, -4(a4)
        addi ra, zero, 28
        jr -4(a4)
        nop
        addi a0, zero, 1
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 1);
}

/// An exception of an instruction stored over a branch that the frontend
/// still predicts taken saves the wrong address in mepc: the branch's target
/// less the instruction's length.
///
/// That is Hazard3's RTL at commit 86fc4e3, which the differential tests run:
/// hdl/hazard3_core.v walks the address of the next instruction back. RISC-V
/// privileged architecture 20211203, section 3.1.14, has mepc be the address
/// of the instruction. No test on hardware settles it yet.
#[test]
fn an_exception_at_a_predicted_branch_saves_the_wrong_mepc() {
    let machine = run(riscv_asm!(
        march = "rv32i_zicsr",
        "
        la t0, trap
        csrw mtvec, t0
        la a1, code
        lui a2, 0x20000
        lw a3, 0(a1)
        sw a3, 0(a2)
        lw a3, 4(a1)
        sw a3, 4(a2)
        lw a3, 8(a1)
        sw a3, 8(a2)
        lw a3, 12(a1)
        sw a3, 12(a2)
        li a0, 1
        jalr a2
        li a3, 0x73
        sw a3, 8(a2)
        li a0, 1
        jalr a2
        .p2align 2
    code:
        addi a0, a0, -1
        bltz a0, 1f
        bgez a0, code
    1:  ret
        .p2align 2
    trap:
        csrr t5, mcause
        csrr t6, mepc
        j .
        "
    ));
    // The ECALL is at 0x2000_0008.
    assert_eq!((machine.cpu.x(T5), machine.cpu.x(T6)), (11, 0x1FFF_FFFC));
}

/// A bus that leaves each fetch to whoever runs the core, but for those of the
/// words that it holds.
struct External {
    code: Vec<u8>,
    held: Vec<u32>,
}

impl External {
    fn word(&self, addr: u32) -> u32 {
        let at = addr as usize;
        self.code.get(at..at + 4).map_or(0, |word| u32::from_le_bytes(word.try_into().unwrap()))
    }

    /// Run the program for `instructions`, and return the core and the words it
    /// waited for.
    fn run(&mut self, instructions: usize) -> (Cpu, Vec<u32>) {
        let (mut cpu, mut fetched) = (Cpu::new(CONFIG), Vec::new());
        for _ in 0..instructions {
            let mut progress = cpu.begin(self);
            while let Ok(Progress::Waiting(addr)) = progress {
                fetched.push(addr);
                progress = cpu.resume(self, Ok(self.word(addr)));
            }
            assert!(matches!(progress, Ok(Progress::Done(_))), "{progress:?}");
        }
        (cpu, fetched)
    }
}

impl Bus for External {
    /// The address of the word that is fetched.
    type Io = u32;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, u32>, ComponentFault> {
        let word = addr & !3;
        Ok(match self.held.contains(&word) {
            true => Answer::Now((self.word(word) >> (8 * (addr & 2))) as u16),
            false => Answer::Io(word),
        })
    }

    fn read(&mut self, _: u32, _: Size, _: Cycles) -> Result<Answer<u32, u32>, ComponentFault> {
        unreachable!("the programs load nothing")
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        _: u32,
        _: Cycles,
    ) -> Result<Answer<(), u32>, ComponentFault> {
        unreachable!("the programs store nothing")
    }

    fn reserve(&mut self, _: u32) -> bool {
        false
    }

    fn exclusive_write(&mut self, _: u32) -> Exclusive {
        Exclusive::Unsupported
    }
}

fn external(elf: &[u8], held: &[u32]) -> External {
    External { code: deferred(elf).code, held: held.to_vec() }
}

/// The core waits for each word of code that the bus leaves to others once, for
/// both words of an instruction that spans two, and not for one that the bus
/// has.
///
/// RP2350 datasheet f6dffdf503a8, section 3.8.1.1: the core has a 32-bit bus,
/// on which it fetches words.
#[test]
fn an_instruction_waits_for_the_words_it_is_in() {
    let elf = riscv_asm!(
        "
        c.li a0, 1
        li a1, 0x123
        c.addi a0, 2
        c.addi a0, 4
        c.addi a0, 8
        "
    );
    let (cpu, fetched) = external(elf, &[]).run(5);
    assert_eq!(fetched, [0, 4, 8]);
    assert_eq!((cpu.x(A0), cpu.x(A1), cpu.pc), (15, 0x123, 12));
    let (cpu, fetched) = external(elf, &[4]).run(5);
    assert_eq!(fetched, [0, 8]);
    assert_eq!((cpu.x(A0), cpu.x(A1), cpu.pc), (15, 0x123, 12));
}

/// The code behind a jump is not waited for, and the word that a loop starts in
/// is fetched again each time round.
///
/// Hazard3 fetches ahead, so on the chip the fetch behind the jump may go out.
#[test]
fn a_word_is_waited_for_when_an_instruction_in_it_runs() {
    let elf = riscv_asm!(
        "
        c.li a0, 3
        c.j 1f
        .word 0
    1:
        c.addi a0, -1
        c.bnez a0, 1b
        c.li a1, 7
        c.nop
        "
    );
    let (cpu, fetched) = external(elf, &[]).run(9);
    assert_eq!((cpu.x(A0), cpu.x(A1)), (0, 7));
    assert_eq!(fetched, [0, 8, 8, 8, 12]);
}

/// Code that the core waits for runs in the cycles that it takes from memory,
/// besides those that whoever runs the core adds for the wait.
#[test]
fn a_wait_for_a_fetch_adds_no_cycles_of_its_own() {
    let elf = riscv_asm!(
        "
        c.li a0, 1
        c.addi a0, 2
        c.addi a0, 3
        c.addi a0, 4
        li a1, 0x123
        "
    );
    let words: Vec<u32> = (0..64).step_by(4).collect();
    let from_memory = external(elf, &words).run(5).0.now();
    assert_eq!(external(elf, &[]).run(5).0.now(), from_memory);
}

/// A fetch that the core waited for raises the instruction access fault
/// exception if it comes to a bus error, and stops the run with any other
/// fault.
///
/// RP2350 datasheet f6dffdf503a8, table 378.
#[test]
fn a_fetch_that_waits_raises_an_access_fault_on_a_bus_error() {
    let mut bus = external(
        riscv_asm!("c.nop\nc.nop\nc.nop\n.org 0x40\ncsrr t1, mepc\ncsrr t2, mcause"),
        &[0, 0x40, 0x44],
    );
    let mut cpu = Cpu::new(Config { mtvec_reset: 0x40, ..CONFIG });
    cpu.begin(&mut bus).unwrap();
    cpu.begin(&mut bus).unwrap();
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting(4)));
    let mut stopped = cpu.clone();
    let error = Err(ComponentFault::BadDataAddress { addr: 4 });
    cpu.resume(&mut bus, error).unwrap();
    assert_eq!(cpu.pc, 0x40);
    cpu.begin(&mut bus).unwrap();
    cpu.begin(&mut bus).unwrap();
    assert_eq!((cpu.x(T1), cpu.x(T2)), (4, 1), "mepc and mcause");

    let fault = ComponentFault::Unmodelled { what: "external memory" };
    assert_eq!(stopped.resume(&mut bus, Err(fault.clone())), Err(fault));
}
