//! Unit tests of the core on the bare machine.
//!
//! Programs are written with `riscv_asm!`. The integration test
//! `qingke_diff` compares the instructions of RV32EC with the Hazard3 core's.
//! These are about what is the QingKe's own.

use microsim_core::ComponentFault;
use microsim_loader::{EM_RISCV, LoadError, Segment, elf_parse};

use super::bare::{FLASH_BASE, FLASH_SIZE, Machine, RAM_BASE, Stop};
use super::compressed::expand;
use super::{Bus, Config, Cpu};
use crate::{Answer, Cycles, Progress, Size};

const A0: usize = 10;
const A1: usize = 11;
const A2: usize = 12;
const A3: usize = 13;
const A4: usize = 14;
const A5: usize = 15;

/// Assemble a program for RV32E without compressed instructions, unless it
/// asks for them with `.option rvc`.
macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32e_zicsr_zifencei", $text)
    };
}

/// A machine with the program in flash.
fn machine(elf: &[u8]) -> Machine {
    let mut machine = Machine::new();
    machine.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    machine
}

/// Run the program until it jumps to itself.
fn run(elf: &[u8]) -> Machine {
    let mut machine = machine(elf);
    assert_eq!(machine.run(10_000), Ok(Stop::Halted));
    machine
}

/// Run the program until it stops with a fault.
fn fault(elf: &[u8]) -> ComponentFault {
    machine(elf).run(10_000).expect_err("the program stops with a fault")
}

// ---- the bare machine ----

/// Flash is at 0x0800_0000 and at address 0, where the core starts.
///
/// CH32V003RM V1.9, section 1.2.
#[test]
fn flash_is_at_both_of_its_addresses() {
    let elf = microsim_asm::riscv_asm!(
        march = "rv32e",
        base = "0x08000000",
        "
        auipc a0, 0
        lui a1, %hi(here)
        addi a1, a1, %lo(here)
        jalr zero, 0(a1)
        here:
        auipc a2, 0
        j .
        "
    );
    let machine = run(elf);
    assert_eq!(machine.cpu.x(A0), 0);
    assert_eq!(machine.cpu.x(A2), 0x0800_0010);
}

/// The CH32V003 has 16 KB of flash. CH32V003RM V1.9, section 1.2.
#[test]
fn a_segment_outside_flash_is_refused() {
    let segment = |addr| [Segment { addr, data: vec![0; 4] }];
    let mut machine = Machine::new();
    assert_eq!(machine.load(&segment(FLASH_BASE + FLASH_SIZE - 4)), Ok(()));
    for addr in [FLASH_BASE + FLASH_SIZE - 2, RAM_BASE, u32::MAX] {
        assert_eq!(machine.load(&segment(addr)), Err(LoadError::OutOfRange { addr, len: 4 }));
    }
}

#[test]
fn a_store_to_flash_stops_the_run() {
    let elf = asm!("sw zero, 0x100(zero)");
    assert_eq!(fault(elf), ComponentFault::ReadOnly { addr: 0x100 });
}

/// The CH32V003 has 2 KB of RAM. CH32V003RM V1.9, section 1.2.
#[test]
fn an_access_outside_memory_stops_the_run() {
    let elf = asm!(
        "
        lui a0, 0x20001
        lw a1, -0x800(a0)
        "
    );
    assert_eq!(fault(elf), ComponentFault::BadDataAddress { addr: 0x2000_0800 });
}

#[test]
fn running_outside_memory_stops_the_run() {
    let elf = asm!(
        "
        lui a0, 0x10000
        jalr zero, 0(a0)
        "
    );
    assert_eq!(fault(elf), ComponentFault::BadProgramAddress { word_addr: 0x1000_0000 });
}

#[test]
fn a_run_ends_at_its_limit() {
    let elf = asm!(
        "
        nop
        j . - 4
        "
    );
    assert_eq!(machine(elf).run(100), Ok(Stop::Limit));
}

/// Time does not go back, and memory keeps what it has.
#[test]
fn reset_starts_the_program_again() {
    let mut machine = run(asm!(
        "
        lui a0, 0x20000
        lw a1, 0(a0)
        addi a1, a1, 1
        sw a1, 0(a0)
        csrrw zero, mscratch, a1
        j .
        "
    ));
    let cycles = machine.cycles();
    machine.reset();
    assert_eq!((machine.cpu.pc, machine.cpu.x(A1)), (0, 0));
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(2));
    assert_eq!(machine.cycles(), 2 * cycles);
}

// ---- instructions ----

#[test]
fn a_program_mixes_compressed_and_full_instructions() {
    let machine = run(microsim_asm::riscv_asm!(
        march = "rv32ec",
        "
        lui sp, 0x20001
        addi sp, sp, -0x800
        li a0, 10
        jal ra, sum
        j .
        sum:
        addi sp, sp, -16
        sw s0, 12(sp)
        li s0, 0
        next:
        add s0, s0, a0
        addi a0, a0, -1
        bnez a0, next
        mv a0, s0
        lw s0, 12(sp)
        addi sp, sp, 16
        ret
        "
    ));
    assert_eq!(machine.cpu.x(A0), 55);
    assert_eq!(machine.cpu.x(2), 0x2000_0800, "the stack is as it was");
}

/// "Hardcoded 0". QingKeV2_Processor_Manual V1.3, table 1-2.
#[test]
fn x0_stays_zero() {
    let machine = run(asm!(
        "
        addi zero, zero, 5
        lui zero, 5
        lw zero, 0(zero)
        csrrw zero, mscratch, zero
        j .
        "
    ));
    assert_eq!(machine.cpu.x(0), 0);
}

/// FENCE and FENCE.I do nothing, as each access is done before the next
/// instruction, and nothing is fetched early.
///
/// Fields that are not used are ignored, by RISC-V unprivileged ISA
/// 20191213, section 2.7 and chapter 3.
#[test]
fn fences_do_nothing() {
    let machine = run(asm!(
        "
        fence rw, rw
        fence.i
        .word 0x0fff8f8f
        addi a0, zero, 1
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 1);
}

/// The encodings of XW, WCH's own 16-bit loads and stores, each with the
/// 32-bit instruction it stands for.
///
/// Both are as clang 23.1.8 assembles them, with the extension Xwchc. WCH's
/// manuals do not give the encodings, and no test on hardware confirms them
/// yet.
#[test]
fn xw_has_loads_and_stores_of_bytes_and_halfwords() {
    let cases = [
        (0x31A8, 0x0035_C503), // lbu a0, 3(a1)
        (0x2BC0, 0x0147_C403), // lbu s0, 20(a5)
        (0xB588, 0x00A5_84A3), // sb a0, 9(a1)
        (0xAA64, 0x0096_0B23), // sb s1, 22(a2)
        (0x3DEA, 0x03E5_D503), // lhu a0, 62(a1)
        (0x21F6, 0x0065_D683), // lhu a3, 6(a1)
        (0xB1AA, 0x02A5_9123), // sh a0, 34(a1)
        (0xAC5A, 0x00E4_1E23), // sh a4, 28(s0)
        (0x8488, 0x0091_4503), // lbu a0, 9(sp)
        (0x84AC, 0x0181_5583), // lhu a1, 24(sp)
        (0x832C, 0x0061_5583), // lhu a1, 6(sp)
        (0x87C8, 0x00A1_07A3), // sb a0, 15(sp)
        (0x87E8, 0x00A1_1F23), // sh a0, 30(sp)
        (0x80FC, 0x00F1_1823), // sh a5, 16(sp)
    ];
    for (c, op) in cases {
        assert_eq!(expand(c), Some(op), "{c:#06x}");
    }
}

/// The fields that XW leaves over stay illegal: bits 12 and 11 of its accesses
/// to the stack.
#[test]
fn an_access_to_the_stack_that_xw_does_not_have_is_illegal() {
    for bits in 1..4 {
        assert_eq!(expand(0x8488 | bits << 11), None);
    }
}

/// The loads extend with zeros, and the stores leave the bytes next to theirs.
#[test]
fn xw_moves_bytes_and_halfwords() {
    let machine = run(asm!(
        "
        lui sp, 0x20000
        lui a1, 0x20000
        addi a2, zero, -1
        sw a2, 0(a1)
        addi a0, zero, 0x181
        .hword 0xb188  # c.sb a0, 1(a1)
        .hword 0x3188  # c.lbu a0, 1(a1)
        .hword 0x21b6  # c.lhu a3, 2(a1)
        .hword 0x8490  # c.lbusp a2, 9(sp)
        j .
        "
    ));
    assert_eq!(machine.mem.peek(RAM_BASE, Size::Word), Some(0xFFFF_81FF));
    assert_eq!(machine.cpu.x(A0), 0x81);
    assert_eq!(machine.cpu.x(A3), 0xFFFF);
    assert_eq!(machine.cpu.x(A2), 0);
}

// ---- illegal instructions ----

/// The core is an RV32EC: it has no multiplier and no atomic instructions.
///
/// QingKeV2_Processor_Manual V1.3, table 1-1 and section 1.1.
#[test]
fn m_and_a_are_illegal() {
    // mul a0, a1, a2
    let elf = asm!(".word 0x02c58533");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode: 0x02C5_8533 });
    // lr.w a0, (a1)
    let elf = asm!(".word 0x1005a52f");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode: 0x1005_A52F });
}

/// RV32E has x0 to x15. RISC-V unprivileged ISA 20191213, section 4.2,
/// reserves the encodings that name another. The core takes them as illegal,
/// which no test on hardware settles yet.
#[test]
fn registers_from_x16_are_illegal() {
    // add a6, a0, a1, then the same with a6 as rs1 and as rs2.
    let elf = asm!(".word 0x00b50833");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode: 0x00B5_0833 });
    let elf = asm!(".word 0x00b80533");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode: 0x00B8_0533 });
    let elf = asm!(".word 0x01050533");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode: 0x0105_0533 });
    // c.mv a0, a6
    let elf = asm!(".hword 0x8542");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode: 0x8542 });
    // csrrw a6, mscratch, zero, and csrrw a0, mscratch, a6
    let elf = asm!(".word 0x34001873");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode: 0x3400_1873 });
    let elf = asm!(".word 0x34081573");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode: 0x3408_1573 });
}

/// "Illegal instructions" is exception code 2, and mepc has the instruction's
/// address. QingKeV2_Processor_Manual V1.3, table 2-1 and section 2.2.
#[test]
fn an_illegal_instruction_traps_if_it_is_allowed() {
    let mut machine = machine(asm!(
        "
        addi a0, zero, %lo(handler)
        csrrw zero, mtvec, a0
        bad:
        .hword 0
        .hword 0
        .balign 4
        handler:
        csrrs a1, mcause, zero
        csrrs a2, mepc, zero
        j .
        "
    ));
    machine.allow_illegal = true;
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!((machine.cpu.x(A1), machine.cpu.x(A2)), (2, 8));
}

// ---- exceptions ----

/// The causes 3, 4, 6 and 11, each with mepc at the instruction itself.
///
/// QingKeV2_Processor_Manual V1.3, table 2-1 and section 2.2: "the value of
/// mepc is updated to the instruction PC value of the current exception".
#[test]
fn exceptions_give_their_cause_and_address() {
    let machine = run(asm!(
        "
        addi a0, zero, %lo(handler)
        csrrw zero, mtvec, a0
        lui a5, 0x20000
        addi a4, a5, 0
        ebreak
        lw a0, 2(a5)
        lh a0, 1(a5)
        sw a0, 1(a5)
        ecall
        j .
        .balign 4
        handler:
        csrrs a1, mcause, zero
        csrrs a2, mepc, zero
        sw a1, 0(a4)
        sw a2, 4(a4)
        addi a4, a4, 8
        addi a2, a2, 4
        csrrw zero, mepc, a2
        mret
        "
    ));
    let word = |n: u32| machine.mem.peek(RAM_BASE + 4 * n, Size::Word).unwrap();
    let seen: Vec<_> = (0..5).map(|n| (word(2 * n), word(2 * n + 1))).collect();
    assert_eq!(seen, [(3, 16), (4, 20), (4, 24), (6, 28), (11, 32)]);
    assert_eq!(machine.cpu.x(A0), 40, "the loads that trapped left a0 alone");
}

/// With mtvec\[0\] set, the entry is the base plus 4 times the number, and all
/// exceptions have number 3.
///
/// QingKeV2_Processor_Manual V1.3, section 2.2 and table 3-1.
#[test]
fn exceptions_enter_the_vector_table_at_number_3() {
    let machine = run(asm!(
        "
        addi a0, zero, 0x401
        csrrw zero, mtvec, a0
        ecall
        .org 0x400
        .rept 3
        jal zero, wrong
        .endr
        jal zero, handler
        wrong:
        addi a1, zero, 1
        j .
        handler:
        addi a1, zero, 2
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A1), 2);
}

/// With mtvec\[1\] set, the entry holds the address of the handler, with the
/// table and with the unified entry.
///
/// QingKeV2_Processor_Manual V1.3, section 2.2 and 2.3.
#[test]
fn an_entry_can_hold_the_handlers_address() {
    let machine = run(asm!(
        "
        addi a0, zero, 0x403
        csrrw zero, mtvec, a0
        ecall
        .org 0x100
        .word unified
        .org 0x200
        handler:
        addi a1, zero, 1
        addi a0, zero, 0x102
        csrrw zero, mtvec, a0
        ecall
        unified:
        addi a2, zero, 1
        j .
        .org 0x400
        .word 0, 0, 0, handler
        "
    ));
    assert_eq!((machine.cpu.x(A1), machine.cpu.x(A2)), (1, 1));
}

/// "The vector table base address needs to be 1KB aligned". The manual does
/// not say what happens otherwise. QingKeV2_Processor_Manual V1.3, section 2.2.
#[test]
fn a_vector_table_that_is_not_aligned_stops_the_run() {
    let elf = asm!(
        "
        addi a0, zero, 0x201
        csrrw zero, mtvec, a0
        "
    );
    let what = "a vector table that is not 1 KB aligned";
    assert_eq!(fault(elf), ComponentFault::Unpredictable { pc: 4, what });
}

/// An exception copies MIE to MPIE and clears it, and MRET copies it back.
///
/// QingKeV2_Processor_Manual V1.3, sections 2.2 and 2.4. MPIE is 1 after MRET
/// by the RISC-V privileged architecture 20211203, section 3.1.6.1.
#[test]
fn an_exception_disables_interrupts_until_mret() {
    let machine = run(asm!(
        "
        addi a0, zero, %lo(handler)
        csrrw zero, mtvec, a0
        csrrsi zero, mstatus, 8
        ecall
        csrrs a2, mstatus, zero
        csrrci zero, mstatus, 8
        ecall
        csrrs a4, mstatus, zero
        j .
        .balign 4
        handler:
        addi a1, a3, 0
        csrrs a3, mstatus, zero
        csrrs a5, mepc, zero
        addi a5, a5, 4
        csrrw zero, mepc, a5
        mret
        "
    ));
    assert_eq!(machine.cpu.x(A1), 0x1880, "in the first handler, MPIE is set and MIE is not");
    assert_eq!(machine.cpu.x(A2), 0x1888);
    assert_eq!(machine.cpu.x(A3), 0x1800, "in the second, neither is");
    assert_eq!(machine.cpu.x(A4), 0x1880);
}

// ---- CSRs ----

/// marchid is "WCH-V2A" and mimpid "WCH", in letters of 5 bits.
///
/// QingKeV2_Processor_Manual V1.3, section 7.2. Table 7-2 gives the series
/// code of the V2A as 4, but the example below table 7-3 has 2 in its place,
/// and says that the register reads 0xDC68D841. No test on hardware settles
/// it yet.
#[test]
fn the_ids_are_those_of_a_v2a() {
    let machine = run(asm!(
        "
        csrrs a0, marchid, zero
        csrrs a1, mimpid, zero
        csrrs a2, misa, zero
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 0xDC68_D841);
    assert_eq!(machine.cpu.x(A1), 0xDC68_8001);
    assert_eq!(machine.cpu.x(A2), 0x4080_0014, "RV32 with C, E and X");
}

/// Sections 1.3 and 7.2 of QingKeV2_Processor_Manual V1.3 say that MPP is
/// always 0b11. Table 7-5 gives it a reset value of 0. The model follows the
/// sections, and no test on hardware settles it yet.
#[test]
fn mpp_is_always_machine_mode() {
    let machine = run(asm!(
        "
        csrrs a0, mstatus, zero
        csrrw zero, mstatus, zero
        csrrs a1, mstatus, zero
        j .
        "
    ));
    assert_eq!((machine.cpu.x(A0), machine.cpu.x(A1)), (0x1800, 0x1800));
}

/// CSRRW writes, CSRRS sets and CSRRC clears bits, and each returns the old
/// value. The immediate forms take 5 bits.
///
/// RISC-V unprivileged ISA 20191213, section 9.1.
#[test]
fn csr_instructions_write_set_and_clear() {
    let machine = run(asm!(
        "
        addi a5, zero, 0x0f0
        csrrw a0, mscratch, a5
        addi a5, zero, 0x00f
        csrrs a1, mscratch, a5
        addi a5, zero, 0x018
        csrrc a2, mscratch, a5
        csrrwi a3, mscratch, 0x15
        csrrsi a4, mscratch, 0x0a
        csrrci a5, mscratch, 0x11
        j .
        "
    ));
    let x: Vec<_> = (A0..=A5).map(|n| machine.cpu.x(n)).collect();
    assert_eq!(x, [0, 0xF0, 0xFF, 0xE7, 0x15, 0x1F]);
}

/// A CSR whose address starts with 0b11 is read-only, and writing it is
/// illegal. RISC-V privileged architecture 20211203, section 2.1.
#[test]
fn writing_a_read_only_csr_is_illegal() {
    // csrrw zero, marchid, zero
    let elf = asm!(".word 0xf1201073");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, opcode: 0xF120_1073 });
}

/// Table 7-1 of QingKeV2_Processor_Manual V1.3 lists the CSRs. mcycle, mtval
/// and mhartid are not among them.
#[test]
fn a_csr_the_manual_does_not_list_stops_the_run() {
    let what = "a CSR that the QingKe V2 manual does not list";
    let expected = ComponentFault::Unpredictable { pc: 0, what };
    assert_eq!(fault(asm!("csrrs a0, mcycle, zero")), expected);
    assert_eq!(fault(asm!("csrrs a0, mtval, zero")), expected);
    assert_eq!(fault(asm!("csrrs a0, mhartid, zero")), expected);
}

/// RISC-V External Debug Support Version 0.13.2, section 4.8: the CSRs at 0x7B0
/// to 0x7B3 "are only accessible from Debug Mode".
#[test]
fn a_csr_of_the_debug_mode_is_illegal_outside_it() {
    for elf in [asm!("csrrs a0, 0x7b0, zero"), asm!("csrrw zero, 0x7b3, a0")] {
        assert!(matches!(fault(elf), ComponentFault::InvalidOpcode { pc: 0, .. }));
    }
}

/// STCLK and STE count the core's cycles. The count starts at the end of the
/// store, and the load reads it in its second cycle.
///
/// QingKeV2_Processor_Manual V1.3, tables 4-1 and 4-2.
#[test]
fn systick_counts_the_cycles_between_two_instructions() {
    let machine = run(asm!(
        "
        lui a0, 0xe000f
        addi a1, zero, 5
        sw a1, 0(a0)
        nop
        nop
        lw a2, 8(a0)
        beq zero, zero, .
        "
    ));
    assert_eq!(machine.cpu.x(A2), 3);
}

/// QingKeV2_Processor_Manual V1.3, table 4-1: the reset value of each register
/// is 0.
#[test]
fn reset_stops_systick_and_clears_its_count() {
    let mut machine = run(asm!(
        "
        lui a0, 0xe000f
        lw a2, 0(a0)
        lw a3, 8(a0)
        addi a1, zero, 5
        sw a1, 0(a0)
        beq zero, zero, .
        "
    ));
    machine.reset();
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!((machine.cpu.x(A2), machine.cpu.x(A3)), (0, 0));
}

/// The manual does not say what an access of less than a word does.
#[test]
fn a_byte_access_to_systick_stops_the_run() {
    let refused = ComponentFault::Unmodelled { what: "an access to SysTick of less than a word" };
    let elf = asm!(
        "
        lui a0, 0xe000f
        lbu a0, 8(a0)
        "
    );
    assert_eq!(fault(elf), refused);
    let elf = asm!(
        "
        lui a0, 0xe000f
        sb a0, 8(a0)
        "
    );
    assert_eq!(fault(elf), refused);
}

// ---- sleep and time ----

/// QingKeV2_Processor_Manual V1.3, section 5.1.
#[test]
fn wfi_puts_the_core_to_sleep() {
    let mut machine = machine(asm!("wfi"));
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    assert_eq!(machine.cycles(), 1);
    assert_eq!(machine.step(), Ok(0));
    machine.cpu.skip_until(1000);
    assert_eq!(machine.cycles(), 1000);
    machine.reset();
    assert!(!machine.cpu.sleeping());
}

/// The manual gives no cycles. These counts are provisional, until they are
/// measured on hardware. QingKeV2_Processor_Manual V1.3, table 1-1, has only
/// the 2 stages of the pipeline and its static branch prediction.
#[test]
fn accesses_and_jumps_take_a_cycle_more() {
    let mut machine = machine(asm!(
        "
        lui a0, 0x20000
        lw a1, 0(a0)
        sw a1, 0(a0)
        bne a1, a1, . + 8
        beq a1, a1, . + 4
        jal zero, . + 4
        csrrs a1, mcause, zero
        ecall
        "
    ));
    let cycles: Vec<_> = (0..8).map(|_| machine.step().unwrap()).collect();
    assert_eq!(cycles, [1, 2, 2, 1, 2, 2, 1, 2]);
    assert_eq!(machine.cycles(), 13);
}

// ---- accesses that wait ----

/// A bus whose data is outside the core.
struct Waiting {
    op: u32,
}

impl Bus for Waiting {
    /// The address, and the value of a write.
    type Io = (u32, Option<u32>);

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
        Ok(Answer::Now((self.op >> (8 * (addr & 2))) as u16))
    }

    fn read(
        &mut self,
        addr: u32,
        _: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, Self::Io>, ComponentFault> {
        assert_eq!(cycle, 1);
        Ok(Answer::Io((addr, None)))
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), Self::Io>, ComponentFault> {
        assert_eq!(cycle, 1);
        Ok(Answer::Io((addr, Some(value))))
    }
}

#[test]
fn a_load_waits_for_its_value() {
    let mut cpu = Cpu::new(Config { reset_vector: 0, vectors: 39, deep_sleep: false });
    cpu.set_x(A0, 0x4000_0000);
    // lb a1, 1(a0)
    let mut bus = Waiting { op: 0x0015_0583 };
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting((0x4000_0001, None))));
    assert_eq!((cpu.now(), cpu.x(A1)), (0, 0));
    assert_eq!(cpu.resume(Ok(0x80)), Ok(2));
    assert_eq!((cpu.now(), cpu.pc, cpu.x(A1)), (2, 4, 0xFFFF_FF80));
}

#[test]
fn a_store_waits_until_it_is_done() {
    let mut cpu = Cpu::new(Config { reset_vector: 0, vectors: 39, deep_sleep: false });
    cpu.set_x(A0, 0x4000_0000);
    // sw a0, 0(a0)
    let mut bus = Waiting { op: 0x00A5_2023 };
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting((0x4000_0000, Some(0x4000_0000)))));
    let fault = ComponentFault::BadDataAddress { addr: 0x4000_0000 };
    assert_eq!(cpu.resume(Err(fault)), Err(ComponentFault::BadDataAddress { addr: 0x4000_0000 }));
}

/// A memory of 64 KB, which is closed at first.
struct Closing {
    halves: Vec<u16>,
    closed: bool,
}

impl Closing {
    /// With `half` at the address `addr`.
    fn with(addr: u32, half: u16) -> Self {
        let mut halves = vec![0; 0x8000];
        halves[addr as usize / 2] = half;
        Closing { halves, closed: true }
    }
}

impl Bus for Closing {
    type Io = u32;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault> {
        let half = self.halves[addr as usize / 2];
        Ok(if self.closed { Answer::Io(addr) } else { Answer::Now(half) })
    }

    fn read(
        &mut self,
        addr: u32,
        _: Size,
        _: Cycles,
    ) -> Result<Answer<u32, Self::Io>, ComponentFault> {
        let half = self.halves[addr as usize / 2];
        Ok(if self.closed { Answer::Io(addr) } else { Answer::Now(half.into()) })
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        _: u32,
        _: Cycles,
    ) -> Result<Answer<(), Self::Io>, ComponentFault> {
        unreachable!()
    }
}

#[test]
fn an_instruction_waits_for_the_memory_that_it_is_in() {
    let mut cpu = Cpu::new(Config { reset_vector: 0, vectors: 39, deep_sleep: false });
    // c.li a0, 5
    let mut bus = Closing::with(0, 0x4515);
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting(0)));
    bus.closed = false;
    assert_eq!(cpu.resume(Ok(0)), Ok(0));
    assert_eq!((cpu.now(), cpu.pc), (0, 0));
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Done(1)));
    assert_eq!((cpu.now(), cpu.pc, cpu.x(A0)), (1, 2, 5));
}

/// QingKeV2_Processor_Manual V1.3, section 3.5: with mtvec's MODE1 the entry of
/// the vector table is the handler's address.
#[test]
fn an_interrupt_waits_for_the_address_of_its_handler() {
    let mut cpu = Cpu::new(Config { reset_vector: 0, vectors: 39, deep_sleep: false });
    // csrwi mtvec, 3, then the NMI, whose number is 2.
    assert_eq!(cpu.begin(&mut Waiting { op: 0x3051_D073 }), Ok(Progress::Done(1)));
    cpu.lines_set(1 << 2);
    let mut bus = Closing::with(8, 0x100);
    assert_eq!(cpu.begin(&mut bus), Ok(Progress::Waiting(8)));
    bus.closed = false;
    assert_eq!(cpu.resume(Ok(0)), Ok(0));
    assert!(matches!(cpu.begin(&mut bus), Ok(Progress::Done(_))));
    assert_eq!(cpu.pc, 0x100);
}
