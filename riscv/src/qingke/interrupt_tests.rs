//! Unit tests of interrupts and sleep on the bare machine: entering and leaving
//! handlers, nesting, the hardware's saving of registers, and what ends WFI.
//!
//! The programs request their interrupts themselves, in PFIC_IPSR0, or the test
//! does with [`Cpu::lines_set`](super::Cpu::lines_set). Which of several
//! interrupts goes first is for the tests of [`pfic`](super::pfic).
//!
//! They have their vector table at address 0, with a jump in the place of
//! number 0, as WCH's startup files do, and keep the PFIC's base in a0.

use microsim_core::ComponentFault;
use microsim_loader::{EM_RISCV, elf_parse};

use super::bare::{Machine, RAM_BASE, Stop};
use crate::Size;

const RA: usize = 1;
const SP: usize = 2;
const T0: usize = 5;
const T1: usize = 6;
const T2: usize = 7;
const S0: usize = 8;
const S1: usize = 9;
const A0: usize = 10;
const A1: usize = 11;
const A2: usize = 12;
const A3: usize = 13;
const A4: usize = 14;
const A5: usize = 15;

macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32e_zicsr_zifencei", $text)
    };
}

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

fn fault(elf: &[u8]) -> ComponentFault {
    machine(elf).run(10_000).expect_err("the program stops with a fault")
}

fn x<const N: usize>(machine: &Machine, registers: [usize; N]) -> [u32; N] {
    registers.map(|n| machine.cpu.x(n))
}

// ---- entering and leaving ----

/// The handler of number 16 finds its number in mcause, the address of the next
/// instruction in mepc, and MIE clear with its old value in MPIE.
///
/// QingKeV2_Processor_Manual V1.3, sections 2.2 and 2.4 and table 3-1.
#[test]
fn an_interrupt_runs_its_handler_between_two_instructions() {
    let machine = run(asm!(
        "
        j start
        .space 0x3c
        .word handler
        start:
        lui a0, 0xe000e
        addi a1, zero, 3
        csrrw zero, mtvec, a1
        lui a1, 0x10
        sw a1, 0x100(a0)
        csrrsi zero, mstatus, 8
        sw a1, 0x200(a0)
        next:
        addi s0, zero, 1
        csrrs s1, mstatus, zero
        addi t0, zero, %lo(next)
        j .
        handler:
        csrrs a1, mcause, zero
        csrrs a2, mepc, zero
        csrrs a3, mstatus, zero
        lw a4, 0x300(a0)
        addi a5, s0, 0
        mret
        "
    ));
    let next = machine.cpu.x(T0);
    assert_eq!(x(&machine, [A1, A2, A3]), [0x8000_0010, next, 0x1880]);
    assert_eq!(machine.cpu.x(A4), 0x0001_0000, "it is active");
    assert_eq!(x(&machine, [A5, S0]), [0, 1], "the next instruction ran after the handler");
    assert_eq!(machine.cpu.x(S1), 0x1888);
}

/// With mtvec's MODE0 clear, all interrupts enter at the base address.
///
/// QingKeV2_Processor_Manual V1.3, section 2.2.
#[test]
fn a_unified_entry_takes_all_interrupts() {
    let machine = run(asm!(
        "
        lui a0, 0xe000e
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        lui a1, 0x30
        sw a1, 0x100(a0)
        csrrsi zero, mstatus, 8
        sw a1, 0x200(a0)
        j .
        .balign 4
        handler:
        addi a2, a3, 0
        csrrs a3, mcause, zero
        mret
        "
    ));
    assert_eq!(x(&machine, [A2, A3]), [0x8000_0010, 0x8000_0011]);
}

/// Two interrupts are pending. The interrupted program runs no instruction
/// between their handlers.
///
/// QingKeV2_Processor_Manual V1.3, section 3.6.
#[test]
fn a_pending_interrupt_follows_the_handler_that_returns() {
    let machine = run(asm!(
        "
        lui a0, 0xe000e
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        lui a1, 0x30
        sw a1, 0x100(a0)
        csrrsi zero, mstatus, 8
        sw a1, 0x200(a0)
        addi s0, s0, 1
        j .
        .balign 4
        handler:
        add s1, s1, s0
        addi a5, a5, 1
        mret
        "
    ));
    assert_eq!(x(&machine, [A5, S1, S0]), [2, 0, 1]);
}

/// An interrupt with a line that stays high is taken again after its handler.
#[test]
fn a_line_that_stays_high_enters_the_handler_again() {
    let mut machine = machine(asm!(
        "
        lui a0, 0xe000e
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        lui a1, 0x10
        sw a1, 0x100(a0)
        csrrsi zero, mstatus, 8
        j .
        .balign 4
        handler:
        addi a5, a5, 1
        mret
        "
    ));
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    machine.cpu.lines_set(1 << 16);
    for _ in 0..9 {
        machine.step().unwrap();
    }
    assert_eq!(machine.cpu.x(A5), 3, "an entry and two instructions, three times");
    machine.cpu.lines_set(0);
    for _ in 0..9 {
        machine.step().unwrap();
    }
    assert_eq!((machine.cpu.x(A5), machine.cpu.nesting()), (3, 0));
}

/// The channel's address goes before the vector table, which has nothing for
/// the interrupt here.
///
/// QingKeV2_Processor_Manual V1.3, section 3.5.
#[test]
fn a_vtf_channel_enters_its_handler_without_the_vector_table() {
    let machine = run(asm!(
        "
        lui a0, 0xe000e
        addi a1, zero, 3
        csrrw zero, mtvec, a1
        addi a1, zero, 16
        sb a1, 0x50(a0)
        addi a1, zero, %lo(handler) + 1
        sw a1, 0x60(a0)
        lui a1, 0x10
        sw a1, 0x100(a0)
        csrrsi zero, mstatus, 8
        sw a1, 0x200(a0)
        j .
        handler:
        csrrs a5, mcause, zero
        mret
        "
    ));
    assert_eq!(machine.cpu.x(A5), 0x8000_0010);
}

// ---- nesting ----

/// Number 16 has a lower preemption priority than 17, which it requests in its
/// handler. MIE stays set in the first, and is clear in the second, the last
/// level.
///
/// QingKeV2_Processor_Manual V1.3, sections 2.2 and 3.3.
#[test]
fn with_inesten_an_interrupt_interrupts_a_handler_once() {
    let machine = run(asm!(
        "
        j start
        .space 0x3c
        .word first, second
        start:
        lui a0, 0xe000e
        addi a1, zero, 3
        csrrw zero, mtvec, a1
        csrrwi zero, 0x804, 2
        addi a1, zero, 0x80
        sb a1, 0x410(a0)
        lui a1, 0x30
        sw a1, 0x100(a0)
        csrrsi zero, mstatus, 8
        lui a1, 0x10
        sw a1, 0x200(a0)
        csrrs s1, mstatus, zero
        j .
        first:
        csrrs t0, mepc, zero
        csrrs a2, mstatus, zero
        lui a1, 0x20
        sw a1, 0x200(a0)
        addi s0, a4, 0
        csrrs a5, mstatus, zero
        csrrw zero, mepc, t0
        mret
        second:
        csrrs a3, mstatus, zero
        lw a4, 0x4c(a0)
        mret
        "
    ));
    assert_eq!(machine.cpu.x(A2), 0x1888, "in the first handler, MIE stays set");
    assert_eq!(machine.cpu.x(A3), 0x1880, "in the second it is clear");
    assert_eq!(machine.cpu.x(A4), 0x103);
    assert_eq!(machine.cpu.x(S0), 0x103, "the second ran within the first");
    assert_eq!(x(&machine, [A5, S1]), [0x1888; 2], "each return restores MIE");
}

/// Without INESTEN the second interrupt waits, whatever its priority.
///
/// QingKeV2_Processor_Manual V1.3, section 3.2: "0: Interrupt nesting function
/// off".
#[test]
fn without_inesten_a_handler_runs_to_its_end() {
    let machine = run(asm!(
        "
        j start
        .space 0x3c
        .word first, second
        start:
        lui a0, 0xe000e
        addi a1, zero, 3
        csrrw zero, mtvec, a1
        addi a1, zero, 0x80
        sb a1, 0x410(a0)
        lui a1, 0x30
        sw a1, 0x100(a0)
        csrrsi zero, mstatus, 8
        lui a1, 0x10
        sw a1, 0x200(a0)
        j .
        first:
        lui a1, 0x20
        sw a1, 0x200(a0)
        csrrsi zero, mstatus, 8
        addi s0, a4, 0
        addi s1, zero, 1
        mret
        second:
        addi a4, s1, 0
        mret
        "
    ));
    assert_eq!(x(&machine, [S0, A4]), [0, 1]);
}

/// The model has no third level: the manual does not say what an exception in
/// the second does.
#[test]
fn an_exception_in_a_nested_handler_stops_the_run() {
    let elf = asm!(
        "
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        ecall
        .balign 4
        handler:
        ecall
        "
    );
    let what = "an exception or NMI in a nested handler";
    assert_eq!(fault(elf), ComponentFault::Unmodelled { what });
}

// ---- the hardware's saving of registers ----

/// The frame of table 3-3: x1, x5 to x7 and x10 to x15 below the old stack
/// pointer, which moves by 48. The handler changes all of them, and the
/// hardware restores them.
///
/// QingKeV2_Processor_Manual V1.3, section 3.4.
#[test]
fn with_hwstken_the_hardware_saves_and_restores_registers() {
    let mut machine = machine(asm!(
        "
        lui a0, 0xe000e
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        csrrwi zero, 0x804, 1
        lui a1, 0x10
        sw a1, 0x100(a0)
        lui sp, 0x20000
        addi sp, sp, 0x100
        addi ra, zero, 1
        addi t0, zero, 5
        addi t1, zero, 6
        addi t2, zero, 7
        addi a0, zero, 10
        addi a1, zero, 11
        addi a2, zero, 12
        addi a3, zero, 13
        addi a4, zero, 14
        addi a5, zero, 15
        csrrsi zero, mstatus, 8
        j .
        .balign 4
        handler:
        addi s0, sp, 0
        csrrs s1, mstatus, zero
        addi ra, zero, 0
        addi t0, zero, 0
        addi t1, zero, 0
        addi t2, zero, 0
        addi a0, zero, 0
        addi a1, zero, 0
        addi a2, zero, 0
        addi a3, zero, 0
        addi a4, zero, 0
        addi a5, zero, 0
        mret
        "
    ));
    const SAVED: [usize; 10] = [RA, T0, T1, T2, A0, A1, A2, A3, A4, A5];
    const VALUES: [u32; 10] = [1, 5, 6, 7, 10, 11, 12, 13, 14, 15];
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!(x(&machine, SAVED), VALUES);
    machine.cpu.lines_set(1 << 16);
    machine.step().unwrap();
    machine.cpu.lines_set(0);
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!(x(&machine, [S0, SP]), [RAM_BASE + 0x100 - 48, RAM_BASE + 0x100]);
    assert_eq!(machine.cpu.x(S1), 0x0080_1880, "MPOP is set");
    assert_eq!(x(&machine, SAVED), VALUES);
    let frame = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10].map(|i| RAM_BASE + 0x100 - 4 * i);
    assert_eq!(frame.map(|addr| machine.mem.peek(addr, Size::Word).unwrap()), VALUES);
}

/// Each handler returns as it was entered, also if HWSTKEN changed in between.
/// MPOP and MPPOP say how, and the first handler gets its MPOP back.
///
/// QingKeV2_Processor_Manual V1.3, section 7.2, below table 7-5.
#[test]
fn mpop_and_mppop_tell_which_handlers_have_a_frame() {
    let machine = run(asm!(
        "
        lui sp, 0x20000
        addi sp, sp, 0x100
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        csrrwi zero, 0x804, 1
        ecall
        csrrs t2, mstatus, zero
        j .
        .balign 4
        handler:
        bne s0, zero, second
        addi s0, zero, 1
        csrrwi zero, 0x804, 0
        csrrs t0, mepc, zero
        ecall
        csrrs s1, mstatus, zero
        csrrw zero, mstatus, s1
        addi t0, t0, 4
        csrrw zero, mepc, t0
        mret
        second:
        csrrs s0, mstatus, zero
        csrrs t1, mepc, zero
        addi t1, t1, 4
        csrrw zero, mepc, t1
        mret
        "
    ));
    assert_eq!(machine.cpu.x(S0) & 0x0180_0000, 0x0100_0000, "MPPOP alone in the second");
    assert_eq!(machine.cpu.x(S1) & 0x0180_0000, 0x0080_0000, "MPOP again in the first");
    assert_eq!(machine.cpu.x(T2) & 0x0180_0000, 0, "neither outside the handlers");
    assert_eq!(machine.cpu.x(SP), RAM_BASE + 0x100);
}

/// The manual has software control the return with MPOP, which the model does
/// not.
#[test]
fn changing_mpop_stops_the_run() {
    let elf = asm!(
        "
        lui a0, 0x800
        csrrs zero, mstatus, a0
        "
    );
    let what = "a change of mstatus.MPOP or MPPOP";
    assert_eq!(fault(elf), ComponentFault::Unsupported { pc: 4, what });
}

#[test]
fn a_misaligned_stack_pointer_stops_the_hardwares_saving() {
    let elf = asm!(
        "
        lui sp, 0x20000
        addi sp, sp, 0x102
        csrrwi zero, 0x804, 1
        ecall
        "
    );
    let what = "a stack pointer that is not a multiple of 4, with HWSTKEN set";
    assert_eq!(fault(elf), ComponentFault::Unpredictable { pc: 12, what });
}

/// CH32V003RM V1.9, section 6.5.3.1, has bits 31 to 2 as reserved and
/// read-only. The core's manual has EABIEN in bit 2.
#[test]
fn intsyscr_has_two_bits() {
    let machine = run(asm!(
        "
        csrrwi zero, 0x804, 0x1b
        csrrs a0, 0x804, zero
        j .
        "
    ));
    assert_eq!(machine.cpu.x(A0), 3);
    let what = "INTSYSCR.EABIEN";
    let refused = ComponentFault::Unsupported { pc: 0, what };
    assert_eq!(fault(asm!("csrrwi zero, 0x804, 4")), refused);
}

/// CH32V003RM V1.9, section 18.2.1: DBGMCU_CR's stop bits, 13, 12, 9 and 8, act
/// in the debug state only. STANDBY and SLEEP, bits 2 and 0, act without it.
#[test]
fn dbgmcu_cr_keeps_its_stop_bits() {
    let machine = run(asm!(
        "
        csrr a0, 0x7c0
        li a1, 0x3300
        csrw 0x7c0, a1
        csrr a1, 0x7c0
        j .
        "
    ));
    assert_eq!((machine.cpu.x(A0), machine.cpu.x(A1)), (0, 0x3300));
    for (elf, what) in [
        (asm!("csrwi 0x7c0, 4"), "DBGMCU_CR's STANDBY or SLEEP"),
        (asm!("csrwi 0x7c0, 1"), "DBGMCU_CR's STANDBY or SLEEP"),
        (asm!("csrwi 0x7c0, 2"), "a reserved bit of DBGMCU_CR"),
    ] {
        assert_eq!(fault(elf), ComponentFault::Unsupported { pc: 0, what });
    }
}

// ---- SysTick and the software interrupt ----

/// SysTick's interrupt has number 12, and wakes the core at the comparison
/// value. The handler runs before the program goes on.
///
/// QingKeV2_Processor_Manual V1.3, tables 3-1 and 4-2 and section 5.2.
#[test]
fn systick_ends_wfi_with_its_interrupt() {
    let machine = run(asm!(
        "
        lui a0, 0xe000e
        lui a4, 0xe000f
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        lui a1, 0x1
        sw a1, 0x100(a0)
        addi a1, zero, 1000
        sw a1, 0x10(a4)
        addi a1, zero, 7
        sw a1, 0(a4)
        csrrsi zero, mstatus, 8
        wfi
        addi a5, a2, 0
        j .
        .balign 4
        handler:
        lw a3, 8(a4)
        csrrs a2, mcause, zero
        sw zero, 4(a4)
        mret
        "
    ));
    assert_eq!(x(&machine, [A2, A5]), [0x8000_000C; 2]);
    // It wakes at 1000. Entering takes 2 cycles, and the load reads in its
    // second.
    assert_eq!(machine.cpu.x(A3), 1003);
}

/// The software interrupt has number 14, and comes until software clears SWIE.
///
/// QingKeV2_Processor_Manual V1.3, tables 3-1 and 4-2.
#[test]
fn swie_enters_the_handler_of_the_software_interrupt() {
    let machine = run(asm!(
        "
        lui a0, 0xe000e
        lui a4, 0xe000f
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        lui a1, 0x4
        sw a1, 0x100(a0)
        csrrsi zero, mstatus, 8
        lui a1, 0x80000
        sw a1, 0(a4)
        j .
        .balign 4
        handler:
        csrrs a2, mcause, zero
        addi a5, a5, 1
        addi a3, a5, -3
        bne a3, zero, . + 8
        sw zero, 0(a4)
        mret
        "
    ));
    assert_eq!(x(&machine, [A2, A5]), [0x8000_000E, 3]);
}

// ---- sleep ----

/// The RISC-V privileged architecture 20211203, section 3.3.3, has WFI end with
/// an interrupt that mstatus.MIE keeps back. QingKeV2_Processor_Manual V1.3,
/// section 5.2, does not say. The program goes on after the WFI.
#[test]
fn wfi_ends_with_an_interrupt_that_mie_keeps_back() {
    let mut machine = machine(asm!(
        "
        lui a0, 0xe000e
        lui a1, 0x10
        sw a1, 0x100(a0)
        wfi
        addi a5, zero, 1
        j .
        "
    ));
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    // One that is not enabled does not end it.
    machine.cpu.lines_set(1 << 17);
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    machine.cpu.lines_set(1 << 16);
    assert_eq!(machine.run(100), Ok(Stop::Halted));
    assert_eq!(machine.cpu.x(A5), 1);
}

/// WFI with WFITOWFE waits for an event, which is SETEVENT, an event from
/// outside the core, or an interrupt that becomes pending. One that came before
/// is not lost.
///
/// CH32V003RM V1.9, section 6.5.2.22: "if the WFE instruction is not executed,
/// the system will be woken up immediately after the next execution of the
/// instruction".
#[test]
fn with_wfitowfe_wfi_waits_for_an_event() {
    let mut machine = machine(asm!(
        "
        lui a0, 0xe000f
        addi a1, zero, 0x28
        sw a1, -0x2f0(a0)
        wfi
        addi a5, zero, 1
        wfi
        addi a5, zero, 2
        wfi
        j .
        "
    ));
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    assert_eq!(machine.cpu.x(A5), 1, "SETEVENT ended the first");
    machine.cpu.event_receive();
    assert!(machine.cpu.has_work());
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    assert_eq!(machine.cpu.x(A5), 2);
    // Without SEVONPEND an interrupt that is not enabled does not end it.
    machine.cpu.lines_set(1 << 16);
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    assert_eq!(machine.cpu.x(A5), 2);
}

/// With SEVONPEND an interrupt that is not enabled in the PFIC ends the wait,
/// and its handler does not run.
///
/// CH32V003RM V1.9, sections 6.4.2 and 6.5.2.22.
#[test]
fn with_sevonpend_any_interrupt_ends_a_wait_for_an_event() {
    let mut machine = machine(asm!(
        "
        lui a0, 0xe000f
        addi a1, zero, 0x18
        sw a1, -0x2f0(a0)
        csrrsi zero, mstatus, 8
        wfi
        addi a5, zero, 1
        wfi
        addi a5, zero, 2
        j .
        "
    ));
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    machine.cpu.lines_set(1 << 16);
    assert_eq!(machine.run(100), Ok(Stop::Asleep), "pending already, it is no new event");
    assert_eq!((machine.cpu.x(A5), machine.cpu.nesting()), (1, 0));
}

/// The program sleeps from the return of its handler on, and does not go on
/// after its own WFI.
///
/// CH32V003RM V1.9, section 6.5.2.22: "1: The system enters low-power mode".
#[test]
fn with_sleeponexit_the_core_sleeps_as_its_last_handler_returns() {
    let mut machine = machine(asm!(
        "
        lui a0, 0xe000e
        lui a1, 0xe000f
        addi a2, zero, 2
        sw a2, -0x2f0(a1)
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        lui a1, 0x10
        sw a1, 0x100(a0)
        csrrsi zero, mstatus, 8
        wfi
        addi a5, zero, 1
        j .
        .balign 4
        handler:
        addi a4, a4, 1
        mret
        "
    ));
    assert_eq!(machine.run(100), Ok(Stop::Asleep));
    for handled in 1..=2 {
        machine.cpu.lines_set(1 << 16);
        machine.step().unwrap();
        machine.cpu.lines_set(0);
        assert_eq!(machine.run(100), Ok(Stop::Asleep));
        assert_eq!(x(&machine, [A4, A5]), [handled, 0]);
    }
}

/// What the documents leave open, and deep sleep, which needs a chip that
/// models it.
#[test]
fn a_sleep_that_is_not_modelled_stops_the_run() {
    let deep = asm!(
        "
        lui a0, 0xe000f
        addi a1, zero, 4
        sw a1, -0x2f0(a0)
        wfi
        "
    );
    let what = "deep sleep (PFIC_SCTLR.SLEEPDEEP)";
    assert_eq!(fault(deep), ComponentFault::Unmodelled { what });
    let in_handler = asm!(
        "
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        ecall
        .balign 4
        handler:
        wfi
        "
    );
    let what = "WFI in a handler that no interrupt can interrupt";
    assert_eq!(fault(in_handler), ComponentFault::Unmodelled { what });
    let on_exit = asm!(
        "
        lui a0, 0xe000f
        addi a1, zero, 0xa
        sw a1, -0x2f0(a0)
        addi a1, zero, %lo(handler)
        csrrw zero, mtvec, a1
        ecall
        .balign 4
        handler:
        mret
        "
    );
    let what = "PFIC_SCTLR's SLEEPONEXIT together with WFITOWFE";
    assert_eq!(fault(on_exit), ComponentFault::Unmodelled { what });
}

// ---- the system reset ----

/// The program resets the core once, and RAM keeps its count.
///
/// CH32V003RM V1.9, section 6.5.2.6.
#[test]
fn resetsys_with_its_key_resets_the_core() {
    let machine = run(asm!(
        "
        lui a5, 0x20000
        lw a4, 0(a5)
        addi a4, a4, 1
        sw a4, 0(a5)
        addi a3, zero, 2
        beq a4, a3, .
        lui a0, 0xe000e
        lui a1, 0xbeef0
        addi a1, a1, 0x80
        sw a1, 0x48(a0)
        addi s0, zero, 1
        j .
        "
    ));
    assert_eq!(x(&machine, [A4, S0]), [2, 0]);
}
