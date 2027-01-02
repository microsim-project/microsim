//! The exception model, driven through instructions on a machine with a
//! full vector table.
//!
//! Each test cites the part of the ARMv6-M Architecture Reference Manual
//! it checks, by section number in DDI 0419E (ID070218). The citations and
//! the behaviour they describe were checked against that revision's text.

use std::convert::Infallible;

use microsim_asm::thumb_asm;
use microsim_core::ComponentFault;
use microsim_loader::{EM_ARM, elf_parse, elf_symbol};

use crate::bare::{Machine, Memory, RAM_BASE, RAM_SIZE};
use crate::scs::exception::*;
use crate::{Answer, Bus, Config, Cycles, Rights, Size, all};

const TOP: u32 = RAM_BASE + RAM_SIZE;

const ICSR: u32 = 0xE000_ED04;
const VTOR: u32 = 0xE000_ED08;
const SCR: u32 = 0xE000_ED10;
const ISER: u32 = 0xE000_E100;
const IPR0: u32 = 0xE000_E400;
const SYST_CSR: u32 = 0xE000_E010;
const SYST_RVR: u32 = 0xE000_E014;

/// A machine with a program from `thumb_asm!` in its flash, reset.
///
/// The program starts with its vector table: the initial stack pointer,
/// 0x2000_3000, then a word for each exception by its number, placed with
/// `.org 4 * number`. A vector left out is zero and lacks the Thumb bit, so
/// a stray exception faults, and then locks up.
fn machine(elf: &[u8]) -> Machine {
    let mut m = Machine::with_config(Config::cortex_m0plus());
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    assert_eq!(m.cpu.sp(), TOP, "the vector table starts with the stack pointer");
    m
}

/// The address of the label `name`. A `.thumb_func` label has bit 0 set
/// in the symbol table, as in a vector, and this clears it.
pub(crate) fn label(elf: &[u8], name: &str) -> u32 {
    elf_symbol(elf, EM_ARM, name).unwrap() & !1
}

fn step(m: &mut Machine) -> u32 {
    m.step().unwrap()
}

fn steps(m: &mut Machine, count: usize) {
    for _ in 0..count {
        step(m);
    }
}

fn word(m: &Machine, addr: u32) -> u32 {
    m.mem.peek(addr, Size::Word).unwrap()
}

/// The eight words of an exception frame at `addr`.
fn frame(m: &Machine, addr: u32) -> [u32; 8] {
    std::array::from_fn(|i| word(m, addr + 4 * i as u32))
}

/// SVC stacks r0-r3, r12, LR, the return address and xPSR, runs the handler in
/// Handler mode with EXC_RETURN in LR, and BX LR restores everything.
///
/// DDI 0419E sections B1.5.6, "Exception entry behavior", and B1.5.8,
/// "Exception return behavior".
#[test]
fn svc_stacks_the_registers_and_returns() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            movs r0, #1
            svc #0
        after_svc:
            movs r1, #2
            b .
            .thumb_func
        svc:
            movs r0, #7
            movs r4, #3
            bx lr
        "
    );
    let mut m = machine(elf);
    m.cpu.r[12] = 0x1212;
    m.cpu.lr = 0x1414;
    step(&mut m);
    assert_eq!(step(&mut m), 15, "entry cycles (Cortex-M0+ TRM)");
    assert_eq!(m.cpu.ipsr, SVCALL);
    assert_eq!(m.cpu.pc, label(elf, "svc"));
    assert_eq!(m.cpu.lr, 0xFFFF_FFF9, "return to Thread mode, main stack");
    assert_eq!(m.cpu.sp(), TOP - 0x20);
    let after_svc = label(elf, "after_svc");
    assert_eq!(frame(&m, TOP - 0x20), [1, 0, 0, 0, 0x1212, 0x1414, after_svc, 1 << 24]);

    steps(&mut m, 2);
    assert_eq!(step(&mut m), 13, "return cycles");
    assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.sp()), (0, after_svc, TOP));
    // r0 comes back from the frame; r4 is not stacked.
    assert_eq!((m.cpu.r[0], m.cpu.r[4], m.cpu.r[12], m.cpu.lr), (1, 3, 0x1212, 0x1414));
    step(&mut m);
    assert_eq!(m.cpu.r[1], 2);
}

/// The frame is 8-byte aligned, and bit [9] of the stacked xPSR records the
/// padding word, which the return takes off again.
///
/// DDI 0419E section B1.5.7, "Stack alignment on exception entry".
#[test]
fn the_frame_is_8_byte_aligned_and_return_undoes_the_padding() {
    let mut m = machine(thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            svc #0
            b .
            .thumb_func
        svc:
            bx lr
        "
    ));
    m.cpu.set_sp(TOP - 4);
    step(&mut m);
    assert_eq!(m.cpu.sp(), TOP - 0x28);
    assert_eq!(word(&m, TOP - 0x28 + 0x1C), 1 << 24 | 1 << 9);
    step(&mut m);
    assert_eq!(m.cpu.sp(), TOP - 4);
}

/// With CONTROL.SPSEL set, Thread mode's frame goes on the process stack and
/// EXC_RETURN says so.
///
/// The handler runs on the main stack with SPSEL clear, and the return restores
/// it. DDI 0419E section B1.5.6.
#[test]
fn thread_mode_on_the_process_stack_stacks_there() {
    let psp = RAM_BASE + 0x800;
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            msr psp, r0
            msr control, r1
            svc #0
        after_svc:
            b .
            .thumb_func
        svc:
            mrs r2, control
            mov r3, sp
            bx lr
        "
    );
    let mut m = machine(elf);
    m.cpu.r[0] = psp;
    m.cpu.r[1] = 2;
    steps(&mut m, 3);
    assert_eq!(m.cpu.lr, 0xFFFF_FFFD);
    assert_eq!((m.cpu.psp(), m.cpu.msp()), (psp - 0x20, TOP));
    assert_eq!(word(&m, psp - 0x20 + 0x18), label(elf, "after_svc"));
    steps(&mut m, 2);
    assert_eq!((m.cpu.r[2], m.cpu.r[3]), (0, TOP));
    step(&mut m);
    assert_eq!((m.cpu.control(), m.cpu.sp()), (2, psp));
}

/// PendSV set inside the SVC handler, at the same priority, waits, and the
/// core goes straight to it from the SVC handler's return, with the same frame.
///
/// DDI 0419E sections B1.5.4, "Exception priorities and preemption", and
/// B1.5.12, "Exceptions on exception return, and tail-chaining exceptions".
#[test]
fn a_waiting_exception_is_tail_chained() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 14
            .word pendsv
            .org 4 * 48
            .thumb_func
        main:
            svc #0
        after_svc:
            movs r5, #1
            b .
            .thumb_func
        svc:
            str r1, [r0]
            nop
            bx lr
            .thumb_func
        pendsv:
            movs r4, #5
            bx lr
        "
    );
    let mut m = machine(elf);
    m.cpu.r[0] = ICSR;
    m.cpu.r[1] = 1 << 28;
    steps(&mut m, 3);
    assert_eq!(m.cpu.ipsr, SVCALL, "PendSV does not preempt an exception of the same priority");
    assert_eq!(step(&mut m), 6, "tail-chaining cycles");
    assert_eq!(
        (m.cpu.ipsr, m.cpu.pc, m.cpu.lr, m.cpu.sp()),
        (PENDSV, label(elf, "pendsv"), 0xFFFF_FFF9, TOP - 0x20)
    );
    steps(&mut m, 2);
    assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.r[4]), (0, label(elf, "after_svc"), 5));
}

/// The memory of a machine, with the cycles of their instructions at which the
/// core read data from it.
struct Timed<'a>(&'a mut Memory, Vec<Cycles>);

impl Bus for Timed<'_> {
    type Io = Infallible;

    fn fetch(
        &mut self,
        addr: u32,
        rights: &dyn Fn() -> Rights,
    ) -> Result<Answer<u16, Infallible>, ComponentFault> {
        self.0.fetch(addr, rights)
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        rights: &dyn Fn() -> Rights,
        cycle: Cycles,
    ) -> Result<Answer<u32, Infallible>, ComponentFault> {
        self.1.push(cycle);
        self.0.read(addr, size, rights, cycle)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        rights: &dyn Fn() -> Rights,
        cycle: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        self.0.write(addr, size, value, rights, cycle)
    }
}

/// A tail-chained exception's vector is read before the handler begins, and
/// after the last word of the POP that returned. The handler would otherwise
/// begin in the past.
///
/// DDI 0419E section B1.5.12. Neither it nor the Cortex-M0+ TRM gives the cycle
/// of the read.
#[test]
fn the_vector_of_a_tail_chained_exception_is_read_before_its_handler_begins() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 14
            .word pendsv
            .org 4 * 48
            .thumb_func
        main:
            svc #0
            .thumb_func
        svc:
            push {r0-r7, lr}
            str r1, [r0]
            pop {r0-r7, pc}
            .thumb_func
        pendsv:
            str r1, [r0]
            bx lr
        "
    );
    let mut m = machine(elf);
    m.cpu.r[0] = ICSR;
    m.cpu.r[1] = 1 << 28;
    steps(&mut m, 3);
    for reads in [vec![1, 2, 3, 4, 5, 6, 7, 8, 9, 9], vec![5]] {
        let mut bus = Timed(&mut m.mem, Vec::new());
        let cycles = m.cpu.step(&mut bus).unwrap();
        assert_eq!(bus.1, reads);
        assert_eq!(cycles, reads.last().unwrap() + 1);
        assert_eq!(m.cpu.ipsr, PENDSV);
        step(&mut m);
    }
}

/// An interrupt is taken only when enabled, and one whose line is still high
/// when its handler returns is taken again.
///
/// DDI 0419E section B3.4.1, "NVIC operation": a level-sensitive interrupt
/// "still asserted on return from the ISR" becomes pending again.
#[test]
fn interrupt_lines_are_level_sensitive() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 16
            .word irq0
            .org 4 * 48
            .thumb_func
        main:
            nop
            str r1, [r0]
        after_enable:
            nop
            nop
            b .
            .thumb_func
        irq0:
            nop
            bx lr
        "
    );
    let mut m = machine(elf);
    let irq0 = label(elf, "irq0");
    m.cpu.r[0] = ISER;
    m.cpu.r[1] = 1;
    m.cpu.irq_lines_set(1);
    step(&mut m);
    assert_eq!(m.cpu.ipsr, 0, "not enabled yet");
    assert!(m.cpu.scs.is_pending(IRQ0));
    step(&mut m);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (IRQ0, irq0));
    step(&mut m);
    assert_eq!(step(&mut m), 6, "the line is still high: straight back in");
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (IRQ0, irq0));
    m.cpu.irq_lines_set(0);
    steps(&mut m, 2);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (0, label(elf, "after_enable")));
    assert!(!m.cpu.scs.is_pending(IRQ0));
}

/// The NMI's line keeps it pending while it is high, whatever PRIMASK is, and
/// wakes the core. The handler runs again until the line is low.
///
/// DDI 0419E sections B1.5.4, "Exception priorities and preemption", with NMI
/// at -2, and B3.4.1, on level-sensitive interrupts.
#[test]
fn the_nmi_line_interrupts_a_core_that_masks_and_sleeps() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 2
            .word nmi
            .org 4 * 48
            .thumb_func
        main:
            cpsid i
            wfi
        after_wfi:
            b .
            .thumb_func
        nmi:
            adds r4, #1
            bx lr
        "
    );
    let mut m = machine(elf);
    steps(&mut m, 2);
    assert!(m.cpu.sleeping() && !m.cpu.has_work());
    m.cpu.nmi_line_set(true);
    assert!(m.cpu.has_work());
    while m.cpu.r[4] < 3 {
        step(&mut m);
        assert_eq!(m.cpu.ipsr, NMI);
    }
    assert_eq!(word(&m, TOP - 4), 1 << 24, "the xPSR of Thread mode");
    m.cpu.nmi_line_set(false);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (0, label(elf, "after_wfi")));
}

/// Only a more urgent interrupt preempts an active one, and ties between
/// pending ones go to the lowest exception number.
///
/// DDI 0419E section B1.5.4: "only an exception with a higher priority can
/// preempt" an active one.
#[test]
fn only_more_urgent_interrupts_preempt() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 16
            .word irq0, irq1, irq2, irq3
            .org 4 * 48
            .thumb_func
        main:
            str r1, [r0]
            str r3, [r2]
            b .
            .thumb_func
        irq0:
            b .
            .thumb_func
        irq1:
            b .
            .thumb_func
        irq2:
            b .
            .thumb_func
        irq3:
            b .
        "
    );
    let mut m = machine(elf);
    // IRQ0 at 0x80, IRQ1 at 0x40, IRQ2 at 0x00, IRQ3 at 0x40; all enabled.
    (m.cpu.r[0], m.cpu.r[1], m.cpu.r[2], m.cpu.r[3]) = (IPR0, 0x4000_4080, ISER, 0xF);
    steps(&mut m, 2);
    m.cpu.irq_lines_set(0b1010);
    step(&mut m);
    assert_eq!(m.cpu.ipsr, IRQ0 + 1, "IRQ1 and IRQ3 tie; the lower number wins");
    m.cpu.irq_lines_set(0b1011);
    step(&mut m);
    assert_eq!(m.cpu.ipsr, IRQ0 + 1, "IRQ0 is less urgent, IRQ3 as urgent");
    m.cpu.irq_lines_set(0b1111);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.lr), (IRQ0 + 2, label(elf, "irq2"), 0xFFFF_FFF1));
}

/// A pending interrupt wakes WFI even with PRIMASK set, and the core carries
/// on after WFI without taking it until PRIMASK is cleared.
///
/// DDI 0419E section B1.5.19, "Wait For Interrupt".
#[test]
fn wfi_wakes_on_an_interrupt_masked_by_primask() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 16
            .word irq0
            .org 4 * 48
            .thumb_func
        main:
            str r1, [r0]
            cpsid i
            wfi
            movs r5, #1
            cpsie i
        after_cpsie:
            nop
            b .
            .thumb_func
        irq0:
            b .
        "
    );
    let mut m = machine(elf);
    (m.cpu.r[0], m.cpu.r[1]) = (ISER, 1);
    steps(&mut m, 3);
    assert!(m.cpu.sleeping());
    assert_eq!(step(&mut m), 0);
    m.cpu.irq_lines_set(1);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.r[5]), (0, 1));
    step(&mut m);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (IRQ0, label(elf, "irq0")));
    assert_eq!(word(&m, TOP - 0x20 + 0x18), label(elf, "after_cpsie"));
}

/// With SEVONPEND, an interrupt becoming pending wakes WFE even while it is
/// disabled, and is not taken.
///
/// DDI 0419E sections B1.5.18, "Wait For Event and Send Event", and B3.2.7,
/// "System Control Register, SCR".
#[test]
fn sevonpend_wakes_wfe_on_a_disabled_interrupt() {
    for sevonpend in [false, true] {
        let mut m = machine(thumb_asm!(
            "
                .word 0x20003000, main
                .org 4 * 48
                .thumb_func
            main:
                str r1, [r0]
                wfe
                movs r5, #1
                b .
            "
        ));
        (m.cpu.r[0], m.cpu.r[1]) = (SCR, if sevonpend { 0x10 } else { 0 });
        steps(&mut m, 2);
        assert!(m.cpu.sleeping());
        m.cpu.irq_lines_set(1);
        let woke = step(&mut m) != 0;
        assert_eq!(woke, sevonpend);
        if woke {
            assert_eq!((m.cpu.ipsr, m.cpu.r[5]), (0, 1));
        }
    }
}

/// With SEVONPEND, an interrupt that becomes pending while the core sleeps in
/// WFE ends that and leaves no event for the next WFE. One that became pending
/// before does.
///
/// DDI 0419E section B1.5.18: "Any WFE wakeup event [...] sets the Event
/// Register". An RP2040 B1 slept in the second WFE all the same.
#[test]
fn an_interrupt_that_ends_a_wfe_leaves_no_event() {
    for before in [false, true] {
        let mut m = machine(thumb_asm!(
            "
                .word 0x20003000, main
                .org 4 * 48
                .thumb_func
            main:
                str r1, [r0]
                wfe
                wfe
                b .
            "
        ));
        (m.cpu.r[0], m.cpu.r[1]) = (SCR, 0x10);
        step(&mut m);
        if before {
            m.cpu.irq_lines_set(1);
        }
        step(&mut m);
        assert_eq!(m.cpu.sleeping(), !before);
        m.cpu.irq_lines_set(1);
        step(&mut m);
        assert!(m.cpu.sleeping());
    }
}

/// A core whose chip takes cycles to wake it takes them before the next
/// instruction, but not before an exception, nor if it did not sleep.
///
/// On an RP2040 B1 they are 4: the instruction after a WFI with PRIMASK set
/// comes as many cycles later than the interrupt, while a handler starts when
/// it does in a core that was awake.
#[test]
fn a_core_takes_its_wake_cycles_unless_it_takes_an_exception() {
    for (masked, pending, cycles) in
        [(true, false, [2, 4, 1]), (false, false, [2, 15, 2]), (true, true, [2, 1, 2])]
    {
        let elf = thumb_asm!(
            "
                .word 0x20003000, main
                .org 4 * 16
                .word irq0
                .org 4 * 48
                .thumb_func
            main:
                str r1, [r0]
                msr PRIMASK, r2
                wfi
                movs r5, #1
                b .
                .thumb_func
            irq0:
                b .
            "
        );
        let config = Config { wake_cycles: 4, ..Config::cortex_m0plus() };
        let mut m = Machine::with_config(config);
        m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        m.reset().unwrap();
        (m.cpu.r[0], m.cpu.r[1], m.cpu.r[2]) = (ISER, 1, u32::from(masked));
        steps(&mut m, 2);
        m.cpu.irq_lines_set(u32::from(pending));
        let first = step(&mut m);
        m.cpu.irq_lines_set(1);
        let took = [first, step(&mut m), step(&mut m)];
        assert_eq!(took, cycles, "PRIMASK {masked}, pending {pending}");
    }
}

/// The entry of an interrupt that a store to NVIC_ISPR requests takes a cycle
/// less than that of one from outside the core.
///
/// DDI 0484C section 3.6.1 gives 15 cycles. On an RP2040 B1 the handler started
/// a cycle before that.
#[test]
fn an_exception_requested_by_a_store_is_entered_a_cycle_earlier() {
    for (own, cycles) in [(true, 14), (false, 15)] {
        let mut m = machine(thumb_asm!(
            "
                .word 0x20003000, main
                .org 4 * 16
                .word irq0
                .org 4 * 48
                .thumb_func
            main:
                str r1, [r0]
                str r1, [r2]
                nop
                b .
                .thumb_func
            irq0:
                b .
            "
        ));
        // To NVIC_ISPR, or to the RAM.
        (m.cpu.r[0], m.cpu.r[1], m.cpu.r[2]) = (ISER, 1, if own { 0xE000_E200 } else { RAM_BASE });
        steps(&mut m, 2);
        if !own {
            m.cpu.irq_lines_set(1);
        }
        assert_eq!((step(&mut m), m.cpu.ipsr), (cycles, IRQ0));
    }
}

/// With SLEEPONEXIT, returning to Thread mode puts the core to sleep.
///
/// DDI 0419E sections B3.2.7, "System Control Register, SCR", and B1.5.17,
/// "Power management".
#[test]
fn sleep_on_exit_sleeps_after_the_handler() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            str r1, [r0]
            svc #0
        after_svc:
            movs r5, #1
            b .
            .thumb_func
        svc:
            bx lr
        "
    );
    let mut m = machine(elf);
    (m.cpu.r[0], m.cpu.r[1]) = (SCR, 2);
    steps(&mut m, 3);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (0, label(elf, "after_svc")));
    assert!(m.cpu.sleeping());
    assert_eq!(step(&mut m), 0);
}

/// Each way into deep sleep is a fault on a core whose config does not say
/// that the chip around it models deep sleep.
///
/// DDI 0419E sections B3.2.7, "System Control Register, SCR", and B1.5.17,
/// "Power management": SLEEPDEEP selects deep sleep for WFI, WFE and
/// sleep-on-exit, and the chip decides what that is. On the STM32C0 it is Stop
/// or Standby mode (RM0490 rev 6 section 5.3.2, table 28).
#[test]
fn deep_sleep_without_a_chip_that_models_it_is_a_fault() {
    let wfi = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 48
            .thumb_func
        main:
            str r1, [r0]
            wfi
        "
    );
    let wfe = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 48
            .thumb_func
        main:
            str r1, [r0]
            wfe
        "
    );
    let on_exit = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            str r1, [r0]
            svc #0
            b .
            .thumb_func
        svc:
            bx lr
        "
    );
    const SLEEPONEXIT: u32 = 1 << 1;
    const SLEEPDEEP: u32 = 1 << 2;
    let deep_sleep = Err(ComponentFault::Unmodelled { what: "deep sleep (SCR SLEEPDEEP)" });
    for (name, elf, scr, steps) in [
        ("WFI", wfi, SLEEPDEEP, 2),
        ("WFE", wfe, SLEEPDEEP, 2),
        ("sleep-on-exit", on_exit, SLEEPONEXIT | SLEEPDEEP, 3),
    ] {
        let mut m = machine(elf);
        (m.cpu.r[0], m.cpu.r[1]) = (SCR, scr);
        for _ in 1..steps {
            step(&mut m);
        }
        assert_eq!(m.step(), deep_sleep, "{name}");
        assert!(!m.cpu.sleeping(), "{name}");
    }
}

/// SVC that cannot preempt, here because PRIMASK is set, escalates to
/// HardFault.
///
/// DDI 0419E section B1.5.4, "Priority escalation".
#[test]
fn svc_with_primask_set_escalates_to_hard_fault() {
    let mut m = machine(thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 3
            .word hard_fault
            .org 4 * 48
            .thumb_func
        main:
            cpsid i
            svc #0
            b .
            .thumb_func
        hard_fault:
            b .
        "
    ));
    steps(&mut m, 2);
    assert_eq!(m.cpu.ipsr, HARD_FAULT);
}

/// A fault in the HardFault handler has nowhere to go, and the core enters
/// Lockup.
///
/// DDI 0419E section B1.5.15, "Unrecoverable exception cases".
#[test]
fn a_fault_in_the_hard_fault_handler_locks_up() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 3
            .word hard_fault
            .org 4 * 48
            .thumb_func
        main:
            udf #0
            .thumb_func
        hard_fault:
            udf #0
        "
    );
    let mut m = machine(elf);
    step(&mut m);
    assert_eq!(m.cpu.ipsr, HARD_FAULT);
    assert_eq!(
        word(&m, TOP - 0x20 + 0x18),
        label(elf, "main"),
        "a fault stacks the faulting instruction's address"
    );
    let pc = label(elf, "hard_fault");
    assert_eq!(m.step(), Err(ComponentFault::Lockup { pc, why: "an undefined instruction" }));
}

/// An unaligned LDR runs the HardFault handler, which finds the faulting
/// instruction's address stacked.
///
/// DDI 0419E section A3.2.1, "Alignment behavior": "Non word-aligned LDR and
/// STR" always generate an alignment fault.
#[test]
fn an_unaligned_access_runs_the_hard_fault_handler() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 3
            .word hard_fault
            .org 4 * 48
            .thumb_func
        main:
            nop
        load:
            ldr r1, [r0]
            .thumb_func
        hard_fault:
            b .
        "
    );
    let mut m = machine(elf);
    m.cpu.r[0] = RAM_BASE + 2;
    steps(&mut m, 2);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (HARD_FAULT, label(elf, "hard_fault")));
    assert_eq!(word(&m, TOP - 0x20 + 0x18), label(elf, "load"));
}

/// A vector without bit [0] leaves EPSR.T clear, so the handler's first
/// instruction raises a HardFault, which stacks the handler's address.
///
/// DDI 0419E sections B1.5.3, "The vector table", and A3.2.1.
#[test]
fn a_vector_without_the_thumb_bit_faults_in_the_handler() {
    // svc is not a .thumb_func, so its vector lacks bit 0.
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 3
            .word hard_fault
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            svc #0
        svc:
            nop
            .thumb_func
        hard_fault:
            b .
        "
    );
    let mut m = machine(elf);
    let svc = label(elf, "svc");
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (SVCALL, svc));
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (HARD_FAULT, label(elf, "hard_fault")));
    assert_eq!(word(&m, TOP - 0x40 + 0x18), svc);
}

/// VTOR moves the vector table, here to RAM.
///
/// DDI 0419E section B3.2.5, "Vector Table Offset Register, VTOR".
#[test]
fn vtor_moves_the_vector_table() {
    let elf = thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            str r1, [r0]
            svc #0
            b .
            .thumb_func
        svc:
            b .
            .thumb_func
        moved:
            b .
        "
    );
    let mut m = machine(elf);
    let table = RAM_BASE + 0x400;
    m.mem.write(table + 4 * SVCALL, Size::Word, label(elf, "moved") | 1, &all, 0).unwrap();
    (m.cpu.r[0], m.cpu.r[1]) = (VTOR, table);
    steps(&mut m, 2);
    assert_eq!(m.cpu.pc, label(elf, "moved"));
}

/// Unprivileged accesses to the SCS raise a HardFault.
///
/// DDI 0419E section B3.1.1, "General rules for PPB register accesses":
/// "Unprivileged accesses to the PPB generate a HardFault error".
#[test]
fn unprivileged_access_to_the_scs_raises_a_hard_fault() {
    let mut m = machine(thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 3
            .word hard_fault
            .org 4 * 48
            .thumb_func
        main:
            msr control, r2
            ldr r1, [r0]
            .thumb_func
        hard_fault:
            b .
        "
    ));
    (m.cpu.r[0], m.cpu.r[2]) = (ICSR, 1);
    steps(&mut m, 2);
    assert_eq!(m.cpu.ipsr, HARD_FAULT);
}

/// Byte accesses to the SCS stop the run.
///
/// DDI 0419E section B3.1.1: the PPB "only supports aligned word accesses. Byte
/// and halfword access is UNPREDICTABLE."
#[test]
fn byte_accesses_to_the_scs_are_refused() {
    let mut m = machine(thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 48
            .thumb_func
        main:
            strb r1, [r0]
        "
    ));
    m.cpu.r[0] = ICSR;
    assert!(matches!(m.step(), Err(ComponentFault::Unpredictable { .. })));
}

/// An EXC_RETURN other than the three the architecture defines stops the run.
///
/// DDI 0419E section B1.5.8, "Exception return behavior": the values not in
/// table B1-5 are UNPREDICTABLE.
#[test]
fn an_invalid_exc_return_is_refused() {
    let mut m = machine(thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            svc #0
            .thumb_func
        svc:
            bx r3
        "
    ));
    m.cpu.r[3] = 0xFFFF_FFF5;
    step(&mut m);
    assert!(matches!(m.step(), Err(ComponentFault::Unpredictable { .. })));
}

/// With the reload at 99, SysTick reaches zero every 100 cycles, and its
/// exception is taken at the next instruction boundary.
///
/// Reading CSR reports COUNTFLAG once. DDI 0419E sections B3.3.1, "SysTick
/// operation", and B3.3.3, "SysTick Control and Status Register, SYST_CSR".
#[test]
fn systick_interrupts_every_reload_plus_one_cycles() {
    let mut m = machine(thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 15
            .word systick
            .org 4 * 48
            .thumb_func
        main:
            str r3, [r2]
            str r1, [r0]
            b .
            .thumb_func
        systick:
            ldr r5, [r0]
            ldr r6, [r0]
            bx lr
        "
    ));
    (m.cpu.r[0], m.cpu.r[1], m.cpu.r[2], m.cpu.r[3]) = (SYST_CSR, 0b111, SYST_RVR, 99);
    // The CSR write happens in cycle 3 (the second cycle of the second
    // STR). The counter reloads at 4 and reaches 0 at 103; B . ends
    // instructions at even cycles, so the exception is taken at 104.
    while m.cpu.ipsr == 0 {
        step(&mut m);
    }
    assert_eq!(m.cycles(), 104 + 15);
    steps(&mut m, 3);
    assert_eq!(m.cpu.r[5] >> 16, 1);
    assert_eq!(m.cpu.r[6] >> 16, 0);
    while m.cpu.ipsr == 0 {
        step(&mut m);
    }
    assert_eq!(m.cycles(), 204 + 15);
}

/// WFI sleeps until SysTick: the bare machine lets time pass while the
/// core sleeps.
#[test]
fn a_sleeping_core_wakes_for_systick() {
    let mut m = machine(thumb_asm!(
        "
            .word 0x20003000, main
            .org 4 * 15
            .word systick
            .org 4 * 48
            .thumb_func
        main:
            str r3, [r2]
            str r1, [r0]
            wfi
            b .
            .thumb_func
        systick:
            movs r4, #1
            bx lr
        "
    ));
    (m.cpu.r[0], m.cpu.r[1], m.cpu.r[2], m.cpu.r[3]) = (SYST_CSR, 0b111, SYST_RVR, 999);
    steps(&mut m, 3);
    assert!(m.cpu.sleeping());
    assert_eq!(m.run(100), Ok(crate::bare::Stop::Halted));
    assert_eq!(m.cpu.r[4], 1);
    assert!(m.cycles() > 1003 + 15);
}
