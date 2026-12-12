//! The exception model, driven through instructions on a machine with a
//! full vector table.
//!
//! Each test cites the part of the ARMv6-M Architecture Reference Manual
//! it checks, by section number in DDI 0419E (ID070218). The citations and
//! the behaviour they describe were checked against that revision's text.

use microsim_core::Fault;
use microsim_loader::Segment;

use crate::bare::{FLASH_BASE, Machine, RAM_BASE, RAM_SIZE};
use crate::scs::exception::*;
use crate::{Bus, Config, Size};

const TOP: u32 = RAM_BASE + RAM_SIZE;
/// Where vectors without a handler of their own point: a branch to itself.
const UNEXPECTED: u32 = FLASH_BASE + 0xC0;
const MAIN: u32 = FLASH_BASE + 0x100;
const HANDLERS: u32 = FLASH_BASE + 0x200;

const ICSR: u32 = 0xE000_ED04;
const VTOR: u32 = 0xE000_ED08;
const SCR: u32 = 0xE000_ED10;
const ISER: u32 = 0xE000_E100;
const IPR0: u32 = 0xE000_E400;
const SYST_CSR: u32 = 0xE000_E010;
const SYST_RVR: u32 = 0xE000_E014;

// A few encodings.
const NOP: u16 = 0xBF00;
const B_SELF: u16 = 0xE7FE;
const BX_LR: u16 = 0x4770;
const SVC: u16 = 0xDF00;
const WFI: u16 = 0xBF30;
const WFE: u16 = 0xBF20;
const CPSID: u16 = 0xB672;
const CPSIE: u16 = 0xB662;
const UDF: u16 = 0xDE00;
/// STR r1, [r0]
const STR_R1_R0: u16 = 0x6001;
/// STR r3, [r2]
const STR_R3_R2: u16 = 0x6013;
/// LDR r1, [r0]
const LDR_R1_R0: u16 = 0x6801;

fn movs(reg: u16, imm: u16) -> u16 {
    0x2000 | reg << 8 | imm
}

/// A machine that runs the HardFault handler, with `main` at [`MAIN`] and
/// handlers for the given exceptions. Returns it with the address of each
/// handler.
fn machine(main: &[u16], handlers: &[(u32, &[u16])]) -> (Machine, Vec<u32>) {
    let mut image = vec![0xFFu8; 0x400];
    let mut put = |addr: u32, bytes: &[u8]| {
        let at = (addr - FLASH_BASE) as usize;
        image[at..at + bytes.len()].copy_from_slice(bytes);
    };
    let halfwords = |code: &[u16]| code.iter().flat_map(|h| h.to_le_bytes()).collect::<Vec<u8>>();
    put(FLASH_BASE, &TOP.to_le_bytes());
    put(FLASH_BASE + 4, &(MAIN | 1).to_le_bytes());
    for n in 2..48 {
        put(FLASH_BASE + 4 * n, &(UNEXPECTED | 1).to_le_bytes());
    }
    put(UNEXPECTED, &halfwords(&[B_SELF]));
    put(MAIN, &halfwords(main));
    let mut addresses = Vec::new();
    let mut at = HANDLERS;
    for &(number, code) in handlers {
        put(FLASH_BASE + 4 * number, &(at | 1).to_le_bytes());
        put(at, &halfwords(code));
        addresses.push(at);
        at += (2 * code.len() as u32).next_multiple_of(4);
    }
    let mut m = Machine::with_config(Config::cortex_m0plus());
    m.load(&[Segment { addr: FLASH_BASE, data: image }]).unwrap();
    m.reset().unwrap();
    (m, addresses)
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

/// B1.5.6 "Exception entry behavior" and B1.5.8 "Exception return
/// behavior": SVC stacks r0-r3, r12, LR, the return address and xPSR, runs
/// the handler in Handler mode with EXC_RETURN in LR, and BX LR restores
/// everything.
#[test]
fn svc_stacks_the_registers_and_returns() {
    let (mut m, h) = machine(
        &[movs(0, 1), SVC, movs(1, 2), B_SELF],
        &[(SVCALL, &[movs(0, 7), movs(4, 3), BX_LR])],
    );
    m.cpu.r[12] = 0x1212;
    m.cpu.lr = 0x1414;
    step(&mut m);
    assert_eq!(step(&mut m), 15, "entry cycles (Cortex-M0+ TRM)");
    assert_eq!(m.cpu.ipsr, SVCALL);
    assert_eq!(m.cpu.pc, h[0]);
    assert_eq!(m.cpu.lr, 0xFFFF_FFF9, "return to Thread mode, main stack");
    assert_eq!(m.cpu.sp(), TOP - 0x20);
    assert_eq!(frame(&m, TOP - 0x20), [1, 0, 0, 0, 0x1212, 0x1414, MAIN + 4, 1 << 24]);

    steps(&mut m, 2);
    assert_eq!(step(&mut m), 13, "return cycles");
    assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.sp()), (0, MAIN + 4, TOP));
    // r0 comes back from the frame; r4 is not stacked.
    assert_eq!((m.cpu.r[0], m.cpu.r[4], m.cpu.r[12], m.cpu.lr), (1, 3, 0x1212, 0x1414));
    step(&mut m);
    assert_eq!(m.cpu.r[1], 2);
}

/// B1.5.7 "Stack alignment on exception entry": the frame is 8-byte
/// aligned, and bit [9] of the stacked xPSR records the padding word.
#[test]
fn the_frame_is_8_byte_aligned_and_return_undoes_the_padding() {
    let (mut m, _) = machine(&[SVC, B_SELF], &[(SVCALL, &[BX_LR])]);
    m.cpu.set_sp(TOP - 4);
    step(&mut m);
    assert_eq!(m.cpu.sp(), TOP - 0x28);
    assert_eq!(word(&m, TOP - 0x28 + 0x1C), 1 << 24 | 1 << 9);
    step(&mut m);
    assert_eq!(m.cpu.sp(), TOP - 4);
}

/// B1.5.6: with CONTROL.SPSEL set, Thread mode's frame goes on the process
/// stack and EXC_RETURN says so; the handler runs on the main stack with
/// SPSEL clear, and the return restores it.
#[test]
fn thread_mode_on_the_process_stack_stacks_there() {
    let psp = RAM_BASE + 0x800;
    let main = [0xF380, 0x8809, 0xF381, 0x8814, SVC, B_SELF]; // MSR PSP, r0; MSR CONTROL, r1; SVC
    let handler = [0xF3EF, 0x8214, 0x466B, BX_LR]; // MRS r2, CONTROL; MOV r3, sp; BX LR
    let (mut m, _) = machine(&main, &[(SVCALL, &handler)]);
    m.cpu.r[0] = psp;
    m.cpu.r[1] = 2;
    steps(&mut m, 3);
    assert_eq!(m.cpu.lr, 0xFFFF_FFFD);
    assert_eq!((m.cpu.psp(), m.cpu.msp()), (psp - 0x20, TOP));
    assert_eq!(word(&m, psp - 0x20 + 0x18), MAIN + 10);
    steps(&mut m, 2);
    assert_eq!((m.cpu.r[2], m.cpu.r[3]), (0, TOP));
    step(&mut m);
    assert_eq!((m.cpu.control(), m.cpu.sp()), (2, psp));
}

/// B1.5.4 "Exception priorities and preemption": PendSV set inside the SVC
/// handler, at the same priority, waits. B1.5.12 "Exceptions on exception
/// return, and tail-chaining exceptions": when the SVC handler returns, the
/// core goes straight to PendSV with the same frame.
#[test]
fn a_waiting_exception_is_tail_chained() {
    let (mut m, h) = machine(
        &[SVC, movs(5, 1), B_SELF],
        &[(SVCALL, &[STR_R1_R0, NOP, BX_LR]), (PENDSV, &[movs(4, 5), BX_LR])],
    );
    m.cpu.r[0] = ICSR;
    m.cpu.r[1] = 1 << 28;
    steps(&mut m, 3);
    assert_eq!(m.cpu.ipsr, SVCALL, "PendSV does not preempt an exception of the same priority");
    assert_eq!(step(&mut m), 6, "tail-chaining cycles");
    assert_eq!(
        (m.cpu.ipsr, m.cpu.pc, m.cpu.lr, m.cpu.sp()),
        (PENDSV, h[1], 0xFFFF_FFF9, TOP - 0x20)
    );
    steps(&mut m, 2);
    assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.r[4]), (0, MAIN + 2, 5));
}

/// B3.4.1 "NVIC operation": an interrupt is taken only when enabled; a
/// level-sensitive interrupt "still asserted on return from the ISR"
/// becomes pending again.
#[test]
fn interrupt_lines_are_level_sensitive() {
    let (mut m, h) = machine(&[NOP, STR_R1_R0, NOP, NOP, B_SELF], &[(IRQ0, &[NOP, BX_LR])]);
    m.cpu.r[0] = ISER;
    m.cpu.r[1] = 1;
    m.cpu.set_irq_lines(1);
    step(&mut m);
    assert_eq!(m.cpu.ipsr, 0, "not enabled yet");
    assert!(m.cpu.scs.is_pending(IRQ0));
    step(&mut m);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (IRQ0, h[0]));
    step(&mut m);
    assert_eq!(step(&mut m), 6, "the line is still high: straight back in");
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (IRQ0, h[0]));
    m.cpu.set_irq_lines(0);
    steps(&mut m, 2);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (0, MAIN + 4));
    assert!(!m.cpu.scs.is_pending(IRQ0));
}

/// B1.5.4: "only an exception with a higher priority can preempt" an active
/// one. Ties between pending exceptions go to the lowest exception number.
#[test]
fn only_more_urgent_interrupts_preempt() {
    let handler: &[u16] = &[NOP, NOP, NOP, B_SELF];
    let (mut m, h) = machine(
        &[STR_R1_R0, STR_R3_R2, B_SELF],
        &[(IRQ0, handler), (IRQ0 + 1, handler), (IRQ0 + 2, handler), (IRQ0 + 3, handler)],
    );
    // IRQ0 at 0x80, IRQ1 at 0x40, IRQ2 at 0x00, IRQ3 at 0x40; all enabled.
    (m.cpu.r[0], m.cpu.r[1], m.cpu.r[2], m.cpu.r[3]) = (IPR0, 0x4000_4080, ISER, 0xF);
    steps(&mut m, 2);
    m.cpu.set_irq_lines(0b1010);
    step(&mut m);
    assert_eq!(m.cpu.ipsr, IRQ0 + 1, "IRQ1 and IRQ3 tie; the lower number wins");
    m.cpu.set_irq_lines(0b1011);
    step(&mut m);
    assert_eq!(m.cpu.ipsr, IRQ0 + 1, "IRQ0 is less urgent, IRQ3 as urgent");
    m.cpu.set_irq_lines(0b1111);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.lr), (IRQ0 + 2, h[2], 0xFFFF_FFF1));
}

/// B1.5.19 "Wait For Interrupt": a pending interrupt wakes WFI even with
/// PRIMASK set; the core carries on after WFI without taking it, and takes
/// it once PRIMASK is cleared.
#[test]
fn wfi_wakes_on_an_interrupt_masked_by_primask() {
    let (mut m, h) =
        machine(&[STR_R1_R0, CPSID, WFI, movs(5, 1), CPSIE, NOP, B_SELF], &[(IRQ0, &[B_SELF])]);
    (m.cpu.r[0], m.cpu.r[1]) = (ISER, 1);
    steps(&mut m, 3);
    assert!(m.cpu.sleeping());
    assert_eq!(step(&mut m), 0);
    m.cpu.set_irq_lines(1);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.r[5]), (0, 1));
    step(&mut m);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (IRQ0, h[0]));
    assert_eq!(word(&m, TOP - 0x20 + 0x18), MAIN + 10);
}

/// B1.5.18 "Wait For Event and Send Event" and B3.2.7 "System Control
/// Register, SCR": with SEVONPEND, an interrupt becoming pending wakes WFE
/// even while disabled, and is not taken.
#[test]
fn sevonpend_wakes_wfe_on_a_disabled_interrupt() {
    for sevonpend in [false, true] {
        let (mut m, _) = machine(&[STR_R1_R0, WFE, movs(5, 1), B_SELF], &[]);
        (m.cpu.r[0], m.cpu.r[1]) = (SCR, if sevonpend { 0x10 } else { 0 });
        steps(&mut m, 2);
        assert!(m.cpu.sleeping());
        m.cpu.set_irq_lines(1);
        let woke = step(&mut m) != 0;
        assert_eq!(woke, sevonpend);
        if woke {
            assert_eq!((m.cpu.ipsr, m.cpu.r[5]), (0, 1));
        }
    }
}

/// B3.2.7 "System Control Register, SCR" and B1.5.17 "Power management":
/// with SLEEPONEXIT, returning to Thread mode puts the core to sleep.
#[test]
fn sleep_on_exit_sleeps_after_the_handler() {
    let (mut m, _) = machine(&[STR_R1_R0, SVC, movs(5, 1), B_SELF], &[(SVCALL, &[BX_LR])]);
    (m.cpu.r[0], m.cpu.r[1]) = (SCR, 2);
    steps(&mut m, 3);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (0, MAIN + 4));
    assert!(m.cpu.sleeping());
    assert_eq!(step(&mut m), 0);
}

/// B1.5.4, "Priority escalation": SVC that cannot preempt (here because
/// PRIMASK is set) escalates to HardFault.
#[test]
fn svc_with_primask_set_escalates_to_hard_fault() {
    let (mut m, _) = machine(&[CPSID, SVC, B_SELF], &[(HARD_FAULT, &[B_SELF])]);
    steps(&mut m, 2);
    assert_eq!(m.cpu.ipsr, HARD_FAULT);
}

/// B1.5.15 "Unrecoverable exception cases": a fault in the HardFault
/// handler has nowhere to go, and the core enters Lockup.
#[test]
fn a_fault_in_the_hard_fault_handler_locks_up() {
    let (mut m, h) = machine(&[UDF], &[(HARD_FAULT, &[UDF])]);
    step(&mut m);
    assert_eq!(m.cpu.ipsr, HARD_FAULT);
    assert_eq!(
        word(&m, TOP - 0x20 + 0x18),
        MAIN,
        "a fault stacks the faulting instruction's address"
    );
    assert_eq!(m.step(), Err(Fault::Lockup { pc: h[0], why: "an undefined instruction" }));
}

/// A3.2.1 "Alignment behavior": a "non word-aligned LDR" always faults,
/// and the HardFault stacks the faulting instruction's address.
#[test]
fn an_unaligned_access_runs_the_hard_fault_handler() {
    let (mut m, h) = machine(&[NOP, LDR_R1_R0], &[(HARD_FAULT, &[B_SELF])]);
    m.cpu.r[0] = RAM_BASE + 2;
    steps(&mut m, 2);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (HARD_FAULT, h[0]));
    assert_eq!(word(&m, TOP - 0x20 + 0x18), MAIN + 2);
}

/// B1.5.3 "The vector table" and A3.2.1: a vector without bit [0] leaves
/// EPSR.T clear, so the handler's first instruction raises a HardFault,
/// which stacks the handler address.
#[test]
fn a_vector_without_the_thumb_bit_faults_in_the_handler() {
    let (mut m, h) = machine(&[SVC], &[(SVCALL, &[NOP]), (HARD_FAULT, &[B_SELF])]);
    // Replace the SVC vector with one that lacks bit 0.
    m.load(&[Segment { addr: FLASH_BASE + 4 * SVCALL, data: h[0].to_le_bytes().to_vec() }])
        .unwrap();
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (SVCALL, h[0]));
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (HARD_FAULT, h[1]));
    assert_eq!(word(&m, TOP - 0x40 + 0x18), h[0]);
}

/// B3.2.5 "Vector Table Offset Register, VTOR": the vector table can move
/// to RAM.
#[test]
fn vtor_moves_the_vector_table() {
    let (mut m, h) = machine(&[STR_R1_R0, SVC, B_SELF], &[(SVCALL, &[B_SELF])]);
    let table = RAM_BASE + 0x400;
    m.mem.write(table + 4 * SVCALL, Size::Word, (h[0] + 2) | 1, 0).unwrap();
    (m.cpu.r[0], m.cpu.r[1]) = (VTOR, table);
    steps(&mut m, 2);
    assert_eq!(m.cpu.pc, h[0] + 2);
}

/// B3.1.1 "General rules for PPB register accesses": "Unprivileged
/// accesses to the PPB generate a HardFault error".
#[test]
fn unprivileged_access_to_the_scs_raises_a_hard_fault() {
    let (mut m, _) = machine(&[0xF382, 0x8814, LDR_R1_R0], &[(HARD_FAULT, &[B_SELF])]); // MSR CONTROL, r2
    (m.cpu.r[0], m.cpu.r[2]) = (ICSR, 1);
    steps(&mut m, 2);
    assert_eq!(m.cpu.ipsr, HARD_FAULT);
}

/// B3.1.1: the PPB "only supports aligned word accesses. Byte and halfword
/// access is UNPREDICTABLE."
#[test]
fn byte_accesses_to_the_scs_are_refused() {
    let (mut m, _) = machine(&[0x7001], &[]); // STRB r1, [r0]
    m.cpu.r[0] = ICSR;
    assert!(matches!(m.step(), Err(Fault::Unpredictable { .. })));
}

/// B1.5.8 "Exception return behavior": EXC_RETURN values other than the
/// three in Table B1-5 are UNPREDICTABLE.
#[test]
fn an_invalid_exc_return_is_refused() {
    let (mut m, _) = machine(&[SVC], &[(SVCALL, &[0x4718])]); // BX r3
    m.cpu.r[3] = 0xFFFF_FFF5;
    step(&mut m);
    assert!(matches!(m.step(), Err(Fault::Unpredictable { .. })));
}

/// B3.3.1 "SysTick operation" and B3.3.3 "SysTick Control and Status
/// Register, SYST_CSR": with the reload at 99, the counter
/// reaches zero every 100 cycles, and the exception is taken at the next
/// instruction boundary. Reading CSR reports COUNTFLAG once.
#[test]
fn systick_interrupts_every_reload_plus_one_cycles() {
    let handler = [0x6805, 0x6806, BX_LR]; // LDR r5, [r0]; LDR r6, [r0]
    let (mut m, _) = machine(&[STR_R3_R2, STR_R1_R0, B_SELF], &[(SYSTICK, &handler)]);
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
    let (mut m, _) =
        machine(&[STR_R3_R2, STR_R1_R0, WFI, B_SELF], &[(SYSTICK, &[movs(4, 1), BX_LR])]);
    (m.cpu.r[0], m.cpu.r[1], m.cpu.r[2], m.cpu.r[3]) = (SYST_CSR, 0b111, SYST_RVR, 999);
    steps(&mut m, 3);
    assert!(m.cpu.sleeping());
    assert_eq!(m.run(100), Ok(crate::bare::Stop::Halted));
    assert_eq!(m.cpu.r[4], 1);
    assert!(m.cycles() > 1003 + 15);
}
