//! Unit tests of the exception model: entry, return, faults, lockup and the
//! registers that control them, where it differs from the ARMv7-M core's.

use super::*;
use crate::nvic::exception::*;

const NVIC_ISER0: u32 = 0xE000_E100;
const NVIC_ISPR0: u32 = 0xE000_E200;
pub(super) const ICSR: u32 = 0xE000_ED04;
pub(super) const VTOR: u32 = 0xE000_ED08;
const AIRCR: u32 = 0xE000_ED0C;
const SCR: u32 = 0xE000_ED10;
const CCR: u32 = 0xE000_ED14;
pub(super) const SHPR2: u32 = 0xE000_ED1C;
const SHPR3: u32 = 0xE000_ED20;
pub(super) const SHCSR: u32 = 0xE000_ED24;
pub(super) const CFSR: u32 = 0xE000_ED28;
pub(super) const HFSR: u32 = 0xE000_ED2C;
pub(super) const BFAR: u32 = 0xE000_ED38;
const AFSR: u32 = 0xE000_ED3C;
const STIR: u32 = 0xE000_EF00;

pub(super) const MEMFAULTENA: u32 = 1 << 16;
pub(super) const BUSFAULTENA: u32 = 1 << 17;
pub(super) const USGFAULTENA: u32 = 1 << 18;

pub(super) const IACCVIOL: u32 = 1 << 0;
pub(super) const PRECISERR: u32 = 1 << 9;
pub(super) const BFARVALID: u32 = 1 << 15;
const UNDEFINSTR: u32 = 1 << 16;
const INVSTATE: u32 = 1 << 17;
const INVPC: u32 = 1 << 18;
const NOCP: u32 = 1 << 19;
pub(super) const UNALIGNED: u32 = 1 << 24;
const DIVBYZERO: u32 = 1 << 25;

pub(super) const FORCED: u32 = 1 << 30;
const DEBUGEVT: u32 = 1 << 31;

/// EXC_RETURN values, for a return to Handler mode, to Thread mode on the
/// main stack, and to Thread mode on the process stack (section D1.2.96).
const TO_HANDLER: u32 = 0xFFFF_FFB0;
pub(super) const TO_THREAD: u32 = 0xFFFF_FFB8;
pub(super) const TO_THREAD_ON_PSP: u32 = 0xFFFF_FFBC;

/// Special registers, as MSR numbers them (section C2.4.126).
pub(super) const PSP: u32 = 9;
const MSPLIM: u32 = 10;
const BASEPRI: u32 = 17;
pub(super) const FAULTMASK: u32 = 19;

/// Where the handlers that loop on themselves are: exception n's at
/// `HANDLERS + 4n`.
const HANDLERS: u32 = FLASH_BASE + 0x100;
/// Where the code that reset enters is.
pub(super) const MAIN: u32 = FLASH_BASE + 0x200;
/// Where the handlers with code of their own are, 0x100 bytes apart.
pub(super) const OWN_HANDLERS: u32 = FLASH_BASE + 0x400;

/// The address of exception `number`'s handler, if it has no code of its
/// own: a `b .` that loops on itself.
pub(super) fn handler(number: u32) -> u32 {
    HANDLERS + 4 * number
}

/// A machine that takes its faults rather than stop, running `main` from
/// reset. The handler of exception n is the code `own` gives for it, or
/// else [`handler`]`(n)`.
pub(super) fn machine_with_handlers(main: &[u16], own: &[(u32, &[u16])]) -> M33 {
    machine_with_handlers_and(Config::cortex_m33(), main, own)
}

/// As [`machine_with_handlers`], with a core configured as `config`.
pub(super) fn machine_with_handlers_and(
    config: Config,
    main: &[u16],
    own: &[(u32, &[u16])],
) -> M33 {
    let bytes = |code: &[u16]| code.iter().flat_map(|h| h.to_le_bytes()).collect::<Vec<u8>>();
    let mut vectors = vec![STACK_TOP, MAIN | 1];
    vectors.extend((2..48).map(|n| handler(n) | 1));
    let mut segments = vec![
        // B . and a NOP for each.
        Segment { addr: HANDLERS, data: bytes(&[0xE7FE, 0xBF00].repeat(48)) },
        Segment { addr: MAIN, data: bytes(&[main, &[0xE7FE]].concat()) },
    ];
    for (i, &(number, code)) in own.iter().enumerate() {
        let addr = OWN_HANDLERS + 0x100 * i as u32;
        vectors[number as usize] = addr | 1;
        segments.push(Segment { addr, data: bytes(&[code, &[0xE7FE]].concat()) });
    }
    segments.push(Segment {
        addr: FLASH_BASE,
        data: vectors.iter().flat_map(|w| w.to_le_bytes()).collect(),
    });
    let mut m = Machine::with_v8m_config(config);
    m.load(&segments).unwrap();
    m.reset().unwrap();
    m
}

/// Run until the core is at `addr`.
pub(super) fn run_to(m: &mut M33, addr: u32) {
    for _ in 0..100 {
        if m.cpu.pc == addr {
            return;
        }
        m.step().unwrap();
    }
    panic!("the core did not reach {addr:#x}, and is at {:#x}", m.cpu.pc);
}

/// Run to a fault that stops the run.
pub(super) fn run_to_fault(m: &mut M33) -> ComponentFault {
    for _ in 0..100 {
        if let Err(fault) = m.step() {
            return fault;
        }
    }
    panic!("no fault, and the core is at {:#x}", m.cpu.pc);
}

/// Read a System Control Space register without running an instruction.
pub(super) fn peek(m: &mut M33, addr: u32) -> u32 {
    let cycle = m.cycles();
    m.cpu.scs.read(addr - scs::BASE, Size::Word, cycle, m.cpu.ipsr).unwrap()
}

/// Write a System Control Space register without running an instruction.
pub(super) fn poke(m: &mut M33, addr: u32, value: u32) -> Result<scs::Requests, ComponentFault> {
    let cycle = m.cycles();
    m.cpu.scs.write(addr - scs::BASE, Size::Word, value, cycle, 0)
}

/// The word `n` of the frame at the stack pointer.
pub(super) fn stacked(m: &M33, n: u32) -> u32 {
    m.mem.peek(m.cpu.sp() + 4 * n, Size::Word).unwrap()
}

pub(super) fn bx_lr() -> Vec<u16> {
    code(thumb_asm!(cpu = "cortex-m33", "bx lr"))
}

pub(super) fn svc() -> Vec<u16> {
    code(thumb_asm!(cpu = "cortex-m33", "svc #0"))
}

/// 100230 0004-00 section B1.4: "The PPB space is privileged access only". An
/// unprivileged access is a BusFault, in the chip's part of it as in the
/// core's.
#[test]
fn an_unprivileged_access_to_the_external_ppb_is_a_precise_bus_fault() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr control, r2\n isb\n ldr r4, [r3]"));
    let mut m = machine_with_handlers(&main, &[]);
    poke(&mut m, SHCSR, BUSFAULTENA).unwrap();
    (m.cpu.r[2], m.cpu.r[3]) = (1, 0xE004_4000);
    run_to(&mut m, handler(BUS_FAULT));
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, BFAR)), (PRECISERR | BFARVALID, 0xE004_4000));
}

// ---- entry and return ----

/// Section E2.1.335, PushStack(): r0 to r3, r12, LR, the return address and
/// xPSR go to a frame of 32 bytes, aligned to 8. SPREALIGN, bit 9 of the
/// stacked xPSR, records the padding. Section D1.2.96: LR gets EXC_RETURN,
/// which without the Security Extension has S and ES clear.
#[test]
fn exception_entry_stacks_the_registers_and_return_restores_them() {
    for (sp, realigned) in [(STACK_TOP, 0), (STACK_TOP - 4, 1 << 9)] {
        let mut m = machine_with_handlers(&svc(), &[(SVCALL, &bx_lr())]);
        m.cpu.r = std::array::from_fn(|n| 0x100 + n as u32);
        m.cpu.lr = 0x1234;
        m.cpu.apsr = 0xA80F_0000;
        m.cpu.set_sp(sp);
        let before = m.cpu.r;
        m.step().unwrap();
        assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.lr), (SVCALL, OWN_HANDLERS, TO_THREAD));
        assert_eq!(m.cpu.sp(), STACK_TOP - 0x20 - if realigned == 0 { 0 } else { 8 });
        let frame: Vec<u32> = (0..8).map(|n| stacked(&m, n)).collect();
        let xpsr = 0xA90F_0000 | realigned;
        assert_eq!(frame, [0x100, 0x101, 0x102, 0x103, 0x10C, 0x1234, MAIN + 2, xpsr]);
        m.cpu.r[..4].fill(0);
        m.cpu.r[12] = 0;
        m.cpu.apsr = 0;
        m.step().unwrap();
        assert_eq!((m.cpu.r, m.cpu.lr, m.cpu.apsr), (before, 0x1234, 0xA80F_0000));
        assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.sp()), (0, MAIN + 2, sp));
    }
}

/// Section D1.2.96: SPSEL of EXC_RETURN is CONTROL.SPSEL, and Mode the mode
/// at entry. Section E2.1.16, ActivateException(): the handler runs on the
/// main stack.
#[test]
fn exc_return_records_the_mode_and_the_stack() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "movs r1, #2\n msr control, r1\n svc #0"));
    let nested = code(thumb_asm!(cpu = "cortex-m33", "str r3, [r2]\n nop"));
    let mut m = machine_with_handlers(&main, &[(SVCALL, &nested)]);
    let psp = RAM_BASE + 0x400;
    m.cpu.special_register_write(PSP, psp);
    (m.cpu.r[2], m.cpu.r[3]) = (ICSR, 1 << 31);
    run_to(&mut m, OWN_HANDLERS);
    assert_eq!((m.cpu.lr, m.cpu.psp(), m.cpu.sp()), (TO_THREAD_ON_PSP, psp - 0x20, STACK_TOP));
    assert_eq!(m.cpu.control(), 0);
    run_to(&mut m, handler(NMI));
    assert_eq!((m.cpu.lr, m.cpu.sp()), (TO_HANDLER, STACK_TOP - 0x20));
}

/// Section E2.1.121, ExceptionReturn(): an exception that waits is taken
/// without unstacking, with the same EXC_RETURN. The cycles are provisional:
/// those of the Cortex-M4, 12, 6 and 10 (100166 0001-04 section 3.9.2).
#[test]
fn a_return_goes_straight_to_an_exception_that_waits() {
    let pend = code(thumb_asm!(cpu = "cortex-m33", "str r3, [r2]\n bx lr"));
    let mut m = machine_with_handlers(&svc(), &[(SVCALL, &pend), (PENDSV, &bx_lr())]);
    // PendSV is as urgent as SVCall, so it waits for its return.
    (m.cpu.r[2], m.cpu.r[3]) = (ICSR, 1 << 28);
    assert_eq!(m.step(), Ok(12));
    m.step().unwrap();
    assert_eq!(m.step(), Ok(6));
    assert_eq!((m.cpu.ipsr, m.cpu.lr, m.cpu.sp()), (PENDSV, TO_THREAD, STACK_TOP - 0x20));
    assert_eq!(m.step(), Ok(10));
    assert_eq!((m.cpu.ipsr, m.cpu.pc, m.cpu.sp()), (0, MAIN + 2, STACK_TOP));
}

/// Section E2.1.420, ValidateExceptionReturn(): "if !IsOnes(excReturn[23:7])
/// || excReturn[1] != '0' then UNPREDICTABLE", and so is S or ES set, or DCRS
/// clear, without the Security Extension. ARMv7-M's values are among them.
#[test]
fn an_exc_return_of_the_security_extension_or_armv7m_is_unpredictable() {
    for value in [0xFFFF_FFF9, 0xFFFF_FFFD, 0xFFFF_FFB9, 0xFFFF_FFBA, 0xFFFF_FF98, 0xFFFF_FF38] {
        let mut m = machine_with_handlers(&svc(), &[(SVCALL, &bx_lr())]);
        m.step().unwrap();
        m.cpu.lr = value;
        let fault = run_to_fault(&mut m);
        assert!(matches!(fault, ComponentFault::Unpredictable { .. }), "{value:#x}: {fault:?}");
    }
}

/// Section E2.1.263, IsReturn(): any address in 0xFFxx_xxxx is an exception
/// return in Handler mode. Without bits [23:7] set it is UNPREDICTABLE. In
/// ARMv7-M 0xF is enough: here 0xF000_0000 is an address, of Execute Never
/// memory.
#[test]
fn only_an_address_that_starts_with_ff_returns_from_an_exception() {
    let mut m = machine_with_handlers(&svc(), &[(SVCALL, &bx_lr())]);
    m.step().unwrap();
    m.cpu.lr = 0xF000_0001;
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!(peek(&mut m, CFSR), IACCVIOL);
}

/// Sections E2.1.420 and E2.1.196: a return from an exception that is not
/// active raises an INVPC UsageFault, which leaves the frame on the stack.
#[test]
fn a_return_from_an_inactive_handler_raises_invpc() {
    let mut m = machine_with_handlers(&svc(), &[(SVCALL, &bx_lr())]);
    m.step().unwrap();
    poke(&mut m, SHCSR, USGFAULTENA).unwrap();
    run_to(&mut m, handler(USAGE_FAULT));
    assert_eq!((peek(&mut m, CFSR), m.cpu.lr, m.cpu.sp()), (INVPC, TO_THREAD, STACK_TOP - 0x20));
}

/// Section E2.1.330, PopStack(): a stacked IPSR that does not match the mode
/// returned to raises INVPC, without consuming the frame.
#[test]
fn a_return_with_an_inconsistent_ipsr_raises_invpc() {
    let bad = code(thumb_asm!(cpu = "cortex-m33", "str r5, [sp, #28]\n bx lr"));
    let mut m = machine_with_handlers(&svc(), &[(SVCALL, &bad)]);
    poke(&mut m, SHCSR, USGFAULTENA).unwrap();
    m.cpu.r[5] = 0x0100_0000 | PENDSV;
    run_to(&mut m, handler(USAGE_FAULT));
    assert_eq!((peek(&mut m, CFSR), m.cpu.lr, m.cpu.sp()), (INVPC, TO_THREAD, STACK_TOP - 0x20));
    assert_eq!(peek(&mut m, SHCSR), USGFAULTENA | 1 << 3, "SVCall is no longer active");
}

/// Section E2.1.121 has no check that no other exception is active on a
/// return to Thread mode, for which ARMv7-M raises INVPC unless
/// CCR.NONBASETHRDENA is set.
#[test]
fn a_return_to_thread_mode_may_leave_an_exception_active() {
    let nested = code(thumb_asm!(cpu = "cortex-m33", "str r3, [r2]\n nop"));
    let to_thread = code(thumb_asm!(cpu = "cortex-m33", "add sp, #0x20\n mvn lr, #0x47\n bx lr"));
    let mut m = machine_with_handlers(&svc(), &[(SVCALL, &nested), (NMI, &to_thread)]);
    (m.cpu.r[2], m.cpu.r[3]) = (ICSR, 1 << 31);
    run_to(&mut m, MAIN + 2);
    assert_eq!((m.cpu.ipsr, m.cpu.sp()), (0, STACK_TOP));
    assert!(m.cpu.scs.nvic.is_active(SVCALL));
}

/// Section E2.1.330: "if !IsAligned(frameptr, 8) then UNPREDICTABLE", and
/// "The IPSR value is set as UNKNOWN if the unstacked IPSR value is not
/// supported by the PE".
#[test]
fn a_return_from_a_misaligned_stack_or_to_a_missing_exception_is_unpredictable() {
    let misaligned = code(thumb_asm!(cpu = "cortex-m33", "add sp, #4\n bx lr"));
    let missing = code(thumb_asm!(cpu = "cortex-m33", "str r5, [sp, #28]\n mvn lr, #0x4F\n bx lr"));
    for own in [misaligned, missing] {
        let mut m = machine_with_handlers(&svc(), &[(SVCALL, &own)]);
        m.cpu.r[5] = 0x0100_0000 | (IRQ0 + 32);
        assert!(matches!(run_to_fault(&mut m), ComponentFault::Unpredictable { .. }));
    }
}

/// Section E2.1.91, DeActivate(): a return clears FAULTMASK, but not one from
/// NMI or HardFault. In ARMv7-M a return from HardFault does.
#[test]
fn a_return_clears_faultmask_unless_from_nmi_or_hard_fault() {
    let mask = code(thumb_asm!(cpu = "cortex-m33", "cpsid f\n bx lr"));
    let mut m = machine_with_handlers(&svc(), &[(SVCALL, &mask)]);
    run_to(&mut m, MAIN + 2);
    assert!(!m.cpu.masks().own.faultmask);
    let main = code(thumb_asm!(cpu = "cortex-m33", "str r3, [r2]\n nop"));
    let mut m = machine_with_handlers(&main, &[(NMI, &bx_lr())]);
    (m.cpu.r[2], m.cpu.r[3]) = (ICSR, 1 << 31);
    m.cpu.special_register_write(FAULTMASK, 1);
    run_to(&mut m, OWN_HANDLERS);
    run_to(&mut m, MAIN + 2);
    assert!(m.cpu.masks().own.faultmask);
}

/// Section C2.4.43: CPSID f sets FAULTMASK only "if [...]
/// ExecutionPriority() > -1", and section C2.4.126 has the same for MSR.
#[test]
fn faultmask_cannot_be_set_at_priority_minus_one() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "udf #0"));
    let set = code(thumb_asm!(
        cpu = "cortex-m33",
        "cpsid f\n mrs r6, faultmask\n movs r5, #1\n msr faultmask, r5\n mrs r7, faultmask"
    ));
    let mut m = machine_with_handlers(&main, &[(HARD_FAULT, &set)]);
    (m.cpu.r[6], m.cpu.r[7]) = (9, 9);
    run_to(&mut m, OWN_HANDLERS + 2 * set.len() as u32);
    assert_eq!((m.cpu.r[6], m.cpu.r[7]), (0, 0));
}

/// Section D1.2.142: IPSR has the exception number in Handler mode, which is
/// privileged whatever CONTROL.nPRIV says (section E2.1.16).
#[test]
fn handler_mode_is_privileged_and_shows_its_exception_in_ipsr() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "movs r1, #1\n msr control, r1\n svc #0"));
    let own = code(thumb_asm!(cpu = "cortex-m33", "mrs r4, ipsr\n ldr r5, [r2]\n nop"));
    let mut m = machine_with_handlers(&main, &[(SVCALL, &own)]);
    m.cpu.r[2] = VTOR;
    run_to(&mut m, OWN_HANDLERS + 6);
    assert_eq!((m.cpu.r[4], m.cpu.r[5]), (SVCALL, 0));
}

/// A chip's interrupt preempts, and runs again after its handler returns
/// while its line stays high (section B12.2).
#[test]
fn an_interrupt_line_that_stays_high_is_taken_again() {
    let mut m = machine_with_handlers(&[0xBF00], &[(IRQ0 + 31, &bx_lr())]);
    poke(&mut m, NVIC_ISER0, 1 << 31).unwrap();
    m.cpu.irq_lines_set(&[1 << 31]);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (IRQ0 + 31, OWN_HANDLERS));
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (IRQ0 + 31, OWN_HANDLERS));
    m.cpu.irq_lines_set(&[0]);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (0, MAIN));
}

/// An exception that interrupts an IT block returns into it (section
/// E2.1.330, "Load valid ITSTATE from memory").
#[test]
fn an_exception_in_an_it_block_returns_into_it() {
    let main = code(thumb_asm!(
        cpu = "cortex-m33",
        "cmp r0, r0\n ittee eq\n svceq #0\n moveq r4, #1\n movne r4, #2\n movne r5, #3"
    ));
    let mut m = machine_with_handlers(&main, &[(SVCALL, &bx_lr())]);
    run_to(&mut m, MAIN + 2 * main.len() as u32);
    assert_eq!((m.cpu.r[4], m.cpu.r[5]), (1, 0));
}

// ---- faults ----

/// Each cause of a UsageFault sets its bit of CFSR (sections D1.2.270 and
/// B3.9), and the frame returns to the instruction that faulted.
#[test]
fn each_usage_fault_sets_its_status_bit() {
    let cases: [(&[u8], u32); 6] = [
        (thumb_asm!(cpu = "cortex-m33", "udf #0"), UNDEFINSTR),
        (thumb_asm!(cpu = "cortex-m33", "sdiv r0, r1, r5"), DIVBYZERO),
        (thumb_asm!(cpu = "cortex-m33", "ldr r0, [r6]"), UNALIGNED),
        (thumb_asm!(cpu = "cortex-m33", "ldrd r0, r1, [r6]"), UNALIGNED),
        (thumb_asm!(cpu = "cortex-m33", "lda r0, [r6]"), UNALIGNED),
        (thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0"), NOCP),
    ];
    for (elf, bit) in cases {
        let mut m = machine_with_handlers(&code(elf), &[]);
        poke(&mut m, SHCSR, USGFAULTENA).unwrap();
        // UNALIGN_TRP and DIV_0_TRP.
        poke(&mut m, CCR, 0x219).unwrap();
        m.cpu.r[6] = RAM_BASE + 2;
        run_to(&mut m, handler(USAGE_FAULT));
        assert_eq!((peek(&mut m, CFSR), stacked(&m, 6)), (bit, MAIN));
    }
    let mut m = machine_with_handlers(&code(thumb_asm!(cpu = "cortex-m33", "bx r0")), &[]);
    poke(&mut m, SHCSR, USGFAULTENA).unwrap();
    m.cpu.r[0] = MAIN;
    run_to(&mut m, handler(USAGE_FAULT));
    assert_eq!((peek(&mut m, CFSR), stacked(&m, 6)), (INVSTATE, MAIN));
}

/// Section D1.2.9: without the traps, an unaligned load works and a division
/// by zero gives zero.
#[test]
fn unaligned_accesses_and_divisions_by_zero_trap_only_if_ccr_says_so() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r6]\n sdiv r1, r6, r5"));
    let mut m = machine_with_handlers(&main, &[]);
    (m.cpu.r[1], m.cpu.r[6]) = (7, RAM_BASE + 2);
    run_to(&mut m, MAIN + 2 * main.len() as u32);
    assert_eq!(m.cpu.r[1], 0);
}

/// Section E2.1.78, CreateException(): a fault whose exception is disabled,
/// or does not preempt, escalates to HardFault. Section D1.2.123: that sets
/// HFSR.FORCED.
#[test]
fn a_fault_that_cannot_be_taken_escalates_to_hard_fault() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "udf #0"));
    for (shcsr, basepri) in [(0, 0), (USGFAULTENA, 0x10)] {
        let mut m = machine_with_handlers(&main, &[]);
        poke(&mut m, SHCSR, shcsr).unwrap();
        poke(&mut m, scs::BASE + scs::reg::SHPR1, 0x0010_0000).unwrap();
        m.cpu.special_register_write(BASEPRI, basepri);
        run_to(&mut m, handler(HARD_FAULT));
        assert_eq!((peek(&mut m, CFSR), peek(&mut m, HFSR)), (UNDEFINSTR, FORCED));
    }
}

/// Section E2.1.78: an SVC whose priority does not preempt escalates.
#[test]
fn an_svc_that_cannot_preempt_escalates() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "cpsid i\n svc #0"));
    let mut m = machine_with_handlers(&main, &[]);
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, HFSR)), (0, FORCED));
    assert_eq!(stacked(&m, 6), MAIN + 4);
}

/// Section B3.33: a fault that escalates at priority -1 or higher locks the
/// core up, which stops the run.
#[test]
fn a_fault_in_the_hard_fault_handler_locks_up() {
    let udf = code(thumb_asm!(cpu = "cortex-m33", "udf #0"));
    let mut m = machine_with_handlers(&udf, &[(HARD_FAULT, &udf)]);
    let why = "an undefined instruction";
    assert_eq!(run_to_fault(&mut m), ComponentFault::Lockup { pc: OWN_HANDLERS, why });
}

/// Section D1.2.123: without a debugger, BKPT raises a HardFault with
/// DEBUGEVT, and not FORCED.
#[test]
fn bkpt_raises_a_hard_fault_with_debugevt() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "bkpt #0"));
    let mut m = machine_with_handlers(&main, &[]);
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!(peek(&mut m, HFSR), DEBUGEVT);
}

/// Section B8.2, R_NDML: an unprivileged access to the core's registers is
/// a synchronous BusFault.
#[test]
fn an_unprivileged_access_to_the_core_is_a_precise_bus_fault() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "movs r1, #1\n msr control, r1\n ldr r0, [r2]"));
    let mut m = machine_with_handlers(&main, &[]);
    poke(&mut m, SHCSR, BUSFAULTENA).unwrap();
    m.cpu.r[2] = VTOR;
    run_to(&mut m, handler(BUS_FAULT));
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, BFAR)), (PRECISERR | BFARVALID, VTOR));
}

/// Section B8.1: a fetch from Device memory is an IACCVIOL MemManage fault.
#[test]
fn a_fetch_from_device_memory_is_a_mem_manage_fault() {
    let mut m = machine_with_handlers(&code(thumb_asm!(cpu = "cortex-m33", "bx r0")), &[]);
    poke(&mut m, SHCSR, MEMFAULTENA).unwrap();
    m.cpu.r[0] = 0x4000_0001;
    run_to(&mut m, handler(MEM_MANAGE));
    assert_eq!((peek(&mut m, CFSR), stacked(&m, 6)), (IACCVIOL, 0x4000_0000));
}

// ---- registers ----

/// The core's registers at reset, without the Security Extension: DDI
/// 0553B.z section D1.2, and 100230 0004-00 table B2-1.
#[test]
fn the_system_control_block_resets_as_the_manual_gives_it() {
    let mut m = machine_with_handlers(&[], &[]);
    let values = [
        // RETTOBASE.
        (ICSR, 1 << 11),
        // VECTKEYSTAT, and BFHFNMINS, which is RAO/WI.
        (AIRCR, 0xFA05_2000),
        (SCR, 0),
        // Bits 9 and 0 are RES1.
        (CCR, 0x201),
        (SHCSR, 0),
        (CFSR, 0),
        (HFSR, 0),
        (AFSR, 0),
        (STIR, 0),
        (0xE000_E004, 0),
        (0xE000_E380, 0),
    ];
    for (addr, value) in values {
        assert_eq!(peek(&mut m, addr), value, "{addr:#x}");
    }
}

/// Section D1.2.126: PENDNMISET reads as whether NMI is pending, where
/// ARMv7-M's reads as whether it is active, and PENDNMICLR clears it.
#[test]
fn icsr_shows_and_clears_a_pending_nmi() {
    let mut m = machine_with_handlers(&[0xBF00], &[]);
    poke(&mut m, ICSR, 1 << 31).unwrap();
    assert_eq!(peek(&mut m, ICSR) >> 31, 1);
    poke(&mut m, ICSR, 1 << 30).unwrap();
    assert_eq!(peek(&mut m, ICSR) >> 31, 0);
    poke(&mut m, ICSR, 1 << 31).unwrap();
    run_to(&mut m, handler(NMI));
    assert_eq!(peek(&mut m, ICSR), NMI | 1 << 11);
    assert!(matches!(poke(&mut m, ICSR, 3 << 30), Err(ComponentFault::Unpredictable { .. })));
}

/// The NMI's line keeps it pending while it is high, whatever PRIMASK is, and
/// wakes the core. The handler runs again until the line is low. Sections B3.9,
/// with NMI at priority -2, and B12.2 on level-sensitive interrupts, I_WTFS.
#[test]
fn the_nmi_line_interrupts_a_core_that_masks_and_sleeps() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "cpsid i\n wfi\n b ."));
    let nmi = code(thumb_asm!(cpu = "cortex-m33", "adds r4, #1\n bx lr"));
    let mut m = machine_with_handlers(&main, &[(NMI, &nmi)]);
    m.step().unwrap();
    m.step().unwrap();
    assert!(m.cpu.sleeping() && !m.cpu.has_work());
    m.cpu.irq_lines_set(&[0, 0, 0, 1 << 63]);
    assert!(m.cpu.has_work());
    while m.cpu.r[4] < 3 {
        m.step().unwrap();
        assert_eq!(m.cpu.ipsr, NMI);
    }
    m.cpu.irq_lines_set(&[0; 4]);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (0, MAIN + 4));
}

/// Section D1.2.3: AIRCR takes PRIGROUP with the key only, and SYSRESETREQ
/// asks for a reset.
#[test]
fn aircr_keeps_prigroup_and_requests_a_reset() {
    let mut m = machine_with_handlers(&[], &[]);
    assert_eq!(poke(&mut m, AIRCR, 0x0304), Ok(scs::Requests::default()));
    assert_eq!(peek(&mut m, AIRCR), 0xFA05_2000);
    assert!(!poke(&mut m, AIRCR, 0x05FA_0300).unwrap().reset);
    assert_eq!(peek(&mut m, AIRCR), 0xFA05_2300);
    assert!(poke(&mut m, AIRCR, 0x05FA_0004).unwrap().reset);
    assert!(matches!(poke(&mut m, AIRCR, 0x05FA_0002), Err(ComponentFault::Unpredictable { .. })));
}

/// Section D1.2.9, and PM0264 rev 8 table 70: DC, IC and BP are RAZ/WI. The
/// bits without a model fault.
#[test]
fn ccr_keeps_the_traps_and_refuses_what_is_not_modelled() {
    let mut m = machine_with_handlers(&[], &[]);
    poke(&mut m, CCR, 0x7_061B).unwrap();
    assert_eq!(peek(&mut m, CCR), 0x61B);
    for value in [0x301, 0x200, 0x001] {
        assert!(matches!(poke(&mut m, CCR, value), Err(ComponentFault::Unmodelled { .. })));
    }
}

/// Section D1.2.233: SHCSR shows the active and pending states, HardFault's
/// and NMI's among them, of which the Non-secure state cannot write the
/// active ones.
#[test]
fn shcsr_shows_hard_fault_and_nmi() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "udf #0"));
    let mut m = machine_with_handlers(&main, &[]);
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!(peek(&mut m, SHCSR), 1 << 2);
    poke(&mut m, SHCSR, 0).unwrap();
    assert_eq!(peek(&mut m, SHCSR), 1 << 2);
    poke(&mut m, SHCSR, 1 << 21).unwrap();
    assert!(m.cpu.scs.nvic.is_pending(HARD_FAULT));
    poke(&mut m, ICSR, 1 << 31).unwrap();
    run_to(&mut m, handler(NMI));
    assert_eq!(peek(&mut m, SHCSR), 1 << 21 | 1 << 5 | 1 << 2);
}

/// Sections D1.2.235 and D1.2.236: the priorities take bytes, and keep the
/// bits implemented. DebugMonitor's has no model.
#[test]
fn the_system_priorities_take_bytes_and_keep_four_bits() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "strb r3, [r2, #3]\n strb r3, [r2, #7]"));
    let mut m = machine_with_handlers(&main, &[]);
    (m.cpu.r[2], m.cpu.r[3]) = (SHPR2, 0xAB);
    run_to(&mut m, MAIN + 4);
    assert_eq!((peek(&mut m, SHPR2), peek(&mut m, SHPR3)), (0xA000_0000, 0xA000_0000));
    let what = "DebugMonitor (SHPR3 PRI_12)";
    assert_eq!(poke(&mut m, SHPR3, 0x10), Err(ComponentFault::Unmodelled { what }));
}

/// Section B3.30: the vector table is at VTOR, which must be aligned to the
/// table's size, 48 entries here.
#[test]
fn vtor_moves_the_vector_table() {
    let mut m = machine_with_handlers(&svc(), &[]);
    poke(&mut m, VTOR, FLASH_BASE).unwrap();
    m.step().unwrap();
    assert_eq!(m.cpu.pc, handler(SVCALL));
    assert!(matches!(
        poke(&mut m, VTOR, FLASH_BASE + 0x80),
        Err(ComponentFault::Unpredictable { .. })
    ));
}

/// Section D1.2.9: USERSETMPEND lets unprivileged code write STIR. Section
/// D1.2.239: that makes the interrupt pending.
#[test]
fn stir_makes_an_interrupt_pending_for_unprivileged_code() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "movs r1, #1\n msr control, r1\n str r3, [r2]"));
    for (ccr, expected) in [(0x203, IRQ0 + 5), (0x201, HARD_FAULT)] {
        let mut m = machine_with_handlers(&main, &[]);
        poke(&mut m, CCR, ccr).unwrap();
        poke(&mut m, NVIC_ISER0, 1 << 5).unwrap();
        (m.cpu.r[2], m.cpu.r[3]) = (STIR, 5);
        run_to(&mut m, handler(expected));
    }
}

/// Section D1.2.188: NVIC_ITNSn is RAZ/WI from the Non-secure state.
#[test]
fn nvic_itns_reads_as_zero_and_ignores_writes() {
    let mut m = machine_with_handlers(&[], &[]);
    poke(&mut m, 0xE000_E380, u32::MAX).unwrap();
    assert_eq!(peek(&mut m, 0xE000_E380), 0);
}

// ---- SysTick and sleep ----

/// Section B11.1: SysTick counts down from SYST_RVR and pends its exception on
/// the step to zero. The core sleeps until then.
#[test]
fn systick_wakes_the_core_from_wfi() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "wfi\n nop"));
    let mut m = machine_with_handlers(&main, &[(SYSTICK, &bx_lr())]);
    poke(&mut m, 0xE000_E014, 99).unwrap();
    poke(&mut m, 0xE000_E010, 7).unwrap();
    run_to(&mut m, MAIN + 2);
    assert_eq!(m.run(1), Ok(Stop::Limit));
    // The first tick loads 99, and 99 more take it to zero.
    assert_eq!(m.cycles(), 100);
    m.step().unwrap();
    assert_eq!(m.cpu.ipsr, SYSTICK);
    m.step().unwrap();
    assert_eq!(m.cpu.pc, MAIN + 2);
}

/// Section E2.1.121: with SCR.SLEEPONEXIT, a return to Thread mode sleeps.
#[test]
fn sleep_on_exit_sleeps_after_the_handler() {
    let mut m = machine_with_handlers(&svc(), &[(SVCALL, &bx_lr())]);
    poke(&mut m, SCR, 2).unwrap();
    m.step().unwrap();
    m.step().unwrap();
    assert!(m.cpu.sleeping());
    assert_eq!(m.step(), Ok(0));
    poke(&mut m, ICSR, 1 << 28).unwrap();
    m.step().unwrap();
    assert_eq!(m.cpu.ipsr, PENDSV);
}

/// Section B3.32 and the WFI instruction, C2.4.491: an interrupt that only
/// PRIMASK holds back wakes WFI, and is not taken.
#[test]
fn wfi_wakes_for_an_interrupt_that_primask_masks() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "cpsid i\n wfi\n nop"));
    let mut m = machine_with_handlers(&main, &[]);
    run_to(&mut m, MAIN + 4);
    assert_eq!(m.step(), Ok(0));
    poke(&mut m, NVIC_ISER0, 1).unwrap();
    poke(&mut m, NVIC_ISPR0, 1).unwrap();
    run_to(&mut m, MAIN + 6);
    assert_eq!(m.cpu.ipsr, 0);
}

/// Section D1.2.230: with SEVONPEND, an interrupt that becomes pending wakes
/// WFE, though it is disabled.
#[test]
fn sevonpend_wakes_wfe_for_a_disabled_interrupt() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "wfe\n nop"));
    let mut m = machine_with_handlers(&main, &[]);
    poke(&mut m, SCR, 1 << 4).unwrap();
    m.step().unwrap();
    assert_eq!(m.step(), Ok(0));
    m.cpu.irq_lines_set(&[1]);
    m.step().unwrap();
    assert_eq!(m.cpu.pc, MAIN + 4);
}

/// Section D1.2.230: with SCR.SLEEPDEEP, sleep is deep, which takes a chip that
/// models it.
#[test]
fn deep_sleep_faults_without_a_chip_that_models_it() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "wfi"));
    let mut m = machine_with_handlers(&main, &[]);
    poke(&mut m, SCR, 4).unwrap();
    let what = "deep sleep (SCR SLEEPDEEP)";
    assert_eq!(run_to_fault(&mut m), ComponentFault::Unmodelled { what });
}

// ---- the stack limits ----

const STKOF: u32 = 1 << 20;
/// CCR with STKOFHFNMIGN.
const STKOFHFNMIGN: u32 = 0x201 | 1 << 10;

/// Sections D1.2.177 and B3.21, R_TCXN: bits [31:3] of the limits are
/// writable. Unprivileged code neither reads nor writes them (C2.4.126).
#[test]
fn the_stack_limits_keep_their_high_bits_and_are_privileged() {
    let main = code(thumb_asm!(
        cpu = "cortex-m33",
        "
        msr msplim, r0
        msr psplim, r1
        mrs r2, msplim
        mrs r3, psplim
        movs r4, #1
        msr control, r4
        msr msplim, r5
        mrs r6, msplim
        "
    ));
    let mut m = machine_with_handlers(&main, &[]);
    (m.cpu.r[0], m.cpu.r[1], m.cpu.r[6]) = (0x2000_0017, 0xFFFF_FFFF, 9);
    run_to(&mut m, MAIN + 2 * main.len() as u32);
    assert_eq!((m.cpu.r[2], m.cpu.r[3], m.cpu.r[6]), (0x2000_0010, 0xFFFF_FFF8, 0));
}

/// Section B3.21, R_QFPF and R_BRCX: an instruction that takes SP below the
/// limit raises an STKOF UsageFault, and changes neither SP, the flags nor
/// memory. It may take SP to the limit.
#[test]
fn an_instruction_that_takes_sp_below_the_limit_raises_stkof() {
    let cases: [&[u8]; 8] = [
        thumb_asm!(cpu = "cortex-m33", "push {r0-r3}"),
        thumb_asm!(cpu = "cortex-m33", "sub sp, #16"),
        thumb_asm!(cpu = "cortex-m33", "subs.w sp, sp, #16"),
        thumb_asm!(cpu = "cortex-m33", "mov sp, r4"),
        thumb_asm!(cpu = "cortex-m33", "str r0, [sp, #-16]!"),
        thumb_asm!(cpu = "cortex-m33", "strd r0, r1, [sp, #-16]!"),
        thumb_asm!(cpu = "cortex-m33", "ldr r0, [sp], #-16"),
        thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vpush {s0-s3}"),
    ];
    for elf in cases {
        let limited = |limit| {
            let mut m = machine_with_handlers(&code(elf), &[]);
            poke(&mut m, SHCSR, USGFAULTENA).unwrap();
            fpu_permit(&mut m);
            m.cpu.s[..4].fill(5);
            m.cpu.r[..5].copy_from_slice(&[1, 2, 3, 4, STACK_TOP - 0x100 - 16]);
            m.cpu.set_sp(STACK_TOP - 0x100);
            m.cpu.special_register_write(MSPLIM, limit);
            m.step().unwrap();
            m
        };
        let at_the_limit = limited(STACK_TOP - 0x100 - 16);
        assert_eq!((at_the_limit.cpu.sp(), at_the_limit.cpu.ipsr), (STACK_TOP - 0x100 - 16, 0));
        let mut m = limited(STACK_TOP - 0x100 - 8);
        // The entry overflows as well.
        assert_eq!((m.cpu.ipsr, m.cpu.sp()), (USAGE_FAULT, STACK_TOP - 0x100 - 8));
        assert_eq!((peek(&mut m, CFSR), m.cpu.apsr), (STKOF, 0));
        assert_eq!(m.mem.peek(STACK_TOP - 0x100 - 16, Size::Word), Some(0));
        assert_eq!(m.cpu.r[0], 1);
    }
}

/// Section B3.21, R_BRLT: MSR into MSP or PSP is not subject to the limit. The
/// next instruction to change SP is, even one that raises it (I_ZKSV).
#[test]
fn msr_may_take_sp_below_the_limit_until_the_next_change() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr msp, r0\n add sp, #8"));
    let mut m = machine_with_handlers(&main, &[]);
    m.cpu.special_register_write(MSPLIM, RAM_BASE + 0x100);
    m.cpu.r[0] = RAM_BASE + 0x80;
    m.step().unwrap();
    assert_eq!(m.cpu.sp(), RAM_BASE + 0x80);
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, HFSR)), (STKOF, FORCED));
}

/// Section B3.21, R_ZLZG: an entry whose frame goes below the limit stacks
/// nothing, sets SP to the limit, and raises a STKOF UsageFault. Section
/// E2.1.103, DerivedLateArrival(): the more urgent of the two runs first, and
/// the other after it.
#[test]
fn an_exception_entry_below_the_limit_raises_stkof() {
    let limit = STACK_TOP - 0x18;
    // SVCall's priority, UsageFault's, and which runs first. Of two as
    // urgent, the lower number does.
    for (svcall, usage_fault, first, second) in [
        (0x40, 0x20, USAGE_FAULT, SVCALL),
        (0x20, 0x40, SVCALL, USAGE_FAULT),
        (0x20, 0x20, USAGE_FAULT, SVCALL),
    ] {
        let mut m = machine_with_handlers(&svc(), &[(first, &bx_lr())]);
        poke(&mut m, SHCSR, USGFAULTENA).unwrap();
        poke(&mut m, SHPR2, svcall << 24).unwrap();
        poke(&mut m, scs::BASE + scs::reg::SHPR1, usage_fault << 16).unwrap();
        m.cpu.special_register_write(MSPLIM, limit);
        m.step().unwrap();
        assert_eq!((m.cpu.ipsr, m.cpu.sp(), m.cpu.lr), (first, limit, TO_THREAD));
        assert_eq!(peek(&mut m, CFSR), STKOF);
        assert!((0..6).all(|n| stacked(&m, n) == 0), "nothing is stacked");
        m.step().unwrap();
        assert_eq!((m.cpu.ipsr, m.cpu.sp(), m.cpu.lr), (second, limit, TO_THREAD));
    }
}

/// Section E2.1.103: a derived fault that cannot preempt what ran before the
/// entry escalates to HardFault, which is more urgent than the original.
#[test]
fn an_entry_below_the_limit_escalates_with_usage_fault_disabled() {
    let mut m = machine_with_handlers(&svc(), &[]);
    m.cpu.special_register_write(MSPLIM, STACK_TOP - 0x18);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, peek(&mut m, CFSR), peek(&mut m, HFSR)), (HARD_FAULT, STKOF, FORCED));
    assert!(m.cpu.scs.nvic.is_pending(SVCALL));
}

/// Section D1.2.9: with STKOFHFNMIGN, the limits do not hold at a negative
/// requested priority. Without it, a violation there locks up.
#[test]
fn stkofhfnmign_lifts_the_limit_in_the_hard_fault_handler() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "udf #0"));
    let push = code(thumb_asm!(cpu = "cortex-m33", "push {r0-r3}\n nop"));
    let machine = |ccr| {
        let mut m = machine_with_handlers(&main, &[(HARD_FAULT, &push)]);
        poke(&mut m, CCR, ccr).unwrap();
        m.cpu.special_register_write(MSPLIM, STACK_TOP - 0x20);
        m
    };
    let mut m = machine(STKOFHFNMIGN);
    run_to(&mut m, OWN_HANDLERS + 4);
    assert_eq!(m.cpu.sp(), STACK_TOP - 0x30);
    let fault = run_to_fault(&mut machine(0x201));
    assert_eq!(fault, ComponentFault::Lockup { pc: OWN_HANDLERS, why: "SP below its limit" });
}

/// Section B3.21, R_BRLT and C2.4.76: the manual leaves open whether a load
/// into SP is checked, and what a POP from below the limit does.
#[test]
fn what_the_architecture_leaves_open_about_the_limit_stops_the_run() {
    let load = code(thumb_asm!(cpu = "cortex-m33", "ldr sp, [r0]"));
    let pop = code(thumb_asm!(cpu = "cortex-m33", "pop {r0-r3}"));
    let cases = [
        (load, "a load of an address below the stack limit into SP"),
        (pop, "a POP that starts below the stack limit"),
    ];
    for (main, what) in cases {
        let mut m = machine_with_handlers(&main, &[]);
        m.cpu.r[0] = RAM_BASE;
        m.cpu.set_sp(RAM_BASE + 0xF8);
        m.cpu.special_register_write(MSPLIM, RAM_BASE + 0x100);
        assert_eq!(run_to_fault(&mut m), ComponentFault::Unsupported { pc: MAIN, what });
    }
}
