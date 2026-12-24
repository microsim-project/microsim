//! Unit tests of the configurable faults: their status registers, their
//! causes, their escalation to HardFault, and lockup.
//!
//! Sources: DDI 0403E.e, and the Cortex-M4 TRM, 100166 0001-04.

use super::*;
use crate::v7m::Config;

const CFSR: u32 = 0xE000_ED28;
const HFSR: u32 = 0xE000_ED2C;
const MMFAR: u32 = 0xE000_ED34;
const BFAR: u32 = 0xE000_ED38;
const AFSR: u32 = 0xE000_ED3C;

const USGFAULTENA: u32 = 1 << 18;
const BUSFAULTENA: u32 = 1 << 17;
const MEMFAULTENA: u32 = 1 << 16;

const UNDEFINSTR: u32 = 1 << 16;
const INVSTATE: u32 = 1 << 17;
const INVPC: u32 = 1 << 18;
const NOCP: u32 = 1 << 19;
const UNALIGNED: u32 = 1 << 24;
const DIVBYZERO: u32 = 1 << 25;
const IACCVIOL: u32 = 1 << 0;
const PRECISERR: u32 = 1 << 9;
const BFARVALID: u32 = 1 << 15;

const FORCED: u32 = 1 << 30;
const DEBUGEVT: u32 = 1 << 31;

/// Where the handlers that loop on themselves are: exception n's at
/// `HANDLERS + 4n`.
const HANDLERS: u32 = FLASH_BASE + 0x100;
/// Where the code that reset enters is.
const MAIN: u32 = FLASH_BASE + 0x200;
/// Where the handlers with code of their own are, 0x100 bytes apart.
const OWN_HANDLERS: u32 = FLASH_BASE + 0x400;

/// The address of exception `number`'s handler, if it has no code of its
/// own: a `b .` that loops on itself.
fn handler(number: u32) -> u32 {
    HANDLERS + 4 * number
}

/// A machine that takes its faults rather than stop, running `main` from
/// reset. The handler of exception n is the code `own` gives for it, or
/// else [`handler`]`(n)`.
fn machine_with_handlers(main: &[u16], own: &[(u32, &[u16])]) -> M4 {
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
    let mut m = Machine::with_v7m_config(Config::cortex_m4f());
    m.load(&segments).unwrap();
    m.reset().unwrap();
    m
}

/// Run until the core is at `addr`.
fn run_to(m: &mut M4, addr: u32) {
    for _ in 0..100 {
        if m.cpu.pc == addr {
            return;
        }
        m.step().unwrap();
    }
    panic!("the core did not reach {addr:#x}, and is at {:#x}", m.cpu.pc);
}

/// Read a System Control Space register as the debugger would, without
/// running an instruction.
fn peek_scs(m: &mut M4, addr: u32) -> u32 {
    let cycle = m.cycles();
    m.cpu.scs.read(addr - scs::BASE, Size::Word, cycle, m.cpu.ipsr).unwrap()
}

/// The return address in the frame the last exception entry stacked.
fn stacked_pc(m: &M4) -> u32 {
    m.mem.peek(m.cpu.sp() + 24, Size::Word).unwrap()
}

/// A fault whose exception is disabled escalates to HardFault, and sets
/// HFSR.FORCED as well as its own status bit. The handler returns to the
/// instruction that faulted.
///
/// DDI 0403E.e B1.5.4, "Priority escalation", B1.5.14 and B3.2.16.
#[test]
fn a_disabled_fault_escalates_to_hard_fault_with_forced() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "udf #0"));
    let mut m = machine_with_handlers(&main, &[]);
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!(m.cpu.ipsr, HARD_FAULT);
    assert_eq!((peek_scs(&mut m, CFSR), peek_scs(&mut m, HFSR)), (UNDEFINSTR, FORCED));
    assert_eq!(stacked_pc(&m), MAIN);
}

/// A fault whose exception SHCSR enables, and whose priority preempts,
/// runs its own handler. SHCSR shows it active.
///
/// DDI 0403E.e B1.5.14 and B3.2.13.
#[test]
fn an_enabled_fault_runs_its_own_handler() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "str r1, [r0]\n udf #0"));
    let mut m = machine_with_handlers(&main, &[]);
    m.cpu.r[0] = SHCSR;
    m.cpu.r[1] = USGFAULTENA;
    run_to(&mut m, handler(USAGE_FAULT));
    assert_eq!((peek_scs(&mut m, CFSR), peek_scs(&mut m, HFSR)), (UNDEFINSTR, 0));
    assert_eq!(peek_scs(&mut m, SHCSR), USGFAULTENA | 1 << 3);
    assert_eq!(stacked_pc(&m), MAIN + 2);
}

/// A fault whose group priority does not preempt the execution priority
/// escalates, though it is enabled: here BASEPRI masks UsageFault's
/// priority.
///
/// DDI 0403E.e B1.5.4: a fault escalates when "the handler priority is
/// lower than or equal to the execution priority" (B1.5.14).
#[test]
fn a_fault_that_cannot_preempt_escalates() {
    let main = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        str r1, [r0]
        str r3, [r2]
        msr basepri, r4
        udf #0
        "
    ));
    let mut m = machine_with_handlers(&main, &[]);
    m.cpu.r[0..5].copy_from_slice(&[SHCSR, USGFAULTENA, SHPR1, 0x80 << 16, 0x80]);
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!((peek_scs(&mut m, CFSR), peek_scs(&mut m, HFSR)), (UNDEFINSTR, FORCED));
}

/// A fault at priority -1 or higher, here with FAULTMASK set, locks the core
/// up, which stops the run.
///
/// DDI 0403E.e B1.5.15.
#[test]
fn a_fault_at_priority_minus_one_locks_up() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "cpsid f\n udf #0"));
    let mut m = machine_with_handlers(&main, &[]);
    m.step().unwrap();
    let why = "an undefined instruction";
    assert_eq!(m.step(), Err(ComponentFault::Lockup { pc: MAIN + 2, why }));
}

/// Each cause of a UsageFault sets its own bit of UFSR: an undefined
/// instruction, including one in the coprocessor space; execution with
/// EPSR.T clear; an unaligned load multiple; an unaligned load with
/// CCR.UNALIGN_TRP set; a divide by zero with CCR.DIV_0_TRP set; and a
/// coprocessor instruction while CPACR leaves the coprocessor disabled, as
/// it is from reset.
///
/// DDI 0403E.e B1.5.14, B3.2.15 (UFSR), B3.2.8 (CCR), A5.3.18 and B3.2.20.
#[test]
fn each_usage_fault_sets_its_status_bit() {
    type Setup = fn(&mut M4);
    let cases: [(&[u8], Setup, u32, u32); 7] = [
        (thumb_asm!(cpu = "cortex-m4", "udf #0"), |_| {}, UNDEFINSTR, MAIN),
        (thumb_asm!(cpu = "cortex-m4", ".inst.w 0xef000000"), |_| {}, UNDEFINSTR, MAIN),
        (
            thumb_asm!(cpu = "cortex-m4", "bx r0"),
            |m| m.cpu.r[0] = MAIN + 0x20,
            INVSTATE,
            MAIN + 0x20,
        ),
        (
            thumb_asm!(cpu = "cortex-m4", "ldm r0, {r1, r2}"),
            |m| m.cpu.r[0] = RAM_BASE + 2,
            UNALIGNED,
            MAIN,
        ),
        (
            thumb_asm!(cpu = "cortex-m4", "str r1, [r0]\n ldr r2, [r3]"),
            |m| m.cpu.r[0..4].copy_from_slice(&[CCR, 0x208, 0, RAM_BASE + 1]),
            UNALIGNED,
            MAIN + 2,
        ),
        (
            thumb_asm!(cpu = "cortex-m4", "str r1, [r0]\n udiv r2, r3, r4"),
            |m| m.cpu.r[0..5].copy_from_slice(&[CCR, 0x210, 0, 7, 0]),
            DIVBYZERO,
            MAIN + 2,
        ),
        // VADD.F32 s0, s0, s1, of CP10.
        (thumb_asm!(cpu = "cortex-m4", ".inst.w 0xee300a01"), |_| {}, NOCP, MAIN),
    ];
    for (elf, setup, status, at) in cases {
        let mut m = machine_with_handlers(&code(elf), &[]);
        setup(&mut m);
        run_to(&mut m, handler(HARD_FAULT));
        assert_eq!(peek_scs(&mut m, CFSR), status, "{status:#x}");
        assert_eq!(stacked_pc(&m), at, "{status:#x}");
    }
}

/// An unprivileged access to the System Control Space is a precise
/// BusFault, which records the address in BFAR. On the Cortex-M4, MMFAR is
/// the same register.
///
/// DDI 0403E.e B3.1.1: "Unprivileged access to the PPB causes BusFault
/// errors unless otherwise stated". B3.2.15 (BFSR), B3.2.18. 100166 0001-04
/// table 4-1: "BFAR and MMFAR are the same physical register".
#[test]
fn an_unprivileged_scs_access_is_a_precise_bus_fault() {
    let main = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        str r1, [r0]
        msr control, r2
        isb
        ldr r4, [r3]
        "
    ));
    let mut m = machine_with_handlers(&main, &[]);
    m.cpu.r[0..4].copy_from_slice(&[SHCSR, BUSFAULTENA, 1, CPUID]);
    run_to(&mut m, handler(BUS_FAULT));
    assert_eq!(peek_scs(&mut m, CFSR), PRECISERR | BFARVALID);
    assert_eq!((peek_scs(&mut m, BFAR), peek_scs(&mut m, MMFAR)), (CPUID, CPUID));
    assert_eq!(stacked_pc(&m), MAIN + 10);
}

/// An unprivileged access to the vendor's part of the private peripheral bus is
/// a precise BusFault, as one to the System Control Space.
///
/// 100166 0001-04, Private Peripheral Bus: the external PPB "is accessible in
/// privileged mode only".
#[test]
fn an_unprivileged_access_to_the_vendors_ppb_is_a_precise_bus_fault() {
    const VENDOR: u32 = 0xE004_2000;
    let main = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        str r1, [r0]
        msr control, r2
        isb
        ldr r4, [r3]
        "
    ));
    let mut m = machine_with_handlers(&main, &[]);
    m.cpu.r[0..4].copy_from_slice(&[SHCSR, BUSFAULTENA, 1, VENDOR]);
    run_to(&mut m, handler(BUS_FAULT));
    assert_eq!(peek_scs(&mut m, CFSR), PRECISERR | BFARVALID);
    assert_eq!(peek_scs(&mut m, BFAR), VENDOR);
}

/// Where the chip has nothing on the private peripheral bus, an access stops
/// the run and names the bus.
#[test]
fn an_access_to_the_vendors_ppb_that_nothing_answers_names_it() {
    let what = "the private peripheral bus outside the System Control Space";
    let load = code(thumb_asm!(cpu = "cortex-m4", "ldr r4, [r3]"));
    let store = code(thumb_asm!(cpu = "cortex-m4", "str r4, [r3]"));
    for code in [load, store] {
        for addr in [0xE004_1000, 0xE004_2000, 0xE00F_EFFC, 0xE00F_F000] {
            let found = fault(&code, |m| m.cpu.r[3] = addr);
            assert_eq!(found, ComponentFault::Unmodelled { what }, "{addr:#x}");
        }
    }
}

/// With CCR.USERSETMPEND set, unprivileged code may write STIR.
///
/// DDI 0403E.e B3.2.8 and B3.1.1.
#[test]
fn usersetmpend_lets_unprivileged_code_write_stir() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        str r1, [r0]
        msr control, r2
        isb
        str r4, [r3]
        "
    ));
    let m = run(&program, |m| {
        m.cpu.r[0..5].copy_from_slice(&[CCR, 0x202, 1, STIR, 3]);
    });
    assert!(m.cpu.scs.nvic.is_pending(IRQ0 + 3));
}

/// A fetch from an Execute Never region of the default memory map, here
/// the Peripheral region, is a MemManage fault with IACCVIOL, which records
/// no address.
///
/// DDI 0403E.e B3.1 table B3-1, B1.5.14 and B3.2.15 (MMFSR).
#[test]
fn a_fetch_from_execute_never_memory_is_a_mem_manage_fault() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "str r1, [r0]\n bx r2"));
    let mut m = machine_with_handlers(&main, &[]);
    m.cpu.r[0..3].copy_from_slice(&[SHCSR, MEMFAULTENA, 0x4000_0001]);
    run_to(&mut m, handler(MEM_MANAGE));
    assert_eq!(peek_scs(&mut m, CFSR), IACCVIOL);
    assert_eq!(stacked_pc(&m), 0x4000_0000);
}

/// Without a debugger, BKPT escalates to HardFault with HFSR.DEBUGEVT, and
/// not FORCED.
///
/// DDI 0403E.e B1.5.14, "HardFault on breakpoint (BKPT) escalation", and
/// B3.2.16.
#[test]
fn bkpt_escalates_with_debugevt() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "bkpt #0"));
    let mut m = machine_with_handlers(&main, &[]);
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!((peek_scs(&mut m, CFSR), peek_scs(&mut m, HFSR)), (0, DEBUGEVT));
}

/// An SVC whose priority cannot preempt escalates to HardFault with
/// HFSR.FORCED.
///
/// DDI 0403E.e B1.5.14, "HardFault on fault escalation": "Fault or
/// Supervisor Call occurred, and the handler priority is lower than or
/// equal to the execution priority".
#[test]
fn an_svc_that_cannot_preempt_escalates_with_forced() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "cpsid i\n svc #0"));
    let mut m = machine_with_handlers(&main, &[]);
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!((peek_scs(&mut m, CFSR), peek_scs(&mut m, HFSR)), (0, FORCED));
}

/// A fault in a handler of the same priority escalates, and the status
/// bits of both faults add up. Writing ones clears them: a byte of CFSR
/// clears only its own bits, and HFSR takes a word.
///
/// DDI 0403E.e B3.2.15: "Write a one to a register bit to clear the
/// corresponding fault", and "The register bits are additive". B3.2.16.
#[test]
fn fault_status_bits_add_up_and_clear_when_written_with_ones() {
    let main = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        str r1, [r0]
        msr control, r2
        isb
        ldr r0, [r3]
        "
    ));
    let bus_fault = code(thumb_asm!(cpu = "cortex-m4", "udf #0"));
    let hard_fault = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        ldr r2, [r4]
        strb r5, [r4, #2]
        ldr r6, [r4]
        ldr r1, [r4, #4]
        str r7, [r4, #4]
        ldr r3, [r4, #4]
        "
    ));
    let mut m = machine_with_handlers(&main, &[(BUS_FAULT, &bus_fault), (HARD_FAULT, &hard_fault)]);
    m.cpu.r[0..8].copy_from_slice(&[SHCSR, 0x7_0000, 1, CPUID, CFSR, 0xFF, 0, u32::MAX]);
    run_to(&mut m, OWN_HANDLERS + 0x100 + 12);
    assert_eq!(m.cpu.r[2], UNDEFINSTR | PRECISERR | BFARVALID);
    assert_eq!((m.cpu.r[6], m.cpu.r[1], m.cpu.r[3]), (PRECISERR | BFARVALID, FORCED, 0));
}

/// SHCSR keeps the enables, and shows the system exceptions that are
/// active and pending. Setting SVCALLPENDED makes SVCall pending, and the
/// core takes it: in its handler, SVCALLACT is set and SVCALLPENDED clear.
///
/// DDI 0403E.e B3.2.13: "Pending state bits[15:12] are set to 1 when an
/// exception occurs, and are cleared to 0 when the exception becomes
/// active."
#[test]
fn shcsr_keeps_the_enables_and_shows_the_exception_states() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "str r1, [r4]"));
    let svc = code(thumb_asm!(cpu = "cortex-m4", "ldr r6, [r4]"));
    let mut m = machine_with_handlers(&main, &[(SVCALL, &svc)]);
    m.cpu.r[1] = 0x7_0000 | 1 << 15;
    m.cpu.r[4] = SHCSR;
    run_to(&mut m, OWN_HANDLERS + 2);
    assert_eq!(m.cpu.r[6], 0x7_0000 | 1 << 7);
}

/// A MemManage, BusFault or UsageFault made pending while it is disabled
/// stops the run: the architecture says what happens to a disabled fault
/// when it occurs, not to one that is pending.
#[test]
fn a_fault_pending_while_disabled_is_unmodelled() {
    let what = "a MemManage, BusFault or UsageFault pending while disabled";
    assert_eq!(write(SHCSR, 1 << 12).err(), Some(ComponentFault::Unmodelled { what }));
}

/// MMFAR and BFAR are one register on the Cortex-M4, which software can
/// write. It is unknown at reset, so reading it before a fault or a write
/// sets it stops the run.
///
/// 100166 0001-04 table 4-1: MMFAR and BFAR reset to "Unknown", and "BFAR
/// and MMFAR are the same physical register". DDI 0403E.e B3.2.17 and
/// B3.2.18.
#[test]
fn mmfar_and_bfar_are_one_register_unknown_at_reset() {
    let program = code(thumb_asm!(cpu = "cortex-m4", "str r0, [r1]\n ldr r2, [r3]"));
    let m = run(&program, |m| m.cpu.r[0..4].copy_from_slice(&[0x1234, MMFAR, 0, BFAR]));
    assert_eq!(m.cpu.r[2], 0x1234);
    let load = code(thumb_asm!(cpu = "cortex-m4", "ldr r0, [r1]"));
    let what = "MMFAR and BFAR before a fault or a write sets them, as they are unknown at reset";
    assert_eq!(fault(&load, |m| m.cpu.r[1] = BFAR), ComponentFault::Unmodelled { what });
}

/// AFSR latches the AUXFAULT inputs that go high, without an exception,
/// until software writes ones to them.
///
/// 100166 0001-04 section 4.4: "a single-cycle high level on an external
/// pin causes the corresponding AFSR bit to become latched as one. The bit
/// can only be cleared by writing a one to the corresponding AFSR bit."
#[test]
fn afsr_latches_the_auxfault_inputs_until_written_with_ones() {
    let program = code(thumb_asm!(cpu = "cortex-m4", "ldr r2, [r1]\n str r0, [r1]\n ldr r3, [r1]"));
    let m = run(&program, |m| {
        m.cpu.aux_fault(0b101);
        m.cpu.aux_fault(0);
        m.cpu.r[0] = 1;
        m.cpu.r[1] = AFSR;
    });
    assert_eq!((m.cpu.r[2], m.cpu.r[3], m.cpu.ipsr), (0b101, 0b100, 0));
}

/// An exception return with a reserved EXC_RETURN raises an INVPC
/// UsageFault, chained: the frame stays on the stack, LR holds the
/// EXC_RETURN value, and the handler returned from is no longer active.
///
/// DDI 0403E.e B1.5.8, ExceptionReturn(): "illegal EXC_RETURN". "Using a
/// reserved EXC_RETURN value causes a chained UsageFault exception".
#[test]
fn a_reserved_exc_return_raises_invpc() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "str r1, [r0]\n svc #0"));
    let svc = code(thumb_asm!(cpu = "cortex-m4", "bx r5"));
    let mut m = machine_with_handlers(&main, &[(SVCALL, &svc)]);
    m.cpu.r[0] = SHCSR;
    m.cpu.r[1] = USGFAULTENA;
    m.cpu.r[5] = 0xFFFF_FFF5;
    run_to(&mut m, handler(USAGE_FAULT));
    assert_eq!((m.cpu.lr, m.cpu.sp()), (0xFFFF_FFF5, STACK_TOP - 0x20));
    assert_eq!(peek_scs(&mut m, CFSR), INVPC);
    assert_eq!(peek_scs(&mut m, SHCSR), USGFAULTENA | 1 << 3);
    assert_eq!(stacked_pc(&m), MAIN + 4);
}

/// An exception return from a handler that is not active, here after
/// software cleared SVCALLACT, raises an INVPC UsageFault.
///
/// DDI 0403E.e B1.5.8, ExceptionReturn(): "returning from an inactive
/// handler".
#[test]
fn a_return_from_an_inactive_handler_raises_invpc() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "svc #0"));
    let svc = code(thumb_asm!(cpu = "cortex-m4", "str r6, [r4]\n bx lr"));
    let mut m = machine_with_handlers(&main, &[(SVCALL, &svc)]);
    m.cpu.r[4] = SHCSR;
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!((peek_scs(&mut m, CFSR), peek_scs(&mut m, HFSR)), (INVPC, FORCED));
    assert_eq!(m.cpu.lr, 0xFFFF_FFF9);
}

/// An exception return to Thread mode while another exception is active
/// raises an INVPC UsageFault, as CCR.NONBASETHRDENA is clear.
///
/// DDI 0403E.e B1.5.8, ExceptionReturn(): "return to Thread exception
/// mismatch". B3.2.8.
#[test]
fn a_return_to_thread_mode_with_another_exception_active_raises_invpc() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "svc #0"));
    let svc = code(thumb_asm!(cpu = "cortex-m4", "str r6, [r4]\n bx lr"));
    let mut m = machine_with_handlers(&main, &[(SVCALL, &svc)]);
    m.cpu.r[4] = SHCSR;
    // SVCALLACT and PENDSVACT.
    m.cpu.r[6] = 1 << 7 | 1 << 10;
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!(peek_scs(&mut m, CFSR), INVPC);
    assert!(m.cpu.scs.nvic.is_active(PENDSV) && !m.cpu.scs.nvic.is_active(SVCALL));
}

/// An exception return whose unstacked IPSR does not match the mode it
/// returns to raises an INVPC UsageFault, after stacking the registers
/// again where they were.
///
/// DDI 0403E.e B1.5.8, ExceptionReturn(): "return IPSR is inconsistent",
/// with PushStack() "to negate PopStack()".
#[test]
fn a_return_with_an_inconsistent_ipsr_raises_invpc() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "svc #0"));
    let svc = code(thumb_asm!(
        cpu = "cortex-m4",
        "
        ldr r0, [sp, #28]
        orrs r0, r6
        str r0, [sp, #28]
        bx lr
        "
    ));
    let mut m = machine_with_handlers(&main, &[(SVCALL, &svc)]);
    m.cpu.r[6] = BUS_FAULT;
    run_to(&mut m, handler(HARD_FAULT));
    assert_eq!(peek_scs(&mut m, CFSR), INVPC);
    assert_eq!((m.cpu.lr, m.cpu.sp()), (0xFFFF_FFF9, STACK_TOP - 0x20));
    assert_eq!(stacked_pc(&m), MAIN + 2);
    let xpsr = m.mem.peek(m.cpu.sp() + 28, Size::Word).unwrap();
    assert_eq!(xpsr & 0x1FF, BUS_FAULT);
}

/// An EXC_RETURN with a bit of [27:5] clear is UNPREDICTABLE. One with bit
/// 4 clear returns to a frame with floating-point state, which is not
/// modelled yet.
///
/// DDI 0403E.e B1.5.8, ExceptionReturn(): "if !IsOnes(EXC_RETURN<27:5>) then
/// UNPREDICTABLE".
#[test]
fn exc_return_values_outside_the_model_stop_the_run() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "svc #0"));
    let svc = code(thumb_asm!(cpu = "cortex-m4", "bx r5"));
    for (exc_return, unpredictable) in [(0xF000_0019, true), (0xFFFF_FFE9, false)] {
        let mut m = machine_with_handlers(&main, &[(SVCALL, &svc)]);
        m.cpu.r[5] = exc_return;
        run_to(&mut m, OWN_HANDLERS);
        let fault = m.step().unwrap_err();
        match fault {
            ComponentFault::Unpredictable { .. } => assert!(unpredictable),
            ComponentFault::Unsupported { .. } => assert!(!unpredictable),
            other => panic!("{other:?}"),
        }
    }
}

/// A bus error on a vector read would raise a HardFault with HFSR.VECTTBL.
/// Bus errors stop the run instead, as they do for every access but the
/// core's own.
///
/// DDI 0403E.e B1.5.14, "HardFault on vector read error".
#[test]
fn a_bus_error_on_a_vector_read_stops_the_run() {
    let main = code(thumb_asm!(cpu = "cortex-m4", "str r1, [r0]\n svc #0"));
    let mut m = machine_with_handlers(&main, &[]);
    m.cpu.r[0] = VTOR;
    m.cpu.r[1] = 0x1000_0000;
    m.step().unwrap();
    assert_eq!(m.step(), Err(ComponentFault::BadDataAddress { addr: 0x1000_0000 + 4 * SVCALL }));
}
