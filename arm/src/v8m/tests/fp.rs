//! Unit tests of the floating-point state across exceptions, where section
//! numbers are those of DDI 0553B.z.

use super::*;
use crate::nvic::exception::*;

const CFSR: u32 = 0xE000_ED28;
const SHCSR: u32 = 0xE000_ED24;
const FPCCR: u32 = 0xE000_EF34;
const FPCAR: u32 = 0xE000_EF38;
const FPDSCR: u32 = 0xE000_EF3C;
const MVFR0: u32 = 0xE000_EF40;

const ASPEN: u32 = 1 << 31;
const LSPEN: u32 = 1 << 30;
const CLRONRET: u32 = 1 << 28;
const UFRDY: u32 = 1 << 10;
const SPLIMVIOL: u32 = 1 << 9;
const BFRDY: u32 = 1 << 6;
const MMRDY: u32 = 1 << 5;
const HFRDY: u32 = 1 << 4;
const THREAD: u32 = 1 << 3;
const USER: u32 = 1 << 1;
const LSPACT: u32 = 1;

const NOCP: u32 = 1 << 19;
const STKOF: u32 = 1 << 20;
const MSPLIM: u8 = 10;

/// EXC_RETURN to Thread mode on the main stack, with a frame that has room
/// for the floating-point state (section D1.2.96).
const TO_THREAD_WITH_FP: u32 = 0xFFFF_FFA8;

/// The S0 to S15 and FPSCR of the interrupted code.
const STATE: [u32; 17] = [0x1111, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 0x9F];

/// The frame of the SVC in [`fp_context_machine`]: 0x68 bytes, 8-byte aligned
/// below the padding word.
const FP_FRAME: u32 = STACK_TOP - 4 - 0x6C;

/// A machine whose Thread mode, with CONTROL from r3, uses the FPU, makes
/// room for a padding word, and calls SVC. The SVC handler uses the FPU
/// unless r2 is zero, and returns.
fn fp_context_machine() -> M33 {
    let elf = thumb_asm!(
        cpu = "cortex-m33",
        "
            .fpu fpv5-sp-d16
            .word 0x20003000, main
            .org 4 * 6
            .word usage_fault
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            msr control, r3
            vmov s0, r0
            sub sp, #4
            svc #0
            b .
            .thumb_func
        svc:
            cbz r2, 1f
            vmov s0, r1
        1:
            bx lr
            .thumb_func
        usage_fault:
            vmov s0, r1
            b .
        "
    );
    let mut m = Machine::with_v8m_config(Config::cortex_m33());
    m.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    fpu_permit(&mut m);
    m.cpu.s[..16].copy_from_slice(&STATE[..16]);
    m.cpu.fpscr = 0x9F;
    m.cpu.r[..4].copy_from_slice(&[0x1111, 0x2222, 1, 0]);
    m
}

fn steps(m: &mut M33, n: u32) {
    for _ in 0..n {
        m.step().unwrap();
    }
}

/// Read a System Control Space register without running an instruction.
fn peek(m: &mut M33, addr: u32) -> u32 {
    m.cpu.scs.read(addr - scs::BASE, Size::Word, 0, 0).unwrap()
}

/// Write a System Control Space register without running an instruction.
fn poke(m: &mut M33, addr: u32, value: u32) {
    m.cpu.scs.write(addr - scs::BASE, Size::Word, value, 0, 0).unwrap();
}

/// The 17 words of memory from `addr`.
fn state_at(m: &M33, addr: u32) -> [u32; 17] {
    std::array::from_fn(|i| m.mem.peek(addr + 4 * i as u32, Size::Word).unwrap())
}

/// Run Thread mode up to the SVC handler, and return the SVC's cycles. The
/// MSR sets CONTROL.FPCA, as otherwise the VMOV starts a context and loses
/// FPSCR.
fn enter_svc(m: &mut M33) -> u32 {
    m.cpu.r[3] |= 4;
    steps(m, 3);
    m.step().unwrap()
}

/// Section E2.1.335, PushStack(): with FPCCR.LSPEN clear, an entry with
/// CONTROL.FPCA set stacks S0 to S15 and FPSCR after the basic frame, in a
/// frame of 0x68 bytes, 8-byte aligned. EXC_RETURN.FType is clear, and so is
/// FPCA in the handler (section E2.1.16, ActivateException()). The return
/// takes them back (section E2.1.330, PopStack()).
///
/// The 29 and 27 cycles are those of the Cortex-M4 (100166 0001-04 section
/// 3.9.2), as 100230 0004-00 gives none for the Cortex-M33.
#[test]
fn an_fp_context_stacks_the_extended_frame() {
    let mut m = fp_context_machine();
    poke(&mut m, FPCCR, ASPEN);
    assert_eq!(enter_svc(&mut m), 29);
    assert_eq!((m.cpu.sp(), m.cpu.lr, m.cpu.control()), (FP_FRAME, TO_THREAD_WITH_FP, 0));
    assert_eq!(m.mem.peek(FP_FRAME + 0x1C, Size::Word).unwrap() >> 9 & 1, 1);
    assert_eq!(state_at(&m, FP_FRAME + 0x20), STATE);
    steps(&mut m, 2);
    assert_eq!(m.cpu.s[0], 0x2222);
    assert_eq!(m.step().unwrap(), 27);
    assert_eq!((m.cpu.s[0], m.cpu.fpscr, m.cpu.control()), (0x1111, 0x9F, 4));
    assert_eq!(m.cpu.sp(), STACK_TOP - 4);
}

/// Section B3.19, R_ZWQX: with FPCCR.LSPEN set, as at reset, entry only makes
/// room for the state, and FPCAR points at it. Section E2.1.331,
/// PreserveFPState(): the handler's first floating-point instruction stores
/// it and clears FPCCR.LSPACT before it runs.
///
/// The save's 19 cycles are those of a revision Y STM32F303RET6's Cortex-M4.
#[test]
fn lazy_stacking_saves_the_fp_state_on_first_use() {
    let mut m = fp_context_machine();
    assert_eq!(enter_svc(&mut m), 12);
    assert_eq!((m.cpu.sp(), m.cpu.lr), (FP_FRAME, TO_THREAD_WITH_FP));
    let fpccr = ASPEN | LSPEN | LSPACT | THREAD | HFRDY;
    assert_eq!((peek(&mut m, FPCCR), peek(&mut m, FPCAR)), (fpccr, FP_FRAME + 0x20));
    assert_eq!(state_at(&m, FP_FRAME + 0x20), [0; 17]);
    m.step().unwrap();
    let handler = m.cpu.pc;
    assert_eq!(m.step().unwrap(), 19);
    assert_eq!((m.cpu.pc, m.cpu.s[0]), (handler, 0x1111));
    assert_eq!(peek(&mut m, FPCCR) & LSPACT, 0);
    assert_eq!(state_at(&m, FP_FRAME + 0x20), STATE);
    m.step().unwrap();
    // The handler's context starts with FPSCR from FPDSCR.
    assert_eq!((m.cpu.s[0], m.cpu.fpscr), (0x2222, 0));
    assert_eq!(m.step().unwrap(), 27);
    assert_eq!((m.cpu.s[0], m.cpu.fpscr, m.cpu.control()), (0x1111, 0x9F, 4));
    assert_eq!(m.cpu.sp(), STACK_TOP - 4);
}

/// Section E2.1.330, PopStack(): with FPCCR.LSPACT still set the "State in
/// floating-point is still valid", and the return only clears LSPACT.
#[test]
fn a_return_before_the_lazy_save_leaves_the_fp_state() {
    let mut m = fp_context_machine();
    m.cpu.r[2] = 0;
    enter_svc(&mut m);
    m.step().unwrap();
    assert_eq!(m.step().unwrap(), 10);
    assert_eq!((m.cpu.s[0], m.cpu.fpscr, m.cpu.control()), (0x1111, 0x9F, 4));
    assert_eq!((peek(&mut m, FPCCR) & LSPACT, m.cpu.sp()), (0, STACK_TOP - 4));
    assert_eq!(state_at(&m, FP_FRAME + 0x20), [0; 17]);
}

/// Section E2.1.418, UpdateFPCCR(): FPCCR records that the code was
/// unprivileged, in Thread mode, and at a priority at which HardFault, and
/// the other faults where enabled, could have been taken.
#[test]
fn lazy_stacking_records_who_was_running() {
    let all = MMRDY | BFRDY | UFRDY;
    for (shcsr, ready) in [(1 << 16, MMRDY), (1 << 17, BFRDY), (1 << 18, UFRDY), (7 << 16, all)] {
        let mut m = fp_context_machine();
        poke(&mut m, SHCSR, shcsr);
        m.cpu.r[3] = 1;
        enter_svc(&mut m);
        let fpccr = ASPEN | LSPEN | LSPACT | USER | THREAD | HFRDY | ready;
        assert_eq!(peek(&mut m, FPCCR), fpccr);
    }
}

/// Section D1.2.100, SPLIMVIOL: where the frame goes below the stack limit,
/// "Only perform the memory accesses if the stack limit has not been
/// violated" (section E2.1.331): the handler's first floating-point
/// instruction clears FPCCR.LSPACT and stores nothing.
#[test]
fn a_lazy_save_below_the_stack_limit_stores_nothing() {
    let mut m = fp_context_machine();
    poke(&mut m, SHCSR, 1 << 18);
    // The limit is above the room for S0, which is at FP_FRAME + 0x20.
    let limit = FP_FRAME + 0x40;
    m.cpu.special_register_write(MSPLIM.into(), limit);
    enter_svc(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.sp()), (USAGE_FAULT, limit));
    assert_eq!((peek(&mut m, CFSR), m.cpu.lr), (STKOF, TO_THREAD_WITH_FP));
    assert_eq!(peek(&mut m, FPCCR) & (SPLIMVIOL | LSPACT), SPLIMVIOL | LSPACT);
    assert_eq!(peek(&mut m, FPCAR), FP_FRAME + 0x20);
    m.step().unwrap();
    assert_eq!(m.cpu.s[0], 0x2222);
    assert_eq!(peek(&mut m, FPCCR) & LSPACT, 0);
    assert_eq!(state_at(&m, FP_FRAME + 0x20), [0; 17]);
}

/// Section D1.2.100, CLRONRET: "the Floating-point context registers (S0 to
/// S15, FPSCR, and VPR) are cleared on exception return" if the handler used
/// them. S16 and up are not.
#[test]
fn clronret_clears_the_handlers_fp_registers() {
    for (fpccr, left) in [(0, 0x2222), (CLRONRET, 0)] {
        let mut m = fp_context_machine();
        poke(&mut m, FPCCR, ASPEN | LSPEN | fpccr);
        // Thread mode has no context of its own, so the return restores none.
        m.cpu.pc += 10;
        assert_eq!(m.step().unwrap(), 12);
        m.cpu.s[16] = 0x3333;
        steps(&mut m, 2);
        assert_eq!((m.cpu.s[0], m.cpu.control()), (0x2222, 4));
        m.cpu.fpscr = 0x9F;
        steps(&mut m, 1);
        assert_eq!((m.cpu.ipsr, m.cpu.control()), (0, 0));
        assert_eq!((m.cpu.s[0], m.cpu.fpscr == 0), (left, fpccr != 0));
        assert_eq!(m.cpu.s[16], 0x3333);
    }
}

/// Section E2.1.127, ExecuteFPCheck(): a new context loads FPSCR from
/// FPDSCR. With FPCCR.ASPEN clear, an instruction starts none.
#[test]
fn a_new_fp_context_takes_fpdscr_only_with_aspen() {
    let vmov = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0"));
    for (fpccr, fpscr, control) in [(ASPEN, 0x07C0_0000, 4), (0, 0x9F, 0)] {
        let m = run(&vmov, |m| {
            fpu_permit(m);
            poke(m, FPCCR, fpccr);
            poke(m, FPDSCR, 0x07C0_0000);
            m.cpu.fpscr = 0x9F;
        });
        assert_eq!((m.cpu.fpscr, m.cpu.control()), (fpscr, control));
    }
}

/// Section E2.1.45, CheckCPEnabled(): an entry, a lazy save or a return that
/// would move the floating-point state while CPACR denies access raises a NOCP
/// UsageFault, and does not move it. It escalates here, as UsageFault is
/// disabled.
#[test]
fn moving_the_fp_state_without_access_raises_nocp() {
    let denied = |m: &mut M33, frame: u32| {
        assert_eq!((m.cpu.ipsr, peek(m, CFSR), m.cpu.sp()), (HARD_FAULT, NOCP, frame));
    };
    let mut entry = fp_context_machine();
    poke(&mut entry, FPCCR, ASPEN);
    entry.cpu.r[3] = 4;
    steps(&mut entry, 3);
    cpacr_set(&mut entry, 0);
    entry.step().unwrap();
    denied(&mut entry, FP_FRAME);
    assert_eq!(state_at(&entry, FP_FRAME + 0x20), [0; 17]);
    // The code that was running was unprivileged, and the handler is not.
    let mut save = fp_context_machine();
    save.cpu.r[3] = 1;
    enter_svc(&mut save);
    cpacr_set(&mut save, 0x0050_0000);
    save.step().unwrap();
    save.step().unwrap();
    // The HardFault interrupts the SVC's handler.
    denied(&mut save, FP_FRAME - 0x20);
    assert_eq!(peek(&mut save, FPCCR) & LSPACT, LSPACT);
    let mut restore = fp_context_machine();
    enter_svc(&mut restore);
    // CBZ, the lazy save and VMOV.
    steps(&mut restore, 3);
    cpacr_set(&mut restore, 0);
    restore.cpu.s[0] = 0x3333;
    restore.step().unwrap();
    denied(&mut restore, FP_FRAME);
    assert_eq!((restore.cpu.s[0], restore.cpu.lr), (0x3333, TO_THREAD_WITH_FP));
}

/// Section E2.1.330, PopStack(): the core "must clear any Floating-point
/// registers that would have been unstacked" with the Security Extension.
/// Without it a return that may not read the floating-point state leaves them.
#[test]
fn without_the_security_extension_a_denied_return_leaves_the_fp_registers() {
    let mut m = fp_context_machine();
    poke(&mut m, FPCCR, ASPEN);
    m.cpu.r[3] = 1;
    enter_svc(&mut m);
    // CBZ and VMOV.
    steps(&mut m, 2);
    // Privileged code alone may read S0 to S15.
    for (addr, value) in [(0xE000_ED9C, 0x2000_2FA1), (0xE000_EDA0, 0x2000_2FE1)] {
        poke(&mut m, addr, value);
    }
    poke(&mut m, 0xE000_ED94, 5);
    m.cpu.s[..16].copy_from_slice(&STATE[..16]);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, peek(&mut m, CFSR)), (HARD_FAULT, 1 << 3));
    assert_eq!(m.cpu.s[..16], STATE[..16]);
}

/// Section E2.1.335, PushStack(): "if HaveSecurityExt() && lspact == '1'"
/// raises LSERR. Without the extension an entry with a lazy save outstanding
/// makes room for another state, and FPCAR moves on.
#[test]
fn without_the_security_extension_an_outstanding_lazy_save_is_no_fault() {
    let mut m = fp_context_machine();
    m.cpu.r[3] = 4;
    steps(&mut m, 3);
    poke(&mut m, FPCCR, ASPEN | LSPEN | LSPACT);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, m.cpu.sp()), (SVCALL, FP_FRAME));
    assert_eq!(peek(&mut m, FPCAR), FP_FRAME + 0x20);
}

/// 100230 0004-00 table B5-1 for the reset values, and sections D1.2.99,
/// D1.2.100 and D1.2.102 for the fields. The bits of FPCCR for the Secure
/// state are RAZ/WI, and reserved bits have no model.
#[test]
fn fpccr_fpcar_and_fpdscr_keep_their_fields() {
    let mut m = fp_context_machine();
    assert_eq!([FPCCR, FPCAR, FPDSCR].map(|r| peek(&mut m, r)), [0xC000_0000, 0, 0]);
    let written = [(FPCCR, 0xFC00_07FF), (FPCAR, 0xFFFF_FFFF), (FPDSCR, 0x07C0_0000)];
    for (addr, value) in written {
        poke(&mut m, addr, value);
    }
    let read = [FPCCR, FPCAR, FPDSCR].map(|r| peek(&mut m, r));
    assert_eq!(read, [0xD000_077B, 0xFFFF_FFF8, 0x07C0_0000]);
    for (addr, what) in [(FPCCR, "FPCCR's reserved bits"), (FPDSCR, "FPDSCR's reserved bits")] {
        let written = m.cpu.scs.write(addr - scs::BASE, Size::Word, 1 << 11, 0, 0);
        assert_eq!(written.err(), Some(ComponentFault::Unmodelled { what }));
    }
}

/// Sections D1.2.99, D1.2.100 and D1.2.102: "Present if the Floating-point
/// Extension, or MVE, or both are implemented. This register is RES0 if
/// neither the Floating-point Extension nor MVE are implemented".
#[test]
fn without_the_fpu_its_registers_read_as_zero() {
    let mut m = Machine::with_v8m_config(Config { fpu: false, ..Config::cortex_m33() });
    for addr in [FPCCR, FPCAR, FPDSCR, MVFR0] {
        assert_eq!(peek(&mut m, addr), 0);
    }
    for addr in [FPCCR, FPCAR, FPDSCR] {
        poke(&mut m, addr, 0xFFFF_FFFF);
        assert_eq!(peek(&mut m, addr), 0);
    }
}
