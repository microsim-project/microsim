//! Unit tests of the calls between the Security states, and of whose the
//! floating-point state is.
//!
//! Section numbers are those of DDI 0553B.z.

use super::exceptions::*;
use super::security::*;
use super::states::sau_region;
use super::*;
use crate::nvic::exception::*;
use crate::thumb2::it::ItState;

const CCR: u32 = 0xE000_ED14;
pub(super) const MPU_CTRL: u32 = 0xE000_ED94;
const MPU_RNR: u32 = 0xE000_ED98;
const MPU_RBAR: u32 = 0xE000_ED9C;
const MPU_RLAR: u32 = 0xE000_EDA0;
const MPU_MAIR0: u32 = 0xE000_EDC0;
pub(super) const NSACR: u32 = 0xE000_ED8C;
const SAU_CTRL: u32 = 0xE000_EDD0;
pub(super) const SFSR: u32 = 0xE000_EDE4;
pub(super) const SFAR: u32 = 0xE000_EDE8;
pub(super) const FPCCR: u32 = 0xE000_EF34;
pub(super) const FPCAR: u32 = 0xE000_EF38;

const INVEP: u32 = 1 << 0;
const LSPERR: u32 = 1 << 5;
pub(super) const SFARVALID: u32 = 1 << 6;
pub(super) const MSTKERR: u32 = 1 << 4;
pub(super) const MUNSTKERR: u32 = 1 << 3;
const INVSTATE: u32 = 1 << 17;
pub(super) const INVPC: u32 = 1 << 18;
pub(super) const NOCP: u32 = 1 << 19;
pub(super) const STKOF: u32 = 1 << 20;

pub(super) const LSPACT: u32 = 1 << 0;
pub(super) const S: u32 = 1 << 2;

pub(super) const FNC_RETURN: u32 = 0xFEFF_FFFF;
pub(super) const SFPA: u32 = 1 << 20;

/// The Secure code of [`calls`], and where a call from it returns to.
pub(super) const SECURE_MAIN: u32 = MAIN - FLASH_BASE;
/// A Non-secure function, and its stack.
pub(super) const FUNCTION: u32 = RAM_BASE + 0x800;
pub(super) const STACK_NS: u32 = RAM_BASE + 0x800;
/// Memory that is Secure, and that Non-secure code may call.
pub(super) const GATEWAY: u32 = RAM_BASE + 0x1000;

const SG: [u16; 2] = [0xE97F, 0xE97F];
pub(super) const NOP: u16 = 0xBF00;

pub(super) fn word_put(m: &mut M33, addr: u32, value: u32) {
    let Answer::Now(()) = m.mem.write(addr, Size::Word, value, &all, 0).unwrap();
}

pub(super) fn code_put(m: &mut M33, addr: u32, code: &[u16]) {
    for (addr, &halfword) in (addr..).step_by(2).zip(code) {
        let Answer::Now(()) = m.mem.write(addr, Size::Half, halfword.into(), &all, 0).unwrap();
    }
}

/// A machine that runs `main` in Secure state, with r0 at `function`, which is
/// Non-secure code, and r1 at a gateway of an SG and a NOP.
///
/// The first 0x1000 bytes of the RAM are Non-secure, and the 0x100 after them
/// may be called. The flash is Non-secure at [`FLASH_BASE`] and Secure at 0.
pub(super) fn calls_and(main: &[u16], function: &[u16], own: &[(u32, &[u16])]) -> M33 {
    let mut m = machine_in(SECURE, main, own);
    sau_region(&mut m, 0, FLASH_BASE, FLASH_BASE + 0x7FFF, 1);
    sau_region(&mut m, 1, RAM_BASE, RAM_BASE + 0xFFF, 1);
    sau_region(&mut m, 2, GATEWAY, GATEWAY + 0xFF, 3);
    poke(&mut m, SAU_CTRL, 1).unwrap();
    code_put(&mut m, FUNCTION, function);
    code_put(&mut m, GATEWAY, &[SG[0], SG[1], NOP]);
    m.cpu.config.stop_on_hard_fault = true;
    m.cpu.pc = SECURE_MAIN;
    (m.cpu.r[0], m.cpu.r[1]) = (FUNCTION, GATEWAY | 1);
    m.cpu.security_state_change();
    m.cpu.msp = STACK_NS;
    m.cpu.security_state_change();
    m
}

pub(super) fn calls(main: &[u16], function: &[u16]) -> M33 {
    calls_and(main, function, &[])
}

/// As [`calls`], at the start of the function in Non-secure state.
pub(super) fn called(function: &[u16]) -> M33 {
    let mut m = calls(&blxns(), function);
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure()), (FUNCTION, false));
    m
}

pub(super) fn blxns() -> Vec<u16> {
    code(thumb_asm!(cpu = "cortex-m33", "blxns r0\n nop"))
}

fn bx_r1() -> Vec<u16> {
    code(thumb_asm!(cpu = "cortex-m33", "bx r1"))
}

pub(super) fn vmov_s0() -> Vec<u16> {
    code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov.f32 s0, #1.0"))
}

/// The registers `addrs` of the Secure state, whichever `m` is in.
pub(super) fn of_secure<const N: usize>(m: &mut M33, addrs: [u32; N]) -> [u32; N] {
    let secure = m.cpu.is_secure();
    if !secure {
        m.cpu.security_state_change();
    }
    let values = addrs.map(|addr| peek(m, addr));
    if !secure {
        m.cpu.security_state_change();
    }
    values
}

/// Have the MPU of the state that `m` is in permit reads of the 32 bytes at
/// `addr`, or nothing if `read` is clear, and everything elsewhere.
pub(super) fn mpu_deny(m: &mut M33, addr: u32, read: bool) {
    poke(m, MPU_MAIR0, 0x44).unwrap();
    // Read-only for all, or an address that no privileged code may execute.
    poke(m, MPU_RBAR, addr & !0x1F | if read { 0b110 } else { 0b001 }).unwrap();
    poke(m, MPU_RLAR, addr & !0x1F | 1).unwrap();
    poke(m, MPU_CTRL, 5).unwrap();
}

/// After [`mpu_deny`], have region `region` permit all accesses to the bytes
/// from `first` to `last`, and fetches if `fetch`.
pub(super) fn mpu_permit(m: &mut M33, region: u32, first: u32, last: u32, fetch: bool) {
    poke(m, MPU_RNR, region).unwrap();
    poke(m, MPU_RBAR, first | 0b010 | u32::from(!fetch)).unwrap();
    poke(m, MPU_RLAR, last & !0x1F | 1).unwrap();
}

// ---- Secure code calls Non-secure code ----

/// Section C2.4.27: BLXNS stacks the return address, and IPSR and CONTROL.SFPA
/// as xPSR has them. LR gets FNC_RETURN and SFPA is cleared. Section E2.1.183,
/// FunctionReturn(), undoes it.
#[test]
fn a_non_secure_function_is_called_and_returns() {
    for (sfpa, xpsr) in [(false, 0), (true, SFPA)] {
        let mut m = calls(&blxns(), &bx_lr());
        m.cpu.sfpa = sfpa;
        m.cpu.lr = 0x1234;
        m.step().unwrap();
        assert_eq!((m.cpu.pc, m.cpu.is_secure()), (FUNCTION, false));
        assert_eq!((m.cpu.lr, m.cpu.sp(), m.cpu.sfpa), (FNC_RETURN, STACK_NS, false));
        let word = |addr| m.mem.peek(addr, Size::Word).unwrap();
        assert_eq!([word(STACK_TOP - 8), word(STACK_TOP - 4)], [SECURE_MAIN + 3, xpsr]);
        m.step().unwrap();
        assert_eq!((m.cpu.pc, m.cpu.is_secure()), (SECURE_MAIN + 2, true));
        assert_eq!((m.cpu.sp(), m.cpu.sfpa, m.cpu.ipsr), (STACK_TOP, sfpa, 0));
        m.step().unwrap();
        assert_eq!(m.cpu.pc, SECURE_MAIN + 4);
    }
}

/// The two words that a call stores and its return loads take cycles, as those
/// of PUSH and POP do. The number is provisional.
#[test]
fn a_call_and_its_return_take_the_cycles_of_their_words() {
    let mut m = calls(&blxns(), &bx_lr());
    let start = m.cycles();
    m.step().unwrap();
    let called = m.cycles();
    m.step().unwrap();
    let words = cpu::cycles::MULTIPLE + 2;
    let cycles = u64::from(cpu::cycles::PLAIN + cpu::cycles::REFILL + words);
    assert_eq!((called - start, m.cycles() - called), (cycles, cycles));
}

/// Section C2.4.27: "To prevent revealing which Secure handler is calling
/// Non-secure code, IPSR is set to an invalid but nonzero value".
#[test]
fn a_secure_handler_that_calls_is_not_revealed() {
    let mut m = calls_and(&svc(), &bx_lr(), &[(SVCALL, &blxns())]);
    poke(&mut m, VTOR, 0).unwrap();
    m.step().unwrap();
    // The vector is that of the alias, which is Non-secure.
    m.cpu.pc -= FLASH_BASE;
    let sp = m.cpu.sp();
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure(), m.cpu.ipsr), (FUNCTION, false, 1));
    assert_eq!(m.mem.peek(sp - 4, Size::Word), Some(SVCALL));
    // Handler mode uses the main stack, whatever CONTROL.SPSEL is.
    m.cpu.other.spsel = true;
    m.step().unwrap();
    assert_eq!((m.cpu.is_secure(), m.cpu.ipsr, m.cpu.sp()), (true, SVCALL, sp));
}

/// Section C2.4.29: BXNS goes to Non-secure state and leaves nothing for a
/// return. LR and the Secure stack stay as they are.
#[test]
fn bxns_goes_to_non_secure_code() {
    let mut m = calls(&code(thumb_asm!(cpu = "cortex-m33", "bxns r0")), &[]);
    (m.cpu.lr, m.cpu.sfpa) = (0x1234, true);
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure(), m.cpu.thumb), (FUNCTION, false, true));
    assert_eq!((m.cpu.lr, m.cpu.sfpa, m.cpu.other.msp), (0x1234, false, STACK_TOP));
}

/// Section C2.4.27, with the process stack: Thread mode's is the one that
/// CONTROL.SPSEL of the Secure state selects, for the call and for the return.
#[test]
fn a_call_uses_the_stack_of_the_secure_state() {
    let mut m = calls(&blxns(), &bx_lr());
    (m.cpu.psp, m.cpu.spsel) = (RAM_BASE + 0x2000, true);
    m.step().unwrap();
    assert_eq!((m.cpu.other.psp, m.cpu.other.msp), (RAM_BASE + 0x1FF8, STACK_TOP));
    assert_eq!(m.cpu.sp(), STACK_NS);
    m.step().unwrap();
    assert_eq!((m.cpu.psp, m.cpu.msp), (RAM_BASE + 0x2000, STACK_TOP));
}

/// Sections C2.4.27 and E2.1.183: "if !IsAligned(framePtr, 8) then
/// UNPREDICTABLE".
#[test]
fn a_call_and_its_return_need_an_aligned_stack() {
    let mut m = calls(&blxns(), &bx_lr());
    m.cpu.msp = STACK_TOP - 4;
    assert!(matches!(m.step(), Err(ComponentFault::Unpredictable { pc: SECURE_MAIN, .. })));
    let mut m = called(&bx_lr());
    m.cpu.other.msp -= 4;
    assert!(matches!(m.step(), Err(ComponentFault::Unpredictable { pc: FUNCTION, .. })));
}

/// Section E2.1.432, ViolatesSPLim(): a call whose frame goes below the limit
/// of the Secure stack raises an STKOF UsageFault and stores nothing.
#[test]
fn a_call_below_the_stack_limit_overflows_the_stack() {
    for (limit, overflows) in [(STACK_TOP - 8, false), (STACK_TOP, true)] {
        let mut m = calls(&blxns(), &[]);
        m.cpu.msplim = limit;
        assert_eq!(m.step().is_err(), overflows);
        assert_eq!(of_secure(&mut m, [CFSR]), [if overflows { STKOF } else { 0 }]);
        let stored = m.mem.peek(STACK_TOP - 8, Size::Word).unwrap() != 0;
        assert_eq!((stored, m.cpu.is_secure()), (!overflows, overflows));
    }
}

/// Section E2.1.419, ValidateAddress(): the MPU of the Secure state decides on
/// the frame of a call and of its return, whichever state the core is in.
#[test]
fn the_secure_mpu_decides_on_the_frame_of_a_call() {
    let mut m = calls(&blxns(), &[]);
    mpu_deny(&mut m, STACK_TOP - 8, true);
    let fault = m.step().unwrap_err();
    assert!(matches!(fault, ComponentFault::HardFault { pc: SECURE_MAIN, .. }), "{fault}");
    assert_eq!(peek(&mut m, CFSR), MSTKERR);
    assert_eq!((m.cpu.sp(), m.cpu.lr), (STACK_TOP, 0xFFFF_FFFF));

    // Secure Thread mode is unprivileged, and may not read its stack any more.
    let mut m = called(&bx_lr());
    m.cpu.security_state_change();
    mpu_deny(&mut m, STACK_TOP - 8, false);
    m.cpu.npriv = true;
    m.cpu.security_state_change();
    let fault = m.step().unwrap_err();
    assert!(matches!(fault, ComponentFault::HardFault { pc: FUNCTION, .. }), "{fault}");
    assert_eq!((of_secure(&mut m, [CFSR]), peek(&mut m, CFSR)), ([MUNSTKERR], 0));
    assert!(!m.cpu.is_secure());
}

/// Section E2.1.263, IsReturn(): POP to PC returns too, and bit 0 of FNC_RETURN
/// does not matter.
#[test]
fn a_pop_to_pc_returns_from_a_function() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "push {lr}\n pop {pc}"));
    for lr in [FNC_RETURN, FNC_RETURN & !1] {
        let mut m = called(&main);
        m.cpu.lr = lr;
        m.step().unwrap();
        m.step().unwrap();
        assert_eq!((m.cpu.pc, m.cpu.is_secure()), (SECURE_MAIN + 2, true));
        assert_eq!(m.cpu.other.msp, STACK_NS);
    }
}

/// Section E2.1.183: a return in Secure state takes its frame from the same
/// stack, and stays there.
#[test]
fn a_function_return_from_secure_state_stays_there() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "push {r2, r3}\n bx lr"));
    let mut m = calls(&main, &[]);
    (m.cpu.r[2], m.cpu.r[3], m.cpu.lr) = (SECURE_MAIN | 1, SFPA, FNC_RETURN);
    m.step().unwrap();
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure(), m.cpu.sfpa), (SECURE_MAIN, true, true));
    assert_eq!(m.cpu.sp(), STACK_TOP);
}

/// Section E2.1.183: the stacked IPSR is 0 for a function that Thread mode
/// called, and any other for one with IPSR at 1. Else the return raises an
/// INVPC UsageFault in the Secure state, and leaves the frame.
#[test]
fn a_function_return_checks_the_stacked_ipsr() {
    for (ipsr, stacked, returns) in
        [(0, 0, true), (1, SVCALL, true), (1, 1, true), (0, SVCALL, false), (1, 0, false)]
    {
        let mut m = called(&bx_lr());
        m.cpu.ipsr = ipsr;
        word_put(&mut m, STACK_TOP - 4, stacked);
        let result = m.step();
        assert_eq!(result.is_ok(), returns, "{ipsr} {stacked}");
        assert_eq!(of_secure(&mut m, [CFSR]), [if returns { 0 } else { INVPC }]);
        assert_eq!(
            (m.cpu.is_secure(), m.cpu.ipsr),
            (returns, if returns { stacked } else { ipsr })
        );
    }
    // Exceptions 8 to 10 are reserved.
    let mut m = called(&bx_lr());
    m.cpu.ipsr = 1;
    word_put(&mut m, STACK_TOP - 4, 8);
    assert!(matches!(m.step(), Err(ComponentFault::Unpredictable { pc: FUNCTION, .. })));
}

/// Section E2.1.183: "EPSR.T = newPC\[0\]", so that the next instruction raises
/// an INVSTATE UsageFault if that is clear.
#[test]
fn a_function_return_loads_the_thumb_bit() {
    let mut m = called(&bx_lr());
    word_put(&mut m, STACK_TOP - 8, SECURE_MAIN + 2);
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure()), (SECURE_MAIN + 2, true));
    m.step().unwrap_err();
    assert_eq!(peek(&mut m, CFSR), INVSTATE);
}

/// Section E2.1.183: ITSTATE is "cleared to prevent Non-secure code interfering
/// with Secure execution". A call that ends an IT block leaves none either.
#[test]
fn a_call_and_its_return_leave_no_it_block() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "it eq\n blxnseq r0\n nop"));
    let mut m = calls(&main, &code(thumb_asm!(cpu = "cortex-m33", "it eq\n bxeq lr")));
    m.cpu.apsr = 1 << 30;
    for (pc, secure, active) in [
        (SECURE_MAIN + 2, true, true),
        (FUNCTION, false, false),
        (FUNCTION + 2, false, true),
        (SECURE_MAIN + 4, true, false),
    ] {
        m.step().unwrap();
        assert_eq!((m.cpu.pc, m.cpu.is_secure()), (pc, secure));
        assert_eq!(m.cpu.itstate != ItState::default(), active, "{pc:#x}");
    }
}

/// Section E2.1.33, BranchCall(): BLX to an EXC_RETURN value or to FNC_RETURN
/// does not return, but branches to that address, which is Execute Never.
#[test]
fn blx_never_returns() {
    let blx = code(thumb_asm!(cpu = "cortex-m33", "blx r2"));
    for target in [0xFFFF_FFF9, FNC_RETURN] {
        let mut m = machine_in(SECURE, &svc(), &[(SVCALL, &blx)]);
        m.cpu.r[2] = target;
        m.step().unwrap();
        m.step().unwrap();
        assert_eq!((m.cpu.pc, m.cpu.ipsr, m.cpu.lr), (target & !1, SVCALL, OWN_HANDLERS + 3));
    }
}

/// A return that faults is one that the handler can return to, in the IT block
/// that it was in.
#[test]
fn a_function_return_that_faults_keeps_its_it_block() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "it eq\n bxeq lr"));
    let mut m = machine_in(SECURE, &main, &[]);
    poke(&mut m, SHCSR, USGFAULTENA).unwrap();
    (m.cpu.lr, m.cpu.apsr) = (FNC_RETURN, 1 << 30);
    m.cpu.msp = STACK_TOP - 8;
    word_put(&mut m, STACK_TOP - 4, SVCALL);
    m.step().unwrap();
    let itstate = m.cpu.itstate.0;
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, stacked(&m, 6)), (USAGE_FAULT, MAIN + 2));
    let xpsr = stacked(&m, 7);
    assert_eq!((xpsr >> 25 & 3 | xpsr >> 8 & 0xFC) as u8, itstate);
}

/// Section E2.1.33: BXNS to FNC_RETURN returns, and does not go to Non-secure
/// state although bit 0 may be clear.
#[test]
fn bxns_can_return_from_a_function() {
    let mut m = calls(&code(thumb_asm!(cpu = "cortex-m33", "bxns r0")), &[]);
    m.cpu.r[0] = FNC_RETURN & !1;
    m.cpu.msp = STACK_TOP - 8;
    word_put(&mut m, STACK_TOP - 8, SECURE_MAIN | 1);
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure(), m.cpu.sp()), (SECURE_MAIN, true, STACK_TOP));
}

/// Section D1.2.42: CONTROL.SFPA is RES0 without the FPU.
#[test]
fn a_function_return_leaves_sfpa_clear_without_the_fpu() {
    for fpu in [true, false] {
        let mut m = called(&bx_lr());
        m.cpu.config.fpu = fpu;
        word_put(&mut m, STACK_TOP - 4, SFPA);
        m.step().unwrap();
        assert_eq!(m.cpu.sfpa, fpu);
    }
}

// ---- Non-secure code calls Secure code ----

/// Section C2.4.180: SG in Secure memory goes from Non-secure to Secure state,
/// and clears bit 0 of LR, for BXNS to return by, and CONTROL.SFPA.
#[test]
fn a_secure_function_is_called_and_returns() {
    let mut m = called(&code(thumb_asm!(cpu = "cortex-m33", "blx r1")));
    code_put(&mut m, GATEWAY + 4, &code(thumb_asm!(cpu = "cortex-m33", "bxns lr")));
    m.cpu.sfpa = true;
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure(), m.cpu.lr), (GATEWAY, false, FUNCTION + 3));
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure(), m.cpu.lr), (GATEWAY + 4, true, FUNCTION + 2));
    assert_eq!((m.cpu.sfpa, m.cpu.sp()), (false, STACK_TOP - 8));
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure(), m.cpu.sp()), (FUNCTION + 2, false, STACK_NS));
}

/// Section C2.4.180: SG "is unconditional", and clears ITSTATE.
#[test]
fn sg_ignores_an_it_block_and_ends_it() {
    let mut m = called(&bx_r1());
    m.step().unwrap();
    // Of an IT block with EQ, while Z is clear.
    m.cpu.itstate = ItState(0x04);
    m.cpu.apsr = 0;
    m.step().unwrap();
    assert_eq!((m.cpu.pc, m.cpu.is_secure()), (GATEWAY + 4, true));
    assert_eq!(m.cpu.itstate, ItState::default());
}

/// Section E2.1.137, FetchInstr(): Non-secure code that enters Secure memory
/// raises an INVEP SecureFault if it finds no SG there, if only half of the
/// instruction is there, or with EPSR.T clear.
#[test]
fn secure_memory_is_entered_at_sg_alone() {
    let udf = 0xDE00;
    let last = GATEWAY + 0xFE;
    for (at, code, target, why) in [
        (GATEWAY, [NOP, NOP], GATEWAY | 1, "a branch from Non-secure code to one that is not SG"),
        (GATEWAY, [SG[0], udf], GATEWAY | 1, "a branch from Non-secure code to one that is not SG"),
        (GATEWAY, SG, GATEWAY, "execution without the Thumb bit"),
        (GATEWAY - 2, SG, GATEWAY - 1, "a fetch of an instruction half in Secure memory"),
        (last, SG, last | 1, "a fetch of an instruction half in Secure memory"),
    ] {
        let mut m = called(&bx_r1());
        // Beyond the memory that may be called is Non-secure memory.
        m.cpu.security_state_change();
        sau_region(&mut m, 3, GATEWAY + 0x100, GATEWAY + 0x1FF, 1);
        m.cpu.security_state_change();
        code_put(&mut m, at, &code);
        m.cpu.r[1] = target;
        m.step().unwrap();
        let pc = target & !1;
        assert_eq!(m.step(), Err(ComponentFault::HardFault { pc, why }));
        assert_eq!((of_secure(&mut m, [SFSR]), m.cpu.is_secure()), ([INVEP], false));
    }
}

/// With EPSR.T clear, code within the Non-secure memory raises an INVSTATE
/// UsageFault instead.
#[test]
fn non_secure_code_without_the_thumb_bit_raises_invstate() {
    let mut m = called(&bx_r1());
    m.cpu.r[1] = FUNCTION;
    m.step().unwrap();
    m.step().unwrap_err();
    assert_eq!((peek(&mut m, CFSR), of_secure(&mut m, [CFSR, SFSR])), (INVSTATE, [0, 0]));
}

/// Section E2.1.137: "It is CONSTRAINED UNPREDICTABLE whether otherwise valid
/// sequential instruction fetches that cross from Non-secure to Secure memory
/// generate a INVEP SecureFault, or transition normally."
#[test]
fn running_on_into_secure_memory_is_unpredictable() {
    for before in [&[NOP][..], &[0xF3AF, 0x8000]] {
        let mut m = called(&bx_r1());
        let at = GATEWAY - 2 * before.len() as u32;
        code_put(&mut m, at, before);
        m.cpu.r[1] = at | 1;
        m.step().unwrap();
        m.step().unwrap();
        assert!(matches!(m.step(), Err(ComponentFault::Unpredictable { pc: GATEWAY, .. })));
    }
}

/// Section E2.1.419, ValidateAddress(): what the memory of a fetch belongs to
/// tells whose MPU decides on it. That is the Secure state's for an SG, whose
/// MemManage the fault is.
#[test]
fn the_secure_mpu_decides_on_the_fetch_of_sg() {
    for (secure, own, others) in [(true, 0, [IACCVIOL]), (false, 0, [0])] {
        let mut m = called(&bx_r1());
        m.step().unwrap();
        if secure {
            m.cpu.security_state_change();
        }
        mpu_deny(&mut m, GATEWAY, false);
        if secure {
            m.cpu.security_state_change();
        }
        assert_eq!(m.step().is_err(), secure);
        if !secure {
            m.cpu.security_state_change();
        }
        assert_eq!((peek(&mut m, CFSR), of_secure(&mut m, [CFSR])), (own, others));
    }
}

/// Section B8.1: without an MPU the Secure state executes nothing from the
/// regions of devices either.
#[test]
fn sg_in_device_memory_is_not_executed() {
    let mut m = called(&bx_r1());
    m.cpu.security_state_change();
    sau_region(&mut m, 3, 0x4000_0000, 0x4000_00FF, 3);
    m.cpu.security_state_change();
    m.cpu.r[1] = 0x4000_0001;
    m.step().unwrap();
    m.step().unwrap_err();
    assert_eq!((peek(&mut m, CFSR), of_secure(&mut m, [CFSR])), (0, [IACCVIOL]));
}

// ---- the floating-point state ----

/// Permit the FPU to both states.
pub(super) fn fpu_give(m: &mut M33) {
    poke(m, CPACR, 0xF << 20).unwrap();
    poke_ns(m, CPACR, 0xF << 20);
    poke(m, NSACR, 0xC00).unwrap();
}

/// Section E2.1.242, IsCPEnabled(): with NSACR.CP10 clear, an instruction of
/// the FPU in Non-secure state raises a NOCP UsageFault for the Secure state.
/// With CPACR_NS.CP10 clear it is one of the Non-secure state.
#[test]
fn nsacr_keeps_the_fpu_from_the_non_secure_state() {
    for (nsacr, cpacr, own, of_the_secure) in
        [(0xC00, 0xF << 20, 0, 0), (0, 0xF << 20, 0, NOCP), (0xC00, 0, NOCP, 0), (0, 0, NOCP, 0)]
    {
        let mut m = calls(&blxns(), &vmov_s0());
        poke_ns(&mut m, CPACR, cpacr);
        poke(&mut m, NSACR, nsacr).unwrap();
        m.step().unwrap();
        assert_eq!(m.step().is_err(), own | of_the_secure != 0);
        let found = (peek(&mut m, CFSR), of_secure(&mut m, [CFSR]));
        assert_eq!(found, (own, [of_the_secure]), "{nsacr:#x} {cpacr:#x}");
    }
}

/// Section C2.4.126: MSR writes CONTROL.FPCA if "IsSecure() || NSACR.CP10 ==
/// '1'".
#[test]
fn control_fpca_is_written_as_nsacr_permits() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr control, r4"));
    for (nsacr, fpca) in [(0, false), (0xC00, true)] {
        let mut m = calls(&blxns(), &main);
        poke(&mut m, NSACR, nsacr).unwrap();
        m.cpu.r[4] = 4;
        m.step().unwrap();
        m.step().unwrap();
        assert_eq!(m.cpu.fpca, fpca);
    }
}

/// Section E2.1.127, ExecuteFPCheck(): FPCCR.S tells whose the floating-point
/// state is, and in Secure state an instruction with CONTROL.SFPA clear begins
/// a context.
#[test]
fn the_first_instruction_of_the_fpu_takes_its_state() {
    let mut m = calls(&[vmov_s0(), blxns()].concat(), &vmov_s0());
    fpu_give(&mut m);
    m.cpu.fpca = true;
    m.cpu.fpscr = 0xF000_0000;
    m.step().unwrap();
    assert_eq!((m.cpu.sfpa, m.cpu.fpscr, peek(&mut m, FPCCR) & S), (true, 0, S));
    m.cpu.fpscr = 0xF000_0000;
    m.step().unwrap();
    m.step().unwrap();
    // The context goes on, as FPCA is set.
    assert_eq!((m.cpu.sfpa, m.cpu.fpca, m.cpu.fpscr), (false, true, 0xF000_0000));
    assert_eq!(of_secure(&mut m, [FPCCR]).map(|fpccr| fpccr & S), [0]);
}

/// Leave the floating-point state of `m`, S0 at 7, to a lazy save at `addr`.
/// It belongs to the Secure state or to the Non-secure one, and `m` is in
/// Secure state.
pub(super) fn lazy_save(m: &mut M33, addr: u32, secure: bool) {
    // LSPEN and ASPEN, S, and as HFRDY says a HardFault could be taken.
    const SHARED: u32 = 3 << 30 | 1 << 4;
    (m.cpu.s[0], m.cpu.s[15], m.cpu.s[16], m.cpu.fpscr) = (7, 15, 16, 1 << 31);
    // The context goes on, as its FPSCR is not loaded.
    (m.cpu.fpca, m.cpu.sfpa) = (true, true);
    if secure {
        poke(m, FPCCR, SHARED | S | LSPACT).unwrap();
        poke(m, FPCAR, addr).unwrap();
    } else {
        poke(m, FPCCR, SHARED).unwrap();
        poke_ns(m, FPCCR, SHARED | LSPACT);
        poke_ns(m, FPCAR, addr);
    }
}

/// Section E2.1.331, PreserveFPState(): the state of the other's code is saved
/// where FPCAR of that state says. No Non-secure code sees what the registers
/// of Secure code had.
#[test]
fn a_lazy_save_is_that_of_the_state_the_registers_belong_to() {
    let vmov = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov r2, s0"));
    for (owner, user) in [(true, true), (true, false), (false, true), (false, false)] {
        let addr = if owner { RAM_BASE + 0x2000 } else { RAM_BASE + 0x100 };
        let mut m = if user { calls(&vmov, &[]) } else { calls(&blxns(), &vmov) };
        fpu_give(&mut m);
        lazy_save(&mut m, addr, owner);
        for _ in 0..if user { 2 } else { 3 } {
            m.step().unwrap();
        }
        assert_eq!(m.mem.peek(addr, Size::Word), Some(7));
        assert_eq!(m.cpu.r[2], if owner { 0 } else { 7 }, "{owner} {user}");
        assert_eq!(m.mem.peek(addr + 0x3C, Size::Word), Some(15));
        assert_eq!(m.cpu.s[15..17], [if owner { 0 } else { 15 }, 16]);
        assert_eq!(m.cpu.fpscr, if owner { 0 } else { 1 << 31 });
        let [fpccr] = of_secure(&mut m, [FPCCR]);
        assert_eq!((fpccr & S != 0, fpccr & LSPACT), (user, 0));
        if user {
            assert_eq!(peek_ns(&mut m, FPCCR) & LSPACT, 0);
        }
    }
}

/// Section D1.2.232, SFSR.LSPERR: a lazy save of the state of Non-secure code
/// to Secure memory raises a SecureFault, with the address in SFAR.
#[test]
fn a_lazy_save_to_secure_memory_raises_lsperr() {
    let addr = RAM_BASE + 0x2000;
    let mut m = calls(&vmov_s0(), &[]);
    fpu_give(&mut m);
    lazy_save(&mut m, addr, false);
    let fault = m.step().unwrap_err();
    assert!(matches!(fault, ComponentFault::HardFault { pc: SECURE_MAIN, .. }), "{fault}");
    assert_eq!((peek(&mut m, SFSR), peek(&mut m, SFAR)), (LSPERR | SFARVALID, addr));
    assert_eq!(m.mem.peek(addr, Size::Word), Some(0));
}

/// Section E2.1.401: whether the SecureFault of a lazy save is taken, or
/// escalates, goes by FPCCR.SFRDY.
#[test]
fn lsperr_escalates_by_sfrdy() {
    for (ready, taken) in [(1 << 7, SECURE_FAULT), (1 << 5, HARD_FAULT)] {
        let mut m = calls(&vmov_s0(), &[]);
        m.cpu.config.stop_on_hard_fault = false;
        fpu_give(&mut m);
        poke(&mut m, VTOR, 0).unwrap();
        poke(&mut m, SHCSR, 1 << 19).unwrap();
        lazy_save(&mut m, RAM_BASE + 0x2000, false);
        let fpccr = peek(&mut m, FPCCR);
        poke(&mut m, FPCCR, fpccr | ready).unwrap();
        poke_ns(&mut m, FPCCR, 3 << 30 | LSPACT | ready);
        m.cpu.fpca = false;
        m.step().unwrap();
        assert_eq!(m.cpu.ipsr, taken);
    }
}

/// Section B3.19: CCR and the stack limit apply to a call's stack as to any
/// other, so that a frame at the limit is stored.
#[test]
fn a_call_ignores_the_limit_of_the_non_secure_stack() {
    let mut m = calls(&blxns(), &[]);
    poke_ns(&mut m, CCR, 0x201);
    m.cpu.other.msplim = STACK_TOP;
    m.step().unwrap();
    assert_eq!(m.cpu.other.msp, STACK_TOP - 8);
}
