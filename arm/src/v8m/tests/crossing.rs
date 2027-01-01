//! Unit tests of exceptions that go from one Security state to the other, and
//! of the floating-point state that Secure code leaves behind.
//!
//! Section numbers are those of DDI 0553B.z.

use super::calls::*;
use super::exceptions::*;
use super::security::*;
use super::*;
use crate::nvic::exception::*;

const NVIC_ISER0: u32 = 0xE000_E100;
const NVIC_ITNS0: u32 = 0xE000_E380;
const NVIC_IPR0: u32 = 0xE000_E400;
const AIRCR: u32 = 0xE000_ED0C;
const SHPR1: u32 = 0xE000_ED18;
const SHPR2: u32 = 0xE000_ED1C;

const INVIS: u32 = 1 << 1;
const INVER: u32 = 1 << 2;
const LSERR: u32 = 1 << 7;
const VECTTBL: u32 = 1 << 1;
const SECUREFAULTENA: u32 = 1 << 19;
const BFHFNMINS: u32 = 1 << 13;
const KEY: u32 = 0x05FA_0000;

const ASPEN: u32 = 1 << 31;
const LSPEN: u32 = 1 << 30;
const CLRONRET: u32 = 1 << 28;
const TS: u32 = 1 << 26;

/// EXC_RETURN values, all to Thread mode on the main stack with a standard
/// frame, by the states of the code and of the handler (section D1.2.96). In
/// the last, a Secure handler followed a Non-secure one, and r4 to r11 are on
/// the stack.
const FROM_SECURE_TO_NON_SECURE: u32 = 0xFFFF_FFF8;
const FROM_NON_SECURE_TO_SECURE: u32 = 0xFFFF_FFB9;
const FROM_NON_SECURE: u32 = 0xFFFF_FFB8;
const FROM_SECURE_WITH_CALLEE: u32 = 0xFFFF_FFD9;
const STANDARD_FRAME: u32 = 1 << 4;
const SPSEL: u32 = 1 << 2;

/// The vectors of the Secure state, in Secure memory.
const SECURE_VECTORS: u32 = RAM_BASE + 0x2000;

/// Interrupts, one of the Secure state and one of the Non-secure one.
const SECURE_IRQ: u32 = IRQ0;
const NON_SECURE_IRQ: u32 = IRQ0 + 1;

/// The integrity signature with a standard frame.
const SIGNATURE: u32 = 0xFEFA_125B;

/// What the registers have before an exception.
const R: [u32; 13] = [0x100, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];

/// The handler of the Secure state for `number`, a loop.
fn secure_handler(number: u32) -> u32 {
    handler(number) - FLASH_BASE
}

/// As [`calls_and`], with a vector table in each state, that of the Non-secure
/// one at [`FLASH_BASE`], both interrupts enabled, and [`R`] in the registers.
fn crossing(main: &[u16], own: &[(u32, &[u16])]) -> M33 {
    let mut m = calls_and(main, &[NOP; 8], own);
    m.cpu.config.stop_on_hard_fault = false;
    for number in 2..48 {
        word_put(&mut m, SECURE_VECTORS + 4 * number, secure_handler(number) | 1);
    }
    poke(&mut m, VTOR, SECURE_VECTORS).unwrap();
    poke_ns(&mut m, VTOR, FLASH_BASE);
    poke(&mut m, NVIC_ITNS0, 1 << (NON_SECURE_IRQ - IRQ0)).unwrap();
    poke(&mut m, NVIC_ISER0, 3).unwrap();
    m.cpu.r = R;
    m
}

/// [`crossing`] with NOPs to run, in Secure state or in Non-secure state.
fn idle(secure: bool) -> M33 {
    let mut m = crossing(&[NOP; 8], &[]);
    if !secure {
        m.cpu.security_state_change();
        m.cpu.pc = FUNCTION;
    }
    m
}

fn pend(m: &mut M33, number: u32) {
    m.cpu.scs.nvic.set_pending(number);
}

/// The handler returns, with what LR has.
fn give_return(m: &mut M33) {
    let at = m.cpu.pc;
    // In RAM of the state that the core is in.
    let bx = if m.cpu.is_secure() { RAM_BASE + 0x2800 } else { RAM_BASE + 0xF00 };
    code_put(m, bx, &bx_lr());
    m.cpu.pc = bx;
    assert_ne!(at, bx);
}

fn word(m: &M33, addr: u32) -> u32 {
    // The end of the RAM is that of the stack.
    m.mem.peek(addr, Size::Word).unwrap_or(0)
}

/// Where the core is: the state, IPSR and PC.
fn place(m: &M33) -> (bool, u32, u32) {
    (m.cpu.is_secure(), m.cpu.ipsr, m.cpu.pc)
}

// ---- entry ----

/// Sections E2.1.334, PushCalleeStack(), and E2.1.122, ExceptionTaken(): a
/// Non-secure handler that interrupts Secure code sees none of its registers.
/// r4 to r11 are stacked below the other registers, under a signature, and all
/// are cleared. The return takes them back.
///
/// The frame's words take a cycle each, which is provisional.
#[test]
fn a_non_secure_interrupt_of_secure_code_hides_its_registers() {
    let mut m = idle(true);
    m.cpu.apsr = 0xF000_0000;
    pend(&mut m, NON_SECURE_IRQ);
    assert_eq!(m.step().unwrap(), cpu::cycles::ENTRY + 9);
    assert_eq!(place(&m), (false, NON_SECURE_IRQ, handler(NON_SECURE_IRQ)));
    assert_eq!((m.cpu.lr, m.cpu.sp()), (FROM_SECURE_TO_NON_SECURE, STACK_NS));
    assert_eq!((m.cpu.r, m.cpu.apsr), ([0; 13], 0));
    let frame = STACK_TOP - 0x48;
    assert_eq!((m.cpu.other.msp, word(&m, frame)), (frame, SIGNATURE));
    for n in 0..8 {
        assert_eq!(word(&m, frame + 8 + 4 * n), R[4 + n as usize]);
    }
    assert_eq!((word(&m, frame + 0x28), word(&m, frame + 0x40)), (R[0], SECURE_MAIN));
    give_return(&mut m);
    assert_eq!(m.step().unwrap(), cpu::cycles::RETURN + 9);
    assert_eq!(place(&m), (true, 0, SECURE_MAIN));
    assert_eq!((m.cpu.r, m.cpu.apsr, m.cpu.sp()), (R, 0xF000_0000, STACK_TOP));
}

/// Section E2.1.122: a Secure handler that interrupts Non-secure code has the
/// standard frame, on the stack of that code. The registers are UNKNOWN, or as
/// they were, and stay so here.
#[test]
fn a_secure_interrupt_of_non_secure_code_uses_the_standard_frame() {
    let mut m = idle(false);
    pend(&mut m, SECURE_IRQ);
    assert_eq!(m.step().unwrap(), cpu::cycles::ENTRY);
    assert_eq!(place(&m), (true, SECURE_IRQ, secure_handler(SECURE_IRQ)));
    assert_eq!((m.cpu.lr, m.cpu.sp(), m.cpu.r), (FROM_NON_SECURE_TO_SECURE, STACK_TOP, R));
    assert_eq!((m.cpu.other.msp, word(&m, STACK_NS - 8)), (STACK_NS - 0x20, FUNCTION));
    give_return(&mut m);
    m.cpu.r[4] = 0x44;
    assert_eq!(m.step().unwrap(), cpu::cycles::RETURN);
    assert_eq!(place(&m), (false, 0, FUNCTION));
    assert_eq!((m.cpu.r[0], m.cpu.r[4], m.cpu.sp()), (R[0], 0x44, STACK_NS));
}

/// Section E2.1.122: a Non-secure handler that interrupts Non-secure code finds
/// r4 to r11 as they were.
#[test]
fn a_non_secure_interrupt_of_non_secure_code_leaves_r4_to_r11() {
    let mut m = idle(false);
    pend(&mut m, NON_SECURE_IRQ);
    m.step().unwrap();
    assert_eq!((m.cpu.lr, m.cpu.sp()), (FROM_NON_SECURE, STACK_NS - 0x20));
    assert_eq!((m.cpu.r[..4].to_vec(), m.cpu.r[4..12].to_vec()), (vec![0; 4], R[4..12].to_vec()));
}

/// Sections E2.1.122 and E2.1.121: a Secure handler that follows a Non-secure
/// one finds r4 to r11 of Secure code on the stack, which EXC_RETURN.DCRS
/// tells. Its return takes them back.
#[test]
fn a_secure_handler_that_follows_a_non_secure_one_leaves_r4_to_r11_stacked() {
    let mut m = idle(true);
    pend(&mut m, NON_SECURE_IRQ);
    m.step().unwrap();
    pend(&mut m, SECURE_IRQ);
    // Of the same priority, it waits.
    give_return(&mut m);
    assert_eq!(m.step().unwrap(), cpu::cycles::TAIL_CHAIN);
    assert_eq!(place(&m), (true, SECURE_IRQ, secure_handler(SECURE_IRQ)));
    assert_eq!((m.cpu.lr, m.cpu.sp()), (FROM_SECURE_WITH_CALLEE, STACK_TOP - 0x48));
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((place(&m), m.cpu.r, m.cpu.sp()), ((true, 0, SECURE_MAIN), R, STACK_TOP));
}

/// Section E2.1.122: a Non-secure handler that follows a Secure one, which
/// interrupted Secure code, has r4 to r11 stacked then. One that follows
/// another Non-secure handler finds them stacked.
#[test]
fn a_non_secure_handler_that_follows_a_secure_one_stacks_r4_to_r11_once() {
    let mut m = idle(true);
    (m.cpu.psp, m.cpu.spsel) = (RAM_BASE + 0x2800, true);
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    assert_eq!(m.cpu.lr, 0xFFFF_FFFD);
    pend(&mut m, NON_SECURE_IRQ);
    give_return(&mut m);
    assert_eq!(m.step().unwrap(), cpu::cycles::TAIL_CHAIN + 9);
    let sp = RAM_BASE + 0x2800 - 0x48;
    assert_eq!((place(&m).1, m.cpu.lr), (NON_SECURE_IRQ, FROM_SECURE_TO_NON_SECURE));
    assert_eq!((m.cpu.other.psp, m.cpu.other.msp), (sp, STACK_TOP));
    assert_eq!((word(&m, sp), word(&m, sp + 8)), (SIGNATURE, R[4]));
    poke(&mut m, ICSR, 1 << 28).unwrap();
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((place(&m).1, m.cpu.lr), (PENDSV, FROM_SECURE_TO_NON_SECURE));
    assert_eq!(m.cpu.other.psp, sp);
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((place(&m), m.cpu.r, m.cpu.sp()), ((true, 0, SECURE_MAIN), R, RAM_BASE + 0x2800));
}

/// Section E2.1.122: "excReturn.SPSEL = CONTROL_NS.SPSEL", of the handler's
/// state, whatever stack the interrupted code of the other one used. The return
/// restores it.
#[test]
fn exc_return_keeps_spsel_of_the_state_of_the_handler() {
    for (secure, spsel, spsel_of_other) in
        [(true, false, true), (true, true, false), (false, false, true), (false, true, false)]
    {
        let mut m = idle(secure);
        (m.cpu.spsel, m.cpu.other.spsel) = (spsel, spsel_of_other);
        m.cpu.psp = m.cpu.msp;
        let irq = if secure { NON_SECURE_IRQ } else { SECURE_IRQ };
        pend(&mut m, irq);
        m.step().unwrap();
        assert_eq!(m.cpu.lr & SPSEL != 0, spsel_of_other);
        assert_eq!((m.cpu.spsel, m.cpu.other.spsel), (false, spsel));
        give_return(&mut m);
        m.step().unwrap();
        assert_eq!((m.cpu.spsel, m.cpu.other.spsel), (spsel, spsel_of_other));
        assert_eq!((m.cpu.is_secure(), m.cpu.r), (secure, R));
    }
}

/// Section C2.4.27: the IPSR of 1 that a Non-secure function has when a Secure
/// handler calls it is stacked and restored as any other.
#[test]
fn a_function_of_a_secure_handler_can_be_interrupted() {
    let mut m = idle(false);
    m.cpu.ipsr = 1;
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    assert_eq!(m.cpu.lr, FROM_NON_SECURE_TO_SECURE & !(1 << 3));
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!(place(&m), (false, 1, FUNCTION));
}

/// Section E2.1.122: only a Non-secure exception from Secure code clears r4 to
/// r11, also when their frame is not stacked. A stack limit that has no room
/// for it raises an STKOF UsageFault of the Secure state, and the more urgent
/// of the two handlers runs first (section E2.1.103, DerivedLateArrival()).
#[test]
fn a_limit_without_room_for_r4_to_r11_raises_stkof() {
    let run = |fault_priority: u32| {
        let mut m = idle(true);
        m.cpu.msplim = STACK_TOP - 0x40;
        poke(&mut m, SHCSR, USGFAULTENA).unwrap();
        poke(&mut m, SHPR1, fault_priority << 16).unwrap();
        poke(&mut m, NVIC_IPR0, 0x4000).unwrap();
        pend(&mut m, NON_SECURE_IRQ);
        m.step().unwrap();
        assert_eq!(of_secure(&mut m, [CFSR]), [STKOF]);
        m
    };
    let m = run(0x80);
    assert_eq!((place(&m).1, m.cpu.r, m.cpu.lr), (NON_SECURE_IRQ, [0; 13], 0xFFFF_FFF8));
    assert_eq!((m.cpu.other.msp, word(&m, STACK_TOP - 0x40)), (STACK_TOP - 0x40, 0));
    assert!(m.cpu.scs.has_pending());
    let m = run(0);
    assert_eq!(place(&m), (true, USAGE_FAULT, secure_handler(USAGE_FAULT)));
    assert_eq!((m.cpu.lr, m.cpu.sp()), (FROM_SECURE_WITH_CALLEE, STACK_TOP - 0x40));
    assert!(m.cpu.scs.nvic.is_pending(NON_SECURE_IRQ));
    // r4 to r11 are UNKNOWN then, and lost.
    assert_eq!(m.cpu.r[4..12], [0; 8]);
}

/// Section E2.1.103: "Non-terminal faults are ignored when handling the derived
/// exception, allowing forward progress to be made". Where the first frame is
/// below the limit, that of r4 to r11 is too, which only shows in CFSR.
#[test]
fn a_second_fault_of_an_entry_is_ignored() {
    let mut m = idle(true);
    m.cpu.msplim = STACK_TOP - 0x10;
    poke(&mut m, SHCSR, USGFAULTENA).unwrap();
    poke(&mut m, SHPR1, 0x80 << 16).unwrap();
    pend(&mut m, NON_SECURE_IRQ);
    m.step().unwrap();
    assert_eq!((place(&m).1, m.cpu.other.msp), (NON_SECURE_IRQ, STACK_TOP - 0x10));
    assert_eq!((of_secure(&mut m, [CFSR]), m.cpu.r), ([STKOF], [0; 13]));
}

/// Section E2.1.103: a second fault of another kind sets its status bit, and
/// does not become pending.
#[test]
fn a_second_fault_of_an_entry_does_not_become_pending() {
    let mut m = idle(true);
    // The first frame is denied, and that of r4 to r11 below the limit.
    m.cpu.npriv = true;
    mpu_deny(&mut m, STACK_TOP - 0x20, false);
    m.cpu.msplim = STACK_TOP - 0x40;
    poke(&mut m, SHCSR, USGFAULTENA | MEMFAULTENA).unwrap();
    poke(&mut m, SHPR1, 0x80).unwrap();
    poke(&mut m, NVIC_IPR0, 0x4000).unwrap();
    pend(&mut m, NON_SECURE_IRQ);
    m.step().unwrap();
    assert_eq!((place(&m).1, of_secure(&mut m, [CFSR])), (NON_SECURE_IRQ, [MSTKERR | STKOF]));
    assert_eq!(of_secure(&mut m, [SHCSR])[0] >> 12 & 0b11, 0b10);
}

/// Section E2.1.334: "PEMode_Handler" and "RNamesSP_Main_Secure" if
/// EXC_RETURN.Mode is clear, for a Secure handler that is interrupted. It is
/// privileged and uses the main stack, whatever CONTROL has.
#[test]
fn a_non_secure_interrupt_of_a_secure_handler_uses_its_stack() {
    let mut m = idle(true);
    (m.cpu.ipsr, m.cpu.npriv, m.cpu.spsel) = (SVCALL, true, true);
    m.cpu.scs.nvic.activate(SVCALL);
    poke(&mut m, SHPR2, 0xFF00_0000).unwrap();
    // A process stack that would have no room.
    (m.cpu.psp, m.cpu.psplim) = (RAM_BASE + 0x2800, RAM_BASE + 0x2800);
    mpu_deny(&mut m, STACK_TOP - 0x40, false);
    mpu_permit(&mut m, 1, STACK_TOP - 0x20, STACK_TOP - 1, false);
    pend(&mut m, NON_SECURE_IRQ);
    m.step().unwrap();
    assert_eq!((place(&m).1, of_secure(&mut m, [CFSR])), (NON_SECURE_IRQ, [0]));
    assert_eq!((m.cpu.other.msp, m.cpu.other.psp), (STACK_TOP - 0x48, RAM_BASE + 0x2800));
    assert_eq!(m.cpu.lr, FROM_SECURE_TO_NON_SECURE & !(1 << 3));
    // The return finds SPSEL of the Secure state in place.
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((place(&m), m.cpu.r), ((true, SVCALL, SECURE_MAIN), R));
    assert_eq!((m.cpu.msp, m.cpu.psp, m.cpu.spsel), (STACK_TOP, RAM_BASE + 0x2800, true));
}

/// Section B3.21: the frame of code on the process stack is checked against
/// PSPLIM, and not MSPLIM.
#[test]
fn the_frame_of_r4_to_r11_has_the_limit_of_its_stack() {
    for (msplim, psplim, status) in [(STACK_TOP, 0, 0), (0, RAM_BASE + 0x27C0, STKOF)] {
        let mut m = idle(true);
        (m.cpu.psp, m.cpu.spsel) = (RAM_BASE + 0x2800, true);
        (m.cpu.msplim, m.cpu.psplim) = (msplim, psplim);
        poke(&mut m, SHCSR, USGFAULTENA).unwrap();
        poke(&mut m, SHPR1, 0x80 << 16).unwrap();
        pend(&mut m, NON_SECURE_IRQ);
        m.step().unwrap();
        assert_eq!((place(&m).1, of_secure(&mut m, [CFSR])), (NON_SECURE_IRQ, [status]));
    }
}

/// Section E2.1.122: EXC_RETURN.DCRS stays clear through a Secure handler, and
/// is set again for the Non-secure one after it. r4 to r11 are stacked once.
#[test]
fn r4_to_r11_stay_stacked_through_a_chain_of_handlers() {
    let mut m = idle(true);
    for (irq, lr) in [
        (NON_SECURE_IRQ, FROM_SECURE_TO_NON_SECURE),
        (SECURE_IRQ, FROM_SECURE_WITH_CALLEE),
        (NON_SECURE_IRQ, FROM_SECURE_TO_NON_SECURE),
    ] {
        pend(&mut m, irq);
        if m.cpu.ipsr != 0 {
            give_return(&mut m);
        }
        m.step().unwrap();
        assert_eq!((m.cpu.ipsr, m.cpu.lr), (irq, lr));
        let sp = if m.cpu.is_secure() { m.cpu.msp } else { m.cpu.other.msp };
        assert_eq!(sp, STACK_TOP - 0x48);
    }
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((place(&m), m.cpu.r, m.cpu.sp()), ((true, 0, SECURE_MAIN), R, STACK_TOP));
}

/// Section E2.1.122: a Secure handler that follows another has r4 to r11 in the
/// registers still, and EXC_RETURN.DCRS set.
#[test]
fn a_secure_handler_that_follows_a_secure_one_keeps_dcrs() {
    let mut m = idle(true);
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    assert_eq!(m.cpu.lr, 0xFFFF_FFF9);
    poke(&mut m, ICSR, 1 << 28).unwrap();
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, m.cpu.lr, m.cpu.sp()), (PENDSV, 0xFFFF_FFF9, STACK_TOP - 0x20));
}

/// Section E2.1.419: the MPU of the Secure state decides on the frame of r4 to
/// r11, as privileged code or not as the mode that is interrupted.
#[test]
fn the_secure_mpu_decides_on_the_frame_of_r4_to_r11() {
    for npriv in [false, true] {
        let mut m = idle(true);
        m.cpu.config.stop_on_hard_fault = true;
        // The 32 bytes below the standard frame, readable for all.
        mpu_deny(&mut m, STACK_TOP - 0x40, !npriv);
        if npriv {
            // The rest is for all.
            mpu_permit(&mut m, 1, STACK_TOP - 0x20, STACK_TOP - 1, false);
        }
        m.cpu.npriv = npriv;
        pend(&mut m, NON_SECURE_IRQ);
        let fault = m.step().unwrap_err();
        assert!(matches!(fault, ComponentFault::HardFault { .. }), "{fault}");
        assert_eq!(peek(&mut m, CFSR), MSTKERR);
    }
}

/// Section E2.1.426, Vector[]: a Non-secure exception whose vector is in Secure
/// memory raises a VECTTBL HardFault of the Secure state.
#[test]
fn a_non_secure_vector_in_secure_memory_raises_a_secure_hard_fault() {
    for (secure, lr) in [(true, FROM_SECURE_WITH_CALLEE), (false, FROM_NON_SECURE_TO_SECURE)] {
        for aircr in [KEY, KEY | BFHFNMINS] {
            let mut m = idle(secure);
            let state_change = |m: &mut M33| {
                if !secure {
                    m.cpu.security_state_change();
                }
            };
            state_change(&mut m);
            poke(&mut m, AIRCR, aircr).unwrap();
            poke_ns(&mut m, VTOR, SECURE_VECTORS);
            state_change(&mut m);
            pend(&mut m, NON_SECURE_IRQ);
            m.step().unwrap();
            assert_eq!(place(&m), (true, HARD_FAULT, secure_handler(HARD_FAULT)));
            assert_eq!(m.cpu.lr, lr);
            let hfsr = if aircr == KEY { peek(&mut m, HFSR) } else { peek_ns(&mut m, HFSR) };
            assert_eq!(hfsr, VECTTBL);
            assert!(m.cpu.scs.nvic.is_pending(NON_SECURE_IRQ));
        }
    }
}

/// Section E2.1.16, ActivateException(): each state has handlers for the faults
/// of its own code, and SecureFault is that of the Secure state.
#[test]
fn a_fault_is_handled_in_the_state_that_it_targets() {
    let ldr = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    let mut m = idle(false);
    code_put(&mut m, FUNCTION, &ldr);
    m.cpu.r[1] = RAM_BASE + 0x2000;
    m.cpu.security_state_change();
    poke(&mut m, SHCSR, SECUREFAULTENA).unwrap();
    m.cpu.security_state_change();
    m.step().unwrap();
    assert_eq!(place(&m), (true, SECURE_FAULT, secure_handler(SECURE_FAULT)));

    let mut m = idle(false);
    code_put(&mut m, FUNCTION, &[0xDE00]);
    poke(&mut m, SHCSR, USGFAULTENA).unwrap();
    m.step().unwrap();
    assert_eq!(place(&m), (false, USAGE_FAULT, handler(USAGE_FAULT)));
}

/// SDEN-756493 v14, erratum 1453380, open in r0p4: the Non-secure HardFault
/// might be taken after BFHFNMINS is cleared, although it is not enabled any
/// more.
#[test]
fn bfhfnmins_cannot_be_cleared_with_a_non_secure_hard_fault_pending() {
    for pending in [false, true] {
        let mut m = idle(true);
        poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
        if pending {
            // HARDFAULTPENDED.
            poke_ns(&mut m, SHCSR, 1 << 21);
        }
        assert_eq!(poke(&mut m, AIRCR, KEY).is_err(), pending);
    }
}

// ---- return ----

/// Section E2.1.420, ValidateExceptionReturn(): Non-secure code cannot return
/// as if from a Secure handler, with ES set, and its handlers have DCRS set.
/// Both raise an INVER SecureFault, and end the handler.
#[test]
fn a_forged_exc_return_raises_inver() {
    for (value, lr) in [
        (FROM_NON_SECURE | 1, FROM_NON_SECURE_TO_SECURE),
        (FROM_SECURE_TO_NON_SECURE | 1, FROM_SECURE_WITH_CALLEE),
        (FROM_NON_SECURE & !(1 << 5), FROM_NON_SECURE_TO_SECURE & !(1 << 5)),
        (FROM_SECURE_TO_NON_SECURE & !(1 << 5), FROM_SECURE_WITH_CALLEE),
    ] {
        let mut m = idle(false);
        pend(&mut m, NON_SECURE_IRQ);
        m.step().unwrap();
        m.cpu.lr = value;
        m.cpu.faultmask = false;
        give_return(&mut m);
        m.step().unwrap();
        assert_eq!(place(&m), (true, HARD_FAULT, secure_handler(HARD_FAULT)));
        assert_eq!((peek(&mut m, SFSR), m.cpu.lr), (INVER, lr), "{value:#x}");
        assert!(!m.cpu.scs.nvic.is_active(NON_SECURE_IRQ));
        // The frame of the interrupted code is still there.
        assert_eq!(m.cpu.other.msp, STACK_NS - 0x20);
    }
}

/// Section E2.1.420: "exceptionWasSecure" is of EXC_RETURN.ES, so that a Secure
/// handler that clears it returns from an exception that is not active, which
/// raises an INVPC UsageFault. The Secure one stays active.
#[test]
fn a_secure_handler_cannot_return_as_a_non_secure_one() {
    let mut m = idle(true);
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    m.cpu.lr = m.cpu.lr & !1 | SPSEL;
    m.cpu.other.faultmask = true;
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((place(&m).1, peek(&mut m, CFSR)), (HARD_FAULT, INVPC));
    assert!(m.cpu.scs.nvic.is_active(SECURE_IRQ));
    // What a return changes, it changes in the Non-secure state.
    assert_eq!((m.cpu.other.spsel, m.cpu.other.faultmask), (true, false));
}

/// Section E2.1.121: an exception that is more urgent than the fault of the
/// return is taken first, and the fault stays pending.
#[test]
fn a_fault_of_a_return_waits_for_a_more_urgent_exception() {
    let mut m = idle(true);
    poke(&mut m, SHCSR, SECUREFAULTENA).unwrap();
    // SHPR1.PRI_7.
    poke(&mut m, SHPR1, 0x80 << 24).unwrap();
    pend(&mut m, NON_SECURE_IRQ);
    m.step().unwrap();
    m.cpu.lr |= 1;
    pend(&mut m, SECURE_IRQ);
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, peek(&mut m, SFSR)), (SECURE_IRQ, INVER));
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!(m.cpu.ipsr, SECURE_FAULT);
}

/// Section E2.1.330: CONTROL.SFPA is of Secure code alone. Bit 20 of an xPSR
/// that Non-secure code stacked does not set it.
#[test]
fn a_return_to_non_secure_code_leaves_sfpa_clear() {
    let mut m = idle(false);
    pend(&mut m, NON_SECURE_IRQ);
    m.step().unwrap();
    let xpsr = STACK_NS - 4;
    let value = word(&m, xpsr);
    word_put(&mut m, xpsr, value | SFPA);
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((place(&m), m.cpu.sfpa), ((false, 0, FUNCTION), false));
}

/// Section E2.1.330, PopStack(): a frame without the signature, or with that of
/// a frame of another type, raises an INVIS SecureFault. The frame stays, and
/// no register is taken from it.
#[test]
fn a_return_without_the_signature_raises_invis() {
    for signature in [0, SIGNATURE & !1] {
        let mut m = idle(true);
        pend(&mut m, NON_SECURE_IRQ);
        m.step().unwrap();
        word_put(&mut m, STACK_TOP - 0x48, signature);
        give_return(&mut m);
        m.step().unwrap();
        assert_eq!((place(&m).1, peek(&mut m, SFSR)), (HARD_FAULT, INVIS));
        assert_eq!((m.cpu.r, m.cpu.lr), ([0; 13], FROM_SECURE_WITH_CALLEE));
        assert_eq!(m.cpu.sp(), STACK_TOP - 0x48);
    }
}

/// Section E2.1.330: a return to code of the Secure state unstacks with its
/// permissions, and one to Non-secure code never reads Secure memory.
#[test]
fn a_return_unstacks_with_the_permissions_of_the_code() {
    // The signature, or most of r4 to r11, is in memory that may not be read.
    for denied in [STACK_TOP - 0x48, STACK_TOP - 0x40] {
        let mut m = idle(true);
        m.cpu.npriv = true;
        pend(&mut m, NON_SECURE_IRQ);
        m.step().unwrap();
        m.cpu.security_state_change();
        mpu_deny(&mut m, denied, false);
        // The rest may.
        mpu_permit(&mut m, 1, STACK_TOP - 0x20, STACK_TOP - 1, false);
        if denied == STACK_TOP - 0x40 {
            mpu_permit(&mut m, 2, STACK_TOP - 0x60, STACK_TOP - 0x41, false);
        }
        m.cpu.security_state_change();
        give_return(&mut m);
        m.step().unwrap();
        assert_eq!((place(&m).0, peek(&mut m, CFSR), peek(&mut m, SFSR)), (true, MUNSTKERR, 0));
    }

    let mut m = idle(false);
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    m.cpu.other.msp = RAM_BASE + 0x1000;
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((place(&m).1, peek(&mut m, SFSR)), (HARD_FAULT, 1 << 3 | SFARVALID));
}

/// Section E2.1.91, DeActivate(): a return clears FAULTMASK of the state of the
/// handler alone.
#[test]
fn a_return_clears_faultmask_of_the_state_of_the_handler() {
    let mut m = idle(false);
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    (m.cpu.faultmask, m.cpu.other.faultmask) = (true, true);
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((m.cpu.is_secure(), m.cpu.faultmask, m.cpu.other.faultmask), (false, true, false));
}

/// Section E2.1.91: at priority -1 or -3 a return ends the HardFault of the
/// state that has the priority, whatever EXC_RETURN tells, and at -2 the NMI.
#[test]
fn a_return_at_a_negative_priority_ends_what_has_it() {
    // By AIRCR.BFHFNMINS and the number of the exception that is active too.
    for (aircr, number) in
        [(KEY, HARD_FAULT), (KEY, NMI), (KEY | BFHFNMINS, HARD_FAULT), (KEY | BFHFNMINS, NMI)]
    {
        let mut m = idle(true);
        poke(&mut m, AIRCR, aircr).unwrap();
        pend(&mut m, SECURE_IRQ);
        m.step().unwrap();
        if aircr != KEY && number == HARD_FAULT {
            // The Non-secure HardFault, at -1.
            m.cpu.security_state_change();
            m.cpu.scs.nvic.activate(HARD_FAULT);
            m.cpu.security_state_change();
        } else {
            m.cpu.scs.nvic.activate(number);
        }
        assert_eq!(m.cpu.scs.active_count(), 2);
        give_return(&mut m);
        m.step().unwrap();
        assert_eq!((m.cpu.scs.active_count(), m.cpu.ipsr), (1, 0));
        assert!(m.cpu.scs.nvic.is_active(SECURE_IRQ));
    }
    // The Secure HardFault at -3, with the number of an interrupt.
    let mut m = idle(true);
    poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    m.cpu.scs.nvic.activate(HARD_FAULT);
    give_return(&mut m);
    m.step().unwrap();
    assert!(m.cpu.scs.nvic.is_active(SECURE_IRQ));
    assert_eq!(m.cpu.scs.active_count(), 1);

    let mut m = idle(true);
    poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
    m.cpu.scs.nvic.set_pending(HARD_FAULT);
    m.step().unwrap();
    assert_eq!((m.cpu.is_secure(), m.cpu.scs.raw_execution_priority()), (true, -3));
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!(m.cpu.scs.active_count(), 0);
}

// ---- the floating-point state ----

/// The registers of the FPU before an exception: S`n` is 0x200 + `n`.
const FPSCR: u32 = 0x9F;

fn fp_registers() -> [u32; 32] {
    std::array::from_fn(|n| 0x200 + n as u32)
}

/// Give the Secure code of `m` a floating-point state, with FPCCR as `fpccr`
/// and S.
fn fp_context(m: &mut M33, fpccr: u32) {
    fpu_give(m);
    poke(m, FPCCR, fpccr | S).unwrap();
    (m.cpu.s, m.cpu.fpscr) = (fp_registers(), FPSCR);
    (m.cpu.fpca, m.cpu.sfpa) = (true, true);
}

/// The registers S0 to S15, S16 to S31 and FPSCR are as before, or clear.
fn fp_kept(m: &M33) -> [bool; 3] {
    let kept = |range: std::ops::Range<usize>| {
        let expected = &fp_registers()[range.clone()];
        let kept = m.cpu.s[range.clone()] == *expected;
        assert!(kept || m.cpu.s[range].iter().all(|&s| s == 0), "{:x?}", m.cpu.s);
        kept
    };
    [kept(0..16), kept(16..32), m.cpu.fpscr == FPSCR]
}

/// The state is stored from `addr`: S0 to S15, FPSCR, and S16 to S31 or nothing
/// after a word that is reserved.
fn fp_stored(m: &M33, addr: u32) -> [bool; 2] {
    let s = fp_registers();
    let lower = (0..16).all(|n| word(m, addr + 4 * n) == s[n as usize]);
    let upper = (16..32).all(|n| word(m, addr + 8 + 4 * n) == s[n as usize]);
    assert_eq!((word(m, addr + 0x40) == FPSCR, word(m, addr + 0x44)), (lower, 0));
    [lower, upper]
}

/// Section E2.1.335, PushStack(): without lazy saves, the state of Secure code
/// is stacked and cleared, and S16 to S31 too with FPCCR.TS, in a frame of 0xA8
/// bytes instead of 0x68. The return takes it back.
#[test]
fn an_entry_from_secure_code_stacks_and_clears_its_fp_state() {
    for (ts, size) in [(0, 0x68), (TS, 0xA8)] {
        for irq in [NON_SECURE_IRQ, SECURE_IRQ] {
            let mut m = idle(true);
            fp_context(&mut m, ASPEN | ts);
            pend(&mut m, irq);
            m.step().unwrap();
            let sp = if irq == SECURE_IRQ { m.cpu.msp } else { m.cpu.other.msp + 0x28 };
            assert_eq!((sp, m.cpu.lr & STANDARD_FRAME), (STACK_TOP - size, 0));
            if irq == NON_SECURE_IRQ {
                assert_eq!(word(&m, sp - 0x28), SIGNATURE & !1);
            }
            assert_eq!(fp_kept(&m), [false, ts == 0, false]);
            assert_eq!(fp_stored(&m, sp + 0x20), [true, ts != 0]);
            assert_eq!((m.cpu.fpca, m.cpu.sfpa), (false, false));
            give_return(&mut m);
            m.step().unwrap();
            assert_eq!((fp_kept(&m), m.cpu.r), ([true; 3], R));
            assert_eq!((m.cpu.fpca, m.cpu.sfpa, m.cpu.sp()), (true, true, STACK_TOP));
        }
    }
}

/// Sections B3.19 and E2.1.331: with lazy saves the frame has the same room,
/// and the first instruction of the FPU in the Non-secure handler saves the
/// state there, and finds the registers clear.
#[test]
fn a_non_secure_handler_saves_the_fp_state_of_secure_code() {
    let vmov = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov r2, s0"));
    for (ts, size) in [(0, 0x68), (TS, 0xA8)] {
        let mut m = idle(true);
        fp_context(&mut m, ASPEN | LSPEN | ts);
        pend(&mut m, NON_SECURE_IRQ);
        m.step().unwrap();
        let state = STACK_TOP - size + 0x20;
        assert_eq!((fp_kept(&m), of_secure(&mut m, [FPCAR])), ([true; 3], [state]));
        code_put(&mut m, FUNCTION, &vmov);
        m.cpu.pc = FUNCTION;
        m.step().unwrap();
        m.step().unwrap();
        assert_eq!((m.cpu.pc, m.cpu.r[2]), (FUNCTION + 4, 0));
        assert_eq!(fp_stored(&m, state), [true, ts != 0]);
        assert_eq!(fp_kept(&m), [false, ts == 0, false]);
        give_return(&mut m);
        m.step().unwrap();
        assert_eq!((fp_kept(&m), m.cpu.sp()), ([true; 3], STACK_TOP));
        // One that does not use it leaves it in the registers.
        let mut m = idle(true);
        fp_context(&mut m, ASPEN | LSPEN | ts);
        pend(&mut m, NON_SECURE_IRQ);
        m.step().unwrap();
        give_return(&mut m);
        m.step().unwrap();
        assert_eq!((fp_kept(&m), m.cpu.sp()), ([true; 3], STACK_TOP));
        assert_eq!((peek(&mut m, FPCCR) & LSPACT, fp_stored(&m, state)), (0, [false; 2]));
    }
}

/// Section E2.1.335: with NSACR.CP10 clear, Non-secure code that has a
/// floating-point state gets no room for it. The entry raises a NOCP UsageFault
/// in the Secure state.
#[test]
fn an_entry_without_access_by_nsacr_raises_nocp() {
    for lspen in [LSPEN, 0] {
        let mut m = idle(false);
        m.cpu.security_state_change();
        fpu_give(&mut m);
        poke(&mut m, FPCCR, ASPEN | lspen).unwrap();
        poke(&mut m, NSACR, 0).unwrap();
        m.cpu.security_state_change();
        (m.cpu.fpca, m.cpu.s) = (true, fp_registers());
        pend(&mut m, NON_SECURE_IRQ);
        m.step().unwrap();
        assert_eq!(place(&m).1, HARD_FAULT);
        assert_eq!((peek(&mut m, CFSR), peek_ns(&mut m, CFSR)), (NOCP, 0));
        assert_eq!((m.cpu.other.msp, m.cpu.lr & STANDARD_FRAME), (STACK_NS - 0x20, 0));
        assert_eq!(peek_ns(&mut m, FPCCR) & LSPACT, 0);
    }
}

/// Section E2.1.335: InvalidateFPRegs() does not depend on whether the frame
/// was stacked, so that a Non-secure handler does not see the registers of
/// Secure code whose frame was denied. Those of Non-secure code become UNKNOWN,
/// and here they stay.
#[test]
fn a_denied_frame_does_not_leave_the_secure_fp_state_in_the_registers() {
    for ts in [0, TS] {
        let mut m = idle(true);
        fp_context(&mut m, ASPEN | ts);
        m.cpu.msplim = STACK_TOP;
        poke(&mut m, SHCSR, USGFAULTENA).unwrap();
        poke(&mut m, SHPR1, 0x80 << 16).unwrap();
        pend(&mut m, NON_SECURE_IRQ);
        m.step().unwrap();
        assert_eq!((place(&m).1, of_secure(&mut m, [CFSR])), (NON_SECURE_IRQ, [STKOF]));
        assert_eq!(fp_kept(&m), [false, ts == 0, false]);
    }
    let mut m = idle(false);
    m.cpu.security_state_change();
    fpu_give(&mut m);
    m.cpu.security_state_change();
    poke(&mut m, FPCCR, ASPEN).unwrap();
    (m.cpu.fpca, m.cpu.s, m.cpu.fpscr) = (true, fp_registers(), FPSCR);
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    assert_eq!(
        (m.cpu.ipsr, m.cpu.other.msp, fp_kept(&m)),
        (SECURE_IRQ, STACK_NS - 0x68, [true; 3])
    );
}

/// Sections E2.1.335 and E2.1.330: CPACR has to let the code that the state
/// belongs to use the FPU, which with 0b01 is privileged code alone. "if
/// exc.fault == NoFault then exc = CheckCPEnabled(10)": a fault of the stack
/// comes first, and there is no NOCP then.
#[test]
fn cpacr_decides_as_for_the_code_that_is_interrupted() {
    for (msplim, status) in [(0, NOCP), (STACK_TOP - 0x20, STKOF)] {
        let mut m = idle(true);
        fp_context(&mut m, ASPEN);
        cpacr_set(&mut m, 0x0050_0000);
        (m.cpu.npriv, m.cpu.msplim) = (true, msplim);
        pend(&mut m, SECURE_IRQ);
        m.step().unwrap();
        assert_eq!((m.cpu.ipsr, peek(&mut m, CFSR)), (HARD_FAULT, status));
    }
    let mut m = idle(true);
    fp_context(&mut m, ASPEN);
    m.cpu.npriv = true;
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    cpacr_set(&mut m, 0x0050_0000);
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, peek(&mut m, CFSR)), (HARD_FAULT, NOCP));
}

/// Section E2.1.331: with FPCCR.TS the lazy save needs room for S16 to S31 too.
#[test]
fn a_lazy_save_is_denied_if_s16_to_s31_are() {
    let mut m = idle(true);
    fp_context(&mut m, ASPEN | LSPEN | TS);
    m.cpu.npriv = true;
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    let frame = STACK_TOP - 0xA8;
    mpu_deny(&mut m, STACK_TOP - 0x20, false);
    mpu_permit(&mut m, 1, frame & !0x1F, STACK_TOP - 0x21, false);
    code_put(&mut m, RAM_BASE + 0x2800, &vmov_s0());
    m.cpu.pc = RAM_BASE + 0x2800;
    m.step().unwrap();
    // MLSPERR.
    assert_eq!((peek(&mut m, CFSR), fp_stored(&m, frame + 0x20)), (1 << 5, [false; 2]));
}

/// Section E2.1.335: the fault of the floating-point state comes before that of
/// the stack, whose status is left in CFSR.
#[test]
fn a_fault_of_the_fp_state_replaces_that_of_the_frame() {
    let mut m = idle(true);
    fp_context(&mut m, ASPEN | LSPEN | LSPACT);
    m.cpu.msplim = STACK_TOP - 0x10;
    poke(&mut m, SHCSR, SECUREFAULTENA | USGFAULTENA).unwrap();
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    assert_eq!((peek(&mut m, SFSR), peek(&mut m, CFSR)), (LSERR, STKOF));
    assert_eq!((m.cpu.ipsr, m.cpu.sp()), (SECURE_FAULT, STACK_TOP - 0x10));
}

/// Section E2.1.330: a return to Non-secure code that has a floating-point
/// state raises an LSERR SecureFault while that of Secure code waits for its
/// lazy save, as the registers have it.
#[test]
fn a_return_that_would_hand_over_the_secure_fp_state_raises_lserr() {
    let mut m = idle(false);
    pend(&mut m, SECURE_IRQ);
    m.step().unwrap();
    poke(&mut m, FPCCR, ASPEN | LSPEN | S | LSPACT).unwrap();
    m.cpu.lr &= !STANDARD_FRAME;
    m.cpu.s = fp_registers();
    give_return(&mut m);
    m.step().unwrap();
    assert_eq!((place(&m).1, peek(&mut m, SFSR)), (HARD_FAULT, LSERR));
}

/// Section E2.1.121, ExceptionReturn(): with FPCCR.CLRONRET the return clears
/// S0 to S15 and FPSCR if the handler used the FPU. While FPCCR_S.LSPACT is set
/// it raises an LSERR SecureFault instead.
#[test]
fn clronret_clears_the_registers_unless_a_lazy_save_is_outstanding() {
    for (lspact, sfsr) in [(0, 0), (LSPACT, LSERR)] {
        let mut m = idle(true);
        pend(&mut m, SECURE_IRQ);
        m.step().unwrap();
        fp_context(&mut m, ASPEN | LSPEN | CLRONRET | TS | lspact);
        give_return(&mut m);
        m.step().unwrap();
        assert_eq!((peek(&mut m, SFSR), m.cpu.ipsr != 0), (sfsr, sfsr != 0));
        assert_eq!(fp_kept(&m), if sfsr == 0 { [false, true, false] } else { [true; 3] });
    }
}

/// Section E2.1.330: a return that may not read the floating-point state "must
/// clear any Floating-point registers that would have been unstacked".
#[test]
fn a_return_that_abandons_the_fp_state_clears_the_registers() {
    for ts in [0, TS] {
        let mut m = idle(true);
        fp_context(&mut m, ASPEN | ts);
        m.cpu.npriv = true;
        pend(&mut m, SECURE_IRQ);
        m.step().unwrap();
        (m.cpu.s, m.cpu.fpscr) = (fp_registers(), FPSCR);
        // The last of the words that are to be read.
        mpu_deny(&mut m, STACK_TOP - 0x20, false);
        mpu_permit(&mut m, 1, STACK_TOP - 0x100, STACK_TOP - 0x21, false);
        give_return(&mut m);
        m.step().unwrap();
        assert_eq!((peek(&mut m, CFSR), fp_kept(&m)), (MUNSTKERR, [false, ts == 0, false]));
    }
}

// ---- VLSTM and VLLDM ----

/// Where VLSTM stores the state, and VLLDM loads it from.
const STATE: u32 = RAM_BASE + 0x2800;

fn vlstm() -> Vec<u16> {
    code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vlstm r0\n vlldm r0"))
}

/// A machine with a floating-point state at a VLSTM and then a VLLDM.
fn vlstm_machine(fpccr: u32) -> M33 {
    let mut m = crossing(&vlstm(), &[]);
    fp_context(&mut m, fpccr);
    m.cpu.r[0] = STATE;
    m
}

/// Section C2.4.368: without lazy saves VLSTM stores the state and clears the
/// registers and CONTROL.FPCA, and VLLDM loads it and sets that again (section
/// C2.4.367).
#[test]
fn vlstm_stores_the_fp_state_and_vlldm_loads_it() {
    for (ts, words) in [(0, 17), (TS, 34)] {
        let mut m = vlstm_machine(ASPEN | ts);
        assert_eq!(m.step().unwrap(), 1 + words);
        assert_eq!((m.cpu.fpca, m.cpu.sfpa), (false, true));
        assert_eq!(fp_kept(&m), [false, ts == 0, false]);
        assert_eq!(fp_stored(&m, STATE), [true, ts != 0]);
        assert_eq!(m.step().unwrap(), 1 + words);
        assert_eq!((fp_kept(&m), m.cpu.fpca), ([true; 3], true));
    }
}

/// VLSTM and VLLDM in an IT block move it on, as any instruction does.
#[test]
fn vlstm_and_vlldm_run_in_an_it_block() {
    let main = code(thumb_asm!(
        cpu = "cortex-m33",
        ".fpu fpv5-sp-d16\n ittt eq\n vlstmeq r0\n vlldmeq r0\n moveq r1, #1\n mov r2, #2"
    ));
    let mut m = crossing(&main, &[]);
    fp_context(&mut m, ASPEN);
    (m.cpu.r[0], m.cpu.apsr) = (STATE, 0x4000_0000);
    for _ in 0..4 {
        m.step().unwrap();
    }
    assert_eq!((m.cpu.r[1], m.cpu.itstate.in_block()), (1, false));
}

/// Section C2.4.368: with lazy saves VLSTM only notes where the state goes, and
/// a Non-secure function that uses the FPU saves it. VLLDM loads it if so, and
/// else the registers still have it. The stack limit does not matter (section
/// E2.1.418, UpdateFPCCR()).
#[test]
fn vlstm_leaves_the_fp_state_to_a_lazy_save() {
    for used in [false, true] {
        let mut m = vlstm_machine(ASPEN | LSPEN | TS);
        m.cpu.msplim = STACK_TOP;
        m.step().unwrap();
        assert_eq!((m.cpu.fpca, peek(&mut m, FPCAR)), (false, STATE));
        let fpccr = peek(&mut m, FPCCR);
        assert_eq!((fpccr & (LSPACT | S), fpccr & 1 << 9), (LSPACT | S, 0));
        assert_eq!((fp_kept(&m), fp_stored(&m, STATE)), ([true; 3], [false; 2]));
        let vlldm = m.cpu.pc;
        if used {
            m.cpu.security_state_change();
            // As BLXNS and the function's return have it.
            m.cpu.sfpa = false;
            code_put(&mut m, FUNCTION, &vmov_s0());
            m.cpu.pc = FUNCTION;
            m.step().unwrap();
            m.step().unwrap();
            assert_eq!((fp_stored(&m, STATE), m.cpu.s[16]), ([true; 2], 0));
            m.cpu.security_state_change();
            m.cpu.sfpa = true;
            m.cpu.pc = vlldm;
        }
        m.step().unwrap();
        assert_eq!((fp_kept(&m), m.cpu.fpca), ([true; 3], true));
        assert_eq!(peek(&mut m, FPCCR) & LSPACT, 0);
    }
}

/// Section C2.4.367: VLLDM goes by FPCCR_S.LSPACT, whichever state FPCCR.S
/// says that the registers belong to.
#[test]
fn vlldm_goes_by_lspact_of_the_secure_state() {
    let mut m = vlstm_machine(ASPEN);
    poke(&mut m, FPCCR, ASPEN | LSPACT).unwrap();
    m.cpu.pc += 4;
    m.step().unwrap();
    assert_eq!((fp_kept(&m), peek(&mut m, FPCCR) & LSPACT), ([true; 3], 0));
}

/// Sections C2.4.367 and C2.4.368: the address has to be a multiple of 8, the
/// MPU has to permit all of the words, and VLSTM raises an LSERR SecureFault
/// with a lazy save outstanding, of whichever state.
#[test]
fn vlstm_and_vlldm_fault_before_they_move_anything() {
    let fault = |m: &mut M33| {
        m.cpu.config.stop_on_hard_fault = true;
        m.step().unwrap_err();
        assert_eq!((fp_kept(m), m.cpu.fpca), ([true; 3], true));
        (peek(m, CFSR), peek(m, SFSR))
    };
    for skipped in [0, 4] {
        let mut m = vlstm_machine(ASPEN);
        m.cpu.pc += skipped;
        m.cpu.r[0] = STATE + 4;
        assert_eq!(fault(&mut m), (UNALIGNED, 0));
        // The last of the words, FPSCR.
        let mut m = vlstm_machine(ASPEN);
        m.cpu.pc += skipped;
        m.cpu.npriv = true;
        mpu_deny(&mut m, STATE + 0x40, false);
        mpu_permit(&mut m, 1, STATE, STATE + 0x3F, false);
        // Unprivileged code has to be able to fetch, too.
        mpu_permit(&mut m, 2, 0, 0x7FFF, true);
        assert_eq!(fault(&mut m), (1 << 7 | 1 << 1, 0));
        assert_eq!(peek(&mut m, 0xE000_ED34), STATE + 0x40);
    }
    for skipped in [0, 4] {
        let mut m = vlstm_machine(ASPEN);
        m.cpu.pc += skipped;
        cpacr_set(&mut m, 0);
        assert_eq!(fault(&mut m), (NOCP, 0));
    }
    // VLSTM needs to write where VLLDM only reads.
    let mut m = vlstm_machine(ASPEN);
    mpu_deny(&mut m, STATE, true);
    assert_eq!(fault(&mut m), (1 << 7 | 1 << 1, 0));
    let mut m = vlstm_machine(ASPEN);
    mpu_deny(&mut m, STATE, true);
    m.cpu.pc += 4;
    m.step().unwrap();
    assert_eq!(m.cpu.s[0], 0);
    let mut m = vlstm_machine(ASPEN | LSPEN | LSPACT);
    assert_eq!(fault(&mut m), (0, LSERR));
    let mut m = vlstm_machine(ASPEN | LSPEN);
    poke(&mut m, FPCCR, ASPEN | LSPEN).unwrap();
    poke_ns(&mut m, FPCCR, ASPEN | LSPEN | LSPACT);
    assert_eq!(fault(&mut m), (0, LSERR));
}
