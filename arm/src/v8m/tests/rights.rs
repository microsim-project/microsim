//! Unit tests of what the bus sees of who makes an access: the Security state
//! and the privilege.
//!
//! Section numbers are those of DDI 0553B.z.

use std::convert::Infallible;

use super::calls::*;
use super::exceptions::*;
use super::security::*;
use super::states::sau_region;
use super::*;
use crate::bare::Memory;
use crate::nvic::exception::IRQ0;
use crate::{Cycles, Rights};

const NVIC_ISER0: u32 = 0xE000_E100;
const NVIC_ITNS0: u32 = 0xE000_E380;
const NVIC_IPR0: u32 = 0xE000_E400;
/// A register on the external private peripheral bus.
const EXTERNAL_PPB: u32 = 0xE004_4000;
const ASPEN: u32 = 1 << 31;
/// FPCCR.USER: the lazy save is that of unprivileged code.
const USER: u32 = 1 << 1;

/// RAM of the Secure state.
const SECURE_RAM: u32 = RAM_BASE + 0x2000;
const SECURE_VECTORS: u32 = RAM_BASE + 0x1800;
/// The stack that the tests of frames use in Secure state, and that of the
/// process stack.
const SECURE_STACK: u32 = RAM_BASE + 0x2800;

/// A memory that keeps the rights of the accesses made to it.
struct Recorder<'a> {
    mem: &'a mut Memory,
    fetches: Vec<(u32, Rights)>,
    data: Vec<(u32, Rights)>,
}

impl Bus for Recorder<'_> {
    type Io = Infallible;

    fn fetch(
        &mut self,
        addr: u32,
        rights: &dyn Fn() -> Rights,
    ) -> Result<Answer<u16, Infallible>, ComponentFault> {
        self.fetches.push((addr, rights()));
        self.mem.fetch(addr, rights)
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        rights: &dyn Fn() -> Rights,
        cycle: Cycles,
    ) -> Result<Answer<u32, Infallible>, ComponentFault> {
        self.data.push((addr, rights()));
        self.mem.read(addr, size, rights, cycle)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        rights: &dyn Fn() -> Rights,
        cycle: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        self.data.push((addr, rights()));
        self.mem.write(addr, size, value, rights, cycle)
    }
}

const fn rights(secure: bool, privileged: bool) -> Rights {
    Rights { secure, privileged }
}

/// Take a step of `m`. What it fetches and its other accesses, with their
/// rights.
fn step(m: &mut M33) -> [Vec<(u32, Rights)>; 2] {
    let mut bus = Recorder { mem: &mut m.mem, fetches: Vec::new(), data: Vec::new() };
    m.cpu.step(&mut bus).unwrap();
    [bus.fetches, bus.data]
}

/// The accesses to data of a step, each of which has an address of its own.
fn data(m: &mut M33) -> Vec<(u32, Rights)> {
    let [_, mut data] = step(m);
    data.sort_by_key(|&(addr, _)| addr);
    data
}

/// The `count` words from `addr` on, all with `rights`.
fn words(addr: u32, count: u32, rights: Rights) -> Vec<(u32, Rights)> {
    (0..count).map(|n| (addr + 4 * n, rights)).collect()
}

/// Have the code of the state that `m` is in be unprivileged in Thread mode if
/// `user`.
fn unprivileged(m: &mut M33, user: bool) {
    m.cpu.npriv = user;
}

/// As [`calls_and`], with what the exceptions [`IRQ0`] and the next need, of
/// which the first is taken in Secure state and the other in Non-secure state,
/// with each stack in the RAM of its state.
fn interrupted(function: &[u16]) -> M33 {
    let mut m = calls_and(&[NOP; 4], function, &[]);
    for number in 2..48 {
        word_put(&mut m, SECURE_VECTORS + 4 * number, (handler(number) - FLASH_BASE) | 1);
    }
    poke(&mut m, VTOR, SECURE_VECTORS).unwrap();
    poke_ns(&mut m, VTOR, FLASH_BASE);
    poke(&mut m, NVIC_ITNS0, 2).unwrap();
    poke(&mut m, NVIC_ISER0, 3).unwrap();
    m.cpu.msp = SECURE_STACK;
    m
}

// ---- instructions ----

/// Section B3.14, R_VHRL and R_XSPQ: a data access asks for the state of the
/// code, and is Non-secure where the address is, whoever makes it. The
/// privilege is that of the code, by CONTROL.nPRIV in Thread mode (section
/// B3.2, I_WCFH).
#[test]
fn an_access_is_secure_if_the_code_and_the_address_are() {
    let program = code(thumb_asm!(cpu = "cortex-m33", "ldr r2, [r3]\n str r2, [r3]"));
    for user in [false, true] {
        for (addr, secure) in [(SECURE_RAM, true), (RAM_BASE, false), (GATEWAY + 0x20, true)] {
            let mut m = calls(&program, &[]);
            unprivileged(&mut m, user);
            m.cpu.r[3] = addr;
            for _ in 0..2 {
                assert_eq!(data(&mut m), [(addr, rights(secure, !user))]);
            }
        }
        let mut m = called(&program);
        unprivileged(&mut m, user);
        m.cpu.r[3] = RAM_BASE;
        for _ in 0..2 {
            assert_eq!(data(&mut m), [(RAM_BASE, rights(false, !user))]);
        }
    }
}

/// The external private peripheral bus sees whose access it is, as the rest of
/// the bus does. It has no unprivileged ones (100230 0004-00 section B1.4).
#[test]
fn an_access_to_the_external_private_peripheral_bus_has_the_rights_of_the_code() {
    for program in [
        code(thumb_asm!(cpu = "cortex-m33", "ldr r2, [r3]")),
        code(thumb_asm!(cpu = "cortex-m33", "str r2, [r3]")),
    ] {
        for secure in [false, true] {
            let mut m = calls(&program, &[]);
            if !secure {
                sau_region(&mut m, 3, EXTERNAL_PPB, EXTERNAL_PPB + 0x1F, 1);
            }
            m.cpu.r[3] = EXTERNAL_PPB;
            // Nothing answers there, which stops the run.
            let mut bus = Recorder { mem: &mut m.mem, fetches: Vec::new(), data: Vec::new() };
            assert!(m.cpu.step(&mut bus).is_err());
            assert_eq!(bus.data, [(EXTERNAL_PPB, rights(secure, true))]);
        }
    }
}

/// Sections C2.4.102, LDRT, and C2.4.236, STRT: "When privileged software uses
/// an LDRT instruction, the memory access is restricted as if the software was
/// unprivileged".
#[test]
fn ldrt_and_strt_make_unprivileged_accesses() {
    let program = code(thumb_asm!(cpu = "cortex-m33", "ldrt r2, [r3]\n strt r2, [r3]"));
    let mut m = calls(&program, &[]);
    m.cpu.r[3] = SECURE_RAM;
    for _ in 0..2 {
        assert_eq!(data(&mut m), [(SECURE_RAM, rights(true, false))]);
    }
}

/// A core that stays in Non-secure state, or without the extension, makes no
/// Secure access.
#[test]
fn a_core_without_a_secure_state_makes_non_secure_accesses() {
    let program = code(thumb_asm!(cpu = "cortex-m33", "ldr r2, [r3]\n nop"));
    for security in [crate::v8m::Security::Absent, crate::v8m::Security::NonSecure] {
        for user in [false, true] {
            let mut m = machine_in(security, &program, &[]);
            unprivileged(&mut m, user);
            m.cpu.r[3] = RAM_BASE;
            let [fetches, data] = step(&mut m);
            assert_eq!(data, [(RAM_BASE, rights(false, !user))]);
            assert!(fetches.iter().all(|&(_, of)| of == rights(false, !user)), "{fetches:x?}");
        }
    }
}

/// Section B3.14: the fetch of an instruction is Secure if its address is, that
/// of an SG in Non-secure state too.
#[test]
fn a_fetch_is_secure_where_the_address_is() {
    for user in [false, true] {
        let mut m = calls(&blxns(), &[NOP, 0x4708]);
        unprivileged(&mut m, user);
        let [fetches, _] = step(&mut m);
        assert_eq!(fetches[0], (SECURE_MAIN, rights(true, !user)));
        unprivileged(&mut m, user);
        let [fetches, _] = step(&mut m);
        assert_eq!(fetches[0], (FUNCTION, rights(false, !user)));
        step(&mut m);
        assert_eq!((m.cpu.pc, m.cpu.is_secure()), (GATEWAY, false));
        let [fetches, _] = step(&mut m);
        assert_eq!(fetches[0], (GATEWAY, rights(true, !user)));
        assert!(fetches.iter().all(|&(_, of)| of == rights(true, !user)), "{fetches:x?}");
        assert!(m.cpu.is_secure());
    }
}

// ---- calls ----

/// Section B3.14, R_LDDJ: "the NS-Req is always Secure for the unstacking of
/// the function return stack frame". The call stacks as the Secure code that
/// makes it.
#[test]
fn a_call_and_its_return_access_the_stack_as_secure_code() {
    for user in [false, true] {
        let mut m = calls(&blxns(), &bx_lr());
        m.cpu.msp = SECURE_STACK;
        unprivileged(&mut m, user);
        let frame = words(SECURE_STACK - 8, 2, rights(true, !user));
        assert_eq!(data(&mut m), frame);
        // The privilege of the Non-secure function is its own.
        unprivileged(&mut m, !user);
        assert_eq!(data(&mut m), frame);
        assert!(m.cpu.is_secure());
    }
}

// ---- exceptions ----

/// Section B3.14, R_FLRG: the frame is stacked and unstacked in the state of
/// the code that is interrupted, and R_BBBJ: the vector is fetched in the state
/// of the exception. The privilege of the frame is that of the code, and the
/// vector is privileged (sections E2.1.335, E2.1.330 and E2.1.426).
#[test]
fn a_frame_is_accessed_as_the_interrupted_code_and_the_vector_as_the_handler() {
    for secure in [false, true] {
        for user in [false, true] {
            for target in [false, true] {
                let mut m = interrupted(&[NOP; 4]);
                let mut sp = SECURE_STACK;
                if !secure {
                    m.cpu.security_state_change();
                    (m.cpu.pc, sp) = (FUNCTION, STACK_NS);
                }
                unprivileged(&mut m, user);
                let number = IRQ0 + u32::from(!target);
                m.cpu.scs.nvic.set_pending(number);
                // r4 to r11 are stacked below for a Non-secure handler, with a
                // signature and a word that is not written.
                let callee = secure && !target;
                let code = rights(secure, !user);
                let mut frame = words(sp - 0x20, 8, code);
                if callee {
                    frame.push((sp - 0x48, code));
                    frame.extend(words(sp - 0x40, 8, code));
                }
                frame.sort_by_key(|&(addr, _)| addr);
                let table = if target { SECURE_VECTORS } else { FLASH_BASE };
                let vector = (table + 4 * number, rights(target, true));

                let entry = data(&mut m);
                let (of_vector, of_frame): (Vec<_>, Vec<_>) =
                    entry.into_iter().partition(|&(addr, _)| addr == vector.0);
                assert_eq!((of_vector, &of_frame), (vec![vector], &frame));

                // The return, from RAM of the handler's state.
                let bx = if target { RAM_BASE + 0x2900 } else { RAM_BASE + 0xF00 };
                code_put(&mut m, bx, &bx_lr());
                m.cpu.pc = bx;
                assert_eq!(data(&mut m), frame, "{secure} {user} {target}");
                assert_eq!(m.cpu.is_secure(), secure);
            }
        }
    }
}

/// Section B3.14, R_FLRG, and section E2.1.330, PushCalleeStack(): a handler
/// has its frame stacked with privilege, whatever CONTROL.nPRIV says of the
/// Thread mode below it.
#[test]
fn the_frame_of_a_secure_handler_is_privileged() {
    let mut m = interrupted(&[NOP; 4]);
    unprivileged(&mut m, true);
    // The Secure interrupt has the lower priority.
    poke(&mut m, NVIC_IPR0, 0x80).unwrap();
    m.cpu.scs.nvic.set_pending(IRQ0);
    step(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.is_secure()), (IRQ0, true));
    let sp = m.cpu.sp();
    m.cpu.scs.nvic.set_pending(IRQ0 + 1);
    let mut entry = data(&mut m);
    assert_eq!((m.cpu.ipsr, m.cpu.is_secure()), (IRQ0 + 1, false));
    entry.retain(|&(addr, _)| addr != FLASH_BASE + 4 * (IRQ0 + 1));
    let code = rights(true, true);
    let mut frame = vec![(sp - 0x48, code)];
    frame.extend(words(sp - 0x40, 16, code));
    assert_eq!(entry, frame);
}

/// Section E2.1.335, PushStack(): the state of the FPU is stacked with the rest
/// of the frame.
#[test]
fn a_frame_with_the_fp_state_has_the_rights_of_the_code() {
    let mut m = interrupted(&[]);
    fpu_give(&mut m);
    poke(&mut m, FPCCR, ASPEN | S).unwrap();
    (m.cpu.fpca, m.cpu.sfpa) = (true, true);
    unprivileged(&mut m, true);
    m.cpu.scs.nvic.set_pending(IRQ0);
    let code = rights(true, false);
    // Eight registers, S0 to S15 and FPSCR.
    let mut entry = data(&mut m);
    entry.retain(|&(addr, _)| addr != SECURE_VECTORS + 4 * IRQ0);
    assert_eq!(entry, words(SECURE_STACK - 0x68, 25, code));
    code_put(&mut m, RAM_BASE + 0x2900, &bx_lr());
    m.cpu.pc = RAM_BASE + 0x2900;
    assert_eq!(data(&mut m), entry);
}

// ---- the floating-point state ----

/// Section B3.14, R_LSTF: the NS-Req of a lazy save "is determined by FPCCR.S".
/// Its privilege is by FPCCR.USER of that state (section E2.1.331).
#[test]
fn a_lazy_save_is_made_as_the_code_that_the_state_belongs_to() {
    for (owner, by) in [(false, false), (false, true), (true, false), (true, true)] {
        for user in [false, true] {
            let addr = if owner { SECURE_RAM } else { RAM_BASE + 0x100 };
            let mut m = calls(&vmov_s0(), &vmov_s0());
            fpu_give(&mut m);
            lazy_save(&mut m, addr, owner);
            let user_bit = if user { USER } else { 0 };
            if owner {
                let fpccr = peek(&mut m, FPCCR);
                poke(&mut m, FPCCR, fpccr | user_bit).unwrap();
            } else {
                let fpccr = peek_ns(&mut m, FPCCR);
                poke_ns(&mut m, FPCCR, fpccr | user_bit);
            }
            if !by {
                m.cpu.security_state_change();
                m.cpu.pc = FUNCTION;
            }
            assert_eq!(data(&mut m), words(addr, 17, rights(owner, !user)), "{owner} {by}");
        }
    }
}

/// Sections C2.4.367, VLLDM, and C2.4.368, VLSTM: they access memory as the
/// Secure code that runs them.
#[test]
fn vlstm_and_vlldm_access_memory_as_the_code_that_runs_them() {
    let program = code(thumb_asm!(
        cpu = "cortex-m33",
        ".fpu fpv5-sp-d16
         vlstm r3
         vlldm r3"
    ));
    for user in [false, true] {
        let mut m = calls(&program, &[]);
        fpu_give(&mut m);
        poke(&mut m, FPCCR, ASPEN | S).unwrap();
        (m.cpu.fpca, m.cpu.sfpa) = (true, true);
        unprivileged(&mut m, user);
        m.cpu.r[3] = SECURE_RAM;
        let expected = words(SECURE_RAM, 17, rights(true, !user));
        assert_eq!(data(&mut m), expected);
        m.cpu.sfpa = true;
        assert_eq!(data(&mut m), expected);
    }
}
