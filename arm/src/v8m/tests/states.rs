//! Unit tests of a core with both Security states: the registers and the
//! exceptions that each has, their priorities, and what the attribution units
//! make of its memory accesses.
//!
//! Section numbers are those of DDI 0553B.z.

use super::exceptions::*;
use super::security::*;
use super::*;
use crate::faults::{Fault, Violation};
use crate::nvic::exception::*;
use crate::nvic::{Masks, NMI_LINE};
use crate::v8m::priority::{StateMasks, Target};
use crate::v8m::{Attribute, Idau, Purpose, Security};

const SYST_CSR: u32 = 0xE000_E010;
const SYST_RVR: u32 = 0xE000_E014;
const NVIC_ISER0: u32 = 0xE000_E100;
const NVIC_ICER0: u32 = 0xE000_E180;
const NVIC_ISPR0: u32 = 0xE000_E200;
const NVIC_ICPR0: u32 = 0xE000_E280;
const NVIC_IABR0: u32 = 0xE000_E300;
const NVIC_ITNS0: u32 = 0xE000_E380;
const NVIC_IPR0: u32 = 0xE000_E400;
const AIRCR: u32 = 0xE000_ED0C;
const SCR: u32 = 0xE000_ED10;
const CCR: u32 = 0xE000_ED14;
const SHPR1: u32 = 0xE000_ED18;
const SHPR3: u32 = 0xE000_ED20;
const MMFAR: u32 = 0xE000_ED34;
const MPU_CTRL: u32 = 0xE000_ED94;
const MPU_RNR: u32 = 0xE000_ED98;
const MPU_RBAR: u32 = 0xE000_ED9C;
const MPU_RLAR: u32 = 0xE000_EDA0;
const MPU_MAIR0: u32 = 0xE000_EDC0;
const SAU_CTRL: u32 = 0xE000_EDD0;
const SAU_RNR: u32 = 0xE000_EDD8;
const SAU_RBAR: u32 = 0xE000_EDDC;
const SAU_RLAR: u32 = 0xE000_EDE0;
const SFSR: u32 = 0xE000_EDE4;
const SFAR: u32 = 0xE000_EDE8;
const STIR: u32 = 0xE000_EF00;
const FPCCR: u32 = 0xE000_EF34;
const FPCAR: u32 = 0xE000_EF38;
const FPDSCR: u32 = 0xE000_EF3C;

const KEY: u32 = 0x05FA_0000;
const PRIS: u32 = 1 << 14;
const BFHFNMINS: u32 = 1 << 13;

const INVEP: u32 = 1 << 0;
const AUVIOL: u32 = 1 << 3;
const INVTRAN: u32 = 1 << 4;
const SFARVALID: u32 = 1 << 6;
const SECUREFAULTENA: u32 = 1 << 19;

/// An exception of the Secure state, and one of the Non-secure one.
const fn secure(number: u32) -> Target {
    Target { number, secure: true }
}

const fn non_secure(number: u32) -> Target {
    Target { number, secure: false }
}

/// A machine with both states, in Secure state.
fn secure_machine() -> M33 {
    machine_in(SECURE, &[], &[])
}

/// Have region `number` of the SAU cover `first` to `last`, with the
/// attribute that `flags` gives in SAU_RLAR.
pub(super) fn sau_region(m: &mut M33, number: u32, first: u32, last: u32, flags: u32) {
    poke(m, SAU_RNR, number).unwrap();
    poke(m, SAU_RBAR, first).unwrap();
    poke(m, SAU_RLAR, last & !0x1F | flags).unwrap();
}

/// A machine whose flash at [`FLASH_BASE`] and the first 0x1000 bytes of the
/// RAM are Non-secure, with `main` to run from there in Non-secure state. The
/// rest is Secure, such as the same flash at address 0.
fn non_secure_machine(main: &[u16]) -> M33 {
    let mut m = machine_in(SECURE, main, &[]);
    sau_region(&mut m, 0, FLASH_BASE, FLASH_BASE + 0x7FFF, 1);
    sau_region(&mut m, 1, RAM_BASE, RAM_BASE + 0xFFF, 1);
    poke(&mut m, SAU_CTRL, 1).unwrap();
    m.cpu.config.stop_on_hard_fault = true;
    m.cpu.security_state_change();
    m
}

/// Run `m` in Non-secure state to a fault. Gives it, and SFSR.
fn violation(mut m: M33) -> (ComponentFault, u32, M33) {
    let fault = run_to_fault(&mut m);
    m.cpu.security_state_change();
    let sfsr = peek(&mut m, SFSR);
    (fault, sfsr, m)
}

// ---- registers ----

/// Section D1.2: each state has these registers of its own. Secure software
/// sees the other's at 0xE002_E000 (section B8.3, R_CFPK), and Non-secure
/// software its own at 0xE000_E000.
#[test]
fn each_state_has_registers_of_its_own() {
    for (addr, value) in [
        (SYST_CSR, 6),
        (SYST_RVR, 0x1234),
        (VTOR, 0x0800_0100),
        (SCR, 1 << 1),
        (SCR, 1 << 4),
        (CCR, 0x211),
        (SHPR1, 0x0040_0040),
        (SHPR2, 0x4000_0000),
        (SHPR3, 0x4080_0000),
        (SHCSR, MEMFAULTENA | USGFAULTENA),
        (MMFAR, 0x2000_0004),
        (CPACR, 0x00F0_0000),
        (MPU_CTRL, 5),
        (MPU_RNR, 3),
        (MPU_RBAR, 0x2000_0000),
        (MPU_RLAR, 0x2000_0FE1),
        (MPU_MAIR0, 0x44),
        (FPCAR, 0x2000_0040),
        (FPDSCR, 0x0300_0000),
    ] {
        let mut m = secure_machine();
        if addr == MMFAR {
            poke(&mut m, addr, 0x1111_1110).unwrap();
        }
        let own = peek(&mut m, addr);
        poke_ns(&mut m, addr, value);
        assert_eq!((peek(&mut m, addr), peek_ns(&mut m, addr)), (own, value), "{addr:#x}");
        m.cpu.security_state_change();
        assert_eq!((peek(&mut m, addr), peek_ns(&mut m, addr)), (value, 0), "{addr:#x}");
        m.cpu.security_state_change();
        assert_eq!(peek(&mut m, addr), own, "{addr:#x}");
    }
}

/// Section D1.2.3: PRIGROUP is banked. Sections D1.2.100 and D1.2.230: LSPEN
/// and SLEEPDEEP are not.
#[test]
fn some_registers_have_bits_that_both_states_share() {
    let mut m = secure_machine();
    poke_ns(&mut m, AIRCR, KEY | 5 << 8);
    assert_eq!((peek(&mut m, AIRCR), peek_ns(&mut m, AIRCR)), (0xFA05_0000, 0xFA05_0500));
    poke_ns(&mut m, SCR, 1 << 2);
    assert_eq!(peek(&mut m, SCR), 1 << 2);
    poke_ns(&mut m, FPCCR, 0);
    assert_eq!((peek(&mut m, FPCCR), peek_ns(&mut m, FPCCR)), (1 << 31 | 1 << 2, 0));
}

/// Section B8.3: a byte of a priority register is written through the alias as
/// at the register's own address.
#[test]
fn the_alias_takes_the_sizes_that_the_register_takes() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "strb r0, [r1]\n ldrb r2, [r1]\n ldr r3, [r4]"));
    let mut m = machine_in(SECURE, &main, &[]);
    // PRI_11 of SHPR2.
    m.cpu.r[..5].copy_from_slice(&[0x40, 0xE002_ED1F, 0, 9, SHPR2]);
    run_to(&mut m, MAIN + 2 * main.len() as u32);
    assert_eq!(m.cpu.r[2..4], [0x40, 0]);
    assert_eq!(peek_ns(&mut m, SHPR2), 0x4000_0000);
}

/// Section D1.2.3, SYSRESETREQ: with SYSRESETREQS set, only Secure software
/// can ask for a reset.
#[test]
fn sysresetreqs_keeps_the_non_secure_state_from_a_reset() {
    let mut m = secure_machine();
    assert!(poke_ns(&mut m, AIRCR, KEY | 4).reset);
    poke(&mut m, AIRCR, KEY | 1 << 3).unwrap();
    assert!(!poke_ns(&mut m, AIRCR, KEY | 4).reset);
    assert!(poke(&mut m, AIRCR, KEY | 4 | 1 << 3).unwrap().reset);
}

/// A write through the alias asks the core for a reset, as one of the state's
/// own software does.
#[test]
fn a_reset_can_be_requested_through_the_alias() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "str r0, [r1]"));
    let mut m = machine_in(SECURE, &main, &[]);
    m.cpu.r[..2].copy_from_slice(&[KEY | 4, AIRCR + 0x2_0000]);
    m.step().unwrap();
    assert!(m.cpu.reset_requested);
}

/// Section D1.2.230: with SLEEPDEEPS set, SLEEPDEEP is RAZ/WI from Non-secure
/// state.
#[test]
fn sleepdeeps_keeps_sleepdeep_to_the_secure_state() {
    let mut m = secure_machine();
    poke(&mut m, SCR, 1 << 3 | 1 << 2).unwrap();
    assert_eq!(peek_ns(&mut m, SCR), 0);
    poke_ns(&mut m, SCR, 0);
    assert!(m.cpu.scs.sleep_deep);
    poke(&mut m, SCR, 1 << 3).unwrap();
    poke_ns(&mut m, SCR, 1 << 2);
    assert!(!m.cpu.scs.sleep_deep);
}

/// Section D1.2.100: LSPENS and CLRONRETS set make LSPEN and CLRONRET
/// read-only from Non-secure state, and the bits of the Secure state are
/// RAZ/WI from there.
#[test]
fn fpccr_locks_bits_from_the_non_secure_state() {
    let (lspen, clronret, asp) = (1 << 30, 1 << 28, 1 << 31);
    let mut m = secure_machine();
    poke_ns(&mut m, FPCCR, asp | clronret);
    assert_eq!(peek(&mut m, FPCCR), asp | clronret | 1 << 2);
    poke(&mut m, FPCCR, asp | lspen | 1 << 29 | 1 << 27 | 1 << 2).unwrap();
    poke_ns(&mut m, FPCCR, asp | clronret);
    assert_eq!(peek_ns(&mut m, FPCCR), asp | lspen);
    assert_eq!(peek(&mut m, FPCCR), asp | lspen | 1 << 29 | 1 << 27 | 1 << 2);
}

/// Section D1.2.188 and those of the NVIC's registers: the bits of an interrupt
/// that targets the Secure state are RAZ/WI from the Non-secure one.
#[test]
fn the_non_secure_state_sees_its_own_interrupts_only() {
    let mut m = secure_machine();
    poke(&mut m, NVIC_ITNS0, 0b10).unwrap();
    for (addr, bits) in [(NVIC_ISER0, 0b11), (NVIC_ISPR0, 0b11), (NVIC_IPR0, 0x4040)] {
        poke_ns(&mut m, addr, bits);
        let of_non_secure = if addr == NVIC_IPR0 { 0x4000 } else { 0b10 };
        assert_eq!(peek(&mut m, addr), of_non_secure, "{addr:#x}");
        poke(&mut m, addr, bits).unwrap();
        assert_eq!(peek(&mut m, addr), bits, "{addr:#x}");
        assert_eq!(peek_ns(&mut m, addr), of_non_secure, "{addr:#x}");
    }
    for addr in [NVIC_ICER0, NVIC_ICPR0] {
        poke_ns(&mut m, addr, 0b11);
        assert_eq!((peek(&mut m, addr), peek_ns(&mut m, addr)), (0b01, 0), "{addr:#x}");
    }
    m.cpu.scs.nvic.activate(IRQ0);
    m.cpu.scs.nvic.activate(IRQ0 + 1);
    assert_eq!((peek(&mut m, NVIC_IABR0), peek_ns(&mut m, NVIC_IABR0)), (0b11, 0b10));
    // "RAZ/WI from Non-secure state."
    poke_ns(&mut m, NVIC_ITNS0, u32::MAX);
    assert_eq!((peek(&mut m, NVIC_ITNS0), peek_ns(&mut m, NVIC_ITNS0)), (0b10, 0));
}

/// Section D1.2.239, STIR: an interrupt of the Secure state cannot be pended
/// from the Non-secure one.
#[test]
fn stir_pends_only_what_the_state_sees() {
    let mut m = secure_machine();
    poke(&mut m, NVIC_ITNS0, 0b10).unwrap();
    poke_ns(&mut m, STIR, 0);
    poke_ns(&mut m, STIR, 1);
    assert_eq!(peek(&mut m, NVIC_ISPR0), 0b10);
    poke(&mut m, STIR, 0).unwrap();
    assert_eq!(peek(&mut m, NVIC_ISPR0), 0b11);
}

/// Sections D1.2.126 and D1.2.233: PendSV, SVCall, MemManage, UsageFault and
/// HardFault have a pending and an active bit in each state.
#[test]
fn each_state_has_system_exceptions_of_its_own() {
    let mut m = secure_machine();
    let pendsvset = 1 << 28;
    poke_ns(&mut m, ICSR, pendsvset);
    assert_eq!((peek(&mut m, ICSR) & pendsvset, peek_ns(&mut m, ICSR) & pendsvset), (0, pendsvset));
    // The state bits of each, without BusFault's: SVCALLPENDED,
    // MEMFAULTPENDED, USGFAULTPENDED, SYSTICKACT, PENDSVACT, SVCALLACT,
    // USGFAULTACT and MEMFAULTACT, and HARDFAULTPENDED apart.
    let bits = 1 << 15 | 1 << 13 | 1 << 12 | 1 << 11 | 1 << 10 | 1 << 7 | 1 << 3 | 1;
    let enables = MEMFAULTENA | USGFAULTENA;
    poke_ns(&mut m, SHCSR, bits | enables);
    assert_eq!((peek(&mut m, SHCSR), peek_ns(&mut m, SHCSR)), (0, bits | enables));
    poke_ns(&mut m, SHCSR, 0);
    poke(&mut m, SHCSR, bits | enables | 1 << 21).unwrap();
    assert_eq!((peek(&mut m, SHCSR), peek_ns(&mut m, SHCSR)), (bits | enables | 1 << 21, 0));
}

/// Section D1.2.233: only a write by Secure software through the alias clears
/// HARDFAULTACT, and with BFHFNMINS NMIACT.
#[test]
fn hard_fault_and_nmi_are_made_inactive_through_the_alias() {
    let (hard_fault, nmi) = (1 << 2, 1 << 5);
    let mut m = secure_machine();
    poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
    m.cpu.security_state_change();
    m.cpu.scs.nvic.activate(HARD_FAULT);
    m.cpu.scs.nvic.activate(NMI);
    poke(&mut m, SHCSR, 0).unwrap();
    assert_eq!(peek(&mut m, SHCSR), hard_fault | nmi);
    m.cpu.security_state_change();
    poke(&mut m, SHCSR, 0).unwrap();
    assert_eq!(peek_ns(&mut m, SHCSR), hard_fault | nmi);
    poke_ns(&mut m, SHCSR, hard_fault);
    assert_eq!(peek_ns(&mut m, SHCSR), hard_fault);
    poke_ns(&mut m, SHCSR, 0);
    assert_eq!(peek_ns(&mut m, SHCSR), 0);
}

/// Sections D1.2.3, D1.2.126, D1.2.233 and D1.2.234: while BFHFNMINS is clear,
/// what belongs to NMI, BusFault and HardFault's status is RAZ/WI from the
/// Non-secure state.
#[test]
fn bfhfnmins_shows_bus_fault_and_nmi_to_the_non_secure_state() {
    let bus_fault = BUSFAULTENA | 1 << 14 | 1 << 1;
    for (bfhfnmins, shown) in [(0, false), (BFHFNMINS, true)] {
        let mut m = secure_machine();
        poke(&mut m, AIRCR, KEY | bfhfnmins).unwrap();
        assert_eq!(peek_ns(&mut m, AIRCR), 0xFA05_0000 | bfhfnmins);
        let shown = |bits| if shown { bits } else { 0 };
        poke_ns(&mut m, SHCSR, bus_fault);
        assert_eq!(peek(&mut m, SHCSR), shown(bus_fault));
        poke(&mut m, SHCSR, bus_fault).unwrap();
        assert_eq!(peek(&mut m, SHCSR), bus_fault);
        assert_eq!(peek_ns(&mut m, SHCSR), shown(bus_fault));
        poke(&mut m, SHPR1, 0x4000).unwrap();
        assert_eq!(peek_ns(&mut m, SHPR1), shown(0x4000));
        poke_ns(&mut m, SHPR1, 0x8000);
        assert_eq!(peek(&mut m, SHPR1), if bfhfnmins == 0 { 0x4000 } else { 0x8000 });
        poke(&mut m, BFAR, 0x2000_0000).unwrap();
        assert_eq!(peek_ns(&mut m, BFAR), shown(0x2000_0000));
        poke_ns(&mut m, ICSR, 1 << 31);
        assert_eq!(peek(&mut m, ICSR) >> 31, shown(1));
        poke(&mut m, ICSR, 1 << 31).unwrap();
        assert_eq!(peek_ns(&mut m, ICSR) >> 31, shown(1));
    }
}

/// Section D1.2.3, BFHFNMINS: BFSR and HFSR are one register each, which the
/// Non-secure state sees once BusFault is its own.
#[test]
fn the_status_of_bus_fault_and_hard_fault_goes_with_bfhfnmins() {
    let mut m = secure_machine();
    let masks = StateMasks::default();
    poke(&mut m, SHCSR, BUSFAULTENA).unwrap();
    m.cpu.scs.raise(Fault::PreciseBusError(RAM_BASE), true, masks);
    m.cpu.scs.raise(Fault::Undefined, true, masks);
    let status = PRECISERR | BFARVALID;
    assert_eq!(peek(&mut m, CFSR), status | 1 << 16);
    assert_eq!((peek_ns(&mut m, CFSR), peek_ns(&mut m, HFSR)), (0, 0));
    // BFAR is another register afterwards, so it must not hold an address.
    let what = "AIRCR.BFHFNMINS changed while BFAR holds an address";
    let fault = poke(&mut m, AIRCR, KEY | BFHFNMINS).err();
    assert_eq!(fault, Some(ComponentFault::Unmodelled { what }));
    poke(&mut m, CFSR, BFARVALID).unwrap();
    for (airc, ns) in [(BFHFNMINS, PRECISERR), (0, 0)] {
        poke(&mut m, AIRCR, KEY | airc).unwrap();
        assert_eq!(peek(&mut m, CFSR), PRECISERR | 1 << 16);
        assert_eq!(peek_ns(&mut m, CFSR), ns);
        assert_eq!(peek(&mut m, HFSR), FORCED);
        assert_eq!(peek_ns(&mut m, HFSR), if ns == 0 { 0 } else { FORCED });
        assert_eq!(peek(&mut m, SHCSR), BUSFAULTENA);
    }
    poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
    poke_ns(&mut m, CFSR, u32::MAX);
    poke_ns(&mut m, HFSR, u32::MAX);
    assert_eq!((peek(&mut m, CFSR), peek(&mut m, HFSR)), (1 << 16, 0));
}

/// PM0264 rev 8 section 2.6.3: MMFAR of the Secure state, SFAR and BFAR with
/// BFHFNMINS clear are one register, and MMFAR of the Non-secure state another.
#[test]
fn the_fault_addresses_share_a_register_of_each_state() {
    let mut m = secure_machine();
    let masks = StateMasks::default();
    let addresses = |m: &mut M33| [MMFAR, SFAR, BFAR].map(|addr| peek(m, addr));
    m.cpu.scs.raise(Fault::DataAccess(4), false, masks);
    m.cpu.scs.raise(Fault::Secure(Violation::Access(8)), true, masks);
    assert_eq!((addresses(&mut m), peek_ns(&mut m, MMFAR)), ([8; 3], 4));
    assert_eq!((peek(&mut m, SFSR), peek(&mut m, CFSR)), (AUVIOL | SFARVALID, 0));
    // "This bit can be cleared by other exceptions, such as BusFault" (section
    // D1.2.232, SFARVALID).
    m.cpu.scs.raise(Fault::PreciseBusError(12), true, masks);
    assert_eq!((addresses(&mut m), peek_ns(&mut m, MMFAR)), ([12; 3], 4));
    assert_eq!((peek(&mut m, SFSR), peek(&mut m, CFSR)), (AUVIOL, PRECISERR | BFARVALID));
    m.cpu.scs.raise(Fault::Secure(Violation::Access(16)), false, masks);
    assert_eq!((peek(&mut m, SFSR), peek(&mut m, CFSR)), (AUVIOL | SFARVALID, PRECISERR));
    // One of the Non-secure state leaves SFAR alone.
    m.cpu.scs.raise(Fault::DataAccess(20), false, masks);
    assert_eq!((peek(&mut m, SFSR), peek_ns(&mut m, MMFAR)), (AUVIOL | SFARVALID, 20));
    // SFSR is "read/write-one-to-clear".
    poke(&mut m, SFSR, AUVIOL).unwrap();
    assert_eq!(peek(&mut m, SFSR), SFARVALID);
}

// ---- SysTick ----

/// Section B3.13: with a SysTick for each state, each pends the exception of
/// its own.
#[test]
fn each_state_has_a_systick() {
    let mut m = secure_machine();
    poke_ns(&mut m, SYST_RVR, 9);
    poke_ns(&mut m, SYST_CSR, 7);
    let start = m.cycles();
    let next = m.cpu.next_event().unwrap();
    poke(&mut m, SYST_RVR, 99).unwrap();
    poke(&mut m, SYST_CSR, 7).unwrap();
    assert_eq!(m.cpu.next_event(), Some(next));
    assert!((start..start + 20).contains(&next));
    let pending = |m: &mut M33| {
        [
            m.cpu.scs.read(0xD04, Size::Word, 0, 0),
            m.cpu.scs.non_secure_read(0xD04, Size::Word, 0, 0),
        ]
        .map(|icsr| icsr.unwrap() >> 26 & 1)
    };
    m.cpu.scs.sync(next);
    assert_eq!(pending(&mut m), [0, 1]);
    m.cpu.scs.sync(next + 99);
    assert_eq!(pending(&mut m), [1, 1]);
}

/// Deep sleep stops the clocks of both.
#[test]
fn deep_sleep_stops_both_systicks() {
    let mut m = secure_machine();
    poke_ns(&mut m, SYST_RVR, 9);
    poke_ns(&mut m, SYST_CSR, 7);
    m.cpu.scs.systick_stop(m.cycles());
    assert_eq!(m.cpu.next_event(), None);
    m.cpu.scs.systick_start(1000);
    assert!(m.cpu.next_event().unwrap() > 1000);
}

// ---- priorities ----

/// Section E2.1.120, ExceptionPriority(): with PRIS set, the priorities of the
/// Non-secure state are halved into 0x80 and up. "Negative priorities [...] are
/// not affected".
#[test]
fn pris_restricts_the_priorities_of_the_non_secure_state() {
    let mut m = secure_machine();
    poke(&mut m, NVIC_ITNS0, 0b10).unwrap();
    poke(&mut m, NVIC_IPR0, 0x4040).unwrap();
    poke(&mut m, SHPR2, 0x2000_0000).unwrap();
    poke_ns(&mut m, SHPR2, 0x6000_0000);
    let targets = [
        secure(IRQ0),
        non_secure(IRQ0 + 1),
        secure(SVCALL),
        non_secure(SVCALL),
        secure(HARD_FAULT),
    ];
    let priorities = |m: &M33| targets.map(|target| m.cpu.scs.priority(target));
    assert_eq!(priorities(&m), [0x40, 0x40, 0x20, 0x60, -1]);
    poke(&mut m, AIRCR, KEY | PRIS).unwrap();
    assert_eq!(priorities(&m), [0x40, 0xA0, 0x20, 0xB0, -1]);
    // The same from the other state.
    m.cpu.security_state_change();
    assert_eq!(priorities(&m), [0x40, 0xA0, 0x20, 0xB0, -1]);
}

/// Section E2.1.120: each state groups its priorities by its own PRIGROUP,
/// before PRIS restricts them.
#[test]
fn each_state_has_its_own_priority_grouping() {
    let mut m = secure_machine();
    poke(&mut m, NVIC_ITNS0, 0b10).unwrap();
    poke(&mut m, NVIC_IPR0, 0xF0F0).unwrap();
    poke_ns(&mut m, AIRCR, KEY | 6 << 8);
    let groups = |m: &M33| {
        [secure(IRQ0), non_secure(IRQ0 + 1)].map(|target| m.cpu.scs.group_priority(target))
    };
    assert_eq!(groups(&m), [0xF0, 0x80]);
    poke(&mut m, AIRCR, KEY | PRIS | 5 << 8).unwrap();
    assert_eq!(groups(&m), [0xC0, 0xC0]);
    m.cpu.security_state_change();
    assert_eq!(groups(&m), [0xC0, 0xC0]);
}

/// Section E2.1.120: with BFHFNMINS set, the HardFault of the Secure state has
/// priority -3, above NMI, and the Non-secure one -1.
#[test]
fn bfhfnmins_makes_the_secure_hard_fault_the_most_urgent() {
    let mut m = secure_machine();
    poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
    let targets = [secure(HARD_FAULT), non_secure(NMI), non_secure(HARD_FAULT)];
    assert_eq!(targets.map(|target| m.cpu.scs.priority(target)), [-3, -2, -1]);
    for target in targets.into_iter().rev() {
        m.cpu.scs.set_pending(target);
        assert_eq!(m.cpu.scs.most_urgent_pending(), Some(target));
    }
}

/// Section E2.1.128, ExecutionPriority(): what each mask of each state raises
/// the priority to, with AIRCR's PRIS or BFHFNMINS.
#[test]
fn the_masks_of_both_states_raise_the_execution_priority() {
    let masks = [
        Masks { primask: true, ..Masks::default() },
        Masks { basepri: 0x60, ..Masks::default() },
        Masks { faultmask: true, ..Masks::default() },
    ];
    for (aircr, of_secure, of_non_secure) in [
        (0, [0, 0x60, -1], [0, 0x60, 0]),
        (PRIS, [0, 0x60, -1], [0x80, 0xB0, 0x80]),
        (BFHFNMINS, [0, 0x60, -3], [0, 0x60, -1]),
    ] {
        let mut m = secure_machine();
        poke(&mut m, AIRCR, KEY | aircr).unwrap();
        for state in [true, false] {
            for (i, mask) in masks.into_iter().enumerate() {
                let none = Masks::default();
                let priority = |own, other| m.cpu.scs.execution_priority(StateMasks { own, other });
                let (own, other) =
                    if state { (of_secure, of_non_secure) } else { (of_non_secure, of_secure) };
                assert_eq!(priority(mask, none), own[i], "{aircr:#x} {i}");
                assert_eq!(priority(none, mask), other[i], "{aircr:#x} {i}");
            }
            m.cpu.security_state_change();
        }
        assert_eq!(m.cpu.scs.execution_priority(StateMasks::default()), 256);
    }
}

/// Section E2.1.128: BASEPRI is grouped by the PRIGROUP of its state, and the
/// active exceptions of both states count.
#[test]
fn the_execution_priority_is_that_of_the_most_urgent_group() {
    let mut m = secure_machine();
    poke_ns(&mut m, AIRCR, KEY | 6 << 8);
    let basepri = Masks { basepri: 0xB0, ..Masks::default() };
    let none = Masks::default();
    let priority = |m: &M33, own, other| m.cpu.scs.execution_priority(StateMasks { own, other });
    assert_eq!((priority(&m, basepri, none), priority(&m, none, basepri)), (0xB0, 0x80));
    poke(&mut m, SHPR2, 0x4000_0000).unwrap();
    m.cpu.scs.nvic.activate(SVCALL);
    assert_eq!(priority(&m, basepri, none), 0x40);
    m.cpu.security_state_change();
    assert_eq!(priority(&m, none, none), 0x40);
    m.cpu.scs.nvic.activate(SVCALL);
    assert_eq!(priority(&m, none, none), 0);
}

/// With BFHFNMINS set, the Secure HardFault is taken at priority -1, where the
/// Non-secure one would be a lockup.
#[test]
fn a_secure_hard_fault_is_taken_at_priority_minus_one_with_bfhfnmins() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr faultmask_ns, r0\n udf #0"));
    let mut m = machine_in(SECURE, &main, &[]);
    poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
    m.cpu.r[0] = 1;
    m.step().unwrap();
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, m.cpu.is_secure()), (HARD_FAULT, true));
}

/// Section E2.1.418, UpdateFPCCR(): UFRDY of each state tells whether its
/// UsageFault could have been taken.
#[test]
fn lazy_stacking_records_whether_a_usage_fault_of_each_state_could_be_taken() {
    let main = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vmov s0, r0\n svc #0"));
    let ufrdy = 1 << 10;
    for (own, other) in [(0, ufrdy), (ufrdy, 0)] {
        let mut m = machine_in(SECURE, &main, &[]);
        fpu_permit(&mut m);
        poke(&mut m, SHCSR, own << 8).unwrap();
        poke_ns(&mut m, SHCSR, other << 8);
        poke_ns(&mut m, FPCCR, own | 1 << 30);
        run_to(&mut m, handler(SVCALL));
        assert_eq!((peek(&mut m, FPCCR) & ufrdy, peek_ns(&mut m, FPCCR) & ufrdy), (own, other));
    }
}

/// PRIMASK_NS keeps Secure exceptions from being taken too, unless PRIS
/// restricts it to priority 0x80.
#[test]
fn primask_ns_masks_secure_exceptions_unless_pris_is_set() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr primask_ns, r0\n svc #0"));
    for (aircr, priority, taken) in
        [(0, 0x40, HARD_FAULT), (PRIS, 0x40, SVCALL), (PRIS, 0x80, HARD_FAULT)]
    {
        let mut m = machine_in(SECURE, &main, &[]);
        poke(&mut m, AIRCR, KEY | aircr).unwrap();
        poke(&mut m, SHPR2, priority << 24).unwrap();
        m.cpu.r[0] = 1;
        m.step().unwrap();
        m.step().unwrap();
        assert_eq!(m.cpu.ipsr, taken);
    }
}

/// Section E2.1.53, ComparePriorities(): of two pending exceptions with the
/// same priority and number, the Secure one goes first, and the lower number
/// before that.
#[test]
fn ties_go_to_the_lower_number_and_then_to_the_secure_state() {
    let mut m = secure_machine();
    let scs = &mut m.cpu.scs;
    for target in [non_secure(PENDSV), secure(PENDSV), non_secure(SVCALL)] {
        scs.set_pending(target);
        assert_eq!(scs.most_urgent_pending(), Some(target));
    }
    scs.state_change();
    assert_eq!(scs.most_urgent_pending(), Some(non_secure(SVCALL)));
}

/// Section E2.1.118, ExceptionEnabled(): the Non-secure HardFault is not
/// enabled while BFHFNMINS is clear.
#[test]
fn a_non_secure_hard_fault_is_not_taken_without_bfhfnmins() {
    let mut m = secure_machine();
    poke_ns(&mut m, SHCSR, 1 << 21);
    m.cpu.scs.set_pending(non_secure(HARD_FAULT));
    assert_eq!(m.cpu.scs.most_urgent_pending(), None);
    poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
    assert_eq!(m.cpu.scs.most_urgent_pending(), Some(non_secure(HARD_FAULT)));
}

/// Section E2.1.123, ExceptionTargetsSecure().
#[test]
fn exceptions_target_the_state_that_the_registers_give() {
    let mut m = secure_machine();
    poke(&mut m, NVIC_ITNS0, 0b10).unwrap();
    let targets = |m: &M33, state| {
        [NMI, HARD_FAULT, BUS_FAULT, SECURE_FAULT, DEBUG_MONITOR, USAGE_FAULT, IRQ0, IRQ0 + 1]
            .map(|number| u8::from(m.cpu.scs.targets_secure(number, state)))
    };
    assert_eq!(targets(&m, true), [1, 1, 1, 1, 0, 1, 1, 0]);
    assert_eq!(targets(&m, false), [1, 1, 1, 1, 0, 0, 1, 0]);
    poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
    assert_eq!(targets(&m, true), [0, 1, 0, 1, 0, 1, 1, 0]);
    assert_eq!(targets(&m, false), [0, 0, 0, 1, 0, 0, 1, 0]);
}

/// Section E2.1.78, CreateException(): a fault goes to the state that it is
/// raised for if that enables it, and else escalates to the HardFault, which is
/// the Secure one unless BFHFNMINS is set.
#[test]
fn a_fault_escalates_to_the_hard_fault_of_its_state() {
    let masks = StateMasks::default();
    let mut m = secure_machine();
    poke_ns(&mut m, SHCSR, USGFAULTENA);
    let scs = &mut m.cpu.scs;
    assert_eq!(scs.raise(Fault::Undefined, false, masks), non_secure(USAGE_FAULT));
    assert_eq!(scs.raise(Fault::Undefined, true, masks), secure(HARD_FAULT));
    assert_eq!(scs.raise(Fault::ExecuteNever, false, masks), secure(HARD_FAULT));
    assert_eq!(scs.raise(Fault::Breakpoint, false, masks), secure(HARD_FAULT));
    poke(&mut m, AIRCR, KEY | BFHFNMINS).unwrap();
    let scs = &mut m.cpu.scs;
    assert_eq!(scs.raise(Fault::ExecuteNever, false, masks), non_secure(HARD_FAULT));
    assert_eq!(scs.raise(Fault::Undefined, true, masks), secure(HARD_FAULT));
    let violation = Fault::Secure(Violation::InvalidEntry);
    assert_eq!(scs.raise(violation, false, masks), secure(HARD_FAULT));
    poke(&mut m, SHCSR, SECUREFAULTENA).unwrap();
    assert_eq!(m.cpu.scs.raise(violation, false, masks), secure(SECURE_FAULT));
}

/// Section D1.2.126: VECTPENDING and RETTOBASE are of the exceptions of both
/// states.
#[test]
fn icsr_tells_of_the_exceptions_of_both_states() {
    let mut m = secure_machine();
    let icsr = |m: &mut M33| (peek(m, ICSR) >> 12 & 0x1FF, peek(m, ICSR) >> 11 & 1);
    m.cpu.scs.set_pending(non_secure(PENDSV));
    assert_eq!(icsr(&mut m), (PENDSV, 1));
    m.cpu.scs.nvic.activate(SVCALL);
    assert_eq!(icsr(&mut m), (PENDSV, 1));
    m.cpu.scs.state_change();
    m.cpu.scs.nvic.activate(SVCALL);
    assert_eq!(icsr(&mut m), (PENDSV, 0));
}

/// Section D1.2.230, SEVONPEND: an interrupt that becomes pending is an event
/// if the state that it targets has the bit set.
#[test]
fn sevonpend_is_for_the_interrupts_of_its_state() {
    for (own, other, events) in
        [(0, 0, [false; 3]), (1, 0, [true, false, true]), (0, 1, [false, true, false])]
    {
        let mut m = secure_machine();
        poke(&mut m, SCR, own << 4).unwrap();
        poke_ns(&mut m, SCR, other << 4);
        // Later than SEVONPEND, which counts all the same.
        poke(&mut m, NVIC_ITNS0, 0b10).unwrap();
        let pended = [
            poke(&mut m, NVIC_ISPR0, 0b01).unwrap().event,
            poke(&mut m, NVIC_ISPR0, 0b10).unwrap().event,
            m.cpu.scs.nvic.lines_set(&NMI_ALONE),
        ];
        assert_eq!(pended, events);
        assert_eq!((peek(&mut m, SCR), peek_ns(&mut m, SCR)), (own << 4, other << 4));
    }
}

/// The interrupt lines with only NMI's high.
const NMI_ALONE: [u64; 8] = {
    let mut lines = [0; 8];
    lines[NMI_LINE as usize / 64] = 1 << (NMI_LINE % 64);
    lines
};

/// WFI wakes for an exception that would preempt "if PRIMASK was 0", in either
/// state.
#[test]
fn wfi_wakes_with_primask_of_either_state_set() {
    let main = code(thumb_asm!(cpu = "cortex-m33", "msr primask_ns, r0\n cpsid i\n wfi\n nop"));
    let mut m = machine_in(SECURE, &main, &[]);
    m.cpu.r[0] = 1;
    for _ in 0..3 {
        m.step().unwrap();
    }
    assert!(m.cpu.sleeping() && !m.cpu.has_work());
    m.cpu.scs.set_pending(secure(PENDSV));
    assert!(m.cpu.has_work());
    m.step().unwrap();
    assert_eq!((m.cpu.sleeping(), m.cpu.ipsr), (false, 0));
}

// ---- memory ----

/// TT_RESP of `addr` in Secure state: S, SRVALID and SREGION, and NSRW and NSR.
fn attributes(m: &mut M33, addr: u32) -> (bool, Option<u32>, u32) {
    let tt = code(thumb_asm!(cpu = "cortex-m33", "tt r0, r1"));
    m.load(&[Segment {
        addr: MAIN,
        data: tt.iter().flat_map(|half| half.to_le_bytes()).collect(),
    }])
    .unwrap();
    (m.cpu.pc, m.cpu.r[1]) = (MAIN, addr);
    m.step().unwrap();
    let response = m.cpu.r[0];
    let region = (response >> 17 & 1 != 0).then_some(response >> 8 & 0xFF);
    (response >> 22 & 1 != 0, region, response >> 20 & 3)
}

/// Section E2.1.366, SecurityCheck(): with the SAU on, memory outside its
/// regions is Secure. A region is Non-secure, or Secure and Non-secure
/// callable. An address in several is Secure and in none. Regions are of 32
/// bytes and up.
#[test]
fn the_sau_gives_memory_to_the_non_secure_state() {
    let mut m = secure_machine();
    sau_region(&mut m, 2, 0x2000_0020, 0x2000_005F, 1);
    sau_region(&mut m, 5, 0x2000_0100, 0x2000_01FF, 3);
    sau_region(&mut m, 6, 0x2000_0180, 0x2000_01FF, 1);
    sau_region(&mut m, 7, 0x2000_0300, 0x2000_03FF, 0);
    for addr in [0x2000_0020, 0x2000_0100] {
        assert_eq!(attributes(&mut m, addr), (true, None, 0));
    }
    poke(&mut m, SAU_CTRL, 1).unwrap();
    for (addr, expected) in [
        (0x2000_001F, (true, None, 0)),
        (0x2000_0020, (false, Some(2), 3)),
        (0x2000_005F, (false, Some(2), 3)),
        (0x2000_0060, (true, None, 0)),
        (0x2000_0100, (true, Some(5), 0)),
        (0x2000_0180, (true, None, 0)),
        (0x2000_0300, (true, None, 0)),
    ] {
        assert_eq!(attributes(&mut m, addr), expected, "{addr:#x}");
    }
}

/// Section D1.2.225, ALLNS: with the SAU off, all memory is Non-secure. With it
/// on the bit has no effect. The core's own registers are exempt.
#[test]
fn allns_gives_all_memory_to_the_non_secure_state() {
    for (ctrl, is_secure) in [(0, true), (2, false), (3, true)] {
        let mut m = secure_machine();
        // The program is Secure code all the same, at address 0.
        poke(&mut m, SAU_CTRL, ctrl).unwrap();
        let attribution = |addr| m.cpu.scs.attribution(addr, true).unwrap().non_secure;
        assert_eq!(attribution(RAM_BASE), !is_secure);
        assert!(!attribution(ICSR) && !attribution(ICSR + 0x2_0000));
    }
}

/// Section E2.1.366: "The 0xF0000000 -> 0xFFFFFFFF is always Secure for
/// instruction fetches", and the "Whole 0xExxxxxxx range exempt". What is said
/// of the 32 bytes below them holds for no other, and until the SAU changes.
#[test]
fn a_fetch_is_attributed_by_its_address_the_state_and_the_sau() {
    let mut m = secure_machine();
    poke(&mut m, SAU_CTRL, 2).unwrap();
    let non_secure = |m: &M33, addr| m.cpu.scs.fetch_attribution(addr).unwrap().non_secure;
    assert!(!non_secure(&m, 0xE100_0000));
    m.cpu.security_state_change();
    assert!(non_secure(&m, 0xE100_0000) && !non_secure(&m, 0xF000_0000));
    m.cpu.security_state_change();
    assert!(!non_secure(&m, 0xF000_0000));
    sau_region(&mut m, 0, FLASH_BASE, FLASH_BASE + 0x1F, 1);
    poke(&mut m, SAU_CTRL, 1).unwrap();
    assert!(non_secure(&m, FLASH_BASE + 0x1F) && !non_secure(&m, FLASH_BASE + 0x20));
    assert!(non_secure(&m, FLASH_BASE));
    poke(&mut m, SAU_CTRL, 0).unwrap();
    assert!(!non_secure(&m, FLASH_BASE));
}

/// Section E2.1.366: the IDAU overrides the SAU where it "reports more
/// restrictive attributes", and what it exempts has the state of the core.
#[test]
fn the_idau_can_only_restrict_what_the_sau_says() {
    fn idau(addr: u32, _: Purpose) -> Idau {
        let attribute = match addr >> 28 {
            0 => Attribute::NonSecure,
            1 => Attribute::NonSecureCallable,
            2 => Attribute::Secure,
            _ => Attribute::Exempt,
        };
        Idau { attribute, region: Some((addr >> 28) as u8) }
    }
    let mut m = machine_in(Security::Secure { sau_regions: 8, idau }, &[], &[]);
    // In each 256 MB, a region that is Non-secure and one that is callable.
    for block in 0..4_u32 {
        sau_region(&mut m, 2 * block, block << 28 | 0x100, block << 28 | 0x1FF, 1);
        sau_region(&mut m, 2 * block + 1, block << 28 | 0x200, block << 28 | 0x2FF, 3);
    }
    poke(&mut m, SAU_CTRL, 1).unwrap();
    // Whether each is Non-secure, and callable.
    let expected = [
        [(false, false), (true, false), (false, true)],
        [(false, false), (false, true), (false, true)],
        [(false, false); 3],
        [(false, false); 3],
    ];
    for state in [true, false] {
        for (block, expected) in (0_u32..).zip(expected) {
            for (offset, mut expected) in [0, 0x100, 0x200].into_iter().zip(expected) {
                let found = m.cpu.scs.attribution(block << 28 | offset, state).unwrap();
                expected.0 |= block == 3 && !state;
                assert_eq!((found.non_secure, found.callable), expected);
                assert_eq!(found.idau_region, (block != 3).then_some(block as u8));
            }
        }
        m.cpu.security_state_change();
    }
}

/// RP2350 datasheet f6dffdf503a8, section 10.2.2: a part of its boot ROM is
/// "Non-secure (instruction fetch), Exempt (load/store)", and TT goes by the
/// latter.
#[test]
fn the_idau_can_tell_a_fetch_from_a_load() {
    fn idau(_: u32, purpose: Purpose) -> Idau {
        let attribute = match purpose {
            Purpose::Fetch => Attribute::NonSecure,
            Purpose::Data => Attribute::Exempt,
        };
        Idau { attribute, region: None }
    }
    let mut m = machine_in(Security::Secure { sau_regions: 8, idau }, &[], &[]);
    poke(&mut m, SAU_CTRL, 2).unwrap();
    assert!(m.cpu.scs.fetch_attribution(FLASH_BASE).unwrap().non_secure);
    assert!(!m.cpu.scs.attribution(FLASH_BASE, true).unwrap().non_secure);
}

/// Section D1.2.240: SYST_CALIB.NOREF is 0 if there is a reference clock, which
/// CLKSOURCE of SYST_CSR can choose. Without a model of it, that stops the run.
#[test]
fn a_reference_clock_without_a_model_stops_the_run() {
    let config = Config { systick_divider: None, systick_calib: 0, ..config(Security::Absent) };
    let mut m = machine_with(config, &[]);
    poke(&mut m, SYST_CSR, 5).unwrap();
    assert_eq!(peek(&mut m, SYST_CSR), 5);
    poke(&mut m, SYST_CSR, 0).unwrap();
    assert_eq!(peek(&mut m, SYST_CSR), 0);
    let what = "SysTick's reference clock";
    assert_eq!(poke(&mut m, SYST_CSR, 1), Err(ComponentFault::Unmodelled { what }));
}

/// Section E2.1.419, ValidateAddress(): an access to Secure memory from the
/// Non-secure state raises an AUVIOL SecureFault, with its address in SFAR.
/// Non-secure memory can be accessed from both states.
#[test]
fn the_non_secure_state_cannot_access_secure_memory() {
    let ldr = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    let str = code(thumb_asm!(cpu = "cortex-m33", "str r0, [r1]"));
    let why = "an access to Secure memory from the Non-secure state";
    for main in [&ldr, &str] {
        let mut m = non_secure_machine(main);
        (m.cpu.r[0], m.cpu.r[1]) = (7, RAM_BASE + 0x1000);
        let (fault, sfsr, mut m) = violation(m);
        assert_eq!(fault, ComponentFault::HardFault { pc: MAIN, why });
        assert_eq!((sfsr, peek(&mut m, SFAR)), (AUVIOL | SFARVALID, RAM_BASE + 0x1000));
        assert_eq!((m.cpu.r[0], m.mem.peek(RAM_BASE + 0x1000, Size::Word)), (7, Some(0)));
        for is_secure in [false, true] {
            let mut m = non_secure_machine(main);
            m.cpu.r[1] = RAM_BASE + 0xFFC;
            if is_secure {
                m.cpu.security_state_change();
                // The flash is Secure at address 0.
                m.cpu.pc -= FLASH_BASE;
            }
            m.step().unwrap();
        }
    }
}

/// Section C2.4.99, for one: an LDM reads into no register if a word of it is
/// Secure, and an STM stores the words before that one. The architecture leaves
/// both open (section B3.33).
#[test]
fn an_access_that_ends_in_secure_memory_faults_at_its_first_secure_word() {
    let ldm = code(thumb_asm!(cpu = "cortex-m33", "ldm r4, {r0-r3}"));
    let stm = code(thumb_asm!(cpu = "cortex-m33", "stm r4, {r0-r3}"));
    for (main, stored) in [(ldm, [0, 0]), (stm, [1, 2])] {
        let mut m = non_secure_machine(&main);
        m.cpu.r[..5].copy_from_slice(&[1, 2, 3, 4, RAM_BASE + 0xFF8]);
        let (_, sfsr, mut m) = violation(m);
        assert_eq!((sfsr, peek(&mut m, SFAR)), (AUVIOL | SFARVALID, RAM_BASE + 0x1000));
        assert_eq!(m.cpu.r[..4], [1, 2, 3, 4]);
        let word = |n: u32| m.mem.peek(RAM_BASE + 0xFF8 + 4 * n, Size::Word).unwrap();
        assert_eq!([word(0), word(1), word(2), word(3)], [stored[0], stored[1], 0, 0]);
    }
}

/// Section E2.1.419: a fetch in Secure state from Non-secure memory raises an
/// INVTRAN SecureFault, and one in Non-secure state from Secure memory an
/// INVEP one. SFAR is not set.
#[test]
fn a_fetch_from_memory_of_the_other_state_raises_a_secure_fault() {
    let mut m = non_secure_machine(&[0xBF00]);
    m.step().unwrap();
    m.cpu.pc -= FLASH_BASE;
    let pc = m.cpu.pc;
    let (fault, sfsr, _) = violation(m);
    let why = "a fetch from Secure memory in Non-secure state";
    assert_eq!((fault, sfsr), (ComponentFault::HardFault { pc, why }, INVEP));

    let mut m = non_secure_machine(&[0xBF00]);
    m.cpu.security_state_change();
    let why = "a fetch from Non-secure memory in Secure state";
    assert_eq!(m.step(), Err(ComponentFault::HardFault { pc: MAIN, why }));
    assert_eq!(peek(&mut m, SFSR), INVTRAN);
}

/// Section D1.2.233, SECUREFAULTENA: SecureFault has its own handler once it is
/// enabled.
#[test]
fn an_enabled_secure_fault_is_taken() {
    let mut m = secure_machine();
    // The vector table and the handler are Secure, and so is the stack.
    poke(&mut m, VTOR, 0).unwrap();
    poke(&mut m, SHCSR, SECUREFAULTENA).unwrap();
    sau_region(&mut m, 0, MAIN, MAIN + 0x1F, 1);
    poke(&mut m, SAU_CTRL, 1).unwrap();
    m.step().unwrap();
    assert_eq!((m.cpu.ipsr, m.cpu.pc), (SECURE_FAULT, handler(SECURE_FAULT)));
    assert_eq!((stacked(&m, 6), peek(&mut m, SHCSR)), (MAIN, SECUREFAULTENA | 1 << 4));
}

/// Section E2.1.419: the security of an address is checked after the alignment
/// of an access to Device memory, and before the permissions of the MPU, which
/// is that of the state that makes it.
#[test]
fn an_access_is_checked_for_its_security_before_the_mpu_permits_it() {
    // A region of Device memory that is read-only, of Secure memory.
    let mpu = |m: &mut M33, first: u32| {
        poke(m, MPU_MAIR0, 0).unwrap();
        poke(m, MPU_RBAR, first | 0b110).unwrap();
        poke(m, MPU_RLAR, first + 0xFE1).unwrap();
        poke(m, MPU_CTRL, 5).unwrap();
    };
    let ldr = code(thumb_asm!(cpu = "cortex-m33", "ldr r0, [r1]"));
    let str = code(thumb_asm!(cpu = "cortex-m33", "str r0, [r1]"));
    let of_secure = RAM_BASE + 0x1000;
    for (main, addr, cfsr, sfsr) in [
        (&ldr, of_secure, 0, AUVIOL | SFARVALID),
        (&str, of_secure, 0, AUVIOL | SFARVALID),
        (&ldr, of_secure + 1, UNALIGNED, 0),
        (&str, RAM_BASE, 1 << 7 | 1 << 1, 0),
    ] {
        let mut m = non_secure_machine(main);
        mpu(&mut m, addr & !0x1F);
        m.cpu.r[1] = addr;
        let (_, found, mut m) = violation(m);
        assert_eq!((peek_ns(&mut m, CFSR), found), (cfsr, sfsr), "{addr:#x}");
    }
}

/// Section E2.1.408, TTResp(): TT asks the MPU of the state that runs it, and
/// TTA that of the Non-secure state with its CONTROL.nPRIV, also for
/// unprivileged code.
#[test]
fn tta_asks_the_mpu_of_the_non_secure_state() {
    let main = code(thumb_asm!(
        cpu = "cortex-m33",
        "msr control, r4\n isb\n tt r0, r5\n tta r1, r5\n ttat r2, r5"
    ));
    // Region 1 of the Non-secure MPU, readable by privileged code alone.
    let run = |npriv_ns: u32, npriv: u32| {
        let mut m = machine_in(SECURE, &main, &[]);
        poke_ns(&mut m, MPU_MAIR0, 0x44);
        poke_ns(&mut m, MPU_RNR, 1);
        poke_ns(&mut m, MPU_RBAR, RAM_BASE | 0b100);
        poke_ns(&mut m, MPU_RLAR, RAM_BASE + 0xFE1);
        poke_ns(&mut m, MPU_CTRL, 1);
        sau_region(&mut m, 3, RAM_BASE, RAM_BASE + 0xFFF, 1);
        poke(&mut m, SAU_CTRL, 1).unwrap();
        m.cpu.security_state_change();
        m.cpu.special_register_write(20, npriv_ns);
        m.cpu.security_state_change();
        (m.cpu.r[4], m.cpu.r[5]) = (npriv, RAM_BASE);
        run_to(&mut m, MAIN + 2 * main.len() as u32);
        m.cpu.r[..3].to_vec()
    };
    // SRVALID with region 3, and IRVALID with region 2.
    let security = 1 << 17 | 3 << 8 | 1 << 23 | 2 << 24;
    let (r, rw, nsr, nsrw) = (1 << 18, 1 << 19, 1 << 20, 1 << 21);
    let own = security | r | rw | nsr | nsrw;
    let region = security | 1 << 16 | 1;
    assert_eq!(run(0, 0), [own, region | r | nsr, region]);
    assert_eq!(run(1, 0), [own, region, region]);
    assert_eq!(run(0, 1), [security, region | r | nsr, region]);
}
