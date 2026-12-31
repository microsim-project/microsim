//! Tests of the rights to the RTC and TAMP, on a whole STM32U545.
//!
//! As in `aware_tests`, the core makes Secure accesses at the secure aliases
//! and Non-secure ones outside them, and `poke` and `peek` are a debugger's.
//!
//! RM is RM0456 rev 7.

use microsim_core::Lines;
use microsim_core::peripheral::Reset;
use microsim_core::sim::net::{Drive, Electrical};

use super::aware_tests::{NON_SECURE, RCC, SECURE_USER, USER, bench, clock, open};
use super::tests::Bench;
use super::*;
use crate::gtzc::{RTC as RTC_SOURCE, TAMP as TAMP_SOURCE};
use crate::rtc::reg::*;
use crate::rtc::u5::reg::*;
use crate::rtc::*;
use crate::tamp::u5::{
    BHKLOCK, BKPRWPRIV, BKPWPRIV, CNT1PRIV, CNT1SEC, TAMPPRIV, TAMPSEC, reg as tamp,
};

const RTC: u32 = 0x4600_7800;
const TAMP: u32 = 0x4600_7C00;
const SECURE: u32 = OFFSET;
/// RTC, RTC_S and TAMP, table 186.
const IRQ: u32 = 2;
const IRQ_S: u32 = 3;
const IRQ_TAMP: u32 = 4;
/// RCC_BDCR and RCC_APB3ENR, sections 11.8.49 and 11.8.36.
const BDCR: u32 = 0xF0;
const APB3ENR: u32 = 0xA8;
const BDRST: u32 = 1 << 16;

/// RTC_SECCFGR and RTC_PRIVCFGR, sections 63.6.8 and 63.6.9.
const ALRA: u32 = 1 << 0;
const ALRB: u32 = 1 << 1;
const WUT: u32 = 1 << 2;
const TS: u32 = 1 << 3;
const CAL: u32 = 1 << 13;
const INITIAL: u32 = 1 << 14;
const ALL: u32 = 1 << 15;
const FUNCTIONS: [u32; 6] = [ALRA, ALRB, WUT, TS, CAL, INITIAL];

/// The registers with bits of each function: sections 63.3.4 and 63.3.5, with
/// the places of the fields from sections 63.6.1 to 63.6.25.
const TABLE: &[(u32, &[(u32, u32)])] = &[
    (INITIAL, &[(TR, ALL_BITS), (DR, ALL_BITS), (PRER, ALL_BITS), (ICSR, 0x1F80), (CR, 1 << 6)]),
    (CAL, &[(SHIFTR, ALL_BITS), (CALR, ALL_BITS), (CR, 0b11 << 16 | 1 << 4)]),
    (ALRA, &[(ALRMAR, ALL_BITS), (ALRMASSR, ALL_BITS), (ALRABINR, ALL_BITS)]),
    (ALRA, &[(CR, 1 << 8 | 1 << 27 | 1 << 12 | 1 << 7)]),
    (ALRA, &[(SCR, 1 << 6 | 1), (SR, 1 << 6 | 1), (MISR, 1 << 6 | 1), (SMISR, 1 << 6 | 1)]),
    (ALRB, &[(ALRMBR, ALL_BITS), (ALRMBSSR, ALL_BITS), (ALRBBINR, ALL_BITS)]),
    (ALRB, &[(CR, 1 << 9 | 1 << 28 | 1 << 13)]),
    (ALRB, &[(SCR, 1 << 1), (SR, 1 << 1), (MISR, 1 << 1), (SMISR, 1 << 1)]),
    (WUT, &[(WUTR, ALL_BITS), (CR, 1 << 10 | 1 << 14 | 0b111)]),
    (WUT, &[(SCR, 1 << 2), (SR, 1 << 2), (MISR, 1 << 2), (SMISR, 1 << 2)]),
    (TS, &[(TSTR, ALL_BITS), (TSDR, ALL_BITS), (TSSSR, ALL_BITS)]),
    (TS, &[(CR, 1 << 25 | 1 << 24 | 1 << 11 | 1 << 15 | 1 << 3)]),
    (TS, &[(SCR, 0b111 << 3), (SR, 0b111 << 3), (MISR, 0b111 << 3), (SMISR, 0b111 << 3)]),
];
const ALL_BITS: u32 = u32::MAX;

/// The registers but RTC_SECCFGR, RTC_PRIVCFGR and RTC_WPR.
fn offsets() -> impl Iterator<Item = u32> {
    let others = [SECCFGR, PRIVCFGR, WPR];
    let offsets = u5::REGISTERS.iter().map(|register| register.offset);
    offsets.filter(move |offset| !others.contains(offset))
}

/// The chip with the clocks of the RTC and TAMP and DBP set.
fn clocked(mut b: Bench) -> Bench {
    let old = b.peek(RCC + APB3ENR);
    b.poke(RCC + APB3ENR, old | RTCAPBEN);
    b.poke(0x4602_0828, 1);
    b
}

const RTCAPBEN: u32 = 1 << 21;

/// The same with the RTC on the LSI.
fn rtc() -> Bench {
    let mut b = clocked(bench());
    b.poke(RCC + BDCR, 1 << 26);
    b.pass(300);
    b.poke(RCC + BDCR, 1 << 26 | 0b10 << 8 | 1 << 15);
    b
}

// ---- the RTC ----

/// RM section 63.3.4: what each bit of RTC_SECCFGR keeps for Secure code.
/// INITSEC and CALSEC keep only writes: "These registers and control bits can
/// be read in secure and nonsecure mode."
#[test]
fn rtc_seccfgr_hides_the_bits_of_its_functions() {
    let mut b = clocked(bench());
    for function in FUNCTIONS {
        b.poke(RTC + SECCFGR, function);
        assert_hidden(&b, function, [NON_SECURE, USER], SECURE_USER);
    }
}

/// RM section 63.3.5: RTC_PRIVCFGR keeps the same for privileged code.
#[test]
fn rtc_privcfgr_hides_the_bits_of_its_functions() {
    for mut b in [clocked(bench()), clocked(open())] {
        for function in FUNCTIONS {
            b.poke(RTC + PRIVCFGR, function);
            assert_hidden(&b, function, [SECURE_USER, USER], NON_SECURE);
        }
    }
}

/// Whether the bits of `function`, and no others, are out of reach with the
/// rights `without`, and none with `with`.
#[track_caller]
fn assert_hidden(b: &Bench, function: u32, without: [Rights; 2], with: Rights) {
    for offset in offsets() {
        let rows = TABLE.iter().filter(|(of, _)| *of == function).flat_map(|(_, bits)| *bits);
        let expected = rows.filter(|(at, _)| *at == offset).fold(0, |all, (_, bits)| all | bits);
        let read = if function & (INITIAL | CAL) != 0 { 0 } else { expected };
        for rights in without {
            assert_eq!(b.hidden(Aware::Rtc, offset, rights), expected, "{function:#x} {offset:#x}");
            assert_eq!(b.unread(Aware::Rtc, offset, rights), read, "{function:#x} {offset:#x}");
        }
        assert_eq!(b.hidden(Aware::Rtc, offset, with), 0, "{function:#x} {offset:#x}");
        assert_eq!(b.unread(Aware::Rtc, offset, with), 0, "{function:#x} {offset:#x}");
    }
}

/// RM section 63.3.4, with SEC set: "Reading RTC_SECCFGR, RTC_PRIVCFGR,
/// RTC_MISR, RTC_TR, RTC_DR, RTC_SSR, RTC_PRER and RTC_CALR is always possible
/// in secure and nonsecure modes. All the other RTC registers can be read only
/// in secure mode", as they can be written. Section 63.3.5 has the same of PRIV
/// without RTC_MISR.
#[test]
fn sec_and_priv_leave_some_registers_to_read() {
    let mut b = clocked(bench());
    for (register, rights) in [(SECCFGR, NON_SECURE), (PRIVCFGR, SECURE_USER)] {
        b.poke(RTC + register, ALL);
        for offset in offsets() {
            let is_open = [TR, DR, SSR, PRER, CALR].contains(&offset)
                || offset == MISR && register == SECCFGR;
            let expected = if is_open { 0 } else { ALL_BITS };
            assert_eq!(b.unread(Aware::Rtc, offset, rights), expected, "{offset:#x}");
            assert_eq!(b.hidden(Aware::Rtc, offset, rights), ALL_BITS, "{offset:#x}");
        }
        b.poke(RTC + register, 0);
    }
}

/// RM section 63.3.4: "In case the register has a global protection, excepting
/// RTC_WPR: a notification is generated through a flag/interrupt in the TZIC
/// […]. In case only a few bits of the register are protected (for registers
/// with mixed features such as RTC_CR...), no notification is generated."
#[test]
fn only_a_wholly_protected_register_of_the_rtc_raises_an_event() {
    let mut b = clocked(bench());
    b.poke(RTC + ALRMAR, 0x1234);
    b.poke(RTC + SECCFGR, ALRA | INITIAL);
    assert_eq!(b.load(RTC + ALRMAR), 0);
    b.assert_event(RTC_SOURCE);
    b.store(RTC + ALRMAR, 0);
    b.assert_event(RTC_SOURCE);
    assert_eq!(b.peek(RTC + ALRMAR), 0x1234);
    // RTC_DR is there to read, but not to write.
    assert_eq!(b.load(RTC + DR), DR_RESET);
    b.assert_quiet();
    b.store(RTC + DR, 0);
    b.assert_event(RTC_SOURCE);
    // ALRAIE and ALRBIE.
    b.poke(RTC + CR, ALRAIE);
    b.store(RTC + CR, ALRBIE);
    assert_eq!((b.load(RTC + CR), b.peek(RTC + CR)), (ALRBIE, ALRAIE | ALRBIE));
    b.store(RTC + WPR, 0);
    b.assert_quiet();
    // Nor has a refusal for a lack of privilege one.
    b.poke(RTC + SECCFGR, 0);
    b.poke(RTC + PRIVCFGR, ALRA);
    b.unprivileged();
    assert_eq!(b.load(RTC + ALRMAR), 0);
    b.store(RTC + ALRMAR, 0);
    assert_eq!(b.peek(RTC + ALRMAR), 0x1234);
    b.assert_quiet();
}

/// A write to a register that is out of reach does nothing, not even as one of
/// what the register reads as would: RTC_SHIFTR takes each write as a shift,
/// which the model refuses while the calendar does not count.
#[test]
fn a_refused_write_to_rtc_shiftr_shifts_nothing() {
    for (register, alias) in [(SECCFGR, 0), (PRIVCFGR, SECURE)] {
        let mut b = rtc();
        b.poke(RTC + WPR, KEY1);
        b.poke(RTC + WPR, KEY2);
        assert!(b.mcu.write(RTC + SHIFTR, Size::Word, 0).is_err());
        b.poke(RTC + register, CAL);
        b.unprivileged();
        b.store(RTC + alias + SHIFTR, 0);
    }
}

/// RM section 63.3.4: RTC_SECCFGR "can be written in secure mode only", and
/// section 63.3.5: "ALRASEC in the RTC_SECCFGR can be written only in privilege
/// mode" with ALRAPRIV set.
#[test]
fn rtc_seccfgr_is_for_secure_code_to_write() {
    let mut b = clocked(bench());
    b.store(RTC + SECCFGR, ALRA);
    b.assert_event(RTC_SOURCE);
    assert_eq!(b.load(RTC + SECCFGR), 0);
    b.store(RTC + SECURE + SECCFGR, ALRA | CAL);
    assert_eq!(b.load(RTC + SECCFGR), ALRA | CAL);
    b.store(RTC + PRIVCFGR, WUT);
    b.unprivileged();
    b.store(RTC + SECURE + SECCFGR, ALRB | WUT);
    assert_eq!(b.load(RTC + SECCFGR), ALRB);
    // PRIV keeps them all.
    b.poke(RTC + PRIVCFGR, ALL);
    b.store(RTC + SECURE + SECCFGR, ALRA);
    assert_eq!(b.load(RTC + SECCFGR), ALRB);
    b.assert_quiet();
    // With TrustZone off, nobody writes it.
    let mut b = clocked(open());
    b.store(RTC + SECCFGR, ALRA);
    assert_eq!(b.load(RTC + SECCFGR), 0);
}

/// RM section 63.3.4: "ALRAPRIV in the RTC_PRIVCFGR can be written only in
/// secure mode" with ALRASEC set, and with SEC "Writing the RTC registers is
/// possible only in secure mode". Section 63.6.8: only privileged code writes
/// it.
#[test]
fn rtc_privcfgr_is_for_privileged_code_to_write() {
    let mut b = clocked(bench());
    b.poke(RTC + SECCFGR, ALRA);
    b.store(RTC + PRIVCFGR, ALRA | ALRB);
    assert_eq!(b.load(RTC + PRIVCFGR), ALRB);
    b.store(RTC + SECURE + PRIVCFGR, ALRA);
    assert_eq!(b.load(RTC + PRIVCFGR), ALRA);
    b.assert_quiet();
    b.poke(RTC + SECCFGR, ALL);
    b.store(RTC + PRIVCFGR, 0);
    b.assert_event(RTC_SOURCE);
    assert_eq!(b.load(RTC + PRIVCFGR), ALRA);
    b.assert_quiet();
    b.unprivileged();
    b.store(RTC + SECURE + PRIVCFGR, 0);
    assert_eq!(b.load(RTC + PRIVCFGR), ALRA);
}

/// RM section 63.3.11: the keys for the registers of the initialisation "must
/// be performed with the privilege and security mode defined by PRIV, INITPRIV,
/// SEC, INITSEC", and those for the calibration's by PRIV, CALPRIV, SEC and
/// CALSEC. Another write to RTC_WPR "has no effect and is ignored without any
/// illegal access notification".
#[test]
fn the_keys_of_the_rtc_unlock_what_the_code_may_write() {
    // Whether the registers of each take a Secure write. The model refuses some
    // of these if they do.
    let unlocked = |b: &mut Bench| {
        b.poke(RTC + ICSR, INIT);
        let is_initial = b.peek(RTC + ICSR) & INIT != 0;
        let mut is_taken =
            |register, value| b.mcu.write(RTC + register, Size::Word, value).is_err();
        let [prer, calr, refckon] = [(PRER, 1), (CALR, 1), (CR, REFCKON)]
            .map(|(register, value)| is_taken(register, value));
        assert_eq!((is_initial, calr), (prer, refckon));
        [is_initial, calr]
    };
    let keys = |b: &mut Bench, alias: u32| {
        b.store(RTC + alias + WPR, KEY1);
        b.store(RTC + alias + WPR, KEY2);
    };
    for (protected, expected) in
        [(0, [true; 2]), (INITIAL, [false, true]), (CAL, [true, false]), (ALL, [false; 2])]
    {
        let mut b = rtc();
        b.poke(RTC + SECCFGR, protected);
        keys(&mut b, 0);
        assert_eq!(unlocked(&mut b), expected, "{protected:#x}");
        b.assert_quiet();
        // Secure code unlocks all, and a wrong key locks what it may.
        let mut b = rtc();
        b.poke(RTC + SECCFGR, protected);
        keys(&mut b, SECURE);
        b.store(RTC + WPR, 0);
        assert_eq!(unlocked(&mut b), expected.map(|is_open| !is_open), "{protected:#x}");
        // The same by privilege.
        let mut b = rtc();
        b.poke(RTC + PRIVCFGR, protected);
        b.unprivileged();
        keys(&mut b, SECURE);
        assert_eq!(unlocked(&mut b), expected, "{protected:#x}");
    }
    // A backup domain reset locks both again.
    let mut b = rtc();
    keys(&mut b, 0);
    b.poke(RCC + BDCR, 1 << 26 | BDRST);
    b.poke(RCC + BDCR, 1 << 26 | 0b10 << 8 | 1 << 15);
    assert_eq!(unlocked(&mut b), [false; 2]);
}

/// RM sections 63.4 and 63.6.21 to 63.6.22: the flags of secure functions are
/// in RTC_SMISR and request RTC_S, and the others are in RTC_MISR and request
/// RTC.
#[test]
fn a_secure_function_of_the_rtc_requests_rtc_s() {
    for (secure, is_secure) in [(0, false), (ALRA, false), (WUT, true), (ALL, true)] {
        let mut b = rtc();
        b.poke(RTC + SECCFGR, secure);
        // Each second RTCCLK, twice.
        b.poke(RTC + WUTR, 1);
        b.poke(RTC + CR, WUTE | WUTIE | 0b011);
        b.pass(500);
        assert_eq!(b.lines(), Lines::line(if is_secure { IRQ_S } else { IRQ }), "{secure:#x}");
        let flags = [MISR, SMISR].map(|register| b.load(RTC + SECURE + register));
        assert_eq!(flags, if is_secure { [0, WUTF] } else { [WUTF, 0] }, "{secure:#x}");
        assert_eq!(b.load(RTC + SR), if is_secure { 0 } else { WUTF }, "{secure:#x}");
        b.poke(RTC + CR, 0b011);
        b.store(RTC + SCR, WUTF);
        assert_eq!(b.peek(RTC + SR) & WUTF != 0, is_secure, "{secure:#x}");
        b.store(RTC + SECURE + SCR, WUTF);
        assert_eq!(b.peek(RTC + SR) & WUTF, 0);
    }
}

/// RM sections 63.3.4 and 64.4.5: "protection configuration is not affected by
/// a system reset", and sections 63.6.8, 63.6.9, 64.7.9 and 64.7.10 have a
/// backup domain reset clear it. RCC and DBGMCU go by it at once.
#[test]
fn the_rights_to_the_backup_domain_last_until_its_reset() {
    let registers = [
        (RTC + SECCFGR, ALL),
        (RTC + PRIVCFGR, ALRA),
        (TAMP + tamp::SECCFGR, TAMPSEC),
        (TAMP + tamp::PRIVCFGR, TAMPPRIV),
    ];
    for (register, value) in registers {
        let mut b = clocked(bench());
        b.poke(register, value);
        b.mcu.reset(Reset::External).unwrap();
        clock(&mut b);
        let mut b = clocked(b);
        assert_eq!(b.peek(register), value);
        let is_seccfgr = [RTC + SECCFGR, TAMP + tamp::SECCFGR].contains(&register);
        assert_eq!(b.hidden(Aware::Rcc, APB3ENR, NON_SECURE) & RTCAPBEN != 0, is_seccfgr);
        let is_rtc = register == RTC + SECCFGR;
        assert_eq!(b.unread(Aware::Rtc, CR, NON_SECURE) != 0, is_rtc);
        b.poke(RCC + BDCR, BDRST);
        b.poke(RCC + BDCR, 0);
        assert_eq!(b.peek(register), 0);
        assert_eq!(b.hidden(Aware::Rcc, APB3ENR, NON_SECURE) & RTCAPBEN, 0);
        assert_eq!(b.unread(Aware::Rtc, CR, USER), 0);
        // A power-on reset is one too (section 11.3.3).
        b.poke(register, value);
        b.mcu.reset(Reset::PowerOn).unwrap();
        clock(&mut b);
        assert_eq!(b.hidden(Aware::Rcc, APB3ENR, NON_SECURE) & RTCAPBEN, 0);
        assert_eq!(b.unread(Aware::Rtc, CR, USER), 0);
    }
}

/// RM sections 63.3.4 and 64.4.5: "As soon as at least one function is
/// configured to be secured", the reset and clock control is secure in RCC.
/// Section 11.5.1: "BDRST in RCC_BDCR is secure when at least one function is
/// secure in RTC or TAMP."
#[test]
fn the_clock_of_the_rtc_and_tamp_is_secure_as_a_function_is() {
    let mut b = clocked(bench());
    // RTCAPBEN, RTCAPBSMEN and RTCAPBAMEN, and RTCSEL, RTCEN and BDRST.
    let bits = [(APB3ENR, 1 << 21), (0xD0, 1 << 21), (0xD8, 1 << 21), (BDCR, 0x0001_8300)];
    let hidden = |b: &Bench| bits.map(|(offset, _)| b.hidden(Aware::Rcc, offset, NON_SECURE));
    let before = hidden(&b);
    for (register, value) in [
        (RTC + SECCFGR, ALL),
        (RTC + SECCFGR, WUT),
        (TAMP + tamp::SECCFGR, TAMPSEC),
        (TAMP + tamp::SECCFGR, CNT1SEC),
        (TAMP + tamp::SECCFGR, 1),
        (TAMP + tamp::SECCFGR, 1 << 16),
    ] {
        b.poke(register, value);
        let after = hidden(&b);
        for ((_, bits), (before, after)) in bits.iter().zip(before.iter().zip(after)) {
            assert_eq!(after & !before, *bits, "{register:#x} {value:#x}");
        }
        b.poke(register, 0);
        assert_eq!(hidden(&b), before);
    }
    // BHKLOCK makes nothing secure.
    b.poke(TAMP + tamp::SECCFGR, BHKLOCK);
    assert_eq!(hidden(&b), before);
}

// ---- TAMP ----

/// RM section 64.4.5: with TAMPSEC set, the registers are written "only in
/// secure mode, except for the backup registers and monotonic counters", and
/// "Reading TAMP_SECCFGR, TAMP_PRIVCFGR and TAMP_MISR is always possible". A
/// Non-secure access that is denied raises an event. Section 64.4.7 has the
/// same of TAMPPRIV without TAMP_MISR and the event.
#[test]
fn tampsec_and_tamppriv_close_the_registers_of_tamp() {
    let registers = [
        (tamp::CR2, 1 << 24),
        (tamp::CR3, 1),
        (tamp::FLTCR, 1),
        (tamp::IER, 1),
        (tamp::ERCFGR, 1),
        (tamp::COUNT1R, 0),
        (tamp::BKP0R, 5),
    ];
    for by_privilege in [false, true] {
        let mut b = clocked(bench());
        for (register, value) in registers {
            b.poke(TAMP + register, value);
        }
        let count = b.peek(TAMP + tamp::COUNT1R);
        let bit = if by_privilege {
            b.poke(TAMP + tamp::PRIVCFGR, TAMPPRIV);
            b.unprivileged();
            SECURE
        } else {
            b.poke(TAMP + tamp::SECCFGR, TAMPSEC);
            0
        };
        let at = TAMP + bit;
        for (register, value) in registers {
            let is_open = matches!(register, tamp::COUNT1R | tamp::BKP0R);
            let old = if register == tamp::COUNT1R { count } else { value };
            assert_eq!(b.load(at + register), if is_open { old } else { 0 }, "{register:#x}");
            if is_open || by_privilege {
                b.assert_quiet();
            } else {
                b.assert_event(TAMP_SOURCE);
            }
            b.store(at + register, 0);
            if is_open {
                assert_ne!(b.peek(TAMP + register), old, "{register:#x}");
            } else {
                assert_eq!(b.peek(TAMP + register), old, "{register:#x}");
            }
            if is_open || by_privilege {
                b.assert_quiet();
            } else {
                b.assert_event(TAMP_SOURCE);
            }
        }
        for register in [tamp::SECCFGR, tamp::PRIVCFGR, tamp::MISR] {
            let expected = b.peek(TAMP + register);
            assert_eq!(b.load(at + register), expected);
        }
        b.assert_quiet();
    }
}

/// RM sections 64.4.5 and 64.4.7: with CNT1SEC, TAMP_COUNT1R "can be read and
/// written only in secure mode", and with CNT1PRIV "only in privilege mode".
#[test]
fn the_counter_of_tamp_has_rights_of_its_own() {
    const COUNT: u32 = TAMP + tamp::COUNT1R;
    let mut b = clocked(bench());
    b.store(COUNT, 0);
    assert_eq!(b.load(COUNT), 1);
    b.poke(TAMP + tamp::SECCFGR, CNT1SEC);
    assert_eq!(b.load(COUNT), 0);
    b.assert_event(TAMP_SOURCE);
    b.store(COUNT, 0);
    b.assert_event(TAMP_SOURCE);
    b.store(COUNT + SECURE, 0);
    assert_eq!(b.load(COUNT + SECURE), 2);
    b.poke(TAMP + tamp::PRIVCFGR, CNT1PRIV);
    b.unprivileged();
    assert_eq!(b.load(COUNT + SECURE), 0);
    b.store(COUNT + SECURE, 0);
    assert_eq!(b.peek(COUNT), 2);
    b.assert_quiet();
}

/// RM section 64.4.6 and figure 775: backup registers below BKPRWSEC are read
/// and written by Secure code, those below BKPWSEC written, and the others are
/// open. By section 64.7.10 BKPRWPRIV and BKPWPRIV do the same for privileged
/// code.
#[test]
fn the_backup_registers_have_three_zones() {
    // BKPRWSEC and BKPWSEC, and the first registers of zones 2 and 3.
    for (read, write, [second, third]) in [
        (2, 5, [2, 5]),
        (0, 3, [0, 3]),
        (4, 0, [4, 4]),
        (4, 2, [4, 4]),
        (0, 32, [0, 32]),
        (32, 0, [32, 32]),
    ] {
        for by_privilege in [false, true] {
            let mut b = clocked(bench());
            for x in 0..32 {
                b.poke(TAMP + tamp::BKP0R + 4 * x, 100 + x);
            }
            b.poke(TAMP + tamp::SECCFGR, read | write << 16);
            let mut at = TAMP + tamp::BKP0R;
            if by_privilege {
                b.poke(TAMP + tamp::PRIVCFGR, BKPRWPRIV | BKPWPRIV);
                b.unprivileged();
                at += SECURE;
            }
            for x in 0..32 {
                let (is_read, is_written) = (x >= second, x >= third);
                assert_eq!(b.load(at + 4 * x), if is_read { 100 + x } else { 0 }, "{x}");
                assert_eq!(b.events() == [0; 6], is_read || by_privilege, "{x}");
                b.store(at + 4 * x, 7);
                let expected = if is_written { 7 } else { 100 + x };
                assert_eq!(b.peek(TAMP + tamp::BKP0R + 4 * x), expected, "{x}");
                assert_eq!(b.events() == [0; 6], is_written || by_privilege, "{x}");
            }
        }
    }
}

/// RM section 64.7.10: BKPRWPRIV is about zone 1, and BKPWPRIV about zone 2.
#[test]
fn each_zone_has_its_bit_of_privilege() {
    for (privcfgr, expected) in [(BKPRWPRIV, [0, 7]), (BKPWPRIV, [7, 5])] {
        let mut b = clocked(bench());
        b.poke(TAMP + tamp::SECCFGR, 1 | 2 << 16);
        b.poke(TAMP + tamp::BKP0R + 4, 5);
        b.poke(TAMP + tamp::PRIVCFGR, privcfgr);
        b.unprivileged();
        for x in 0..2 {
            b.store(TAMP + SECURE + tamp::BKP0R + 4 * x, 7);
            let value = b.load(TAMP + SECURE + tamp::BKP0R + 4 * x);
            assert_eq!(value, expected[x as usize], "{privcfgr:#x} {x}");
        }
    }
}

/// RM section 64.7.9: TAMP_SECCFGR "can be written only when the APB access is
/// secure. If TZEN = 0, BKPRWSEC[7:0], BKPWSEC[7:0] and BHKLOCK can be written
/// with nonsecure APB access, and TAMPSEC, CNT1SEC cannot be written", and the
/// zones are open.
#[test]
fn tamp_seccfgr_is_for_secure_code_to_write() {
    let mut b = clocked(bench());
    b.store(TAMP + tamp::SECCFGR, 1);
    b.assert_event(TAMP_SOURCE);
    assert_eq!(b.load(TAMP + tamp::SECCFGR), 0);
    let all = TAMPSEC | CNT1SEC | 3 << 16 | 2;
    b.store(TAMP + SECURE + tamp::SECCFGR, all);
    assert_eq!(b.load(TAMP + tamp::SECCFGR), all);
    b.assert_quiet();
    let mut b = clocked(open());
    b.store(TAMP + tamp::SECCFGR, all);
    assert_eq!(b.load(TAMP + tamp::SECCFGR), 3 << 16 | 2);
    b.store(TAMP + tamp::BKP0R, 9);
    assert_eq!(b.load(TAMP + tamp::BKP0R), 9);
}

/// RM section 64.4.7: CNT1PRIV has CNT1SEC "be written only in privilege mode",
/// BKPWPRIV has "BKPRWSEC and BKPWSEC", and BKPRWPRIV has BHKLOCK.
///
/// BKPRWPRIV has BKPWSEC too in section 64.4.7, but BKPRWSEC in the note to it
/// in section 64.7.9, which the model goes by: zone 1, which BKPRWPRIV is
/// about, ends at BKPRWSEC.
#[test]
fn tamp_privcfgr_keeps_the_bits_of_tamp_seccfgr() {
    let old = CNT1SEC | 3 << 16 | 2;
    for (privcfgr, expected) in [
        (0, BHKLOCK | 5 << 16 | 4),
        (CNT1PRIV, BHKLOCK | CNT1SEC | 5 << 16 | 4),
        (BKPWPRIV, BHKLOCK | 3 << 16 | 2),
        (BKPRWPRIV, 5 << 16 | 2),
        (TAMPPRIV, old),
    ] {
        let mut b = clocked(bench());
        b.poke(TAMP + tamp::SECCFGR, old);
        b.poke(TAMP + tamp::PRIVCFGR, privcfgr);
        b.unprivileged();
        b.store(TAMP + SECURE + tamp::SECCFGR, BHKLOCK | 5 << 16 | 4);
        assert_eq!(b.load(TAMP + tamp::SECCFGR), expected, "{privcfgr:#x}");
    }
}

/// RM section 64.7.10: TAMP_PRIVCFGR "can be written only when the APB access
/// is privileged", and "BKPWPRIV and BKPRWPRIV can be written in secure mode
/// only" with TrustZone on. Section 64.4.5: with CNT1SEC, "CNT1PRIV can be
/// written only in secure mode", and with TAMPSEC all.
#[test]
fn tamp_privcfgr_is_for_privileged_code_to_write() {
    const REGISTER: u32 = TAMP + tamp::PRIVCFGR;
    let all = TAMPPRIV | BKPWPRIV | BKPRWPRIV | CNT1PRIV;
    let mut b = clocked(bench());
    b.store(REGISTER, all);
    assert_eq!(b.load(REGISTER), TAMPPRIV | CNT1PRIV);
    b.store(REGISTER + SECURE, all);
    assert_eq!(b.load(REGISTER), all);
    b.poke(TAMP + tamp::SECCFGR, CNT1SEC);
    b.store(REGISTER, 0);
    assert_eq!(b.load(REGISTER), all & !TAMPPRIV);
    b.assert_quiet();
    b.poke(TAMP + tamp::SECCFGR, TAMPSEC);
    b.store(REGISTER, TAMPPRIV);
    b.assert_event(TAMP_SOURCE);
    assert_eq!(b.load(REGISTER), all & !TAMPPRIV);
    b.unprivileged();
    b.store(REGISTER + SECURE, 0);
    assert_eq!(b.load(REGISTER), all & !TAMPPRIV);
    let mut b = clocked(open());
    b.store(REGISTER, all);
    assert_eq!(b.load(REGISTER), all);
}

/// RM sections 64.7.14 and 64.7.15 have a nonsecure and a secure masked
/// interrupt status register. With TAMPSEC set, the flags are in the second,
/// which only Secure code reads (section 64.4.5).
#[test]
fn a_secure_tamper_is_in_tamp_smisr() {
    // Input 2 is on PA0, which something drives high.
    const TAMP2: u32 = 1 << 1;
    for is_secure in [false, true] {
        let mut b = clocked(bench());
        b.poke(TAMP + tamp::SECCFGR, if is_secure { TAMPSEC } else { 0 });
        let part = b.mcu.sim.component_add("U2", None);
        let rails = b.mcu.rails;
        b.mcu.sim.rails_set(part, rails);
        let net = b.mcu.pad("PA0").unwrap();
        let driver = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
        b.mcu.drive(driver, Drive::Low);
        b.poke(TAMP + tamp::CR2, TAMP2);
        b.poke(TAMP + tamp::CR1, TAMP2);
        b.poke(TAMP + tamp::IER, TAMP2);
        b.pass(1);
        assert_eq!(b.peek(TAMP + tamp::SR), 0);
        b.mcu.drive(driver, Drive::High);
        b.pass(1);
        assert_eq!(b.peek(TAMP + tamp::SR), TAMP2);
        let status = [tamp::MISR, tamp::SMISR].map(|register| b.load(TAMP + SECURE + register));
        assert_eq!(status, if is_secure { [0, TAMP2] } else { [TAMP2, 0] });
        b.assert_quiet();
        assert_eq!(b.load(TAMP + tamp::MISR), status[0]);
        b.assert_quiet();
        assert_eq!(b.load(TAMP + tamp::SMISR), 0);
        if is_secure {
            b.assert_event(TAMP_SOURCE);
        }
        assert_eq!(b.lines(), Lines::line(IRQ_TAMP));
        // Section 64.4.7: with TAMPPRIV, unprivileged code reads neither.
        b.poke(TAMP + tamp::PRIVCFGR, TAMPPRIV);
        b.unprivileged();
        for register in [tamp::MISR, tamp::SMISR] {
            assert_eq!(b.load(TAMP + SECURE + register), 0);
        }
    }
}
