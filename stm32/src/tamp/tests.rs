//! TAMP tests, on a whole STM32G071, with the bench of its RTC's tests: the RTC
//! on the LSI, and DBP set.

use microsim_core::Fault;

use super::*;
use crate::pwr::reg::{CR1 as PWR_CR1, SR1 as PWR_SR1};
use crate::pwr::{CR1_RESET as PWR_CR1_RESET, DBP, WUFI};
use crate::rtc::g0_tests::{BDRST, PWR, RCC_BDCR, bench, enable, refused_by, unclocked};
use crate::rtc::tests::{Bench, FAST, RCC_APBENR1, dr, tr};
use crate::rtc::{DR_RESET, reg as rtc_reg};

const TAMP_BASE: u32 = 0x4000_B000;
/// The offsets of the backup registers.
const BACKUP: [u32; 5] = [0x100, 0x104, 0x108, 0x10C, 0x110];

fn refused<T>(what: &'static str) -> Result<T, Fault> {
    refused_by("TAMP", what)
}

fn read(b: &mut Bench, offset: u32) -> Result<u32, Fault> {
    b.mcu.read(TAMP_BASE + offset, Size::Word)
}

fn write(b: &mut Bench, offset: u32, value: u32) -> Result<(), Fault> {
    b.mcu.write(TAMP_BASE + offset, Size::Word, value)
}

fn set(b: &mut Bench, offset: u32, value: u32) {
    write(b, offset, value).unwrap();
}

fn backup(b: &mut Bench) -> [u32; 5] {
    BACKUP.map(|offset| read(b, offset).unwrap())
}

/// Fill the backup registers.
fn fill(b: &mut Bench) {
    for offset in BACKUP {
        set(b, offset, 0xCAFE_0000 | offset);
    }
}

fn filled() -> [u32; 5] {
    BACKUP.map(|offset| 0xCAFE_0000 | offset)
}

/// The calendar one second before its largest value, 99-12-31 23:59:59, with a
/// second every four edges. The edge at which it reaches it.
fn before_the_overflow(b: &mut Bench) -> u64 {
    b.start(FAST, 0, tr(0x23, 0x59, 0x58), dr(0x99, 4, 0x12, 0x31)) + 4
}

/// After an RTC domain reset, the registers read their reset values, whatever
/// was in them.
///
/// RM0444 rev 6 sections 31.6.1 to 31.6.8.
#[test]
fn registers_read_their_reset_values_after_an_rtc_domain_reset() {
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    fill(&mut b);
    b.at(b.edge(overflow));
    set(&mut b, reg::CR1, CR1_RESET & !ITAMP);
    set(&mut b, reg::CR2, 0x0707_0007);
    set(&mut b, reg::FLTCR, 0xFF);
    set(&mut b, reg::IER, ITAMP5);
    // The flag stays as the calendar is set back.
    b.start(FAST, 0, 0, DR_RESET);
    assert!(b.requested());
    b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    b.at(b.mcu.cycles() + 2);
    assert!(!b.requested(), "at once");
    assert_eq!(
        read(&mut b, reg::CR1),
        refused("an access to TAMP while RCC_BDCR's BDRST holds it in reset")
    );
    b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    for register in REGISTERS {
        assert_eq!(read(&mut b, register.offset).ok(), register.reset, "{}", register.name);
    }
}

/// The backup registers keep what is written to them, through a system reset
/// too, and lose it with the RTC domain's reset and at power-on.
///
/// RM0444 rev 6 sections 31.3.4 and 31.6.8.
#[test]
fn the_backup_registers_survive_a_system_reset() {
    let mut b = unclocked();
    fill(&mut b);
    assert_eq!(backup(&mut b), filled());
    for cause in [Reset::External, Reset::Software, Reset::Watchdog] {
        b.mcu.reset(cause).unwrap();
        enable(&mut b);
        assert_eq!(backup(&mut b), filled(), "{cause:?}");
    }
    b.at(b.mcu.cycles() + 10);
    b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
    b.mcu.write(RCC_BDCR, Size::Word, 0).unwrap();
    assert_eq!(backup(&mut b), [0; 5]);
    fill(&mut b);
    b.mcu.reset(Reset::PowerOn).unwrap();
    enable(&mut b);
    assert_eq!(backup(&mut b), [0; 5]);
}

/// The registers keep their settings, through a system reset too.
///
/// RM0444 rev 6 sections 31.6.1 to 31.6.4: "System reset: not affected".
#[test]
fn the_settings_survive_a_system_reset() {
    let mut b = unclocked();
    let settings = [
        (reg::CR1, 0xFFEB_0000),
        (reg::CR2, 0x0503_0005),
        (reg::FLTCR, 0xA5),
        (reg::IER, 0x0034_0004),
    ];
    for (offset, value) in settings {
        set(&mut b, offset, value);
    }
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    for (offset, value) in settings {
        assert_eq!(read(&mut b, offset), Ok(value), "{offset:#x}");
    }
}

/// ITAMP5F rises as the calendar reaches its largest value, and erases the
/// backup registers. They read 0 and take no writes until it is cleared.
///
/// RM0444 rev 6 section 31.6.1, ITAMP5E: "a tamper is generated when the RTC
/// calendar reaches its maximum value, on the 31st of December 99, at
/// 23:59:59." Section 31.6.8: "It is forced to reset value as long as there is
/// at least one internal or external tamper flag being set."
#[test]
fn the_calendars_overflow_erases_the_backup_registers() {
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    fill(&mut b);
    b.at(b.edge(overflow) - 1);
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(0), filled()));
    b.at(b.edge(overflow) + 1);
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(ITAMP5), [0; 5]));
    fill(&mut b);
    assert_eq!(backup(&mut b), [0; 5]);
    set(&mut b, reg::SCR, ITAMP & !ITAMP5);
    assert_eq!(read(&mut b, reg::SR), Ok(ITAMP5), "CITAMP5F alone clears it");
    set(&mut b, reg::SCR, ITAMP5);
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(0), [0; 5]));
    fill(&mut b);
    // The calendar stands still, and a system reset does not repeat the tamper.
    b.at(b.edge(overflow + 20));
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    b.at(b.edge(overflow + 40));
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(0), filled()));
}

/// The overflow is a tamper at whatever pace the calendar counts, and again
/// once it is set back.
///
/// RM0444 rev 6 sections 30.3.4 and 31.6.1.
#[test]
fn the_calendar_can_overflow_again() {
    let mut b = bench();
    for _ in 0..2 {
        // PREDIV_A = 1 and PREDIV_S = 4: a second every ten edges, the first
        // with SS at 4.
        let time = tr(0x23, 0x59, 0x56);
        let overflow = b.start(0x0001_0004, 0, time, dr(0x99, 4, 0x12, 0x31)) + 30;
        b.at(b.edge(overflow) - 1);
        assert_eq!(read(&mut b, reg::SR), Ok(0));
        b.at(b.edge(overflow) + 1);
        assert_eq!(read(&mut b, reg::SR), Ok(ITAMP5));
        set(&mut b, reg::SCR, ITAMP5);
    }
}

/// A calendar that initialisation mode stops, or that firmware sets back, does
/// not overflow.
#[test]
fn a_calendar_stopped_before_its_end_does_not_overflow() {
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    b.at(b.edge(overflow - 3) + 10).enter_init();
    b.at(b.edge(overflow + 10));
    assert_eq!(read(&mut b, reg::SR), Ok(0));
    b.set(rtc_reg::TR, 0).set(rtc_reg::DR, DR_RESET).set(rtc_reg::ICSR, 0);
    b.at(b.edge(overflow + 40));
    assert_eq!(read(&mut b, reg::SR), Ok(0));
}

/// Without ITAMP5E the calendar's overflow is no tamper.
///
/// RM0444 rev 6 section 31.6.1: "0: Internal tamper 5 disabled."
#[test]
fn the_overflow_needs_itamp5e() {
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    fill(&mut b);
    set(&mut b, reg::CR1, CR1_RESET & !ITAMP5);
    b.at(b.edge(overflow + 10));
    assert_eq!((read(&mut b, reg::SR), backup(&mut b)), (Ok(0), filled()));
}

/// ITAMP5F with ITAMP5IE sets ITAMP5MF and requests the interrupt, on the RTC's
/// vector, and drives PWR's internal wake-up line, through a system reset too.
///
/// RM0444 rev 6 table 61, sections 4.4.5 and 31.5.
#[test]
fn itamp5f_requests_the_interrupt_with_itamp5ie() {
    let wufi = |b: &mut Bench| b.mcu.read(PWR + PWR_SR1, Size::Word).unwrap() & WUFI != 0;
    let mut b = bench();
    let overflow = before_the_overflow(&mut b);
    b.at(b.edge(overflow) + 1);
    assert_eq!(read(&mut b, reg::SR), Ok(ITAMP5));
    assert_eq!((read(&mut b, reg::MISR), b.requested(), wufi(&mut b)), (Ok(0), false, false));
    set(&mut b, reg::IER, ITAMP5);
    b.at(b.mcu.cycles() + 2);
    assert_eq!((read(&mut b, reg::MISR), b.requested(), wufi(&mut b)), (Ok(ITAMP5), true, true));
    b.mcu.reset(Reset::External).unwrap();
    enable(&mut b);
    b.at(b.mcu.cycles() + 2);
    assert_eq!((b.requested(), wufi(&mut b)), (true, true));
    set(&mut b, reg::SCR, ITAMP5);
    b.at(b.mcu.cycles() + 2);
    assert_eq!((read(&mut b, reg::MISR), b.requested(), wufi(&mut b)), (Ok(0), false, false));
}

/// A write is refused while PWR_CR1's DBP is clear, and a read is not.
///
/// RM0444 rev 6 section 31.3.3: "DBP bit must be set in order to enable TAMP
/// registers write access." What becomes of the write, it does not say.
#[test]
fn a_write_needs_dbp() {
    let mut b = unclocked();
    fill(&mut b);
    b.mcu.write(PWR + PWR_CR1, Size::Word, PWR_CR1_RESET).unwrap();
    let refusal = refused("a write to TAMP while PWR_CR1's DBP is clear");
    assert_eq!(write(&mut b, reg::BKP0R, 0), refusal);
    assert_eq!(write(&mut b, reg::SCR, ITAMP5), refusal);
    assert_eq!(backup(&mut b), filled());
    b.mcu.write(PWR + PWR_CR1, Size::Word, PWR_CR1_RESET | DBP).unwrap();
    set(&mut b, reg::BKP0R, 0);
}

/// An access without RTCAPBEN, or narrower than a word, is refused.
///
/// RM0444 rev 6 sections 5.4.15 and 31.6.
#[test]
fn an_access_the_manual_rules_out_is_refused() {
    let mut b = unclocked();
    for size in [Size::Byte, Size::Half] {
        let read = b.mcu.read(TAMP_BASE + reg::BKP0R, size);
        assert_eq!(read, refused("an access to TAMP narrower than a word"));
    }
    b.mcu.write(RCC_APBENR1, Size::Word, 1 << 28).unwrap();
    let what = "TAMP with its clock disabled in RCC_APBENR1 (RTCAPBEN)";
    assert_eq!(read(&mut b, reg::CR1), refused(what));
}

/// What the model leaves out, and what the manual rules out, is refused.
///
/// RM0444 rev 6 sections 31.3.4 and 31.6.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = unclocked();
    let inputs = "the tamper inputs (TAMP_CR1 TAMP1E, TAMP2E, TAMP3E)";
    for (offset, value, what) in [
        (reg::CR1, CR1_RESET | 1, inputs),
        (reg::CR1, CR1_RESET | 1 << 2, inputs),
        (reg::CR1, CR1_RESET | 1 << 3, "a reserved bit of TAMP_CR1"),
        (reg::CR1, CR1_RESET & !(1 << 22), "a reserved bit of TAMP_CR1"),
        (reg::CR2, 1 << 3, "a reserved bit of TAMP_CR2"),
        (reg::FLTCR, 1 << 8, "a reserved bit of TAMP_FLTCR"),
        (reg::IER, 1 << 17, "a reserved bit of TAMP_IER"),
        (reg::SCR, 1 << 22, "a reserved bit of TAMP_SCR"),
    ] {
        assert_eq!(write(&mut b, offset, value), refused(what), "{offset:#x} {value:#x}");
    }
    set(&mut b, reg::CR2, 1 << 17);
    let what = "TAMP_IER's TAMPxIE with TAMP_CR2's TAMPxMSK set, which is not allowed";
    set(&mut b, reg::IER, 1);
    assert_eq!(write(&mut b, reg::IER, 1 << 1), refused(what));
}
