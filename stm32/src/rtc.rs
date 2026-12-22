//! The real-time clock, RTC, as on the STM32C0: RM0490 rev 6 chapter 24.
//!
//! A calendar of sub-seconds, seconds, minutes, hours, week day, date, month
//! and year, in BCD, counted from RTCCLK through two prescalers, with one
//! alarm.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], which work the calendar out from RTCCLK's edges
//! when asked, as the IWDG does its counter, and the function wakes when the
//! alarm matches, to raise ALRAF and the interrupt.
//!
//! RTCCLK is the LSI or the LSE, while RCC_CSR1 selects and enables it (see
//! [`crate::rcc::RtcDomain`]). Every PREDIV_A + 1 edges of it are a tick of
//! ck_apre, which counts the sub-second counter SS down. A tick at SS = 0
//! loads it with PREDIV_S and adds a second to the calendar (section
//! 24.3.4). The calendar knows the length of each month and leap years,
//! every fourth year from 00 (section 24.2), and stops at its largest value,
//! 99-12-31 23:59:59 (section 24.6.2). The week day steps with the date.
//!
//! Setting INIT in RTC_ICSR stops the calendar, and INITF rises at the second
//! RTCCLK edge after the write: then RTC_TR, RTC_DR, RTC_PRER and RTC_CR's
//! FMT take writes. Clearing INIT loads the calendar from RTC_TR and RTC_DR,
//! with SS at PREDIV_S, and it counts again from the fourth RTCCLK edge after
//! the write (section 24.3.7).
// TODO: measure on hardware: the edges at which INITF rises, at which the
// calendar stops after INIT is set (the model: at INITF), and from which it
// counts again; and whether RTC_PRER really needs "two separate write
// accesses" (section 24.6.5), which the model does not ask for.
//!
//! RTC_SSR, RTC_TR and RTC_DR read shadow registers, copied from the
//! calendar at every RTCCLK edge while it counts, each copy setting RSF
//! (sections 24.3.5 and 24.3.8). Reading RTC_SSR or RTC_TR keeps the higher
//! registers as they were until RTC_DR is read. With BYPSHAD they read the
//! calendar itself, and RSF stays clear.
//!
//! In Stop mode the calendar counts and no copy is made. Then "the shadow
//! registers are updated after up to 4 RTCCLK periods" (section 24.3.5), the
//! model: at the fourth edge. Until then they read as before Stop mode, and
//! RSF stays set, unless firmware clears it after the wake-up and waits for
//! it, as section 24.3.8 tells it to.
// TODO: measure on hardware: how often the shadow registers are copied.
// Sections 24.3.5 and 24.3.8 say every RTCCLK cycle, and RTC_CR's BYPSHAD
// "once every two RTCCLK cycles". The model copies at every edge. And at
// which edge after Stop mode the first copy is made.
//!
//! Alarm A compares the fields of RTC_ALRMAR that its MSKx bits do not mask
//! with the calendar, and the low MASKSS bits of RTC_ALRMASSR with SS: at
//! each tick of ck_apre, or at each new second with MASKSS = 0 (section
//! 24.6.14). A match sets ALRAF, and ALRAF with ALRAIE requests the
//! interrupt. That goes to the NVIC directly, and wakes the chip from Stop
//! mode if EXTI_IMR1 unmasks EXTI's line 19 (sections 5.3 and 14.3.2). Stop
//! mode is a fault while the line is masked and the alarm could request its
//! interrupt, and while it does request it without waking the core, which
//! aborts the entry on the chip (table 28, note 2). ALRAWF rises at the second
//! RTCCLK edge after ALRAE is cleared.
// TODO: measure on hardware: when ALRAWF rises, how long after a write RTC_CR
// takes effect ("around 2 RTCCLK clock cycles", section 24.3.7: the model
// takes ALRAE and ALRAIE at once), and how soon CALRAF clears ALRAF (the
// model: at once).
//!
//! The registers that take writes only after the keys 0xCA and 0x53 in
//! RTC_WPR ignore writes without them, as on the chip (section 24.3.7). The
//! RTC is in the RTC domain: a system reset leaves the calendar counting and
//! keeps the registers, but for the shadow registers, INIT, INITF and RSF
//! (section 24.3.9). Only a power-on reset or RCC_CSR1's RTCRST resets it.
//!
//! Not modelled, and a fault: accesses narrower than a word, which section
//! 24.6 rules out, accesses with RTCAPBEN clear or while RTCRST holds the
//! domain in reset, and PCLK below twice RTCCLK (section 24.3.4), or below
//! seven times it for a shadow register (section 24.3.8). So are the
//! timestamp (TSE), smooth calibration (RTC_CALR), shifts (RTC_SHIFTR),
//! reference clock detection (REFCKON), ADD1H and SUB1H, and the outputs
//! (OSEL, COE, OUT2EN). So are a time or date that is not one, writing
//! RTC_TR, RTC_DR, RTC_PRER or FMT outside initialisation mode or the alarm
//! registers while ALRAWF is clear, which the manual rules out, an alarm on
//! the seconds with PREDIV_S below 3 (section 24.3.6), a system reset in
//! initialisation mode, and reading the calendar or enabling the alarm while
//! RTCCLK runs on a calendar not initialised since power-on, whose start the
//! model does not know.
//!
//! The model counts RTCCLK's edges from its oscillator's start, and cannot
//! follow RTCCLK stopping or changing while it waits for them: while the
//! calendar counts, INITF is to rise or ALRAWF. The RTC tells RCC so in
//! [`Shared::rtc_needs_clock`], and RCC refuses such a change of RCC_CSR1.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::{Time, first};

use crate::gate::Gate;
use crate::oscillator::Oscillator;
use crate::rcc::{RtcClock, RtcDomain};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub mod reg {
    pub const TR: u32 = 0x00;
    pub const DR: u32 = 0x04;
    pub const SSR: u32 = 0x08;
    pub const ICSR: u32 = 0x0C;
    pub const PRER: u32 = 0x10;
    pub const CR: u32 = 0x18;
    pub const WPR: u32 = 0x24;
    pub const CALR: u32 = 0x28;
    pub const SHIFTR: u32 = 0x2C;
    pub const TSTR: u32 = 0x30;
    pub const TSDR: u32 = 0x34;
    pub const TSSSR: u32 = 0x38;
    pub const ALRMAR: u32 = 0x40;
    pub const ALRMASSR: u32 = 0x44;
    pub const SR: u32 = 0x50;
    pub const MISR: u32 = 0x54;
    pub const SCR: u32 = 0x5C;
}

/// The bits of RTC_TR, section 24.6.1.
pub const TR_BITS: u32 = 0x007F_7F7F;
/// RTC_TR's PM.
pub const PM: u32 = 1 << 22;
/// The bits of RTC_DR, section 24.6.2.
pub const DR_BITS: u32 = 0x00FF_FF3F;
/// RTC_DR after power-on: Monday, 00-01-01.
pub const DR_RESET: u32 = 0x0000_2101;

// RTC_ICSR, section 24.6.4.
pub const ALRAWF: u32 = 1 << 0;
pub const INITS: u32 = 1 << 4;
pub const RSF: u32 = 1 << 5;
pub const INITF: u32 = 1 << 6;
pub const INIT: u32 = 1 << 7;
/// Bits 2:1, reserved, which read as 1 from power-on, as the read-only write
/// flags of the wakeup timer and alarm B do on RTCs that have them. Writes to
/// them are ignored.
// TODO: measure on hardware: whether writing 0 to them does anything. Section
// 24.6.4 says only "must be kept at reset value".
const ICSR_RESERVED: u32 = 0b110;
pub const ICSR_RESET: u32 = ICSR_RESERVED | ALRAWF;
/// The bits of RTC_ICSR that read as they are: SHPF and RECALPF too.
const ICSR_BITS: u32 = 1 << 16 | INIT | INITF | RSF | INITS | 1 << 3 | ICSR_RESERVED | ALRAWF;

// RTC_PRER, section 24.6.5.
pub const PREDIV_S: u32 = 0x7FFF;
pub const PREDIV_A: u32 = 0x7F << 16;
pub const PRER_RESET: u32 = 0x007F_00FF;

// RTC_CR, section 24.6.6.
pub const TSEDGE: u32 = 1 << 3;
pub const REFCKON: u32 = 1 << 4;
pub const BYPSHAD: u32 = 1 << 5;
pub const FMT: u32 = 1 << 6;
pub const ALRAE: u32 = 1 << 8;
pub const TSE: u32 = 1 << 11;
pub const ALRAIE: u32 = 1 << 12;
pub const TSIE: u32 = 1 << 15;
pub const ADD1H: u32 = 1 << 16;
pub const SUB1H: u32 = 1 << 17;
pub const BKP: u32 = 1 << 18;
pub const COSEL: u32 = 1 << 19;
pub const POL: u32 = 1 << 20;
pub const OSEL: u32 = 0b11 << 21;
pub const COE: u32 = 1 << 23;
pub const TAMPALRM_PU: u32 = 1 << 29;
pub const TAMPALRM_TYPE: u32 = 1 << 30;
pub const OUT2EN: u32 = 1 << 31;
const CR_BITS: u32 = TSEDGE
    | REFCKON
    | BYPSHAD
    | FMT
    | ALRAE
    | TSE
    | ALRAIE
    | TSIE
    | ADD1H
    | SUB1H
    | BKP
    | COSEL
    | POL
    | OSEL
    | COE
    | TAMPALRM_PU
    | TAMPALRM_TYPE
    | OUT2EN;

// RTC_WPR's keys, section 24.3.7.
pub const KEY1: u32 = 0xCA;
pub const KEY2: u32 = 0x53;

// RTC_ALRMAR, section 24.6.13.
pub const MSK1: u32 = 1 << 7;
pub const MSK2: u32 = 1 << 15;
pub const MSK3: u32 = 1 << 23;
pub const WDSEL: u32 = 1 << 30;
pub const MSK4: u32 = 1 << 31;

// RTC_ALRMASSR, section 24.6.14.
pub const MASKSS: u32 = 0xF << 24;
const ALRMASSR_BITS: u32 = MASKSS | 0x7FFF;

// RTC_SR and RTC_SCR, sections 24.6.15 and 24.6.17.
pub const ALRAF: u32 = 1 << 0;
const SCR_BITS: u32 = ALRAF | 1 << 3 | 1 << 4;

/// The RTC's line in EXTI_IMR1. RM0490 rev 6 section 5.3 and table 60.
const EXTI_LINE: u32 = 1 << 19;

/// The registers of the RTC, with their power-on values.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "TR", offset: reg::TR, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(DR_RESET) },
    ModelledRegister { name: "SSR", offset: reg::SSR, reset: Some(0) },
    ModelledRegister { name: "ICSR", offset: reg::ICSR, reset: Some(ICSR_RESET) },
    ModelledRegister { name: "PRER", offset: reg::PRER, reset: Some(PRER_RESET) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "WPR", offset: reg::WPR, reset: Some(0) },
    ModelledRegister { name: "CALR", offset: reg::CALR, reset: Some(0) },
    ModelledRegister { name: "SHIFTR", offset: reg::SHIFTR, reset: Some(0) },
    ModelledRegister { name: "TSTR", offset: reg::TSTR, reset: Some(0) },
    ModelledRegister { name: "TSDR", offset: reg::TSDR, reset: Some(0) },
    ModelledRegister { name: "TSSSR", offset: reg::TSSSR, reset: Some(0) },
    ModelledRegister { name: "ALRMAR", offset: reg::ALRMAR, reset: Some(0) },
    ModelledRegister { name: "ALRMASSR", offset: reg::ALRMASSR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "MISR", offset: reg::MISR, reset: Some(0) },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
];

pub type Rtc = Async<Regs>;

/// Add the RTC.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("the RTC has one interrupt") };
    let regs = Regs::new(description, cx.gate(&description.name), irq);
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Catch up, and raise ALRAF when the alarm matches. Wake for that, after a
/// write, and when the chip's clock changes, which moves the cycle at which
/// an RTCCLK edge falls.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(|regs, bus| {
            let synced = regs.sync(bus);
            regs.publish(bus);
            if let Err(fault) = synced {
                bus.fault(fault);
                return None;
            }
            regs.next_wake(bus)
        });
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

/// The calendar's arithmetic: dates from 00-01-01 to 99-12-31, in seconds.
pub mod calendar {
    /// Seconds in a day.
    pub const DAY: u64 = 86_400;

    /// Section 24.2: "Automatic correction for 28, 29 (leap year), 30, and
    /// 31 days of the month". Every fourth year from 00 is a leap year.
    pub fn days_in_month(year: u32, month: u32) -> u32 {
        match month {
            2 if year.is_multiple_of(4) => 29,
            2 => 28,
            4 | 6 | 9 | 11 => 30,
            _ => 31,
        }
    }

    fn days_in_year(year: u32) -> u64 {
        if year.is_multiple_of(4) { 366 } else { 365 }
    }

    /// The days from 00-01-01 to a date.
    pub fn day(year: u32, month: u32, date: u32) -> u64 {
        let years: u64 = (0..year).map(days_in_year).sum();
        let months: u64 = (1..month).map(|m| u64::from(days_in_month(year, m))).sum();
        years + months + u64::from(date - 1)
    }

    /// The date of a day counted from 00-01-01.
    pub fn date(mut day: u64) -> (u32, u32, u32) {
        let mut year = 0;
        while day >= days_in_year(year) {
            day -= days_in_year(year);
            year += 1;
        }
        let mut month = 1;
        while day >= u64::from(days_in_month(year, month)) {
            day -= u64::from(days_in_month(year, month));
            month += 1;
        }
        (year, month, day as u32 + 1)
    }

    /// The largest value, at which the calendar stops (section 24.6.2: "The
    /// calendar is frozen when reaching the maximum value").
    pub fn max() -> u64 {
        day(99, 12, 31) * DAY + DAY - 1
    }

    /// The week day, 1 for Monday to 7 for Sunday, `days` after `weekday`.
    pub fn weekday_after(weekday: u32, days: u64) -> u32 {
        ((u64::from(weekday) - 1 + days % 7) % 7) as u32 + 1
    }

    /// A BCD byte's value, if its digits are digits.
    fn bcd(byte: u32) -> Option<u32> {
        let (tens, units) = (byte >> 4, byte & 0xF);
        (units <= 9 && tens <= 9).then_some(tens * 10 + units)
    }

    fn to_bcd(value: u32) -> u32 {
        ((value / 10) << 4) | (value % 10)
    }

    /// The hour in 24-hour form of an RTC_TR or RTC_ALRMAR hour field (PM,
    /// HT, HU), in the format FMT gives.
    pub fn hour(field: u32, twelve: bool) -> Option<u32> {
        let pm = field & 0x40 != 0;
        let hour = bcd(field & 0x3F)?;
        match (twelve, pm) {
            (false, false) if hour < 24 => Some(hour),
            (true, _) if (1..=12).contains(&hour) => Some(hour % 12 + if pm { 12 } else { 0 }),
            _ => None,
        }
    }

    /// The hour field of an hour in 24-hour form.
    pub fn hour_field(hour: u32, twelve: bool) -> u32 {
        if !twelve {
            return to_bcd(hour);
        }
        let pm = if hour >= 12 { 0x40 } else { 0 };
        let twelve_hour = match hour % 12 {
            0 => 12,
            h => h,
        };
        pm | to_bcd(twelve_hour)
    }

    /// The calendar, in seconds from 00-01-01 00:00:00, and the week day of
    /// RTC_TR and RTC_DR, if they hold a time and a date.
    pub fn parse(tr: u32, dr: u32, twelve: bool) -> Option<(u64, u32)> {
        let seconds = bcd(tr & 0x7F).filter(|&s| s < 60)?;
        let minutes = bcd(tr >> 8 & 0x7F).filter(|&m| m < 60)?;
        let hours = hour(tr >> 16 & 0x7F, twelve)?;
        let year = bcd(dr >> 16 & 0xFF)?;
        let month = bcd(dr >> 8 & 0x1F).filter(|m| (1..=12).contains(m))?;
        let date = bcd(dr & 0x3F).filter(|&d| d >= 1 && d <= days_in_month(year, month))?;
        let weekday = dr >> 13 & 0b111;
        if weekday == 0 {
            // Section 24.6.2: "000: forbidden".
            return None;
        }
        let time = u64::from(hours * 3600 + minutes * 60 + seconds);
        Some((day(year, month, date) * DAY + time, weekday))
    }

    /// RTC_TR for `time` seconds into a day.
    pub fn time_field(time: u32, twelve: bool) -> u32 {
        let (hours, minutes, seconds) = (time / 3600, time / 60 % 60, time % 60);
        hour_field(hours, twelve) << 16 | to_bcd(minutes) << 8 | to_bcd(seconds)
    }

    /// RTC_DR for day `day` from 00-01-01, a `weekday`.
    pub fn date_field(day: u64, weekday: u32) -> u32 {
        let (year, month, date) = date(day);
        to_bcd(year) << 16 | weekday << 13 | to_bcd(month) << 8 | to_bcd(date)
    }

    /// RTC_TR and RTC_DR for the calendar at `seconds` on week day
    /// `weekday`.
    pub fn encode(seconds: u64, weekday: u32, twelve: bool) -> (u32, u32) {
        let tr = time_field((seconds % DAY) as u32, twelve);
        (tr, date_field(seconds / DAY, weekday))
    }

    /// Whether an alarm field of RTC_ALRMAR, other than the masked ones,
    /// holds a value the calendar can reach.
    pub fn alarm_valid(alrmar: u32, twelve: bool) -> bool {
        let seconds = alrmar & super::MSK1 != 0 || bcd(alrmar & 0x7F).is_some_and(|s| s < 60);
        let minutes = alrmar & super::MSK2 != 0 || bcd(alrmar >> 8 & 0x7F).is_some_and(|m| m < 60);
        let hours = alrmar & super::MSK3 != 0 || hour(alrmar >> 16 & 0x7F, twelve).is_some();
        let day = alrmar & super::MSK4 != 0
            || if alrmar & super::WDSEL != 0 {
                (1..=7).contains(&(alrmar >> 24 & 0xF))
            } else {
                bcd(alrmar >> 24 & 0x3F).is_some_and(|d| (1..=31).contains(&d))
            };
        seconds && minutes && hours && day
    }
}

/// The calendar counter: its value at RTCCLK edge `from`, from which it
/// counts, until edge `until`.
#[derive(Clone, Copy, Debug)]
struct Counter {
    seconds: u64,
    weekday: u32,
    ss: u32,
    /// The edge from which it counts, `None` while it is stopped.
    from: Option<u64>,
    /// The edge at which it stops for initialisation mode, and its seconds,
    /// week day and SS there.
    stop: Option<(u64, (u64, u32, u32))>,
}

/// Initialisation mode, section 24.3.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Init {
    /// INIT is set, and INITF rises at this edge.
    Pending(u64),
    /// INITF is set.
    Ready,
}

/// The write protection's state, section 24.3.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Protection {
    Locked,
    /// 0xCA was written.
    Half,
    Unlocked,
}

/// The registers and the calendar.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    protection: Protection,
    /// The calendar, `None` until it is initialised after power-on.
    counter: Option<Counter>,
    prer: u32,
    cr: u32,
    alrmar: u32,
    alrmassr: u32,
    /// ALRAF, and the cycle at which it rose.
    alraf: Option<u64>,
    /// INIT, and INITF.
    init: Option<Init>,
    /// RTC_TR and RTC_DR as written, and as the shadow registers held them,
    /// in initialisation mode.
    held: (u32, u32),
    /// The shadow registers, RTC_TR, RTC_DR and RTC_SSR, until the next copy.
    shadow: (u32, u32, u32),
    /// The higher shadow registers that reading RTC_SSR or RTC_TR keeps
    /// until RTC_DR is read.
    locked: Option<(u32, u32)>,
    /// The first edge at which a copy sets RSF.
    rsf_from: u64,
    /// RSF was set as the chip went into Stop mode, and stays set until
    /// firmware clears it.
    rsf_kept: bool,
    /// The first edge from which copies replace `shadow`, after a system
    /// reset or Stop mode.
    shadow_from: u64,
    /// The edge from which ALRAWF is set, while ALRAE is clear: 0 once it
    /// is.
    alrawf_from: u64,
    /// The next edge at which the alarm matches.
    alarm: Option<u64>,
    /// A system reset happened, which [`Regs::sync`] completes; and it
    /// happened in initialisation mode.
    reset: Option<bool>,
    /// The last RTC domain reset seen.
    domain_reset_at: Time,
}

impl Regs {
    fn new(description: &PeripheralDescription, gate: Gate, irq: u32) -> Self {
        Regs {
            base: description.base,
            names: Names::new(description),
            gate,
            irq,
            protection: Protection::Locked,
            counter: None,
            prer: PRER_RESET,
            cr: 0,
            alrmar: 0,
            alrmassr: 0,
            alraf: None,
            init: None,
            held: (0, DR_RESET),
            shadow: (0, DR_RESET, 0),
            locked: None,
            rsf_from: u64::MAX,
            rsf_kept: false,
            shadow_from: 0,
            alrawf_from: 0,
            alarm: None,
            reset: None,
            domain_reset_at: Time::ZERO,
        }
    }

    // ---- RTCCLK ----

    fn domain(cx: &BusCx) -> RtcDomain {
        cx.shared::<Shared>().rtc
    }

    /// RTCCLK's oscillator, while it runs and reaches the RTC.
    fn rtcclk<'a>(cx: &'a BusCx) -> Option<&'a Oscillator> {
        let domain = Regs::domain(cx);
        if !domain.enabled || domain.held {
            return None;
        }
        let shared = cx.shared::<Shared>();
        match domain.source? {
            RtcClock::Lsi => Some(&shared.lsi),
            // RCC_CSR1's LSEON runs the LSE, and the RTC does not ask for it.
            RtcClock::Lse => shared.lse.as_ref().filter(|lse| lse.started().is_some()),
            // RCC refuses it.
            RtcClock::Hse => None,
        }
    }

    fn now(cx: &BusCx) -> Time {
        cx.clock.time_of_edge(cx.cycle)
    }

    /// The last RTCCLK edge at or before the cycle being processed.
    fn edge(cx: &BusCx) -> Option<u64> {
        Regs::rtcclk(cx)?.edge_at_or_before(Regs::now(cx))
    }

    /// The first RTCCLK edge after the cycle being processed.
    fn next_edge(cx: &BusCx) -> u64 {
        Regs::edge(cx).map_or(0, |edge| edge + 1)
    }

    fn prediv_a(&self) -> u64 {
        u64::from(self.prer >> 16 & 0x7F) + 1
    }

    fn prediv_s(&self) -> u32 {
        self.prer & PREDIV_S
    }

    fn twelve(&self) -> bool {
        self.cr & FMT != 0
    }

    // ---- the calendar ----

    /// The counter's ticks of ck_apre up to edge `edge`.
    fn ticks(&self, counter: &Counter, edge: u64) -> Option<u64> {
        Some(edge.checked_sub(counter.from?)? / self.prediv_a())
    }

    /// The counter's seconds, week day and SS at RTCCLK edge `edge`.
    fn state_at(&self, counter: &Counter, edge: Option<u64>) -> (u64, u32, u32) {
        match counter.stop {
            Some((stop, state)) if edge.is_some_and(|edge| edge >= stop) => state,
            _ => {
                let ticks = edge.and_then(|edge| self.ticks(counter, edge)).unwrap_or(0);
                self.after(counter, ticks)
            }
        }
    }

    /// The calendar's seconds, week day and SS after `ticks` ticks.
    fn after(&self, counter: &Counter, ticks: u64) -> (u64, u32, u32) {
        let (ss, period) = (u64::from(counter.ss), u64::from(self.prediv_s()) + 1);
        let (added, ss) = if ticks <= ss {
            (0, ss - ticks)
        } else {
            let rest = ticks - ss - 1;
            (1 + rest / period, period - 1 - rest % period)
        };
        let seconds = (counter.seconds + added).min(calendar::max());
        let days = seconds / calendar::DAY - counter.seconds / calendar::DAY;
        (seconds, calendar::weekday_after(counter.weekday, days), ss as u32)
    }

    /// RTC_TR, RTC_DR and RTC_SSR at RTCCLK edge `edge`.
    fn calendar_at(&self, edge: Option<u64>) -> (u32, u32, u32) {
        let Some(counter) = &self.counter else { return (0, DR_RESET, 0) };
        let (seconds, weekday, ss) = self.state_at(counter, edge);
        let (tr, dr) = calendar::encode(seconds, weekday, self.twelve());
        (tr, dr, ss)
    }

    /// The first edge from which copies to the shadow registers are made,
    /// while the calendar counts.
    fn copies_from(&self) -> Option<u64> {
        if self.init.is_some() || self.cr & BYPSHAD != 0 {
            return None;
        }
        self.counter.and_then(|counter| counter.from).map(|from| from.max(self.shadow_from))
    }

    /// The shadow registers at the cycle being processed.
    fn shadow(&self, cx: &BusCx) -> (u32, u32, u32) {
        if self.init.is_some() {
            return (self.held.0, self.held.1, self.shadow.2);
        }
        let copy = self.copies_from().zip(Regs::edge(cx)).filter(|&(from, edge)| edge >= from);
        match copy {
            Some((_, edge)) => self.calendar_at(Some(edge)),
            None => self.shadow,
        }
    }

    fn rsf(&self, cx: &BusCx) -> bool {
        if self.rsf_kept {
            return true;
        }
        let from = self.copies_from().map(|from| from.max(self.rsf_from));
        from.zip(Regs::edge(cx)).is_some_and(|(from, edge)| edge >= from)
    }

    fn initf(&self, cx: &BusCx) -> bool {
        match self.init {
            Some(Init::Ready) => true,
            Some(Init::Pending(at)) => Regs::edge(cx).is_some_and(|edge| edge >= at),
            None => false,
        }
    }

    fn alrawf(&self, cx: &BusCx) -> bool {
        if self.cr & ALRAE != 0 || self.init.is_some() {
            return false;
        }
        self.alrawf_from == 0 || Regs::edge(cx).is_some_and(|edge| edge >= self.alrawf_from)
    }

    /// Section 24.6.4: INITS is set "when the calendar year field is
    /// different from 0".
    fn inits(&self, cx: &BusCx) -> bool {
        self.calendar_at(Regs::edge(cx)).1 >> 16 & 0xFF != 0
    }

    // ---- the alarm ----

    /// Whether the alarm's day field matches RTC_DR `dr`.
    fn alarm_day_matches(&self, dr: u32) -> bool {
        let a = self.alrmar;
        if a & MSK4 != 0 {
            return true;
        }
        if a & WDSEL != 0 { a >> 24 & 0xF == dr >> 13 & 0b111 } else { a >> 24 & 0x3F == dr & 0x3F }
    }

    /// Whether the alarm's time fields match RTC_TR `tr`.
    fn alarm_time_matches(&self, tr: u32) -> bool {
        let a = self.alrmar;
        let field = |mask: u32, shift: u32| a & mask != 0 || (a ^ tr) >> shift & 0x7F == 0;
        field(MSK1, 0) && field(MSK2, 8) && field(MSK3, 16)
    }

    /// The first tick of ck_apre after tick `after` at which the alarm
    /// matches, counting ticks from the counter's start, if it does within
    /// 62 days, which reaches every date RTC_ALRMAR can hold.
    fn next_alarm_tick(&self, counter: &Counter, after: u64) -> Option<u64> {
        let bits = (self.alrmassr & MASKSS) >> 24;
        let mask = (1u32 << bits) - 1;
        let target = self.alrmassr & mask;
        let period = u64::from(self.prediv_s()) + 1;
        let ss0 = u64::from(counter.ss);
        // The first tick of second `k` of the counter, which tick ss0 + 1
        // begins: SS is ss0 at the start, and after each tick one less,
        // until a tick at 0 loads PREDIV_S and starts a second.
        let begin = |k: u64| if k == 0 { 1 } else { ss0 + 1 + (k - 1) * period };
        let first = after + 1;
        let mut k = if first <= ss0 { 0 } else { 1 + (first - ss0 - 1) / period };
        let last = k + 62 * calendar::DAY;
        let twelve = self.twelve();
        while k <= last {
            let seconds = counter.seconds + k;
            if seconds > calendar::max() {
                return None;
            }
            let day = seconds / calendar::DAY;
            let days = day - counter.seconds / calendar::DAY;
            let weekday = calendar::weekday_after(counter.weekday, days);
            if !self.alarm_day_matches(calendar::date_field(day, weekday)) {
                // The next day's first second.
                k += calendar::DAY - seconds % calendar::DAY;
                continue;
            }
            let tr = calendar::time_field((seconds % calendar::DAY) as u32, twelve);
            if self.alarm_time_matches(tr) {
                if bits == 0 {
                    // Section 24.6.14: "The alarm is set when the seconds
                    // unit is incremented".
                    if k >= 1 && begin(k) >= first {
                        return Some(begin(k));
                    }
                } else {
                    // The ticks of second k, and SS at the first of them.
                    let (low, high) = (begin(k).max(first), begin(k + 1) - 1);
                    if low <= high {
                        let ss = if k == 0 { ss0 - low } else { period - 1 - (low - begin(k)) };
                        let ss = ss as u32;
                        let mut value = (ss & !mask) | target;
                        if value > ss {
                            value = value.checked_sub(mask + 1).unwrap_or(u32::MAX);
                        }
                        if value <= ss && u64::from(ss - value) <= high - low {
                            return Some(low + u64::from(ss - value));
                        }
                    }
                }
            }
            k += 1;
        }
        None
    }

    /// Schedule the alarm from after edge `after`.
    fn schedule_alarm(&mut self, after: Option<u64>) {
        self.alarm = None;
        if self.cr & ALRAE == 0 || self.init.is_some() {
            return;
        }
        let Some(counter) = self.counter else { return };
        let Some(from) = counter.from else { return };
        let a = self.prediv_a();
        let after_tick = after.map_or(0, |edge| edge.saturating_sub(from) / a);
        let tick = self.next_alarm_tick(&counter, after_tick);
        self.alarm = tick.map(|tick| from + tick * a);
    }

    // ---- catching up ----

    /// Catch up with RCC, the resets, the clocks and the alarm.
    fn sync(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let domain = Regs::domain(cx);
        if domain.reset_at != self.domain_reset_at {
            // RTCRST, or a power-on reset: section 6.1.3.
            *self = Regs { domain_reset_at: domain.reset_at, ..self.power_on() };
        }
        if self.reset == Some(true) {
            return Err(PeripheralFault::Unmodelled {
                what: "a system reset while the RTC is in initialisation mode",
            });
        }
        if self.reset.take().is_some() {
            let reset = cx.last_reset().map_or(0, |(_, cycle)| cycle);
            let time = cx.clock.time_of_edge(reset);
            let edge = Regs::rtcclk(cx).and_then(|clock| clock.edge_at_or_after(time));
            self.rsf_from = edge.unwrap_or(0);
            self.shadow_from = self.rsf_from;
        }
        self.settle(cx);
        if let Some(clock) = Regs::rtcclk(cx)
            && Regs::pclk(cx) < 2 * clock.hz()
        {
            return Err(PeripheralFault::Unmodelled {
                what: "PCLK below twice RTCCLK, which section 24.3.4 rules out",
            });
        }
        if let Some(alarm) = self.alarm
            && let Some(time) = Regs::rtcclk(cx).and_then(|clock| clock.edge(alarm))
            && time <= Regs::now(cx)
        {
            self.alraf = Some(cx.clock.edge_at_or_after(time));
            self.schedule_alarm(Some(alarm));
        }
        Ok(())
    }

    fn pclk(cx: &BusCx) -> u64 {
        let clocks = &cx.shared::<Shared>().clocks;
        clocks.hclk() / clocks.apb_divider()
    }

    /// Fix what RTCCLK's edges have decided by now, INITF, a stop for
    /// initialisation mode and ALRAWF, so that it no longer needs them.
    fn settle(&mut self, cx: &BusCx) {
        let Some(edge) = Regs::edge(cx) else { return };
        if let Some(Init::Pending(at)) = self.init
            && edge >= at
        {
            self.init = Some(Init::Ready);
        }
        if let Some(counter) = &mut self.counter
            && let Some((stop, (seconds, weekday, ss))) = counter.stop
            && edge >= stop
        {
            *counter = Counter { seconds, weekday, ss, from: None, stop: None };
        }
        if edge >= self.alrawf_from {
            self.alrawf_from = 0;
        }
    }

    /// Whether the RTC still needs RTCCLK's edges, which RCC_CSR1 may then
    /// not stop or change: while the calendar counts or stops, INITF is to
    /// rise, or ALRAWF.
    fn needs_rtcclk(&self) -> bool {
        self.counter.is_some_and(|counter| counter.from.is_some())
            || matches!(self.init, Some(Init::Pending(_)))
            || (self.alrawf_from != 0 && self.cr & ALRAE == 0)
    }

    /// The chip goes into Stop mode, where no copies are made.
    fn stop(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let standby = cx.shared::<Shared>().standby.is_some();
        if self.cr & ALRAIE != 0 {
            if !standby && self.cr & ALRAE != 0 && cx.shared::<Shared>().exti_lines & EXTI_LINE == 0
            {
                return Err(PeripheralFault::Unmodelled {
                    what: "Stop mode with the alarm on and its line 19 masked in EXTI_IMR1, so \
                           that it does not wake the chip",
                });
            }
            if self.alraf.is_some() {
                return Err(PeripheralFault::Unmodelled {
                    what: "Stop, Standby or Shutdown mode with ALRAF and ALRAIE set, which aborts \
                           the entry",
                });
            }
        }
        self.rsf_kept = self.rsf(cx);
        self.shadow = self.shadow(cx);
        self.shadow_from = u64::MAX;
        Ok(())
    }

    /// Tell RCC whether the RTC needs RTCCLK.
    fn publish(&self, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().rtc_needs_clock = self.needs_rtcclk();
    }

    /// These registers as after power-on.
    fn power_on(&self) -> Regs {
        let mut regs = self.clone();
        regs.protection = Protection::Locked;
        regs.counter = None;
        regs.prer = PRER_RESET;
        regs.cr = 0;
        regs.alrmar = 0;
        regs.alrmassr = 0;
        regs.alraf = None;
        regs.init = None;
        regs.held = (0, DR_RESET);
        regs.shadow = (0, DR_RESET, 0);
        regs.locked = None;
        regs.rsf_from = u64::MAX;
        regs.rsf_kept = false;
        regs.shadow_from = 0;
        regs.alrawf_from = 0;
        regs.alarm = None;
        regs.reset = None;
        regs
    }

    /// The cycle at which the alarm matches next, or at which an edge the
    /// RTC waits for settles something (see [`Regs::settle`]), so that RCC
    /// learns it no longer needs RTCCLK.
    fn next_wake(&self, cx: &BusCx) -> Option<u64> {
        let clock = Regs::rtcclk(cx)?;
        let stop = self.counter.and_then(|counter| counter.stop).map(|(stop, _)| stop);
        let initf = match self.init {
            Some(Init::Pending(at)) => Some(at),
            _ => None,
        };
        let alrawf = (self.alrawf_from != 0).then_some(self.alrawf_from);
        let edge = [self.alarm, stop, initf, alrawf].into_iter().flatten().min()?;
        Some(cx.clock.edge_at_or_after(clock.edge(edge)?))
    }

    pub fn interrupts(&self, cycle: u64) -> u64 {
        let raised = self.alraf.is_some_and(|at| at <= cycle);
        if raised && self.cr & ALRAIE != 0 { 1 << self.irq } else { 0 }
    }

    // ---- registers ----

    fn check(&self, size: Size, cx: &BusCx) -> Result<(), PeripheralFault> {
        if !cx.shared::<Shared>().gates.is_on(self.gate) {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC with its clock disabled in RCC_APBENR1 (RTCAPBEN)",
            });
        }
        if Regs::domain(cx).held {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the RTC while RCC_CSR1's RTCRST holds it in reset",
            });
        }
        if size != Size::Word {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the RTC narrower than a word",
            });
        }
        Ok(())
    }

    /// Refuse to read the calendar of an RTC whose start is unknown.
    fn check_placed(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.counter.is_none() && Regs::rtcclk(cx).is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "the calendar of an RTC not initialised since power-on, while RTCCLK runs",
            });
        }
        Ok(())
    }

    /// Read RTC_TR, RTC_DR or RTC_SSR.
    fn read_calendar(&mut self, offset: u32, cx: &BusCx) -> Result<u32, PeripheralFault> {
        self.check_placed(cx)?;
        if self.cr & BYPSHAD != 0 {
            let (tr, dr, ss) = self.calendar_at(Regs::edge(cx));
            return Ok(match offset {
                reg::TR => tr,
                reg::DR => dr,
                _ => ss,
            });
        }
        if let Some(clock) = Regs::rtcclk(cx)
            && Regs::pclk(cx) < 7 * clock.hz()
        {
            return Err(PeripheralFault::Unmodelled {
                what: "reading the RTC's shadow registers with PCLK below seven times \
                           RTCCLK, which section 24.3.8 rules out",
            });
        }
        let (tr, dr, ss) = self.shadow(cx);
        Ok(match offset {
            reg::SSR => {
                self.locked = Some((tr, dr));
                ss
            }
            reg::TR => {
                let (tr, dr) = self.locked.unwrap_or((tr, dr));
                self.locked = Some((tr, dr));
                tr
            }
            _ => self.locked.take().map_or(dr, |(_, dr)| dr),
        })
    }

    fn icsr(&self, cx: &BusCx) -> u32 {
        let flag = |on: bool, bit: u32| if on { bit } else { 0 };
        ICSR_RESERVED
            | flag(self.init.is_some(), INIT)
            | flag(self.initf(cx), INITF)
            | flag(self.rsf(cx), RSF)
            | flag(self.inits(cx), INITS)
            | flag(self.alrawf(cx), ALRAWF)
    }

    fn read_register(
        &mut self,
        addr: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx)?;
        let offset = addr - self.base;
        Ok(match offset {
            reg::TR | reg::DR | reg::SSR => self.read_calendar(offset, cx)?,
            reg::ICSR => self.icsr(cx),
            reg::PRER => self.prer,
            reg::CR => self.cr,
            reg::ALRMAR => self.alrmar,
            reg::ALRMASSR => self.alrmassr,
            reg::SR => u32::from(self.alraf.is_some()),
            reg::MISR => u32::from(self.alraf.is_some() && self.cr & ALRAIE != 0),
            // Write-only, or never set: no timestamp is taken.
            reg::WPR | reg::CALR | reg::SHIFTR | reg::TSTR | reg::TSDR | reg::TSSSR | reg::SCR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write_wpr(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !0xFF != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of RTC_WPR" });
        }
        // Section 24.3.7: "Writing a wrong key reactivates the write
        // protection."
        self.protection = match (self.protection, value) {
            (_, KEY1) => Protection::Half,
            (Protection::Half, KEY2) => Protection::Unlocked,
            _ => Protection::Locked,
        };
        Ok(())
    }

    fn write_icsr(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if value & !ICSR_BITS != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of RTC_ICSR" });
        }
        // RSF is rc_w0: writing 0 clears it until the next copy.
        if value & RSF == 0 {
            self.rsf_kept = false;
            self.rsf_from = Regs::next_edge(cx);
        }
        match (self.init.is_some(), value & INIT != 0) {
            (false, true) => self.enter_init(cx)?,
            (true, false) => self.leave_init(cx)?,
            _ => {}
        }
        Ok(())
    }

    fn enter_init(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if Regs::rtcclk(cx).is_none() {
            return Err(PeripheralFault::Unmodelled {
                what: "the RTC's initialisation mode without RTCCLK in RCC_CSR1",
            });
        }
        let (tr, dr, ss) = self.shadow(cx);
        self.held = (tr, dr);
        self.shadow = (tr, dr, ss);
        self.locked = None;
        self.rsf_kept = false;
        // INITF rises at the second edge after the write, and the
        // calendar stops there.
        let initf = Regs::next_edge(cx) + 1;
        self.init = Some(Init::Pending(initf));
        if let Some(counter) = self.counter
            && counter.from.is_some()
        {
            let state = self.state_at(&counter, Some(initf));
            self.counter = Some(Counter { stop: Some((initf, state)), ..counter });
        }
        self.alarm = None;
        Ok(())
    }

    fn leave_init(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if !self.initf(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing RTC_ICSR's INIT before INITF is set",
            });
        }
        if Regs::rtcclk(cx).is_none() {
            return Err(PeripheralFault::Unmodelled {
                what: "leaving the RTC's initialisation mode without RTCCLK in RCC_CSR1",
            });
        }
        let (tr, dr) = self.held;
        let Some((seconds, weekday)) = calendar::parse(tr, dr, self.twelve()) else {
            return Err(PeripheralFault::Unmodelled {
                what: "RTC_TR and RTC_DR not holding a time and a date in the format FMT gives",
            });
        };
        // Counting starts again at the fourth edge after the write.
        let from = Regs::next_edge(cx) + 3;
        self.counter =
            Some(Counter { seconds, weekday, ss: self.prediv_s(), from: Some(from), stop: None });
        self.init = None;
        self.shadow = (tr, dr, self.prediv_s());
        self.rsf_from = from;
        self.check_alarm()?;
        self.schedule_alarm(Some(from));
        Ok(())
    }

    /// Refuse an alarm the model would get wrong.
    fn check_alarm(&self) -> Result<(), PeripheralFault> {
        if self.cr & ALRAE == 0 {
            return Ok(());
        }
        if !calendar::alarm_valid(self.alrmar, self.twelve()) {
            return Err(PeripheralFault::Unmodelled {
                what: "an alarm in RTC_ALRMAR that is not a time or day in the format FMT gives",
            });
        }
        if self.alrmar & MSK1 == 0 && self.prediv_s() < 3 {
            return Err(PeripheralFault::Unmodelled {
                what: "an alarm on the seconds with PREDIV_S below 3, which section 24.3.6 \
                       rules out",
            });
        }
        Ok(())
    }

    fn write_cr(&mut self, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        if value & !CR_BITS != 0 {
            return refuse("a reserved bit of RTC_CR");
        }
        if value & (OSEL | COE | OUT2EN) != 0 {
            return refuse("the RTC's outputs (RTC_CR OSEL, COE, OUT2EN)");
        }
        if value & TSE != 0 {
            return refuse("the RTC's timestamp (RTC_CR TSE)");
        }
        if value & REFCKON != 0 {
            return refuse("the RTC's reference clock detection (RTC_CR REFCKON)");
        }
        if value & (ADD1H | SUB1H) != 0 {
            return refuse("adding or subtracting an hour (RTC_CR ADD1H, SUB1H)");
        }
        if (value ^ self.cr) & FMT != 0 && !self.initf(cx) {
            return refuse("a change of RTC_CR's FMT outside initialisation mode");
        }
        let old = self.cr;
        self.cr = value;
        if (old ^ value) & BYPSHAD != 0 {
            self.locked = None;
            self.rsf_kept = false;
            if value & BYPSHAD == 0 {
                self.rsf_from = Regs::next_edge(cx);
            }
        }
        match (old & ALRAE != 0, value & ALRAE != 0) {
            (true, false) => {
                self.alarm = None;
                self.alrawf_from = Regs::next_edge(cx) + 1;
            }
            (false, true) => {
                if self.counter.is_none() && Regs::rtcclk(cx).is_some() {
                    self.cr = old;
                    return refuse(
                        "the alarm of an RTC not initialised since power-on, while RTCCLK runs",
                    );
                }
                if let Err(fault) = self.check_alarm() {
                    self.cr = old;
                    return Err(fault);
                }
                self.schedule_alarm(Regs::edge(cx));
            }
            _ => {}
        }
        Ok(())
    }

    /// Write RTC_TR, RTC_DR or RTC_PRER, which take writes in initialisation
    /// mode only.
    fn write_initialisation(
        &mut self,
        offset: u32,
        value: u32,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let (bits, reserved, outside) = match offset {
            reg::TR => (
                TR_BITS,
                "a reserved bit of RTC_TR",
                "a write to RTC_TR or RTC_DR outside initialisation mode",
            ),
            reg::DR => (
                DR_BITS,
                "a reserved bit of RTC_DR",
                "a write to RTC_TR or RTC_DR outside initialisation mode",
            ),
            _ => (
                PREDIV_A | PREDIV_S,
                "a reserved bit of RTC_PRER",
                "a write to RTC_PRER outside initialisation mode",
            ),
        };
        if value & !bits != 0 {
            return refuse(reserved);
        }
        if !self.initf(cx) {
            return refuse(outside);
        }
        match offset {
            reg::TR => self.held.0 = value,
            reg::DR => self.held.1 = value,
            _ => self.prer = value,
        }
        Ok(())
    }

    /// Write RTC_ALRMAR or RTC_ALRMASSR, which take writes while ALRAWF or
    /// INITF is set.
    fn write_alarm(&mut self, offset: u32, value: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if offset == reg::ALRMASSR && value & !ALRMASSR_BITS != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of RTC_ALRMASSR" });
        }
        if !self.alrawf(cx) && !self.initf(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "a write to RTC_ALRMAR or RTC_ALRMASSR while ALRAWF is clear, outside \
                       initialisation mode",
            });
        }
        if offset == reg::ALRMAR {
            self.alrmar = value;
        } else {
            self.alrmassr = value;
        }
        Ok(())
    }

    fn write_register(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        self.sync(cx)?;
        let offset = addr - self.base;
        let refuse = |what| Err(PeripheralFault::Unmodelled { what });
        let protected = matches!(
            offset,
            reg::TR
                | reg::DR
                | reg::ICSR
                | reg::PRER
                | reg::CR
                | reg::CALR
                | reg::SHIFTR
                | reg::ALRMAR
                | reg::ALRMASSR
        );
        if protected && self.protection != Protection::Unlocked {
            // Section 24.3.7: the register is write-protected.
            return Ok(());
        }
        match offset {
            reg::TR | reg::DR | reg::PRER => self.write_initialisation(offset, value, cx)?,
            reg::ICSR => self.write_icsr(value, cx)?,
            reg::CR => self.write_cr(value, cx)?,
            reg::WPR => self.write_wpr(value)?,
            reg::CALR if value != 0 => return refuse("smooth calibration (RTC_CALR)"),
            reg::SHIFTR => return refuse("a shift of the RTC's calendar (RTC_SHIFTR)"),
            reg::ALRMAR | reg::ALRMASSR => self.write_alarm(offset, value, cx)?,
            // RTC_CALR at 0 changes nothing, and the rest are read-only.
            reg::CALR | reg::SSR | reg::TSTR | reg::TSDR | reg::TSSSR | reg::SR | reg::MISR => {}
            reg::SCR => {
                if value & !SCR_BITS != 0 {
                    return refuse("a reserved bit of RTC_SCR");
                }
                if value & ALRAF != 0 {
                    self.alraf = None;
                }
            }
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let read = self.read_register(addr, size, cx);
        self.publish(cx);
        read
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let written = self.write_register(addr, size, value, cx);
        self.publish(cx);
        written
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        Regs::interrupts(self, cycle)
    }

    /// The RTC is in the RTC domain, which only a power-on reset resets
    /// here. A system reset resets the shadow registers, INIT, INITF and
    /// RSF (section 24.3.9, and section 24.6.4: "not affected, except INIT,
    /// INITF, and RSF bits which are cleared to 0"). Standby and Shutdown power
    /// it down, as table 27 and section 24.4 have it.
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        if matches!(cause, Reset::PowerOn | Reset::Standby | Reset::Shutdown) {
            self.clone_from(initial);
            return;
        }
        let in_init = self.init.take().is_some();
        self.shadow = (0, DR_RESET, 0);
        self.held = (0, DR_RESET);
        self.locked = None;
        self.rsf_kept = false;
        self.reset = Some(in_init);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        match mode {
            Some(_) => self.stop(cx)?,
            None => self.shadow_from = Regs::edge(cx).map_or(0, |edge| edge + 4),
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
