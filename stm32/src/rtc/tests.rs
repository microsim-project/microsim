//! RTC tests, on a whole STM32C031 whose core sleeps while the test reads and
//! writes registers at chosen cycles, as a debugger would.
//!
//! RCC_CSR1 gives the RTC the LSI at cycle 0. The LSI runs at its typical
//! 32 kHz and starts in its typical 80 µs (DS13867 rev 4 table 42): its edge 0
//! is at cycle 960 of the 12 MHz HCLK, and its edges are 375 cycles apart.
//! Most tests set RTC_PRER to [`FAST`], so that a second is four RTCCLK
//! edges.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::crystal::LSE_HZ;
use crate::rtc::INITS;
use crate::stm32c031::{Config, device};
use crate::testing::{crystal_place, in_u1};

const RTC: u32 = 0x4000_2800;
pub(crate) const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_CSR1: u32 = 0x4002_105C;
/// RCC_APBENR1's RTCAPBEN. RM0490 rev 6 section 6.4.14.
const RTCAPBEN: u32 = 1 << 10;
/// RCC_CSR1's RTCSEL for the LSI and the LSE, LSEON, RTCEN and RTCRST.
/// RM0490 rev 6 section 6.4.22.
const RTCSEL_LSI: u32 = 0b10 << 8;
const RTCSEL_LSE: u32 = 0b01 << 8;
const LSEON: u32 = 1 << 0;
const RTCEN: u32 = 1 << 15;
const RTCRST: u32 = 1 << 16;
/// The RTC's interrupt. RM0490 rev 6 table 56.
const IRQ: u64 = 1 << 2;

/// The LSI's first edge, and its period, in cycles.
const READY: u64 = 960;
const PERIOD: u64 = 375;

/// PREDIV_A = 0 and PREDIV_S = 3: a tick of ck_apre at each RTCCLK edge, and
/// a second every four.
pub(crate) const FAST: u32 = 0x0000_0003;

/// The cycle of RTCCLK edge `k`.
fn edge(k: u64) -> u64 {
    READY + PERIOD * k
}

/// RTC_TR for a time given in BCD.
pub(crate) fn tr(hours: u32, minutes: u32, seconds: u32) -> u32 {
    hours << 16 | minutes << 8 | seconds
}

/// RTC_DR for a date given in BCD, and a week day from 1 for Monday.
pub(crate) fn dr(year: u32, weekday: u32, month: u32, date: u32) -> u32 {
    year << 16 | weekday << 13 | month << 8 | date
}

/// The RTC refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "RTC".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// Sleeps in a WFI loop.
pub(crate) const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

pub(crate) struct Bench {
    pub mcu: Standalone,
    /// The first edge of RTCCLK, and its period, in cycles.
    pub ready: u64,
    pub period: u64,
    /// The edges from the one after INIT is cleared to the one from which the
    /// calendar counts.
    pub counts_after: u64,
}

/// A C031 sleeping in a WFI loop, with the RTC's bus clock enabled and, from
/// cycle 0, the LSI as RTCCLK.
fn bench() -> Bench {
    let mut b = unclocked();
    b.mcu.write(RCC_CSR1, Size::Word, RTCSEL_LSI | RTCEN).unwrap();
    b
}

/// As [`bench`], but without RTCCLK.
fn unclocked() -> Bench {
    on(Config::new(device()).params(Param::Typical).skip_start_up())
}

/// The LSE's edge `k`, after its start-up of 1 ms, in cycles: the first at or
/// after it.
fn lse_edge(k: u64) -> u64 {
    let ps = 1_000_000_000 + k * 1_000_000_000_000 / LSE_HZ;
    // A cycle at 12 MHz is 250 000 / 3 ps.
    (3 * ps).div_ceil(250_000)
}

/// As [`bench`], but on a board with an LSE crystal that starts in 1 ms, and
/// with the LSE as RTCCLK from cycle 0.
fn lse_bench() -> Bench {
    let mut b = unclocked();
    crystal_place(&mut b.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
    b.mcu.write(RCC_CSR1, Size::Word, LSEON | RTCSEL_LSE | RTCEN).unwrap();
    b
}

/// A C031 built from `config`, sleeping in a WFI loop, with the RTC's bus
/// clock enabled.
fn on(config: Config) -> Bench {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu, ready: READY, period: PERIOD, counts_after: 3 };
    b.enable();
    b
}

impl Bench {
    /// Enable the RTC's bus clock, which a reset disables.
    pub fn enable(&mut self) {
        let apbenr1 = self.mcu.read(RCC_APBENR1, Size::Word).unwrap();
        self.mcu.write(RCC_APBENR1, Size::Word, apbenr1 | RTCAPBEN).unwrap();
    }

    /// Let the chip run up to `cycle`.
    pub fn at(&mut self, cycle: u64) -> &mut Self {
        let time = self.mcu.time_of_cycle(cycle);
        assert_eq!(self.mcu.advance_to(time), Ok(Stop::Deadline));
        assert_eq!(self.mcu.cycles(), cycle, "the core sleeps, so it is exactly there");
        self
    }

    pub fn read(&mut self, offset: u32) -> Result<u32, Fault> {
        self.mcu.read(RTC + offset, Size::Word)
    }

    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(RTC + offset, Size::Word, value)
    }

    pub fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    pub fn icsr(&mut self) -> u32 {
        self.read(reg::ICSR).unwrap()
    }

    /// RTC_TR and RTC_DR, read as firmware does: RTC_TR first.
    pub fn time(&mut self) -> (u32, u32) {
        (self.read(reg::TR).unwrap(), self.read(reg::DR).unwrap())
    }

    pub fn unlock(&mut self) -> &mut Self {
        self.set(reg::WPR, KEY1).set(reg::WPR, KEY2)
    }

    /// The cycle of RTCCLK edge `k`.
    pub fn edge(&self, k: u64) -> u64 {
        self.ready + self.period * k
    }

    /// The first RTCCLK edge after the cycle the chip is at.
    pub fn next_edge(&self) -> u64 {
        self.mcu.cycles().checked_sub(self.ready).map_or(0, |cycle| cycle / self.period + 1)
    }

    /// Unlock the registers, set INIT, and run to INITF: the second RTCCLK
    /// edge after the write.
    pub fn init_enter(&mut self) -> &mut Self {
        self.unlock().set(reg::ICSR, INIT);
        let initf = self.next_edge() + 1;
        self.at(self.edge(initf))
    }

    /// Set the calendar with RTC_PRER `prer` and RTC_CR `cr` in initialisation
    /// mode, and leave it. The edge from which the calendar counts: the
    /// fourth after INIT is cleared, or on the G0 the second.
    pub fn start(&mut self, prer: u32, cr: u32, time: u32, date: u32) -> u64 {
        self.init_enter().set(reg::PRER, prer).set(reg::CR, cr);
        self.set(reg::TR, time).set(reg::DR, date);
        let from = self.next_edge() + self.counts_after;
        self.set(reg::ICSR, 0);
        from
    }

    /// Whether the RTC requests its interrupt.
    pub fn requested(&self) -> bool {
        self.mcu.chip.io.interrupts(self.mcu.cycles()).low() & IRQ != 0
    }
}

/// After power-on, the registers read their reset values.
///
/// RM0490 rev 6 sections 24.6.1 to 24.6.17.
#[test]
fn registers_read_their_reset_values_after_power_on() {
    let mut b = unclocked();
    for (offset, value) in [
        (reg::TR, 0),
        (reg::DR, 0x0000_2101),
        (reg::SSR, 0),
        (reg::ICSR, 0x0000_0007),
        (reg::PRER, 0x007F_00FF),
        (reg::CR, 0),
        (reg::WPR, 0),
        (reg::CALR, 0),
        (reg::SHIFTR, 0),
        (reg::TSTR, 0),
        (reg::TSDR, 0),
        (reg::TSSSR, 0),
        (reg::ALRMAR, 0),
        (reg::ALRMASSR, 0),
        (reg::SR, 0),
        (reg::MISR, 0),
        (reg::SCR, 0),
    ] {
        assert_eq!(b.read(offset), Ok(value), "{offset:#x}");
    }
}

/// While RTCCLK runs, the calendar of an RTC not initialised since power-on
/// counts from a moment the model does not know, so reading it is refused.
#[test]
fn the_calendar_is_refused_until_it_is_initialised_while_rtcclk_runs() {
    let mut b = bench();
    let refusal =
        refused("the calendar of an RTC not initialised since its reset, while RTCCLK runs");
    assert_eq!(b.read(reg::TR), refusal);
    assert_eq!(b.read(reg::SSR), refusal);
    assert_eq!(b.read(reg::ICSR), Ok(ICSR_RESET), "the rest reads");
}

/// The protected registers ignore writes until 0xCA and then 0x53 are
/// written to RTC_WPR, and a wrong key protects them again.
///
/// RM0490 rev 6 section 24.3.7: "Writing a wrong key reactivates the write
/// protection."
#[test]
fn protected_registers_take_writes_only_after_both_keys() {
    let mut b = bench();
    b.at(100).set(reg::ICSR, INIT);
    assert_eq!(b.icsr() & INIT, 0, "locked");
    b.set(reg::WPR, KEY1).set(reg::ICSR, INIT);
    assert_eq!(b.icsr() & INIT, 0, "one key");
    b.set(reg::WPR, KEY1).set(reg::WPR, KEY2).set(reg::WPR, 0xFF).set(reg::ICSR, INIT);
    assert_eq!(b.icsr() & INIT, 0, "a wrong key");
    b.unlock().set(reg::ICSR, INIT);
    assert_eq!(b.icsr() & INIT, INIT, "both keys");
}

/// INITF rises two RTCCLK edges after INIT is set: the RM gives "around 2
/// RTCCLK clock periods".
///
/// RM0490 rev 6 section 24.3.7.
#[test]
fn initf_rises_at_the_second_rtcclk_edge_after_init() {
    let mut b = bench();
    b.at(edge(3) + 10).unlock().set(reg::ICSR, INIT);
    b.at(edge(5) - 1);
    assert_eq!(b.icsr() & (INIT | INITF), INIT);
    b.at(edge(5));
    assert_eq!(b.icsr() & (INIT | INITF), INIT | INITF);
}

/// The calendar counts from the time and date written in initialisation
/// mode, from the fourth RTCCLK edge after INIT is cleared. SS counts down
/// from PREDIV_S at each tick of ck_apre, and a tick at 0 adds a second.
///
/// RM0490 rev 6 sections 24.3.4 and 24.3.7, and section 24.6.3: "SS can be
/// larger than PREDIV_S only after a shift operation".
#[test]
fn the_calendar_counts_from_the_time_and_date_written() {
    let mut b = bench();
    let date = dr(0x24, 5, 0x03, 0x15);
    let from = b.start(FAST, 0, tr(0x12, 0x34, 0x56), date);
    b.at(edge(from));
    assert_eq!(b.read(reg::SSR), Ok(3));
    assert_eq!(b.time(), (tr(0x12, 0x34, 0x56), date));
    b.at(edge(from + 3));
    assert_eq!(b.read(reg::SSR), Ok(0));
    assert_eq!(b.time(), (tr(0x12, 0x34, 0x56), date));
    b.at(edge(from + 4));
    assert_eq!(b.read(reg::SSR), Ok(3));
    assert_eq!(b.time(), (tr(0x12, 0x34, 0x57), date));
}

/// With the reset prescalers, a second is 32768 RTCCLK edges: one second
/// of a 32.768 kHz RTCCLK.
///
/// RM0490 rev 6 section 24.3.4: "f_ck_spre = f_RTCCLK / ((PREDIV_S + 1) ×
/// (PREDIV_A + 1))".
#[test]
fn the_reset_prescalers_divide_rtcclk_by_32768() {
    let mut b = bench();
    let from = b.start(PRER_RESET, 0, tr(0, 0, 0), DR_RESET);
    b.at(edge(from + 32768 - 1));
    assert_eq!(b.read(reg::SSR), Ok(0));
    assert_eq!(b.time(), (tr(0, 0, 0), DR_RESET));
    b.at(edge(from + 32768));
    assert_eq!(b.read(reg::SSR), Ok(255));
    assert_eq!(b.time(), (tr(0, 0, 1), DR_RESET));
}

/// With the LSE as RTCCLK and the reset prescalers, the calendar counts the
/// seconds of the 32.768 kHz crystal.
///
/// RM0490 rev 6 section 6.4.22, RTCSEL "01: LSE", and section 24.3.4. DS13867
/// rev 4 table 40: fLSE = 32.768 kHz.
#[test]
fn the_calendar_counts_seconds_from_the_lse() {
    let mut b = lse_bench();
    b.at(lse_edge(3) + 10).unlock().set(reg::ICSR, INIT);
    b.at(lse_edge(5));
    assert_eq!(b.icsr() & INITF, INITF, "at the second LSE edge after INIT");
    b.set(reg::TR, tr(0, 0, 0)).set(reg::DR, DR_RESET).set(reg::ICSR, 0);
    // Counting from the fourth edge after the write, edge 9.
    b.at(lse_edge(9 + 32768) - 1);
    assert_eq!(b.time(), (tr(0, 0, 0), DR_RESET));
    b.at(lse_edge(9 + 32768));
    assert_eq!(b.time(), (tr(0, 0, 1), DR_RESET));
}

/// The model cannot follow RTCCLK stopping while the calendar counts, so RCC
/// refuses to clear LSEON then.
#[test]
fn stopping_the_lse_while_the_calendar_counts_from_it_is_refused() {
    let mut b = lse_bench();
    b.at(lse_edge(3) + 10).unlock().set(reg::ICSR, INIT);
    b.at(lse_edge(5)).set(reg::ICSR, 0);
    let write = b.mcu.write(RCC_CSR1, Size::Word, RTCSEL_LSE | RTCEN);
    let what = "a change of RTCCLK in RCC_CSR1 while the RTC needs its edges";
    let refusal = Err(in_u1(ComponentFault::Peripheral {
        peripheral: "RCC".into(),
        fault: PeripheralFault::Unmodelled { what },
    }));
    assert_eq!(write, refusal);
}

/// The calendar knows February's 29th day in leap years, every fourth year
/// from 00, and the week day steps with the date.
///
/// RM0490 rev 6 section 24.2: "Automatic correction for 28, 29 (leap year),
/// 30, and 31 days of the month".
#[test]
fn the_calendar_runs_across_february_in_leap_and_common_years() {
    for (before, after) in [
        (dr(0x24, 3, 0x02, 0x28), dr(0x24, 4, 0x02, 0x29)),
        (dr(0x24, 4, 0x02, 0x29), dr(0x24, 5, 0x03, 0x01)),
        (dr(0x23, 2, 0x02, 0x28), dr(0x23, 3, 0x03, 0x01)),
        (dr(0x00, 2, 0x02, 0x28), dr(0x00, 3, 0x02, 0x29)),
        (dr(0x24, 2, 0x04, 0x30), dr(0x24, 3, 0x05, 0x01)),
    ] {
        let mut b = bench();
        let from = b.start(FAST, 0, tr(0x23, 0x59, 0x59), before);
        b.at(edge(from + 4));
        assert_eq!(b.time(), (tr(0, 0, 0), after), "{before:#x}");
    }
}

/// The calendar runs from the last second of a year into the next, and from
/// Sunday to Monday.
///
/// RM0490 rev 6 sections 24.2 and 24.6.2.
#[test]
fn the_calendar_runs_from_one_year_into_the_next() {
    let mut b = bench();
    let from = b.start(FAST, 0, tr(0x23, 0x59, 0x59), dr(0x24, 2, 0x12, 0x31));
    b.at(edge(from + 4));
    assert_eq!(b.time(), (tr(0, 0, 0), dr(0x25, 3, 0x01, 0x01)));
    let mut b = bench();
    let from = b.start(FAST, 0, tr(0x23, 0x59, 0x59), dr(0x25, 7, 0x01, 0x05));
    b.at(edge(from + 4));
    assert_eq!(b.time(), (tr(0, 0, 0), dr(0x25, 1, 0x01, 0x06)));
}

/// The calendar stops at its largest value.
///
/// RM0490 rev 6 section 24.6.2: "The calendar is frozen when reaching the
/// maximum value, and can't roll over."
#[test]
fn the_calendar_stops_at_99_12_31_23_59_59() {
    let mut b = bench();
    let last = dr(0x99, 4, 0x12, 0x31);
    let from = b.start(FAST, 0, tr(0x23, 0x59, 0x58), last);
    b.at(edge(from + 40));
    assert_eq!(b.time(), (tr(0x23, 0x59, 0x59), last));
}

/// With FMT set, hours count from 12 AM to 11 PM, and PM is RTC_TR's bit 22.
///
/// RM0490 rev 6 sections 24.6.1 and 24.6.6.
#[test]
fn twelve_hour_format_counts_through_noon_and_midnight() {
    for (before, after, days) in [
        (tr(0x11, 0x59, 0x59), PM | tr(0x12, 0, 0), 0),
        (PM | tr(0x12, 0x59, 0x59), PM | tr(0x01, 0, 0), 0),
        (PM | tr(0x11, 0x59, 0x59), tr(0x12, 0, 0), 1),
        (tr(0x12, 0x59, 0x59), tr(0x01, 0, 0), 0),
    ] {
        let mut b = bench();
        let from = b.start(FAST, FMT, before, dr(0x24, 1, 0x01, 0x01));
        b.at(edge(from + 4));
        assert_eq!(b.time(), (after, dr(0x24, 1 + days, 0x01, 0x01 + days)), "{before:#x}");
    }
}

/// With FMT set and RTC_TR as a reset leaves it, which is the hour 0 that the
/// 12-hour format does not have. No manual says what follows it.
#[test]
fn an_hour_0_in_the_12_hour_format_is_followed_by_1() {
    for (minutes, seconds, after) in
        [(0, 0, tr(0, 0, 0x01)), (0x59, 0x58, tr(0, 0x59, 0x59)), (0x59, 0x59, tr(0x01, 0, 0))]
    {
        let mut b = bench();
        let from = b.start(FAST, FMT, tr(0, minutes, seconds), DR_RESET);
        assert_eq!(b.time(), (tr(0, minutes, seconds), DR_RESET));
        b.at(edge(from + 4));
        assert_eq!(b.time(), (after, DR_RESET));
    }
}

/// A time or date that is none, in the format FMT gives, is refused when
/// INIT is cleared, as is the forbidden week day 0.
///
/// RM0490 rev 6 sections 24.6.1 and 24.6.2: WDU "000: forbidden".
#[test]
fn a_time_or_date_that_is_none_is_refused() {
    let refusal =
        refused("RTC_TR and RTC_DR not holding a time and a date in the format FMT gives");
    for (cr, time, date) in [
        (0, tr(0x24, 0, 0), DR_RESET),
        (0, tr(0, 0x60, 0), DR_RESET),
        (0, tr(0, 0, 0x5A), DR_RESET),
        (0, PM | tr(0x01, 0, 0), DR_RESET),
        (FMT, tr(0x13, 0, 0), DR_RESET),
        (FMT, PM, DR_RESET),
        (0, 0, dr(0x23, 1, 0x02, 0x29)),
        (0, 0, dr(0x24, 1, 0x04, 0x31)),
        (0, 0, dr(0x24, 1, 0x13, 0x01)),
        (0, 0, dr(0x24, 1, 0x01, 0x00)),
        (0, 0, dr(0x24, 0, 0x01, 0x01)),
    ] {
        let mut b = bench();
        b.init_enter().set(reg::CR, cr).set(reg::TR, time).set(reg::DR, date);
        assert_eq!(b.write(reg::ICSR, 0), refusal, "{time:#x} {date:#x}");
    }
}

/// RTC_TR, RTC_DR, RTC_PRER and FMT take writes only in initialisation mode,
/// once INITF is set.
///
/// RM0490 rev 6 section 24.3.7.
#[test]
fn calendar_writes_outside_initialisation_mode_are_refused() {
    let mut b = bench();
    b.unlock();
    let calendar = refused("a write to RTC_TR or RTC_DR outside initialisation mode");
    assert_eq!(b.write(reg::TR, 0), calendar);
    assert_eq!(b.write(reg::DR, DR_RESET), calendar);
    let prer = refused("a write to RTC_PRER outside initialisation mode");
    assert_eq!(b.write(reg::PRER, FAST), prer);
    let fmt = refused("a change of RTC_CR's FMT outside initialisation mode");
    assert_eq!(b.write(reg::CR, FMT), fmt);
    b.set(reg::ICSR, INIT);
    assert_eq!(b.write(reg::TR, 0), calendar, "INIT, but not yet INITF");
    assert_eq!(b.write(reg::ICSR, 0), refused("clearing RTC_ICSR's INIT before INITF is set"));
}

/// The calendar stops in initialisation mode, and RTC_TR and RTC_DR read what
/// was written.
///
/// RM0490 rev 6 section 24.6.4: "Counters are stopped and start counting from
/// the new value when INIT is reset."
#[test]
fn the_calendar_stops_in_initialisation_mode() {
    let mut b = bench();
    let date = dr(0x24, 1, 0x01, 0x01);
    let from = b.start(FAST, 0, tr(0x10, 0, 0), date);
    b.at(edge(from + 4) + 10);
    b.init_enter();
    assert_eq!(b.time(), (tr(0x10, 0, 1), date));
    b.at(edge(from + 40));
    assert_eq!(b.time(), (tr(0x10, 0, 1), date));
    b.set(reg::TR, tr(0x11, 0, 0));
    assert_eq!(b.time(), (tr(0x11, 0, 0), date));
}

/// Ones in RTC_ICSR's reserved bits are ignored.
///
/// RM0490 rev 6 section 24.6.4 has the bits "kept at reset value". ST's
/// drivers write 1 to them: LL_RTC_EnableInitMode writes 0xFFFF_FFFF, and
/// LL_RTC_DisableInitMode writes 0xFFFF_FF7F.
#[test]
fn ones_in_the_reserved_bits_of_icsr_are_ignored() {
    let mut b = bench();
    b.at(edge(3) + 10).unlock().set(reg::ICSR, 0xFFFF_FFFF);
    b.at(edge(5));
    assert_eq!(b.icsr() & !(RSF | INITS), ICSR_RESET & !1 | INIT | INITF);
    b.set(reg::ICSR, 0xFFFF_FF7F);
    b.at(edge(10));
    assert_eq!(b.icsr() & (INIT | INITF | 0xFFFF_FF00), 0);
}

/// RTCCLK can stop once the calendar has stopped for initialisation mode,
/// and the calendar counts again from where it stopped when it is back.
///
/// RM0490 rev 6 sections 6.4.22 and 24.3.7.
#[test]
fn rtcclk_may_stop_in_initialisation_mode() {
    let mut b = bench();
    let date = dr(0x24, 1, 0x01, 0x01);
    b.start(FAST, 0, tr(0x10, 0, 0), date);
    b.init_enter();
    b.mcu.write(RCC_CSR1, Size::Word, RTCSEL_LSI).unwrap();
    b.at(b.mcu.cycles() + 10_000);
    assert_eq!(
        b.write(reg::ICSR, 0),
        refused("leaving the RTC's initialisation mode without RTCCLK")
    );
    b.mcu.write(RCC_CSR1, Size::Word, RTCSEL_LSI | RTCEN).unwrap();
    let start = b.mcu.cycles();
    b.set(reg::ICSR, 0);
    // The LSI starts again: its edge 0 is 960 cycles on, and the calendar
    // counts from its edge 3.
    let from = start + READY + 3 * PERIOD;
    b.at(from + 4 * PERIOD);
    assert_eq!(b.time(), (tr(0x10, 0, 1), date));
}

/// RCC refuses to stop or change RTCCLK while the calendar counts, as the
/// model could not follow it.
#[test]
fn rcc_refuses_to_stop_rtcclk_while_the_calendar_counts() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    let refusal = Err(in_u1(ComponentFault::Peripheral {
        peripheral: "RCC".into(),
        fault: PeripheralFault::Unmodelled {
            what: "a change of RTCCLK in RCC_CSR1 while the RTC needs its edges",
        },
    }));
    assert_eq!(b.mcu.write(RCC_CSR1, Size::Word, RTCSEL_LSI), refusal);
    b.mcu.reset(Reset::External).unwrap();
    // The reset stops the calendar, by an erratum.
    b.mcu.write(RCC_CSR1, Size::Word, RTCSEL_LSI).unwrap();
}

/// Reading RTC_SSR or RTC_TR keeps the higher shadow registers until RTC_DR
/// is read.
///
/// RM0490 rev 6 section 24.3.8: "When reading the RTC_SSR or the RTC_TR, the
/// higher-order calendar shadow registers are locked until RTC_DR is read."
#[test]
fn reading_ssr_or_tr_keeps_the_higher_registers_until_dr_is_read() {
    let mut b = bench();
    let date = dr(0x24, 1, 0x01, 0x01);
    let from = b.start(FAST, 0, tr(0x23, 0x59, 0x59), date);
    b.at(edge(from + 3));
    assert_eq!(b.read(reg::SSR), Ok(0));
    b.at(edge(from + 4));
    assert_eq!(b.read(reg::TR), Ok(tr(0x23, 0x59, 0x59)));
    assert_eq!(b.read(reg::DR), Ok(date));
    assert_eq!(b.time(), (tr(0, 0, 0), dr(0x24, 2, 0x01, 0x02)));
}

/// RSF is set by each copy to the shadow registers, from the fourth RTCCLK
/// edge after INIT is cleared, and writing 0 clears it until the next.
///
/// RM0490 rev 6 section 24.6.4.
#[test]
fn rsf_is_set_by_each_copy_and_cleared_by_writing_zero() {
    let mut b = bench();
    let from = b.start(FAST, 0, 0, DR_RESET);
    assert_eq!(b.icsr() & RSF, 0);
    b.at(edge(from) - 1);
    assert_eq!(b.icsr() & RSF, 0);
    b.at(edge(from));
    assert_eq!(b.icsr() & RSF, RSF);
    b.at(edge(from) + 1).set(reg::ICSR, 0);
    assert_eq!(b.icsr() & RSF, 0);
    b.at(edge(from + 1));
    assert_eq!(b.icsr() & RSF, RSF);
}

/// With BYPSHAD, RTC_TR, RTC_DR and RTC_SSR read the calendar itself, and
/// RSF stays clear.
///
/// RM0490 rev 6 sections 24.3.8 and 24.6.4.
#[test]
fn bypshad_reads_the_calendar_itself() {
    let mut b = bench();
    let from = b.start(FAST, BYPSHAD, tr(0, 0, 0x59), DR_RESET);
    b.at(edge(from + 3));
    assert_eq!(b.read(reg::SSR), Ok(0));
    b.at(edge(from + 4));
    assert_eq!(b.read(reg::DR), Ok(DR_RESET));
    assert_eq!(b.read(reg::TR), Ok(tr(0, 1, 0)), "not locked by reading RTC_SSR");
    assert_eq!(b.icsr() & RSF, 0);
}

/// INITS is set once the calendar's year is not 0.
///
/// RM0490 rev 6 section 24.6.4.
#[test]
fn inits_is_set_once_the_year_is_not_zero() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    assert_eq!(b.icsr() & INITS, 0);
    b.start(FAST, 0, 0, dr(0x01, 1, 0x01, 0x01));
    assert_eq!(b.icsr() & INITS, INITS);
}

/// Alarm A sets ALRAF when the second its fields give begins, and ALRAF with
/// ALRAIE requests the interrupt, which RTC_MISR shows.
///
/// RM0490 rev 6 sections 24.3.6 and 24.6.13 to 24.6.16, and section 24.6.14:
/// with MASKSS = 0, "The alarm is set when the seconds unit is incremented".
#[test]
fn the_alarm_sets_alraf_and_requests_the_interrupt_when_it_matches() {
    let mut b = bench();
    let from = b.start(FAST, 0, tr(0x12, 0x34, 0x56), dr(0x24, 5, 0x03, 0x15));
    b.set(reg::ALRMAR, MSK4 | tr(0x12, 0x34, 0x58)).set(reg::CR, ALRAE | ALRAIE);
    b.at(edge(from + 8) - 1);
    assert_eq!(b.read(reg::SR), Ok(0));
    assert!(!b.requested());
    b.at(edge(from + 8));
    assert_eq!(b.read(reg::SR), Ok(ALRAF));
    assert_eq!(b.read(reg::MISR), Ok(ALRAF));
    assert!(b.requested());
    b.set(reg::SCR, ALRAF);
    assert_eq!(b.read(reg::SR), Ok(0), "CALRAF clears it");
    assert!(!b.requested());
}

/// Without ALRAIE, ALRAF requests no interrupt.
///
/// RM0490 rev 6 sections 24.5 and 24.6.16.
#[test]
fn alraf_without_alraie_requests_no_interrupt() {
    let mut b = bench();
    let from = b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2 | MSK1).set(reg::CR, ALRAE);
    b.at(edge(from + 4));
    assert_eq!(b.read(reg::SR), Ok(ALRAF));
    assert_eq!(b.read(reg::MISR), Ok(0));
    assert!(!b.requested());
}

/// The alarm's day is a date, or with WDSEL a week day, and it matches each
/// time its fields match: with every field masked, at each second.
///
/// RM0490 rev 6 section 24.6.13.
#[test]
fn the_alarm_matches_a_date_or_a_week_day() {
    // Monday 2024-01-01: the alarm at 00:00:01 on the 2nd, or on a Tuesday.
    for alarm in [tr(0, 0, 1) | 0x02 << 24, WDSEL | 2 << 24 | tr(0, 0, 1)] {
        let mut b = bench();
        let from = b.start(FAST, 0, tr(0x23, 0x59, 0x59), dr(0x24, 1, 0x01, 0x01));
        b.set(reg::ALRMAR, alarm).set(reg::CR, ALRAE);
        b.at(edge(from + 8) - 1);
        assert_eq!(b.read(reg::SR), Ok(0), "{alarm:#x}");
        b.at(edge(from + 8));
        assert_eq!(b.read(reg::SR), Ok(ALRAF), "{alarm:#x}");
    }
    let mut b = bench();
    let from = b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2 | MSK1).set(reg::CR, ALRAE);
    for second in 1..4 {
        b.at(edge(from + 4 * second) - 1);
        assert_eq!(b.read(reg::SR), Ok(0), "{second}");
        b.at(edge(from + 4 * second));
        assert_eq!(b.read(reg::SR), Ok(ALRAF), "{second}");
        b.set(reg::SCR, ALRAF);
    }
}

/// With MASKSS > 0, the alarm compares SS's low MASKSS bits too, at each tick
/// of ck_apre.
///
/// RM0490 rev 6 section 24.6.14.
#[test]
fn maskss_compares_the_low_bits_of_ss() {
    let mut b = bench();
    let from = b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2 | MSK1).set(reg::ALRMASSR, 2 << 24 | 1);
    b.set(reg::CR, ALRAE);
    // SS: 3 at edge `from`, 2, 1 at `from` + 2, 0, 3, 2, 1 at `from` + 6.
    for at in [from + 2, from + 6, from + 10] {
        b.at(edge(at) - 1);
        assert_eq!(b.read(reg::SR), Ok(0), "{at}");
        b.at(edge(at));
        assert_eq!(b.read(reg::SR), Ok(ALRAF), "{at}");
        b.set(reg::SCR, ALRAF);
    }
}

/// The alarm registers take writes while ALRAWF is set, which it is from
/// power-on and from the second RTCCLK edge after ALRAE is cleared, and in
/// initialisation mode.
///
/// RM0490 rev 6 sections 24.3.7 and 24.6.4.
#[test]
fn the_alarm_registers_take_writes_only_while_alrawf_is_set() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    assert_eq!(b.icsr() & ALRAWF, ALRAWF);
    b.set(reg::ALRMAR, MSK4).set(reg::CR, ALRAE);
    assert_eq!(b.icsr() & ALRAWF, 0);
    let refusal = refused(
        "a write to an alarm's registers while its write flag in RTC_ICSR is clear, outside \
         initialisation mode",
    );
    assert_eq!(b.write(reg::ALRMAR, MSK4 | MSK3), refusal);
    assert_eq!(b.write(reg::ALRMASSR, 0), refusal);
    b.at(edge(20) + 10).set(reg::CR, 0);
    b.at(edge(22) - 1);
    assert_eq!(b.icsr() & ALRAWF, 0);
    assert_eq!(b.write(reg::ALRMAR, MSK4 | MSK3), refusal);
    b.at(edge(22));
    assert_eq!(b.icsr() & ALRAWF, ALRAWF);
    b.set(reg::ALRMAR, MSK4 | MSK3);
    assert_eq!(b.read(reg::ALRMAR), Ok(MSK4 | MSK3));
}

/// An alarm the calendar cannot reach, or one on the seconds with PREDIV_S
/// below 3, is refused when ALRAE is set.
///
/// RM0490 rev 6 section 24.3.6: "the synchronous prescaler division factor
/// set in the RTC_PRER register must be at least 3".
#[test]
fn an_alarm_the_model_cannot_follow_is_refused() {
    let mut b = bench();
    b.start(FAST, 0, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | tr(0x24, 0, 0));
    assert_eq!(
        b.write(reg::CR, ALRAE),
        refused("an alarm that is not a time or day in the format FMT gives")
    );
    assert_eq!(b.read(reg::CR), Ok(0));
    let mut b = bench();
    b.start(0x0000_0002, 0, 0, DR_RESET);
    b.set(reg::ALRMAR, MSK4 | MSK3 | MSK2);
    assert_eq!(
        b.write(reg::CR, ALRAE),
        refused("an alarm on the seconds with PREDIV_S below 3, which the manual rules out")
    );
}

/// Setting INIT again one to two RTCCLK cycles after clearing it is an erratum:
/// INITF rises at once. Sooner or later than that, it rises at the second edge.
///
/// ES0568 rev 4 section 2.7.1.
#[test]
fn init_set_again_too_soon_is_an_erratum() {
    for (after, strikes) in
        [(PERIOD - 1, false), (PERIOD, true), (2 * PERIOD, true), (2 * PERIOD + 1, false)]
    {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.start(FAST, 0, 0, DR_RESET);
        b.at(b.mcu.cycles() + after).set(reg::ICSR, INIT);
        assert_eq!(b.icsr() & INITF != 0, strikes, "{after} cycles");
        let found = b.mcu.sim.findings().iter().filter(|f| f.kind == FindingKind::Erratum);
        assert_eq!(found.count(), usize::from(strikes), "{after} cycles");
        let initf = b.next_edge() + 1;
        b.at(edge(initf));
        assert_eq!(b.icsr() & INITF, INITF, "{after} cycles");
    }
}

/// A system reset resets the RTC, calendar and all, by an erratum. RTCCLK runs
/// on, so the calendar's time is not known until it is set again.
///
/// Sources disagree. RM0490 rev 6 section 24.3.9 has the calendar and the
/// registers "not affected by a system reset". ES0568 rev 4 section 2.7.3: "The
/// system reset unduly resets the RTC registers. As a consequence, the RTC
/// calendar and the configuration contents are lost."
#[test]
fn a_system_reset_resets_the_rtc() {
    let mut b = bench();
    b.start(FAST, 0, tr(0x10, 0, 0), dr(0x24, 1, 0x01, 0x01));
    b.set(reg::ALRMAR, MSK4 | tr(0x10, 0, 0x02)).set(reg::CR, ALRAE);
    b.mcu.reset(Reset::External).unwrap();
    b.enable();
    for register in REGISTERS.iter().filter(|r| r.offset > reg::SSR) {
        assert_eq!(b.read(register.offset).ok(), register.reset, "{}", register.name);
    }
    assert_eq!(
        b.read(reg::TR),
        refused("the calendar of an RTC not initialised since its reset, while RTCCLK runs")
    );
    assert_eq!(b.mcu.read(RCC_CSR1, Size::Word), Ok(RTCSEL_LSI | RTCEN));
    let from = b.start(FAST, 0, tr(0x11, 0, 0), DR_RESET);
    b.at(edge(from + 4));
    assert_eq!(b.time(), (tr(0x11, 0, 0x01), DR_RESET));
}

/// RTCRST withdraws the RTC's interrupt request at once, and not when the RTC
/// has something to do next.
///
/// RM0490 rev 6 sections 6.1.3 and 24.3.9.
#[test]
fn rtcrst_withdraws_the_interrupt_request() {
    let mut b = bench();
    let from = b.start(FAST, 0, tr(0x10, 0, 0), DR_RESET);
    // At 10:00:01, and then in a day.
    b.set(reg::ALRMAR, MSK4 | tr(0x10, 0, 0x01)).set(reg::CR, ALRAE | ALRAIE);
    b.at(edge(from + 5));
    assert!(b.requested());
    b.mcu.write(RCC_CSR1, Size::Word, RTCRST).unwrap();
    b.at(b.mcu.cycles() + 2);
    assert!(!b.requested());
}

/// A power-on reset, and RCC_CSR1's RTCRST, reset the RTC.
///
/// RM0490 rev 6 sections 6.1.3 and 24.3.9.
#[test]
fn a_power_on_reset_or_rtcrst_resets_the_rtc() {
    let mut b = bench();
    b.start(FAST, FMT, tr(0x12, 0, 0), dr(0x24, 1, 0x01, 0x01));
    b.mcu.reset(Reset::PowerOn).unwrap();
    b.enable();
    assert_eq!(b.read(reg::PRER), Ok(PRER_RESET));
    assert_eq!(b.read(reg::CR), Ok(0));
    assert_eq!(b.time(), (0, DR_RESET));
    let mut b = bench();
    b.start(FAST, FMT, tr(0x12, 0, 0), dr(0x24, 1, 0x01, 0x01));
    b.at(b.mcu.cycles() + 10);
    b.mcu.write(RCC_CSR1, Size::Word, RTCRST).unwrap();
    assert_eq!(
        b.read(reg::CR),
        refused(
            "an access to the RTC while RCC_CSR1's RTCRST, or RCC_BDCR's BDRST, holds it in reset"
        )
    );
    b.mcu.write(RCC_CSR1, Size::Word, 0).unwrap();
    assert_eq!(b.read(reg::PRER), Ok(PRER_RESET));
    assert_eq!(b.read(reg::CR), Ok(0));
    assert_eq!(b.icsr(), ICSR_RESET);
    assert_eq!(b.time(), (0, DR_RESET));
}

/// Writes to the read-only registers are ignored, and the bits RTC_ICSR's
/// bits 2:1 read as 1 whatever is written.
///
/// RM0490 rev 6 sections 24.6.3, 24.6.4 and 24.6.15.
#[test]
fn read_only_registers_ignore_writes() {
    let mut b = unclocked();
    b.unlock().set(reg::SSR, 5).set(reg::SR, 1).set(reg::MISR, 1).set(reg::TSTR, 1);
    b.set(reg::ICSR, 0);
    assert_eq!(b.read(reg::SSR), Ok(0));
    assert_eq!(b.read(reg::SR), Ok(0));
    assert_eq!(b.icsr(), ICSR_RESET);
}

/// What the model leaves out is refused: accesses narrower than a word, with
/// the bus clock off, the timestamp, calibration, shifts, the reference
/// clock, ADD1H and SUB1H, the outputs, and reserved bits.
///
/// RM0490 rev 6 section 24.6: "The peripheral registers can be accessed by
/// words (32-bit)."
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    assert_eq!(
        b.mcu.read(RTC + reg::ICSR, Size::Byte),
        refused("an access to the RTC narrower than a word")
    );
    b.unlock();
    for (cr, what) in [
        (TSE, "the RTC's timestamp (RTC_CR TSE, ITSE, TAMPTS)"),
        (REFCKON, "the RTC's reference clock detection (RTC_CR REFCKON)"),
        (ADD1H, "adding or subtracting an hour (RTC_CR ADD1H, SUB1H)"),
        (SUB1H, "adding or subtracting an hour (RTC_CR ADD1H, SUB1H)"),
        (OSEL, "the RTC's outputs (RTC_CR OSEL, COE, OUT2EN)"),
        (COE, "the RTC's outputs (RTC_CR OSEL, COE, OUT2EN)"),
        (OUT2EN, "the RTC's outputs (RTC_CR OSEL, COE, OUT2EN)"),
        (1 << 7, "a reserved bit of RTC_CR"),
    ] {
        assert_eq!(b.write(reg::CR, cr), refused(what), "{cr:#x}");
    }
    assert_eq!(b.write(reg::CALR, 1), refused("smooth calibration (RTC_CALR)"));
    assert_eq!(b.write(reg::SHIFTR, 0), refused("a shift of the RTC's calendar (RTC_SHIFTR)"));
    assert_eq!(b.write(reg::WPR, 0x100), refused("a reserved bit of RTC_WPR"));
    assert_eq!(b.write(reg::SCR, 1 << 1), refused("a reserved bit of RTC_SCR"));
    let apbenr1 = b.mcu.read(RCC_APBENR1, Size::Word).unwrap();
    b.mcu.write(RCC_APBENR1, Size::Word, apbenr1 & !RTCAPBEN).unwrap();
    assert_eq!(b.read(reg::ICSR), refused("the RTC with its clock disabled in RCC (RTCAPBEN)"));
}
