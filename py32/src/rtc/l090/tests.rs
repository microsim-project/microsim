//! Tests of the PY32L090's RTC against its Reference Manual (Chinese) V0.2
//! ("RM").

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_stm32::rtc::{
    ADD1H, ADD1S, ALRAE, ALRAF, ALRAIE, ALRAWF, ALRBE, ALRBF, ALRBIE, ALRBWF, BYPSHAD, COE, INIT,
    INITF, INITS, ITSE, KEY1, KEY2, MSK1, MSK2, MSK3, MSK4, OSEL, OUT2EN, POL, RECALPF, REFCKON,
    RSF, SHPF, SUB1H, TSE, TSEDGE, TSF, TSIE, WUTE, WUTF, WUTIE, WUTWF, calibration, reg,
};

use crate::pwr::l090::testing::{Asleep, EXTI, PWR, RCC_BDCR, bench};
use crate::testing::{Bench, RCC_APBENR1, lsi_edge};
use crate::{Config, py32l090};

const RTC: u32 = 0x4000_2800;
/// PWR_CR1's DBP, and LPMS for Standby mode: RM section 5.4.1.
const DBP: u32 = 1 << 8;
const LPMS_STANDBY: u32 = 0b101;
/// RCC_BDCR after reset, with the LSI on, RM section 6.4.18.
const LSI_ON: u32 = 0x0200_2800 | 1 << 26;
/// RTCEN, and RTCSEL for the LSI.
const FROM_LSI: u32 = 1 << 15 | 0b10 << 8;
const BDRST: u32 = 1 << 16;
/// RM section 10.1.3.
const IRQ: u32 = 2;
/// PREDIV_A 0 and PREDIV_S 3: a tick of ck_apre at each edge of RTCCLK, and a
/// second every four.
const FAST: u32 = 3;
const NOON: u32 = 0x12_00_00;
/// Friday, 1 January 2027.
const DATE: u32 = 0x27_A1_01;

/// The RTC on the LSI, whose first edge comes 150 us after cycle `started`.
struct Clocked {
    b: Bench,
    started: u64,
}

fn rtc() -> Clocked {
    let mut b = Bench::with(Config::new(py32l090::device()), RTC).enable(RCC_APBENR1, 1 << 28);
    b.or(PWR, DBP);
    let started = b.mcu.cycles();
    b.mcu.write(RCC_BDCR, Size::Word, LSI_ON).unwrap();
    b.at(started + 4000).or(RCC_BDCR, FROM_LSI);
    Clocked { b, started }
}

impl Clocked {
    fn edge(&self, k: u64) -> u64 {
        lsi_edge(self.started, k)
    }

    /// The first edge of RTCCLK after the cycle the chip is at.
    fn next(&self) -> u64 {
        (0..).find(|&k| self.edge(k) > self.b.mcu.cycles()).unwrap()
    }

    /// `bits` of the register at `offset` right before edge `k` and at it.
    #[track_caller]
    fn around(&mut self, k: u64, offset: u32, bits: u32) -> [u32; 2] {
        let edge = self.edge(k);
        [edge - 1, edge].map(|cycle| self.b.at(cycle).read(offset) & bits)
    }

    fn unlock(&mut self) -> &mut Bench {
        self.b.set(reg::WPR, KEY1).set(reg::WPR, KEY2)
    }

    /// Set the calendar to `time` on [`DATE`]. The edge from which it counts.
    #[track_caller]
    fn start(&mut self, prer: u32, cr: u32, time: u32) -> u64 {
        self.unlock().set(reg::ICSR, INIT);
        let ready = self.edge(self.next() + 2);
        self.b.at(ready).set(reg::PRER, prer).set(reg::CR, cr);
        self.b.set(reg::TR, time).set(reg::DR, DATE);
        let from = self.next() + 3;
        self.b.set(reg::ICSR, 0);
        from
    }
}

/// RM section 27.3.8.3: INITF takes about 3 cycles of RTCCLK, and the calendar
/// counts after 4. The first second is PREDIV_S + 1 ticks long.
#[test]
fn the_calendar_is_initialised_in_the_manuals_times() {
    let mut c = rtc();
    c.unlock().set(reg::ICSR, INIT);
    let taken = c.next();
    assert_eq!(c.around(taken + 2, reg::ICSR, INITF), [0, INITF]);
    c.b.set(reg::PRER, FAST).set(reg::CR, BYPSHAD).set(reg::TR, 0x235958).set(reg::DR, DATE);
    let from = c.next() + 3;
    c.b.set(reg::ICSR, 0);
    assert_eq!(c.around(from + 4, reg::TR, u32::MAX), [0x235958, 0x235959]);
    assert_eq!(c.around(from + 8, reg::DR, u32::MAX), [DATE, 0x27_C1_02]);
    assert_eq!(c.b.read(reg::ICSR) & INITS, INITS);
}

/// RM sections 27.3.8.4, 27.3.8.5 and 27.6.4: ALRAWF, ALRBWF and WUTWF are set
/// 3 cycles of RTCCLK after their enable is cleared, and WUTWF falls 3 after it
/// is set. They guard the registers of their timer.
#[test]
fn the_write_flags_follow_the_enables_three_cycles_later() {
    let mut c = rtc();
    let all = ALRAWF | ALRBWF | WUTWF;
    c.start(FAST, 0, NOON);
    assert_eq!(c.b.read(reg::ICSR) & all, all);
    c.b.set(reg::ALRMAR, MSK4).set(reg::ALRMBR, MSK4);
    c.b.set(reg::WUTR, 100).set(reg::CR, WUTE | ALRAE | ALRBE);
    let taken = c.next();
    assert_eq!(c.around(taken + 2, reg::ICSR, all), [WUTWF, 0]);
    for (offset, what) in [(reg::ALRMAR, "write flag"), (reg::WUTR, "WUTWF")] {
        assert!(c.b.refused(offset, 0).contains(what));
    }
    c.b.set(reg::CR, 0);
    let taken = c.next();
    assert_eq!(c.around(taken + 2, reg::ICSR, all), [0, all]);
}

/// RM section 27.3.7: the wake-up timer counts RTCCLK over 16, 8, 4 or 2, or
/// ck_spre, and WUTF comes every WUT + 1 of them.
#[test]
fn the_wake_up_timer_sets_wutf_every_wut_plus_one_periods() {
    for (wucksel, period) in [(0b000, 16), (0b001, 8), (0b010, 4), (0b011, 2), (0b100, 4)] {
        let mut c = rtc();
        c.start(FAST, 0, NOON);
        c.b.set(reg::WUTR, 9).set(reg::CR, WUTE | WUTIE | wucksel);
        let taken = c.next();
        let rises = (taken..).find(|&k| c.around(k, reg::SR, WUTF) == [0, WUTF]).unwrap();
        // Section 27.6.6, and the 3 cycles of section 27.3.8.4.
        let first = rises - taken;
        assert!((9 * period..=10 * period + 3).contains(&first), "{first} with {wucksel}");
        assert!(c.b.requests(IRQ));
        c.b.set(reg::SCR, WUTF);
        assert!(!c.b.requests(IRQ));
        assert_eq!(c.around(rises + 10 * period, reg::SR, WUTF), [0, WUTF]);
    }
}

/// RM sections 27.3.6 and 27.6.15: both alarms compare the fields that MSKx
/// leaves, and with MASKSS the sub-seconds too. Section 27.5: both request the
/// interrupt.
#[test]
fn both_alarms_match_the_calendar() {
    let mut c = rtc();
    let from = c.start(FAST, 0, NOON);
    // At 12:00:02, and at every second with SS at 1.
    c.b.set(reg::ALRMAR, MSK4 | 0x12_00_02);
    c.b.set(reg::ALRMBR, MSK4 | MSK3 | MSK2 | MSK1).set(reg::ALRMBSSR, 2 << 24 | 1);
    c.b.set(reg::CR, ALRAE | ALRAIE | ALRBE | ALRBIE);
    assert_eq!(c.around(from + 2, reg::SR, ALRAF | ALRBF), [0, ALRBF]);
    assert!(c.b.requests(IRQ));
    assert_eq!(c.b.read(reg::MISR), ALRBF);
    assert_eq!(c.around(from + 8, reg::SR, ALRAF), [0, ALRAF]);
    c.b.set(reg::SCR, ALRAF | ALRBF);
    assert_eq!((c.b.read(reg::SR), c.b.requests(IRQ)), (0, false));
}

/// RM section 27.6.7: ADD1H and SUB1H change the hour with the next second, and
/// read as 0.
#[test]
fn the_calendar_gains_and_loses_an_hour() {
    let mut c = rtc();
    let from = c.start(FAST, BYPSHAD, NOON);
    for (bit, hours) in [(ADD1H, [0x12, 0x13]), (SUB1H, [0x13, 0x12])] {
        let edge = c.edge(from.max(c.next()) + 9);
        c.b.at(edge).set(reg::CR, BYPSHAD | bit);
        assert_eq!(c.b.read(reg::CR), BYPSHAD);
        let next = from + (c.next() - from).next_multiple_of(4);
        assert_eq!(c.around(next, reg::TR, 0x3F_0000), hours.map(|hour| hour << 16));
    }
}

/// RM sections 27.3.11 and 27.6.10: RTC_SHIFTR delays the clock by SUBFS /
/// (PREDIV_S + 1) seconds, and with ADD1S advances it by the rest of a second.
/// SHPF is set meanwhile.
#[test]
fn a_shift_moves_the_calendar_by_parts_of_a_second() {
    for (value, ticks) in [(1, -1), (ADD1S | 1, 3)] {
        let mut c = rtc();
        let from = c.start(FAST, BYPSHAD, NOON);
        let edge = c.edge(from + 8);
        assert_eq!(c.b.at(edge).ticks(), 8);
        c.b.set(reg::SHIFTR, value);
        assert_eq!(c.b.read(reg::ICSR) & SHPF, SHPF);
        let edge = c.edge(from + 16);
        assert_eq!(c.b.at(edge).ticks(), 16 + ticks, "{value:#x}");
        assert_eq!(c.b.read(reg::ICSR) & SHPF, 0);
    }
}

impl Bench {
    /// The ticks of ck_apre since noon, with PREDIV_S at [`FAST`].
    fn ticks(&mut self) -> i64 {
        let (ss, tr) = (self.read(reg::SSR), self.read(reg::TR));
        i64::from(4 * (tr & 0xF)) + 3 - i64::from(ss)
    }
}

/// RM section 27.3.13: over 2^20 cycles of RTCCLK, CALP adds 512 of them and
/// CALM masks as many as it says: a quarter of that in eight seconds. RECALPF
/// is set until the new value counts.
#[test]
fn the_smooth_calibration_adds_and_masks_cycles() {
    use calibration::{CALM, CALP};
    for (calr, gained) in [(0, 0), (CALP, 128), (CALM & 0x100, -64), (CALP | 0x100, 64)] {
        let mut c = rtc();
        // ck_apre is RTCCLK / 4, and a second 8192 of it.
        let from = c.start(3 << 16 | 8191, BYPSHAD, NOON);
        let edge = c.edge(from);
        c.b.at(edge).set(reg::CALR, calr);
        assert_eq!(c.b.read(reg::ICSR) & RECALPF, RECALPF);
        let edge = c.edge(from + (1 << 18));
        c.b.at(edge);
        assert_eq!((c.b.read(reg::CALR), c.b.read(reg::ICSR) & RECALPF), (calr, 0));
        let (ss, tr) = (c.b.read(reg::SSR), c.b.read(reg::TR));
        let counted = 4 * (8192 * i64::from(tr & 0xF) + 8191 - i64::from(ss));
        assert!((counted - (1 << 18) - gained).abs() <= 4, "{calr:#x}: {counted}");
    }
}

/// RM section 27.3.8.2: the registers take writes with DBP and the keys only.
/// Writes without the keys are ignored.
#[test]
fn the_registers_are_write_protected() {
    let mut c = rtc();
    c.b.set(reg::ICSR, INIT);
    assert_eq!(c.b.read(reg::ICSR) & INIT, 0);
    c.unlock().set(reg::WPR, 0).set(reg::WUTR, 1);
    assert_eq!(c.b.read(reg::WUTR), 0xFFFF);
    let cr1 = c.b.mcu.read(PWR, Size::Word).unwrap();
    c.b.mcu.write(PWR, Size::Word, cr1 & !DBP).unwrap();
    assert!(c.b.refused(reg::WPR, KEY1).contains("DBP"));
}

/// RM section 27.3.10: a system reset leaves the calendar and the registers
/// alone but for INIT, INITF and RSF, and resets the shadow registers. BDRST
/// resets all.
#[test]
fn only_a_backup_domain_reset_resets_the_registers() {
    let mut c = rtc();
    let from = c.start(FAST, 0, NOON);
    c.b.set(reg::WUTR, 5).set(reg::CR, BYPSHAD);
    c.b.system_reset();
    c.b.or(RCC_APBENR1, 1 << 28).or(PWR, DBP);
    assert_eq!((c.b.read(reg::WUTR), c.b.read(reg::CR)), (5, BYPSHAD));
    assert!(c.edge(from) < c.b.mcu.cycles() && c.b.read(reg::TR) > NOON);
    // The keys too: section 27.3.8.2.
    c.b.set(reg::WUTR, 6);
    assert_eq!(c.b.read(reg::WUTR), 6);
    c.b.or(RCC_BDCR, BDRST);
    c.b.mcu.write(RCC_BDCR, Size::Word, LSI_ON).unwrap();
    let registers = [reg::WUTR, reg::CR, reg::DR].map(|offset| c.b.read(offset));
    assert_eq!(registers, [0xFFFF, 0, 0x2101]);
}

/// RM section 27.6.7: bit 31 of RTC_CR, OUT2EN of others, is reserved. The
/// model has no reference clock and no switch to VBAT.
#[test]
fn what_the_model_does_not_have_is_refused() {
    let mut c = rtc();
    c.start(FAST, 0, NOON);
    for (bits, what) in [(OUT2EN, "a reserved bit"), (REFCKON, "REFCKON"), (ITSE, "ITSE")] {
        assert!(c.b.refused(reg::CR, bits).contains(what));
    }
}

/// The chip with a driver on PA8.
fn with_pa8() -> (Clocked, DriverId) {
    let mut c = rtc();
    let part = c.b.mcu.sim.component_add("bench", None);
    c.b.mcu.sim.rails_set(part, c.b.mcu.rails);
    let net = c.b.mcu.pad("PA8").unwrap();
    let driver = c.b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    (c, driver)
}

/// RM section 27.3.3: PA8 carries TAMPALRM with OSEL, which is the alarm's flag
/// or with POL its inverse, and CALIB with COE, whatever the GPIO's setup.
/// Section 27.3.15: CALIB is RTCCLK / 64 with PREDIV_A at 0x7F.
#[test]
fn pa8_carries_the_outputs() {
    let mut c = rtc();
    let level = |c: &Clocked| c.b.mcu.nets().level(c.b.mcu.pad("PA8").unwrap());
    let from = c.start(FAST, 0, NOON);
    c.b.set(reg::ALRMAR, MSK4 | 0x12_00_01);
    let alarm = 0b01 << OSEL.trailing_zeros();
    c.b.set(reg::CR, ALRAE | alarm);
    let edge = c.edge(from + 4);
    c.b.at(edge - 1);
    assert_eq!(level(&c), Level::Low);
    c.b.at(edge + 1);
    assert_eq!(level(&c), Level::High);
    c.b.set(reg::CR, ALRAE | alarm | POL);
    c.b.at(edge + 3);
    assert_eq!(level(&c), Level::Low);

    let mut c = rtc();
    let from = c.start(0x7F_00FF, 0, NOON);
    let start = c.edge(from);
    c.b.at(start).set(reg::CR, COE);
    let edges = (1..=1000).map(|k| c.edge(from + k));
    let edges = edges.collect::<Vec<_>>();
    let mut highs = Vec::new();
    for edge in edges {
        c.b.at(edge + 100);
        highs.push(level(&c) == Level::High);
    }
    let rises = (1..highs.len()).filter(|&k| highs[k] && !highs[k - 1]).collect::<Vec<_>>();
    assert!(rises.len() > 10 && rises.windows(2).all(|pair| pair[1] - pair[0] == 64));
}

/// RM section 27.3.14: an edge on RTC_TS, which TSEDGE selects, saves the
/// calendar, and sets TSF within 4 cycles of ck_apre. TSIE requests the
/// interrupt. Setting TSE at the active level is no event in the model.
#[test]
fn pa8_takes_timestamps() {
    for (edge, [idle, active]) in
        [(0, [Drive::Low, Drive::High]), (TSEDGE, [Drive::High, Drive::Low])]
    {
        let (mut c, pa8) = with_pa8();
        c.b.mcu.drive(pa8, active);
        let from = c.start(FAST, 0, NOON);
        let start = c.edge(from);
        c.b.at(start).set(reg::CR, edge).set(reg::CR, TSE | TSIE | edge);
        let later = c.edge(from + 6);
        c.b.at(later);
        assert_eq!(c.b.read(reg::SR), 0);
        c.b.mcu.drive(pa8, idle);
        let event = c.edge(from + 9) + 10;
        c.b.at(event).mcu.drive(pa8, active);
        let rises = (from + 10..from + 14).find(|&k| c.around(k, reg::SR, TSF) == [0, TSF]);
        assert!(rises.is_some() && c.b.requests(IRQ));
        let stamp = [reg::TSTR, reg::TSDR, reg::TSSSR].map(|offset| c.b.read(offset));
        assert_eq!(stamp, [0x12_00_02, DATE & 0xFFFF, 0]);
        c.b.set(reg::SCR, TSF);
        assert_eq!((c.b.read(reg::TSTR), c.b.requests(IRQ)), (0, false));
        assert!(c.b.refused(reg::CR, TSE | edge | OSEL).contains("RTC_TS"));
    }
}

const EXTI_IMR: u32 = EXTI + 0x18;
const EXTI_EMR: u32 = EXTI + 0x1C;
/// RM section 10.2.4.3: EXTI's line of the RTC.
const LINE: u32 = 1 << 20;

/// The chip of the tests of deep sleep, which PA1 does not wake, with the
/// wake-up timer to set WUTF with its interrupt `ms` milliseconds later.
fn waking(ms: u32) -> Asleep {
    let mut b = bench();
    b.set(EXTI, 0).cr1(0, DBP).set(RCC_BDCR, LSI_ON).after(Time::from_ms(1));
    b.modify(RCC_BDCR, 0, FROM_LSI).set(RTC + reg::WPR, KEY1).set(RTC + reg::WPR, KEY2);
    b.set(RTC + reg::WUTR, ms * 32_768 / 2000).set(RTC + reg::CR, WUTE | WUTIE | 0b011);
    b
}

/// RM sections 27.4 and 27.5: the RTC counts on in the Stop modes, and its
/// interrupt wakes the chip, through EXTI's line 20.
#[test]
fn the_wake_up_timer_wakes_the_chip_from_every_stop_mode() {
    for mode in 1..=4 {
        let mut b = waking(5);
        b.cr1(0, DBP | mode).sleep().after(Time::from_ms(4));
        assert_eq!(b.level("PB5"), Level::Low, "Stop {}", mode - 1);
        b.after(Time::from_ms(2));
        assert_eq!(b.level("PB5"), Level::High, "Stop {}", mode - 1);
        assert_eq!(b.read(RTC + reg::SR), WUTF);
    }
    let mut b = waking(5);
    b.modify(EXTI_IMR, LINE, 0).modify(EXTI_EMR, LINE, 0).cr1(0, DBP | 1);
    assert!(b.refused().contains("line 20 masked in EXTI_IMR"));
}

/// The same from Standby mode, and the RTC keeps its registers.
#[test]
fn the_wake_up_timer_wakes_the_chip_from_standby_mode() {
    let mut b = waking(5);
    b.cr1(0, DBP | LPMS_STANDBY).sleep().after(Time::from_ms(4));
    assert_eq!(b.level("PB5"), Level::Floating);
    b.after(Time::from_ms(2));
    assert_eq!(b.level("PB5"), Level::High);
    b.modify(RCC_APBENR1, 0, 1 << 28);
    assert_eq!(b.read(RTC + reg::SR), WUTF);
    assert_eq!(b.read(RTC + reg::CR), WUTE | WUTIE | 0b011);
    // SBF, and no flag of a wake-up pin: RM section 5.4.5.
    assert_eq!(b.read(PWR + 0x10) & 0x1FF, 1 << 8);
}

/// RM section 27.3.5: the shadow registers are updated within 4 cycles of
/// RTCCLK after Stop mode.
#[test]
fn the_shadow_registers_follow_after_stop_mode() {
    let mut b = waking(50);
    b.set(RTC + reg::CR, 0b011).set(RTC + reg::ICSR, INIT).after(Time::from_us(150));
    b.set(RTC + reg::PRER, FAST).set(RTC + reg::TR, NOON).set(RTC + reg::DR, DATE);
    b.set(RTC + reg::ICSR, 0).after(Time::from_ms(1));
    b.set(RTC + reg::CR, WUTE | WUTIE | 0b011).cr1(0, DBP | 1).sleep();
    b.after(Time::from_ms(49));
    while b.level("PB5") != Level::High {
        b.after(Time::from_us(10));
    }
    assert!(b.read(RTC + reg::TR) < 0x12_00_12 && b.read(RTC + reg::DR) == DATE);
    b.set(RTC + reg::ICSR, 0).after(Time::from_us(4 * 31));
    assert_eq!(b.read(RTC + reg::ICSR) & RSF, RSF);
    assert!(b.read(RTC + reg::TR) > 0x12_05_00);
}
