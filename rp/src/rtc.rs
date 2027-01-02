//! The real-time clock: RP2040 datasheet section 4.8.
//!
//! The RTC counts seconds of `clk_rtc`, divided by CLKDIV_M1 + 1, into a
//! date and a time in seven fields (table 572), and raises its interrupt
//! while they match the alarm. Its registers are in the `clk_sys` domain,
//! and what they set reaches the RTC "2 clk_rtc clock periods" after the
//! write (section 4.8.4): the enable, FORCE_NOTLEAPYEAR and the alarm's
//! MATCH_ENA. RTC_ACTIVE and MATCH_ACTIVE show when they have arrived. A
//! LOAD takes the setup registers a period later.
//!
//! An RP2040 B1 showed that, and how the seconds count: the first ends two
//! periods of `clk_rtc` after the RTC starts, whatever CLKDIV_M1 is, and a
//! LOAD while the RTC runs does not change when a second ends.
//!
//! The RTC works out its state up to the time of each access, as the
//! timer does. [`run`], an `async` function, wakes for what is on its way
//! from the registers, and for each second while the alarm is enabled, so
//! that the interrupt follows the match.
//!
//! # What is modelled
//!
//! The date and time count up a second at a time, with days of 28, 29,
//! 30 or 31 (section 4.8.2), and the day of the week counts on from what
//! was loaded. RTC_0 latches the date for RTC_1 (section 4.8.5.3). The
//! alarm matches on the fields that IRQ_SETUP_0 and IRQ_SETUP_1 enable,
//! and INTR has the match while MATCH_ACTIVE. Nothing in the datasheet
//! clears INTR, so it is a level: the interrupt lasts while the time
//! matches.
//!
//! Not modelled, and faults: a write that has to reach the RTC while
//! `clk_rtc` does not run, enabling the RTC with a `clk_rtc` above the
//! 65536 Hz of section 4.8.4, a change of CLKDIV_M1 while the RTC is
//! enabled ("not recommended"), of the alarm while MATCH_ENA is set
//! ("Don't change any other value while this one is enabled"), and of
//! `clk_rtc` while the RTC is enabled or a write is on its way. A LOAD of
//! values out of range, which "may cause unexpected behaviour" (section
//! 4.8.1), a year past 4095, and a read of the time before a LOAD, or of
//! RTC_1 before a read of RTC_0 latched it, fault too. Waking the chip
//! from the DORMANT state needs a `clk_rtc` from a pin: see
//! [`crate::clocks::dormant`].
//!
//! A `clk_rtc` that comes from a clock on a pin has that clock's edges. A write
//! arrives with one of them, and so the seconds end with one too: with a clock
//! of 1 Hz, at each of its rising edges.
// TODO: measure on hardware: the phase of any other clk_rtc against the write
// that crosses to it (the model: as late as it can be), when the first second
// ends after the RTC was disabled and starts again (the model: as from reset),
// how old the time is that a read returns (the model: the RTC's at the read),
// and whether INTR is a level or is held until MATCH_ENA is cleared (the
// model: a level).

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::Square;
use microsim_core::sim::{Time, first};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused, Requests};
use crate::clocks::dormant::NEVER;

const CLKDIV_M1: u32 = 0x00;
const SETUP_0: u32 = 0x04;
const SETUP_1: u32 = 0x08;
const CTRL: u32 = 0x0C;
const IRQ_SETUP_0: u32 = 0x10;
const IRQ_SETUP_1: u32 = 0x14;
const RTC_1: u32 = 0x18;
const RTC_0: u32 = 0x1C;
const INTR: u32 = 0x20;
const INTE: u32 = 0x24;
const INTF: u32 = 0x28;
const INTS: u32 = 0x2C;

/// The registers the model implements. RTC_1 and RTC_0 reset to "undef"
/// (tables 580 and 581).
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CLKDIV_M1", offset: CLKDIV_M1, reset: Some(0) },
    Modelled { name: "SETUP_0", offset: SETUP_0, reset: Some(0) },
    Modelled { name: "SETUP_1", offset: SETUP_1, reset: Some(0) },
    Modelled { name: "CTRL", offset: CTRL, reset: Some(0) },
    Modelled { name: "IRQ_SETUP_0", offset: IRQ_SETUP_0, reset: Some(0) },
    Modelled { name: "IRQ_SETUP_1", offset: IRQ_SETUP_1, reset: Some(0) },
    Modelled { name: "RTC_1", offset: RTC_1, reset: None },
    Modelled { name: "RTC_0", offset: RTC_0, reset: None },
    Modelled { name: "INTR", offset: INTR, reset: Some(0) },
    Modelled { name: "INTE", offset: INTE, reset: Some(0) },
    Modelled { name: "INTF", offset: INTF, reset: Some(0) },
    Modelled { name: "INTS", offset: INTS, reset: Some(0) },
];

// SETUP_0, IRQ_SETUP_0 and RTC_1: YEAR, MONTH and DAY (tables 575, 578 and
// 580).
const DATE_BITS: u32 = 0xFFF << 12 | 0xF << 8 | 0x1F;
// SETUP_1, IRQ_SETUP_1 and RTC_0: DOTW, HOUR, MIN and SEC (tables 576,
// 579 and 581).
const TIME_BITS: u32 = 0x7 << 24 | 0x1F << 16 | 0x3F << 8 | 0x3F;

// CTRL (table 577).
const FORCE_NOTLEAPYEAR: u32 = 1 << 8;
const LOAD: u32 = 1 << 4;
const RTC_ACTIVE: u32 = 1 << 1;
const RTC_ENABLE: u32 = 1 << 0;

// IRQ_SETUP_0 (table 578).
const MATCH_ACTIVE: u32 = 1 << 29;
const MATCH_ENA: u32 = 1 << 28;
const YEAR_ENA: u32 = 1 << 26;
const MONTH_ENA: u32 = 1 << 25;
const DAY_ENA: u32 = 1 << 24;
// IRQ_SETUP_1 (table 579).
const DOTW_ENA: u32 = 1 << 31;
const HOUR_ENA: u32 = 1 << 30;
const MIN_ENA: u32 = 1 << 29;
const SEC_ENA: u32 = 1 << 28;

/// The RTC's bit in INTR, INTE, INTF and INTS (tables 582 to 585).
const RTC: u32 = 1;

/// The fastest `clk_rtc`: "any integer frequency in the range 1…65536 Hz"
/// (section 4.8.4).
const MAX_HZ: u64 = 65_536;

/// The periods of `clk_rtc` that a write takes to arrive: "2 clk_rtc clock
/// periods" (section 4.8.4).
const ARRIVAL: u64 = 2;

/// Those after which a LOAD has set the time. On an RP2040 B1, the time changed
/// 2.2 to 2.9 periods after the write.
const LOADED: u64 = 3;

/// Those after which the first second ends, from when the RTC starts. On an
/// RP2040 B1, it ended 3.1 to 3.9 periods after the write of RTC_ENABLE.
const FIRST_SECOND: u64 = 2;

/// Picoseconds in a second.
const PS: u128 = 1_000_000_000_000;

/// A date and a time, in the fields of table 572.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct DateTime {
    year: u32,
    month: u32,
    day: u32,
    /// The day of the week, "Sunday = 0".
    dotw: u32,
    hour: u32,
    min: u32,
    sec: u32,
}

impl DateTime {
    /// The date and time in the layout of SETUP_0 and SETUP_1, as of
    /// IRQ_SETUP_0 and IRQ_SETUP_1 and of RTC_1 and RTC_0.
    fn from_registers(date: u32, time: u32) -> DateTime {
        DateTime {
            year: date >> 12 & 0xFFF,
            month: date >> 8 & 0xF,
            day: date & 0x1F,
            dotw: time >> 24 & 0x7,
            hour: time >> 16 & 0x1F,
            min: time >> 8 & 0x3F,
            sec: time & 0x3F,
        }
    }

    /// The date, as RTC_1 has it.
    fn date(&self) -> u32 {
        self.year << 12 | self.month << 8 | self.day
    }

    /// The time, as RTC_0 has it.
    fn time(&self) -> u32 {
        self.dotw << 24 | self.hour << 16 | self.min << 8 | self.sec
    }

    /// The days of the month: "If the current value of YEAR in SETUP_0 is
    /// evenly divisible by 4, a leap year is detected", unless
    /// FORCE_NOTLEAPYEAR (section 4.8.2).
    fn days_in_month(&self, not_leap: bool) -> u32 {
        match self.month {
            2 if self.year.is_multiple_of(4) && !not_leap => 29,
            2 => 28,
            4 | 6 | 9 | 11 => 30,
            _ => 31,
        }
    }

    /// Whether each field has a legal value (table 572).
    fn legal(&self, not_leap: bool) -> bool {
        (1..=12).contains(&self.month)
            && (1..=self.days_in_month(not_leap)).contains(&self.day)
            && self.dotw <= 6
            && self.hour <= 23
            && self.min <= 59
            && self.sec <= 59
    }

    /// One second later. The day of the week counts on with the day: "it
    /// will only increment the existing value" (section 4.8.1.1).
    fn tick(&mut self, not_leap: bool) -> Result<(), &'static str> {
        self.sec += 1;
        if self.sec < 60 {
            return Ok(());
        }
        (self.sec, self.min) = (0, self.min + 1);
        if self.min < 60 {
            return Ok(());
        }
        (self.min, self.hour) = (0, self.hour + 1);
        if self.hour < 24 {
            return Ok(());
        }
        (self.hour, self.dotw) = (0, (self.dotw + 1) % 7);
        self.day += 1;
        if self.day <= self.days_in_month(not_leap) {
            return Ok(());
        }
        (self.day, self.month) = (1, self.month + 1);
        if self.month <= 12 {
            return Ok(());
        }
        if self.year == 0xFFF {
            return Err("the RTC's year past 4095");
        }
        (self.month, self.year) = (1, self.year + 1);
        Ok(())
    }

    /// Whether the fields that `irq_setup_0` and `irq_setup_1` enable
    /// match: "individual enables for each time field" (section 4.8.3).
    fn matches(&self, irq_setup_0: u32, irq_setup_1: u32) -> bool {
        let alarm = DateTime::from_registers(irq_setup_0, irq_setup_1);
        let fields = [
            (irq_setup_0 & YEAR_ENA, self.year, alarm.year),
            (irq_setup_0 & MONTH_ENA, self.month, alarm.month),
            (irq_setup_0 & DAY_ENA, self.day, alarm.day),
            (irq_setup_1 & DOTW_ENA, self.dotw, alarm.dotw),
            (irq_setup_1 & HOUR_ENA, self.hour, alarm.hour),
            (irq_setup_1 & MIN_ENA, self.min, alarm.min),
            (irq_setup_1 & SEC_ENA, self.sec, alarm.sec),
        ];
        fields.iter().all(|&(enabled, now, at)| enabled == 0 || now == at)
    }
}

/// `clk_rtc`, as its generator makes it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RtcClock {
    /// The frequency of its source in hertz.
    pub src_hz: u64,
    /// The whole number that divides it.
    pub div: u64,
    /// The clock on a pin that its source is, whose edges are known.
    pub on_pin: Option<Square>,
}

impl RtcClock {
    /// The time `periods` periods of `clk_rtc` take, rounded up.
    fn periods(&self, periods: u64) -> Time {
        let ps = u128::from(periods) * u128::from(self.div) * PS;
        Time::from_ps(ps.div_ceil(u128::from(self.src_hz)) as u64)
    }

    /// The end of `periods` periods of `clk_rtc` from `now`. With a clock on a
    /// pin as its source, that is the source's last rising edge within them.
    fn after(&self, now: Time, periods: u64) -> Time {
        let edge = self.on_pin.and_then(|clock| clock.rises().nth_after(now, periods * self.div));
        edge.unwrap_or_else(|| now + self.periods(periods))
    }
}

/// A write on its way to the RTC's domain.
#[derive(Clone, Copy, Debug)]
enum Crossing {
    /// A write of RTC_ENABLE and FORCE_NOTLEAPYEAR.
    Ctrl(u32),
    /// A LOAD of the setup registers.
    Load,
    /// A write of MATCH_ENA.
    Match(bool),
}

#[derive(Clone)]
pub(crate) struct Rtc {
    /// The number of its interrupt.
    interrupt: u32,
    clkdiv_m1: u32,
    setup_0: u32,
    setup_1: u32,
    /// CTRL as written: RTC_ENABLE and FORCE_NOTLEAPYEAR.
    ctrl: u32,
    /// IRQ_SETUP_0 as written, without MATCH_ACTIVE, and IRQ_SETUP_1.
    irq_setup_0: u32,
    irq_setup_1: u32,
    inte: u32,
    intf: u32,
    /// `clk_rtc` as it was when the RTC came to need it, which cannot
    /// change while it does.
    clock: Option<RtcClock>,
    /// The writes on their way, and when each arrives.
    crossing: VecDeque<(Time, Crossing)>,
    // The RTC's own domain.
    /// The date and time, once a LOAD has set them.
    now: Option<DateTime>,
    /// RTC_ACTIVE.
    active: bool,
    /// FORCE_NOTLEAPYEAR, as it has arrived.
    not_leap: bool,
    /// MATCH_ACTIVE.
    matching: bool,
    /// The time that the first second ends at, and how many have been counted.
    first: Time,
    seconds: u64,
    /// The date RTC_0 latched for RTC_1.
    latched: Option<u32>,
    /// INTR.
    intr: u32,
    requests: Requests,
}

impl Rtc {
    pub(crate) fn new(interrupt: u32) -> Rtc {
        Rtc {
            interrupt,
            clkdiv_m1: 0,
            setup_0: 0,
            setup_1: 0,
            ctrl: 0,
            irq_setup_0: 0,
            irq_setup_1: 0,
            inte: 0,
            intf: 0,
            clock: None,
            crossing: VecDeque::new(),
            now: None,
            active: false,
            not_leap: false,
            matching: false,
            first: Time::ZERO,
            seconds: 0,
            latched: None,
            intr: 0,
            requests: Requests::default(),
        }
    }

    /// Whether the RTC needs `clk_rtc`: it is enabled or running, or a
    /// write is on its way to it.
    fn busy(&self) -> bool {
        self.ctrl & RTC_ENABLE != 0 || self.active || !self.crossing.is_empty()
    }

    /// The length of a second of the RTC: CLKDIV_M1 + 1 periods of
    /// `clk_rtc`, as a fraction of picoseconds.
    fn second(&self, clock: RtcClock) -> (u128, u128) {
        let periods = u128::from(self.clkdiv_m1) + 1;
        (periods * u128::from(clock.div) * PS, u128::from(clock.src_hz))
    }

    /// The time that the next second ends at, rounded up.
    fn end_of_second(&self) -> Option<Time> {
        let (ps, hz) = self.second(self.clock?);
        let after = (u128::from(self.seconds) * ps).div_ceil(hz);
        Some(self.first + Time::from_ps(after as u64))
    }

    /// Count the seconds that end by `until`.
    fn count(&mut self, until: Time) -> Result<(), &'static str> {
        let (Some(clock), true) = (self.clock, self.active) else {
            return Ok(());
        };
        let (ps, hz) = self.second(clock);
        if until < self.first {
            return Ok(());
        }
        let elapsed = u128::from((until - self.first).as_ps());
        let seconds = 1 + (elapsed * hz / ps) as u64;
        while self.seconds < seconds {
            self.seconds += 1;
            if let Some(now) = self.now.as_mut() {
                now.tick(self.not_leap)?;
            }
        }
        Ok(())
    }

    /// Have the write `crossing` arrive at `at`.
    fn arrive(&mut self, at: Time, crossing: Crossing) -> Result<(), &'static str> {
        match crossing {
            Crossing::Ctrl(value) => {
                self.not_leap = value & FORCE_NOTLEAPYEAR != 0;
                let enable = value & RTC_ENABLE != 0;
                if let (true, false, Some(clock)) = (enable, self.active, self.clock) {
                    (self.first, self.seconds) = (clock.after(at, FIRST_SECOND), 0);
                }
                self.active = enable;
            }
            Crossing::Load => {
                let load = DateTime::from_registers(self.setup_0, self.setup_1);
                if !load.legal(self.not_leap) {
                    // "Illegal values may cause unexpected behaviour"
                    // (section 4.8.1).
                    return Err("a LOAD of the RTC with a value out of range");
                }
                self.now = Some(load);
            }
            Crossing::Match(enable) => self.matching = enable,
        }
        Ok(())
    }

    /// Work the RTC out up to `cx.cycle`, and have INTR and the interrupt
    /// follow it.
    fn settle(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.settle_until(cx.clock.time_of_edge(cx.cycle))?;
        self.requests.set(cx.cycle, u32::from(self.ints() != 0));
        Ok(())
    }

    /// Work the RTC out up to `until`, and have INTR follow it.
    fn settle_until(&mut self, until: Time) -> Result<(), &'static str> {
        while let Some(&(at, crossing)) = self.crossing.front() {
            if at > until {
                break;
            }
            self.count(at)?;
            self.arrive(at, crossing)?;
            self.crossing.pop_front();
        }
        self.count(until)?;
        let matched = self.now.is_some_and(|now| now.matches(self.irq_setup_0, self.irq_setup_1));
        self.intr = u32::from(self.matching && matched);
        if !self.busy() {
            self.clock = None;
        }
        Ok(())
    }

    /// INTS: "Interrupt status after masking & forcing".
    fn ints(&self) -> u32 {
        (self.intr | self.intf) & self.inte
    }

    /// Tell the clocks until when the RTC needs `clk_rtc`: for as long as
    /// it is enabled, and else until the last write on its way arrives.
    fn share(&self, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        let free_from = match self.ctrl & RTC_ENABLE {
            0 => Some(self.crossing.back().map_or(now, |&(at, _)| at)),
            _ => None,
        };
        if cx.shared::<Shared>().rtc_free_from != free_from {
            cx.shared_mut::<Shared>().rtc_free_from = free_from;
        }
    }

    /// Send the write `crossing` on its way to the RTC.
    fn cross(&mut self, crossing: Crossing, cx: &mut BusCx) -> Result<(), Refused> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let clock = match self.clock {
            Some(clock) => clock,
            None => {
                let Some(clock) = cx.shared::<Shared>().clocks.rtc_clock(now) else {
                    return Err(Refused::Unmodelled(
                        "a write to the RTC while clk_rtc does not run",
                    ));
                };
                clock
            }
        };
        self.clock = Some(clock);
        let periods = if matches!(crossing, Crossing::Load) { LOADED } else { ARRIVAL };
        let at = clock.after(now, periods);
        let behind = self.crossing.iter().take_while(|&&(other, _)| other <= at).count();
        self.crossing.insert(behind, (at, crossing));
        self.share(cx);
        Ok(())
    }

    /// When the task next has to work the RTC out: when the next write arrives,
    /// and at the end of each second while the alarm is enabled.
    fn next_at(&self) -> Option<Time> {
        let arrival = self.crossing.front().map(|&(at, _)| at);
        let second = (self.active && (self.matching || self.irq_setup_0 & MATCH_ENA != 0))
            .then(|| self.end_of_second())
            .flatten();
        [arrival, second].into_iter().flatten().min()
    }

    /// The edge of the system clock for that.
    fn next(&self, cx: &BusCx) -> Option<u64> {
        Some(cx.clock.edge_at_or_after(self.next_at()?).max(cx.cycle + 1))
    }

    /// As the chip's clocks stop at `cx.cycle`, work out when the interrupt
    /// comes that restarts them.
    fn wake_find(&self, cx: &mut BusCx) -> Result<(), &'static str> {
        let mut rtc = self.clone();
        rtc.settle_until(cx.time())?;
        if rtc.ints() != 0 {
            return Err("the DORMANT state while the RTC requests its interrupt");
        }
        while let Some(at) = rtc.next_at().filter(|&at| at < NEVER && rtc.inte != 0) {
            rtc.settle_until(at)?;
            if rtc.ints() != 0 {
                cx.shared_mut::<Shared>().timer_wakes_at = Some(at);
                break;
            }
        }
        Ok(())
    }
}

/// Keep the RTC worked out, for as long as the chip runs.
pub(crate) async fn run(cx: Cx<Bus<Rtc>>) {
    loop {
        let next = cx.access(|rtc, bus| {
            if rtc.in_reset(bus) {
                return Ok(None);
            }
            let now = bus.time();
            if bus.shared::<Shared>().clocks.is_dormant(now) {
                rtc.block.wake_find(bus)?;
            }
            rtc.block.settle(bus).map(|()| rtc.block.next(bus))
        });
        match next {
            Ok(Some(cycle)) => {
                first([cx.until(cycle), cx.written(), cx.clock_changed()]).await;
            }
            Ok(None) => {
                first([cx.written(), cx.clock_changed()]).await;
            }
            Err(what) => {
                cx.fault(PeripheralFault::Unmodelled { what });
                return;
            }
        }
    }
}

impl Block for Rtc {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.settle(cx).map_err(Refused::Unmodelled)?;
        let flag = |set: bool, flag: u32| if set { flag } else { 0 };
        match offset {
            CLKDIV_M1 => Ok(self.clkdiv_m1),
            SETUP_0 => Ok(self.setup_0),
            SETUP_1 => Ok(self.setup_1),
            CTRL => Ok(self.ctrl | flag(self.active, RTC_ACTIVE)),
            IRQ_SETUP_0 => Ok(self.irq_setup_0 | flag(self.matching, MATCH_ACTIVE)),
            IRQ_SETUP_1 => Ok(self.irq_setup_1),
            // "Reading RTC_0 latches the value of RTC_1" (section
            // 4.8.5.3).
            RTC_0 => {
                let Some(now) = self.now else {
                    return Err(Refused::Unmodelled("a read of the RTC's time before a LOAD"));
                };
                self.latched = Some(now.date());
                Ok(now.time())
            }
            RTC_1 => self
                .latched
                .ok_or(Refused::Unmodelled("a read of RTC_1 before a read of RTC_0 latched it")),
            INTR => Ok(self.intr),
            INTE => Ok(self.inte),
            INTF => Ok(self.intf),
            INTS => Ok(self.ints()),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.settle(cx).map_err(Refused::Unmodelled)?;
        match offset {
            CLKDIV_M1 => {
                let value = value & 0xFFFF;
                // "While it is possible to change CLKDIV_M1 while the RTC
                // is enabled, it is not recommended" (section 4.8.4).
                if value != self.clkdiv_m1 && self.busy() {
                    return Err(Refused::Unmodelled(
                        "a change of CLKDIV_M1 while the RTC is enabled",
                    ));
                }
                self.clkdiv_m1 = value;
            }
            SETUP_0 => self.setup_0 = value & DATE_BITS,
            SETUP_1 => self.setup_1 = value & TIME_BITS,
            CTRL => {
                let value = value & (FORCE_NOTLEAPYEAR | LOAD | RTC_ENABLE);
                // LOAD is "SC", self-clearing (table 577).
                let (load, value) = (value & LOAD != 0, value & !LOAD);
                let changes = value != self.ctrl;
                self.ctrl = value;
                let now = cx.clock.time_of_edge(cx.cycle);
                let clock = cx.shared::<Shared>().clocks.rtc_clock(now);
                let fast = clock.is_some_and(|clock| clock.src_hz > MAX_HZ * clock.div);
                if fast && (load || changes) && value & RTC_ENABLE != 0 {
                    return Err(Refused::Unmodelled("a clk_rtc above 65536 Hz"));
                }
                if changes {
                    self.cross(Crossing::Ctrl(value), cx)?;
                }
                if load {
                    self.cross(Crossing::Load, cx)?;
                }
            }
            IRQ_SETUP_0 | IRQ_SETUP_1 => {
                let (old_0, old_1) = (self.irq_setup_0, self.irq_setup_1);
                let (new_0, new_1) = match offset {
                    IRQ_SETUP_0 => {
                        (value & (MATCH_ENA | YEAR_ENA | MONTH_ENA | DAY_ENA | DATE_BITS), old_1)
                    }
                    _ => (old_0, value & (DOTW_ENA | HOUR_ENA | MIN_ENA | SEC_ENA | TIME_BITS)),
                };
                // MATCH_ENA: "Don't change any other value while this one
                // is enabled" (table 578).
                let others = (new_0 ^ old_0) & !MATCH_ENA != 0 || new_1 != old_1;
                if others && (old_0 & MATCH_ENA != 0 || self.matching) {
                    let what = "a change of the RTC's alarm while MATCH_ENA is set";
                    return Err(Refused::Unmodelled(what));
                }
                (self.irq_setup_0, self.irq_setup_1) = (new_0, new_1);
                if (new_0 ^ old_0) & MATCH_ENA != 0 {
                    self.cross(Crossing::Match(new_0 & MATCH_ENA != 0), cx)?;
                }
            }
            INTE => self.inte = value & RTC,
            INTF => self.intf = value & RTC,
            // Read-only in tables 580 to 582 and 585, which do not say what
            // a write does.
            RTC_1 | RTC_0 | INTR | INTS => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            _ => return Err(Refused::NoModel),
        }
        self.settle(cx).map_err(Refused::Unmodelled)
    }

    fn reset(&mut self) {
        *self = Rtc::new(self.interrupt);
    }

    /// An interrupt raised at one clock edge is requested from the next.
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle)) << self.interrupt
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests;
