//! The always-on timer: RP2350 datasheet section 12.10.
//!
//! A counter of 64 bits that counts ticks of a millisecond. Each tick is a
//! whole number of periods of the source, so that they come to the divisor on
//! average. The source is the low-power oscillator, or `clk_ref` while that
//! runs from the crystal oscillator.
//!
//! RUN "will start the timer running from the LPOSC". Another source, chosen
//! before or while the timer runs, takes over at the next tick, as "the newly
//! selected tick will be synchronised to the current tick". The "small error of
//! up to 2 periods of the newly selected clock" that this costs has no model.
//!
//! The alarm fires while it is enabled and the counter is at its time or past
//! it, as the Pico SDK says of a time in the past. So ALARM stays set if it is
//! cleared while that is still so.
//!
//! Not modelled, and faults: a tick or a reference from a pin, a source that is
//! chosen while it does not run, a divisor below 2, which "Must be >1", and a
//! write to what "must only be written" while the timer or its alarm is off.
//! Code that is not Secure has no access, so NONSEC_WRITE is a fault too.
// TODO: measure on hardware: what the source is after RUN is cleared and set
// again (the model: the LPOSC), what USING reads while the timer stands still
// (the model: 0), the phase of the first tick against the write of RUN, and
// whether ALARM can be cleared while the time is past the alarm's.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use crate::Shared;
use crate::bus::Refused;

const LPOSC_FREQ_KHZ_INT: u32 = 0x50;
const LPOSC_FREQ_KHZ_FRAC: u32 = 0x54;
const XOSC_FREQ_KHZ_INT: u32 = 0x58;
const XOSC_FREQ_KHZ_FRAC: u32 = 0x5C;
/// The time in four registers, its highest bits in the first.
const SET_TIME_63TO48: u32 = 0x60;
const SET_TIME_15TO0: u32 = 0x6C;
const READ_TIME_UPPER: u32 = 0x70;
const READ_TIME_LOWER: u32 = 0x74;
const ALARM_TIME_63TO48: u32 = 0x78;
const ALARM_TIME_15TO0: u32 = 0x84;
const TIMER: u32 = 0x88;

/// The first and the last register of the timer.
pub(super) const FIRST: u32 = LPOSC_FREQ_KHZ_INT;
pub(super) const LAST: u32 = TIMER;

/// Of TIMER (table 544).
const USING_LPOSC: u32 = 1 << 17;
const USING_XOSC: u32 = 1 << 16;
const USE_GPIO_1HZ: u32 = 1 << 13;
const USE_GPIO_1KHZ: u32 = 1 << 10;
const USE_XOSC: u32 = 1 << 9;
const USE_LPOSC: u32 = 1 << 8;
pub(super) const ALARM: u32 = 1 << 6;
const PWRUP_ON_ALARM: u32 = 1 << 5;
const ALARM_ENAB: u32 = 1 << 4;
const CLEAR: u32 = 1 << 2;
const RUN: u32 = 1 << 1;
const NONSEC_WRITE: u32 = 1 << 0;

/// Picoseconds in a second.
const PS: u128 = 1_000_000_000_000;

/// What the ticks are made from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Lposc,
    Xosc,
}

/// A divisor, in parts of 1/65536.
#[derive(Clone, Copy)]
struct Divisor(u64);

impl Divisor {
    /// With `value` as its whole part, or as its fraction.
    fn with(self, int: bool, value: u32) -> Result<Divisor, Refused> {
        let value = u64::from(value);
        let divisor = if int { value << 16 | self.0 & 0xFFFF } else { self.0 & !0xFFFF | value };
        match divisor >> 16 {
            0 | 1 => Err(Refused::Unmodelled("a divisor of the always-on timer's tick below 2")),
            _ => Ok(Divisor(divisor)),
        }
    }
}

/// How the timer counts while it runs.
#[derive(Clone, Copy)]
struct Counting {
    source: Source,
    divisor: Divisor,
    /// The source's frequency in hertz, or 0 while it stands still.
    hz: u64,
    /// The counter at the tick that the periods are counted from.
    count: u64,
    /// The periods since that tick up to `from`, and from then on those of
    /// `hz`.
    periods: u64,
    from: Time,
}

impl Counting {
    /// The periods of the source since the tick at `count`, by `now`.
    fn periods(&self, now: Time) -> u64 {
        let elapsed = u128::from((now - self.from).as_ps());
        self.periods + (elapsed * u128::from(self.hz) / PS) as u64
    }

    fn count(&self, now: Time) -> u64 {
        let ticks = (u128::from(self.periods(now)) << 16) / u128::from(self.divisor.0);
        self.count.wrapping_add(ticks as u64)
    }

    /// When the counter comes to `count`, which it has not passed, if it does.
    fn time_of(&self, count: u64) -> Option<Time> {
        if self.hz == 0 {
            return None;
        }
        let ticks = u128::from(count.wrapping_sub(self.count));
        let periods = (ticks * u128::from(self.divisor.0)).div_ceil(1 << 16);
        let ahead = periods.saturating_sub(self.periods.into());
        let ps = u64::try_from((ahead * PS).div_ceil(self.hz.into())).ok()?;
        self.from.as_ps().checked_add(ps).map(Time::from_ps)
    }

    /// The same with the source at `hz` from `now` on.
    fn with_hz(self, hz: u64, now: Time) -> Counting {
        Counting { hz, periods: self.periods(now), from: now, ..self }
    }
}

#[derive(Clone)]
pub(super) struct Timer {
    lposc: Divisor,
    xosc: Divisor,
    set_time: u64,
    alarm_time: u64,
    /// PWRUP_ON_ALARM and ALARM_ENAB.
    control: u32,
    /// ALARM: the alarm has fired.
    fired: bool,
    /// The counter while the timer stands still.
    stopped_at: u64,
    counting: Option<Counting>,
    /// The source that is to take over, and the counter at the tick that it
    /// does so at while the timer runs.
    next: Option<(Source, u64)>,
}

impl Default for Timer {
    /// As after reset: divisors of 32.768 and 12000.
    fn default() -> Timer {
        Timer {
            lposc: Divisor(0x20_C49C),
            xosc: Divisor(12_000 << 16),
            set_time: 0,
            alarm_time: 0,
            control: 0,
            fired: false,
            stopped_at: 0,
            counting: None,
            next: None,
        }
    }
}

/// The frequency of `source` at `now`, or 0 if it stands still.
fn hz(source: Source, now: Time, cx: &BusCx) -> u64 {
    let clocks = &cx.shared::<Shared>().clocks;
    match source {
        Source::Lposc => clocks.start.lposc_hz.unwrap_or(0),
        Source::Xosc => clocks.ref_hz(now).unwrap_or(0),
    }
}

/// `time` with the 16 bits that the register `index` of four has as `value`.
fn with_part(time: u64, index: u32, value: u32) -> u64 {
    let at = 48 - 16 * index;
    time & !(0xFFFF << at) | u64::from(value) << at
}

fn part(time: u64, index: u32) -> u32 {
    (time >> (48 - 16 * index)) as u32 & 0xFFFF
}

impl Timer {
    /// Work the timer out up to `now`.
    pub(super) fn settle(&mut self, now: Time, cx: &BusCx) {
        let Some(counting) = self.counting else { return };
        if let Some((source, count)) = self.next
            && let Some(at) = counting.time_of(count).filter(|&at| at <= now)
        {
            self.take_over(source, count, at, cx);
        }
        if let Some(counting) = self.counting.as_mut() {
            let hz = hz(counting.source, now, cx);
            if hz != counting.hz {
                *counting = counting.with_hz(hz, now);
            }
        }
        self.fired |= self.control & ALARM_ENAB != 0 && self.count(now) >= self.alarm_time;
    }

    /// Count ticks of `source` from `at` on, where the counter is at `count`.
    fn take_over(&mut self, source: Source, count: u64, at: Time, cx: &BusCx) {
        let divisor = match source {
            Source::Lposc => self.lposc,
            Source::Xosc => self.xosc,
        };
        let hz = hz(source, at, cx);
        self.counting = Some(Counting { source, divisor, hz, count, periods: 0, from: at });
        self.next = None;
    }

    fn count(&self, now: Time) -> u64 {
        self.counting.map_or(self.stopped_at, |counting| counting.count(now))
    }

    /// Whether the timer does not count.
    pub(super) fn is_stopped(&self) -> bool {
        self.counting.is_none()
    }

    /// Whether the timer runs from `source`, or is about to.
    fn needs(&self, source: Source) -> bool {
        self.counting.is_some_and(|counting| counting.source == source)
    }

    /// When the timer next has something to do after `now`, up to which it is
    /// worked out.
    pub(super) fn next_at(&self) -> Option<Time> {
        let alarm = self.alarm_at().filter(|_| !self.fired);
        let takes_over = self.next.and_then(|(_, count)| self.counting?.time_of(count));
        [alarm, takes_over].into_iter().flatten().min()
    }

    /// When the alarm fires, if it is enabled and the source stays.
    fn alarm_at(&self) -> Option<Time> {
        let counting = self.counting.filter(|_| self.control & ALARM_ENAB != 0)?;
        counting.time_of(self.alarm_time)
    }

    /// When the alarm wakes the chip from the DORMANT state, which it is in
    /// now, if it does: "the AON Timer must run from the LPOSC or an external
    /// clock source" then (section 6.5.3).
    pub(super) fn wakes_at(&self) -> Result<Option<Time>, &'static str> {
        if self.counting.is_none() {
            return Ok(None);
        }
        if !self.needs(Source::Lposc) || self.next.is_some() {
            return Err("the DORMANT state while the always-on timer does not run from the LPOSC");
        }
        if self.fired && self.control & ALARM_ENAB != 0 {
            return Err("the DORMANT state while the alarm of the always-on timer has fired");
        }
        Ok(self.alarm_at())
    }

    /// Whether the alarm asks for the switched core: "Alarm powers the chip up
    /// from low power mode" (PWRUP_ON_ALARM). "The alarm pwrup req can be
    /// cleared by clearing timer.alarm_enab" (table 549).
    pub(super) fn powers_up(&self) -> bool {
        self.fired && self.control & (PWRUP_ON_ALARM | ALARM_ENAB) == PWRUP_ON_ALARM | ALARM_ENAB
    }

    pub(super) fn runs_from_xosc(&self) -> bool {
        self.needs(Source::Xosc)
    }

    /// Have the LPOSC take over from the next tick on, as the switched core is
    /// powered down: "the sequencer will switch the AON-Timer back to LPOSC if
    /// software switched it to XOSC" (table 102).
    pub(super) fn lposc_take(&mut self, now: Time) {
        let tick = self.count(now).wrapping_add(1);
        self.next = self.runs_from_xosc().then_some((Source::Lposc, tick));
    }

    /// INTR's TIMER.
    pub(super) fn has_fired(&self) -> bool {
        self.fired
    }

    pub(super) fn read(&self, offset: u32, now: Time) -> Result<u32, Refused> {
        Ok(match offset {
            LPOSC_FREQ_KHZ_INT => (self.lposc.0 >> 16) as u32,
            LPOSC_FREQ_KHZ_FRAC => self.lposc.0 as u32 & 0xFFFF,
            XOSC_FREQ_KHZ_INT => (self.xosc.0 >> 16) as u32,
            XOSC_FREQ_KHZ_FRAC => self.xosc.0 as u32 & 0xFFFF,
            SET_TIME_63TO48..=SET_TIME_15TO0 => part(self.set_time, (offset - SET_TIME_63TO48) / 4),
            READ_TIME_UPPER => (self.count(now) >> 32) as u32,
            READ_TIME_LOWER => self.count(now) as u32,
            ALARM_TIME_63TO48..=ALARM_TIME_15TO0 => {
                part(self.alarm_time, (offset - ALARM_TIME_63TO48) / 4)
            }
            TIMER => {
                let using = match self.counting.map(|counting| counting.source) {
                    None => 0,
                    Some(Source::Lposc) => USING_LPOSC | RUN,
                    Some(Source::Xosc) => USING_XOSC | RUN,
                };
                let switching = match self.next {
                    None => 0,
                    Some((Source::Lposc, _)) => USE_LPOSC,
                    Some((Source::Xosc, _)) => USE_XOSC,
                };
                let fired = if self.fired { ALARM } else { 0 };
                self.control | using | switching | fired
            }
            _ => return Err(Refused::NoModel),
        })
    }

    /// Write the low 16 bits of a register, with the timer worked out up to
    /// `now`.
    pub(super) fn write(
        &mut self,
        offset: u32,
        bits: u32,
        now: Time,
        cx: &BusCx,
    ) -> Result<(), Refused> {
        let free = |free: bool, what| if free { Ok(()) } else { Err(Refused::Unmodelled(what)) };
        match offset {
            LPOSC_FREQ_KHZ_INT | LPOSC_FREQ_KHZ_FRAC => {
                let what = "a change of the divisor of the LPOSC while the always-on timer runs \
                            from it";
                free(!self.needs(Source::Lposc), what)?;
                let int = offset == LPOSC_FREQ_KHZ_INT;
                self.lposc = self.lposc.with(int, if int { bits & 0x3F } else { bits })?;
            }
            XOSC_FREQ_KHZ_INT | XOSC_FREQ_KHZ_FRAC => {
                let what = "a change of the divisor of the XOSC while the always-on timer runs \
                            from it";
                free(!self.needs(Source::Xosc), what)?;
                self.xosc = self.xosc.with(offset == XOSC_FREQ_KHZ_INT, bits)?;
            }
            SET_TIME_63TO48..=SET_TIME_15TO0 => {
                let what = "a write to SET_TIME while the always-on timer runs";
                free(self.counting.is_none(), what)?;
                let index = (offset - SET_TIME_63TO48) / 4;
                self.set_time = with_part(self.set_time, index, bits);
            }
            ALARM_TIME_63TO48..=ALARM_TIME_15TO0 => {
                let what = "a write to ALARM_TIME while the alarm is enabled";
                free(self.control & ALARM_ENAB == 0, what)?;
                let index = (offset - ALARM_TIME_63TO48) / 4;
                self.alarm_time = with_part(self.alarm_time, index, bits);
            }
            TIMER => self.control_write(bits, now, cx)?,
            READ_TIME_UPPER | READ_TIME_LOWER => {
                return Err(Refused::Unmodelled("a write to a read-only register"));
            }
            _ => return Err(Refused::NoModel),
        }
        self.settle(now, cx);
        Ok(())
    }

    fn control_write(&mut self, bits: u32, now: Time, cx: &BusCx) -> Result<(), Refused> {
        let asked = match bits & (USE_XOSC | USE_LPOSC) {
            0 => None,
            USE_XOSC => Some(Source::Xosc),
            USE_LPOSC => Some(Source::Lposc),
            _ => return Err(Refused::Unmodelled("two sources for the always-on timer's tick")),
        };
        if bits & (USE_GPIO_1HZ | USE_GPIO_1KHZ) != 0 {
            return Err(Refused::Unmodelled("a pin as the always-on timer's tick"));
        }
        if bits & NONSEC_WRITE != 0 {
            return Err(Refused::Unmodelled("Non-secure writes to the always-on timer"));
        }
        // "The user must ensure the reference clock is being driven from the
        // XOSC before selecting it" (section 12.10.5.3).
        if asked == Some(Source::Xosc) && !cx.shared::<Shared>().clocks.ref_is_xosc(now) {
            let what =
                "the XOSC as the always-on timer's source while clk_ref does not run from it";
            return Err(Refused::Unmodelled(what));
        }
        self.control = bits & (PWRUP_ON_ALARM | ALARM_ENAB);
        self.fired &= bits & ALARM == 0;
        match (bits & RUN != 0, self.counting) {
            (true, None) => {
                let next = self.next.take();
                self.take_over(Source::Lposc, self.set_time, now, cx);
                self.next = next.filter(|&(source, _)| source != Source::Lposc);
            }
            (false, Some(counting)) => {
                self.stopped_at = counting.count(now);
                (self.counting, self.next) = (None, None);
            }
            _ => {}
        }
        // "This control can be written at any time."
        if bits & CLEAR != 0 {
            self.stopped_at = 0;
            if let Some(counting) = self.counting.as_mut() {
                counting.count = counting.count.wrapping_sub(counting.count(now));
            }
        }
        if let Some(source) = asked {
            self.next = (!self.needs(source)).then_some((source, 0));
        }
        let tick = self.count(now).wrapping_add(1);
        self.next = self.next.map(|(source, _)| (source, tick));
        Ok(())
    }
}
