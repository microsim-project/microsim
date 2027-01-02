//! The real-time clock, RTC: UM11126 rev 2.8 chapter 27.
//!
//! It runs from the 32 kHz clock of the chip, which RTCOSC32K of the PMC
//! selects. With RTC_EN a counter of seconds runs, whose first comes a second
//! after that bit is set, and a sub-second counter of the 32 kHz clock. With
//! RTC1kHz_EN too, WAKE counts milliseconds of 1/1024 s down to 0, once. The
//! counter of seconds becoming MATCH and WAKE becoming 0 request the one
//! interrupt.
//!
//! A second is 32768 clocks and a millisecond 32, the rates that the chapter
//! gives. By table 309 the divider of the 1 Hz clock is 31744 + 1023 after
//! reset, which is one less. The 15 bits of SUBSEC, which "will roll-over to
//! zero [...] at the start of each one-second interval", speak for 32768.
//!
//! "The RTC is reset only by initial power-up of the device or when an RTC
//! software reset is applied" (section 27.3). It counts on through all other
//! resets, and RTC_RST of PRESETCTRL0 changes nothing here. SWRESET is set
//! after power-on and has to be cleared before anything else is written.
//!
//! Setting RTC_EN without a 32 kHz clock is a finding. So is a write to CTRL
//! that clears SWRESET and changes other bits at the same time, which the
//! manual says not to attempt. These stay as they are here.
//!
//! With ALARMDPD_EN and WAKEDPD_EN, the two events wake the chip from deep
//! power-down mode, if that has the RTC as a wake-up source.
//!
//! Not modelled, and faults: what the manual tells not to do, which is to write
//! while SWRESET stays set, to write COUNT while the RTC runs
//! or WAKE while it counts, and to set RTC_SUBSEC_ENA before RTC_EN. So are a
//! write to WAKE without the 1 kHz clock, of which it does not say whether it
//! counts later, and the bypass of the oscillator.
// TODO: measure on hardware: whether a second is 32768 clocks or 32767, when
// the first second and millisecond end after RTC_EN and RTC1kHz_EN, whether a
// MATCH or COUNT written with the value of the other matches (the model: no),
// what a write to WAKE without the 1 kHz clock does, whether clearing
// RTC1kHz_EN leaves WAKE as it is (the model: yes), what RTC_RST resets, and
// which bits of CTRL a write that clears SWRESET changes (the model: none).

use microsim_core::peripheral::{BusCx, Reset, WaitFor};
use microsim_core::{Finding, FindingKind};

use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{Function, RESERVED, is_clocked};
use crate::{Shared, power};

const CTRL: u32 = 0x00;
const MATCH: u32 = 0x04;
const COUNT: u32 = 0x08;
const WAKE: u32 = 0x0C;
const SUBSEC: u32 = 0x10;
const GPREG0: u32 = 0x40;
const GPREGS: usize = 8;

/// Table 568.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: Some(SWRESET) },
    Modelled { name: "MATCH", offset: MATCH, reset: Some(!0) },
    Modelled { name: "COUNT", offset: COUNT, reset: Some(0) },
    Modelled { name: "WAKE", offset: WAKE, reset: Some(0) },
    Modelled { name: "SUBSEC", offset: SUBSEC, reset: Some(0) },
    Modelled { name: "GPREG0", offset: GPREG0, reset: Some(0) },
    Modelled { name: "GPREG1", offset: GPREG0 + 0x04, reset: Some(0) },
    Modelled { name: "GPREG2", offset: GPREG0 + 0x08, reset: Some(0) },
    Modelled { name: "GPREG3", offset: GPREG0 + 0x0C, reset: Some(0) },
    Modelled { name: "GPREG4", offset: GPREG0 + 0x10, reset: Some(0) },
    Modelled { name: "GPREG5", offset: GPREG0 + 0x14, reset: Some(0) },
    Modelled { name: "GPREG6", offset: GPREG0 + 0x18, reset: Some(0) },
    Modelled { name: "GPREG7", offset: GPREG0 + 0x1C, reset: Some(0) },
];

/// CTRL (table 569).
const SWRESET: u32 = 1 << 0;
const ALARM1HZ: u32 = 1 << 2;
const WAKE1KHZ: u32 = 1 << 3;
const ALARMDPD_EN: u32 = 1 << 4;
const WAKEDPD_EN: u32 = 1 << 5;
const RTC1KHZ_EN: u32 = 1 << 6;
const RTC_EN: u32 = 1 << 7;
const RTC_OSC_PD: u32 = 1 << 8;
const RTC_OSC_BYPASS: u32 = 1 << 9;
const RTC_SUBSEC_ENA: u32 = 1 << 10;
/// The bits that hold what is written to them.
const HELD: u32 = ALARMDPD_EN | WAKEDPD_EN | RTC1KHZ_EN | RTC_EN | RTC_OSC_PD | RTC_SUBSEC_ENA;
const FLAGS: u32 = ALARM1HZ | WAKE1KHZ;

/// The clocks of a second and of a millisecond.
const SECOND: u64 = 32_768;
const MILLISECOND: u64 = 32;

pub(crate) struct Rtc {
    irq: u32,
    state: State,
}

/// What only a power-on reset and SWRESET reset.
#[derive(Clone, Copy)]
struct State {
    /// CTRL, without its flags.
    control: u32,
    flags: u32,
    matching: u32,
    count: u32,
    /// The cycle in which the next second and the next millisecond start, while
    /// their clocks run.
    second_at: Option<u64>,
    millisecond_at: Option<u64>,
    /// The milliseconds left.
    wake: u32,
    /// The cycle from which the sub-second counter runs, if it is enabled.
    subsec_from: Option<u64>,
    backup: [u32; GPREGS],
}

impl State {
    const RESET: State = State {
        control: SWRESET,
        flags: 0,
        matching: !0,
        count: 0,
        second_at: None,
        millisecond_at: None,
        wake: 0,
        subsec_from: None,
        backup: [0; GPREGS],
    };

    /// The seconds that COUNT is before MATCH, or 2^32 while they are the same.
    fn seconds_to_match(&self) -> u64 {
        u64::from(self.matching.wrapping_sub(self.count).wrapping_sub(1)) + 1
    }

    /// Take in the clocks up to `cycle`.
    fn advance(&mut self, cycle: u64) {
        if let Some(seconds) = passed(&mut self.second_at, SECOND, cycle) {
            if self.seconds_to_match() <= seconds {
                self.flags |= ALARM1HZ;
            }
            self.count = self.count.wrapping_add(seconds as u32);
        }
        if let Some(milliseconds) = passed(&mut self.millisecond_at, MILLISECOND, cycle)
            && self.wake != 0
        {
            self.wake = u64::from(self.wake).saturating_sub(milliseconds) as u32;
            if self.wake == 0 {
                self.flags |= WAKE1KHZ;
            }
        }
    }

    /// The cycle of the next interrupt that is not requested yet.
    fn due(&self) -> Option<u64> {
        let alarm = self.second_at.filter(|_| self.flags & ALARM1HZ == 0);
        let alarm = alarm.map(|at| at + (self.seconds_to_match() - 1) * SECOND);
        let wake = self.millisecond_at.filter(|_| self.wake != 0);
        let wake = wake.map(|at| at + (u64::from(self.wake) - 1) * MILLISECOND);
        alarm.into_iter().chain(wake).min()
    }

    fn subsec(&self, cycle: u64) -> u32 {
        let clocks = self.subsec_from.and_then(|from| cycle.checked_sub(from));
        clocks.map_or(0, |clocks| (clocks % SECOND) as u32)
    }

    /// Whether a write of `value` to CTRL clears SWRESET and changes another
    /// bit, which table 569 says not to attempt.
    fn is_hasty(&self, value: u32) -> bool {
        self.control & !value & SWRESET != 0 && value != self.control & !SWRESET
    }

    /// CTRL after a write of `value` in the cycle `now`.
    fn control_write(&mut self, value: u32, now: u64) -> Result<(), Refused> {
        if value & !(SWRESET | FLAGS | HELD | RTC_OSC_BYPASS) != 0 {
            return Err(Refused::Unmodelled(RESERVED));
        }
        if value & RTC_OSC_BYPASS != 0 {
            return Err(Refused::Unmodelled("the bypass mode of the RTC's oscillator"));
        }
        if self.control & SWRESET != 0 {
            if value & SWRESET != 0 && value != self.control {
                return Err(Refused::Unmodelled(IN_RESET));
            }
            self.control &= !SWRESET | value;
            return Ok(());
        }
        if value & SWRESET != 0 {
            *self = State { control: SWRESET | value & RTC_OSC_PD, ..State::RESET };
            return Ok(());
        }
        let old = std::mem::replace(&mut self.control, value & HELD);
        self.flags &= !value;
        if value & RTC_EN == 0 {
            self.control &= !RTC_SUBSEC_ENA;
        }
        if value & RTC_SUBSEC_ENA != 0 && old & (RTC_EN | RTC_SUBSEC_ENA) == 0 {
            return Err(Refused::Unmodelled("setting RTC_SUBSEC_ENA before RTC_EN"));
        }
        let runs = |bits: u32, at: Option<u64>, period: u64| {
            (value & bits == bits).then(|| at.unwrap_or(now + period))
        };
        self.second_at = runs(RTC_EN, self.second_at, SECOND);
        self.millisecond_at = runs(RTC_EN | RTC1KHZ_EN, self.millisecond_at, MILLISECOND);
        if value & RTC1KHZ_EN == 0 {
            self.flags &= !WAKE1KHZ;
        }
        let counts = self.control & RTC_SUBSEC_ENA != 0;
        self.subsec_from = self.subsec_from.or(self.second_at).filter(|_| counts);
        Ok(())
    }
}

const IN_RESET: &str = "a write to the RTC while SWRESET holds it in reset";

/// The periods that ended by `cycle`, if any did, of a clock whose next ends at
/// `at`, which this moves on.
fn passed(at: &mut Option<u64>, period: u64, cycle: u64) -> Option<u64> {
    let at = at.as_mut()?;
    let ended = cycle.checked_sub(*at)? / period + 1;
    *at += ended * period;
    Some(ended)
}

/// The number of the register GPREGn at `offset`.
fn backup(offset: u32) -> Option<usize> {
    let number = offset.checked_sub(GPREG0)? as usize / 4;
    (number < GPREGS).then_some(number)
}

impl Rtc {
    /// An RTC that requests the interrupt `irq`.
    pub fn new(irq: u32) -> Rtc {
        Rtc { irq, state: State::RESET }
    }

    /// Have the oscillator run as CTRL says.
    fn oscillator_follow(&self, cx: &mut BusCx) -> Result<(), Refused> {
        let mut clocks = cx.shared::<Shared>().clocks;
        let runs = self.state.control & RTC_OSC_PD == 0;
        if std::mem::replace(&mut clocks.rtc_oscillator, runs) == runs {
            return Ok(());
        }
        clocks.set(cx)
    }
}

impl Block for Rtc {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let state = &mut self.state;
        state.advance(cx.cycle);
        Ok(match offset {
            CTRL => state.control | state.flags,
            MATCH => state.matching,
            COUNT => state.count,
            WAKE => state.wake,
            SUBSEC => state.subsec(cx.cycle),
            _ => state.backup[backup(offset).ok_or(Refused::NoModel)?],
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let state = &mut self.state;
        state.advance(cx.cycle);
        let old = state.control;
        if offset != CTRL && old & SWRESET != 0 {
            return Err(Refused::Unmodelled(IN_RESET));
        }
        match offset {
            CTRL => {
                let is_hasty = state.is_hasty(value);
                state.control_write(value, cx.cycle)?;
                if is_hasty {
                    let by =
                        "a write to CTRL of the RTC that clears SWRESET and changes other bits";
                    let (kind, time) = (FindingKind::Busy, cx.time());
                    cx.report(Finding { kind, net: None, time, by, component: () });
                }
                let starts = state.control & !old & RTC_EN != 0;
                self.oscillator_follow(cx)?;
                if starts && !is_clocked(Function::Rtc, cx) {
                    cx.report(Finding::clock_stopped(cx.time(), "RTC"));
                }
            }
            MATCH => state.matching = value,
            COUNT if old & RTC_EN != 0 => {
                return Err(Refused::Unmodelled("a write to COUNT while the RTC runs"));
            }
            COUNT => state.count = value,
            WAKE if value >> 16 != 0 => return Err(Refused::Unmodelled(RESERVED)),
            WAKE if state.wake != 0 => {
                return Err(Refused::Unmodelled("a write to WAKE while it counts"));
            }
            WAKE if value != 0 && state.millisecond_at.is_none() => {
                return Err(Refused::Unmodelled("a write to WAKE without the 1 kHz clock"));
            }
            WAKE => state.wake = value,
            SUBSEC => return Err(Refused::Unmodelled("a write to a register that is only read")),
            _ => state.backup[backup(offset).ok_or(Refused::NoModel)?] = value,
        }
        Ok(())
    }

    /// RTC_SUBSEC_ENA "is cleared by a system-level POR or BOD reset".
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) {
        match cause {
            Reset::PowerOn => self.state = State::RESET,
            Reset::BrownOut => {
                self.state.control &= !RTC_SUBSEC_ENA;
                self.state.subsec_from = None;
            }
            _ => {}
        }
        let edge = cx.clock.time_of_edge(cx.cycle);
        cx.shared_mut::<Shared>().always_on_edges[0] = Some(edge);
    }

    /// What RTC_RST of PRESETCTRL0 resets is not what the RTC keeps.
    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        Ok(())
    }

    fn poll(&mut self, cx: &mut BusCx) {
        self.state.advance(cx.cycle);
        let wakes = [(ALARM1HZ, ALARMDPD_EN), (WAKE1KHZ, WAKEDPD_EN)];
        if wakes
            .iter()
            .any(|&(flag, enable)| self.state.flags & flag != 0 && self.state.control & enable != 0)
        {
            power::wake(power::WAKEUP_RTC, cx);
        }
    }

    fn waits(&self, _: &BusCx) -> Vec<WaitFor> {
        self.state.due().map(WaitFor::Cycle).into_iter().collect()
    }

    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.state.flags != 0) << self.irq
    }
}
