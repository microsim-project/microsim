//! The timer/counter type A. DS40002204A chapter 20.
//!
//! # Counting
//!
//! The counter changes on each tick of CLK_TCA. "The interrupt requests,
//! events, or waveform output changes will occur on the next CLK_TCA cycle
//! after the triggering" (section 20.2.1): with the tick that ends the count
//! that they are for. Microchip's simulator has the flags so, but the outputs
//! one cycle later.
//!
//! The first tick comes a period of the prescaler after ENABLE is set. A
//! command has its effect at once. In the simulator that takes a cycle, and
//! RESTART clears the flags, which no document says.
//!
//! A RESTART sets the direction to up in every mode, as section 20.3.3.5 has
//! it. DS80000886C section 2.7.1 lists that as an erratum for the modes NORMAL
//! and FRQ.
//!
//! # Waveforms
//!
//! In single-slope mode an output is high for CMPn of the counts, from BOTTOM
//! on, and in split mode for the last CMPn before BOTTOM, as in the simulator.
//! In split mode no document says what a compare value above the period gives.
//! It faults.
//!
//! # The tinyAVR 2-series
//!
//! DS40002234B chapter 21. A second event controls the direction too, or
//! restarts the counter, which has its effect a cycle after the event like a
//! count. While a level has it restart, the counter stays at BOTTOM. With
//! RUNSTDBY the timer goes on in standby mode.
//!
//! # Not modelled
//!
//! These fault: waveforms in single-slope mode while the counter counts down,
//! an event that controls the direction in the dual-slope modes, a change
//! between normal and split mode while the timer runs, and a change of CTRLC
//! then.
// TODO: measure on an ATtiny1614 in which cycle WOn changes, what RESTART does
// to the flags, and a compare value above the period in split mode.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::NetId;

use super::description::ModelledRegister;
use super::divider::Divider;
use super::events::{Generators, HEARD, USED};
use super::pins::{Drives, Output, Shared, TimerClock};
use super::slpctrl::Mode as SleepMode;
use super::tcb;
use super::temp::Temp;

const CTRLA: u32 = 0x00;
const CTRLB: u32 = 0x01;
const CTRLC: u32 = 0x02;
const CTRLD: u32 = 0x03;
const CTRLECLR: u32 = 0x04;
const CTRLESET: u32 = 0x05;
const CTRLFCLR: u32 = 0x06;
const CTRLFSET: u32 = 0x07;
const EVCTRL: u32 = 0x09;
const INTCTRL: u32 = 0x0A;
const INTFLAGS: u32 = 0x0B;
const DBGCTRL: u32 = 0x0E;
const TEMP: u32 = 0x0F;
const CNT: u32 = 0x20;
const PER: u32 = 0x26;
const CMP0: u32 = 0x28;
const CMP2: u32 = 0x2C;
const PERBUF: u32 = 0x36;
const CMP0BUF: u32 = 0x38;
const CMP2BUF: u32 = 0x3C;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 20.4. PER and PERBUF are 0xFFFF, of two bytes.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", CTRLA),
    zeroed("CTRLB", CTRLB),
    zeroed("CTRLC", CTRLC),
    zeroed("CTRLD", CTRLD),
    zeroed("CTRLECLR", CTRLECLR),
    zeroed("CTRLESET", CTRLESET),
    zeroed("CTRLFCLR", CTRLFCLR),
    zeroed("CTRLFSET", CTRLFSET),
    zeroed("EVCTRL", EVCTRL),
    zeroed("INTCTRL", INTCTRL),
    zeroed("INTFLAGS", INTFLAGS),
    zeroed("DBGCTRL", DBGCTRL),
    zeroed("TEMP", TEMP),
    zeroed("CNT", CNT),
    ModelledRegister { name: "PER", offset: PER, reset: None },
    zeroed("CMP0", CMP0),
    zeroed("CMP1", 0x2A),
    zeroed("CMP2", CMP2),
    ModelledRegister { name: "PERBUF", offset: PERBUF, reset: None },
    zeroed("CMP0BUF", CMP0BUF),
    zeroed("CMP1BUF", 0x3A),
    zeroed("CMP2BUF", CMP2BUF),
];

/// The bits of CTRLA. Section 20.5.1. The 2-series has RUNSTDBY: DS40002234B
/// section 21.5.1.
const RUNSTDBY: u8 = 1 << 7;
const CLKSEL: u8 = 0b111 << 1;
const ENABLE: u8 = 1 << 0;
/// What each value of CLKSEL divides by, as a power of two.
const SHIFTS: [u32; 8] = [0, 1, 2, 3, 4, 6, 8, 10];

/// The bits of CTRLB in normal mode. Section 20.5.2.
const CMPEN_SHIFT: usize = 4;
const ALUPD: u8 = 1 << 3;
const WGMODE: u8 = 0b111;
/// The outputs in CTRLB and CTRLC in split mode. Sections 20.7.2 and 20.7.3.
const SPLIT_OUTPUTS: u8 = 0b111_0111;

/// The bits of CTRLE. Section 20.5.5.
const CMD: u8 = 0b11 << 2;
const LUPD: u8 = 1 << 1;
const DIR: u8 = 1 << 0;
/// CMDEN of CTRLE in split mode, which has to be this for a command. Section
/// 20.7.5.
const CMDEN: u8 = 0b11;

/// The bits of CTRLF: PERBV, and CMPnBV from bit 1 on. Section 20.5.7.
const PERBV: u8 = 1 << 0;
const CMPBV_SHIFT: usize = 1;

/// The bits of EVCTRL. Section 20.5.9.
const EVACT: u8 = 0b111 << 1;
const CNTEI: u8 = 1 << 0;
/// Those of the second event of the 2-series. DS40002234B section 21.5.9.
const EVACTB_SHIFT: u32 = 5;
const CNTBEI: u8 = 1 << 4;
/// The bit of EVACTA that only reserved values have there.
const EVACTA_RESERVED: u8 = 1 << 3;

/// The place of the timer in [`Shared::clock_users`].
const CLOCK_USER: u8 = 1 << 5;

/// The bits of INTCTRL and INTFLAGS: OVF or LUNF, HUNF, and CMPn from bit 4 on.
/// Sections 20.5.11 and 20.7.8.
const OVF: u8 = 1 << 0;
const HUNF: u8 = 1 << 1;
const CMP_SHIFT: usize = 4;

/// The number of the signal with which a TCB says that it restarts as this
/// overflows, or no longer: its bit, and whether.
pub const FOLLOW: u32 = 1;

/// How the counter counts and what the outputs do. Section 20.5.2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Normal,
    Frequency,
    SingleSlope,
    /// Dual-slope, with whether OVF is set at TOP and at BOTTOM.
    DualSlope(bool, bool),
}

impl Mode {
    /// What WGMODE of `ctrlb` selects, unless it is reserved. Table 20-6.
    fn of(ctrlb: u8) -> Option<Mode> {
        Some(match ctrlb & WGMODE {
            0 => Mode::Normal,
            1 => Mode::Frequency,
            3 => Mode::SingleSlope,
            5 => Mode::DualSlope(true, false),
            6 => Mode::DualSlope(true, true),
            7 => Mode::DualSlope(false, true),
            _ => return None,
        })
    }
}

/// What an event does. Section 20.5.9.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Action {
    /// The counter does not listen.
    None,
    RisingEdge,
    AnyEdge,
    HighLevel,
    Direction,
}

/// What the second event does. DS40002234B section 21.5.9.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ActionB {
    None,
    Direction,
    RestartOnRisingEdge,
    RestartOnAnyEdge,
    RestartAtHighLevel,
}

impl ActionB {
    /// What EVACTB of `evctrl` selects, unless it is reserved.
    fn of(evctrl: u8) -> Option<ActionB> {
        Some(match evctrl >> EVACTB_SHIFT {
            0 => ActionB::None,
            3 => ActionB::Direction,
            4 => ActionB::RestartOnRisingEdge,
            5 => ActionB::RestartOnAnyEdge,
            6 => ActionB::RestartAtHighLevel,
            _ => return None,
        })
    }
}

/// What the timer is connected to.
#[derive(Clone, Debug)]
pub struct Wires {
    /// WO0 to WO5.
    pub outputs: [Output; 6],
    /// What it gets from the event system.
    pub event: NetId,
    /// Its second event, if it has one.
    pub event_b: Option<NetId>,
    /// OVF, HUNF and CMP0 to CMP2.
    pub generators: Generators,
    /// WO0 to WO2 for the CCL, whether or not they are on their pins.
    pub waveforms: Generators,
    /// Where the registers of the TCBs are.
    pub followers: Vec<u16>,
}

/// The vectors of its interrupts.
#[derive(Clone, Copy, Debug)]
pub struct Interrupts {
    pub overflow: u32,
    pub high_underflow: u32,
    pub compare: [u32; 3],
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    interrupts: Interrupts,
    wires: Wires,
    ctrla: u8,
    ctrlb: u8,
    /// CTRLC, which is what the outputs have.
    waveforms: u8,
    is_split: bool,
    counts_down: bool,
    locks_update: bool,
    /// CTRLF.
    valid: u8,
    evctrl: u8,
    intctrl: u8,
    intflags: u8,
    /// The cycle in which each flag was last set.
    raised: [u64; 8],
    dbgctrl: u8,
    temp: Temp,
    count: u16,
    period: u16,
    compares: [u16; 3],
    period_buffer: u16,
    compare_buffers: [u16; 3],
    divider: Divider,
    /// The cycle up to which it has counted.
    counted: u64,
    /// The level of its event, for the edges to come, and the cycle in which
    /// an edge of that counts.
    event: bool,
    event_counts: Option<u64>,
    /// The level of its second event, and the cycle in which that restarts the
    /// counter.
    event_b: bool,
    restarts: Option<u64>,
    /// The last cycle with events, and which, one bit each.
    pulses: (u64, u8),
    /// The TCBs that restart as this overflows, one bit each.
    following: u8,
    /// It overflowed in the cycle, which they have not heard of.
    overflowed: Option<u64>,
    asleep: bool,
    /// What the documents do not say happened.
    undecided: Option<&'static str>,
}

pub type Tca = Async<Regs>;

/// The timer at `base`.
pub fn new(base: u16, interrupts: Interrupts, wires: Wires) -> Tca {
    let regs = Regs {
        base: base.into(),
        interrupts,
        wires,
        ctrla: 0,
        ctrlb: 0,
        waveforms: 0,
        is_split: false,
        counts_down: false,
        locks_update: false,
        valid: 0,
        evctrl: 0,
        intctrl: 0,
        intflags: 0,
        raised: [0; 8],
        dbgctrl: 0,
        temp: Temp::default(),
        count: 0,
        period: 0xFFFF,
        compares: [0; 3],
        period_buffer: 0xFFFF,
        compare_buffers: [0; 3],
        divider: Divider::default(),
        counted: 0,
        event: false,
        event_counts: None,
        event_b: false,
        restarts: None,
        pulses: (0, 0),
        following: 0,
        overflowed: None,
        asleep: false,
        undecided: None,
    };
    Async::new(regs, behaviour)
}

/// Do in each cycle what others can tell that the timer did.
async fn behaviour(cx: Cx<Regs>) {
    let mut driven = [None; 6];
    let mut clock = TimerClock::default();
    let (event, event_b) = cx.regs(|regs| (regs.wires.event, regs.wires.event_b));
    loop {
        let wake = cx.access(|regs, bus| {
            regs.event_take_in(bus);
            regs.show(&mut driven, &mut clock, bus);
            regs.wake(bus.cycle)
        });
        let mut waits: Vec<Wait<_>> = vec![cx.written()];
        if cx.regs(|regs| regs.action() != Action::None) {
            waits.push(cx.changed(event));
        }
        if cx.regs(|regs| regs.action_b() != ActionB::None) {
            waits.extend(event_b.map(|event| cx.changed(event)));
        }
        waits.extend(wake.map(|cycle| cx.until(cycle)));
        first(waits).await;
    }
}

impl Regs {
    fn mode(&self) -> Mode {
        Mode::of(self.ctrlb).expect("a write of a reserved mode faults")
    }

    fn action(&self) -> Action {
        if self.is_split || self.evctrl & CNTEI == 0 {
            return Action::None;
        }
        match (self.evctrl & EVACT) >> 1 {
            0 => Action::RisingEdge,
            1 => Action::AnyEdge,
            2 => Action::HighLevel,
            _ => Action::Direction,
        }
    }

    fn action_b(&self) -> ActionB {
        if self.is_split || self.evctrl & CNTBEI == 0 || !self.is_later() {
            return ActionB::None;
        }
        ActionB::of(self.evctrl).expect("a write of a reserved action faults")
    }

    /// Whether the chip is one of the 2-series.
    fn is_later(&self) -> bool {
        self.wires.event_b.is_some()
    }

    /// Whether an event controls the direction, and then whether it is down.
    /// "The event signals will be OR'ed": DS40002234B section 21.3.4.
    fn direction(&self) -> Option<bool> {
        let first = (self.action() == Action::Direction).then_some(self.event);
        let second = (self.action_b() == ActionB::Direction).then_some(self.event_b);
        first.into_iter().chain(second).reduce(|first, second| first || second)
    }

    /// Whether the second event holds the counter at BOTTOM.
    fn is_held(&self) -> bool {
        self.action_b() == ActionB::RestartAtHighLevel && self.event_b
    }

    fn is_enabled(&self) -> bool {
        self.ctrla & ENABLE != 0
    }

    /// Whether the counter counts edges of its event, not ticks of the clock.
    fn counts_events(&self) -> bool {
        matches!(self.action(), Action::RisingEdge | Action::AnyEdge)
    }

    /// The outputs that override their pins, one bit each, at their bits of
    /// CTRLC.
    fn enabled_outputs(&self) -> u8 {
        if self.is_split {
            self.ctrlb & SPLIT_OUTPUTS
        } else if self.mode() == Mode::Normal {
            0
        } else {
            self.ctrlb >> CMPEN_SHIFT & 0b111
        }
    }

    /// Take in the levels of the events.
    fn event_take_in(&mut self, cx: &BusCx) {
        let now = cx.cycle;
        self.catch_up(now);
        self.event_b_take_in(cx);
        let level = cx.nets.level(self.wires.event).bit() == Some(true);
        if std::mem::replace(&mut self.event, level) == level {
            return;
        }
        let counts = match self.action() {
            Action::RisingEdge => level,
            Action::AnyEdge => true,
            _ => false,
        };
        if counts && self.is_enabled() && !self.asleep {
            self.event_counts = Some(now + 1);
        }
    }

    /// Take in the level of the second event.
    fn event_b_take_in(&mut self, cx: &BusCx) {
        let level = self.level_b(cx);
        if std::mem::replace(&mut self.event_b, level) == level {
            return;
        }
        let restarts = match self.action_b() {
            ActionB::RestartOnRisingEdge | ActionB::RestartAtHighLevel => level,
            ActionB::RestartOnAnyEdge => true,
            ActionB::None | ActionB::Direction => false,
        };
        if restarts && self.is_enabled() && !self.asleep {
            self.restarts = Some(cx.cycle + 1);
        }
    }

    fn level_b(&self, cx: &BusCx) -> bool {
        self.wires.event_b.is_some_and(|event| cx.nets.level(event).bit() == Some(true))
    }

    /// Count up to the cycle `to`, with a restart by an event on the way.
    fn catch_up(&mut self, to: u64) {
        if let Some(at) = self.restarts.take_if(|at| *at <= to) {
            self.count_to(at - 1);
            self.restart(at);
            self.counted = self.counted.max(at);
            self.event_counts.take_if(|cycle| *cycle == at);
        }
        self.count_to(to);
    }

    /// Start to count from BOTTOM in the cycle `cycle`. "The TCB will restart
    /// whenever TCAn is restarted or overflows", DS40002234B section 22.5.1,
    /// which an erratum of the other chips has it not do.
    fn restart(&mut self, cycle: u64) {
        (self.count, self.counts_down, self.waveforms) = (0, false, 0);
        if self.is_later() {
            self.overflowed = Some(cycle);
        }
    }

    /// Count up to the cycle `to`.
    fn count_to(&mut self, to: u64) {
        let from = self.counted;
        self.counted = from.max(to);
        if self.is_held() && self.restarts.is_none() {
            self.event_counts = None;
            return;
        }
        if self.counts_events() {
            if let Some(cycle) = self.event_counts.take_if(|cycle| *cycle <= to) {
                self.counts_down = self.direction().unwrap_or(self.counts_down);
                self.tick(cycle);
            }
            return;
        }
        if self.action() == Action::HighLevel && !self.event {
            return;
        }
        let ticks = self.divider.ticks(from, to);
        let mut done = 0;
        while done < ticks {
            self.counts_down = self.direction().unwrap_or(self.counts_down);
            // Those in which nothing happens are counted at once.
            let quiet = self.quiet_ticks(OVF | HUNF | 0b111 << CMP_SHIFT).min(ticks - done);
            self.skip(quiet);
            done += quiet;
            if done < ticks {
                done += 1;
                let cycle = self.divider.tick(from, done).expect("it runs");
                self.tick(cycle);
            }
        }
    }

    /// How many ticks come before the next at which something can happen: the
    /// counter turns or starts again, or it matches a compare register of the
    /// flags `flags`.
    fn quiet_ticks(&self, flags: u8) -> u64 {
        let compares = self.compares.iter().enumerate();
        let compares = compares.filter(|(n, _)| flags >> (CMP_SHIFT + n) & 1 != 0);
        let compares = compares.map(|(_, &compare)| compare);
        if self.is_split {
            let [low, high] = self.count.to_le_bytes();
            let halves = compares.map(u16::to_le_bytes);
            let quiet = halves.flat_map(|[l, h]| [low.checked_sub(l), high.checked_sub(h)]);
            return quiet.flatten().chain([low, high]).min().unwrap_or(0).into();
        }
        let count = self.count;
        let quiet = if self.counts_down {
            compares.filter_map(|compare| count.checked_sub(compare)).chain([count]).min()
        } else {
            let to = |value: u16| value.checked_sub(count);
            let bottom = (count == 0).then_some(0);
            let ends = [to(self.top()), Some(0xFFFF - count), bottom];
            compares.filter_map(to).chain(ends.into_iter().flatten()).min()
        };
        quiet.unwrap_or(0).into()
    }

    /// Count `ticks` at which nothing happens.
    fn skip(&mut self, ticks: u64) {
        let ticks = ticks as u16;
        if self.is_split {
            self.count -= ticks << 8 | ticks;
        } else if self.counts_down {
            self.count -= ticks;
        } else {
            self.count += ticks;
        }
    }

    /// TOP. Table 20-6.
    fn top(&self) -> u16 {
        if self.mode() == Mode::Frequency { self.compares[0] } else { self.period }
    }

    /// Do the tick in the cycle `cycle`.
    fn tick(&mut self, cycle: u64) {
        if self.is_split {
            self.tick_split(cycle);
            return;
        }
        let (count, mode) = (self.count, self.mode());
        let mut flags = 0;
        for channel in 0..3 {
            if self.compares[channel] != count {
                continue;
            }
            flags |= 1 << (CMP_SHIFT + channel);
            let output = 1 << channel;
            match mode {
                Mode::Normal => {}
                Mode::Frequency => self.waveforms ^= output,
                // At TOP the counter turns, and the output stays high.
                Mode::DualSlope(..) if self.counts_down || count == self.period => {
                    self.waveforms |= output;
                }
                Mode::SingleSlope | Mode::DualSlope(..) => self.waveforms &= !output,
            }
        }
        let (is_top, is_bottom) = (count == self.top(), count == 0);
        let overflows = match mode {
            Mode::Normal | Mode::Frequency if self.counts_down => is_bottom,
            Mode::Normal | Mode::Frequency => is_top,
            Mode::SingleSlope => is_bottom,
            Mode::DualSlope(at_top, at_bottom) => {
                is_bottom && at_bottom || is_top && !self.counts_down && at_top
            }
        };
        let updates = match mode {
            Mode::Normal | Mode::Frequency => overflows,
            Mode::SingleSlope | Mode::DualSlope(..) => is_bottom,
        };
        if updates && !self.locks_update {
            self.update();
        }
        if is_bottom && matches!(mode, Mode::SingleSlope | Mode::DualSlope(..)) {
            // A compare value of 0 leaves the output low.
            for channel in 0..3 {
                let is_high = self.compares[channel] != 0;
                self.waveforms = self.waveforms & !(1 << channel) | u8::from(is_high) << channel;
            }
        }
        if let Mode::DualSlope(..) = mode {
            if is_bottom {
                self.counts_down = false;
            } else if is_top {
                self.counts_down = true;
            }
            // A period of 0 has nowhere to go.
            self.count = match self.counts_down {
                false if is_bottom && self.period == 0 => 0,
                false => count.wrapping_add(1),
                true => count - 1,
            };
        } else if self.counts_down {
            self.count = if is_bottom { self.top() } else { count - 1 };
        } else {
            self.count = if is_top { 0 } else { count.wrapping_add(1) };
        }
        if overflows {
            flags |= OVF;
            self.overflowed = Some(cycle);
        }
        self.raise(flags, cycle);
    }

    /// Do the tick in the cycle `cycle` of the two timers of split mode.
    fn tick_split(&mut self, cycle: u64) {
        let [mut counts, periods] = [self.count, self.period].map(u16::to_le_bytes);
        let compares = self.compares.map(u16::to_le_bytes);
        let mut flags = 0;
        for (half, count) in counts.iter_mut().enumerate() {
            let is_bottom = *count == 0;
            for (channel, compare) in compares.iter().enumerate() {
                let output = 1 << (4 * half + channel);
                if compare[half] == *count {
                    self.waveforms |= output;
                    if half == 0 {
                        flags |= 1 << (CMP_SHIFT + channel);
                    }
                }
                if is_bottom {
                    self.waveforms &= !output;
                    if compare[half] > periods[half] && self.ctrlb & output != 0 {
                        self.undecided = Some(
                            "a compare value above the period in split mode (TCA.LCMPn or HCMPn)",
                        );
                    }
                }
            }
            if is_bottom {
                flags |= if half == 0 { OVF } else { HUNF };
                *count = periods[half];
            } else {
                *count -= 1;
            }
        }
        if flags & OVF != 0 {
            self.overflowed = Some(cycle);
        }
        self.count = u16::from_le_bytes(counts);
        self.raise(flags, cycle);
    }

    /// Set the flags `flags` in the cycle `cycle`, with their events.
    fn raise(&mut self, flags: u8, cycle: u64) {
        for flag in 0..8 {
            if flags & !self.intflags & 1 << flag != 0 {
                self.raised[flag] = cycle;
            }
        }
        self.intflags |= flags;
        self.pulses = (cycle, flags);
    }

    /// Take over the valid buffers. Section 20.3.3.2.
    fn update(&mut self) {
        if self.valid & PERBV != 0 {
            self.period = self.period_buffer;
        }
        for channel in 0..3 {
            if self.valid >> (CMPBV_SHIFT + channel) & 1 != 0 {
                self.compares[channel] = self.compare_buffers[channel];
            }
        }
        self.valid = 0;
        self.lock();
    }

    /// Lock the update until the buffers of all enabled channels are valid, if
    /// ALUPD says so. Section 20.5.2.
    fn lock(&mut self) {
        if !self.is_split && self.ctrlb & ALUPD != 0 {
            let enabled = self.ctrlb >> CMPEN_SHIFT & 0b111;
            self.locks_update = enabled & !(self.valid >> CMPBV_SHIFT) != 0;
        }
    }

    /// The cycle at which the timer next does something that others can tell.
    fn wake(&self, now: u64) -> Option<u64> {
        if self.pulses.0 == now && self.wires.generators.high() != 0 {
            return Some(now + 1);
        }
        if let Some(at) = self.restarts {
            return Some(at);
        }
        if self.counts_events() {
            return self.event_counts;
        }
        let used = self.wires.generators.used() as u8;
        let used = used & 0b11 | (used >> 2) << CMP_SHIFT;
        let mut flags = self.intctrl & !self.intflags | used;
        let outputs = self.enabled_outputs() | self.wires.waveforms.used() as u8;
        flags |= (outputs | outputs >> 4) << CMP_SHIFT;
        let is_still = self.action() == Action::HighLevel && !self.event || self.is_held();
        if flags == 0 && outputs == 0 && self.following == 0 || is_still {
            return None;
        }
        let mut quiet = self.quiet_ticks(flags);
        if self.direction().is_some_and(|down| down != self.counts_down) {
            quiet = 0;
        }
        self.divider.tick(now, quiet + 1)
    }

    /// Show the others what the timer has.
    fn show(&mut self, driven: &mut [Option<bool>; 6], clock: &mut TimerClock, cx: &mut BusCx) {
        if let Some(what) = self.undecided {
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        let outputs = self.enabled_outputs();
        for (output, driven) in driven.iter_mut().enumerate() {
            let bit = if output < 3 { output } else { output + 1 };
            let level = (outputs >> bit & 1 != 0).then_some(self.waveforms >> bit & 1 != 0);
            if std::mem::replace(driven, level) != level {
                self.wires.outputs[output].drive(Drives::of(level), cx);
            }
        }
        self.wires.waveforms.drive(self.waveforms.into(), cx);
        let (cycle, flags) = self.pulses;
        let flags = if cycle == cx.cycle { flags } else { 0 };
        let events = u32::from(flags & 0b11 | (flags >> CMP_SHIFT) << 2);
        self.wires.generators.drive(events, cx);
        let counted = TimerClock { divider: self.divider, counts_events: self.counts_events() };
        let is_new = std::mem::replace(clock, counted) != counted;
        if is_new {
            cx.shared_mut::<Shared>().timer_clock = counted;
        }
        let overflows = self.overflowed.take() == Some(cx.cycle);
        for (follower, &base) in self.wires.followers.iter().enumerate() {
            if is_new {
                cx.peripheral_signal(base.into(), Signal { number: tcb::CLOCK, data: [0; 2] });
            }
            if overflows && self.following >> follower & 1 != 0 {
                cx.peripheral_signal(base.into(), Signal { number: tcb::RESTART, data: [0; 2] });
            }
        }
    }

    /// Do the command CMD of `value`, a write to CTRLESET. Section 20.3.3.5.
    fn command(&mut self, value: u8, cycle: u64) -> Result<(), PeripheralFault> {
        let command = (value & CMD) >> 2;
        if self.is_split && command != 0 {
            match value & CMDEN {
                0 => return Ok(()),
                CMDEN if command != 1 => {}
                _ => {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved command of split mode (TCA.CTRLESET)",
                    });
                }
            }
        }
        match command {
            1 => self.update(),
            2 => self.restart(cycle),
            3 if !self.is_enabled() => {
                let wires = self.wires.clone();
                let mut initial = new(0, self.interrupts, wires).registers().clone();
                initial.base = self.base;
                (initial.counted, initial.following) = (self.counted, self.following);
                (initial.event, initial.asleep) = (self.event, self.asleep);
                initial.event_b = self.event_b;
                *self = initial;
            }
            _ => {}
        }
        Ok(())
    }

    /// The 16-bit register with a byte at the offset `offset`.
    fn wide(&mut self, offset: u32) -> Option<&mut u16> {
        let channel = |from| ((offset - from) / 2) as usize;
        Some(match offset & !1 {
            CNT => &mut self.count,
            PER => &mut self.period,
            CMP0..=CMP2 => &mut self.compares[channel(CMP0)],
            PERBUF if !self.is_split => &mut self.period_buffer,
            CMP0BUF..=CMP2BUF if !self.is_split => &mut self.compare_buffers[channel(CMP0BUF)],
            _ => return None,
        })
    }

    /// Write `value` to the byte of a 16-bit register at `offset`.
    fn wide_write(&mut self, offset: u32, value: u8) {
        let is_high = offset & 1 != 0;
        if self.is_split {
            let register = self.wide(offset).expect("it is one");
            let mut bytes = register.to_le_bytes();
            bytes[usize::from(is_high)] = value;
            *register = u16::from_le_bytes(bytes);
            return;
        }
        let Some(value) = self.temp.write(value, is_high) else { return };
        *self.wide(offset).expect("it is one") = value;
        match offset & !1 {
            PERBUF => self.valid |= PERBV,
            buffer @ CMP0BUF..=CMP2BUF => {
                self.valid |= 1 << (CMPBV_SHIFT + ((buffer - CMP0BUF) / 2) as usize);
            }
            _ => return,
        }
        self.lock();
    }

    /// Refuse what the timer is set up for and the model does not have.
    fn check(&self) -> Result<(), PeripheralFault> {
        let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
        if self.is_split {
            return Ok(());
        }
        let has_direction = self.direction().is_some();
        match self.mode() {
            Mode::DualSlope(..) if has_direction => unmodelled(
                "an event that controls the direction in a dual-slope mode (TCA.EVCTRL.EVACT)",
            ),
            Mode::SingleSlope
                if self.enabled_outputs() != 0 && (self.counts_down || has_direction) =>
            {
                unmodelled("a single-slope waveform with a counter that counts down (TCA.CTRLE)")
            }
            _ => Ok(()),
        }
    }

    /// Write `value` to the control register at `offset`.
    fn control_write(&mut self, offset: u32, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        match offset {
            CTRLA => {
                let later = if self.is_later() { RUNSTDBY } else { 0 };
                self.ctrla = value & (CLKSEL | ENABLE | later);
                self.divider.divide(SHIFTS[usize::from((value & CLKSEL) >> 1)]);
                self.divider.run(self.is_enabled() && !self.asleep, cx.cycle);
            }
            CTRLB if self.is_split => self.ctrlb = value & SPLIT_OUTPUTS,
            CTRLB => {
                if Mode::of(value).is_none() {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved waveform generation mode (TCA.CTRLB.WGMODE)",
                    });
                }
                self.ctrlb = value & 0x7F;
                self.lock();
            }
            CTRLC => {
                let value = value & if self.is_split { SPLIT_OUTPUTS } else { 0b111 };
                if self.is_enabled() && value != self.waveforms {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a change of the outputs while the timer runs (TCA.CTRLC)",
                    });
                }
                self.waveforms = value;
            }
            CTRLD => {
                let is_split = value & 1 != 0;
                if self.is_enabled() && is_split != self.is_split {
                    return Err(PeripheralFault::Undefined {
                        what: "a change of the split mode while the timer runs (TCA.CTRLD.SPLITM)",
                    });
                }
                if !is_split && Mode::of(self.ctrlb).is_none() {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved waveform generation mode, left over from split mode \
                               (TCA.CTRLB.WGMODE)",
                    });
                }
                self.is_split = is_split;
            }
            _ => {
                if value & CMD != 0 && offset == CTRLECLR {
                    return Err(PeripheralFault::Unmodelled {
                        what: "a command written to the register that clears bits (TCA.CTRLECLR)",
                    });
                }
                if !self.is_split {
                    let is_set = offset == CTRLESET;
                    if value & DIR != 0 {
                        self.counts_down = is_set;
                    }
                    if value & LUPD != 0 {
                        self.locks_update = is_set;
                    }
                }
                self.command(value, cx.cycle)?;
            }
        }
        Ok(())
    }

    /// Whether the register at `offset` is there in the mode that the timer is
    /// in. Section 20.6.
    fn has(&self, offset: u32) -> bool {
        let is_normal = matches!(offset, CTRLFCLR | CTRLFSET | EVCTRL | TEMP | PERBUF..=0x3D);
        !(self.is_split && is_normal)
    }
}

/// What an access of a register of normal mode gives in split mode.
const NOT_IN_SPLIT_MODE: PeripheralFault =
    PeripheralFault::Undefined { what: "a register of TCA that split mode does not have" };

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx.cycle);
        let offset = addr - self.base;
        if !self.has(offset) {
            return Err(NOT_IN_SPLIT_MODE);
        }
        if let Some(&mut value) = self.wide(offset) {
            let is_high = offset & 1 != 0;
            let byte = if self.is_split {
                value.to_le_bytes()[usize::from(is_high)]
            } else {
                self.temp.read(value, is_high)
            };
            return Ok(byte.into());
        }
        let value = match offset {
            CTRLA => self.ctrla,
            CTRLB => self.ctrlb,
            CTRLC => self.waveforms,
            CTRLD => self.is_split.into(),
            CTRLECLR | CTRLESET => {
                (u8::from(self.counts_down) * DIR) | (u8::from(self.locks_update) * LUPD)
            }
            CTRLFCLR | CTRLFSET => self.valid,
            EVCTRL => self.evctrl,
            INTCTRL => self.intctrl,
            INTFLAGS => self.intflags,
            DBGCTRL => self.dbgctrl,
            TEMP => self.temp.0,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle);
        let (offset, value) = (addr - self.base, value as u8);
        if !self.has(offset) {
            return Err(NOT_IN_SPLIT_MODE);
        }
        if self.wide(offset).is_some() {
            self.wide_write(offset, value);
            return Ok(());
        }
        let flags = 0b111 << CMP_SHIFT | OVF | if self.is_split { HUNF } else { 0 };
        match offset {
            CTRLA..=CTRLESET => self.control_write(offset, value, cx)?,
            CTRLFCLR => {
                self.valid &= !value;
                self.lock();
            }
            CTRLFSET => {
                self.valid |= value & 0b1111;
                self.lock();
            }
            EVCTRL => {
                if value & EVACT > 3 << 1 {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved event action (TCA.EVCTRL.EVACT)",
                    });
                }
                let is_reserved = ActionB::of(value).is_none() || value & EVACTA_RESERVED != 0;
                if self.is_later() && is_reserved {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved event action (TCA.EVCTRL.EVACTA or EVACTB)",
                    });
                }
                self.evctrl = if self.is_later() { value } else { value & (EVACT | CNTEI) };
                self.event = cx.nets.level(self.wires.event).bit() == Some(true);
                self.event_b = self.level_b(cx);
                (self.event_counts, self.restarts) = (None, None);
                if self.is_held() && self.is_enabled() {
                    self.restarts = Some(cx.cycle + 1);
                }
            }
            INTCTRL => self.intctrl = value & flags,
            INTFLAGS => self.intflags &= !value,
            // What halts the timer while a debugger halts the CPU, which the
            // simulation does not do to a chip.
            DBGCTRL => self.dbgctrl = value & 1,
            TEMP => self.temp.0 = value,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        self.check()
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let Interrupts { overflow, high_underflow, compare } = self.interrupts;
        let lines = [Some(overflow), Some(high_underflow), None, None];
        let lines = lines.into_iter().chain(compare.map(Some));
        let requested = lines.enumerate().filter(|&(flag, _)| {
            self.intflags & self.intctrl & 1 << flag != 0 && self.raised[flag] < cycle
        });
        requested.fold(0, |all, (_, line)| all | line.map_or(0, |line| 1 << line))
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle);
        match signal.number {
            USED => self.wires.generators.use_only(signal),
            HEARD => self.wires.waveforms.use_only(signal),
            _ => {
                let [follower, follows] = signal.data;
                self.following = self.following & !(1 << follower) | (follows as u8) << follower;
            }
        }
        Ok(())
    }

    /// The timer stands still in standby and power-down mode, by table 3-1 of
    /// DS80000886C, but on the 2-series with RUNSTDBY in standby mode:
    /// DS40002234B section 21.3.6.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.catch_up(cx.cycle);
        let is_kept = self.ctrla & RUNSTDBY != 0 && mode == Some(SleepMode::Standby.code());
        let users = cx.shared::<Shared>().clock_users;
        let new =
            if is_kept && self.is_enabled() { users | CLOCK_USER } else { users & !CLOCK_USER };
        if new != users {
            cx.shared_mut::<Shared>().clock_users = new;
        }
        let was_asleep = std::mem::replace(&mut self.asleep, mode.is_some() && !is_kept);
        if self.asleep || was_asleep {
            (self.event_counts, self.restarts) = (None, None);
        }
        self.divider.run(self.is_enabled() && !self.asleep, cx.cycle);
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.wires.generators.drive(0, cx);
        self.wires.waveforms.drive(0, cx);
        self.clone_from(initial);
        self.counted = cx.cycle;
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
