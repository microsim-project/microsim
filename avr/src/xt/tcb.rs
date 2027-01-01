//! The timer/counter type B. DS40002204A chapter 21.
//!
//! # Counting
//!
//! As with [`super::tca`], the counter changes on each tick of its clock, and
//! flags and outputs with the tick that ends the count that they are for.
//!
//! # Events
//!
//! An event goes through two flip-flops, so that it has its effect "two to
//! three" cycles after it arrives (section 21.3.3.2), and four later with the
//! noise canceller. A capture has the count of the cycle before that. In
//! Microchip's simulator the effect comes a cycle later. An event that comes
//! and goes between two edges of the clock is lost, which is a finding.
//!
//! With ASYNC the output of single-shot mode goes high as the event arrives,
//! also between two edges.
//!
//! In single-shot mode the counter runs while it is not at TOP: "the counter
//! will start counting as soon as the module is enabled", which is "prevented
//! by writing TOP to the Counter register" (section 21.3.3.1.7). In the
//! simulator a write of CNT or CCMP starts it as well, and so it does here.
//! A pulse that an event starts takes CCMP + 1 counts.
//!
//! # Silicon errata
//!
//! Every chip has those of DS80000886C sections 2.8.1, 2.8.4 and 2.8.5. An
//! event that is shorter than the clock that CLKSEL selects faults in the modes
//! that may miss it, a RESTART of TCA0 does not restart the counter, and CNT
//! and CCMP are 16-bit registers in 8-bit PWM mode too.
//!
//! With [`Erratum::TcbCaptureHigh`] CAPT is cleared by a read of CCMPH in place
//! of CCMPL. With [`Erratum::TcbPrescaledClock`] the mode FRQPW faults with a
//! prescaled clock, in which it may get stuck.
//!
//! # The tinyAVR 2-series
//!
//! DS40002234B chapter 22. An event comes from a channel that has synchronised
//! it and has its effect a cycle later, or three with ASYNC, as the counter
//! starts "two clock cycles after the event is received" (section 22.3.3.1.7).
//! In Microchip's simulator that is so for the events of software, which are
//! the only ones it has. In time-out mode the counter then stops at the cycles
//! between the edges, and not one below.
//!
//! The counter can count the edges of a second event. OVF is set after MAX, and
//! in 8-bit PWM mode after TOP, where CAPT is set after CCMPH. With CASCADE an
//! event for CAPT takes a cycle longer. In single-shot mode EDGE has both edges
//! start the counter. Of the errata it has that of CNT and CCMP alone:
//! DS80000902F section 2.7.1.
//!
//! # Not modelled
//!
//! These fault: SYNCUPD in the modes that an event starts, CLK_TCA while TCA0
//! counts events, or in standby mode, and a change of the mode of a timer that
//! runs and has its pin.
// TODO: measure on an ATtiny1614 the count that a capture has, and how long a
// pulse of single-shot mode is.

use std::collections::VecDeque;

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::first;
use microsim_core::sim::net::NetId;
use microsim_core::{Finding, PeripheralFault};

use super::description::{ModelledRegister, Series};
use super::divider::Divider;
use super::errata::{Errata, Erratum};
use super::events::{Generators, HEARD, USED};
use super::pins::{Drives, Output, Shared};
use super::slpctrl::Mode as SleepMode;
use super::tca;
use super::temp::Temp;

const CTRLA: u32 = 0x00;
const CTRLB: u32 = 0x01;
const EVCTRL: u32 = 0x04;
const INTCTRL: u32 = 0x05;
const INTFLAGS: u32 = 0x06;
const STATUS: u32 = 0x07;
const DBGCTRL: u32 = 0x08;
const TEMP: u32 = 0x09;
const CNT: u32 = 0x0A;
const CCMP: u32 = 0x0C;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 21.4.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", CTRLA),
    zeroed("CTRLB", CTRLB),
    zeroed("EVCTRL", EVCTRL),
    zeroed("INTCTRL", INTCTRL),
    zeroed("INTFLAGS", INTFLAGS),
    zeroed("STATUS", STATUS),
    zeroed("DBGCTRL", DBGCTRL),
    zeroed("TEMP", TEMP),
    zeroed("CNT", CNT),
    zeroed("CCMP", CCMP),
];

/// The bits of CTRLA. Section 21.5.1, whose table has CLKTCA at 3, but whose
/// text and Microchip's header and simulator have it at 2.
const RUNSTDBY: u8 = 1 << 6;
const SYNCUPD: u8 = 1 << 4;
const CLKSEL: u8 = 0b11 << 1;
const CLKDIV2: u8 = 1 << 1;
const CLKTCA: u8 = 2 << 1;
const ENABLE: u8 = 1 << 0;
/// Those of the 2-series. DS40002234B section 22.5.1.
const CASCADE: u8 = 1 << 5;
const LATER_CLKSEL: u8 = 0b111 << 1;
const EVENT: u8 = 7 << 1;

/// The bits of INTCTRL and INTFLAGS. DS40002234B sections 22.5.4 and 22.5.5.
/// The 0- and 1-series have CAPT alone.
const CAPT: u8 = 1 << 0;
const OVF: u8 = 1 << 1;

/// The bits of CTRLB. Section 21.5.2.
const ASYNC: u8 = 1 << 6;
const CCMPINIT: u8 = 1 << 5;
const CCMPEN: u8 = 1 << 4;
const CNTMODE: u8 = 0b111;

/// The bits of EVCTRL. Section 21.5.3.
const FILTER: u8 = 1 << 6;
const EDGE: u8 = 1 << 4;
const CAPTEI: u8 = 1 << 0;

/// The numbers of the signals with which TCA0 says that its clock is another
/// one, and that it has overflowed.
pub const CLOCK: u32 = 1;
pub const RESTART: u32 = 2;

/// From the edge that samples an event to the one with its effect.
const SYNCHRONISER: u64 = 2;
/// How much longer that takes with the noise canceller. Section 21.3.3.3.
const FILTERED: u64 = 4;
/// The samples after the first that have to be the same for it.
const FILTER_SAMPLES: u64 = 3;

/// The modes. Section 21.5.2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Periodic,
    TimeOut,
    Capture,
    Frequency,
    PulseWidth,
    FrequencyAndPulseWidth,
    SingleShot,
    Pwm,
}

impl Mode {
    fn of(ctrlb: u8) -> Mode {
        match ctrlb & CNTMODE {
            0 => Mode::Periodic,
            1 => Mode::TimeOut,
            2 => Mode::Capture,
            3 => Mode::Frequency,
            4 => Mode::PulseWidth,
            5 => Mode::FrequencyAndPulseWidth,
            6 => Mode::SingleShot,
            _ => Mode::Pwm,
        }
    }

    /// Whether an event starts the counter.
    fn is_started(self) -> bool {
        matches!(self, Mode::TimeOut | Mode::FrequencyAndPulseWidth | Mode::SingleShot)
    }

    fn captures(self) -> bool {
        use Mode::{Capture, Frequency, FrequencyAndPulseWidth, PulseWidth};
        matches!(self, Capture | Frequency | PulseWidth | FrequencyAndPulseWidth)
    }

    fn listens(self) -> bool {
        !matches!(self, Mode::Periodic | Mode::Pwm)
    }
}

/// What the timer is connected to.
#[derive(Clone, Debug)]
pub struct Wires {
    pub output: Output,
    pub series: Series,
    /// What it gets from the event system, and the same without a synchroniser.
    pub event: NetId,
    pub asynchronous: NetId,
    /// What it can count.
    pub count: Option<NetId>,
    /// CAPT, and OVF if it has that.
    pub generators: Generators,
    /// WO for the CCL, whether or not it is on its pin.
    pub waveforms: Generators,
    /// Where the registers of TCA0 are.
    pub tca: Option<u16>,
}

/// A change of the event that has gone through the first flip-flop.
#[derive(Clone, Copy, Debug)]
struct Sampled {
    /// The cycle in which it has its effect.
    at: u64,
    high: bool,
    /// The last cycle in which another change takes it back.
    settles: u64,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    errata: Errata,
    /// Which TCB it is.
    number: u32,
    irq: u32,
    wires: Wires,
    ctrla: u8,
    ctrlb: u8,
    evctrl: u8,
    intctrl: u8,
    dbgctrl: u8,
    temp: Temp,
    count: u16,
    compare: u16,
    /// The cycle in which CAPT was set, if it is.
    capt: Option<u64>,
    /// The same of OVF.
    ovf: Option<u64>,
    /// The counter runs, in a mode that an event starts.
    runs: bool,
    /// The cycle in which it starts, as an event has it do.
    starts: Option<u64>,
    /// The pulse has been captured, in the mode FRQPW.
    is_captured: bool,
    /// The output of single-shot and 8-bit PWM mode.
    waveform: bool,
    divider: Divider,
    /// CLK_TCA, and that it counts what the model cannot follow.
    timer_clock: Divider,
    follows_events: bool,
    /// The cycle up to which it has counted.
    counted: u64,
    /// The level of its event at the last sample.
    sampled: bool,
    /// The cycle of the last sample that differed.
    changed: u64,
    changes: VecDeque<Sampled>,
    /// It has started to sample its event since the function last ran.
    is_fresh: bool,
    /// The cycle in which CAPT last had its event.
    pulsed: Option<u64>,
    /// The same of OVF.
    wrapped: Option<u64>,
    /// The level of the event that it counts, and the cycle in which an edge of
    /// that counts.
    counting: bool,
    event_counts: Option<u64>,
    asleep: bool,
    /// What the silicon does not do dependably happened.
    undecided: Option<&'static str>,
}

pub type Tcb = Async<Regs>;

/// The timer at `base` that is number `number` of its kind, requesting the
/// interrupt `irq`.
pub fn new(base: u16, number: u32, irq: u32, wires: Wires, errata: Errata) -> Tcb {
    let regs = Regs {
        base: base.into(),
        errata,
        number,
        irq,
        wires,
        ctrla: 0,
        ctrlb: 0,
        evctrl: 0,
        intctrl: 0,
        dbgctrl: 0,
        temp: Temp::default(),
        count: 0,
        compare: 0,
        capt: None,
        ovf: None,
        runs: false,
        starts: None,
        is_captured: false,
        waveform: false,
        divider: Divider::default(),
        timer_clock: Divider::default(),
        follows_events: false,
        counted: 0,
        sampled: false,
        changed: 0,
        changes: VecDeque::new(),
        is_fresh: false,
        pulsed: None,
        wrapped: None,
        counting: false,
        event_counts: None,
        asleep: false,
        undecided: None,
    };
    Async::new(regs, behaviour).between_edges()
}

/// Do in each cycle what others can tell that the timer did, and take in its
/// event.
async fn behaviour(cx: Cx<Regs>) {
    let changes = || {
        let event = cx.regs(|regs| regs.event());
        cx.nets(|nets, _| nets.changes(event))
    };
    let mut driven = None;
    // The changes of its event that it has seen, and the edge that samples
    // the last of them.
    let mut seen = changes();
    let mut sampling: Option<(u64, u64)> = None;
    loop {
        let (now, is_early) = (cx.now(), cx.early());
        if cx.regs(|regs| std::mem::take(&mut regs.is_fresh)) {
            (seen, sampling) = (changes(), None);
        }
        if !is_early && let Some((_, count)) = sampling.take_if(|(at, _)| *at <= now) {
            cx.access(|regs, bus| regs.sample(count, bus));
        }
        if cx.regs(|regs| regs.listens()) {
            let changed = changes() - std::mem::replace(&mut seen, changes());
            if changed != 0 {
                let edge = if is_early { now } else { now + 1 };
                let before = sampling.filter(|&(at, _)| at == edge).map_or(0, |(_, count)| count);
                sampling = Some((edge, before + changed));
                cx.access(|regs, bus| regs.arrive(edge, bus));
            }
        } else {
            (seen, sampling) = (changes(), None);
        }
        let wake = cx.access(|regs, bus| {
            if !is_early {
                regs.catch_up(bus.cycle);
                regs.count_take_in(bus);
            }
            regs.show(&mut driven, is_early, bus);
            regs.wake(if is_early { now - 1 } else { now })
        });
        let mut waits: Vec<Wait<_>> = vec![cx.written()];
        if cx.regs(|regs| regs.listens()) {
            waits.push(cx.changed(cx.regs(|regs| regs.event())));
        }
        waits.extend(cx.regs(|regs| regs.counted_event()).map(|event| cx.changed(event)));
        let wake = wake.into_iter().chain(sampling.map(|(at, _)| at)).min();
        waits.extend(wake.map(|at| if at <= now { cx.edge() } else { cx.until(at) }));
        first(waits).await;
    }
}

impl Regs {
    fn mode(&self) -> Mode {
        Mode::of(self.ctrlb)
    }

    /// What CLKSEL of CTRLA selects.
    fn clksel(&self) -> u8 {
        self.ctrla & LATER_CLKSEL
    }

    /// What CAPT gets.
    fn event(&self) -> NetId {
        if self.is_asynchronous() { self.wires.asynchronous } else { self.wires.event }
    }

    /// The event whose edges it counts, if it does.
    fn counted_event(&self) -> Option<NetId> {
        self.wires.count.filter(|_| self.clksel() == EVENT && self.is_on())
    }

    /// Take in the level of the event that it counts.
    fn count_take_in(&mut self, cx: &BusCx) {
        let Some(event) = self.counted_event() else { return };
        let level = cx.nets.level(event).bit() == Some(true);
        if level && !std::mem::replace(&mut self.counting, level) {
            self.event_counts = Some(cx.cycle + 1);
        }
        self.counting = level;
    }

    /// Whether an event to the level `high` is the first of a measurement, or
    /// the one that starts or captures. Section 21.5.3, and DS40002234B section
    /// 22.5.3, which has both edges start the counter of single-shot mode.
    fn is_first(&self, high: bool) -> bool {
        let is_inverted = self.evctrl & EDGE != 0;
        let is_both = self.mode() == Mode::SingleShot && self.wires.series == Series::Two;
        high != is_inverted || is_both && is_inverted
    }

    /// From the edge that samples an event to the one with its effect.
    fn delay(&self) -> u64 {
        // The channels of the 2-series have the synchroniser.
        let is_synchronised = self.wires.series == Series::Two && !self.is_asynchronous();
        let synchroniser = if is_synchronised { 0 } else { SYNCHRONISER };
        synchroniser + u64::from(self.ctrla & CASCADE != 0)
    }

    fn is_on(&self) -> bool {
        self.ctrla & ENABLE != 0 && !self.asleep
    }

    /// Whether an event has an effect.
    fn listens(&self) -> bool {
        self.is_on() && self.evctrl & CAPTEI != 0 && self.mode().listens()
    }

    /// Whether an event sets the output as it arrives.
    fn is_asynchronous(&self) -> bool {
        self.ctrlb & ASYNC != 0 && self.mode() == Mode::SingleShot
    }

    /// Whether the counter runs.
    fn is_running(&self) -> bool {
        self.is_on() && (self.runs || !self.mode().is_started())
    }

    /// The clock that it counts.
    fn clock(&self) -> &Divider {
        if self.clksel() == CLKTCA { &self.timer_clock } else { &self.divider }
    }

    /// TOP, in the modes that have one.
    fn top(&self) -> Option<u16> {
        match self.mode() {
            Mode::Periodic | Mode::TimeOut | Mode::SingleShot => Some(self.compare),
            Mode::Pwm => Some(self.compare & 0xFF),
            _ => None,
        }
    }

    /// The event has changed, which the edge `edge` samples.
    fn arrive(&mut self, edge: u64, cx: &BusCx) {
        if !self.is_asynchronous() || self.runs || self.starts.is_some() {
            return;
        }
        let high = cx.nets.level(self.event()).bit() == Some(true);
        if !self.is_first(high) || !self.changes.is_empty() {
            return;
        }
        self.waveform = true;
        let at = edge + self.delay();
        self.changes.push_back(Sampled { at, high, settles: 0 });
    }

    /// Sample the event, which has changed `count` times since the edge before.
    fn sample(&mut self, count: u64, cx: &mut BusCx) {
        // The event may have its effect with this edge.
        self.catch_up(cx.cycle - 1);
        let time = cx.clock.time_of_edge(cx.cycle);
        let high = cx.nets.level_before(self.event(), time).bit() == Some(true);
        if self.is_asynchronous() {
            self.sampled = high;
            return;
        }
        if count > 1 {
            let limit = "the shortest event of a timer/counter B";
            cx.report(Finding::pulse_duration(self.wires.event, time, limit));
        }
        if std::mem::replace(&mut self.sampled, high) == high {
            return;
        }
        let now = cx.cycle;
        let since = now - std::mem::replace(&mut self.changed, now);
        let is_fragile = matches!(self.mode(), Mode::TimeOut | Mode::Frequency | Mode::PulseWidth);
        let is_fragile = is_fragile && self.wires.series == Series::ZeroAndOne;
        if is_fragile && since < self.clock().period() {
            self.undecided = Some(
                "an event that is shorter than the clock of a timer/counter B, which it may miss \
                 by an erratum (TCB.CTRLA.CLKSEL)",
            );
        }
        if self.evctrl & FILTER == 0 {
            self.changes.push_back(Sampled { at: now + self.delay(), high, settles: 0 });
        } else if self.changes.pop_back_if(|last| now <= last.settles).is_none() {
            let at = now + self.delay() + FILTERED;
            self.changes.push_back(Sampled { at, high, settles: now + FILTER_SAMPLES });
        }
    }

    /// Count up to the cycle `to`, with what the events do on the way.
    fn catch_up(&mut self, to: u64) {
        while self.counted < to {
            let event = self.changes.front().map(|change| change.at);
            let next = event.into_iter().chain(self.starts).min().filter(|&at| at <= to);
            let Some(at) = next else {
                self.count_to(to);
                return;
            };
            self.count_to(at - 1);
            let change = self.changes.pop_front_if(|change| change.at == at);
            // An event that changes the counter leaves no tick to count.
            if change.is_some_and(|change| self.act(change)) {
                self.counted = at;
                self.event_counts.take_if(|cycle| *cycle == at);
            }
            if self.starts.take_if(|start| *start == at).is_some() {
                (self.count, self.runs, self.waveform) = (0, true, true);
                self.counted = at;
                self.event_counts.take_if(|cycle| *cycle == at);
            }
            self.count_to(at);
        }
    }

    /// Do what the event does that changed as `change` says. Whether it changed
    /// the counter. Section 21.5.3.
    fn act(&mut self, change: Sampled) -> bool {
        // The first edge of a measurement, and the one that starts or captures.
        let is_first = self.is_first(change.high);
        match (self.mode(), is_first) {
            (Mode::TimeOut, true) => (self.count, self.runs) = (0, true),
            (Mode::TimeOut, false) => {
                // The counter of the 2-series has the cycle of the edge too.
                if self.wires.series == Series::Two {
                    self.count_to(change.at);
                }
                self.runs = false;
            }
            (Mode::Capture, true) | (Mode::PulseWidth, false) => {
                self.capture(change.at);
                return false;
            }
            (Mode::Frequency, true) => {
                self.capture(change.at);
                self.count = 0;
            }
            (Mode::PulseWidth, true) => self.count = 0,
            // Once it is over, the next waits until CCMP is read.
            (Mode::FrequencyAndPulseWidth, true) if self.runs => {
                self.runs = false;
                self.raise(change.at);
            }
            (Mode::FrequencyAndPulseWidth, true) if self.capt.is_none() => {
                (self.count, self.runs, self.is_captured) = (0, true, false);
            }
            (Mode::FrequencyAndPulseWidth, false) if self.runs && !self.is_captured => {
                (self.compare, self.is_captured) = (self.count, true);
                return false;
            }
            (Mode::SingleShot, true) if !self.runs && self.starts.is_none() => {
                // Without a clock that ticks by itself it starts at once.
                self.starts = match self.clksel() {
                    EVENT => Some(change.at),
                    _ => self.clock().tick(change.at - 1, 1),
                };
                if self.starts.is_none() {
                    self.undecided = Some("an event while CLK_TCA stands still (TCB.CTRLA.CLKSEL)");
                }
                return false;
            }
            _ => return false,
        }
        true
    }

    fn capture(&mut self, cycle: u64) {
        self.compare = self.count;
        self.raise(cycle);
    }

    /// Set CAPT in the cycle `cycle`, with its event.
    fn raise(&mut self, cycle: u64) {
        self.capt.get_or_insert(cycle);
        self.pulsed = Some(cycle);
    }

    /// Count up to the cycle `to`, with no event on the way.
    fn count_to(&mut self, to: u64) {
        let from = self.counted;
        self.counted = from.max(to);
        if self.clksel() == EVENT {
            let counts = self.event_counts.take_if(|cycle| *cycle <= to);
            if let Some(cycle) = counts.filter(|_| self.is_running()) {
                self.tick(cycle);
            }
            return;
        }
        let clock = *self.clock();
        let ticks = clock.ticks(from, to);
        let mut done = 0;
        while done < ticks && self.is_running() {
            let quiet = self.quiet_ticks().min(ticks - done);
            self.count += quiet as u16;
            if quiet > 0 && self.mode() == Mode::SingleShot {
                self.waveform = true;
            }
            done += quiet;
            if done < ticks {
                done += 1;
                self.tick(clock.tick(from, done).expect("it runs"));
            }
        }
    }

    /// How many ticks come before the next at which something can happen.
    fn quiet_ticks(&self) -> u64 {
        let mut stops = [self.top(), Some(0xFFFF), None, None];
        match self.mode() {
            Mode::Pwm => {
                stops = [self.top(), Some(0xFF), Some(self.compare >> 8), None];
                if self.count == 0 {
                    return 0;
                }
            }
            // Its first tick sets the output.
            Mode::SingleShot if !self.waveform => return 0,
            _ => {}
        }
        let quiet = stops.into_iter().flatten().filter_map(|stop| stop.checked_sub(self.count));
        quiet.min().unwrap_or(0).into()
    }

    /// Do the tick in the cycle `cycle`.
    fn tick(&mut self, cycle: u64) {
        let is_top = self.top() == Some(self.count);
        let is_later = self.wires.series == Series::Two;
        let (is_capt, is_ovf) = match self.mode() {
            Mode::Pwm if is_later => (self.count == self.compare >> 8, is_top),
            _ => (is_top, self.count == 0xFFFF),
        };
        if is_capt {
            self.raise(cycle);
        }
        if is_ovf && is_later {
            self.ovf.get_or_insert(cycle);
            self.wrapped = Some(cycle);
        }
        match self.mode() {
            Mode::Periodic if is_top => self.count = 0,
            Mode::SingleShot if is_top => (self.runs, self.waveform) = (false, false),
            Mode::SingleShot => {
                self.waveform = true;
                self.count = self.count.wrapping_add(1);
            }
            Mode::Pwm => {
                let duty = self.compare >> 8;
                if self.count == 0 {
                    self.waveform = true;
                }
                if self.count == duty {
                    self.waveform = false;
                }
                self.count = if is_top { 0 } else { (self.count + 1) & 0xFF };
            }
            _ => self.count = self.count.wrapping_add(1),
        }
    }

    /// The cycle after `now` at which the timer next does something that
    /// others can tell, if an event has it do nothing before.
    fn wake(&self, now: u64) -> Option<u64> {
        let has_pulsed = self.pulsed == Some(now) || self.wrapped == Some(now);
        if has_pulsed && self.wires.generators.high() != 0 {
            return Some(now + 1);
        }
        let event = self.changes.front().map(|change| change.at);
        let is_shown = self.ctrlb & CCMPEN != 0 || self.wires.waveforms.used() != 0;
        let has_output = is_shown && matches!(self.mode(), Mode::SingleShot | Mode::Pwm);
        let is_heard =
            self.wires.generators.used() != 0 || has_output || self.intctrl & !self.flags() != 0;
        let ticks = is_heard && self.is_running() && self.clksel() != EVENT;
        let tick = ticks.then(|| self.clock().tick(now.max(self.counted), self.quiet_ticks() + 1));
        event.into_iter().chain(self.event_counts).chain(self.starts).chain(tick.flatten()).min()
    }

    /// Show the others what the timer has.
    fn show(&mut self, driven: &mut Option<Option<bool>>, is_early: bool, cx: &mut BusCx) {
        if let Some(what) = self.undecided {
            cx.fault(PeripheralFault::Unmodelled { what });
        }
        let level = match self.mode() {
            Mode::SingleShot | Mode::Pwm => self.waveform,
            _ => self.ctrlb & CCMPINIT != 0,
        };
        let value = (self.ctrlb & CCMPEN != 0).then_some(level);
        if driven.replace(value) != Some(value) {
            self.wires.output.drive(Drives::of(value), cx);
        }
        self.wires.waveforms.pass_on(level.into(), cx);
        if !is_early {
            let captured = u32::from(self.pulsed == Some(cx.cycle));
            let wrapped = u32::from(self.wrapped == Some(cx.cycle));
            self.wires.generators.drive(captured | wrapped << 1, cx);
        }
    }

    /// INTFLAGS.
    fn flags(&self) -> u8 {
        let flag = |set: Option<u64>, bit| if set.is_some() { bit } else { 0 };
        flag(self.capt, CAPT) | flag(self.ovf, OVF)
    }

    /// Start or stop as the registers say, in the cycle `now`.
    fn set_up(&mut self, now: u64) {
        let is_on = self.is_on();
        self.divider.divide(u32::from(self.clksel() == CLKDIV2));
        self.divider.run(is_on, now);
        if !is_on {
            (self.runs, self.starts, self.event_counts) = (false, None, None);
            self.changes.clear();
            if self.mode() == Mode::SingleShot {
                self.waveform = false;
            }
        } else if self.mode() == Mode::SingleShot
            && self.starts.is_none()
            && self.count != self.compare
        {
            self.runs = true;
        }
    }

    /// Refuse what the timer is set up for and the model does not have.
    fn check(&self) -> Result<(), PeripheralFault> {
        let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
        if self.ctrla & ENABLE == 0 {
            return Ok(());
        }
        let (mode, clksel) = (self.mode(), self.clksel());
        let may_stick = self.errata.has(Erratum::TcbPrescaledClock);
        if mode == Mode::FrequencyAndPulseWidth && clksel != 0 && may_stick {
            return unmodelled(
                "the mode FRQPW with a prescaled clock, in which an erratum may have the timer \
                 get stuck (TCB.CTRLA.CLKSEL)",
            );
        }
        if clksel == CLKTCA && self.follows_events {
            return unmodelled("a clock from TCA0 while that counts events (TCB.CTRLA.CLKSEL)");
        }
        if self.ctrla & SYNCUPD != 0 && (mode.is_started() || clksel == CLKDIV2) {
            return unmodelled(
                "SYNCUPD in a mode that an event starts, or with CLKDIV2 (TCB.CTRLA)",
            );
        }
        if self.is_asynchronous() && self.evctrl & FILTER != 0 {
            return unmodelled("the noise canceller with ASYNC (TCB.EVCTRL.FILTER)");
        }
        Ok(())
    }

    /// Write `value` to CTRLA.
    fn ctrla_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let (is_reserved, later) = match self.wires.series {
            Series::ZeroAndOne => (value & CLKSEL == CLKSEL, 0),
            Series::Two => {
                let is_known = matches!(value & LATER_CLKSEL, 0 | CLKDIV2 | CLKTCA | EVENT);
                (!is_known, LATER_CLKSEL | CASCADE)
            }
        };
        if is_reserved {
            return Err(PeripheralFault::Undefined { what: "a reserved clock (TCB.CTRLA.CLKSEL)" });
        }
        let (was_on, followed) = (self.is_on(), self.follows());
        self.ctrla = value & (RUNSTDBY | SYNCUPD | CLKSEL | ENABLE | later);
        if !was_on {
            self.listen(cx);
        }
        self.clock_take(cx);
        if let Some(tca) = self.wires.tca
            && self.follows() != followed
        {
            let data = [self.number, self.follows().into()];
            cx.peripheral_signal(tca.into(), Signal { number: tca::FOLLOW, data });
        }
        Ok(())
    }

    /// Whether an overflow of TCA0 restarts the counter.
    fn follows(&self) -> bool {
        self.ctrla & (SYNCUPD | ENABLE) == SYNCUPD | ENABLE
    }

    /// Start to sample the event.
    fn listen(&mut self, cx: &BusCx) {
        self.sampled = cx.nets.level(self.event()).bit() == Some(true);
        let counted = self.wires.count.map(|event| cx.nets.level(event).bit());
        self.counting = counted == Some(Some(true));
        self.changed = 0;
        self.changes.clear();
        self.is_fresh = true;
    }

    /// Take over the clock of TCA0.
    fn clock_take(&mut self, cx: &BusCx) {
        let clock = cx.shared::<Shared>().timer_clock;
        (self.timer_clock, self.follows_events) = (clock.divider, clock.counts_events);
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.catch_up(cx.cycle);
        let offset = addr - self.base;
        let is_high = offset & 1 != 0;
        let value = match offset {
            CTRLA => self.ctrla,
            CTRLB => self.ctrlb,
            EVCTRL => self.evctrl,
            INTCTRL => self.intctrl,
            INTFLAGS => self.flags(),
            STATUS => self.is_running().into(),
            DBGCTRL => self.dbgctrl,
            TEMP => self.temp.0,
            CNT..CCMP => self.temp.read(self.count, is_high),
            CCMP..=0x0D => {
                // Section 21.3.3.1.3 has a read of the low byte do so.
                let clears = is_high == self.errata.has(Erratum::TcbCaptureHigh);
                if clears && self.mode().captures() {
                    self.capt = None;
                }
                self.temp.read(self.compare, is_high)
            }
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
        let is_high = offset & 1 != 0;
        match offset {
            CTRLA => self.ctrla_write(value, cx)?,
            CTRLB => {
                let value = value & (ASYNC | CCMPINIT | CCMPEN | CNTMODE);
                let has_pin = (self.ctrlb | value) & CCMPEN != 0;
                if self.is_on() && has_pin && Mode::of(value) != self.mode() {
                    return Err(PeripheralFault::Undefined {
                        what: "a change of the mode of a timer that runs and has its pin, whose \
                               output is unpredictable (TCB.CTRLB.CNTMODE)",
                    });
                }
                if Mode::of(value) != self.mode() {
                    (self.runs, self.starts, self.waveform) = (false, None, false);
                    self.changes.clear();
                }
                let event = self.event();
                self.ctrlb = value;
                if self.event() != event {
                    self.listen(cx);
                }
            }
            EVCTRL => {
                self.evctrl = value & (FILTER | EDGE | CAPTEI);
                self.listen(cx);
            }
            INTCTRL => {
                let later = if self.wires.series == Series::Two { OVF } else { 0 };
                self.intctrl = value & (CAPT | later);
            }
            INTFLAGS => {
                self.capt.take_if(|_| value & CAPT != 0);
                self.ovf.take_if(|_| value & OVF != 0);
            }
            // Read-only.
            STATUS => {}
            // What halts the timer while a debugger halts the CPU, which the
            // simulation does not do to a chip.
            DBGCTRL => self.dbgctrl = value & 1,
            TEMP => self.temp.0 = value,
            CNT..=0x0D => {
                let Some(value) = self.temp.write(value, is_high) else { return Ok(()) };
                if offset < CCMP {
                    self.count = value;
                } else {
                    self.compare = value;
                }
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        self.set_up(cx.cycle);
        self.check()
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let is_due = [(self.capt, CAPT), (self.ovf, OVF)]
            .into_iter()
            .any(|(set, bit)| self.intctrl & bit != 0 && set.is_some_and(|set| set < cycle));
        u64::from(is_due) << self.irq
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle);
        match signal.number {
            USED => self.wires.generators.use_only(signal),
            HEARD => self.wires.waveforms.use_only(signal),
            CLOCK => {
                self.clock_take(cx);
                self.check()?;
            }
            _ if self.is_on() => self.count = 0,
            _ => {}
        }
        Ok(())
    }

    /// "All operations are halted in Power-Down sleep mode", and in standby
    /// mode without RUNSTDBY. Section 21.3.6.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.catch_up(cx.cycle);
        let is_enabled = self.ctrla & ENABLE != 0;
        let is_kept = self.ctrla & RUNSTDBY != 0 && mode == Some(SleepMode::Standby.code());
        // That of the 2-series has a RUNSTDBY too.
        let has_clock = self.wires.series == Series::Two;
        if is_enabled && is_kept && self.clksel() == CLKTCA && !has_clock {
            return Err(PeripheralFault::Undefined {
                what: "standby mode with RUNSTDBY and a clock from TCA0 (TCB.CTRLA)",
            });
        }
        let bit = 1 << self.number;
        let users = cx.shared::<Shared>().clock_users;
        let new = if is_enabled && is_kept { users | bit } else { users & !bit };
        if new != users {
            cx.shared_mut::<Shared>().clock_users = new;
        }
        let was_asleep = std::mem::replace(&mut self.asleep, mode.is_some() && !is_kept);
        if was_asleep && !self.asleep {
            self.listen(cx);
        }
        let (runs, waveform) = (self.runs, self.waveform);
        self.set_up(cx.cycle);
        // It goes on where it stopped.
        (self.runs, self.waveform) = (runs, waveform);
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
