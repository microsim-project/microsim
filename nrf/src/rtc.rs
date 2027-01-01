//! RTC, the real-time counters.
//!
//! 4413_417 v1.11 section 6.22.
//!
//! # Timing
//!
//! The counter runs from the LFCLK, whose edges are in [`crate::lfclk`]. A task
//! takes effect once the clock had a falling and then a rising edge, 15 to 46
//! µs after it was triggered (section 6.22.8). With a prescaler of 0 the
//! counter is incremented from that edge on, for a START, and is cleared at
//! that edge, for a CLEAR.
//!
//! A value written to a CC register counts from that same edge on, and the one
//! it had before until then. The document only says that a value of COUNTER + 1
//! "may not trigger" and that one of COUNTER + 2 does (section 6.22.7). On an
//! nRF52840-QIAA-D one of COUNTER + 1 did when it was written in the first half
//! of the period. Less than 62.5 ns before a rising edge the document promises
//! nothing, and there the value is late by one more period.
//!
//! A read of COUNTER takes the core five cycles of the 16 MHz clock (section
//! 6.22.9).
//!
//! # Without the LFCLK
//!
//! A task waits until the LFCLK runs. The document says both that a task starts
//! the LFCLK (section 6.22.8) and that firmware has to (section 6.22.1). Here
//! firmware has to.
// TODO: check on hardware whether a START starts the LFCLK.
//!
//! Reading the RTC's own registers is a finding until the LFCLK runs, as they
//! have invalid values then (4413_679 v1.4 section 3.1, erratum 20). Here they
//! read as if they were valid.
//!
//! # What has no model
//!
//! The chip may trigger the tasks that a COMPARE event is connected with twice,
//! if the core uses the RTC's registers at the time (4413_679 v1.4 section
//! 3.19, erratum 179). Here it triggers them once.

use std::collections::VecDeque;

use microsim_core::Finding;

use crate::Shared;
use crate::interface::{Io, Model, Refused, event_bit};
use crate::lfclk::Lfclk;
use crate::ppi::PERIOD;

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const CLEAR: u32 = 0x008;
const TRIGOVRFLW: u32 = 0x00C;
const TICK: u32 = 0x100;
const OVRFLW: u32 = 0x104;
const COMPARE: u32 = 0x140;
const EVTEN: u32 = 0x340;
const EVTENSET: u32 = 0x344;
const EVTENCLR: u32 = 0x348;
const COUNTER: u32 = 0x504;
const PRESCALER: u32 = 0x508;
const CC: u32 = 0x540;
const CC_END: u32 = CC + 4 * CHANNELS as u32;

/// The most CC registers that an RTC has.
const CHANNELS: usize = 4;

/// The counter has 24 bits.
const MASK: u32 = 0xFF_FFFF;
/// What TRIGOVRFLW sets the counter to.
const NEAR_OVERFLOW: u32 = 0xFF_FFF0;

/// The cycles that a read of COUNTER takes the core beyond the 2 of any load:
/// "a fixed five PCLK16M clock cycles".
const COUNTER_READ: u64 = 5 * PERIOD - 2;

/// A CC register.
#[derive(Clone, Copy, Default)]
struct Compare {
    value: u32,
    /// The value before the last write, which counts up to the edge `until`.
    old: u32,
    until: u64,
}

#[derive(Clone)]
pub(crate) struct Rtc {
    /// The number of CC registers, 3 or 4.
    channels: usize,
    /// START was triggered, and STOP was not since.
    started: bool,
    /// The tasks that wait for their edge, with the edge.
    waiting: VecDeque<(u64, u32)>,
    running: bool,
    /// The counter at the edge `base`, at which the prescaler started over.
    count: u32,
    base: u64,
    /// The LFCLK's periods for an increment.
    period: u64,
    /// The latest edge at which anything was done.
    done: u64,
    prescaler: u32,
    evten: u32,
    cc: [Compare; CHANNELS],
}

fn lfclk<'a>(io: &'a Io) -> &'a Lfclk {
    &io.bus.shared::<Shared>().lfclk
}

impl Rtc {
    pub fn new(channels: usize) -> Rtc {
        Rtc {
            channels,
            started: false,
            waiting: VecDeque::new(),
            running: false,
            count: 0,
            base: 0,
            period: 1,
            done: 0,
            prescaler: 0,
            evten: 0,
            cc: [Compare::default(); CHANNELS],
        }
    }

    /// The increments from `base` up to `edge`.
    fn increments(&self, edge: u64) -> u64 {
        if self.running { (edge - self.base) / self.period } else { 0 }
    }

    /// The counter at `edge`.
    fn counter(&self, edge: u64) -> u32 {
        // Whole turns of the counter do not matter.
        self.count.wrapping_add(self.increments(edge) as u32) & MASK
    }

    /// The first edge after `after` at which the counter is incremented to
    /// `value`.
    fn edge_of(&self, value: u32, after: u64) -> u64 {
        let left = value.wrapping_sub(self.counter(after)) & MASK;
        let left = if left == 0 { MASK + 1 } else { left };
        self.base + (self.increments(after) + u64::from(left)) * self.period
    }

    /// The next edge with a match of the CC register `cc`.
    fn matches(&self, cc: Compare) -> u64 {
        let old = self.edge_of(cc.old, self.done);
        if old <= cc.until { old } else { self.edge_of(cc.value, self.done.max(cc.until)) }
    }

    /// The next edge at which something happens, with the events of the bits
    /// `routed` enabled.
    fn edge_next(&self, routed: u32) -> Option<u64> {
        let task = self.waiting.front().map(|&(edge, _)| edge);
        if !self.running {
            return task;
        }
        let is_routed = |event| routed & event_bit(event) != 0;
        let tick =
            is_routed(TICK).then(|| self.base + (self.increments(self.done) + 1) * self.period);
        let overflow = is_routed(OVRFLW).then(|| self.edge_of(0, self.done));
        let compares = self.cc[..self.channels].iter().enumerate();
        let compares = compares.filter(|&(n, _)| is_routed(COMPARE + 4 * n as u32));
        let compares = compares.map(|(_, &cc)| self.matches(cc));
        task.into_iter().chain(tick).chain(overflow).chain(compares).min()
    }

    /// Do `task` at its edge. An increment at that edge is still to come.
    fn task_do(&mut self, task: u32, edge: u64) {
        if task == START && self.running {
            return;
        }
        match task {
            START => {
                self.running = true;
                self.base = self.base.max(edge - 1);
            }
            STOP => {
                self.count = self.counter(edge - 1);
                self.running = false;
                self.base = edge - 1;
            }
            CLEAR | TRIGOVRFLW => {
                self.count = if task == CLEAR { 0 } else { NEAR_OVERFLOW };
                self.base = edge;
            }
            _ => unreachable!("an RTC has no other tasks"),
        }
        // "The PRESCALER is restarted on START, CLEAR, and TRIGOVRFLW, meaning
        // the prescaler value is latched to an internal register".
        self.period = u64::from(self.prescaler) + 1;
    }

    /// Generate the events of an increment at `edge`.
    fn increment(&self, edge: u64, io: &mut Io) {
        let mut event = |event| io.event_routed(event, self.evten & event_bit(event) != 0);
        event(TICK);
        let counter = self.counter(edge);
        if counter == 0 {
            event(OVRFLW);
        }
        for (n, cc) in self.cc[..self.channels].iter().enumerate() {
            let value = if edge <= cc.until { cc.old } else { cc.value };
            if value == counter {
                event(COMPARE + 4 * n as u32);
            }
        }
    }

    /// The bits of EVTEN that there are.
    fn events(&self) -> u32 {
        let compares = (0..self.channels as u32).map(|n| event_bit(COMPARE + 4 * n));
        compares.fold(event_bit(TICK) | event_bit(OVRFLW), |bits, bit| bits | bit)
    }
}

impl Model for Rtc {
    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match task {
            START => self.started = true,
            STOP => self.started = false,
            _ => {}
        }
        let edge = lfclk(io).edge_after_falling(io.bus.cycle);
        // One that waited as the LFCLK stopped may wait for a later edge.
        let edge = self.waiting.back().map_or(edge, |&(last, _)| edge.max(last));
        self.waiting.push_back((edge, task));
        Ok(())
    }

    fn next(&self, io: &Io) -> Option<u64> {
        lfclk(io).cycle_of(self.edge_next(self.evten | io.enabled())?)
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        let Some(edge) = self.edge_next(self.evten | io.enabled()) else { return Ok(()) };
        while let Some(&(at, task)) = self.waiting.front()
            && at == edge
        {
            self.waiting.pop_front();
            self.task_do(task, edge);
        }
        let since = edge - self.base;
        if self.running && since > 0 && since.is_multiple_of(self.period) {
            self.increment(edge, io);
        }
        self.done = edge;
        Ok(())
    }

    /// An event that is enabled later is not generated for what is past.
    fn settle(&mut self, io: &Io) {
        self.done = self.done.max(lfclk(io).edge_at(io.bus.cycle));
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        let now = io.bus.cycle;
        if !lfclk(io).is_running(now) {
            let by = "a read of an RTC while the LFCLK does not run, erratum 20,";
            io.bus.report(Finding::erratum(io.bus.time(), by));
        }
        Ok(match offset {
            EVTEN | EVTENSET | EVTENCLR => self.evten,
            COUNTER => {
                io.bus.core_halt(COUNTER_READ);
                self.counter(lfclk(io).edge_at(now))
            }
            PRESCALER => self.prescaler,
            CC..CC_END => self.cc[(offset - CC) as usize / 4].value,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        match offset {
            EVTEN | EVTENSET if value & !self.events() != 0 => {
                return Err(Refused::Undefined("a write of 1 to a reserved bit of EVTEN"));
            }
            EVTEN => self.evten = value,
            EVTENSET => self.evten |= value,
            EVTENCLR => self.evten &= !value,
            COUNTER => return Err(Refused::Undefined("a write of COUNTER")),
            PRESCALER if value > 0xFFF => {
                return Err(Refused::Undefined("a write of 1 to a reserved bit of PRESCALER"));
            }
            // "Writing to the PRESCALER register when the RTC is started has no
            // effect."
            PRESCALER if self.started => {}
            PRESCALER => self.prescaler = value,
            CC..CC_END if value > MASK => {
                return Err(Refused::Undefined("a write of 1 to a reserved bit of CC"));
            }
            CC..CC_END => {
                let (clock, cycle) = (lfclk(io), io.bus.cycle);
                // Figure 144 has the write more than 62.5 ns, a period of the
                // 16 MHz clock, before the edge that follows it.
                let is_late = clock.edge_at(cycle + PERIOD) > clock.edge_at(cycle);
                let until = clock.edge_after_falling(cycle) - 1 + u64::from(is_late);
                let cc = &mut self.cc[(offset - CC) as usize / 4];
                let old = if self.done < cc.until { cc.old } else { cc.value };
                *cc = Compare { value, old, until };
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}
