//! The performance counter, which counts one kind of event at a time, or any
//! of several.
//!
//! ESP32-C3 TRM 1.4, registers 1.12 to 1.14.

// The events of mpcer. Register 1.12.
pub const CYCLE: u32 = 1 << 0;
pub const INST: u32 = 1 << 1;
const LD_HAZARD: u32 = 1 << 2;
const JMP_HAZARD: u32 = 1 << 3;
const IDLE: u32 = 1 << 4;
pub const LOAD: u32 = 1 << 5;
pub const STORE: u32 = 1 << 6;
pub const JMP_UNCOND: u32 = 1 << 7;
pub const BRANCH: u32 = 1 << 8;
pub const BRANCH_TAKEN: u32 = 1 << 9;
pub const INST_COMP: u32 = 1 << 10;
const EVENTS: u32 = (1 << 11) - 1;

/// The events that take a model of the pipeline to count.
const OF_THE_PIPELINE: u32 = LD_HAZARD | JMP_HAZARD | IDLE;

// The fields of mpcmr. Register 1.13.
const COUNT_EN: u32 = 1 << 0;
const COUNT_SAT: u32 = 1 << 1;

/// The counter and the registers that set it up.
#[derive(Clone, Debug)]
pub struct Counter {
    events: u32,
    mode: u32,
    /// What it had counted at the cycle `since`. From there on, its cycles are
    /// not in it yet if it counts them.
    count: u64,
    since: u64,
}

impl Counter {
    /// The counter after a reset at cycle `now`: enabled, with no event to
    /// count.
    pub fn new(now: u64) -> Counter {
        Counter { events: 0, mode: COUNT_EN | COUNT_SAT, count: 0, since: now }
    }

    fn counts_cycles(&self) -> bool {
        self.mode & COUNT_EN != 0 && self.events & CYCLE != 0
    }

    /// The count at cycle `now`. Past its maximum it starts over, or stays
    /// there if it saturates.
    fn count_at(&self, now: u64) -> u32 {
        let cycles = if self.counts_cycles() { now - self.since } else { 0 };
        let count = self.count + cycles;
        if self.mode & COUNT_SAT != 0 {
            u32::try_from(count).unwrap_or(u32::MAX)
        } else {
            count as u32
        }
    }

    /// Put the count up to `now` into `count`.
    fn settle(&mut self, now: u64) {
        self.count = self.count_at(now).into();
        self.since = now;
    }

    pub fn events(&self) -> u32 {
        self.events
    }

    /// Choose the events, or say which of them is not modelled.
    pub fn events_set(&mut self, events: u32, now: u64) -> Result<(), &'static str> {
        if events & OF_THE_PIPELINE != 0 {
            return Err("counting hazards or idle cycles with mpcer");
        }
        self.settle(now);
        self.events = events & EVENTS;
        Ok(())
    }

    pub fn mode(&self) -> u32 {
        self.mode
    }

    pub fn mode_set(&mut self, mode: u32, now: u64) {
        self.settle(now);
        self.mode = mode & (COUNT_EN | COUNT_SAT);
    }

    pub fn read(&self, now: u64) -> u32 {
        self.count_at(now)
    }

    pub fn write(&mut self, count: u32, now: u64) {
        self.count = count.into();
        self.since = now;
    }

    /// Count `n` instructions, in each of which `events` occurred. "If more
    /// than one event is selected and occurs simultaneously, then counter
    /// increments by one only", so with the cycles selected there is nothing to
    /// add to them.
    pub fn instructions(&mut self, events: u32, n: u64) {
        if self.mode & COUNT_EN != 0 && self.events & CYCLE == 0 && self.events & events != 0 {
            self.count += n;
        }
    }

    /// Leave out the cycles from `start` to `end`, in which the core slept:
    /// "Cycle count does not increment during WFI mode".
    pub fn cycles_skip(&mut self, start: u64, end: u64) {
        self.since += end - start;
    }
}
