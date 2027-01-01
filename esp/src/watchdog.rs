//! What the digital watchdogs have in common: the key of their registers, and
//! their four stages. TRM 1.4 section 12.2.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use crate::rtc_cntl::Cause;

/// The key that lets the registers of a watchdog be written. Other writes are
/// ignored while the register of the key has another value (section 12.2.2.3).
pub(crate) const KEY: u32 = 0x50D8_3AA1;

/// The length of a reset signal, by the fields SYS_RESET_LENGTH and
/// CPU_RESET_LENGTH (register 11.10).
pub(crate) fn reset_length(field: u32) -> Time {
    const NS: [u64; 8] = [100, 200, 300, 400, 500, 800, 1600, 3200];
    Time::from_ns(NS[field as usize & 7])
}

/// What the end of a stage does, by its field (section 12.2.2.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Action {
    Off,
    Interrupt,
    Cpu,
    Core,
    /// Of the RTC watchdog alone.
    System,
}

impl Action {
    /// That of the field of a stage, if it has one.
    pub fn of(field: u32) -> Option<Action> {
        let actions = [Action::Off, Action::Interrupt, Action::Cpu, Action::Core, Action::System];
        actions.get(field as usize).copied()
    }
}

/// The resets that a watchdog asks for.
pub(crate) struct Resets {
    pub cpu: Cause,
    pub core: Cause,
    /// PROCPU_RESET_EN.
    pub cpu_is_enabled: bool,
}

impl Resets {
    /// The cause of the reset by `action`, if it is one.
    // TODO: measure on hardware what the stage does with PROCPU_RESET_EN clear.
    pub fn cause(&self, action: Action, bus: &mut BusCx) -> Option<Cause> {
        match action {
            Action::Off | Action::Interrupt => None,
            Action::Cpu if !self.cpu_is_enabled => {
                let what = "a watchdog's reset of the CPU with WDT_PROCPU_RESET_EN clear";
                bus.fault(PeripheralFault::Unmodelled { what });
                None
            }
            Action::Cpu => Some(self.cpu),
            Action::Core => Some(self.core),
            Action::System => Some(Cause::RtcWatchdogSystem),
        }
    }
}

/// The count of a clock while a watchdog is on.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Gated {
    is_on: bool,
    /// The count at the edge `from` of the clock.
    base: u64,
    from: u64,
}

impl Gated {
    /// The count at the edge `edge` of the clock.
    pub fn count(&self, edge: u64) -> u64 {
        if self.is_on { self.base + (edge - self.from) } else { self.base }
    }

    /// The edge at which the count gets to `count`, if it goes on.
    pub fn edge_of(&self, count: u64) -> Option<u64> {
        self.is_on.then(|| self.from.saturating_add(count.saturating_sub(self.base)))
    }

    /// Count from `edge` on, or stop.
    pub fn set(&mut self, is_on: bool, edge: u64) {
        *self = Gated { is_on, base: self.count(edge), from: edge };
    }
}

/// The stage of a watchdog.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Stages {
    stage: usize,
    /// The count at which it began.
    since: u64,
}

impl Stages {
    /// Go back to stage 0, at `count`.
    pub fn feed(&mut self, count: u64) {
        *self = Stages { stage: 0, since: count };
    }

    /// The count at which the stage ends, with the timeouts `holds`.
    pub fn due(&self, holds: [u64; 4]) -> u64 {
        self.since.saturating_add(holds[self.stage].max(1))
    }

    /// Go to the next stage, if this one has ended by `count`. Returns the one
    /// that has.
    pub fn expire(&mut self, count: u64, holds: [u64; 4]) -> Option<usize> {
        let due = self.due(holds);
        (due <= count).then(|| {
            let stage = self.stage;
            *self = Stages { stage: (stage + 1) % 4, since: due };
            stage
        })
    }
}
