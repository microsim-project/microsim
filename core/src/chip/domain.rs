//! Clock domains: the clocks a chip's peripherals count, each the chip's
//! clock behind gates or an oscillator of its own.
//!
//! The chip's own clock is the domain [`DomainId::CHIP`]. It never stops:
//! it is what the core's cycles and the chip's time are counted in. A
//! gated domain has a parent and a gate, and runs while its gate is open
//! and its parent runs. A domain that runs has the chip's edges, so a
//! peripheral in it counts the same cycles as the chip, less those it was
//! stopped for. A stopped domain has no edges, so whatever counts it is
//! frozen: its count, its waits for cycles and its interrupt requests hold
//! until it runs again. Only a peripheral that does something with no clock is
//! polled meanwhile: see [`Peripheral::runs_between_edges`]. A reset needs no
//! clock either: every peripheral it resets is polled once at it, as at
//! power-on, and sees its domain's last edge.
//!
//! [`Peripheral::runs_between_edges`]: crate::peripheral::Peripheral::runs_between_edges
//!
//! A gate opens or closes from the chip's next edge: the edge at which it
//! is set is the last one that the domain has, or the last one it lacks.
//!
//! An oscillator domain has edges of its own, such as those of a crystal,
//! which need not fall on the chip's. It runs from the chip's start, or is
//! stopped until a peripheral starts it, as an RC oscillator that runs only
//! while something needs it. Each start has a phase of its own: its first
//! edge falls when the peripheral says, such as once the oscillator is
//! ready. Its edges' numbers carry on from where it stopped. One can also
//! follow the chip's clock from the chip's start, as a peripheral's clock
//! that is the core's until the firmware selects another.
//!
//! A peripheral can switch an oscillator domain while it runs, to another
//! frequency or to the chip's clock, as a clock generator selects a source.
//! While it follows the chip's clock, it has the chip's edges, as a gated
//! domain does. See [`OscillatorSource`].
//!
//! The registers of a peripheral in an oscillator are on the chip's bus, so
//! while the oscillator is stopped only its count and its waits for cycles
//! hold. An access or a net still has the chip poll it.
// TODO: measure on hardware how many cycles a peripheral clock takes to
// stop and start once its enable bit is written.

use super::BoardClock;
use crate::peripheral::Reset;
use crate::sim::{Clock, ClockChange, Time};

/// A clock domain of a chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DomainId(usize);

impl DomainId {
    /// The chip's own clock, which every other domain is gated from.
    pub const CHIP: DomainId = DomainId(0);

    /// Its place among the chip's domains, counted from the chip's own.
    pub fn index(self) -> usize {
        self.0
    }
}

/// The clock domains of a chip.
pub struct Domains {
    /// [`DomainId::CHIP`] first. A domain comes after its parent.
    domains: Vec<Domain>,
    /// Whether any of them is an oscillator.
    oscillators: bool,
}

struct Domain {
    parent: DomainId,
    /// Whether its own gate is open.
    open: bool,
    /// Whether its gate is open after a reset.
    initial: bool,
    /// Its edges: those of the chip's clock, from `since` on, while it runs.
    clock: Clock,
    /// The edge of the chip's clock of each of its own is that edge plus
    /// this, while it runs on the chip's edges.
    ///
    /// Modulo 2^64, as an oscillator may have counted more edges than the
    /// chip before it follows the chip's clock.
    lag: u64,
    /// The edge from which it last followed the chip's clock, or with edges
    /// of its own, from which it last started.
    since: u64,
    /// The chip's edge from which it last started.
    start: u64,
    /// The cause and its own cycle of the chip's last reset.
    last_reset: Option<(Reset, u64)>,
    /// Its own cycle from which the chip runs, unless it is held in reset.
    running_since: Option<u64>,
    /// For an oscillator, what it runs from at power-on.
    oscillator: Option<PowerOn>,
    /// Its edges are its own, not the chip's: those of an oscillator that
    /// does not follow the chip's clock.
    own_edges: bool,
}

/// A clock domain's edges, counted by the cycles of the chip's clock: what a
/// core counts that has a timer on a clock other than its own. See
/// [`Chip::core_count`](super::Chip::core_count).
#[derive(Clone, Debug)]
pub struct DomainCount {
    chip: Clock,
    domain: Clock,
}

impl DomainCount {
    /// The edges of `domain`, by the cycles of `chip`.
    pub fn new(chip: Clock, domain: Clock) -> DomainCount {
        DomainCount { chip, domain }
    }

    /// How many edges the domain has had by the chip's edge `cycle`, with one
    /// that falls on it.
    pub fn at(&self, cycle: u64) -> u64 {
        self.domain.edge_at_or_after(self.chip.time_of_edge(cycle) + Time::from_ps(1))
    }

    /// The chip's first edge by which the domain has had `count` edges. `None`
    /// if the domain has stopped before.
    pub fn cycle_of(&self, count: u64) -> Option<u64> {
        let Some(edge) = count.checked_sub(1) else { return Some(0) };
        if self.domain.stopped().is_some_and(|last| edge > last) {
            return None;
        }
        Some(self.chip.edge_at_or_after(self.domain.time_of_edge(edge)))
    }

    /// Whether the domain runs.
    pub fn runs(&self) -> bool {
        self.domain.stopped().is_none()
    }
}

/// What an oscillator domain runs from at power-on and after a reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PowerOn {
    /// A clock of this frequency of its own.
    Own(u64),
    /// The chip's clock.
    Chip,
}

/// What an oscillator domain runs from. See
/// [`BusCx::oscillator_switch`](crate::peripheral::BusCx::oscillator_switch).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OscillatorSource {
    /// The chip's clock, from its next edge on, whatever its frequency.
    Chip,
    /// A clock of `hz` of its own, with its next edge at `first`.
    Own { hz: u64, first: Time },
    /// A clock of `hz` of its own whose edges fall at `phase` and whole
    /// periods from it, from the first after the time being processed: one
    /// whose edges a peripheral works out from the same phase.
    ///
    /// With a `lead` after the time being processed and before the first of
    /// them, the first edge is at `lead`, and those after it are the clock's
    /// after it: the old clock's last edge, which a synchronised switch keeps
    /// before those of the new one.
    Phased { hz: u64, phase: Time, lead: Option<Time> },
}

/// What a peripheral asked of an oscillator. See [`BusCx::oscillator_start`].
///
/// A switch is a stop and then a start.
///
/// [`BusCx::oscillator_start`]: crate::peripheral::BusCx::oscillator_start
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Oscillate {
    /// Start it, unless it runs, with its first edge at `first`, at `hz`, or
    /// at the frequency it was added with.
    Start { first: Time, hz: Option<u64> },
    /// Start it, unless it runs, with its first edge at `first`, and then the
    /// edges of a clock of `hz` from `phase` after it. `first` is one of them
    /// unless it leads them, as [`OscillatorSource::Phased`] has it.
    Phased { first: Time, hz: u64, phase: Time },
    /// Start it, unless it runs, on the chip's edges after this time.
    Follow(Time),
    /// Stop it after its last edge at or before this time, unless it is
    /// stopped.
    Stop(Time),
}

impl Domains {
    /// The chip's clock, and no other domain.
    pub(super) fn new(clock: Clock) -> Domains {
        let chip = Domain {
            parent: DomainId::CHIP,
            open: true,
            initial: true,
            clock,
            lag: 0,
            since: 0,
            start: 0,
            last_reset: None,
            running_since: Some(0),
            oscillator: None,
            own_edges: false,
        };
        Domains { domains: vec![chip], oscillators: false }
    }

    /// Add a domain under `parent`, its gate open or closed at power-on and
    /// after a reset. Only before the chip's clock has counted a cycle.
    pub(super) fn add(&mut self, parent: DomainId, open: bool) -> DomainId {
        assert!(parent.0 < self.domains.len(), "the parent domain is the chip's");
        assert!(
            self.domains[parent.0].oscillator.is_none(),
            "an oscillator has no domains under it"
        );
        let id = DomainId(self.domains.len());
        let chip = &self.domains[0];
        let mut domain = Domain {
            parent,
            open,
            initial: open,
            clock: chip.clock.clone(),
            lag: 0,
            since: 0,
            start: 0,
            last_reset: None,
            running_since: Some(0),
            oscillator: None,
            own_edges: false,
        };
        if !(open && self.running(parent)) {
            domain.clock.stop(0);
        }
        self.domains.push(domain);
        id
    }

    /// Add an oscillator domain of `hz`, whose edge 0 falls on the chip's,
    /// running from then on, or stopped after it until it is started. Only
    /// before the chip's clock has counted a cycle.
    pub(super) fn oscillator_add(&mut self, hz: u64, running: bool) -> DomainId {
        let id = DomainId(self.domains.len());
        self.oscillators = true;
        let mut clock = Clock::starting(hz, self.domains[0].clock.time_of_edge(0));
        if !running {
            clock.stop(0);
        }
        self.domains.push(Domain {
            parent: DomainId::CHIP,
            open: running,
            initial: running,
            clock,
            lag: 0,
            since: 0,
            start: 0,
            last_reset: None,
            running_since: Some(0),
            oscillator: Some(PowerOn::Own(hz)),
            own_edges: true,
        });
        id
    }

    /// Add an oscillator domain that follows the chip's clock from its start,
    /// as at power-on and after a reset, until a peripheral switches it to
    /// another source. Only before the chip's clock has counted a cycle.
    pub(super) fn add_following(&mut self) -> DomainId {
        let id = DomainId(self.domains.len());
        self.oscillators = true;
        self.domains.push(Domain {
            parent: DomainId::CHIP,
            open: true,
            initial: true,
            clock: self.domains[0].clock.clone(),
            lag: 0,
            since: 0,
            start: 0,
            last_reset: None,
            running_since: Some(0),
            oscillator: Some(PowerOn::Chip),
            own_edges: false,
        });
        id
    }

    /// Have an oscillator that runs from the start run from `source`, its edge
    /// 0 staying where it is, or moving to the source's first edge from there
    /// if that has a phase. Only before anything has counted its edges.
    pub(super) fn oscillator_set(&mut self, id: DomainId, source: BoardClock) {
        let BoardClock { hz, phase } = source;
        let domain = &mut self.domains[id.0];
        assert!(
            matches!(domain.oscillator, Some(PowerOn::Own(_))),
            "only an oscillator has a frequency of its own"
        );
        assert_eq!(domain.clock.changes(), 0, "the oscillator has not been changed yet");
        domain.clock = Clock::starting(hz, domain.clock.time_of_edge(0));
        domain.clock.change(ClockChange { from_edge: 0, rate: hz.into(), phase, at: None });
        domain.oscillator = Some(PowerOn::Own(hz));
    }

    /// Have an oscillator that has run before run from `source` from `time` on,
    /// at which the chip's supply is back. It goes on counting.
    pub(super) fn oscillator_restart(&mut self, id: DomainId, source: BoardClock, time: Time) {
        let BoardClock { hz, phase } = source;
        let domain = &mut self.domains[id.0];
        domain.oscillator = Some(PowerOn::Own(hz));
        if let Some(last) = domain.clock.stopped() {
            let lead = Clock::starting(hz, phase.unwrap_or(time));
            domain.clock.follow(last + 1, &lead, lead.edge_at_or_after(time));
            domain.since = last + 1;
        } else {
            let from_edge = domain.clock.edge_at_or_after(time);
            let change = ClockChange { from_edge, rate: hz.into(), phase, at: None };
            domain.clock.change_at(time, change);
        }
        domain.own_edges = true;
    }

    /// Start the chip's clock, and every domain with it, at `time`.
    pub(super) fn start_at(&mut self, time: Time) {
        let chip = &mut self.domains[0].clock;
        assert_eq!(chip.changes(), 0, "the clock has not been changed yet");
        *chip = Clock::starting(chip.rate(), time);
        let chip = self.domains[0].clock.clone();
        for domain in &mut self.domains[1..] {
            let stopped = domain.clock.stopped().is_some();
            domain.clock = if domain.own_edges {
                Clock::starting(domain.clock.rate(), time)
            } else {
                chip.clone()
            };
            if stopped {
                domain.clock.stop(0);
            }
        }
    }

    /// The chip's own clock.
    pub fn chip(&self) -> &Clock {
        &self.domains[0].clock
    }

    /// The clock of a domain.
    pub fn clock(&self, id: DomainId) -> &Clock {
        &self.domains[id.0].clock
    }

    /// How many domains there are, the chip's own included.
    pub fn len(&self) -> usize {
        self.domains.len()
    }

    /// Whether the chip has no domains but its own clock.
    pub fn is_empty(&self) -> bool {
        self.domains.len() == 1
    }

    /// How often any domain's clock has changed or stopped.
    pub fn changes(&self) -> usize {
        self.domains.iter().map(|domain| domain.clock.changes()).sum()
    }

    /// Whether the domain has edges of its own, as an oscillator that does
    /// not follow the chip's clock.
    pub fn is_oscillator(&self, id: DomainId) -> bool {
        self.domains[id.0].own_edges
    }

    /// Whether any domain is an oscillator of its own.
    pub fn has_oscillators(&self) -> bool {
        self.oscillators
    }

    /// Whether the domain has edges now, or from the chip's next edge if it
    /// is to start then.
    pub fn running(&self, id: DomainId) -> bool {
        self.domains[id.0].clock.stopped().is_none()
    }

    /// Whether the domain has an edge at the chip's edge `cycle`, which is
    /// not before its latest start or stop: it started by then, and has not
    /// stopped before. A peripheral in an oscillator is polled whenever it
    /// is due, at the oscillator's last edge, so for one it always has.
    pub fn ticks(&self, id: DomainId, cycle: u64) -> bool {
        let domain = &self.domains[id.0];
        domain.own_edges
            || cycle >= domain.start
                && domain.clock.stopped().is_none_or(|last| cycle <= last + domain.lag)
    }

    /// The domain's last edge at or before the chip's edge `cycle`, which is
    /// not before its latest start or stop.
    pub fn cycle_at(&self, id: DomainId, cycle: u64) -> u64 {
        let domain = &self.domains[id.0];
        if domain.own_edges {
            return self.oscillator_cycle_at(id, cycle);
        }
        domain.clock.stopped().unwrap_or_else(|| cycle.wrapping_sub(domain.lag))
    }

    /// [`Domains::cycle_at`] for an oscillator, out of the way of the
    /// chip's domains.
    // Keeping this and the oscillator's paths of `BusCx` out of line cut what
    // oscillators cost the STM32C031's toggle benchmark, which has none, from
    // 1.5% more instructions to 0.9%.
    #[cold]
    fn oscillator_cycle_at(&self, id: DomainId, cycle: u64) -> u64 {
        self.cycle_at_time(id, self.chip().time_of_edge(cycle))
    }

    /// An oscillator's last edge at or before `time`: its edge 0 before
    /// that.
    pub fn cycle_at_time(&self, id: DomainId, time: Time) -> u64 {
        assert!(self.is_oscillator(id), "only an oscillator has edges off the chip's");
        let clock = &self.domains[id.0].clock;
        if let Some(last) = clock.stopped()
            && clock.time_of_edge(last) <= time
        {
            return last;
        }
        let edge = clock.edge_at_or_after(time);
        if edge == 0 || clock.time_of_edge(edge) == time { edge } else { edge - 1 }
    }

    /// The chip's edge of the domain's edge `cycle`, while it runs. For an
    /// oscillator, the chip's first edge at or after it.
    pub(crate) fn chip_cycle(&self, id: DomainId, cycle: u64) -> Option<u64> {
        let domain = &self.domains[id.0];
        if domain.own_edges {
            let time = self.time_of(id, cycle)?;
            return Some(self.chip().edge_at_or_after(time));
        }
        self.running(id).then(|| cycle.wrapping_add(domain.lag))
    }

    /// The time of an oscillator's edge `cycle`, while it runs.
    pub(crate) fn time_of(&self, id: DomainId, cycle: u64) -> Option<Time> {
        let clock = &self.domains[id.0].clock;
        clock.stopped().is_none().then(|| clock.time_of_edge(cycle))
    }

    /// Start or stop an oscillator as `oscillate` says. Returns whether it
    /// started or stopped: it started with its edge after its last, or
    /// stopped after its edge then.
    pub(super) fn oscillate(&mut self, id: DomainId, oscillate: Oscillate) -> bool {
        let added = self.domains[id.0].oscillator;
        let added = added.expect("only an oscillator starts and stops of its own");
        let stopped = self.domains[id.0].clock.stopped();
        match (oscillate, stopped) {
            (Oscillate::Start { first, hz }, Some(last)) => {
                let added = match added {
                    PowerOn::Own(hz) => Some(hz),
                    PowerOn::Chip => None,
                };
                let hz = hz.or(added);
                let hz = hz.expect("one that follows the chip at power-on starts from a source");
                let domain = &mut self.domains[id.0];
                let lead = Clock::starting(hz, first);
                domain.clock.follow(last + 1, &lead, 0);
                domain.since = last + 1;
            }
            (Oscillate::Phased { first, hz, phase }, Some(last)) => {
                let grid = Clock::starting(hz, phase);
                let edge = grid.edge_at_or_after(first);
                let clock = &mut self.domains[id.0].clock;
                if grid.time_of_edge(edge) == first {
                    clock.follow(last + 1, &grid, edge);
                } else {
                    // The lead, and then the clock's edges after it.
                    clock.follow(last + 1, &Clock::starting(hz, first), 0);
                    clock.follow(last + 2, &grid, grid.edge_at_or_after(first + Time::from_ps(1)));
                }
                self.domains[id.0].since = last + 1;
            }
            (Oscillate::Follow(at), Some(last)) => {
                let from = self.last_chip_edge(at) + 1;
                let (chip, domains) = self.domains.split_first_mut().expect("the chip's domain");
                let domain = &mut domains[id.0 - 1];
                domain.clock.follow(last + 1, &chip.clock, from);
                (domain.lag, domain.own_edges) = (from.wrapping_sub(last + 1), false);
                (domain.since, domain.start) = (last + 1, from);
            }
            (Oscillate::Stop(at), None) => {
                // Before the first edge of a start, that is the edge before.
                let last = if self.is_oscillator(id) {
                    self.cycle_at_time(id, at)
                } else {
                    self.cycle_at(id, self.last_chip_edge(at))
                };
                let domain = &mut self.domains[id.0];
                domain.clock.stop(last);
                domain.own_edges = true;
            }
            _ => return false,
        }
        true
    }

    /// The edge of a domain with which it last started, 0 if it never stopped:
    /// on the chip's edges, or for an oscillator with edges of its own, its
    /// first after a stop.
    pub(crate) fn started_with(&self, id: DomainId) -> u64 {
        let domain = &self.domains[id.0];
        if domain.own_edges {
            return domain.since;
        }
        domain.start.wrapping_sub(domain.lag)
    }

    /// The chip's edge from which a domain on its edges last started.
    pub(super) fn start(&self, id: DomainId) -> u64 {
        self.domains[id.0].start
    }

    /// The chip's last edge at or before `time`: its edge 0 before that.
    fn last_chip_edge(&self, time: Time) -> u64 {
        let edge = self.chip().edge_at_or_after(time);
        if edge == 0 || self.chip().time_of_edge(edge) == time { edge } else { edge - 1 }
    }

    /// What to do to the oscillators, in order, for a reset at the chip's
    /// edge `cycle` to have them run as at power-on.
    pub(super) fn oscillators_to_reset(&self, cycle: u64) -> Vec<(DomainId, Oscillate)> {
        let mut todo = Vec::new();
        for (index, domain) in self.domains.iter().enumerate() {
            let Some(power_on) = domain.oscillator else { continue };
            let (id, running) = (DomainId(index), domain.clock.stopped().is_none());
            let kept = running
                && match power_on {
                    PowerOn::Own(hz) => domain.own_edges && domain.clock.hz() == hz,
                    PowerOn::Chip => !domain.own_edges,
                };
            let now = self.chip().time_of_edge(cycle);
            if running && !(domain.initial && kept) {
                todo.push((id, Oscillate::Stop(now)));
            }
            if domain.initial && !kept {
                todo.push((
                    id,
                    match power_on {
                        PowerOn::Own(_) => {
                            let first = self.chip().time_of_edge(cycle + 1);
                            Oscillate::Start { first, hz: None }
                        }
                        PowerOn::Chip => Oscillate::Follow(now),
                    },
                ));
            }
        }
        todo
    }

    /// The chip's last reset, its cause and its cycle in the domain.
    pub fn last_reset(&self, id: DomainId) -> Option<(Reset, u64)> {
        self.domains[id.0].last_reset
    }

    /// The domain's cycle from which the chip runs, `None` while it is held
    /// in reset.
    pub fn running_since(&self, id: DomainId) -> Option<u64> {
        self.domains[id.0].running_since
    }

    /// Change the chip's clock at `now`, and every domain that runs with it.
    pub(super) fn chip_change(&mut self, now: Time, change: ClockChange) {
        let (chip, domains) = self.domains.split_first_mut().expect("the chip's domain");
        chip.clock.change_at(now, change);
        let follow = |domain: &&mut Domain| !domain.own_edges && domain.clock.stopped().is_none();
        for domain in domains.iter_mut().filter(follow) {
            // A domain that started again after the edge of the change
            // follows from its start.
            let from = change.from_edge.wrapping_sub(domain.lag).max(domain.since);
            domain.clock.follow(from, &chip.clock, from.wrapping_add(domain.lag));
            domain.since = from;
        }
    }

    /// Open or close the gate of a domain, from the chip's edge after
    /// `cycle`. Returns the domains that stopped or started, and which.
    pub(super) fn set(&mut self, id: DomainId, open: bool, cycle: u64) -> Vec<(DomainId, bool)> {
        assert_ne!(id, DomainId::CHIP, "the chip's own clock has no gate");
        assert!(self.domains[id.0].oscillator.is_none(), "an oscillator has no gate");
        self.domains[id.0].open = open;
        self.settle(cycle)
    }

    /// Open every gate that is open after a reset, and close the others,
    /// from the chip's edge after `cycle`. Returns the domains that stopped
    /// or started.
    pub(super) fn reset(&mut self, cycle: u64) -> Vec<(DomainId, bool)> {
        for domain in &mut self.domains {
            domain.open = domain.initial;
        }
        self.settle(cycle)
    }

    /// Note a reset of the chip after `cause` at its edge `cycle`, and
    /// whether it is held in reset, in every domain's cycles.
    pub(super) fn reset_note(&mut self, cause: Reset, cycle: u64, held: bool) {
        for index in 0..self.domains.len() {
            let own = self.cycle_at(DomainId(index), cycle);
            let domain = &mut self.domains[index];
            domain.last_reset = Some((cause, own));
            domain.running_since = (!held).then_some(own);
        }
    }

    /// Note that the chip runs from its edge `cycle`, in every domain's
    /// cycles.
    pub(super) fn note_running(&mut self, cycle: u64) {
        for index in 0..self.domains.len() {
            let own = self.cycle_at(DomainId(index), cycle);
            self.domains[index].running_since = Some(own);
        }
    }

    /// Start or stop the domains whose gates and parents say so, from the
    /// chip's edge after `cycle`.
    fn settle(&mut self, cycle: u64) -> Vec<(DomainId, bool)> {
        let mut changed = Vec::new();
        for index in 1..self.domains.len() {
            if self.domains[index].oscillator.is_some() {
                continue;
            }
            let parent = self.domains[index].parent;
            let run = self.domains[index].open && self.running(parent);
            let (chip, domains) = self.domains.split_first_mut().expect("the chip's domain");
            let domain = &mut domains[index - 1];
            match (domain.clock.stopped(), run) {
                (None, false) => {
                    domain.clock.stop(cycle - domain.lag);
                    changed.push((DomainId(index), false));
                }
                (Some(last), true) => {
                    // One that stopped after this edge has it still.
                    if last + domain.lag != cycle {
                        domain.start = cycle + 1;
                    }
                    domain.clock.follow(last + 1, &chip.clock, cycle + 1);
                    domain.lag = cycle - last;
                    domain.since = last + 1;
                    changed.push((DomainId(index), true));
                }
                _ => {}
            }
        }
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::peripheral::BusCx;
    use crate::sim::net::Nets;

    /// A chip at 1 MHz, with a domain under it and one under that.
    fn domains() -> (Domains, DomainId, DomainId) {
        let mut domains = Domains::new(Clock::new(1_000_000));
        let master = domains.add(DomainId::CHIP, true);
        let gated = domains.add(master, true);
        (domains, master, gated)
    }

    /// Change the chip's clock to `hz` from its edge `from_edge`.
    fn chip_set(domains: &mut Domains, from_edge: u64, hz: u64) {
        let change = ClockChange { from_edge, rate: hz.into(), phase: None, at: None };
        domains.chip_change(Time::ZERO, change);
    }

    /// An edge counts from the chip's edge that it falls on or before.
    #[test]
    fn a_domain_is_counted_by_the_chips_cycles() {
        let chip = Clock::new(10_000_000);
        let mut domain = Clock::starting(3_000_000, Time::from_us(1));
        let count = DomainCount::new(chip.clone(), domain.clone());
        assert_eq!([0, 9, 10, 13, 14, 20].map(|cycle| count.at(cycle)), [0, 0, 1, 1, 2, 4]);
        assert_eq!([0, 1, 2, 4].map(|edges| count.cycle_of(edges)), [0, 10, 14, 20].map(Some));
        assert!(count.runs());
        domain.stop(1);
        let count = DomainCount::new(chip, domain);
        assert_eq!((count.at(1000), count.runs()), (2, false));
        assert_eq!((count.cycle_of(2), count.cycle_of(3)), (Some(14), None));
    }

    #[test]
    fn a_domain_that_runs_counts_the_chips_cycles() {
        let (domains, master, gated) = domains();
        for id in [DomainId::CHIP, master, gated] {
            assert!(domains.running(id));
            assert_eq!(domains.cycle_at(id, 25), 25);
            assert_eq!(domains.clock(id).time_of_edge(25), Time::from_us(25));
        }
    }

    /// A gate set at an edge closes from the next: the domain has the edge
    /// it was closed at, and none after until it opens again. Then its
    /// cycles carry on from where they stopped, on the chip's edges.
    #[test]
    fn a_domain_whose_gate_closes_holds_its_count_until_it_opens() {
        let (mut domains, _, gated) = domains();
        assert_eq!(domains.set(gated, false, 10), [(gated, false)]);
        assert!(!domains.running(gated));
        assert!(
            domains.ticks(gated, 10) && !domains.ticks(gated, 11),
            "it has the edge it closed at"
        );
        assert_eq!(domains.cycle_at(gated, 10), 10);
        assert_eq!(domains.cycle_at(gated, 15), 10);
        assert_eq!(domains.chip_cycle(gated, 12), None);
        assert_eq!(domains.set(gated, true, 30), [(gated, true)]);
        assert!(
            !domains.ticks(gated, 30) && domains.ticks(gated, 31),
            "it starts at the next edge"
        );
        assert_eq!(domains.cycle_at(gated, 30), 10);
        assert_eq!(domains.cycle_at(gated, 31), 11);
        assert_eq!(domains.chip_cycle(gated, 12), Some(32));
        assert_eq!(domains.clock(gated).time_of_edge(11), Time::from_us(31));
        assert_eq!(domains.clock(gated).time_of_edge(10), Time::from_us(10));
    }

    /// A gate that closes at an edge and opens again at the same edge, as
    /// two writes from outside the core can have it, leaves the domain its
    /// edges.
    #[test]
    fn a_gate_that_closes_and_opens_again_at_one_edge_changes_nothing() {
        let (mut domains, _, gated) = domains();
        domains.set(gated, false, 10);
        assert_eq!(domains.set(gated, true, 10), [(gated, true)]);
        assert!(domains.ticks(gated, 10) && domains.ticks(gated, 11));
        assert_eq!(domains.cycle_at(gated, 11), 11);
        assert_eq!(domains.clock(gated).time_of_edge(11), Time::from_us(11));
    }

    /// A domain that started again later than the chip has the chip's edge
    /// it stops at, and keeps it if its gate opens again at that edge.
    #[test]
    fn a_domain_that_lags_the_chip_has_the_edge_it_stops_at() {
        let (mut domains, _, gated) = domains();
        domains.set(gated, false, 10);
        domains.set(gated, true, 19);
        domains.set(gated, false, 30);
        assert!(domains.ticks(gated, 30) && !domains.ticks(gated, 31));
        domains.set(gated, true, 30);
        assert!(domains.ticks(gated, 30) && domains.ticks(gated, 31));
        assert_eq!(domains.cycle_at(gated, 31), 22);
    }

    #[test]
    fn a_chip_with_domains_of_its_own_is_not_empty() {
        let mut domains = Domains::new(Clock::new(1_000_000));
        assert!(domains.is_empty() && domains.len() == 1);
        assert_eq!(DomainId::CHIP.index(), 0);
        let first = domains.add(DomainId::CHIP, true);
        let second = domains.add(first, true);
        assert!(!domains.is_empty() && domains.len() == 3);
        assert_eq!((first.index(), second.index()), (1, 2));
        assert!(!domains.has_oscillators());
        domains.oscillator_add(32_768, true);
        assert!(domains.has_oscillators());
    }

    #[test]
    fn a_domain_stops_with_its_parent_and_starts_with_it() {
        let (mut domains, master, gated) = domains();
        assert_eq!(domains.set(master, false, 10), [(master, false), (gated, false)]);
        assert_eq!(domains.set(gated, false, 12), []);
        assert_eq!(domains.set(master, true, 20), [(master, true)]);
        assert!(!domains.running(gated), "its own gate is closed");
        assert_eq!(domains.set(gated, true, 25), [(gated, true)]);
        assert_eq!(domains.cycle_at(master, 25), 15);
        assert_eq!(domains.cycle_at(gated, 26), 11);
    }

    /// A gate that closes at the edge it opened at leaves the domain as it
    /// was.
    #[test]
    fn a_gate_that_opens_and_closes_at_one_edge_changes_nothing() {
        let (mut domains, _, gated) = domains();
        domains.set(gated, false, 10);
        domains.set(gated, true, 20);
        domains.set(gated, false, 20);
        assert_eq!(domains.cycle_at(gated, 40), 10);
        domains.set(gated, true, 40);
        assert_eq!(domains.cycle_at(gated, 41), 11);
    }

    /// The chip's clock changing its frequency changes that of the domains
    /// that run, from the same edge, and a domain that is stopped takes it
    /// when it starts again.
    #[test]
    fn a_domain_keeps_to_the_edges_of_the_chip_when_its_frequency_changes() {
        let (mut domains, master, gated) = domains();
        domains.set(gated, false, 10);
        domains.set(gated, true, 19);
        domains.set(master, false, 30);
        chip_set(&mut domains, 40, 3_000_000);
        assert_eq!(domains.clock(gated).stopped(), Some(21));
        assert_eq!(domains.clock(gated).time_of_edge(21), Time::from_us(30));
        domains.set(master, true, 50);
        chip_set(&mut domains, 60, 7_000_000);
        let chip = domains.chip().clone();
        for edge in [51, 52, 59, 60, 61, 1000] {
            assert_eq!(domains.clock(master).time_of_edge(edge - 20), chip.time_of_edge(edge));
            assert_eq!(domains.clock(gated).time_of_edge(edge - 29), chip.time_of_edge(edge));
        }
    }

    /// A change of the chip's clock from an edge before a domain's start
    /// leaves the domain to start at the edge it was to.
    #[test]
    fn a_domain_that_starts_after_a_change_of_the_chip_follows_it_from_its_start() {
        let (mut domains, _, gated) = domains();
        domains.set(gated, false, 10);
        domains.set(gated, true, 20);
        chip_set(&mut domains, 20, 2_000_000);
        let chip = domains.chip().clone();
        assert_eq!(domains.clock(gated).time_of_edge(11), chip.time_of_edge(21));
        assert_eq!(domains.clock(gated).time_of_edge(20), chip.time_of_edge(30));
    }

    #[test]
    fn a_reset_sets_every_gate_as_at_power_on() {
        let mut domains = Domains::new(Clock::new(1_000_000));
        let on = domains.add(DomainId::CHIP, true);
        let off = domains.add(DomainId::CHIP, false);
        assert!(!domains.running(off));
        domains.set(on, false, 5);
        domains.set(off, true, 5);
        assert_eq!(domains.reset(8), [(on, true), (off, false)]);
        assert!(domains.running(on) && !domains.running(off));
    }

    /// Each domain notes a reset in its own cycles.
    #[test]
    fn a_reset_is_noted_in_the_cycles_of_each_domain() {
        let (mut domains, _, gated) = domains();
        domains.set(gated, false, 10);
        domains.set(gated, true, 19);
        domains.reset_note(Reset::External, 30, true);
        assert_eq!(domains.last_reset(DomainId::CHIP), Some((Reset::External, 30)));
        assert_eq!(domains.last_reset(gated), Some((Reset::External, 21)));
        assert_eq!(domains.running_since(gated), None);
        domains.note_running(40);
        assert_eq!(domains.running_since(gated), Some(31));
    }

    #[test]
    fn a_chip_added_later_starts_its_domains_with_its_clock() {
        let mut domains = Domains::new(Clock::new(1_000_000));
        let on = domains.add(DomainId::CHIP, true);
        let off = domains.add(DomainId::CHIP, false);
        domains.start_at(Time::from_us(3));
        assert_eq!(domains.clock(on).time_of_edge(2), Time::from_us(5));
        assert_eq!(domains.clock(off).time_of_edge(0), Time::from_us(3));
        assert!(!domains.running(off));
    }

    /// A chip at 1 MHz with a crystal of 1.8432 MHz.
    fn crystal() -> (Domains, DomainId) {
        let mut domains = Domains::new(Clock::new(1_000_000));
        let crystal = domains.oscillator_add(1_843_200, true);
        (domains, crystal)
    }

    #[test]
    fn an_oscillator_counts_edges_of_its_own() {
        let (domains, crystal) = crystal();
        assert!(domains.is_oscillator(crystal) && !domains.is_oscillator(DomainId::CHIP));
        let clock = Clock::new(1_843_200);
        assert_eq!(domains.clock(crystal).time_of_edge(1_000), clock.time_of_edge(1_000));
        assert!(domains.running(crystal) && domains.ticks(crystal, 7));
    }

    /// At an edge of the chip, an oscillator is at its last edge at or
    /// before it, and an edge of the oscillator is seen at the chip's
    /// first edge at or after it.
    #[test]
    fn an_oscillator_meets_the_chip_at_the_edges_around_its_own() {
        let (domains, crystal) = crystal();
        // The crystal's edge 18 is at 9.766 µs, 19 at 10.308 µs.
        assert_eq!(domains.cycle_at(crystal, 10), 18);
        assert_eq!(domains.chip_cycle(crystal, 19), Some(11));
        assert_eq!(domains.cycle_at_time(crystal, Time::from_us(10)), 18);
        let edge = domains.clock(crystal).time_of_edge(19);
        assert_eq!(domains.cycle_at_time(crystal, edge), 19);
        assert_eq!(domains.cycle_at(crystal, 0), 0);
    }

    #[test]
    fn an_oscillator_keeps_its_frequency_when_the_chips_changes() {
        let (mut domains, crystal) = crystal();
        chip_set(&mut domains, 40, 3_000_000);
        let clock = Clock::new(1_843_200);
        assert_eq!(domains.clock(crystal).time_of_edge(500), clock.time_of_edge(500));
        assert_eq!(domains.reset(50), []);
        assert!(domains.running(crystal));
    }

    #[test]
    fn an_oscillator_starts_with_a_chip_added_later() {
        let (mut domains, crystal) = crystal();
        domains.start_at(Time::from_us(3));
        let clock = Clock::starting(1_843_200, Time::from_us(3));
        assert_eq!(domains.clock(crystal).time_of_edge(7), clock.time_of_edge(7));
    }

    /// A start at `first`, at the frequency the oscillator was added with.
    fn start(first: Time) -> Oscillate {
        Oscillate::Start { first, hz: None }
    }

    /// A chip at 1 MHz with an oscillator of 400 kHz, an edge every 2.5 µs,
    /// stopped at power-on.
    fn stopped() -> (Domains, DomainId) {
        let mut domains = Domains::new(Clock::new(1_000_000));
        let lsi = domains.oscillator_add(400_000, false);
        (domains, lsi)
    }

    #[test]
    fn an_oscillator_stopped_at_power_on_has_only_its_edge_0() {
        let (domains, lsi) = stopped();
        assert!(!domains.running(lsi));
        assert_eq!(domains.cycle_at_time(lsi, Time::from_us(30)), 0);
        assert_eq!(domains.time_of(lsi, 1), None);
        assert_eq!(domains.chip_cycle(lsi, 1), None);
    }

    /// A start has the edge after the last at the time it gives, and the
    /// others a period apart from it. Until that edge, the oscillator stays
    /// at the one it stopped at.
    #[test]
    fn an_oscillator_starts_with_its_next_edge_where_it_is_told() {
        let (mut domains, lsi) = stopped();
        assert!(domains.oscillate(lsi, start(Time::from_ns(10_300))));
        assert!(!domains.oscillate(lsi, start(Time::from_us(20))), "it runs");
        assert!(domains.running(lsi));
        assert_eq!(domains.cycle_at_time(lsi, Time::from_us(10)), 0);
        assert_eq!(domains.time_of(lsi, 1), Some(Time::from_ns(10_300)));
        assert_eq!(domains.time_of(lsi, 3), Some(Time::from_ns(15_300)));
        assert_eq!(domains.cycle_at_time(lsi, Time::from_us(16)), 3);
        assert_eq!(domains.chip_cycle(lsi, 3), Some(16));
    }

    /// A stop keeps the last edge at or before its time, and a later start
    /// carries on from the edge after it, with a phase of its own.
    #[test]
    fn an_oscillator_stops_after_its_last_edge_and_carries_on_from_it() {
        let (mut domains, lsi) = stopped();
        domains.oscillate(lsi, start(Time::from_us(10)));
        assert!(domains.oscillate(lsi, Oscillate::Stop(Time::from_us(16))));
        assert!(!domains.oscillate(lsi, Oscillate::Stop(Time::from_us(17))), "it is stopped");
        assert_eq!(domains.clock(lsi).stopped(), Some(3));
        assert_eq!(domains.cycle_at_time(lsi, Time::from_us(40)), 3);
        assert_eq!(domains.cycle_at(lsi, 40), 3);
        domains.oscillate(lsi, start(Time::from_ns(50_100)));
        assert_eq!(domains.time_of(lsi, 4), Some(Time::from_ns(50_100)));
        assert_eq!(domains.time_of(lsi, 2), Some(Time::from_us(12) + Time::from_ns(500)));
    }

    /// A stop at the chip's edge 5 leaves the oscillator its edge 2, at 5 µs. A
    /// peripheral in it that is polled at 4.2 µs is still at edge 1.
    #[test]
    fn a_peripheral_polled_before_the_time_of_a_stop_has_not_seen_the_last_edge() {
        let mut domains = Domains::new(Clock::new(1_000_000));
        let crystal = domains.oscillator_add(400_000, true);
        domains.oscillate(crystal, Oscillate::Stop(Time::from_us(5)));
        let nets = Nets::default();
        for (cycle, moment, expected) in
            [(5, Some(Time::from_ns(4_200)), 1), (5, None, 2), (9, None, 2)]
        {
            let (mut shared, mut effects) = ((), Vec::new());
            let mut cx = BusCx::new(cycle, &nets, domains.chip(), &mut effects);
            cx.chip_set(&domains, &mut shared, None, None, 0, false);
            if let Some(at) = moment {
                cx.moment_set(at);
            }
            cx.enter(crystal);
            assert_eq!(cx.cycle, expected, "at the chip's edge {cycle}, or at {moment:?}");
        }
    }

    /// A stop before the first edge of a start takes the start back.
    #[test]
    fn an_oscillator_stopped_before_its_first_edge_never_had_it() {
        let (mut domains, lsi) = stopped();
        domains.oscillate(lsi, start(Time::from_us(10)));
        domains.oscillate(lsi, Oscillate::Stop(Time::from_us(8)));
        assert_eq!(domains.clock(lsi).stopped(), Some(0));
        domains.oscillate(lsi, start(Time::from_us(30)));
        assert_eq!(domains.time_of(lsi, 1), Some(Time::from_us(30)));
    }

    /// A reset stops an oscillator that is stopped at power-on, and starts
    /// one that runs then from the chip's next edge.
    #[test]
    fn a_reset_runs_each_oscillator_as_at_power_on() {
        let (mut domains, lsi) = stopped();
        let crystal = domains.oscillator_add(1_843_200, true);
        assert_eq!(domains.oscillators_to_reset(5), []);
        domains.oscillate(lsi, start(Time::from_us(10)));
        domains.oscillate(crystal, Oscillate::Stop(Time::from_us(20)));
        assert_eq!(
            domains.oscillators_to_reset(30),
            [(lsi, Oscillate::Stop(Time::from_us(30))), (crystal, start(Time::from_us(31)))]
        );
    }

    /// An oscillator started at another frequency has it until it is
    /// started without one, which gives it that it was added with.
    #[test]
    fn an_oscillator_starts_at_the_frequency_it_is_told() {
        let (mut domains, lsi) = stopped();
        let first = Time::from_us(10);
        domains.oscillate(lsi, Oscillate::Start { first, hz: Some(2_000_000) });
        assert_eq!(domains.time_of(lsi, 3), Some(Time::from_us(11)));
        domains.oscillate(lsi, Oscillate::Stop(Time::from_us(20)));
        assert_eq!(domains.clock(lsi).stopped(), Some(21));
        domains.oscillate(lsi, start(Time::from_us(30)));
        assert_eq!(domains.time_of(lsi, 24), Some(Time::from_us(35)));
    }

    /// An oscillator that follows the chip's clock has its edges from the
    /// first after the time given, also when it had counted more edges than
    /// the chip, and through a change of the chip's frequency.
    #[test]
    fn an_oscillator_follows_the_chips_clock() {
        let (mut domains, lsi) = stopped();
        let first = Time::from_us(1);
        domains.oscillate(lsi, Oscillate::Start { first, hz: Some(4_000_000) });
        domains.oscillate(lsi, Oscillate::Stop(Time::from_us(10)));
        assert!(domains.oscillate(lsi, Oscillate::Follow(Time::from_us(10))));
        assert!(!domains.is_oscillator(lsi), "its edges are the chip's");
        assert_eq!((domains.ticks(lsi, 10), domains.ticks(lsi, 11)), (false, true));
        assert_eq!((domains.cycle_at(lsi, 10), domains.cycle_at(lsi, 11)), (37, 38));
        assert_eq!(domains.chip_cycle(lsi, 40), Some(13));
        assert_eq!(domains.clock(lsi).time_of_edge(38), Time::from_us(11));
        chip_set(&mut domains, 20, 500_000);
        assert_eq!(domains.clock(lsi).time_of_edge(47), Time::from_us(20));
        assert_eq!(domains.clock(lsi).time_of_edge(48), Time::from_us(22));
        assert_eq!(domains.reset(20), [], "it has no gate");
    }

    /// A change of the chip's clock at the edge an oscillator follows it from
    /// leaves the oscillator's own last edge where it was.
    #[test]
    fn an_oscillator_that_follows_the_chip_from_a_change_keeps_its_last_own_edge() {
        let (mut domains, lsi) = stopped();
        domains.oscillate(lsi, Oscillate::Start { first: Time::from_us(1), hz: Some(4_000_000) });
        domains.oscillate(lsi, Oscillate::Stop(Time::from_us(10)));
        let last = domains.clock(lsi).time_of_edge(37);
        domains.oscillate(lsi, Oscillate::Follow(Time::from_us(10)));
        chip_set(&mut domains, 10, 500_000);
        assert_eq!(domains.clock(lsi).time_of_edge(37), last);
        assert_eq!(domains.clock(lsi).time_of_edge(38), domains.chip().time_of_edge(11));
    }

    /// One that follows the chip's clock stops at an edge of it, and has
    /// edges of its own again once it is started so.
    #[test]
    fn an_oscillator_that_followed_the_chips_clock_leaves_it() {
        let (mut domains, lsi) = stopped();
        domains.oscillate(lsi, Oscillate::Follow(Time::from_us(10)));
        assert!(!domains.oscillate(lsi, Oscillate::Follow(Time::from_us(12))), "it runs");
        domains.oscillate(lsi, Oscillate::Stop(Time::from_ns(14_500)));
        assert!(domains.is_oscillator(lsi) && !domains.running(lsi));
        assert_eq!(domains.cycle_at(lsi, 30), 4);
        domains.oscillate(lsi, start(Time::from_ns(30_100)));
        assert_eq!(domains.time_of(lsi, 6), Some(Time::from_ns(32_600)));
    }

    /// A reset puts an oscillator that runs at power-on back to the
    /// frequency it was added with, from the chip's next edge.
    #[test]
    fn a_reset_gives_an_oscillator_its_frequency_back() {
        let (at, next) = (Time::from_us(10), Time::from_us(31));
        for source in [Oscillate::Follow(at), Oscillate::Start { first: at, hz: Some(500_000) }] {
            let (mut domains, crystal) = crystal();
            domains.oscillate(crystal, Oscillate::Stop(Time::from_us(9)));
            domains.oscillate(crystal, source);
            assert_eq!(
                domains.oscillators_to_reset(30),
                [(crystal, Oscillate::Stop(Time::from_us(30))), (crystal, start(next))]
            );
        }
    }

    /// A chip at 1 MHz with an oscillator that follows its clock from its
    /// start.
    fn following() -> (Domains, DomainId) {
        let mut domains = Domains::new(Clock::new(1_000_000));
        let clock = domains.add_following();
        (domains, clock)
    }

    /// One that follows the chip's clock from its start has the chip's
    /// edges, also through a change of the chip's frequency.
    #[test]
    fn an_oscillator_can_follow_the_chips_clock_from_its_start() {
        let (mut domains, clock) = following();
        domains.start_at(Time::from_us(3));
        assert!(domains.running(clock) && !domains.is_oscillator(clock));
        assert!(domains.has_oscillators());
        assert_eq!((domains.ticks(clock, 0), domains.cycle_at(clock, 7)), (true, 7));
        assert_eq!(domains.clock(clock).time_of_edge(7), Time::from_us(10));
        chip_set(&mut domains, 20, 500_000);
        assert_eq!(domains.clock(clock).time_of_edge(21), Time::from_us(25));
    }

    /// Switched to a clock of its own, it has that clock's edges.
    #[test]
    fn an_oscillator_that_follows_the_chip_at_its_start_switches_to_its_own() {
        let (mut domains, clock) = following();
        domains.oscillate(clock, Oscillate::Stop(Time::from_us(10)));
        assert_eq!(domains.clock(clock).stopped(), Some(10));
        let first = Time::from_ns(10_500);
        domains.oscillate(clock, Oscillate::Start { first, hz: Some(2_000_000) });
        assert!(domains.is_oscillator(clock));
        assert_eq!(domains.time_of(clock, 13), Some(Time::from_ns(11_500)));
    }

    /// A reset leaves one that still follows the chip's clock, and has one
    /// that left it follow it again from the chip's next edge.
    #[test]
    fn a_reset_has_an_oscillator_follow_the_chip_as_at_power_on() {
        let (mut domains, clock) = following();
        assert_eq!(domains.oscillators_to_reset(5), []);
        domains.oscillate(clock, Oscillate::Stop(Time::from_us(10)));
        domains.oscillate(clock, start_at(Time::from_ns(10_500), 2_000_000));
        let now = Time::from_us(30);
        assert_eq!(
            domains.oscillators_to_reset(30),
            [(clock, Oscillate::Stop(now)), (clock, Oscillate::Follow(now))]
        );
        domains.oscillate(clock, Oscillate::Stop(now));
        domains.oscillate(clock, Oscillate::Follow(now));
        // Its edge 50 was the last of its own, at 30 µs.
        assert!(!domains.is_oscillator(clock));
        assert_eq!(domains.chip_cycle(clock, 51), Some(31));
    }

    /// Started with a phase, an oscillator has the edges of a clock from
    /// it, numbered on from its last.
    #[test]
    fn an_oscillator_started_with_a_phase_has_the_edges_from_it() {
        let (mut domains, lsi) = stopped();
        // 3 MHz from 0.1 µs, from its edge at 10.1 µs.
        let (first, phase) = (Time::from_ns(10_100), Time::from_ns(100));
        assert!(domains.oscillate(lsi, Oscillate::Phased { first, hz: 3_000_000, phase }));
        let lead = Clock::starting(3_000_000, phase);
        assert_eq!(domains.time_of(lsi, 1), Some(first));
        assert_eq!(domains.time_of(lsi, 8), Some(lead.time_of_edge(37)));
    }

    /// An oscillator with edges of its own last started with the edge after the
    /// last it had before it stopped.
    #[test]
    fn an_oscillator_of_its_own_starts_with_the_edge_after_its_last() {
        let (mut domains, lsi) = stopped();
        domains.oscillate(lsi, Oscillate::Start { first: Time::from_us(10), hz: None });
        assert_eq!(domains.started_with(lsi), 1);
        // 400 kHz from 10 µs: its edge 5 at 20 µs.
        domains.oscillate(lsi, Oscillate::Stop(Time::from_us(20)));
        let (first, phase) = (Time::from_us(30), Time::from_us(30));
        domains.oscillate(lsi, Oscillate::Phased { first, hz: 400_000, phase });
        assert_eq!(domains.started_with(lsi), 6);
    }

    /// A clock of 2 MHz from 0.1 µs, from the edge at 10.1 µs.
    const RESTART: (BoardClock, Time) =
        (BoardClock { hz: 2_000_000, phase: Some(Time::from_ns(100)) }, Time::from_us(10));

    #[test]
    fn an_oscillator_that_restarts_from_another_clock_goes_on_counting() {
        let mut domains = Domains::new(Clock::new(1_000_000));
        let clock = domains.oscillator_add(4_000_000, true);
        domains.oscillator_restart(clock, RESTART.0, RESTART.1);
        assert_eq!(domains.time_of(clock, 39), Some(Time::from_ns(9_750)));
        assert_eq!(domains.time_of(clock, 40), Some(Time::from_ns(10_100)));
        assert_eq!(domains.time_of(clock, 41), Some(Time::from_ns(10_600)));
        assert_eq!(domains.oscillators_to_reset(10), [], "the reset leaves it as it is");
    }

    #[test]
    fn an_oscillator_that_was_stopped_restarts_with_the_edge_after_its_last() {
        let mut domains = Domains::new(Clock::new(1_000_000));
        let clock = domains.oscillator_add(4_000_000, true);
        domains.oscillate(clock, Oscillate::Stop(Time::from_us(5)));
        domains.oscillator_restart(clock, RESTART.0, RESTART.1);
        assert_eq!(domains.time_of(clock, 20), Some(Time::from_us(5)));
        assert_eq!(domains.time_of(clock, 21), Some(Time::from_ns(10_100)));
        assert_eq!(domains.oscillators_to_reset(10), [], "the reset leaves it as it is");
    }

    /// Stopped, it starts again only from a source of its own: it has no
    /// frequency of its own to start at.
    #[test]
    #[should_panic(expected = "one that follows the chip at power-on starts from a source")]
    fn an_oscillator_that_follows_the_chip_at_its_start_has_no_frequency_of_its_own() {
        let (mut domains, clock) = following();
        domains.oscillate(clock, Oscillate::Stop(Time::from_us(10)));
        domains.oscillate(clock, start(Time::from_us(11)));
    }

    /// A start at `first`, at `hz`.
    fn start_at(first: Time, hz: u64) -> Oscillate {
        Oscillate::Start { first, hz: Some(hz) }
    }

    #[test]
    #[should_panic(expected = "an oscillator has no gate")]
    fn an_oscillator_has_no_gate() {
        let (mut domains, crystal) = crystal();
        domains.set(crystal, false, 3);
    }

    #[test]
    #[should_panic(expected = "the chip's own clock has no gate")]
    fn the_chips_own_clock_has_no_gate() {
        let (mut domains, ..) = domains();
        domains.set(DomainId::CHIP, false, 3);
    }
}
