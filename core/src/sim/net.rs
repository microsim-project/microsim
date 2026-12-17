//! Nets: the wires of a board.
//!
//! Anything that can put a level on a wire holds a driver on that wire's
//! net. The net resolves its drivers into one level and remembers every
//! change with its timestamp, which is what waveform output is made from.
//!
//! Version 1 is digital: a level and a drive strength, no voltages.
//!
//! Two levels stand for what is not a plain 0 or 1, and they are not the
//! same. A floating net is one that nothing drives: on hardware it picks up
//! noise, and that is usually a mistake on the board. An unknown net is
//! driven, but to a level the simulation does not know, such as the output
//! of a register that has not been loaded since power-up. HDLs call these Z
//! and X.

use std::collections::VecDeque;

use super::Time;
use crate::finding::ComponentId;

/// A push-pull driver that forced its net while another driver forced it
/// too: see [`Nets::push_pull`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Contention {
    pub net: NetId,
    /// When the batch of drives that left it so was applied.
    pub time: Time,
    /// What names the push-pull driver, such as the pin "CP".
    pub by: &'static str,
    /// The component the push-pull driver belongs to.
    pub component: ComponentId,
}

/// What one driver contributes to a net.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Drive {
    /// Not driving: an input, or a disabled output.
    #[default]
    HighZ,
    /// Weakly pulled low.
    PullDown,
    /// Weakly pulled high.
    PullUp,
    /// Strongly driven low.
    Low,
    /// Strongly driven high.
    High,
    /// Strongly driven to a level nobody knows: 0 or 1, but which is not
    /// known.
    Unknown,
}

/// The resolved state of a net.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Low,
    High,
    /// Nothing drives the net, or opposing pulls cancel out.
    Floating,
    /// Something drives the net, but nobody knows to which level: a driver
    /// drives [`Drive::Unknown`]. That is no short, even with another driver
    /// driving 0 or 1, because nobody knows whether they oppose.
    Unknown,
    /// Two drivers force opposite levels: a short circuit. A simulation
    /// stops with [`Fault::ShortCircuit`](crate::Fault::ShortCircuit) when a round leaves a
    /// net like this.
    Conflict,
}

impl Level {
    /// The level as a bit, if it is a plain 0 or 1.
    pub fn bit(self) -> Option<bool> {
        match self {
            Level::Low => Some(false),
            Level::High => Some(true),
            Level::Floating | Level::Unknown | Level::Conflict => None,
        }
    }

    /// VCD value character.
    pub fn vcd(self) -> char {
        match self {
            Level::Low => '0',
            Level::High => '1',
            Level::Floating => 'z',
            Level::Unknown | Level::Conflict => 'x',
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct NetId(u32);

impl NetId {
    /// Nets are numbered from zero in the order they were added.
    pub fn index(self) -> usize {
        self.0 as usize
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DriverId(u32);

struct Net {
    name: String,
    drives: Vec<Drive>,
    /// For each driver, the component it belongs to.
    components: Vec<ComponentId>,
    /// For each driver, what names it if it is a push-pull output: one that
    /// must be the only driver forcing the net while it forces it.
    push_pull: Vec<Option<&'static str>>,
    /// Whether any driver is push-pull: most nets have none to look for.
    has_push_pull: bool,
    /// Whether a push-pull driver forces the net while another driver forces
    /// it too, as of the last batch.
    contended: bool,
    /// How many drivers drive each [`Drive`], by its index: a net may have
    /// thousands of drivers, and is resolved on every change of one.
    counts: Counts,
    /// Driven in the batch being applied: it is in [`Nets::touched`].
    touched: bool,
    /// Someone wants to be told when this net changes.
    watched: bool,
    /// Every level the net has had, with the time it started. Never empty.
    history: Vec<(Time, Level)>,
    /// How often the level has changed from one batch of drives to the
    /// next. A batch is what one round of the simulation asks for: changes
    /// that cancel out within it, such as one driver letting go while
    /// another takes over, are not counted. Changes that cancel out over
    /// several rounds of one instant are, although they leave no trace in
    /// the history.
    changes: u64,
}

impl Net {
    /// The push-pull driver that forces the net while another driver forces
    /// it too, if one does.
    fn contender(&self) -> Option<(&'static str, ComponentId)> {
        let forcing: u32 = [Drive::Low, Drive::High, Drive::Unknown]
            .into_iter()
            .map(|drive| self.counts.0[drive as usize])
            .sum();
        if forcing < 2 || !self.has_push_pull {
            return None;
        }
        let forces = |drive: &Drive| matches!(drive, Drive::Low | Drive::High | Drive::Unknown);
        let mut drivers = self.drives.iter().zip(&self.push_pull).zip(&self.components);
        drivers.find_map(|((drive, by), &component)| {
            by.filter(|_| forces(drive)).map(|by| (by, component))
        })
    }
}

/// How many drivers drive each [`Drive`], by its index.
#[derive(Clone, Copy, Default)]
struct Counts([u32; 6]);

impl Counts {
    fn add(&mut self, drive: Drive) {
        self.0[drive as usize] += 1;
    }

    fn remove(&mut self, drive: Drive) {
        self.0[drive as usize] -= 1;
    }

    fn has(&self, drive: Drive) -> bool {
        self.0[drive as usize] > 0
    }
}

fn resolve(counts: &Counts) -> Level {
    let has = |wanted| counts.has(wanted);
    match (has(Drive::Low), has(Drive::High)) {
        (true, true) => Level::Conflict,
        _ if has(Drive::Unknown) => Level::Unknown,
        (true, false) => Level::Low,
        (false, true) => Level::High,
        (false, false) => match (has(Drive::PullDown), has(Drive::PullUp)) {
            (true, false) => Level::Low,
            (false, true) => Level::High,
            _ => Level::Floating,
        },
    }
}

/// All nets of one simulation.
#[derive(Default)]
pub struct Nets {
    nets: Vec<Net>,
    /// For each driver: its net, its index among that net's drivers, and
    /// the component it belongs to.
    drivers: Vec<(NetId, usize, ComponentId)>,
    /// Watched nets that changed and have not been collected yet.
    changed: VecDeque<NetId>,
    /// Nets driven since the last commit, with their level before and the
    /// time of the batch.
    touched: Vec<(NetId, Level, Time)>,
    /// Nets that a batch left shorted, and when, not collected yet.
    shorts: Vec<(NetId, Time)>,
    /// Nets that a batch left contended, when, and the push-pull driver
    /// that found it so, not collected yet.
    contentions: Vec<Contention>,
}

impl Nets {
    pub fn new() -> Self {
        Self::default()
    }

    /// Add a net. It floats until something drives it.
    pub fn add(&mut self, name: impl Into<String>) -> NetId {
        let id = NetId(self.nets.len() as u32);
        self.nets.push(Net {
            name: name.into(),
            drives: Vec::new(),
            components: Vec::new(),
            push_pull: Vec::new(),
            has_push_pull: false,
            contended: false,
            counts: Counts::default(),
            touched: false,
            watched: false,
            history: vec![(Time::ZERO, Level::Floating)],
            changes: 0,
        });
        id
    }

    /// Attach a new driver to a net, for `component`. It starts out not
    /// driving.
    pub fn add_driver(&mut self, net: NetId, component: ComponentId) -> DriverId {
        let state = &mut self.nets[net.0 as usize];
        state.drives.push(Drive::HighZ);
        state.components.push(component);
        state.push_pull.push(None);
        state.counts.add(Drive::HighZ);
        self.drivers.push((net, state.drives.len() - 1, component));
        DriverId(self.drivers.len() as u32 - 1)
    }

    /// Mark a driver as a push-pull output, named by `by`: while it forces its
    /// net, low, high or to a level nobody knows, no other driver may force
    /// the net too. When a batch leaves it so, [`Nets::take_contention`]
    /// reports it.
    ///
    /// Open-drain outputs and pulls are not push-pull: several may drive a
    /// net low together, as on an I²C bus.
    pub fn push_pull(&mut self, driver: DriverId, by: &'static str) {
        let (net, index, _) = self.drivers[driver.0 as usize];
        let net = &mut self.nets[net.0 as usize];
        net.push_pull[index] = Some(by);
        net.has_push_pull = true;
    }

    /// Change what a driver contributes, at the given time: a batch of one.
    ///
    /// Times must not go backwards on any one net.
    pub fn drive(&mut self, driver: DriverId, drive: Drive, time: Time) {
        self.drive_together([(driver, drive, time)]);
    }

    /// Change several drivers as one batch: what one round of the
    /// simulation asks for. Only where a net ends up counts as a change, not
    /// the levels it passes through as the changes are applied one by one,
    /// so the order of changes at one instant does not matter.
    ///
    /// Changes at different times are batches of their own, so they must
    /// come in time order. Times must not go backwards on any one net.
    pub fn drive_together(&mut self, changes: impl IntoIterator<Item = (DriverId, Drive, Time)>) {
        let mut batch_time = None;
        for (driver, drive, time) in changes {
            if batch_time.is_some_and(|batch_time| batch_time != time) {
                self.commit();
            }
            batch_time = Some(time);
            self.set(driver, drive, time);
        }
        self.commit();
    }

    /// Count and report the nets whose level differs from before the
    /// batch.
    fn commit(&mut self) {
        for (net_id, before, batch) in self.touched.drain(..) {
            let net = &mut self.nets[net_id.0 as usize];
            net.touched = false;
            let contender = net.contender();
            if contender.is_some() != std::mem::replace(&mut net.contended, contender.is_some())
                && let Some((by, component)) = contender
            {
                self.contentions.push(Contention { net: net_id, time: batch, by, component });
            }
            let &(time, level) = net.history.last().unwrap();
            if level != before {
                if level == Level::Conflict {
                    self.shorts.push((net_id, time));
                }
                net.changes += 1;
                if net.watched {
                    self.changed.push_back(net_id);
                }
            }
        }
    }

    /// Change a driver and the history, without counting the change yet.
    fn set(&mut self, driver: DriverId, drive: Drive, time: Time) {
        let (net_id, index, _) = self.drivers[driver.0 as usize];
        let net = &mut self.nets[net_id.0 as usize];
        let &(last_time, last_level) = net.history.last().unwrap();
        assert!(
            time >= last_time,
            "net {} driven at {time}, before its last change at {last_time}",
            net.name
        );
        if !std::mem::replace(&mut net.touched, true) {
            self.touched.push((net_id, last_level, time));
        }
        net.counts.remove(std::mem::replace(&mut net.drives[index], drive));
        net.counts.add(drive);
        let level = resolve(&net.counts);
        if level == last_level {
            return;
        }
        if time == last_time {
            // Several drivers changing at the same instant leave one entry.
            net.history.pop();
            if net.history.last().is_some_and(|&(_, before)| before == level) {
                return;
            }
        }
        net.history.push((time, level));
    }

    /// A net that a batch of drives left shorted, with the time, oldest
    /// first. A short within a batch that the batch itself resolves, such
    /// as one driver taking over as another lets go, does not count.
    pub fn take_short(&mut self) -> Option<(NetId, Time)> {
        (!self.shorts.is_empty()).then(|| self.shorts.remove(0))
    }

    /// A net that a batch of drives left contended, oldest first: see
    /// [`Nets::push_pull`]. Like a short, a contention that the batch itself
    /// resolves does not count.
    pub fn take_contention(&mut self) -> Option<Contention> {
        (!self.contentions.is_empty()).then(|| self.contentions.remove(0))
    }

    /// Ask for changes of this net to be reported by [`Nets::take_change`].
    pub fn watch(&mut self, net: NetId) {
        self.nets[net.0 as usize].watched = true;
    }

    pub fn has_changes(&self) -> bool {
        !self.changed.is_empty()
    }

    /// The next watched net that changed, oldest first. A net can be
    /// reported more than once; look at its history for what happened.
    pub fn take_change(&mut self) -> Option<NetId> {
        self.changed.pop_front()
    }

    /// How often the net's level has changed. Comparing two values tells
    /// whether anything happened on the net in between.
    pub fn changes(&self, net: NetId) -> u64 {
        self.nets[net.0 as usize].changes
    }

    /// The components of the drivers that drive `net` low or high, each
    /// once, in the order their drivers were added: those of a short
    /// circuit, while there is one.
    pub fn forcing(&self, net: NetId) -> Vec<ComponentId> {
        let net = &self.nets[net.0 as usize];
        let mut components = Vec::new();
        for (drive, &component) in net.drives.iter().zip(&net.components) {
            if matches!(drive, Drive::Low | Drive::High) && !components.contains(&component) {
                components.push(component);
            }
        }
        components
    }

    /// The component a driver belongs to.
    pub fn component_of(&self, driver: DriverId) -> ComponentId {
        self.drivers[driver.0 as usize].2
    }

    /// What a driver contributes to its net.
    pub fn drive_of(&self, driver: DriverId) -> Drive {
        let (net, index, _) = self.drivers[driver.0 as usize];
        self.nets[net.0 as usize].drives[index]
    }

    /// How many drivers are attached to the net, driving or not.
    pub fn driver_count(&self, net: NetId) -> usize {
        self.nets[net.0 as usize].drives.len()
    }

    pub fn name(&self, net: NetId) -> &str {
        &self.nets[net.0 as usize].name
    }

    pub fn find(&self, name: &str) -> Option<NetId> {
        self.nets.iter().position(|net| net.name == name).map(|index| NetId(index as u32))
    }

    pub fn ids(&self) -> impl Iterator<Item = NetId> + use<> {
        (0..self.nets.len() as u32).map(NetId)
    }

    /// The current level.
    pub fn level(&self, net: NetId) -> Level {
        self.nets[net.0 as usize].history.last().unwrap().1
    }

    /// The level at a past time.
    pub fn level_at(&self, net: NetId, time: Time) -> Level {
        let history = &self.nets[net.0 as usize].history;
        // Lookups are almost always near the end.
        history
            .iter()
            .rev()
            .find(|&&(since, _)| since <= time)
            .map_or(Level::Floating, |&(_, level)| level)
    }

    /// Every level the net has had, oldest first, starting at time zero.
    pub fn history(&self, net: NetId) -> &[(Time, Level)] {
        &self.nets[net.0 as usize].history
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The component every driver of these tests belongs to.
    const BENCH: ComponentId = ComponentId(0);

    /// The level of a net with drivers driving these.
    fn resolve(drives: &[Drive]) -> Level {
        let mut counts = Counts::default();
        for &drive in drives {
            counts.add(drive);
        }
        super::resolve(&counts)
    }

    #[test]
    fn strong_beats_weak_and_opposing_strong_drivers_conflict() {
        use Drive::*;
        assert_eq!(resolve(&[]), Level::Floating);
        assert_eq!(resolve(&[HighZ, HighZ]), Level::Floating);
        assert_eq!(resolve(&[PullUp, HighZ]), Level::High);
        assert_eq!(resolve(&[PullDown]), Level::Low);
        assert_eq!(resolve(&[PullUp, PullDown]), Level::Floating);
        assert_eq!(resolve(&[PullUp, Low]), Level::Low);
        assert_eq!(resolve(&[PullDown, High, HighZ]), Level::High);
        assert_eq!(resolve(&[High, High]), Level::High);
        assert_eq!(resolve(&[High, Low, PullUp]), Level::Conflict);
        assert_eq!(resolve(&[Unknown, PullUp]), Level::Unknown);
        assert_eq!(resolve(&[Unknown, Low]), Level::Unknown, "not known to oppose: no short");
        assert_eq!(resolve(&[Unknown, High, HighZ]), Level::Unknown);
        assert_eq!(resolve(&[Unknown, High, Low]), Level::Conflict);
    }

    #[test]
    fn history_records_only_real_changes() {
        let mut nets = Nets::new();
        let net = nets.add("SDA");
        let pull_up = nets.add_driver(net, BENCH);
        let device = nets.add_driver(net, BENCH);
        assert_eq!(nets.find("SDA"), Some(net));
        assert_eq!(nets.find("SCL"), None);

        nets.drive(pull_up, Drive::PullUp, Time::ZERO);
        nets.drive(device, Drive::Low, Time::from_ns(10));
        nets.drive(device, Drive::Low, Time::from_ns(15)); // no change
        nets.drive(device, Drive::HighZ, Time::from_ns(20));
        assert_eq!(nets.level(net), Level::High);
        assert_eq!(
            nets.history(net),
            [
                (Time::ZERO, Level::High),
                (Time::from_ns(10), Level::Low),
                (Time::from_ns(20), Level::High)
            ]
        );

        assert_eq!(nets.level_at(net, Time::from_ns(9)), Level::High);
        assert_eq!(nets.level_at(net, Time::from_ns(10)), Level::Low);
        assert_eq!(nets.level_at(net, Time::from_ns(19)), Level::Low);
        assert_eq!(nets.level_at(net, Time::from_secs(1)), Level::High);
    }

    #[test]
    fn changes_at_the_same_instant_collapse() {
        let mut nets = Nets::new();
        let net = nets.add("N");
        let a = nets.add_driver(net, BENCH);
        let b = nets.add_driver(net, BENCH);
        nets.drive(a, Drive::Low, Time::from_ns(5));
        // A glitch with zero width leaves no trace.
        nets.drive(a, Drive::High, Time::from_ns(8));
        nets.drive(a, Drive::Low, Time::from_ns(8));
        assert_eq!(
            nets.history(net),
            [(Time::ZERO, Level::Floating), (Time::from_ns(5), Level::Low)]
        );
        // Two drivers switching together: only the final level is recorded.
        nets.drive(a, Drive::HighZ, Time::from_ns(9));
        nets.drive(b, Drive::High, Time::from_ns(9));
        assert_eq!(nets.history(net).last(), Some(&(Time::from_ns(9), Level::High)));
        assert_eq!(nets.history(net).len(), 3);
    }

    /// One driver letting go while another takes over, in one batch: the
    /// net passes through Floating or Conflict only because the changes are
    /// applied one at a time, so in either order it has not changed.
    #[test]
    fn a_handover_within_one_batch_is_no_change_in_either_order() {
        for handover in [[(0, Drive::HighZ), (1, Drive::Low)], [(1, Drive::Low), (0, Drive::HighZ)]]
        {
            let mut nets = Nets::new();
            let net = nets.add("N");
            let drivers = [nets.add_driver(net, BENCH), nets.add_driver(net, BENCH)];
            nets.watch(net);
            nets.drive(drivers[0], Drive::Low, Time::ZERO);
            assert_eq!((nets.changes(net), nets.take_change()), (1, Some(net)));

            let at = Time::from_ns(10);
            nets.drive_together(handover.map(|(i, drive)| (drivers[i], drive, at)));
            assert_eq!(nets.changes(net), 1, "order {handover:?}");
            assert_eq!(nets.take_change(), None, "order {handover:?}");
            assert_eq!(nets.history(net), [(Time::ZERO, Level::Low)]);
        }
    }

    /// The same two drives as separate batches are two rounds: whoever
    /// looked in between saw the net float, so both changes count.
    #[test]
    fn a_handover_over_two_batches_is_two_changes() {
        let mut nets = Nets::new();
        let net = nets.add("N");
        let (a, b) = (nets.add_driver(net, BENCH), nets.add_driver(net, BENCH));
        nets.drive(a, Drive::Low, Time::ZERO);
        nets.drive(a, Drive::HighZ, Time::from_ns(10));
        nets.drive(b, Drive::Low, Time::from_ns(10));
        assert_eq!(nets.changes(net), 3);
    }

    /// A batch with changes at different times: each instant is a batch of
    /// its own, so a pulse with width is two changes.
    #[test]
    fn changes_at_different_times_in_one_call_are_separate_batches() {
        let mut nets = Nets::new();
        let net = nets.add("N");
        let driver = nets.add_driver(net, BENCH);
        nets.drive_together([
            (driver, Drive::High, Time::from_ns(1)),
            (driver, Drive::Low, Time::from_ns(2)),
        ]);
        assert_eq!(nets.changes(net), 2);
    }

    #[test]
    fn only_watched_nets_report_changes() {
        let mut nets = Nets::new();
        let (quiet, watched) = (nets.add("A"), nets.add("B"));
        let (quiet_driver, watched_driver) =
            (nets.add_driver(quiet, BENCH), nets.add_driver(watched, BENCH));
        nets.watch(watched);
        nets.drive(quiet_driver, Drive::High, Time::ZERO);
        nets.drive(watched_driver, Drive::High, Time::ZERO);
        nets.drive(watched_driver, Drive::High, Time::from_ns(1)); // not a change
        nets.drive(watched_driver, Drive::Low, Time::from_ns(2));
        assert!(nets.has_changes());
        assert_eq!(nets.take_change(), Some(watched));
        assert_eq!(nets.take_change(), Some(watched));
        assert_eq!(nets.take_change(), None);
    }

    #[test]
    #[should_panic(expected = "before its last change")]
    fn driving_a_net_in_its_past_is_an_error() {
        let mut nets = Nets::new();
        let net = nets.add("N");
        let driver = nets.add_driver(net, BENCH);
        nets.drive(driver, Drive::High, Time::from_ns(5));
        nets.drive(driver, Drive::Low, Time::from_ns(4));
    }
}
