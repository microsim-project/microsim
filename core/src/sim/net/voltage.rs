//! Voltages between nets, from the sources and the drivers that tie nets
//! together.
//!
//! A voltage is between two nets: no net is 0 V by itself. The nets that
//! sources and drivers connect form a domain, and only within a domain is
//! there a voltage between two nets. A net that nothing connects is a
//! domain of its own.

use std::collections::BTreeMap;
use std::ops::{Range, RangeBounds};

use super::track::Track;
use super::wave::Half;
use super::{
    Change, Changes, Connection, Cursor, Disorder, Drive, Level, Net, NetId, Nets, Path, Rails,
    Reread, Square, Target, Through, Time, Wave, When,
};
use crate::Voltage;

/// Voltages that differ by less than this agree.
///
/// Two ways around a loop add up different sources, and each sum is
/// rounded.
pub(super) const AGREE: f64 = 1e-9;

/// What the voltage of a net is kept against that is connected to others in a
/// way that leaves it unknown.
pub(super) const UNKNOWN: u32 = u32::MAX;

/// A voltage that an input compares its pin against, above its GND net:
/// `of_supply` times its supply, the voltage of its VCC net above its GND
/// net, and `volts` more.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Threshold {
    pub of_supply: f64,
    pub volts: f64,
}

impl Threshold {
    /// A threshold of `volts` above GND, whatever the supply.
    pub const fn volts(volts: f64) -> Threshold {
        Threshold { of_supply: 0.0, volts }
    }

    /// A threshold that is a part of the supply, such as 0.7.
    pub const fn of_supply(part: f64) -> Threshold {
        Threshold { of_supply: part, volts: 0.0 }
    }

    /// The threshold in volts above GND, at a supply of `supply` volts.
    pub fn at(self, supply: f64) -> f64 {
        self.of_supply * supply + self.volts
    }
}

/// The thresholds of a digital input, which its datasheet gives as VIL
/// and VIH.
///
/// They lie between the input's rails at every supply they are given for.
/// See [`Nets::read`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thresholds {
    /// VIL, the highest voltage that is sure to read as low.
    pub low: Threshold,
    /// VIH, the lowest voltage that is sure to read as high.
    pub high: Threshold,
}

impl Thresholds {
    /// The thresholds at every supply: for [`Nets::read`], which takes
    /// them by supply.
    pub const fn always(self) -> [(f64, Thresholds); 1] {
        [(0.0, self)]
    }
}

/// An input that [`Nets::input_add`] registered, whose readings the nets
/// keep.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct InputId(u32);

/// A registered input: what it reads, and what it has read since it was
/// registered.
pub(super) struct Input {
    pub(super) net: NetId,
    /// Since when it has read `net`, which counts its edges from then on.
    aimed: Time,
    compare: Compare,
    track: Track,
}

impl Input {
    /// What it reads now, and since when it has read that on its net.
    pub(super) fn last(&self) -> (Time, Wave) {
        let (since, wave) = self.track.last();
        (since.max(self.aimed), wave)
    }
}

/// What a registered input compares its net with.
#[derive(PartialEq)]
enum Compare {
    /// A digital input's thresholds, against its rails: see [`Nets::read`].
    Thresholds { rails: Rails, thresholds: Vec<(f64, Thresholds)> },
    /// The same, for an input that its one owner disables and enables.
    Gated { rails: Rails, thresholds: Vec<(f64, Thresholds)>, enabled: bool },
    /// The same, for an input that its one owner switches between several
    /// sets of thresholds, of which `position` applies.
    Switched { rails: Rails, sets: Vec<Vec<(f64, Thresholds)>>, position: usize },
    /// A voltage above another net: see [`Nets::crossing`].
    Crossing { against: NetId, volts: f64 },
    /// As a crossing, against a voltage that its one owner moves.
    Movable { against: NetId, volts: f64 },
}

/// The voltages that a leaf can move between without any input on it reading
/// anything else, as long as nothing else changes.
///
/// Each of thousands of chips may pull an open-drain net low, which moves its
/// voltage by a little each time. Having every input on it read again each time
/// made the game of life's board of 1024 cells, whose BUSY each cell drives and
/// has two inputs on, take five times the instructions for a step (`cargo
/// bench -p microsim-life --bench board`).
#[derive(Clone, Copy)]
pub(super) struct Steady {
    /// The net that the voltages are above.
    domain: u32,
    above: f64,
    below: f64,
}

impl Steady {
    fn has(&self, (domain, volts): Place) -> bool {
        domain == self.domain && self.above < volts && volts < self.below
    }
}

impl Nets {
    /// What an input on `rails` reads `net` as.
    ///
    /// `thresholds` gives the input's thresholds by supply: each pair
    /// applies from its supply voltage up to the next one's, as a
    /// datasheet gives them for ranges of VCC.
    ///
    /// A net that nothing drives and no source holds reads as floating, one
    /// that drivers force both ways as a conflict, and one that a driver
    /// drives to a level nobody knows as unknown. Any other reads by its
    /// voltage against the input's own rails, whoever drives it, pulls that
    /// oppose each other included:
    ///
    /// - A net that is one of the input's own rails is at that rail, whether or
    ///   not anything drives it.
    /// - At or below the low threshold it is [`Level::Low`], and at or above
    ///   the high threshold [`Level::High`].
    /// - Between the two it is [`Level::Unknown`]: on hardware the input reads
    ///   0 or 1, and nothing says which. So is a supply below the lowest that
    ///   `thresholds` are given for, where nothing is guaranteed.
    /// - With no voltage against the input's rails, because nothing connects
    ///   them to what drives the net, it is [`Level::Floating`].
    ///
    /// Without a source between the rails, nothing says what the supply
    /// is. A net at GND still reads low and one at VCC high, as the
    /// thresholds lie between the rails. Anything else is unknown, and so
    /// is a net among sources and drivers that disagree, and one whose
    /// voltage depends on elements that are not solved: see
    /// [`Nets::element_add`].
    pub fn read(&self, net: NetId, rails: Rails, thresholds: &[(f64, Thresholds)]) -> Level {
        self.read_when(net, rails, thresholds, When::At(self.now))
    }

    fn read_when(
        &self,
        net: NetId,
        rails: Rails,
        thresholds: &[(f64, Thresholds)],
        when: When,
    ) -> Level {
        let level = match when {
            When::At(time) => self.nets[net.index()].track.level(time),
            When::In(half) => self.nets[net.index()].track.level_in(half),
        };
        let state = &self.nets[net.0 as usize];
        if level == Level::Conflict || state.counts.has(Drive::Unknown) || state.is_unsolved() {
            return level;
        }
        if net == rails.vcc {
            return Level::High;
        }
        if net == rails.gnd {
            return Level::Low;
        }
        // A net that is nobody's rail, and on no source, has no voltage
        // without a driver.
        if level == Level::Floating && self.nets[net.0 as usize].joined == 0 {
            return level;
        }
        let potentials = self.potentials.get_or_init(|| Potentials::of(self));
        // Every edge of a net reads each input on it, so each place is looked
        // up only once.
        let [at, vcc, gnd] = [net, rails.vcc, rails.gnd].map(|net| potentials.place_at(net, when));
        if are_apart(at, gnd) && are_apart(at, vcc) {
            return Level::Floating;
        }
        match (potentials.volts_above(vcc, gnd), potentials.volts_above(at, gnd)) {
            (Some(supply), Some(above)) => match thresholds_at(thresholds, supply) {
                Some(thresholds) if above <= thresholds.low.at(supply) + AGREE => Level::Low,
                Some(thresholds) if above >= thresholds.high.at(supply) - AGREE => Level::High,
                _ => Level::Unknown,
            },
            (None, Some(0.0)) => Level::Low,
            (None, _) if potentials.volts_above(vcc, at) == Some(0.0) => Level::High,
            _ => Level::Unknown,
        }
    }

    /// Register an input on `rails` with `thresholds`, which reads `net`
    /// as [`Nets::read`] does, from `time` on. The nets keep what it reads
    /// as they change, so that it can be asked what it read at a past
    /// time: see [`Nets::reading_at`].
    ///
    /// An input like one already on the net, on the same rails and with the
    /// same thresholds, is that one: it reads the same, and the net may
    /// have one on each of thousands of chips.
    pub fn input_add(
        &mut self,
        net: NetId,
        rails: Rails,
        thresholds: Vec<(f64, Thresholds)>,
        time: Time,
    ) -> InputId {
        self.register(net, Compare::Thresholds { rails, thresholds }, time)
    }

    /// Register an input as [`Nets::input_add`] does, that
    /// [`Nets::input_enable`] can disable. It is a new one each time, as
    /// disabling one must not disable another's.
    ///
    /// It is enabled at first.
    pub fn input_add_gated(
        &mut self,
        net: NetId,
        rails: Rails,
        thresholds: Vec<(f64, Thresholds)>,
        time: Time,
    ) -> InputId {
        self.register(net, Compare::Gated { rails, thresholds, enabled: true }, time)
    }

    /// Enable or disable `input`, which [`Nets::input_add_gated`] registered,
    /// from `time` on.
    ///
    /// While disabled it reads [`Level::Low`] whatever its net does, as an
    /// input buffer that is clamped to ground. If that changes its reading, it
    /// counts as a change of its net.
    pub fn input_enable(&mut self, input: InputId, enabled: bool, time: Time) {
        self.advance(time);
        let Compare::Gated { enabled: before, .. } = &mut self.inputs[input.0 as usize].compare
        else {
            panic!("only an input that was registered as gated can be enabled and disabled");
        };
        *before = enabled;
        self.reread_these(&[input.0 as usize], time);
    }

    /// Whether `input` is enabled, as all are but those that
    /// [`Nets::input_enable`] has disabled.
    pub fn is_input_enabled(&self, input: InputId) -> bool {
        !matches!(self.inputs[input.0 as usize].compare, Compare::Gated { enabled: false, .. })
    }

    /// Register an input as [`Nets::input_add`] does, with several sets of
    /// thresholds that [`Nets::input_switch`] switches between, as a register
    /// of a chip does that adjusts its pads to its supply. It is a new one each
    /// time, as switching one must not switch another's.
    ///
    /// It has the first of `sets` at first.
    ///
    /// # Panics
    ///
    /// If there are no `sets`.
    pub fn input_add_switched(
        &mut self,
        net: NetId,
        rails: Rails,
        sets: Vec<Vec<(f64, Thresholds)>>,
        time: Time,
    ) -> InputId {
        assert!(!sets.is_empty(), "an input needs a set of thresholds");
        self.register(net, Compare::Switched { rails, sets, position: 0 }, time)
    }

    /// Have `input`, which [`Nets::input_add_switched`] registered, read by the
    /// set of thresholds at `position` of its sets from `time` on. If that
    /// changes its reading, it counts as a change of its net.
    ///
    /// # Panics
    ///
    /// If the input has no set at `position`, or was not registered so.
    pub fn input_switch(&mut self, input: InputId, position: usize, time: Time) {
        self.advance(time);
        let Compare::Switched { sets, position: before, .. } =
            &mut self.inputs[input.0 as usize].compare
        else {
            panic!("only an input that was registered as switched can be switched");
        };
        assert!(position < sets.len(), "the input has no set of thresholds at {position}");
        *before = position;
        self.reread_these(&[input.0 as usize], time);
    }

    /// Which of its sets of thresholds `input` reads by: 0 for one that has
    /// only one.
    pub fn input_position(&self, input: InputId) -> usize {
        match self.inputs[input.0 as usize].compare {
            Compare::Switched { position, .. } => position,
            _ => 0,
        }
    }

    /// What a comparator reads `net` as against `volts` above `against`.
    ///
    /// At or above `volts` it is [`Level::High`], and below it
    /// [`Level::Low`]. A net that drivers force both ways is at the voltage
    /// of the divider they form, and reads by that. With no voltage between
    /// the two nets it is [`Level::Floating`] if nothing connects them, as
    /// when nothing drives `net`, and [`Level::Unknown`] if what connects
    /// them is not known, as with a driver driving [`Drive::Unknown`],
    /// sources that disagree or elements that are not solved.
    pub fn crossing(&self, net: NetId, against: NetId, volts: impl Into<Voltage>) -> Level {
        self.crossing_when(net, against, volts.into().as_volts(), When::At(self.now))
    }

    fn crossing_when(&self, net: NetId, against: NetId, volts: f64, when: When) -> Level {
        let potentials = self.potentials.get_or_init(|| Potentials::of(self));
        match potentials.between(net, against, when) {
            Some(above) if above >= volts - AGREE => Level::High,
            Some(_) => Level::Low,
            None if self.nets[net.0 as usize].counts.has(Drive::Unknown) => Level::Unknown,
            None if [net, against].iter().any(|net| self.nets[net.0 as usize].is_unsolved()) => {
                Level::Unknown
            }
            None if potentials.apart(net, against, when) => Level::Floating,
            None => Level::Unknown,
        }
    }

    /// Register a comparator that reads `net` against `volts` above
    /// `against`, as [`Nets::crossing`] does, from `time` on. Its readings
    /// are kept as an input's are, and a change of them counts as a change
    /// of `net`, so a task that waits for `net` to change sees `net` cross
    /// `volts`, whichever of the two nets moved.
    ///
    /// A comparator like one already on the net is that one, as with
    /// [`Nets::input_add`].
    pub fn crossing_add(
        &mut self,
        net: NetId,
        against: NetId,
        volts: impl Into<Voltage>,
        time: Time,
    ) -> InputId {
        let volts = volts.into().as_volts();
        self.register(net, Compare::Crossing { against, volts }, time)
    }

    /// Register a comparator as [`Nets::crossing_add`] does, whose `volts`
    /// can be moved with [`Nets::crossing_move`]. It is a new one each time,
    /// as moving one must not move another's.
    pub fn crossing_add_movable(
        &mut self,
        net: NetId,
        against: NetId,
        volts: impl Into<Voltage>,
        time: Time,
    ) -> InputId {
        let volts = volts.into().as_volts();
        self.register(net, Compare::Movable { against, volts }, time)
    }

    /// Have `crossing`, which [`Nets::crossing_add_movable`] registered, read
    /// against `volts` from `time` on. If that changes its reading, it counts
    /// as a change of its net.
    pub fn crossing_move(&mut self, crossing: InputId, volts: impl Into<Voltage>, time: Time) {
        self.advance(time);
        let input = &mut self.inputs[crossing.0 as usize];
        let Compare::Movable { volts: at, .. } = &mut input.compare else {
            panic!("only a comparator that was registered as movable can be moved");
        };
        *at = volts.into().as_volts();
        // Not the others on the net, which may be a rail of thousands of
        // chips, each with a comparator of its own.
        self.reread_these(&[crossing.0 as usize], time);
    }

    /// Have `crossing`, which [`Nets::crossing_add_movable`] registered, read
    /// `net` against `volts` above `against` from `time` on, as a comparator
    /// whose inputs a multiplexer selects. If that changes its reading, it
    /// counts as a change of `net`.
    pub fn crossing_aim(
        &mut self,
        crossing: InputId,
        net: NetId,
        against: NetId,
        volts: impl Into<Voltage>,
        time: Time,
    ) {
        self.advance(time);
        let input = &mut self.inputs[crossing.0 as usize];
        let Compare::Movable { against: before, .. } = input.compare else {
            panic!("only a comparator that was registered as movable can be aimed");
        };
        for net in [input.net, before] {
            self.nets[net.0 as usize].inputs.retain(|&index| index != crossing.0);
        }
        // What it read last goes on until it reads again below, on its new net.
        let last = input.last();
        let from = std::mem::replace(&mut input.net, net);
        input.aimed = self.now;
        if last.1.clock().is_some() {
            let none = Wave::Steady(Level::Floating);
            self.count_change(from, last, none);
            self.report(from);
            self.starts_to_read_a_clock(net);
        }
        let input = &mut self.inputs[crossing.0 as usize];
        input.compare = Compare::Movable { against, volts: volts.into().as_volts() };
        self.input_put(net, crossing.0);
        if against != net {
            self.input_put(against, crossing.0);
        }
        self.reread_these(&[crossing.0 as usize], time);
    }

    /// Register an input on `net` that reads as `compare` says, or find the
    /// one that does already unless it is movable, gated or switched. It reads
    /// again when `net` changes, and so does a comparator when the net it
    /// compares against does.
    fn register(&mut self, net: NetId, compare: Compare, time: Time) -> InputId {
        let owned = matches!(
            compare,
            Compare::Movable { .. } | Compare::Gated { .. } | Compare::Switched { .. }
        );
        let others = if owned { &[][..] } else { &self.nets[net.0 as usize].inputs };
        let same = others.iter().find(|&&index| {
            let input = &self.inputs[index as usize];
            input.net == net && input.compare == compare
        });
        if let Some(&index) = same {
            return InputId(index);
        }
        self.advance(time);
        let reading = self.compare(net, &compare);
        let index = self.inputs.len() as u32;
        if let Compare::Crossing { against, .. } | Compare::Movable { against, .. } = compare
            && against != net
        {
            self.input_put(against, index);
        }
        let track = Track::new(time, reading);
        self.inputs.push(Input { net, aimed: self.now, compare, track });
        self.input_put(net, index);
        if reading.clock().is_some() {
            self.starts_to_read_a_clock(net);
        }
        InputId(index)
    }

    /// Have the input at `index` read again when `net` changes.
    fn input_put(&mut self, net: NetId, index: u32) {
        let state = &mut self.nets[net.index()];
        state.inputs.push(index);
        state.steady = None;
    }

    /// Count that an input on `net` reads a clock that ran before it did. Who
    /// waits for the net has edges to be told from now on.
    fn starts_to_read_a_clock(&mut self, net: NetId) {
        let state = &mut self.nets[net.index()];
        state.clocking.get_or_insert_default().ticking += 1;
        state.waves += 1;
        state.changes += 1;
        self.report(net);
    }

    /// What an input on `net` that compares as `compare` says reads, in both
    /// halves of the clock's period if one decides it. One that two clocks
    /// decide reads as unknown.
    fn compare(&self, net: NetId, compare: &Compare) -> Wave {
        let clock_of = |net: NetId| self.nets[net.index()].clock();
        let clocks = match *compare {
            Compare::Gated { enabled: false, .. } => return Wave::Steady(Level::Low),
            Compare::Thresholds { rails, .. }
            | Compare::Gated { rails, .. }
            | Compare::Switched { rails, .. } => [net, rails.vcc, rails.gnd].map(clock_of),
            Compare::Crossing { against, .. } | Compare::Movable { against, .. } => {
                [clock_of(net), clock_of(against), None]
            }
        };
        let clock: Option<Square> = clocks.into_iter().flatten().next();
        if clocks.into_iter().flatten().any(|other| Some(other) != clock) {
            return Wave::Steady(Level::Unknown);
        }
        Wave::of(clock, |half| self.compare_in(net, compare, half))
    }

    /// What it reads in `half` of the period of the clock that decides it.
    fn compare_in(&self, net: NetId, compare: &Compare, half: Half) -> Level {
        match *compare {
            Compare::Gated { enabled: false, .. } => Level::Low,
            Compare::Thresholds { rails, ref thresholds }
            | Compare::Gated { rails, ref thresholds, .. } => {
                self.read_when(net, rails, thresholds, When::In(half))
            }
            Compare::Switched { rails, ref sets, position } => {
                self.read_when(net, rails, &sets[position], When::In(half))
            }
            Compare::Crossing { against, volts } | Compare::Movable { against, volts } => {
                self.crossing_when(net, against, volts, When::In(half))
            }
        }
    }

    /// What `input` reads now.
    #[inline]
    pub fn reading(&self, input: InputId) -> Level {
        self.inputs[input.0 as usize].track.level(self.now)
    }

    /// What `input` reads now: a level, or a clock.
    pub fn reading_wave(&self, input: InputId) -> Wave {
        self.inputs[input.0 as usize].track.last().1
    }

    /// What `input` read at `time`, a level or a clock, with the times from
    /// which and until which it did. What it reads still has [`Time::MAX`] as
    /// its end.
    pub fn reading_wave_at(&self, input: InputId, time: Time) -> (Range<Time>, Wave) {
        self.inputs[input.0 as usize].track.wave_at(time)
    }

    /// Every reading of `input`, with the time it began, oldest first,
    /// from when it was registered on.
    ///
    /// For tests. Models read with [`Nets::reading_changes_in`],
    /// [`Nets::reading_stretches`], [`Nets::reading_before`] and
    /// [`Nets::reading_at`].
    ///
    /// # Panics
    ///
    /// If it has read a clock, which has no list of its levels.
    pub fn readings(&self, input: InputId) -> &[(Time, Level)] {
        self.inputs[input.0 as usize].track.list()
    }

    /// The net `input` reads.
    pub fn input_net(&self, input: InputId) -> NetId {
        self.inputs[input.0 as usize].net
    }

    /// What `input` read at `time`. Before it was registered it read
    /// nothing: [`Level::Floating`].
    pub fn reading_at(&self, input: InputId, time: Time) -> Level {
        self.inputs[input.0 as usize].track.level_at(time)
    }

    /// What `input` read just before `time`, leaving out a change at `time`
    /// itself, as [`Nets::level_before`] gives a net's level.
    pub fn reading_before(&self, input: InputId, time: Time) -> Level {
        self.inputs[input.0 as usize].track.level_before(time)
    }

    /// The stretch of one reading that `input` is in at `time`: when it
    /// began, and the reading. Before the input was registered, it read
    /// [`Level::Floating`] from time zero.
    pub fn reading_stretch_at(&self, input: InputId, time: Time) -> (Time, Level) {
        self.inputs[input.0 as usize].track.stretch_at(time)
    }

    /// The stretches of one reading each that `input` has been in up to `time`,
    /// newest first: when each began, and the reading. There is always one, and
    /// the last is the reading that it was registered with.
    pub fn reading_stretches(
        &self,
        input: InputId,
        time: Time,
    ) -> impl Iterator<Item = (Time, Level)> + use<'_> {
        self.inputs[input.0 as usize].track.stretches(time)
    }

    /// The changes of what `input` reads at times in `range`, oldest first,
    /// as [`Nets::changes_in`] gives a net's. What it read as it was
    /// registered is not a change.
    pub fn reading_changes_in(&self, input: InputId, range: impl RangeBounds<Time>) -> Changes<'_> {
        self.inputs[input.0 as usize].track.changes_in(range)
    }

    /// A cursor that has read the changes of what `input` reads up to `time`.
    pub fn reading_cursor(&self, input: InputId, time: Time) -> Cursor {
        Cursor { time, level: self.reading_at(input, time) }
    }

    /// The changes of what `input` reads after `cursor` and up to `now`,
    /// oldest first, with `cursor` moved on to `now`, as
    /// [`Nets::changes_since`] gives a net's.
    ///
    /// A cursor from before the input was registered, such as
    /// [`Cursor::START`], has what it read then as a change from
    /// [`Level::Floating`].
    pub fn reading_changes_since(
        &self,
        input: InputId,
        cursor: &mut Cursor,
        now: Time,
    ) -> impl DoubleEndedIterator<Item = Change> + use<'_> {
        self.inputs[input.0 as usize].track.changes_since(cursor, now)
    }

    /// Whether every input on the leaf `net` reads the same with it at `to` as
    /// with it at `from`, if only its voltage differs.
    pub(super) fn is_steady(&mut self, net: NetId, from: Place, to: Place) -> bool {
        if from == to {
            return true;
        }
        let known = self.nets[net.index()].steady.filter(|steady| steady.has(from));
        let steady = known.or_else(|| self.steady_around(net, from));
        self.nets[net.index()].steady = steady;
        steady.is_some_and(|steady| steady.has(to))
    }

    /// How far the leaf `net` can move from `place` until an input on it reads
    /// anything else. `None` if `place` is where one does, or if another net's
    /// input compares against `net` or a clock decides what one reads.
    fn steady_around(&self, net: NetId, place: Place) -> Option<Steady> {
        // An input changes within `AGREE` of its threshold.
        const MARGIN: f64 = 2.0 * AGREE;
        let potentials = self.potentials.get()?;
        let (domain, volts) = place;
        let mut steady = Steady { domain, above: f64::NEG_INFINITY, below: f64::INFINITY };
        // An input changes at `above` volts above `base`.
        let mut changes_at = |base: Place, above: f64| {
            if base.0 != domain {
                return;
            }
            let at = base.1 + above;
            if at <= volts {
                steady.above = steady.above.max(at + MARGIN);
            }
            if at >= volts {
                steady.below = steady.below.min(at - MARGIN);
            }
        };
        for &index in &self.nets[net.index()].inputs {
            let input = &self.inputs[index as usize];
            if input.net != net {
                return None;
            }
            let (rails, thresholds) = match &input.compare {
                Compare::Gated { enabled: false, .. } => continue,
                Compare::Thresholds { rails, thresholds }
                | Compare::Gated { rails, thresholds, .. } => (rails, thresholds),
                Compare::Switched { rails, sets, position } => (rails, &sets[*position]),
                Compare::Crossing { against, volts } | Compare::Movable { against, volts } => {
                    if self.nets[against.index()].clock().is_some() {
                        return None;
                    }
                    changes_at(potentials.at(*against), *volts);
                    continue;
                }
            };
            if [rails.vcc, rails.gnd].iter().any(|rail| self.nets[rail.index()].clock().is_some()) {
                return None;
            }
            let [vcc, gnd] = [rails.vcc, rails.gnd].map(|rail| potentials.at(rail));
            match potentials.volts_above(vcc, gnd) {
                Some(supply) => {
                    if let Some(thresholds) = thresholds_at(thresholds, supply) {
                        changes_at(gnd, thresholds.low.at(supply));
                        changes_at(gnd, thresholds.high.at(supply));
                    }
                }
                // It is known only at a rail.
                None => {
                    changes_at(gnd, 0.0);
                    changes_at(vcc, 0.0);
                }
            }
        }
        Some(steady).filter(|steady| steady.has(place))
    }

    /// Read the inputs that [`Nets::reread`](Reread) names again, at `time`,
    /// after the drivers or the sources changed. Only those whose reading
    /// changed keep a new one, which counts as a change of their net: see
    /// [`Nets::changes`].
    pub(super) fn reread(&mut self, time: Time) {
        let which: Vec<usize> = match std::mem::take(&mut self.reread) {
            Reread::None => return,
            Reread::On(nets) => {
                let on = nets.iter().flat_map(|net| &self.nets[net.0 as usize].inputs);
                let mut which: Vec<usize> = on.map(|&index| index as usize).collect();
                which.sort_unstable();
                which.dedup();
                which
            }
            Reread::All => (0..self.inputs.len()).collect(),
        };
        self.reread_these(&which, time);
    }

    /// Read the inputs at the places `which` again, as [`Nets::reread`] does.
    fn reread_these(&mut self, which: &[usize], time: Time) {
        self.advance(time);
        let mut inputs = std::mem::take(&mut self.inputs);
        for &index in which {
            let input = &mut inputs[index];
            self.nets[input.net.index()].steady = None;
            let reading = if self.clocks == 0 {
                Wave::Steady(self.compare_in(input.net, &input.compare, Half::High))
            } else {
                self.compare(input.net, &input.compare)
            };
            let (since, wave) = input.track.last();
            if reading == wave {
                continue;
            }
            let before = input.last();
            // A reading changes with its own net, or with what ties nets to its
            // rails, each of which may have changed later than the other does
            // now.
            if time < since {
                self.disorder.get_or_insert(Disorder { net: input.net, time, last: since });
                continue;
            }
            // Back within the instant, the track has no change, but someone
            // may have seen the reading in between.
            input.track.note(reading, time);
            self.count_change(input.net, before, reading);
            self.report(input.net);
        }
        self.inputs = inputs;
    }
}

impl Net {
    /// Whether a driver forces the net low, high or to a voltage.
    pub(super) fn forced(&self) -> bool {
        self.counts.has(Drive::Low) || self.counts.has(Drive::High) || self.counts.has_voltage()
    }

    /// Call `tie` with each net this net, which is not a leaf, is tied to,
    /// because its drivers connect it to them, and with how far it is above
    /// each, in volts. A leaf is placed by the divider its drivers form
    /// instead: see [`Potentials::place`].
    ///
    /// A driver that forces the net ties it to one of its rails, if it
    /// has them. Pulls tie it only where nothing forces it and all pull to
    /// one net: no current flows then, so the net is at that net's voltage
    /// whatever their resistance. A driver driving [`Drive::Unknown`] ties
    /// the net to a net nobody knows, which ties it to none here.
    ///
    /// Forcing drivers to several nets tie them together, as if their
    /// resistances were none. The currents through resistances between
    /// nets that are not leaves are not worked out.
    fn ties(&self, mut tie: impl FnMut(NetId, f64)) {
        if self.counts.has(Drive::Unknown) || self.is_mixed() {
            return;
        }
        let tied = &self.tied;
        if self.forced() {
            let mut last = None;
            for to in tied.forced.iter().map(Tie::place) {
                if last.replace(to) != Some(to) {
                    tie(to.0, to.1.as_volts());
                }
            }
        } else if let Some(to) = tied.pulled.first().map(Tie::place)
            && tied.pulled.iter().all(|other| other.place() == to)
        {
            tie(to.0, to.1.as_volts());
        }
    }
}

/// The nets that a net's drivers connect it to, each with what they connect
/// it through, and how many drivers do: those that force the net, and those
/// that pull it. A net may have thousands of drivers, so these are kept as they
/// change rather than counted when asked for.
///
/// Each list is in the order of the nets, and then of the paths, so that
/// the voltages, which are summed in that order, do not depend on the order of
/// changes.
#[derive(Clone, Default)]
pub(super) struct Ties {
    forced: Vec<Tie>,
    pulled: Vec<Tie>,
}

/// Drivers that connect a net to one thing alike: see [`Ties`].
#[derive(Clone, Copy)]
struct Tie {
    to: Target,
    count: u32,
}

impl Tie {
    /// What they connect it to, whatever they do so through.
    fn place(&self) -> (NetId, Voltage) {
        (self.to.net, self.to.above)
    }

    /// The conductance of the drivers together, with what each path is now.
    fn siemens(&self, paths: &[Through]) -> f64 {
        f64::from(self.count) / paths[self.to.path.0 as usize].ohms
    }
}

impl Path {
    /// What it goes through at a supply of `supply` volts, or without one that
    /// is known, as at none.
    fn at(&self, supply: Option<f64>) -> Through {
        self.electricals.at(supply.unwrap_or(0.0)).through(self.drive)
    }
}

impl Ties {
    /// Whether the drivers connect the net to more than one net or voltage, so
    /// that currents flow through some of them.
    pub(super) fn loads(&self) -> bool {
        let mut places = self.forced.iter().chain(&self.pulled).map(Tie::place);
        let first = places.next();
        places.any(|place| Some(place) != first)
    }

    /// Where the drivers that force the net connect it to, each with the
    /// conductance, as the supplies in `potentials` have it.
    pub(super) fn forced(&self, potentials: &Potentials) -> impl Iterator<Item = (Place, f64)> {
        self.forced.iter().map(|tie| (potentials.of_tie(tie), tie.siemens(&potentials.paths)))
    }

    /// The same of those that pull it.
    pub(super) fn pulled(&self, potentials: &Potentials) -> impl Iterator<Item = (Place, f64)> {
        self.pulled.iter().map(|tie| (potentials.of_tie(tie), tie.siemens(&potentials.paths)))
    }

    /// Whether any drivers carry more than their maximum current in `half` of a
    /// clock's period, with the net at `potentials`, with id `net`: only then
    /// are its drivers looked at one by one.
    pub(super) fn any_over(&self, net: NetId, half: Half, potentials: &Potentials) -> bool {
        let mut ties = self.forced.iter().chain(&self.pulled);
        ties.any(|tie| potentials.overcurrent(net, half, tie.to).is_some())
    }

    /// Whether the drivers that force the net connect it to more than one
    /// net. Only then can a leaf join two domains.
    pub(super) fn forces_several(&self) -> bool {
        self.forced.first().map(|first| first.to.net) != self.forced.last().map(|last| last.to.net)
    }

    /// Count a driver with `connection` that drives `drive`, or with `remove`,
    /// stop counting it.
    pub(super) fn count(&mut self, drive: Drive, connection: Connection, remove: bool) {
        let Some(to) = connection.target(drive) else { return };
        let list = if drive.forces() { &mut self.forced } else { &mut self.pulled };
        let at = list.binary_search_by_key(&to, |tie| tie.to);
        match (at, remove) {
            (Ok(at), true) if list[at].count == 1 => {
                list.remove(at);
            }
            (Ok(at), true) => list[at].count -= 1,
            (Ok(at), false) => list[at].count += 1,
            (Err(at), false) => list.insert(at, Tie { to, count: 1 }),
            (Err(_), true) => unreachable!("a driver is counted before it is removed"),
        }
    }
}

/// Where a net is: the net its domain's voltages are kept against, and its
/// voltage above that.
pub(super) type Place = (u32, f64);

/// Those of `thresholds` that apply at `supply` volts, if it is not below the
/// lowest that they are given for.
fn thresholds_at(thresholds: &[(f64, Thresholds)], supply: f64) -> Option<&Thresholds> {
    let applies = thresholds.iter().rev().find(|&&(from, _)| from <= supply + AGREE);
    applies.map(|(_, thresholds)| thresholds)
}

/// Whether two places are in two domains: nothing connects them.
#[inline]
fn are_apart(first: Place, second: Place) -> bool {
    first.0 != second.0 && first.0 != UNKNOWN && second.0 != UNKNOWN
}

/// The place of a net that nothing connects: a domain of its own.
pub(super) fn alone(net: NetId) -> Place {
    (net.0, 0.0)
}

/// The voltage of every net against one net of its domain.
pub(super) struct Potentials {
    /// For each net, by index: the net its domain's voltages are kept
    /// against, which is the domain's first, and its voltage above that
    /// net.
    ///
    /// For a leaf that a clock decides, that is in the high half of its period.
    above: Vec<Place>,
    /// For each such leaf, by index: the clock, and where the leaf is in the
    /// low half. Nothing is kept against a leaf, so all else is where it is in
    /// both.
    low: BTreeMap<u32, (Square, Place)>,
    /// For each net that a domain is kept against, by index: whether its
    /// sources and ties disagree around a loop, so that it has no
    /// voltages.
    shorted: Vec<bool>,
    /// What each path goes through at its supply, by its id.
    paths: Vec<Through>,
}

impl Potentials {
    /// The voltages that the sources and drivers of `nets` give now.
    pub(super) fn of(nets: &Nets) -> Potentials {
        let count = nets.nets.len() as u32;
        let mut above: Vec<Place> = (0..count).map(|net| (net, 0.0)).collect();
        let mut disagree = Vec::new();
        for source in &nets.sources {
            join(&mut above, &mut disagree, source.positive, source.negative, source.volts);
        }
        // A leaf is placed after the rest, so that it is never what a
        // domain is kept against: see `place`.
        let mut leaves = Vec::new();
        let mut pulls = Vec::new();
        for (index, net) in nets.nets.iter().enumerate() {
            let id = NetId(index as u32);
            if net.joined == 0 {
                leaves.push(id);
            } else if net.forced() {
                net.ties(|to, volts| join(&mut above, &mut disagree, id, to, volts));
            } else {
                net.ties(|to, _| pulls.push((id, to)));
            }
        }
        // A pull between nets that sources and forcing drivers join already
        // is only a load on them.
        pulls.retain(|&(net, to)| base(&mut above, net.0).0 != base(&mut above, to.0).0);
        for (net, to) in pulls {
            join(&mut above, &mut disagree, net, to, 0.0);
        }
        // The rails are not leaves, so their voltages do not depend on these.
        let paths = nets.paths.iter().map(|path| {
            let Rails { vcc, gnd } = path.rails;
            let (vcc, gnd) = (base(&mut above, vcc.0), base(&mut above, gnd.0));
            path.at((vcc.0 == gnd.0).then_some(vcc.1 - gnd.1))
        });
        let paths: Vec<Through> = paths.collect();
        // A leaf that forces nets of several domains joins them where the
        // dividers of its drivers into each agree: no current flows from
        // one to another through a single connection.
        for &leaf in &leaves {
            let state = &nets.nets[leaf.0 as usize];
            if state.counts.has(Drive::Unknown)
                || state.is_unsolved()
                || state.group.is_some()
                || !state.joins()
            {
                continue;
            }
            // Each domain, and the divider of the drivers into it.
            let mut domains: Vec<(u32, Divider)> = Vec::new();
            for tie in &state.tied.forced {
                let (domain, volts) = base(&mut above, tie.to.net.0);
                let index = match domains.iter().position(|&(other, _)| other == domain) {
                    Some(index) => index,
                    None => {
                        domains.push((domain, Divider::default()));
                        domains.len() - 1
                    }
                };
                domains[index].1.add(volts + tie.to.above.as_volts(), tie.siemens(&paths));
            }
            if let [(first, divider), rest @ ..] = &domains[..] {
                let at = divider.volts();
                for (domain, divider) in rest {
                    let volts = at - divider.volts();
                    join(&mut above, &mut disagree, NetId(*domain), NetId(*first), volts);
                }
            }
        }
        for net in 0..count {
            base(&mut above, net);
        }
        let mut shorted = vec![false; count as usize];
        for net in disagree {
            shorted[above[net as usize].0 as usize] = true;
        }
        let mut potentials = Potentials { above, low: BTreeMap::new(), shorted, paths };
        for net in leaves {
            let state = &nets.nets[net.0 as usize];
            if state.group.is_none() {
                potentials.place(net, state);
            }
        }
        for group in &nets.groups {
            potentials.group_place(group, nets);
        }
        potentials
    }

    /// Make room for a net just added, which nothing connects to anything
    /// yet: it is in a domain of its own.
    pub(super) fn push(&mut self) {
        let net = self.above.len() as u32;
        self.above.push((net, 0.0));
        self.shorted.push(false);
    }

    /// Add a path, as one of a driver just added.
    pub(super) fn path_push(&mut self, path: &Path) {
        let supply = self.between(path.rails.vcc, path.rails.gnd, When::In(Half::High));
        self.paths.push(path.at(supply));
    }

    /// The current in amperes between `net` and what a driver connects it to in
    /// `half` of a clock's period, if there is a voltage between them and it is
    /// more than the driver may carry.
    pub(super) fn overcurrent(&self, net: NetId, half: Half, to: Target) -> Option<f64> {
        let Through { ohms, max_current } = self.paths[to.path.0 as usize];
        let volts = self.between(to.net, net, When::In(half))? + to.above.as_volts();
        let amps = volts.abs() / ohms;
        (amps > max_current).then_some(amps)
    }

    /// Where `tie` connects a net to.
    fn of_tie(&self, tie: &Tie) -> Place {
        let (domain, volts) = self.at(tie.to.net);
        (domain, volts + tie.to.above.as_volts())
    }

    /// Where `net` is, which is not a leaf.
    pub(super) fn at(&self, net: NetId) -> Place {
        self.above[net.0 as usize]
    }

    /// Put the leaf `net` at `place`, and in the low half of a clock's period
    /// at that of `low`.
    pub(super) fn put(&mut self, net: NetId, place: Place, low: Option<(Square, Place)>) {
        self.above[net.0 as usize] = place;
        self.shorted[net.0 as usize] = false;
        self.put_low(net, low);
    }

    fn put_low(&mut self, net: NetId, low: Option<(Square, Place)>) {
        match low {
            Some(low) => self.low.insert(net.0, low),
            None => self.low.remove(&net.0),
        };
    }

    /// Put the leaf `net`, whose state is `state`, where its drivers put
    /// it. Nothing is kept against a leaf, so no other net's voltage
    /// depends on where it is.
    ///
    /// - Where all the nets its drivers connect it to are in one domain, it is
    ///   at the voltage of the divider they form.
    /// - Where they are not, but those of the drivers that force it are, it is
    ///   at the voltage of the divider those form. Nothing holds a voltage
    ///   between the domains, so nothing says how much the pulls load the net:
    ///   without a source between a chip's rails, a low output with a pull-up
    ///   is still at its GND.
    /// - Drivers that force it to several nets are taken without the pulls, as
    ///   [`Potentials::of`] joined the domains they force it into by them.
    ///   Those with a clock among them join none, so it is at an unknown
    ///   voltage where the domains differ.
    /// - Otherwise, and with a driver driving [`Drive::Unknown`] or an element
    ///   that is not solved, it is in a domain of its own.
    pub(super) fn place(&mut self, net: NetId, state: &Net) {
        // Most leaves of a board are inputs and outputs that nothing drives
        // now.
        let nothing = state.tied.forced.is_empty() && state.tied.pulled.is_empty();
        let place = if nothing { alone(net) } else { self.place_in(net, state, Half::High) };
        self.above[net.0 as usize] = place;
        self.shorted[net.0 as usize] = false;
        if state.clock().is_some() || !self.low.is_empty() {
            let low = state.clock().map(|clock| (clock, self.place_in(net, state, Half::Low)));
            self.put_low(net, low);
        }
    }

    fn place_in(&self, net: NetId, state: &Net, half: Half) -> Place {
        let (_, tied) = state.drives(half);
        if state.counts.has(Drive::Unknown) || state.is_unsolved() {
            return alone(net);
        }
        if tied.forces_several() {
            // As the domains were joined, without the pulls.
            return self.divider(tied.forced.iter()).unwrap_or((UNKNOWN, 0.0));
        }
        self.divider(tied.forced.iter().chain(&tied.pulled))
            .or_else(|| self.divider(tied.forced.iter()))
            .unwrap_or_else(|| alone(net))
    }

    /// Where the divider of `ties` puts a net: the domain they are all in
    /// and the voltage above what it is kept against, the average of theirs
    /// weighted by their conductances. `None` without ties, or with ties to
    /// several domains.
    fn divider<'a>(&self, ties: impl Iterator<Item = &'a Tie> + Clone) -> Option<Place> {
        // Most nets that anything drives are tied to one, where no current
        // flows and no resistance matters.
        let one = ties.clone().next()?;
        if ties.clone().all(|tie| tie.place() == one.place()) {
            return Some(self.of_tie(one));
        }
        let (mut domain, mut divider) = (None, Divider::default());
        for tie in ties {
            let (base, volts) = self.of_tie(tie);
            if *domain.get_or_insert(base) != base {
                return None;
            }
            divider.add(volts, tie.siemens(&self.paths));
        }
        Some((domain?, divider.volts()))
    }

    /// Where `net` is at `when`.
    #[inline]
    fn place_at(&self, net: NetId, when: When) -> Place {
        let high = self.above[net.0 as usize];
        if self.low.is_empty() {
            return high;
        }
        match (self.low.get(&net.0), when) {
            (Some(&(_, low)), When::In(Half::Low)) => low,
            (Some(&(clock, low)), When::At(time)) if clock.half_at(time) == Half::Low => low,
            _ => high,
        }
    }

    /// The voltage of `net` above `against` at `when`, if they are in one
    /// domain whose sources and ties agree.
    pub(super) fn between(&self, net: NetId, against: NetId, when: When) -> Option<f64> {
        self.volts_above(self.place_at(net, when), self.place_at(against, when))
    }

    /// How far a net at `place` is above one at `against`: see
    /// [`Potentials::between`].
    #[inline]
    fn volts_above(&self, place: Place, against: Place) -> Option<f64> {
        let ((base, volts), (against_base, against_volts)) = (place, against);
        let known = base == against_base && base != UNKNOWN && !self.shorted[base as usize];
        known.then_some(volts - against_volts)
    }

    /// Whether `net` and `other` are in two domains at `when`: nothing connects
    /// them.
    fn apart(&self, net: NetId, other: NetId, when: When) -> bool {
        are_apart(self.place_at(net, when), self.place_at(other, when))
    }
}

/// The drivers that connect a net to others, which form a divider.
#[derive(Default)]
struct Divider {
    conductance: f64,
    current: f64,
    /// The one voltage the drivers connect it to, while there is only one.
    one: Option<f64>,
    several: bool,
}

impl Divider {
    /// Add drivers that connect the net through `siemens` to `volts`.
    fn add(&mut self, volts: f64, siemens: f64) {
        self.conductance += siemens;
        self.current += siemens * volts;
        match self.one {
            None if !self.several => self.one = Some(volts),
            Some(one) if one != volts => (self.one, self.several) = (None, true),
            _ => {}
        }
    }

    /// The voltage of the net: the average of those it is connected to,
    /// weighted by the conductances, or exactly that one, if one.
    fn volts(&self) -> f64 {
        self.one.unwrap_or(self.current / self.conductance)
    }
}

/// Join the domains of `upper` and `lower`, with `upper` `volts` above
/// `lower`, or where they are in one domain already and their voltages
/// disagree, note it in `disagree`.
fn join(above: &mut [(u32, f64)], disagree: &mut Vec<u32>, upper: NetId, lower: NetId, volts: f64) {
    let (upper_base, upper_above) = base(above, upper.0);
    let (lower_base, lower_above) = base(above, lower.0);
    if upper_base == lower_base {
        if (upper_above - (lower_above + volts)).abs() > AGREE {
            disagree.push(upper_base);
        }
    } else if upper_base > lower_base {
        above[upper_base as usize] = (lower_base, lower_above + volts - upper_above);
    } else {
        above[lower_base as usize] = (upper_base, upper_above - volts - lower_above);
    }
}

/// The net that the domain of `net` is kept against so far, and the voltage
/// of `net` above it. Every net on the way is left pointing at that net.
fn base(above: &mut [(u32, f64)], net: u32) -> (u32, f64) {
    let (mut base, mut volts) = (net, 0.0);
    while above[base as usize].0 != base {
        volts += above[base as usize].1;
        base = above[base as usize].0;
    }
    let (mut at, mut rest) = (net, volts);
    while at != base {
        let (next, step) = above[at as usize];
        above[at as usize] = (base, rest);
        rest -= step;
        at = next;
    }
    (base, volts)
}

#[cfg(test)]
mod tests {
    use super::super::{
        Change, Cursor, Drive, DriverId, Electrical, Electricals, InputId, Level, NetId, Nets,
        Overcurrent, Rails, SourceId, Threshold, Thresholds, Unpowered, When,
    };
    use super::{Input, Potentials};
    use crate::Voltage;
    use crate::finding::ComponentId;
    use crate::sim::Time;
    use crate::sim::net::{Element, Square, Wave};
    use crate::units::{Capacitance, Frequency, Resistance};

    /// The component every driver of these tests belongs to.
    const BENCH: ComponentId = ComponentId(0);

    /// Rails of their own, with nothing between them yet.
    fn rails(nets: &mut Nets, name: &str) -> Rails {
        Rails { vcc: nets.add(format!("{name} VCC")), gnd: nets.add(format!("{name} GND")) }
    }

    /// A net with a driver on `rails` that drives `drive`.
    fn driven(nets: &mut Nets, rails: Rails, drive: Drive) -> NetId {
        let net = nets.add("NET");
        let driver = nets.driver_add_on(net, BENCH, rails, Electrical::PLACEHOLDER);
        nets.drive(driver, drive, Time::ZERO);
        net
    }

    /// A driver of `net` on `rails` that drives `drive`.
    fn driven_through(nets: &mut Nets, net: NetId, rails: Rails, drive: Drive) -> DriverId {
        let driver = nets.driver_add_on(net, BENCH, rails, Electrical::PLACEHOLDER);
        nets.drive(driver, drive, Time::ZERO);
        driver
    }

    /// TTL thresholds, in volts.
    const TTL: [(f64, Thresholds); 1] =
        Thresholds { low: Threshold::volts(0.8), high: Threshold::volts(2.0) }.always();
    /// CMOS thresholds, as parts of the supply.
    const CMOS: [(f64, Thresholds); 1] =
        Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) }.always();

    /// Rails held at 5 V, and a net that an output drives high from a
    /// supply of `volts` that shares their GND.
    fn output_at(nets: &mut Nets, volts: f64) -> (Rails, NetId) {
        let board = rails(nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let other = Rails { vcc: nets.add("other VCC"), gnd: board.gnd };
        nets.source_add(other.vcc, other.gnd, volts);
        (board, driven(nets, other, Drive::High))
    }

    #[test]
    fn an_input_reads_low_up_to_its_low_threshold_and_high_from_its_high_threshold() {
        use Level::{High, Low, Unknown};
        let rows = [
            (0.0, Low, Low),
            (0.8, Low, Low),
            (1.0, Unknown, Low),
            (1.5, Unknown, Low),
            (1.75, Unknown, Unknown),
            (2.0, High, Unknown),
            (3.25, High, Unknown),
            (3.5, High, High),
            (5.0, High, High),
        ];
        for (volts, ttl, cmos) in rows {
            let mut nets = Nets::new();
            let (board, net) = output_at(&mut nets, volts);
            assert_eq!(nets.read(net, board, &TTL), ttl, "{volts} V at a TTL input");
            assert_eq!(nets.read(net, board, &CMOS), cmos, "{volts} V at a CMOS input");
        }
    }

    /// A threshold that is a part of the supply follows the voltage of the
    /// input's own rails.
    #[test]
    fn a_threshold_of_the_supply_follows_the_inputs_rails() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let supply = nets.source_add(board.vcc, board.gnd, 5.0);
        let other = Rails { vcc: nets.add("3V3"), gnd: board.gnd };
        nets.source_add(other.vcc, other.gnd, 3.3);
        let net = driven(&mut nets, other, Drive::High);
        assert_eq!(nets.read(net, board, &CMOS), Level::Unknown, "3.3 V is below 0.7 of 5 V");
        assert_eq!(nets.read(net, other, &CMOS), Level::High);
        nets.source_set(supply, 3.3, Time::ZERO);
        assert_eq!(nets.read(net, board, &CMOS), Level::High);
    }

    #[test]
    fn a_net_driven_from_rails_that_nothing_connects_to_the_inputs_reads_as_floating() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        nets.source_add(board.vcc, board.gnd, 5.0);
        nets.source_add(other.vcc, other.gnd, 5.0);
        let net = driven(&mut nets, other, Drive::High);
        assert_eq!(nets.level(net), Level::High);
        assert_eq!(nets.read(net, other, &TTL), Level::High);
        assert_eq!(nets.read(net, board, &TTL), Level::Floating);
        assert_eq!(nets.read(net, board, &CMOS), Level::Floating);
    }

    #[test]
    fn a_net_that_is_not_driven_low_or_high_reads_as_its_level() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let floating = nets.add("FLOATING");
        assert_eq!(nets.read(floating, board, &TTL), Level::Floating);
        let unknown = driven(&mut nets, board, Drive::Unknown);
        assert_eq!(nets.read(unknown, board, &TTL), Level::Unknown);
        let pulled = driven(&mut nets, board, Drive::PullUp);
        assert_eq!(nets.read(pulled, board, &TTL), Level::High);
    }

    /// Without a source nothing says what the supply is. As thresholds lie
    /// between the rails, a net at GND still reads low and one at VCC high,
    /// and anything else is unknown.
    #[test]
    fn without_a_source_a_net_at_gnd_reads_low_and_one_at_vcc_high() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let other = Rails { vcc: nets.add("other VCC"), gnd: board.gnd };
        nets.source_add(other.vcc, other.gnd, 2.0);
        let low = driven(&mut nets, board, Drive::Low);
        let high = driven(&mut nets, board, Drive::High);
        let elsewhere = driven(&mut nets, other, Drive::High);
        for thresholds in [TTL, CMOS] {
            assert_eq!(nets.read(low, board, &thresholds), Level::Low);
            assert_eq!(nets.read(high, board, &thresholds), Level::High);
            assert_eq!(nets.read(elsewhere, board, &thresholds), Level::Unknown);
        }
    }

    /// Thresholds by supply: each pair applies from its supply up to the
    /// next one's, and below the lowest nothing is guaranteed.
    #[test]
    fn the_thresholds_that_apply_are_those_for_the_supply() {
        let bands = [
            (1.8, Thresholds { low: Threshold::of_supply(0.2), high: Threshold::of_supply(0.7) }),
            (2.4, Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.6) }),
        ];
        use Level::{High, Low, Unknown};
        // The net is at a quarter and at two thirds of the supply.
        for (supply, quarter, two_thirds) in
            [(1.5, Unknown, Unknown), (2.0, Unknown, Unknown), (2.4, Low, High), (5.0, Low, High)]
        {
            let mut nets = Nets::new();
            let board = rails(&mut nets, "board");
            nets.source_add(board.vcc, board.gnd, supply);
            let other = Rails { vcc: nets.add("other VCC"), gnd: board.gnd };
            let source = nets.source_add(other.vcc, other.gnd, supply / 4.0);
            let net = driven(&mut nets, other, Drive::High);
            assert_eq!(nets.read(net, board, &bands), quarter, "a quarter of {supply} V");
            nets.source_set(source, supply * 2.0 / 3.0, Time::ZERO);
            assert_eq!(nets.read(net, board, &bands), two_thirds, "two thirds of {supply} V");
        }
    }

    /// A threshold can be a part of the supply and some volts more, as
    /// LVTTL inputs have them.
    #[test]
    fn a_threshold_can_be_a_part_of_the_supply_and_some_volts() {
        let lvttl = Thresholds {
            low: Threshold { of_supply: 0.2, volts: -0.1 },
            high: Threshold { of_supply: 0.2, volts: 0.9 },
        };
        assert_eq!(lvttl.low.at(5.0), 0.9);
        assert_eq!(lvttl.high.at(5.0), 1.9);
        let mut nets = Nets::new();
        let (board, net) = output_at(&mut nets, 0.9);
        assert_eq!(nets.read(net, board, &lvttl.always()), Level::Low);
        let (board, net) = output_at(&mut nets, 1.5);
        assert_eq!(nets.read(net, board, &lvttl.always()), Level::Unknown);
        let (board, net) = output_at(&mut nets, 1.9);
        assert_eq!(nets.read(net, board, &lvttl.always()), Level::High);
    }

    /// The nets keep what a registered input reads, for it to be asked what
    /// it read at a past time, also where only a source changed.
    #[test]
    fn the_nets_keep_what_an_input_read() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let other = Rails { vcc: nets.add("other VCC"), gnd: board.gnd };
        let source = nets.source_add(other.vcc, other.gnd, 5.0);
        let net = nets.add("NET");
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::from_ns(1));
        let driver = nets.driver_add_on(net, BENCH, other, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::High, Time::from_ns(10));
        nets.source_set(source, 3.3, Time::from_ns(20));
        nets.drive(driver, Drive::Low, Time::from_ns(30));
        let reads = [0, 1, 10, 20, 30].map(|ns| nets.reading_at(input, Time::from_ns(ns)));
        use Level::{Floating, High, Low, Unknown};
        assert_eq!(reads, [Floating, Floating, High, Unknown, Low]);
        assert_eq!(nets.reading(input), Low);
    }

    /// A change of what an input reads is a change of its net, which wakes
    /// its watchers, even where the net's level stays.
    #[test]
    fn a_change_of_what_an_input_reads_is_a_change_of_its_net() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let other = Rails { vcc: nets.add("other VCC"), gnd: board.gnd };
        let source = nets.source_add(other.vcc, other.gnd, 5.0);
        let net = nets.add("NET");
        nets.watch(net);
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        let driver = nets.driver_add_on(net, BENCH, other, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::High, Time::from_ns(10));
        while nets.change_take().is_some() {}
        let (changes, level) = (nets.changes(net), nets.level(net));

        nets.source_set(source, 3.3, Time::from_ns(20));
        assert_eq!((nets.level(net), nets.reading(input)), (level, Level::Unknown));
        assert_eq!(nets.changes(net), changes + 1);
        assert_eq!(nets.change_take(), Some(net));

        nets.source_set(source, 3.4, Time::from_ns(30));
        assert_eq!(nets.changes(net), changes + 1, "the reading stays unknown");
        assert_eq!(nets.readings(input).len(), 3);
        assert_eq!(nets.input_net(input), net);
    }

    /// A reading that changes and goes back within an instant leaves no
    /// history, but its watchers may have seen it in between, so they hear of
    /// both changes.
    #[test]
    fn a_reading_that_goes_back_within_an_instant_wakes_its_watchers() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let source = nets.source_add(board.vcc, board.gnd, 3.0);
        nets.watch(board.vcc);
        let input = nets.crossing_add(board.vcc, board.gnd, 2.0, Time::ZERO);
        for volts in [1.0, 3.0] {
            while nets.change_take().is_some() {}
            let changes = nets.changes(board.vcc);
            nets.source_set(source, volts, Time::from_ns(10));
            assert_eq!(nets.changes(board.vcc), changes + 1, "{volts} V");
            assert_eq!(nets.change_take(), Some(board.vcc), "{volts} V");
        }
        assert_eq!(nets.readings(input), [(Time::ZERO, Level::High)]);
    }

    /// Make `net` the rail of a driver, put it on a source, put a capacitor on
    /// it, or have a resistor connect it to a pin, by `index`. The driver, if
    /// one was added.
    fn grow(
        nets: &mut Nets,
        index: usize,
        net: NetId,
        board: Rails,
        pins: &[NetId],
    ) -> Option<DriverId> {
        match index % 4 {
            0 => {
                let rails = Rails { vcc: net, gnd: board.gnd };
                return Some(nets.driver_add_on(pins[2], BENCH, rails, Electrical::PLACEHOLDER));
            }
            1 => _ = nets.source_add(net, board.gnd, 2.0),
            2 => {
                let capacitance = Capacitance::from_pf(100);
                let capacitor = Element::Capacitor { ends: [net, board.gnd], capacitance };
                nets.element_add(BENCH, capacitor, nets.now);
            }
            _ => {
                let resistance = Resistance::from_ohms(100);
                let resistor = Element::Resistor { ends: [net, pins[index % 3]], resistance };
                nets.element_add(BENCH, resistor, nets.now);
            }
        }
        None
    }

    /// What a change of a leaf's drive updates in place is what working
    /// everything out again gives, over random drives through different
    /// resistances, of nets of which some are rails and some are on
    /// sources, from two circuits, and with nets, sources, rails and resistors
    /// added on the way. So are the readings of the inputs.
    #[test]
    fn voltages_updated_in_place_are_those_worked_out_again() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        nets.source_add(board.vcc, board.gnd, 5.0);
        nets.source_add(other.vcc, other.gnd, 3.3);
        let pins: Vec<NetId> = (0..6).map(|pin| nets.add(format!("PIN{pin}"))).collect();
        nets.source_add(pins[5], board.gnd, 1.0);
        let mut drivers = Vec::new();
        for (index, &pin) in pins.iter().enumerate() {
            drivers.push(nets.driver_add_on(pin, BENCH, board, Electrical::PLACEHOLDER));
            let electrical = Electrical {
                low: 40.0 + index as f64,
                high: 60.0,
                pull_down: 10_000.0 * (index + 1) as f64,
                pull_up: 4_700.0,
                ..Electrical::PLACEHOLDER
            };
            let rails = if index % 2 == 0 { other } else { board };
            drivers.push(nets.driver_add_on(pin, BENCH, rails, electrical));
            drivers.push(nets.driver_add_on(pin, BENCH, board, ohms(1_000.0)));
        }
        // Pin 4 is the rail of a driver on pin 3.
        drivers.push(nets.driver_add_on(
            pins[3],
            BENCH,
            Rails { vcc: pins[4], gnd: board.gnd },
            Electrical::PLACEHOLDER,
        ));
        let drives =
            [Drive::HighZ, Drive::Low, Drive::High, Drive::PullDown, Drive::PullUp, Drive::Unknown];
        let mut seed = 12345_u64;
        let mut all: Vec<NetId> = nets.ids().collect();
        // Those that something is added to on the way.
        let grown: Vec<NetId> = (0..8).map(|index| nets.add(format!("GROWN{index}"))).collect();
        for &net in &grown {
            all.push(net);
            drivers.push(nets.driver_add_on(net, BENCH, board, ohms(1_000.0)));
            drivers.push(nets.driver_add_on(net, BENCH, board, Electrical::PLACEHOLDER));
        }
        let inputs: Vec<InputId> = all
            .iter()
            .flat_map(|&net| {
                [
                    nets.input_add(net, board, CMOS.to_vec(), Time::ZERO),
                    nets.crossing_add(net, board.gnd, 2.4, Time::ZERO),
                    // Between where one low output and several hold a net that
                    // is pulled high.
                    nets.crossing_add(net, board.gnd, 0.02, Time::ZERO),
                    nets.crossing_add(net, pins[0], 0.01, Time::ZERO),
                ]
            })
            .collect();
        for step in 0..2000 {
            if step % 97 == 0 {
                // A net added keeps the voltages worked out.
                all.push(nets.add(format!("NEW{step}")));
            }
            if step % 200 == 100 {
                let index = step as usize / 200;
                if let Some(&net) = grown.get(index) {
                    drivers.extend(grow(&mut nets, index, net, board, &pins));
                }
            }
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            let driver = drivers[(seed >> 33) as usize % drivers.len()];
            let drive = drives[(seed >> 13) as usize % drives.len()];
            nets.drive(driver, drive, Time::from_ns(step));
            if step % 3 == 0 {
                // Fill the cache, so that later changes update it in place.
                nets.voltage(pins[0], board.gnd);
            }
            for &input in &inputs {
                let Input { net, compare, .. } = &nets.inputs[input.0 as usize];
                assert_eq!(nets.reading_wave(input), nets.compare(*net, compare), "step {step}");
            }
            let fresh = Potentials::of(&nets);
            for &net in &all {
                for &against in &all {
                    let cached = nets.voltage(net, against);
                    assert_eq!(
                        cached,
                        fresh.between(net, against, When::At(nets.now)),
                        "step {step}"
                    );
                }
            }
        }
    }

    /// A net that a pull-up of 10 kΩ and some outputs of 1 kΩ drive, on
    /// a board at 5 V. The outputs hold it at 0.45 V when one is low, at 0.24 V
    /// when two are and at 0.16 V when three are.
    fn open_drain(nets: &mut Nets) -> (Rails, NetId, [DriverId; 3]) {
        let board = rails(nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("BUSY");
        let pull = Electrical { pull_up: 10_000.0, ..Electrical::PLACEHOLDER };
        let pull = nets.driver_add_on(net, BENCH, board, pull);
        nets.drive(pull, Drive::PullUp, Time::ZERO);
        let outputs = [(); 3].map(|()| nets.driver_add_on(net, BENCH, board, ohms(1_000.0)));
        (board, net, outputs)
    }

    #[test]
    fn outputs_that_pull_a_net_low_together_move_it_past_no_threshold() {
        let mut nets = Nets::new();
        let (board, net, [first, second, third]) = open_drain(&mut nets);
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        nets.drive(first, Drive::Low, Time::from_ns(1));
        assert!(nets.nets[net.index()].steady.is_none());
        for (output, drive, time) in
            [(second, Drive::Low, 2), (third, Drive::Low, 3), (first, Drive::HighZ, 4)]
        {
            nets.drive(output, drive, Time::from_ns(time));
            assert!(nets.nets[net.index()].steady.is_some(), "the inputs were not read again");
            assert_eq!(nets.reading(input), Level::Low);
        }
        nets.drive(second, Drive::HighZ, Time::from_ns(5));
        nets.drive(third, Drive::HighZ, Time::from_ns(6));
        assert_eq!(nets.reading(input), Level::High);
        let low = (Time::from_ns(1), Level::Low);
        assert_eq!(nets.readings(input)[1..], [low, (Time::from_ns(6), Level::High)]);
    }

    #[test]
    fn an_output_that_moves_a_low_net_past_a_comparator_s_voltage_changes_its_reading() {
        let mut nets = Nets::new();
        let (board, net, outputs) = open_drain(&mut nets);
        let above = |nets: &mut Nets, volts: f64| {
            nets.crossing_add_movable(net, board.gnd, volts, Time::ZERO)
        };
        let [high, middle, low] = [0.3, 0.2, 0.1].map(|volts| above(&mut nets, volts));
        let read = |nets: &Nets| [high, middle, low].map(|input| nets.reading(input));
        nets.drive(outputs[0], Drive::Low, Time::from_ns(1));
        assert_eq!(read(&nets), [Level::High, Level::High, Level::High]);
        nets.drive(outputs[1], Drive::Low, Time::from_ns(2));
        assert_eq!(read(&nets), [Level::Low, Level::High, Level::High]);
        nets.drive(outputs[2], Drive::Low, Time::from_ns(3));
        assert_eq!(read(&nets), [Level::Low, Level::Low, Level::High]);
        nets.drive(outputs[2], Drive::HighZ, Time::from_ns(4));
        assert_eq!(read(&nets), [Level::Low, Level::High, Level::High]);
    }

    /// What the net may move by is worked out again after an input on it, or
    /// one that compares against it, is added, moved or aimed.
    #[test]
    fn a_low_net_moves_past_a_comparator_that_was_added_moved_or_aimed_since() {
        for change in 0..4 {
            let mut nets = Nets::new();
            let (board, net, outputs) = open_drain(&mut nets);
            let crossing = nets.crossing_add_movable(net, board.gnd, 2.5, Time::ZERO);
            let elsewhere = nets.crossing_add_movable(board.vcc, board.gnd, 2.5, Time::ZERO);
            nets.drive(outputs[0], Drive::Low, Time::from_ns(1));
            nets.drive(outputs[1], Drive::Low, Time::from_ns(2));
            nets.drive(outputs[1], Drive::HighZ, Time::from_ns(3));
            assert!(nets.nets[net.index()].steady.is_some());
            let now = Time::from_ns(4);
            let (input, before, after) = match change {
                0 => {
                    let added = nets.crossing_add(net, board.gnd, 0.3, now);
                    (added, Level::High, Level::Low)
                }
                1 => {
                    nets.crossing_move(crossing, 0.3, now);
                    (crossing, Level::High, Level::Low)
                }
                2 => {
                    nets.crossing_aim(elsewhere, net, board.gnd, 0.3, now);
                    (elsewhere, Level::High, Level::Low)
                }
                _ => {
                    // VCC is 4.55 V above it, and then 4.76 V.
                    nets.crossing_aim(elsewhere, board.vcc, net, 4.6, now);
                    (elsewhere, Level::Low, Level::High)
                }
            };
            assert_eq!(nets.reading(input), before, "change {change}");
            nets.drive(outputs[1], Drive::Low, Time::from_ns(5));
            assert_eq!(nets.reading(input), after, "change {change}");
        }
    }

    /// The voltage of an analog output is no level of its net, so that only the
    /// reading of the input changes.
    #[test]
    fn a_voltage_that_moves_past_a_threshold_changes_what_an_input_reads() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("DAC");
        let output = nets.driver_add_on(net, BENCH, board, Electrical::PLACEHOLDER);
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        let readings = [
            (1.0, Level::Low),
            (1.2, Level::Low),
            (2.0, Level::Unknown),
            (2.2, Level::Unknown),
            (4.0, Level::High),
            (3.8, Level::High),
            (2.0, Level::Unknown),
            (1.0, Level::Low),
        ];
        for (time, (volts, expected)) in (1..).zip(readings) {
            nets.drive(output, Drive::Voltage(Voltage::from(volts)), Time::from_ns(time));
            assert_eq!(nets.reading(input), expected, "{volts} V");
        }
    }

    /// Without a source between its rails, an input reads a net low only at its
    /// GND and high only at its VCC.
    #[test]
    fn a_voltage_that_leaves_a_rail_of_no_known_supply_is_unknown() {
        for (from_vcc, at_the_rail) in [(false, Level::Low), (true, Level::High)] {
            let mut nets = Nets::new();
            let board = rails(&mut nets, "board");
            let above = nets.add("ABOVE");
            let rail = if from_vcc { board.vcc } else { board.gnd };
            let net = nets.add("DAC");
            let on = Rails { vcc: above, gnd: rail };
            let output = nets.driver_add_on(net, BENCH, on, Electrical::PLACEHOLDER);
            let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
            for (time, (volts, expected)) in
                (1..).zip([(1.0, Level::Unknown), (0.0, at_the_rail), (1.0, Level::Unknown)])
            {
                nets.drive(output, Drive::Voltage(Voltage::from(volts)), Time::from_ns(time));
                assert_eq!(nets.reading(input), expected, "{volts} V above {rail:?}");
            }
        }
    }

    /// Drivers without rails that force a net both ways give it no voltage, and
    /// neither does one more that drives it to a level nobody knows, but then
    /// a comparator reads it as unknown.
    #[test]
    fn a_comparator_on_a_shorted_net_reads_unknown_once_a_driver_drives_unknown() {
        let mut nets = Nets::new();
        let (net, gnd) = (nets.add("NET"), nets.add("GND"));
        let drivers = [(); 3].map(|()| nets.driver_add(net, BENCH, Electrical::PLACEHOLDER));
        let crossing = nets.crossing_add(net, gnd, 0.3, Time::ZERO);
        nets.drive(drivers[0], Drive::Low, Time::from_ns(1));
        nets.drive(drivers[1], Drive::High, Time::from_ns(2));
        assert_eq!(nets.reading(crossing), Level::Floating);
        nets.drive(drivers[2], Drive::Unknown, Time::from_ns(3));
        assert_eq!(nets.reading(crossing), Level::Unknown);
        nets.drive(drivers[2], Drive::HighZ, Time::from_ns(4));
        assert_eq!(nets.reading(crossing), Level::Floating);
    }

    /// The clock's low half is at 2.5 V while one output drives the net high,
    /// and at 3.3 V while two do. Its high half is at 5 V all along.
    #[test]
    fn a_second_output_moves_the_low_half_of_a_clock_past_a_comparator_s_voltage() {
        let mut nets = Nets::new();
        let (board, net, outputs) = open_drain(&mut nets);
        let crossing = nets.crossing_add(net, board.gnd, 3.0, Time::ZERO);
        let square = Square::new(Frequency::from_mhz(1), Time::ZERO);
        nets.drive(outputs[0], Drive::Clock(square), Time::from_ns(1));
        nets.drive(outputs[1], Drive::High, Time::from_ns(2));
        assert_eq!(nets.reading_wave(crossing).clock(), Some(square));
        nets.drive(outputs[2], Drive::High, Time::from_ns(3));
        assert_eq!(nets.reading_wave(crossing), Wave::Steady(Level::High));
    }

    /// A low net against a net at 5 V in one half of the clock's period and at
    /// GND in the other, where it matters by how much the low net moves. So it
    /// does to an input that the clock supplies.
    #[test]
    fn a_low_net_moves_past_a_voltage_of_a_comparator_or_an_input_with_a_clock() {
        for supplied in [false, true] {
            let mut nets = Nets::new();
            let (board, net, outputs) = open_drain(&mut nets);
            let clocked = nets.add("CLK");
            let clock = nets.driver_add_on(clocked, BENCH, board, Electrical::PLACEHOLDER);
            let input = if supplied {
                let rails = Rails { vcc: clocked, gnd: board.gnd };
                let [low, high, far] = [0.3, 0.4, 2.0].map(Threshold::volts);
                let without = Thresholds { low, high };
                let with = Thresholds { low: far, high: far };
                nets.input_add(net, rails, vec![(0.0, without), (4.0, with)], Time::ZERO)
            } else {
                nets.crossing_add(net, clocked, 0.3, Time::ZERO)
            };
            let square = Square::new(Frequency::from_mhz(1), Time::ZERO);
            nets.drive(clock, Drive::Clock(square), Time::from_ns(1));
            nets.drive(outputs[0], Drive::Low, Time::from_ns(2));
            assert_eq!(nets.reading_wave(input).clock(), Some(square));
            nets.drive(outputs[1], Drive::Low, Time::from_ns(3));
            assert_eq!(nets.reading_wave(input), Wave::Steady(Level::Low));
        }
    }

    #[test]
    fn a_low_net_moves_past_a_threshold_that_an_input_was_switched_to_since() {
        let mut nets = Nets::new();
        let (board, net, outputs) = open_drain(&mut nets);
        let (low, high) = (Threshold::volts(0.3), Threshold::volts(0.4));
        let sets = vec![CMOS.to_vec(), Thresholds { low, high }.always().to_vec()];
        let input = nets.input_add_switched(net, board, sets, Time::ZERO);
        nets.drive(outputs[0], Drive::Low, Time::from_ns(1));
        nets.drive(outputs[1], Drive::Low, Time::from_ns(2));
        nets.drive(outputs[1], Drive::HighZ, Time::from_ns(3));
        nets.input_switch(input, 1, Time::from_ns(4));
        assert_eq!(nets.reading(input), Level::High);
        nets.drive(outputs[1], Drive::Low, Time::from_ns(5));
        assert_eq!(nets.reading(input), Level::Low);
    }

    /// A capacitor on a leaf leaves the voltages of all other nets as they were
    /// worked out, and so does a resistor, whose leaf is at 2.5 V then.
    #[test]
    fn an_element_on_a_leaf_moves_only_that_leaf() {
        for is_resistor in [false, true] {
            let mut nets = Nets::new();
            let (board, net, _) = open_drain(&mut nets);
            let crossing = nets.crossing_add(net, board.gnd, 2.0, Time::ZERO);
            let [above, below] = [4.0, 2.0].map(|volts| nets.crossing(net, board.gnd, volts));
            assert_eq!([above, below], [Level::High; 2]);
            let ends = [net, board.gnd];
            nets.element_add(
                BENCH,
                if is_resistor {
                    Element::Resistor { ends, resistance: Resistance::from_ohms(10_000) }
                } else {
                    Element::Capacitor { ends, capacitance: Capacitance::from_pf(100) }
                },
                Time::from_ns(1),
            );
            assert!(nets.potentials.get().is_some(), "the voltages were not worked out again");
            let expected = is_resistor.then_some(2.5);
            assert_eq!(nets.voltage(net, board.gnd), expected);
            let expected = if is_resistor { Level::High } else { Level::Unknown };
            assert_eq!(nets.reading(crossing), expected);
        }
    }

    /// An output of each of two circuits drives the net high, which joins them
    /// until an element that is not solved is on it.
    #[test]
    fn an_unsolved_element_on_a_net_that_joined_two_circuits_parts_them() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        nets.source_add(board.vcc, board.gnd, 5.0);
        nets.source_add(other.vcc, other.gnd, 3.0);
        let net = nets.add("NET");
        for on in [board, other] {
            driven_through(&mut nets, net, on, Drive::High);
        }
        assert!(nets.voltage(board.gnd, other.gnd).is_some());
        let capacitance = Capacitance::from_pf(100);
        let capacitor = Element::Capacitor { ends: [net, board.gnd], capacitance };
        nets.element_add(BENCH, capacitor, Time::from_ns(1));
        assert_eq!(nets.voltage(board.gnd, other.gnd), None);
    }

    /// SW is at 4.996 V, as 25 Ω to 5 V and 30 kΩ to GND divide the supply. As
    /// the VCC of another driver it is taken to be held, at 5 V: from then on,
    /// and not from when something else changes.
    #[test]
    fn a_driven_net_that_becomes_a_rail_is_held_from_then_on() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let [sw, other] = ["SW", "OTHER"].map(|name| nets.add(name));
        for drive in [Drive::High, Drive::PullDown] {
            let electrical = Electrical { high: 25.0, pull_down: 30_000.0, ..ohms(25.0) };
            let driver = nets.driver_add_on(sw, BENCH, board, electrical);
            nets.drive(driver, drive, Time::ZERO);
        }
        let crossing = nets.crossing_add(sw, board.gnd, 4.999, Time::ZERO);
        let volts = nets.voltage(sw, board.gnd).expect("a voltage");
        assert!((volts - 5.0 * 30_000.0 / 30_025.0).abs() < 1e-9, "{volts} V");

        nets.advance(Time::from_ns(10));
        let switched = Rails { vcc: sw, gnd: board.gnd };
        let driver = nets.driver_add_on(other, BENCH, switched, Electrical::PLACEHOLDER);
        assert_eq!(nets.voltage(sw, board.gnd), Some(5.0));
        nets.drive(driver, Drive::High, Time::from_ns(20));
        let reads = [(Time::ZERO, Level::Low), (Time::from_ns(10), Level::High)];
        assert_eq!(nets.readings(crossing), reads);
    }

    /// A source between two nets that nothing drove holds them from when it was
    /// added.
    #[test]
    fn an_input_reads_a_source_from_when_it_was_added() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let crossing = nets.crossing_add(board.vcc, board.gnd, 2.0, Time::ZERO);
        nets.advance(Time::from_ns(10));
        nets.source_add(board.vcc, board.gnd, 5.0);
        nets.advance(Time::from_ns(20));
        assert_eq!(nets.reading(crossing), Level::High);
        let reads = [(Time::ZERO, Level::Floating), (Time::from_ns(10), Level::High)];
        assert_eq!(nets.readings(crossing), reads);
    }

    /// A net added after voltages were worked out has voltages too, and
    /// those worked out stay: each chip of a board adds nets as it is built.
    #[test]
    fn a_net_added_after_a_voltage_was_asked_for_has_voltages_too() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        assert_eq!(nets.voltage(board.vcc, board.gnd), Some(5.0));
        let alone = nets.add("ALONE");
        assert!(nets.potentials.get().is_some(), "the voltages worked out stay");
        assert_eq!(nets.voltage(alone, board.gnd), None);
        assert_eq!(nets.voltage(alone, alone), Some(0.0));
        let net = driven(&mut nets, board, Drive::High);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
    }

    #[test]
    fn an_input_like_one_on_its_net_is_that_one() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        let net = nets.add("NET");
        let first = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        assert_eq!(nets.input_add(net, board, CMOS.to_vec(), Time::ZERO), first);
        assert_ne!(nets.input_add(net, other, CMOS.to_vec(), Time::ZERO), first);
        assert_ne!(nets.input_add(net, board, TTL.to_vec(), Time::ZERO), first);
        let elsewhere = nets.add("ELSEWHERE");
        assert_ne!(nets.input_add(elsewhere, board, CMOS.to_vec(), Time::ZERO), first);
    }

    /// Changes at one instant leave one reading, the last.
    #[test]
    fn an_input_keeps_one_reading_for_an_instant() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let net = nets.add("NET");
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        let driver = nets.driver_add_on(net, BENCH, board, Electrical::PLACEHOLDER);
        let at = Time::from_ns(5);
        nets.drive(driver, Drive::High, at);
        nets.drive(driver, Drive::Low, at);
        nets.drive(driver, Drive::HighZ, at);
        assert_eq!(nets.reading_at(input, at), Level::Floating);
        nets.drive(driver, Drive::High, at);
        assert_eq!(nets.reading_at(input, at), Level::High);
        assert_eq!(nets.reading_at(input, Time::ZERO), Level::Floating);
    }

    /// The past of an input can be read back from any time in it.
    #[test]
    fn an_input_s_stretches_and_what_it_read_before_go_back_from_a_time() {
        use Level::{Floating, High, Low};
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let net = nets.add("NET");
        let driver = nets.driver_add_on(net, BENCH, board, Electrical::PLACEHOLDER);
        let ns = Time::from_ns;
        let input = nets.input_add(net, board, CMOS.to_vec(), ns(1));
        for (time, drive) in [(5, Drive::High), (10, Drive::Low)] {
            nets.drive(driver, drive, ns(time));
        }
        let back = |time| nets.reading_stretches(input, ns(time)).collect::<Vec<_>>();
        assert_eq!(back(10), [(ns(10), Low), (ns(5), High), (ns(1), Floating)]);
        assert_eq!(back(9), [(ns(5), High), (ns(1), Floating)]);
        assert_eq!(back(0), [(ns(1), Floating)], "the one it was registered with");
        let before = [0, 5, 6, 10, 11].map(|time| nets.reading_before(input, ns(time)));
        assert_eq!(before, [Floating, Floating, High, High, Low], "without a change at the time");
    }

    /// An input's changes are those of its readings, as a net's are of its
    /// levels. What it read as it was registered is not one.
    #[test]
    fn an_input_s_changes_are_those_of_its_readings() {
        use std::ops::Bound;
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let net = nets.add("NET");
        let driver = nets.driver_add_on(net, BENCH, board, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::Low, Time::ZERO);
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        let (rose, fell) = (Time::from_ns(5), Time::from_ns(10));
        nets.drive(driver, Drive::High, rose);
        nets.drive(driver, Drive::Low, fell);
        let changes = |range: (Bound<Time>, Bound<Time>)| -> Vec<_> {
            let changes = nets.reading_changes_in(input, range);
            changes.map(|change| (change.time, change.from, change.to)).collect()
        };
        let all = changes((Bound::Unbounded, Bound::Unbounded));
        assert_eq!(all, [(rose, Level::Low, Level::High), (fell, Level::High, Level::Low)]);
        let after = changes((Bound::Excluded(rose), Bound::Unbounded));
        assert_eq!(after, [(fell, Level::High, Level::Low)]);
    }

    /// An input on a net that is driven low at time zero, high at 5 ns and
    /// low again at 10 ns, registered at `registered`.
    fn rising_and_falling(registered: Time) -> (Nets, InputId) {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let net = nets.add("NET");
        let driver = nets.driver_add_on(net, BENCH, board, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::Low, Time::ZERO);
        let input = nets.input_add(net, board, CMOS.to_vec(), registered);
        nets.drive(driver, Drive::High, Time::from_ns(5));
        nets.drive(driver, Drive::Low, Time::from_ns(10));
        (nets, input)
    }

    #[test]
    fn the_reading_before_a_time_leaves_out_a_change_at_it() {
        let (nets, input) = rising_and_falling(Time::ZERO);
        let before = [0, 5, 6, 10, 11].map(|ns| nets.reading_before(input, Time::from_ns(ns)));
        assert_eq!(before, [Level::Low, Level::Low, Level::High, Level::High, Level::Low]);
    }

    #[test]
    fn a_reading_s_stretch_is_what_it_read_and_since_when() {
        let (nets, input) = rising_and_falling(Time::from_ns(2));
        let stretch = |ns| nets.reading_stretch_at(input, Time::from_ns(ns));
        assert_eq!(stretch(7), (Time::from_ns(5), Level::High));
        assert_eq!(stretch(10), (Time::from_ns(10), Level::Low));
        assert_eq!(stretch(3), (Time::from_ns(2), Level::Low), "since it was registered");
        assert_eq!(stretch(1), (Time::ZERO, Level::Floating), "before it was registered");
    }

    #[test]
    fn a_cursor_reads_each_change_of_an_input_once() {
        let (nets, input) = rising_and_falling(Time::ZERO);
        let mut cursor = nets.reading_cursor(input, Time::from_ns(1));
        let read = |cursor: &mut Cursor, ns| -> Vec<_> {
            let changes = nets.reading_changes_since(input, cursor, Time::from_ns(ns));
            changes.map(|change| (change.time, change.to)).collect()
        };
        assert_eq!(read(&mut cursor, 5), [(Time::from_ns(5), Level::High)]);
        assert_eq!(read(&mut cursor, 9), []);
        assert_eq!(read(&mut cursor, 20), [(Time::from_ns(10), Level::Low)]);
    }

    /// A cursor that had read up to an instant reads a change of what the
    /// input reads that a later round of that instant made.
    #[test]
    fn a_cursor_reads_a_reading_that_changed_later_at_its_time() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let net = nets.add("NET");
        let driver = nets.driver_add_on(net, BENCH, board, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::Low, Time::ZERO);
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        let at = Time::from_ns(5);
        let mut cursor = nets.reading_cursor(input, at);
        nets.drive(driver, Drive::High, at);
        let changes: Vec<_> = nets.reading_changes_since(input, &mut cursor, at).collect();
        assert_eq!(changes, [Change { time: at, from: Level::Low, to: Level::High }]);
    }

    /// From the start, an input reads nothing until it is registered, and
    /// then what it reads, which is a change from floating.
    #[test]
    fn a_cursor_from_the_start_reads_what_an_input_read_as_it_was_registered() {
        for registered in [Time::ZERO, Time::from_ns(2)] {
            let (nets, input) = rising_and_falling(registered);
            let mut cursor = Cursor::START;
            let changes = nets.reading_changes_since(input, &mut cursor, Time::from_ns(5));
            let changes: Vec<_> = changes.map(|change| (change.time, change.to)).collect();
            let expected = [(registered, Level::Low), (Time::from_ns(5), Level::High)];
            assert_eq!(changes, expected, "registered at {registered}");
        }
    }

    #[test]
    fn a_net_among_sources_that_disagree_reads_as_unknown() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        nets.source_add(board.vcc, board.gnd, 3.3);
        let net = driven(&mut nets, board, Drive::High);
        assert_eq!(nets.read(net, board, &TTL), Level::Unknown);
    }

    #[test]
    fn a_source_holds_its_positive_net_above_its_negative_net() {
        let mut nets = Nets::new();
        let Rails { vcc, gnd } = rails(&mut nets, "board");
        nets.source_add(vcc, gnd, 5.0);
        assert_eq!(nets.voltage(vcc, gnd), Some(5.0));
        assert_eq!(nets.voltage(gnd, vcc), Some(-5.0));
        assert_eq!(nets.voltage(vcc, vcc), Some(0.0));
    }

    #[test]
    fn sources_in_a_row_add_up() {
        let mut nets = Nets::new();
        let [gnd, middle, top] = ["GND", "MIDDLE", "TOP"].map(|name| nets.add(name));
        nets.source_add(top, middle, 1.5);
        nets.source_add(middle, gnd, 3.0);
        assert_eq!(nets.voltage(top, gnd), Some(4.5));
        assert_eq!(nets.voltage(middle, top), Some(-1.5));
    }

    /// Sources in a row add up however their nets were added and in
    /// whichever order the sources were.
    #[test]
    fn sources_in_a_row_add_up_whatever_the_order_of_their_nets() {
        let orders = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
        for order in orders {
            for top_first in [false, true] {
                let mut nets = Nets::new();
                let mut ids = [NetId(0); 3];
                for index in order {
                    ids[index] = nets.add(["GND", "MIDDLE", "TOP"][index]);
                }
                let [gnd, middle, top] = ids;
                if top_first {
                    nets.source_add(top, middle, 1.5);
                    nets.source_add(middle, gnd, 3.0);
                } else {
                    nets.source_add(middle, gnd, 3.0);
                    nets.source_add(top, middle, 1.5);
                }
                let context = format!("nets added {order:?}, top source first: {top_first}");
                assert_eq!(nets.voltage(top, gnd), Some(4.5), "{context}");
                assert_eq!(nets.voltage(middle, top), Some(-1.5), "{context}");
            }
        }
    }

    #[test]
    fn a_net_driven_high_is_at_its_drivers_vcc_rail_and_one_driven_low_at_its_gnd_rail() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 3.3);
        let high = driven(&mut nets, board, Drive::High);
        let low = driven(&mut nets, board, Drive::Low);
        assert_eq!(nets.voltage(high, board.gnd), Some(3.3));
        assert_eq!(nets.voltage(high, board.vcc), Some(0.0));
        assert_eq!(nets.voltage(low, board.gnd), Some(0.0));
        assert_eq!(nets.voltage(high, low), Some(3.3));
    }

    /// A driver connects its net to one of its rails. Without rails
    /// there is nothing to connect it to, as for a part on a board whose
    /// supply pins are left open.
    #[test]
    fn a_driver_without_rails_that_drives_is_reported_and_gives_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        let driver = nets.driver_add(net, BENCH, Electrical::PLACEHOLDER);
        assert_eq!(nets.unpowered_take(), None, "not driving yet");
        nets.drive(driver, Drive::High, Time::from_ns(5));
        let unpowered = Unpowered { net, time: Time::from_ns(5), component: BENCH };
        assert_eq!(nets.unpowered_take(), Some(unpowered));
        assert_eq!(nets.unpowered_take(), None);
        assert_eq!(nets.voltage(net, board.gnd), None);
        nets.drive(driver, Drive::Low, Time::from_ns(6));
        assert_eq!(nets.unpowered_take(), None, "still driving: reported once");
    }

    #[test]
    fn a_driver_with_rails_that_drives_is_not_reported() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        driven(&mut nets, board, Drive::High);
        driven(&mut nets, board, Drive::PullUp);
        assert_eq!(nets.unpowered_take(), None);
    }

    /// A component's drivers are on the rails it has when they are added,
    /// unless they are given others.
    #[test]
    fn a_driver_is_on_the_rails_of_its_component() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        nets.source_add(board.vcc, board.gnd, 5.0);
        nets.source_add(other.vcc, other.gnd, 3.3);
        assert_eq!(nets.rails(BENCH), None);
        nets.rails_set(BENCH, board);
        assert_eq!(nets.rails(BENCH), Some(board));
        let [own, given] = ["own", "given"].map(|name| nets.add(name));
        let drivers = [
            nets.driver_add(own, BENCH, Electrical::PLACEHOLDER),
            nets.driver_add_on(given, BENCH, other, Electrical::PLACEHOLDER),
        ];
        for driver in drivers {
            nets.drive(driver, Drive::High, Time::ZERO);
        }
        assert_eq!(nets.unpowered_take(), None);
        assert_eq!(nets.voltage(own, board.gnd), Some(5.0));
        assert_eq!(nets.voltage(given, other.gnd), Some(3.3));
    }

    /// Rails are two nets. Nothing says how far one is above the other
    /// until a source does.
    #[test]
    fn rails_have_no_voltage_between_them_until_a_source_holds_one() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let high = driven(&mut nets, board, Drive::High);
        assert_eq!(nets.voltage(high, board.vcc), Some(0.0));
        assert_eq!(nets.voltage(high, board.gnd), None);
        nets.source_add(board.vcc, board.gnd, 5.0);
        assert_eq!(nets.voltage(high, board.gnd), Some(5.0));
    }

    #[test]
    fn a_net_that_nothing_drives_has_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let floating = driven(&mut nets, board, Drive::HighZ);
        assert_eq!(nets.voltage(floating, board.gnd), None);
        assert_eq!(nets.voltage(floating, floating), Some(0.0), "but none against itself");
    }

    /// Two circuits that nothing connects are isolated: each has its
    /// voltages, and there is none from one to the other.
    #[test]
    fn nets_of_circuits_that_nothing_connects_have_no_voltage_against_each_other() {
        let mut nets = Nets::new();
        let (mains, battery) = (rails(&mut nets, "mains"), rails(&mut nets, "battery"));
        nets.source_add(mains.vcc, mains.gnd, 5.0);
        nets.source_add(battery.vcc, battery.gnd, 3.0);
        let net = driven(&mut nets, battery, Drive::High);
        assert_eq!(nets.voltage(net, battery.gnd), Some(3.0));
        assert_eq!(nets.voltage(net, mains.gnd), None);
        assert_eq!(nets.voltage(battery.gnd, mains.gnd), None);
    }

    /// One connection between two circuits carries no current: it is no
    /// short, and it gives them voltages against each other.
    #[test]
    fn a_net_driven_from_two_circuits_that_nothing_else_connects_joins_them() {
        let mut nets = Nets::new();
        let (mains, battery) = (rails(&mut nets, "mains"), rails(&mut nets, "battery"));
        nets.source_add(mains.vcc, mains.gnd, 5.0);
        nets.source_add(battery.vcc, battery.gnd, 3.0);
        let net = driven(&mut nets, mains, Drive::High);
        let driver = nets.driver_add_on(net, BENCH, battery, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::Low, Time::ZERO);
        assert_eq!(nets.voltage(battery.gnd, mains.gnd), Some(5.0));
        assert_eq!(nets.voltage(battery.vcc, mains.gnd), Some(8.0));
    }

    /// A rail that a driver drives to a level nobody knows is at a voltage
    /// nobody knows, whatever else drives it.
    #[test]
    fn a_rail_driven_to_an_unknown_level_has_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let switched = Rails { vcc: nets.add("SWITCHED"), gnd: board.gnd };
        let part = nets.add("PART");
        driven_through(&mut nets, part, switched, Drive::HighZ);
        driven_through(&mut nets, switched.vcc, board, Drive::High);
        assert_eq!(nets.voltage(switched.vcc, board.gnd), Some(5.0));
        driven_through(&mut nets, switched.vcc, board, Drive::Unknown);
        assert_eq!(nets.voltage(switched.vcc, board.gnd), None);
    }

    /// A driver driving [`Drive::Unknown`] connects its net to a net nobody
    /// knows, so a net that it drives, and that drivers from two circuits
    /// force, does not join them.
    #[test]
    fn a_net_driven_from_two_circuits_and_unknown_does_not_join_them() {
        let mut nets = Nets::new();
        let (mains, battery) = (rails(&mut nets, "mains"), rails(&mut nets, "battery"));
        nets.source_add(mains.vcc, mains.gnd, 5.0);
        nets.source_add(battery.vcc, battery.gnd, 3.0);
        let net = driven(&mut nets, mains, Drive::High);
        driven_through(&mut nets, net, battery, Drive::Low);
        driven_through(&mut nets, net, mains, Drive::Unknown);
        assert_eq!(nets.voltage(battery.gnd, mains.gnd), None);
    }

    /// A net that is a driver's GND rail is not a leaf, though no source
    /// holds it: an output that switches a part's GND puts it at its own
    /// GND, and the part's low output with it. The part's net is added
    /// first, so that it is placed before the rail.
    #[test]
    fn an_output_low_is_at_a_gnd_rail_that_another_output_drives_low() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let pin = nets.add("PIN");
        let switched = Rails { vcc: board.vcc, gnd: nets.add("SWITCHED GND") };
        driven_through(&mut nets, pin, switched, Drive::Low);
        driven_through(&mut nets, switched.gnd, board, Drive::Low);
        assert_eq!(nets.voltage(pin, board.gnd), Some(0.0));
    }

    /// A change of a driver of a net that is a rail reads every input
    /// again, not only those on that net: an output that lets go of a
    /// part's GND leaves the part's low output with no voltage against the
    /// board.
    #[test]
    fn inputs_read_again_when_a_driver_of_a_rail_changes() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let pin = nets.add("PIN");
        let switched = Rails { vcc: board.vcc, gnd: nets.add("SWITCHED GND") };
        driven_through(&mut nets, pin, switched, Drive::Low);
        let switch = driven_through(&mut nets, switched.gnd, board, Drive::Low);
        let input = nets.input_add(pin, board, CMOS.to_vec(), Time::ZERO);
        assert_eq!(nets.reading(input), Level::Low);
        nets.drive(switch, Drive::HighZ, Time::from_ns(10));
        assert_eq!(nets.reading(input), Level::Floating);
    }

    /// A net that is a rail and that only pulls drive is at the voltage of
    /// the net they pull it to, if they all pull it to one, and has none
    /// against the others if they do not.
    #[test]
    fn a_rail_that_only_pulls_drive_is_at_the_net_they_all_pull_it_to() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let part = Rails { vcc: nets.add("PART VCC"), gnd: board.gnd };
        let pin = driven(&mut nets, part, Drive::High);
        drive_through(&mut nets, part.vcc, board, ohms(10_000.0), Drive::PullUp);
        assert_eq!(nets.voltage(pin, board.gnd), Some(5.0));
        drive_through(&mut nets, part.vcc, board, ohms(10_000.0), Drive::PullDown);
        assert_eq!(nets.voltage(pin, board.gnd), None);
    }

    /// A pin tied to one of its rails reads as that rail, whatever the pull on
    /// it, and the pull does not change the voltage between the rails.
    #[test]
    fn a_pin_tied_to_a_rail_reads_as_the_rail_whatever_its_pull() {
        for volts in [None, Some(3.3)] {
            for drive in [Drive::HighZ, Drive::PullDown, Drive::PullUp] {
                let mut nets = Nets::new();
                let board = rails(&mut nets, "board");
                if let Some(volts) = volts {
                    nets.source_add(board.vcc, board.gnd, volts);
                }
                for (net, level) in [(board.vcc, Level::High), (board.gnd, Level::Low)] {
                    let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
                    drive_through(&mut nets, net, board, ohms(50_000.0), drive);
                    assert_eq!(nets.reading(input), level, "{volts:?} {drive:?}");
                    assert_eq!(nets.voltage(board.vcc, board.gnd), volts, "{drive:?}");
                }
            }
        }
    }

    /// A pull of one component on the supply of another does not change the
    /// voltage that a source holds there.
    #[test]
    fn a_pull_does_not_change_the_voltage_that_a_source_holds() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 3.3);
        let other = Rails { vcc: nets.add("5V"), gnd: board.gnd };
        nets.source_add(other.vcc, other.gnd, 5.0);
        drive_through(&mut nets, other.vcc, board, ohms(50_000.0), Drive::PullDown);
        assert_eq!(nets.voltage(other.vcc, board.gnd), Some(5.0));
        assert_eq!(nets.voltage(board.vcc, board.gnd), Some(3.3));
        assert_eq!(nets.read(other.vcc, board, &CMOS), Level::High);
    }

    /// A net that no driver drives is at the voltage that a source holds it
    /// at, and floats if the source is not connected to the input's rails.
    #[test]
    fn a_net_that_only_a_source_holds_reads_by_its_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 3.3);
        let apart = rails(&mut nets, "apart");
        nets.source_add(apart.vcc, apart.gnd, 5.0);
        for (volts, level) in [(5.0, Level::High), (1.5, Level::Unknown), (0.2, Level::Low)] {
            let net = nets.add(format!("{volts} V"));
            nets.source_add(net, board.gnd, volts);
            assert_eq!(nets.read(net, board, &CMOS), level, "{volts}");
        }
        assert_eq!(nets.read(apart.vcc, board, &CMOS), Level::Floating);
    }

    /// A driver of `net` on `rails` with `electricals`, driving `drive`.
    fn drive_through(
        nets: &mut Nets,
        net: NetId,
        rails: Rails,
        electricals: impl Into<Electricals>,
        drive: Drive,
    ) -> DriverId {
        let driver = nets.driver_add_on(net, BENCH, rails, electricals);
        nets.drive(driver, drive, Time::ZERO);
        driver
    }

    /// Electrical of `ohms` for every drive.
    fn ohms(ohms: f64) -> Electrical {
        Electrical {
            low: ohms,
            high: ohms,
            pull_down: ohms,
            pull_up: ohms,
            ..Electrical::PLACEHOLDER
        }
    }

    /// Whether two voltages are the same but for rounding.
    fn near(volts: Option<f64>, expected: f64) -> bool {
        volts.is_some_and(|volts| (volts - expected).abs() < 1e-12)
    }

    /// A pull puts its net at its rail's voltage. A driver that forces the
    /// net through a lower resistance puts it at the voltage of the
    /// divider the two form, near its own rail.
    #[test]
    fn a_pull_puts_its_net_at_its_rails_voltage_and_loads_a_driver_that_forces_it() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        drive_through(&mut nets, net, board, ohms(10_000.0), Drive::PullUp);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
        let driver = drive_through(&mut nets, net, board, ohms(50.0), Drive::Low);
        assert!(near(nets.voltage(net, board.gnd), 5.0 * 50.0 / 10_050.0));
        nets.drive(driver, Drive::HighZ, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
    }

    /// A pull-up and a pull-down form a divider: a device's 1.5 kΩ pull-up
    /// holds D+ well above a host's 15 kΩ pull-down, and a 1.6 kΩ pull-down
    /// leaves it half-way, between the thresholds of an input.
    ///
    /// USB 2.0 section 7.1.5.1: the device's pull-up and the host's
    /// pull-down on D+.
    #[test]
    fn opposing_pulls_put_their_net_at_the_voltage_of_their_divider() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 3.3);
        let net = nets.add("D+");
        drive_through(&mut nets, net, board, ohms(1_500.0), Drive::PullUp);
        let host = drive_through(&mut nets, net, board, ohms(15_000.0), Drive::PullDown);
        assert_eq!(nets.level(net), Level::Unknown, "the level depends on the reader");
        assert!(near(nets.voltage(net, board.gnd), 3.3 * 15_000.0 / 16_500.0));
        assert_eq!(nets.read(net, board, &CMOS), Level::High);

        nets.drive(host, Drive::HighZ, Time::ZERO);
        drive_through(&mut nets, net, board, ohms(1_600.0), Drive::PullDown);
        assert!(near(nets.voltage(net, board.gnd), 3.3 * 1_600.0 / 3_100.0));
        assert_eq!(nets.read(net, board, &CMOS), Level::Unknown);
    }

    /// Two drivers that force a net both ways from one pair of rails put it
    /// at the voltage of their divider: a conflict, but the rails keep
    /// their voltage.
    #[test]
    fn a_net_forced_both_ways_is_at_the_voltage_of_the_divider_of_its_drivers() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        drive_through(&mut nets, net, board, ohms(30.0), Drive::High);
        let driver = drive_through(&mut nets, net, board, ohms(20.0), Drive::Low);
        assert_eq!(nets.level(net), Level::Conflict);
        assert!(near(nets.voltage(net, board.gnd), 2.0));
        assert_eq!(nets.voltage(board.vcc, board.gnd), Some(5.0));
        assert_eq!(nets.read(net, board, &CMOS), Level::Conflict);
        nets.drive(driver, Drive::HighZ, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
    }

    /// Drivers that drive a net high from two supplies put it at the
    /// voltage of their divider, between the two.
    #[test]
    fn a_net_driven_high_from_two_supplies_is_at_the_voltage_of_their_divider() {
        let mut nets = Nets::new();
        let (five, three) = (rails(&mut nets, "5 V"), rails(&mut nets, "3.3 V"));
        let gnd = five.gnd;
        nets.source_add(five.vcc, gnd, 5.0);
        nets.source_add(three.vcc, gnd, 3.3);
        let three = Rails { gnd, ..three };
        let net = nets.add("NET");
        drive_through(&mut nets, net, five, ohms(25.0), Drive::High);
        assert_eq!(nets.voltage(net, gnd), Some(5.0));
        drive_through(&mut nets, net, three, ohms(25.0), Drive::High);
        assert!(near(nets.voltage(net, gnd), 4.15));
    }

    /// Each kind of drive goes through its own resistance.
    #[test]
    fn each_drive_goes_through_its_own_resistance() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        let electrical = Electrical {
            low: 10.0,
            high: 20.0,
            pull_down: 30.0,
            pull_up: 40.0,
            ..Electrical::PLACEHOLDER
        };
        let driver = drive_through(&mut nets, net, board, electrical, Drive::HighZ);
        drive_through(&mut nets, net, board, ohms(100.0), Drive::PullUp);
        let expected = [
            (Drive::Low, 5.0 * 10.0 / 110.0),
            (Drive::High, 5.0),
            (Drive::PullDown, 5.0 * 30.0 / 130.0),
            (Drive::PullUp, 5.0),
        ];
        for (drive, volts) in expected {
            nets.drive(driver, drive, Time::ZERO);
            assert!(near(nets.voltage(net, board.gnd), volts), "{drive:?}");
        }
        assert_eq!(electrical.resistance(Drive::HighZ), None);
        assert_eq!(electrical.resistance(Drive::Unknown), None);
    }

    /// 100 Ω below 3 V, 70 Ω from there, and 50 Ω from 5 V.
    fn stronger_with_supply() -> Electricals {
        Electricals::by_supply([(2.0, ohms(100.0)), (3.0, ohms(70.0)), (5.0, ohms(50.0))])
    }

    #[test]
    fn a_driver_has_the_resistance_of_the_highest_supply_that_its_own_reaches() {
        let rows = stronger_with_supply();
        for (supply, low) in [(2.0, 100.0), (2.9, 100.0), (3.0, 70.0), (4.9, 70.0), (5.5, 50.0)] {
            assert_eq!(rows.at(supply).low, low, "{supply} V");
        }
        assert_eq!(rows.at(0.0).low, 100.0, "the lowest applies below its own supply");
    }

    /// The output, on the net against a pull-up of 1 kΩ, follows its supply
    /// though it is not driven again, and so do an input that reads it and the
    /// potentials that a change of the net alone updates.
    #[test]
    fn a_driver_follows_its_supply_as_it_changes() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let supply = nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        drive_through(&mut nets, net, board, ohms(1_000.0), Drive::PullUp);
        let output = drive_through(&mut nets, net, board, stronger_with_supply(), Drive::Low);
        // The output is at 0.238 V, 0.262 V and 0.164 V in turn.
        let part = nets.crossing_add(net, board.gnd, 0.24, Time::ZERO);
        for (at, volts, low, level) in [
            (10, 5.0, 50.0, Level::Low),
            (20, 4.0, 70.0, Level::High),
            (30, 1.8, 100.0, Level::Low),
            (40, 5.0, 50.0, Level::Low),
        ] {
            nets.source_set(supply, volts, Time::from_ns(at));
            for again in [Drive::Low, Drive::HighZ, Drive::Low] {
                nets.drive(output, again, Time::from_ns(at));
            }
            assert!(near(nets.voltage(net, board.gnd), volts * low / (1_000.0 + low)), "{volts}");
            assert_eq!(nets.reading(part), level, "{volts}");
        }
    }

    /// Without a source nothing says what the supply is, and the row of the
    /// lowest applies.
    #[test]
    fn a_driver_whose_supply_is_not_known_has_the_resistance_of_the_lowest() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        nets.source_add(other.vcc, board.gnd, 5.0);
        let other = Rails { gnd: board.gnd, ..other };
        let net = nets.add("NET");
        drive_through(&mut nets, net, board, stronger_with_supply(), Drive::Low);
        drive_through(&mut nets, net, other, ohms(900.0), Drive::PullUp);
        assert!(near(nets.voltage(net, board.gnd), 0.5));
    }

    #[test]
    #[should_panic(expected = "characteristics from 3 V after those from 5 V")]
    fn characteristics_whose_supplies_do_not_rise_are_refused() {
        let _ = Electricals::by_supply([(5.0, ohms(50.0)), (3.0, ohms(70.0))]);
    }

    /// Drivers alike, on the same rails with the same resistances, that
    /// force a net and let go of it one by one force it until the last
    /// lets go.
    #[test]
    fn drivers_alike_that_let_go_one_by_one_force_their_net_until_the_last_does() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        drive_through(&mut nets, net, board, ohms(10_000.0), Drive::PullDown);
        let first = drive_through(&mut nets, net, board, ohms(25.0), Drive::High);
        let second = drive_through(&mut nets, net, board, ohms(25.0), Drive::High);
        nets.drive(first, Drive::HighZ, Time::from_ns(10));
        assert!(near(nets.voltage(net, board.gnd), 5.0 * 10_000.0 / 10_025.0));
        nets.drive(second, Drive::HighZ, Time::from_ns(20));
        assert_eq!(nets.voltage(net, board.gnd), Some(0.0));
    }

    /// Each of several pulls to one rail counts in the divider by its own
    /// resistance: a 10 kΩ pull-up against pull-downs of 10 kΩ and 20 kΩ
    /// leaves 2 V of 5 V.
    #[test]
    fn several_pulls_to_one_rail_each_count_in_the_divider() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        drive_through(&mut nets, net, board, ohms(10_000.0), Drive::PullUp);
        drive_through(&mut nets, net, board, ohms(10_000.0), Drive::PullDown);
        drive_through(&mut nets, net, board, ohms(20_000.0), Drive::PullDown);
        assert!(near(nets.voltage(net, board.gnd), 2.0));
    }

    /// Without a source between a chip's rails nothing says how much a
    /// pull loads an output, and a low output with a pull-up is at its GND.
    #[test]
    fn without_a_source_a_forced_net_is_at_its_forcing_drivers_rail() {
        let mut nets = Nets::new();
        let chip = rails(&mut nets, "chip");
        let net = nets.add("NET");
        drive_through(&mut nets, net, chip, ohms(30_000.0), Drive::PullUp);
        drive_through(&mut nets, net, chip, ohms(25.0), Drive::Low);
        assert_eq!(nets.voltage(net, chip.gnd), Some(0.0));
        assert_eq!(nets.read(net, chip, &CMOS), Level::Low);
    }

    /// A driver's resistances are positive numbers of ohms.
    #[test]
    #[should_panic(expected = "a driver's resistances are positive numbers of ohms")]
    fn a_driver_without_a_resistance_is_refused() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let net = nets.add("NET");
        nets.driver_add_on(net, BENCH, board, Electrical { low: 0.0, ..ohms(1.0) });
    }

    #[test]
    fn a_net_with_a_driver_driving_unknown_has_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::High);
        let driver = nets.driver_add_on(net, BENCH, board, Electrical::PLACEHOLDER);
        nets.drive(driver, Drive::Unknown, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), None);
    }

    /// Two ways around a loop add up different sources, and each sum is
    /// rounded: 1.1 + 2.2 is not 3.3 in binary.
    #[test]
    fn sums_of_sources_that_differ_only_by_rounding_agree() {
        let mut nets = Nets::new();
        let [gnd, middle, top] = ["GND", "MIDDLE", "TOP"].map(|name| nets.add(name));
        nets.source_add(middle, gnd, 1.1);
        nets.source_add(top, middle, 2.2);
        nets.source_add(top, gnd, 3.3);
        assert!(nets.voltage(top, gnd).is_some());
    }

    #[test]
    fn a_source_that_is_changed_changes_the_voltages_it_holds() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let source = nets.source_add(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::High);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
        nets.source_set(source, 3.3, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(3.3));
    }

    /// A net between two equal pulls on 5 V rails, at 2.5 V.
    fn half_way(nets: &mut Nets) -> (Rails, NetId) {
        let board = rails(nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        drive_through(nets, net, board, ohms(10_000.0), Drive::PullUp);
        drive_through(nets, net, board, ohms(10_000.0), Drive::PullDown);
        (board, net)
    }

    /// A disabled input reads low whatever its net does, and what the net has
    /// become once it is enabled again. Both are changes of the net, but not
    /// where the reading stays.
    #[test]
    fn a_gated_input_reads_low_while_it_is_disabled() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        let output = driven_through(&mut nets, net, board, Drive::High);
        let ns = Time::from_ns;
        let input = nets.input_add_gated(net, board, CMOS.to_vec(), Time::ZERO);
        let plain = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        let changes = nets.changes(net);
        nets.input_enable(input, false, ns(10));
        assert_eq!((nets.is_input_enabled(input), nets.is_input_enabled(plain)), (false, true));
        assert_eq!([input, plain].map(|input| nets.reading(input)), [Level::Low, Level::High]);
        assert_eq!(nets.changes(net), changes + 1);
        nets.drive(output, Drive::Low, ns(20));
        let changes = nets.changes(net);
        nets.input_enable(input, true, ns(30));
        nets.input_enable(input, false, ns(40));
        assert_eq!(nets.changes(net), changes, "low either way");
        nets.drive(output, Drive::High, ns(50));
        nets.input_enable(input, true, ns(60));
        let expected = [(ns(0), Level::High), (ns(10), Level::Low), (ns(60), Level::High)];
        assert_eq!(nets.readings(input), expected);
    }

    /// Each gated input has an owner of its own, even on one net.
    #[test]
    fn disabling_a_gated_input_leaves_another_like_it_enabled() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        driven_through(&mut nets, net, board, Drive::High);
        let [one, other] =
            std::array::from_fn(|_| nets.input_add_gated(net, board, CMOS.to_vec(), Time::ZERO));
        nets.input_enable(one, false, Time::from_ns(10));
        assert_eq!([one, other].map(|input| nets.reading(input)), [Level::Low, Level::High]);
    }

    /// A disabled input on a net that carries a clock has no edges.
    #[test]
    fn a_disabled_input_does_not_read_a_clock() {
        use super::super::{Square, Wave};
        use crate::units::Frequency;
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        let square = Square::new(Frequency::from_hz(1_000_000), Time::ZERO);
        driven_through(&mut nets, net, board, Drive::Clock(square));
        let input = nets.input_add_gated(net, board, CMOS.to_vec(), Time::ZERO);
        assert!(nets.reading_wave(input).clock().is_some());
        nets.input_enable(input, false, Time::from_us(10));
        assert_eq!(nets.reading_wave(input), Wave::Steady(Level::Low));
        nets.input_enable(input, true, Time::from_us(20));
        assert!(nets.reading_wave(input).clock().is_some());
    }

    /// A switched input reads by the set of thresholds it is switched to, from
    /// then on, and leaves another like it on the net as it was.
    #[test]
    fn a_switched_input_reads_by_the_thresholds_it_is_switched_to() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        let above = |of_supply| Threshold { of_supply, volts: 0.0 };
        let set = |low, high| Thresholds { low: above(low), high: above(high) }.always().to_vec();
        // The net is at half the supply.
        let sets = vec![set(0.6, 0.7), set(0.3, 0.4), set(0.4, 0.6)];
        let [one, other] =
            std::array::from_fn(|_| nets.input_add_switched(net, board, sets.clone(), Time::ZERO));
        assert_ne!(one, other);
        let ns = Time::from_ns;
        let changes = nets.changes(net);
        nets.input_switch(one, 1, ns(10));
        nets.input_switch(one, 2, ns(20));
        assert_eq!(nets.changes(net), changes + 2);
        assert_eq!([one, other].map(|input| nets.input_position(input)), [2, 0]);
        let expected = [(ns(0), Level::Low), (ns(10), Level::High), (ns(20), Level::Unknown)];
        assert_eq!(nets.readings(one), expected);
        assert_eq!(nets.readings(other), [(ns(0), Level::Low)]);
    }

    #[test]
    #[should_panic(expected = "only an input that was registered as switched")]
    fn an_input_that_others_may_share_cannot_be_switched() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        nets.input_switch(input, 0, Time::ZERO);
    }

    #[test]
    #[should_panic(expected = "only an input that was registered as gated")]
    fn an_input_that_others_may_share_cannot_be_disabled() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        nets.input_enable(input, false, Time::ZERO);
    }

    /// A comparator that a multiplexer moves away leaves the other inputs on
    /// its net reading it.
    #[test]
    fn a_comparator_aimed_elsewhere_leaves_the_other_inputs_on_its_net() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        let input = nets.input_add(net, board, CMOS.to_vec(), Time::ZERO);
        let crossing = nets.crossing_add_movable(net, board.gnd, 1.0, Time::ZERO);
        nets.crossing_aim(crossing, board.vcc, board.gnd, 1.0, Time::from_ns(10));
        let output = driven_through(&mut nets, net, board, Drive::HighZ);
        nets.drive(output, Drive::High, Time::from_ns(20));
        assert_eq!(nets.reading(input), Level::High);
    }

    /// A comparator aimed at another net reads again when the net it is now
    /// compared against moves: 2.5 V above 1 V, then below 5 V.
    #[test]
    fn a_comparator_aimed_elsewhere_reads_again_when_its_new_reference_moves() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        let reference = nets.add("REFERENCE");
        let low = drive_through(&mut nets, reference, board, ohms(10_000.0), Drive::PullDown);
        drive_through(&mut nets, reference, board, ohms(40_000.0), Drive::PullUp);
        let crossing = nets.crossing_add_movable(board.vcc, board.gnd, 1.0, Time::ZERO);
        nets.crossing_aim(crossing, net, reference, 0.0, Time::from_ns(5));
        assert_eq!(nets.reading(crossing), Level::High);
        nets.drive(low, Drive::HighZ, Time::from_ns(10));
        assert_eq!(nets.reading(crossing), Level::Low);
    }

    /// A comparator that starts to read a clock that runs already is a change
    /// of its net, and of the wave there, as a clock that starts is.
    #[test]
    fn a_comparator_that_starts_to_read_a_running_clock_changes_its_net() {
        use super::super::Square;
        use crate::units::Frequency;
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("CLK");
        let square = Square::new(Frequency::from_mhz(100), Time::ZERO);
        driven_through(&mut nets, net, board, Drive::Clock(square));
        nets.advance(Time::from_ns(12));
        let counts = |nets: &Nets| (nets.changes(net), nets.wave_changes(net));
        let (changes, waves) = counts(&nets);
        nets.crossing_add(net, board.gnd, 2.5, Time::from_ns(12));
        assert_eq!(counts(&nets), (changes + 1, waves + 1));
    }

    #[test]
    fn a_comparator_reads_high_at_or_above_its_voltage_and_low_below_it() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        assert_eq!(nets.crossing(net, board.gnd, 2.4), Level::High);
        assert_eq!(nets.crossing(net, board.gnd, 2.5), Level::High);
        assert_eq!(nets.crossing(net, board.gnd, 2.6), Level::Low);
    }

    #[test]
    fn a_comparator_compares_its_net_against_the_net_it_is_given() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        assert_eq!(nets.crossing(net, board.vcc, -2.6), Level::High);
        assert_eq!(nets.crossing(net, board.vcc, -2.4), Level::Low);
        assert_eq!(nets.crossing(board.vcc, net, 2.5), Level::High);
    }

    /// A net that drivers force both ways has a voltage, which a comparator
    /// reads, though a digital input reads a conflict.
    #[test]
    fn a_comparator_reads_a_net_forced_both_ways_by_the_voltage_of_its_divider() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        drive_through(&mut nets, net, board, ohms(30.0), Drive::High);
        drive_through(&mut nets, net, board, ohms(20.0), Drive::Low);
        assert_eq!(nets.read(net, board, &CMOS), Level::Conflict);
        assert_eq!(nets.crossing(net, board.gnd, 1.9), Level::High);
        assert_eq!(nets.crossing(net, board.gnd, 2.1), Level::Low);
    }

    #[test]
    fn a_comparator_without_a_voltage_to_compare_reads_floating_or_unknown() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let idle = nets.add("IDLE");
        assert_eq!(nets.crossing(idle, board.gnd, 1.0), Level::Floating);
        let elsewhere = rails(&mut nets, "elsewhere");
        nets.source_add(elsewhere.vcc, elsewhere.gnd, 5.0);
        let high = driven(&mut nets, elsewhere, Drive::High);
        assert_eq!(nets.crossing(high, board.gnd, 1.0), Level::Floating);
        let unknown = driven(&mut nets, board, Drive::Unknown);
        assert_eq!(nets.crossing(unknown, board.gnd, 1.0), Level::Unknown);
    }

    #[test]
    fn a_comparator_among_sources_that_disagree_reads_unknown() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        nets.source_add(board.vcc, board.gnd, 3.3);
        let net = driven(&mut nets, board, Drive::High);
        assert_eq!(nets.crossing(net, board.gnd, 1.0), Level::Unknown);
    }

    /// A supply that sags below a comparator's voltage crosses it, as a
    /// brown-out detector sees.
    #[test]
    fn a_registered_comparator_reads_again_when_a_source_changes() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let supply = nets.source_add(board.vcc, board.gnd, 5.0);
        nets.watch(board.vcc);
        let crossing = nets.crossing_add(board.vcc, board.gnd, 4.3, Time::ZERO);
        let changes = nets.changes(board.vcc);
        nets.source_set(supply, 4.0, Time::from_ns(10));
        assert_eq!(
            nets.readings(crossing),
            [(Time::ZERO, Level::High), (Time::from_ns(10), Level::Low)]
        );
        assert_eq!(nets.changes(board.vcc), changes + 1);
        assert_eq!(nets.change_take(), Some(board.vcc));
    }

    /// A comparator reads again when either of its nets moves, and counts
    /// as a change of its own net either way, though only the other net was
    /// driven.
    #[test]
    fn a_registered_comparator_reads_again_when_the_net_it_compares_against_moves() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let (net, reference) = (nets.add("NET"), nets.add("REFERENCE"));
        drive_through(&mut nets, net, board, ohms(10_000.0), Drive::PullUp);
        drive_through(&mut nets, net, board, ohms(10_000.0), Drive::PullDown);
        let low = drive_through(&mut nets, reference, board, ohms(10_000.0), Drive::PullDown);
        drive_through(&mut nets, reference, board, ohms(40_000.0), Drive::PullUp);
        let crossing = nets.crossing_add(net, reference, 0.0, Time::ZERO);
        assert_eq!(nets.reading(crossing), Level::High, "2.5 V above 1 V");
        let changes = nets.changes(net);

        nets.drive(low, Drive::HighZ, Time::from_ns(10));
        assert_eq!(nets.reading(crossing), Level::Low, "2.5 V below 5 V");
        assert_eq!(nets.changes(net), changes + 1);
    }

    /// Batches at one instant leave a comparator one reading, the last, but
    /// each batch that changes the reading counts as a change of its net,
    /// as one that changes a net's level does: see [`Nets::changes`]. The
    /// net stays at 2.5 V, and an output moves what it is compared against.
    #[test]
    fn a_comparator_keeps_the_last_reading_of_an_instant_and_counts_each_change() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        let reference = nets.add("REFERENCE");
        let output = nets.driver_add_on(reference, BENCH, board, Electrical::PLACEHOLDER);
        let crossing = nets.crossing_add(net, reference, 0.0, Time::ZERO);
        let changes = nets.changes(net);

        let at = Time::from_ns(10);
        nets.drive(output, Drive::High, at);
        nets.drive(output, Drive::Low, at);
        assert_eq!(nets.readings(crossing), [(Time::ZERO, Level::Floating), (at, Level::High)]);
        assert_eq!(nets.changes(net), changes + 2);

        nets.drive(output, Drive::High, Time::from_ns(20));
        nets.drive(output, Drive::Low, Time::from_ns(20));
        let readings = [(Time::ZERO, Level::Floating), (at, Level::High)];
        assert_eq!(nets.readings(crossing), readings, "back where it was");
        assert_eq!(nets.changes(net), changes + 4);
    }

    #[test]
    fn a_comparator_like_one_on_its_net_is_that_one() {
        let mut nets = Nets::new();
        let (board, net) = half_way(&mut nets);
        let first = nets.crossing_add(net, board.gnd, 1.0, Time::ZERO);
        assert_eq!(nets.crossing_add(net, board.gnd, 1.0, Time::ZERO), first);
        assert_ne!(nets.crossing_add(net, board.gnd, 2.0, Time::ZERO), first);
        assert_ne!(nets.crossing_add(net, board.vcc, 1.0, Time::ZERO), first);
        assert_ne!(nets.crossing_add(board.gnd, net, 1.0, Time::ZERO), first);
        assert_ne!(nets.input_add(net, board, CMOS.to_vec(), Time::ZERO), first);
    }

    /// Resistances of `ohms` for every drive, and at most `amps`.
    fn rated(ohms: f64, amps: f64) -> Electrical {
        Electrical { max_sink: amps, max_source: amps, ..self::ohms(ohms) }
    }

    /// An output that drives a net high through 25 Ω from rails 5 V apart,
    /// rated for `amps`, into a load of 100 Ω to GND: 4 V, and 40 mA. With
    /// the load's driver, and the source between the rails.
    fn loaded_output(amps: f64) -> (Nets, Rails, NetId, DriverId, SourceId) {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let supply = nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        let output = nets.driver_add_on(net, BENCH, board, rated(25.0, amps));
        nets.push_pull(output, "Y");
        let load = drive_through(&mut nets, net, board, ohms(100.0), Drive::PullDown);
        nets.drive(output, Drive::High, Time::from_ns(10));
        (nets, board, net, load, supply)
    }

    /// Whether `overcurrent` is one of the output `Y` on `net` from `time`,
    /// of `amps` but for rounding.
    fn overcurrent_of(overcurrent: Option<Overcurrent>, net: NetId, time: Time, amps: f64) -> bool {
        overcurrent.is_some_and(|found| {
            (found.net, found.time, found.by, found.component) == (net, time, "Y", BENCH)
                && (found.amps - amps).abs() < 1e-12
        })
    }

    /// A driver that carries more than its maximum current is reported once,
    /// however often the currents are worked out again while it does.
    #[test]
    fn a_driver_that_carries_more_than_its_maximum_current_is_reported_once() {
        let (mut nets, board, net, _, supply) = loaded_output(0.025);
        assert!(near(nets.voltage(net, board.gnd), 4.0));
        nets.settle();
        assert!(overcurrent_of(nets.overcurrent_take(), net, Time::from_ns(10), 0.040));
        assert_eq!(nets.overcurrent_take(), None, "the load draws nothing more");
        nets.settle();
        assert_eq!(nets.overcurrent_take(), None, "it carries on, and is not reported again");
        for ns in [20, 30] {
            nets.source_set(supply, 5.0, Time::from_ns(ns));
            nets.settle();
            assert_eq!(nets.overcurrent_take(), None, "worked out again at {ns} ns");
        }
    }

    #[test]
    fn a_driver_within_its_maximum_current_is_not_reported() {
        let (mut nets, ..) = loaded_output(0.040);
        nets.settle();
        assert_eq!(nets.overcurrent_take(), None);
    }

    /// An overcurrent that ends, and starts again, is reported again, from
    /// when it started again.
    #[test]
    fn an_overcurrent_that_ends_and_starts_again_is_reported_again() {
        let (mut nets, _, net, load, _) = loaded_output(0.025);
        nets.settle();
        assert!(nets.overcurrent_take().is_some());
        nets.drive(load, Drive::HighZ, Time::from_ns(20));
        nets.settle();
        assert_eq!(nets.overcurrent_take(), None);
        nets.drive(load, Drive::PullDown, Time::from_ns(30));
        nets.settle();
        assert!(overcurrent_of(nets.overcurrent_take(), net, Time::from_ns(30), 0.040));
    }

    /// A driver of less than 1 Ω is reported as any other: a switch of
    /// 0.1 Ω, rated for 2 A, into a load of 1.9 Ω from 5 V has 0.25 V
    /// across it, and carries 2.5 A.
    #[test]
    fn a_driver_of_less_than_an_ohm_that_carries_more_than_its_maximum_current_is_reported() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        let switch = nets.driver_add_on(net, BENCH, board, rated(0.1, 2.0));
        nets.push_pull(switch, "Y");
        drive_through(&mut nets, net, board, ohms(1.9), Drive::PullDown);
        nets.drive(switch, Drive::High, Time::from_ns(10));
        nets.settle();
        assert!(overcurrent_of(nets.overcurrent_take(), net, Time::from_ns(10), 2.5));
    }

    /// An overcurrent that ends at an instant when a source changes too,
    /// so that every net's currents are worked out again, ends, and is
    /// reported again when it starts again.
    #[test]
    fn an_overcurrent_that_ends_as_a_source_changes_is_reported_again() {
        let (mut nets, _, net, load, supply) = loaded_output(0.025);
        nets.settle();
        assert!(nets.overcurrent_take().is_some());
        nets.drive(load, Drive::HighZ, Time::from_ns(20));
        nets.source_set(supply, 5.0, Time::from_ns(20));
        nets.settle();
        assert_eq!(nets.overcurrent_take(), None);
        nets.drive(load, Drive::PullDown, Time::from_ns(30));
        nets.settle();
        assert!(overcurrent_of(nets.overcurrent_take(), net, Time::from_ns(30), 0.040));
    }

    /// A supply that rises raises the current, though no driver changed:
    /// at 3 V, the output carries 24 mA into the load, and at 5 V 40 mA.
    #[test]
    fn a_source_that_raises_a_current_past_its_maximum_is_reported() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let supply = nets.source_add(board.vcc, board.gnd, 3.0);
        let net = nets.add("NET");
        let output = nets.driver_add_on(net, BENCH, board, rated(25.0, 0.025));
        nets.push_pull(output, "Y");
        nets.drive(output, Drive::High, Time::ZERO);
        drive_through(&mut nets, net, board, ohms(100.0), Drive::PullDown);
        nets.settle();
        assert_eq!(nets.overcurrent_take(), None);
        nets.source_set(supply, 5.0, Time::from_ns(50));
        nets.settle();
        assert!(overcurrent_of(nets.overcurrent_take(), net, Time::from_ns(50), 0.040));
    }

    /// Two outputs that fight each carry the current of the short between
    /// them: 5 V across 50 Ω, 100 mA.
    #[test]
    fn outputs_that_fight_each_carry_more_than_their_maximum_current() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        let high = drive_through(&mut nets, net, board, rated(25.0, 0.025), Drive::High);
        drive_through(&mut nets, net, board, rated(25.0, 0.025), Drive::Low);
        nets.push_pull(high, "Y");
        nets.drive(high, Drive::HighZ, Time::from_ns(5));
        nets.drive(high, Drive::High, Time::from_ns(10));
        nets.settle();
        let found = [nets.overcurrent_take(), nets.overcurrent_take()];
        assert!(
            found.iter().all(|found| found.is_some_and(|found| (found.amps - 0.1).abs() < 1e-12))
        );
        assert_eq!(found.map(|found| found.unwrap().by), ["Y", "a driver"]);
    }

    /// A driver that carries exactly its maximum current is not reported,
    /// though another on its net is: 5 V across two outputs of 25 Ω is
    /// 100 mA.
    #[test]
    fn a_driver_that_carries_exactly_its_maximum_current_is_not_reported() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        let high = drive_through(&mut nets, net, board, rated(25.0, 0.1), Drive::High);
        drive_through(&mut nets, net, board, rated(25.0, 0.025), Drive::Low);
        nets.push_pull(high, "Y");
        nets.drive(high, Drive::HighZ, Time::from_ns(5));
        nets.drive(high, Drive::High, Time::from_ns(10));
        nets.settle();
        assert_eq!(nets.overcurrent_take().map(|found| found.by), Some("a driver"));
        assert_eq!(nets.overcurrent_take(), None);
    }

    /// 5 V over 25 Ω and a load of 100 Ω is 40 mA, either way.
    #[test]
    fn a_driver_sinks_and_sources_each_up_to_a_maximum_of_its_own() {
        for (drive, load, sink, source) in [
            (Drive::Low, Drive::PullUp, 0.025, 0.060),
            (Drive::High, Drive::PullDown, 0.060, 0.025),
        ] {
            for (max_sink, max_source, over) in [(sink, source, true), (source, sink, false)] {
                let mut nets = Nets::new();
                let board = rails(&mut nets, "board");
                nets.source_add(board.vcc, board.gnd, 5.0);
                let net = nets.add("NET");
                let output = Electrical { max_sink, max_source, ..ohms(25.0) };
                let output = drive_through(&mut nets, net, board, output, drive);
                nets.push_pull(output, "Y");
                drive_through(&mut nets, net, board, ohms(100.0), load);
                nets.settle();
                let found = nets.overcurrent_take();
                assert_eq!(found.is_some(), over, "{drive:?}");
                assert!(!over || overcurrent_of(found, net, Time::ZERO, 0.040), "{drive:?}");
            }
        }
    }

    /// The drivers of a net that is a rail connect it as if through no
    /// resistance, so what they carry is not known, and not reported.
    #[test]
    fn the_currents_of_the_drivers_of_a_rail_are_not_reported() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.source_add(board.vcc, board.gnd, 5.0);
        let rail = nets.add("RAIL");
        let elsewhere = Rails { vcc: rail, gnd: board.gnd };
        let pin = nets.add("PIN");
        nets.driver_add_on(pin, BENCH, elsewhere, Electrical::PLACEHOLDER);
        drive_through(&mut nets, rail, board, rated(25.0, 0.001), Drive::High);
        drive_through(&mut nets, rail, board, ohms(100.0), Drive::PullDown);
        nets.settle();
        assert_eq!(nets.voltage(rail, board.gnd), Some(5.0));
        assert_eq!(nets.overcurrent_take(), None);
    }

    #[test]
    #[should_panic(expected = "a driver's maximum current is a positive number of amperes")]
    fn a_driver_without_a_maximum_current_is_refused() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let net = nets.add("NET");
        nets.driver_add_on(net, BENCH, board, rated(25.0, 0.0));
    }
}
