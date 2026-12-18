//! Voltages between nets, from the sources and the drivers that tie nets
//! together.
//!
//! A voltage is between two nets: no net is 0 V by itself. The nets that
//! sources and drivers connect form a domain, and only within a domain is
//! there a voltage between two nets. A net that nothing connects is a
//! domain of its own.

use super::{Drive, Level, Net, NetId, Nets, Rails, Reread, Time};

/// Voltages that differ by less than this agree.
///
/// Two ways around a loop add up different sources, and each sum is
/// rounded.
const AGREE: f64 = 1e-9;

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

/// An input that [`Nets::add_input`] registered, whose readings the nets
/// keep.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct InputId(u32);

/// A registered input: what it reads, and what it has read since it was
/// registered.
pub(super) struct Input {
    net: NetId,
    rails: Rails,
    thresholds: Vec<(f64, Thresholds)>,
    /// Every reading, with the time it began, oldest first.
    history: Vec<(Time, Level)>,
}

impl Nets {
    /// What an input on `rails` reads `net` as.
    ///
    /// `thresholds` gives the input's thresholds by supply: each pair
    /// applies from its supply voltage up to the next one's, as a
    /// datasheet gives them for ranges of VCC.
    ///
    /// A net that is not driven low or high reads as its level: floating,
    /// or unknown. One that is reads by its voltage against the input's
    /// own rails, whoever drives it:
    ///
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
    /// is a net among sources and drivers that disagree.
    pub fn read(&self, net: NetId, rails: Rails, thresholds: &[(f64, Thresholds)]) -> Level {
        let level = self.level(net);
        if !matches!(level, Level::Low | Level::High) {
            return level;
        }
        let potentials = self.potentials.get_or_init(|| Potentials::of(self));
        if potentials.apart(net, rails.gnd) && potentials.apart(net, rails.vcc) {
            return Level::Floating;
        }
        let above = potentials.between(net, rails.gnd);
        match (potentials.between(rails.vcc, rails.gnd), above) {
            (Some(supply), Some(above)) => {
                let applies = thresholds.iter().rev().find(|&&(from, _)| from <= supply + AGREE);
                match applies {
                    Some((_, thresholds)) if above <= thresholds.low.at(supply) + AGREE => {
                        Level::Low
                    }
                    Some((_, thresholds)) if above >= thresholds.high.at(supply) - AGREE => {
                        Level::High
                    }
                    _ => Level::Unknown,
                }
            }
            (None, Some(0.0)) => Level::Low,
            (None, _) if potentials.between(rails.vcc, net) == Some(0.0) => Level::High,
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
    pub fn add_input(
        &mut self,
        net: NetId,
        rails: Rails,
        thresholds: Vec<(f64, Thresholds)>,
        time: Time,
    ) -> InputId {
        let same = self.nets[net.0 as usize].inputs.iter().find(|&&index| {
            let input = &self.inputs[index as usize];
            input.rails == rails && input.thresholds == thresholds
        });
        if let Some(&index) = same {
            return InputId(index);
        }
        let reading = self.read(net, rails, &thresholds);
        let index = self.inputs.len() as u32;
        self.inputs.push(Input { net, rails, thresholds, history: vec![(time, reading)] });
        self.nets[net.0 as usize].inputs.push(index);
        InputId(index)
    }

    /// What `input` reads now.
    pub fn reading(&self, input: InputId) -> Level {
        self.inputs[input.0 as usize].history.last().expect("never empty").1
    }

    /// Every reading of `input`, with the time it began, oldest first,
    /// from when it was registered on.
    pub fn readings(&self, input: InputId) -> &[(Time, Level)] {
        &self.inputs[input.0 as usize].history
    }

    /// The net `input` reads.
    pub fn input_net(&self, input: InputId) -> NetId {
        self.inputs[input.0 as usize].net
    }

    /// What `input` read at `time`. Before it was registered it read
    /// nothing: [`Level::Floating`].
    pub fn reading_at(&self, input: InputId, time: Time) -> Level {
        let history = &self.inputs[input.0 as usize].history;
        // Lookups are almost always near the end.
        history
            .iter()
            .rev()
            .find(|&&(since, _)| since <= time)
            .map_or(Level::Floating, |&(_, level)| level)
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
        let mut inputs = std::mem::take(&mut self.inputs);
        for index in which {
            let input = &mut inputs[index];
            let reading = self.read(input.net, input.rails, &input.thresholds);
            let &(since, before) = input.history.last().expect("never empty");
            if reading == before {
                continue;
            }
            // Batches come in time order on each net, but not across nets:
            // a CPU that runs ahead drives its pins before another
            // component's earlier change arrives. A reading changes with
            // its own net, or with what ties nets to its rails, which go
            // in time order as such changes do.
            assert!(
                time >= since,
                "an input's reading changed at {time}, before its last change at {since}"
            );
            if since == time {
                input.history.pop();
                if input.history.last().is_some_and(|&(_, earlier)| earlier == reading) {
                    self.nets[input.net.0 as usize].changes += 1;
                    continue;
                }
            }
            input.history.push((time, reading));
            let net = &mut self.nets[input.net.0 as usize];
            net.changes += 1;
            if net.watched {
                self.changed.push_back(input.net);
            }
        }
        self.inputs = inputs;
    }
}

impl Net {
    /// The net this net is tied to, if one: `Some(None)` where it is tied
    /// to none, and `None` where it is tied to several.
    pub(super) fn tie(&self) -> Option<Option<NetId>> {
        let mut to = Some(None);
        self.ties(|net| match to {
            Some(None) => to = Some(Some(net)),
            Some(Some(first)) if first != net => to = None,
            _ => {}
        });
        to
    }

    /// Call `tie` with each net this net is tied to: the nets it is at one
    /// voltage with, because its drivers connect it to them.
    ///
    /// A driver that forces the net ties it to one of its rails, if it
    /// has them. Pulls
    /// tie it only where nothing forces it and all pull to one net: no
    /// current flows then, so the net is at that net's voltage whatever
    /// their resistance. Opposing pulls form a divider, which needs their
    /// resistances, and a driver driving [`Drive::Unknown`] ties the net to
    /// a net nobody knows: neither ties it here.
    fn ties(&self, mut tie: impl FnMut(NetId)) {
        let has = |drive| self.counts.has(drive);
        if has(Drive::Unknown) {
            return;
        }
        if has(Drive::Low) || has(Drive::High) {
            self.tied.forced.iter().for_each(|&(to, _)| tie(to));
        } else if let [(to, _)] = self.tied.pulled[..] {
            tie(to);
        }
    }
}

/// The nets that a net's drivers connect it to, each with how many
/// drivers do: those that force the net, and those that pull it. A net may
/// have thousands of drivers, so these are kept as they change rather than
/// counted when asked for.
#[derive(Default)]
pub(super) struct Ties {
    forced: Vec<(NetId, u32)>,
    pulled: Vec<(NetId, u32)>,
}

impl Ties {
    /// Count a driver on `rails` that drives `drive`, or with `remove`,
    /// stop counting it.
    pub(super) fn count(&mut self, drive: Drive, rails: Option<Rails>, remove: bool) {
        let Some(rails) = rails else { return };
        let (list, to) = match drive {
            Drive::Low => (&mut self.forced, rails.gnd),
            Drive::High => (&mut self.forced, rails.vcc),
            Drive::PullDown => (&mut self.pulled, rails.gnd),
            Drive::PullUp => (&mut self.pulled, rails.vcc),
            Drive::HighZ | Drive::Unknown => return,
        };
        // In the order of the nets, so that the voltages, which are summed
        // in the order of the ties, do not depend on the order of changes.
        let at = list.binary_search_by_key(&to, |&(net, _)| net);
        match (at, remove) {
            (Ok(at), true) if list[at].1 == 1 => {
                list.remove(at);
            }
            (Ok(at), true) => list[at].1 -= 1,
            (Ok(at), false) => list[at].1 += 1,
            (Err(at), false) => list.insert(at, (to, 1)),
            (Err(_), true) => unreachable!("a driver is counted before it is removed"),
        }
    }
}

/// The voltage of every net against one net of its domain.
pub(super) struct Potentials {
    /// For each net, by index: the net its domain's voltages are kept
    /// against, which is the domain's first, and its voltage above that
    /// net.
    above: Vec<(u32, f64)>,
    /// For each net that a domain is kept against, by index: whether its
    /// sources and ties disagree around a loop, so that it has no
    /// voltages.
    shorted: Vec<bool>,
}

impl Potentials {
    /// The voltages that the sources and drivers of `nets` give now.
    pub(super) fn of(nets: &Nets) -> Potentials {
        let count = nets.nets.len() as u32;
        let mut above: Vec<(u32, f64)> = (0..count).map(|net| (net, 0.0)).collect();
        let mut disagree = Vec::new();
        // `upper` is `volts` above `lower`.
        let mut join = |upper: NetId, lower: NetId, volts: f64| {
            let (upper_base, upper_above) = base(&mut above, upper.0);
            let (lower_base, lower_above) = base(&mut above, lower.0);
            if upper_base == lower_base {
                if (upper_above - (lower_above + volts)).abs() > AGREE {
                    disagree.push(upper_base);
                }
            } else if upper_base > lower_base {
                above[upper_base as usize] = (lower_base, lower_above + volts - upper_above);
            } else {
                above[lower_base as usize] = (upper_base, upper_above - volts - lower_above);
            }
        };
        for source in &nets.sources {
            join(source.positive, source.negative, source.volts);
        }
        // A leaf tied to one net or none is placed after the rest, so that
        // it is never what a domain is kept against: see `place`.
        let mut leaves = Vec::new();
        for (index, net) in nets.nets.iter().enumerate() {
            let id = NetId(index as u32);
            match net.tie() {
                Some(to) if net.joined == 0 => leaves.push((id, to)),
                _ => net.ties(|to| join(id, to, 0.0)),
            }
        }
        for net in 0..count {
            base(&mut above, net);
        }
        let mut shorted = vec![false; count as usize];
        for net in disagree {
            shorted[above[net as usize].0 as usize] = true;
        }
        let mut potentials = Potentials { above, shorted };
        for (net, to) in leaves {
            potentials.place(net, to);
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

    /// Put the leaf `net` where its one tie, if any, puts it: at the
    /// voltage of `to`, or in a domain of its own. No other net's voltage
    /// depends on a leaf, as nothing else is kept against one.
    pub(super) fn place(&mut self, net: NetId, to: Option<NetId>) {
        self.above[net.0 as usize] = to.map_or((net.0, 0.0), |to| self.above[to.0 as usize]);
        self.shorted[net.0 as usize] = false;
    }

    /// The voltage of `net` above `against`, if they are in one domain
    /// whose sources and ties agree.
    pub(super) fn between(&self, net: NetId, against: NetId) -> Option<f64> {
        let (base, volts) = self.above[net.0 as usize];
        let (against_base, against_volts) = self.above[against.0 as usize];
        (base == against_base && !self.shorted[base as usize]).then_some(volts - against_volts)
    }

    /// Whether `net` and `other` are in two domains: nothing connects
    /// them.
    fn apart(&self, net: NetId, other: NetId) -> bool {
        self.above[net.0 as usize].0 != self.above[other.0 as usize].0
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
    use super::super::{Drive, Level, NetId, Nets, Rails, Threshold, Thresholds, Unpowered};
    use super::Potentials;
    use crate::finding::ComponentId;
    use crate::sim::Time;

    /// The component every driver of these tests belongs to.
    const BENCH: ComponentId = ComponentId(0);

    /// Rails of their own, with nothing between them yet.
    fn rails(nets: &mut Nets, name: &str) -> Rails {
        Rails { vcc: nets.add(format!("{name} VCC")), gnd: nets.add(format!("{name} GND")) }
    }

    /// A net with a driver on `rails` that drives `drive`.
    fn driven(nets: &mut Nets, rails: Rails, drive: Drive) -> NetId {
        let net = nets.add("NET");
        let driver = nets.add_driver_on(net, BENCH, rails);
        nets.drive(driver, drive, Time::ZERO);
        net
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
        nets.add_source(board.vcc, board.gnd, 5.0);
        let other = Rails { vcc: nets.add("other VCC"), gnd: board.gnd };
        nets.add_source(other.vcc, other.gnd, volts);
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
        let supply = nets.add_source(board.vcc, board.gnd, 5.0);
        let other = Rails { vcc: nets.add("3V3"), gnd: board.gnd };
        nets.add_source(other.vcc, other.gnd, 3.3);
        let net = driven(&mut nets, other, Drive::High);
        assert_eq!(nets.read(net, board, &CMOS), Level::Unknown, "3.3 V is below 0.7 of 5 V");
        assert_eq!(nets.read(net, other, &CMOS), Level::High);
        nets.set_source(supply, 3.3, Time::ZERO);
        assert_eq!(nets.read(net, board, &CMOS), Level::High);
    }

    #[test]
    fn a_net_driven_from_rails_that_nothing_connects_to_the_inputs_reads_as_floating() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        nets.add_source(board.vcc, board.gnd, 5.0);
        nets.add_source(other.vcc, other.gnd, 5.0);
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
        nets.add_source(board.vcc, board.gnd, 5.0);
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
        nets.add_source(other.vcc, other.gnd, 2.0);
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
            nets.add_source(board.vcc, board.gnd, supply);
            let other = Rails { vcc: nets.add("other VCC"), gnd: board.gnd };
            let source = nets.add_source(other.vcc, other.gnd, supply / 4.0);
            let net = driven(&mut nets, other, Drive::High);
            assert_eq!(nets.read(net, board, &bands), quarter, "a quarter of {supply} V");
            nets.set_source(source, supply * 2.0 / 3.0, Time::ZERO);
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
        nets.add_source(board.vcc, board.gnd, 5.0);
        let other = Rails { vcc: nets.add("other VCC"), gnd: board.gnd };
        let source = nets.add_source(other.vcc, other.gnd, 5.0);
        let net = nets.add("NET");
        let input = nets.add_input(net, board, CMOS.to_vec(), Time::from_ns(1));
        let driver = nets.add_driver_on(net, BENCH, other);
        nets.drive(driver, Drive::High, Time::from_ns(10));
        nets.set_source(source, 3.3, Time::from_ns(20));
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
        nets.add_source(board.vcc, board.gnd, 5.0);
        let other = Rails { vcc: nets.add("other VCC"), gnd: board.gnd };
        let source = nets.add_source(other.vcc, other.gnd, 5.0);
        let net = nets.add("NET");
        nets.watch(net);
        let input = nets.add_input(net, board, CMOS.to_vec(), Time::ZERO);
        let driver = nets.add_driver_on(net, BENCH, other);
        nets.drive(driver, Drive::High, Time::from_ns(10));
        while nets.take_change().is_some() {}
        let (changes, level) = (nets.changes(net), nets.level(net));

        nets.set_source(source, 3.3, Time::from_ns(20));
        assert_eq!((nets.level(net), nets.reading(input)), (level, Level::Unknown));
        assert_eq!(nets.changes(net), changes + 1);
        assert_eq!(nets.take_change(), Some(net));

        nets.set_source(source, 3.4, Time::from_ns(30));
        assert_eq!(nets.changes(net), changes + 1, "the reading stays unknown");
        assert_eq!(nets.readings(input).len(), 3);
        assert_eq!(nets.input_net(input), net);
    }

    /// What a change of a leaf's drive updates in place is what working
    /// everything out again gives, over random drives of nets of which some
    /// are rails and some are on sources, and nets added on the way.
    #[test]
    fn voltages_updated_in_place_are_those_worked_out_again() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        nets.add_source(board.vcc, board.gnd, 5.0);
        nets.add_source(other.vcc, other.gnd, 3.3);
        let pins: Vec<NetId> = (0..6).map(|pin| nets.add(format!("PIN{pin}"))).collect();
        nets.add_source(pins[5], board.gnd, 1.0);
        let mut drivers = Vec::new();
        for (index, &pin) in pins.iter().enumerate() {
            drivers.push(nets.add_driver_on(pin, BENCH, board));
            drivers.push(nets.add_driver_on(
                pin,
                BENCH,
                if index % 2 == 0 { other } else { board },
            ));
        }
        // Pin 4 is the rail of a driver on pin 3.
        drivers.push(nets.add_driver_on(pins[3], BENCH, Rails { vcc: pins[4], gnd: board.gnd }));
        let drives = [Drive::HighZ, Drive::Low, Drive::High, Drive::PullUp, Drive::Unknown];
        let mut seed = 12345_u64;
        let mut all: Vec<NetId> = nets.ids().collect();
        for step in 0..2000 {
            if step % 97 == 0 {
                // A net added keeps the voltages worked out.
                all.push(nets.add(format!("NEW{step}")));
            }
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            let driver = drivers[(seed >> 33) as usize % drivers.len()];
            let drive = drives[(seed >> 13) as usize % drives.len()];
            nets.drive(driver, drive, Time::from_ns(step));
            if step % 3 == 0 {
                // Fill the cache, so that later changes update it in place.
                nets.voltage(pins[0], board.gnd);
            }
            let fresh = Potentials::of(&nets);
            for &net in &all {
                for &against in &all {
                    let cached = nets.voltage(net, against);
                    assert_eq!(cached, fresh.between(net, against), "step {step}");
                }
            }
        }
    }

    /// A net added after voltages were worked out has voltages too, and
    /// those worked out stay: each chip of a board adds nets as it is built.
    #[test]
    fn a_net_added_after_a_voltage_was_asked_for_has_voltages_too() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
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
        let first = nets.add_input(net, board, CMOS.to_vec(), Time::ZERO);
        assert_eq!(nets.add_input(net, board, CMOS.to_vec(), Time::ZERO), first);
        assert_ne!(nets.add_input(net, other, CMOS.to_vec(), Time::ZERO), first);
        assert_ne!(nets.add_input(net, board, TTL.to_vec(), Time::ZERO), first);
        let elsewhere = nets.add("ELSEWHERE");
        assert_ne!(nets.add_input(elsewhere, board, CMOS.to_vec(), Time::ZERO), first);
    }

    /// Changes at one instant leave one reading, the last.
    #[test]
    fn an_input_keeps_one_reading_for_an_instant() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let net = nets.add("NET");
        let input = nets.add_input(net, board, CMOS.to_vec(), Time::ZERO);
        let driver = nets.add_driver_on(net, BENCH, board);
        let at = Time::from_ns(5);
        nets.drive(driver, Drive::High, at);
        nets.drive(driver, Drive::Low, at);
        nets.drive(driver, Drive::HighZ, at);
        assert_eq!(nets.reading_at(input, at), Level::Floating);
        nets.drive(driver, Drive::High, at);
        assert_eq!(nets.reading_at(input, at), Level::High);
        assert_eq!(nets.reading_at(input, Time::ZERO), Level::Floating);
    }

    #[test]
    fn a_net_among_sources_that_disagree_reads_as_unknown() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        nets.add_source(board.vcc, board.gnd, 3.3);
        let net = driven(&mut nets, board, Drive::High);
        assert_eq!(nets.read(net, board, &TTL), Level::Unknown);
    }

    #[test]
    fn a_source_holds_its_positive_net_above_its_negative_net() {
        let mut nets = Nets::new();
        let Rails { vcc, gnd } = rails(&mut nets, "board");
        nets.add_source(vcc, gnd, 5.0);
        assert_eq!(nets.voltage(vcc, gnd), Some(5.0));
        assert_eq!(nets.voltage(gnd, vcc), Some(-5.0));
        assert_eq!(nets.voltage(vcc, vcc), Some(0.0));
    }

    #[test]
    fn sources_in_a_row_add_up() {
        let mut nets = Nets::new();
        let [gnd, middle, top] = ["GND", "MIDDLE", "TOP"].map(|name| nets.add(name));
        nets.add_source(top, middle, 1.5);
        nets.add_source(middle, gnd, 3.0);
        assert_eq!(nets.voltage(top, gnd), Some(4.5));
        assert_eq!(nets.voltage(middle, top), Some(-1.5));
    }

    #[test]
    fn a_net_driven_high_is_at_its_drivers_vcc_rail_and_one_driven_low_at_its_gnd_rail() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 3.3);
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
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = nets.add("NET");
        let driver = nets.add_driver(net, BENCH);
        assert_eq!(nets.take_unpowered(), None, "not driving yet");
        nets.drive(driver, Drive::High, Time::from_ns(5));
        let unpowered = Unpowered { net, time: Time::from_ns(5), component: BENCH };
        assert_eq!(nets.take_unpowered(), Some(unpowered));
        assert_eq!(nets.take_unpowered(), None);
        assert_eq!(nets.voltage(net, board.gnd), None);
        nets.drive(driver, Drive::Low, Time::from_ns(6));
        assert_eq!(nets.take_unpowered(), None, "still driving: reported once");
    }

    #[test]
    fn a_driver_with_rails_that_drives_is_not_reported() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        driven(&mut nets, board, Drive::High);
        driven(&mut nets, board, Drive::PullUp);
        assert_eq!(nets.take_unpowered(), None);
    }

    /// A component's drivers are on the rails it has when they are added,
    /// unless they are given others.
    #[test]
    fn a_driver_is_on_the_rails_of_its_component() {
        let mut nets = Nets::new();
        let (board, other) = (rails(&mut nets, "board"), rails(&mut nets, "other"));
        nets.add_source(board.vcc, board.gnd, 5.0);
        nets.add_source(other.vcc, other.gnd, 3.3);
        assert_eq!(nets.rails(BENCH), None);
        nets.set_rails(BENCH, board);
        assert_eq!(nets.rails(BENCH), Some(board));
        let [own, given] = ["own", "given"].map(|name| nets.add(name));
        let drivers = [nets.add_driver(own, BENCH), nets.add_driver_on(given, BENCH, other)];
        for driver in drivers {
            nets.drive(driver, Drive::High, Time::ZERO);
        }
        assert_eq!(nets.take_unpowered(), None);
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
        nets.add_source(board.vcc, board.gnd, 5.0);
        assert_eq!(nets.voltage(high, board.gnd), Some(5.0));
    }

    #[test]
    fn a_net_that_nothing_drives_has_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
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
        nets.add_source(mains.vcc, mains.gnd, 5.0);
        nets.add_source(battery.vcc, battery.gnd, 3.0);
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
        nets.add_source(mains.vcc, mains.gnd, 5.0);
        nets.add_source(battery.vcc, battery.gnd, 3.0);
        let net = driven(&mut nets, mains, Drive::High);
        let driver = nets.add_driver_on(net, BENCH, battery);
        nets.drive(driver, Drive::Low, Time::ZERO);
        assert_eq!(nets.voltage(battery.gnd, mains.gnd), Some(5.0));
        assert_eq!(nets.voltage(battery.vcc, mains.gnd), Some(8.0));
    }

    #[test]
    fn a_pull_puts_its_net_at_its_rails_voltage_until_a_driver_forces_the_net() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::PullUp);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
        let driver = nets.add_driver_on(net, BENCH, board);
        nets.drive(driver, Drive::Low, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(0.0));
        nets.drive(driver, Drive::HighZ, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
    }

    /// A pull-up and a pull-down form a divider. Its voltage follows from
    /// their resistances, which a pull does not have.
    #[test]
    fn a_net_with_opposing_pulls_has_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::PullUp);
        let second = nets.add_driver_on(net, BENCH, board);
        nets.drive(second, Drive::PullUp, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0), "two pulls to one net agree");
        nets.drive(second, Drive::PullDown, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), None);
    }

    #[test]
    fn a_net_with_a_driver_driving_unknown_has_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::High);
        let driver = nets.add_driver_on(net, BENCH, board);
        nets.drive(driver, Drive::Unknown, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), None);
    }

    /// A net driven high and low from one pair of rails closes a loop around
    /// their source that does not add up: a short. Nothing in it has a
    /// voltage any more.
    #[test]
    fn nets_whose_sources_and_drivers_disagree_have_no_voltage() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::High);
        let driver = nets.add_driver_on(net, BENCH, board);
        nets.drive(driver, Drive::Low, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), None);
        assert_eq!(nets.voltage(board.vcc, board.gnd), None);
        nets.drive(driver, Drive::HighZ, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0), "and have one again without it");
    }

    #[test]
    fn a_net_driven_high_from_two_supplies_at_different_voltages_has_no_voltage() {
        let mut nets = Nets::new();
        let (five, three) = (rails(&mut nets, "5 V"), rails(&mut nets, "3.3 V"));
        let gnd = five.gnd;
        nets.add_source(five.vcc, gnd, 5.0);
        nets.add_source(three.vcc, gnd, 3.3);
        let three = Rails { gnd, ..three };
        let net = driven(&mut nets, five, Drive::High);
        let driver = nets.add_driver_on(net, BENCH, three);
        assert_eq!(nets.voltage(net, gnd), Some(5.0));
        nets.drive(driver, Drive::High, Time::ZERO);
        assert_eq!(nets.voltage(net, gnd), None);
    }

    /// Two ways around a loop add up different sources, and each sum is
    /// rounded: 1.1 + 2.2 is not 3.3 in binary.
    #[test]
    fn sums_of_sources_that_differ_only_by_rounding_agree() {
        let mut nets = Nets::new();
        let [gnd, middle, top] = ["GND", "MIDDLE", "TOP"].map(|name| nets.add(name));
        nets.add_source(middle, gnd, 1.1);
        nets.add_source(top, middle, 2.2);
        nets.add_source(top, gnd, 3.3);
        assert!(nets.voltage(top, gnd).is_some());
    }

    #[test]
    fn a_source_that_is_changed_changes_the_voltages_it_holds() {
        let mut nets = Nets::new();
        let board = rails(&mut nets, "board");
        let source = nets.add_source(board.vcc, board.gnd, 5.0);
        let net = driven(&mut nets, board, Drive::High);
        assert_eq!(nets.voltage(net, board.gnd), Some(5.0));
        nets.set_source(source, 3.3, Time::ZERO);
        assert_eq!(nets.voltage(net, board.gnd), Some(3.3));
    }
}
