//! Groups: the nets that resistors join, whose voltages depend on each other.
//!
//! A leaf is a net that no source holds and that is nobody's rail. Leaves that
//! resistors connect form a group, which is solved as a whole whenever a driver
//! on one of them changes. A net that is held is not part of any group: a
//! resistor to it ends there, as its voltage does not depend on the current.

use std::collections::BTreeSet;
use std::sync::OnceLock;

use super::element::Element;
use super::voltage::{Place, Potentials, UNKNOWN as UNKNOWN_DOMAIN, alone};
use super::wave::Half;
use super::{Drive, Level, Net, NetId, Nets, Side, Time, Wave};

/// Leaves that resistors connect, directly or through each other.
#[derive(Default)]
pub(super) struct Group {
    /// In order.
    pub nets: Vec<NetId>,
    /// The resistors between them.
    links: Vec<Link>,
    /// The resistors from them to nets that are held.
    ties: Vec<Tie>,
    /// Whether an element that is not solved is on one of them.
    pub unsolved: bool,
}

/// A resistor between two nets of a group, by their places in it.
struct Link {
    ends: [usize; 2],
    siemens: f64,
}

/// A resistor from the net at place `from` to one that is held.
struct Tie {
    from: usize,
    to: NetId,
    siemens: f64,
}

/// What a net is connected to, for its level: a bit for each.
type Pulls = u8;
const LOW: Pulls = 1;
const HIGH: Pulls = 2;
const UNKNOWN: Pulls = 4;

fn pulls(level: Level) -> Pulls {
    match level {
        Level::Floating => 0,
        Level::Low => LOW,
        Level::High => HIGH,
        Level::Conflict => LOW | HIGH,
        Level::Unknown => UNKNOWN,
    }
}

impl Nets {
    /// Work out the groups of `nets` again, and of every net that was in one
    /// with them or that a resistor connects them to, after an element was
    /// added at `time`, or without one, after a net turned out to be held. The
    /// levels change then, or their last one is put right.
    pub(super) fn regroup(&mut self, nets: &[NetId], time: Option<Time>) {
        let mut freed = BTreeSet::new();
        let mut affected: BTreeSet<NetId> = nets.iter().copied().collect();
        for &net in nets {
            freed.extend(self.groups_at(net));
        }
        for &group in &freed {
            affected.extend(std::mem::take(&mut self.groups[group as usize]).nets);
        }
        for &net in &affected {
            let state = &mut self.nets[net.index()];
            (state.group, state.unsolved_group) = (None, false);
        }
        for &net in &affected {
            let state = &self.nets[net.index()];
            if state.joined > 0 || state.resistors == 0 || state.group.is_some() {
                continue;
            }
            let group = self.group_from(net);
            let index = freed.pop_first().unwrap_or(self.groups.len() as u32);
            for &member in &group.nets {
                let state = &mut self.nets[member.index()];
                (state.group, state.unsolved_group) = (Some(index), group.unsolved);
            }
            match self.groups.get_mut(index as usize) {
                Some(free) => *free = group,
                None => self.groups.push(group),
            }
        }

        let mut waves = Vec::new();
        for &net in &affected {
            match self.nets[net.index()].group {
                None => {
                    self.reclock(net);
                    waves.push((net, self.nets[net.index()].wave()));
                }
                Some(group) if self.groups[group as usize].nets[0] == net => {
                    self.reclock(net);
                    waves.extend(self.group_waves(group));
                }
                Some(_) => {}
            }
        }
        for (net, wave) in waves {
            match time {
                Some(time) => self.wave_change(net, wave, time),
                None => self.put_right(net, wave),
            }
        }
        match time {
            Some(time) => {
                self.recheck.get_or_insert(time);
                self.leaves_place(&affected);
            }
            None => self.invalidate(),
        }
    }

    /// Put the leaves among `nets` where they are after an element on them was
    /// added, with those that resistors connect to them, and have their inputs
    /// read again.
    ///
    /// The other nets stay where they are, as nothing is kept against a leaf.
    /// Working all of them out again for each element had a board take a time
    /// to build that grows with the square of its size.
    fn leaves_place(&mut self, nets: &BTreeSet<NetId>) {
        // A leaf that joins several domains no longer does once it is not
        // solved, or in a group.
        if nets.iter().any(|net| self.nets[net.index()].joins()) {
            self.invalidate();
            return;
        }
        let groups: BTreeSet<u32> =
            nets.iter().filter_map(|net| self.nets[net.index()].group).collect();
        let alone = nets.iter().copied().filter(|net| {
            let state = &self.nets[net.index()];
            state.joined == 0 && state.group.is_none()
        });
        let alone: Vec<NetId> = alone.collect();
        if let Some(mut potentials) = self.potentials.take() {
            for &net in &alone {
                potentials.place(net, &self.nets[net.index()]);
            }
            for &group in &groups {
                potentials.group_place(&self.groups[group as usize], self);
            }
            self.potentials = OnceLock::from(potentials);
        }
        self.reread.add(&alone);
        for group in groups {
            self.reread.add(&self.groups[group as usize].nets);
        }
    }

    /// The groups whose levels depend on `net`: its own, or if it is held,
    /// those that resistors connect it to.
    fn groups_at(&self, net: NetId) -> BTreeSet<u32> {
        let state = &self.nets[net.index()];
        if state.group.is_some() || state.resistors == 0 {
            return state.group.into_iter().collect();
        }
        let resistors = self.resistors_on(net);
        resistors
            .filter_map(|(_, [a, b], _)| self.nets[a.index()].group.or(self.nets[b.index()].group))
            .collect()
    }

    /// The resistors on `net` that are part of a network, with their place
    /// among the elements, their ends and their conductance.
    fn resistors_on(&self, net: NetId) -> impl Iterator<Item = (u32, [NetId; 2], f64)> {
        self.elements_on(net).filter_map(|id| match self.element(id) {
            Element::Resistor { ends, resistance } if self.is_networked(id) => {
                Some((id.0, ends, resistance.as_ohms().recip()))
            }
            _ => None,
        })
    }

    /// The group of the leaf `start`.
    fn group_from(&self, start: NetId) -> Group {
        let mut nets = BTreeSet::from([start]);
        let mut resistors = BTreeSet::new();
        let mut open = vec![start];
        while let Some(net) = open.pop() {
            for (id, ends, _) in self.resistors_on(net) {
                resistors.insert(id);
                for end in ends {
                    if self.nets[end.index()].joined == 0 && nets.insert(end) {
                        open.push(end);
                    }
                }
            }
        }
        let nets: Vec<NetId> = nets.into_iter().collect();
        let unsolved = nets.iter().any(|net| self.nets[net.index()].unsolved > 0);
        let (mut links, mut ties) = (Vec::new(), Vec::new());
        for id in resistors {
            let Element::Resistor { ends: [a, b], resistance } = self.elements[id as usize].element
            else {
                unreachable!("only resistors were collected");
            };
            let siemens = resistance.as_ohms().recip();
            match (nets.binary_search(&a), nets.binary_search(&b)) {
                (Ok(a), Ok(b)) => links.push(Link { ends: [a, b], siemens }),
                (Ok(from), Err(_)) => ties.push(Tie { from, to: b, siemens }),
                (Err(_), Ok(from)) => ties.push(Tie { from, to: a, siemens }),
                (Err(_), Err(_)) => unreachable!("a resistor was found from one of the nets"),
            }
        }
        Group { nets, links, ties, unsolved }
    }

    /// What each net of `group` carries.
    fn group_waves(&self, group: u32) -> Vec<(NetId, Wave)> {
        let nets = &self.groups[group as usize].nets;
        let clock = self.nets[nets[0].index()].clock();
        let high = self.group_levels(group, Half::High);
        let low = clock.map(|_| self.group_levels(group, Half::Low));
        let wave = |index: usize| {
            Wave::of(clock, |half| match (&low, half) {
                (Some(low), Half::Low) => low[index],
                _ => high[index],
            })
        };
        nets.iter().enumerate().map(|(index, &net)| (net, wave(index))).collect()
    }

    /// The level of each net of `group` in `half` of the period of its clock,
    /// if it has one.
    ///
    /// A net that a driver forces is at the level its drivers give it, as
    /// without the resistors. Any other is pulled through them, by what forces
    /// the nets it reaches and by what pulls those on the way. If they pull it
    /// both ways, it is at an unknown level, as with pulls that oppose each
    /// other: its voltage says how it reads.
    fn group_levels(&self, group: u32, half: Half) -> Vec<Level> {
        let Group { nets, links, ties, unsolved } = &self.groups[group as usize];
        let states = || nets.iter().map(|net| &self.nets[net.index()]);
        let levels: Vec<Level> = states().map(|net| net.driven(half)).collect();
        let fixed: Vec<bool> =
            states().map(|net| net.forced() || net.counts.has(Drive::Unknown)).collect();
        if *unsolved || states().any(Net::is_mixed) {
            let level = |&level| if level == Level::Conflict { level } else { Level::Unknown };
            return levels.iter().map(level).collect();
        }
        let mut reach: Vec<Pulls> = levels
            .iter()
            .zip(&fixed)
            .map(|(&level, &fixed)| {
                // Pulls both ways, rather than a level that nobody knows.
                if level == Level::Unknown && !fixed { LOW | HIGH } else { pulls(level) }
            })
            .collect();
        for tie in ties.iter().filter(|tie| !fixed[tie.from]) {
            reach[tie.from] |= pulls(self.nets[tie.to.index()].held_level());
        }
        loop {
            let mut changed = false;
            for &Link { ends: [a, b], .. } in links {
                for (to, from) in [(a, b), (b, a)] {
                    let pulled = reach[to] | reach[from];
                    if !fixed[to] && pulled != reach[to] {
                        reach[to] = pulled;
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        let level = |index: usize| match reach[index] {
            _ if fixed[index] => levels[index],
            0 => Level::Floating,
            LOW => Level::Low,
            HIGH => Level::High,
            _ => Level::Unknown,
        };
        (0..nets.len()).map(level).collect()
    }

    /// Bring the levels of the groups that depend on `net` up to date, after a
    /// driver on it changed at `time`, in the batch being applied.
    pub(super) fn spread(&mut self, net: NetId, time: Time) {
        for group in self.groups_at(net) {
            for (net, wave) in self.group_waves(group) {
                if self.touch(net, time) {
                    self.nets[net.index()].track.note(wave, time);
                }
            }
        }
    }
}

impl Net {
    /// The level of a net that is held, for what a resistor connects to it. One
    /// that no driver gives a level is high if it is only ever a VCC or the
    /// positive end of a source, and low if only a GND or a negative one.
    fn held_level(&self) -> Level {
        // A clock on it is not modelled, so both halves are alike.
        match (self.resolve(Half::High), self.side) {
            (Level::Floating, Side::Vcc) => Level::High,
            (Level::Floating, Side::Gnd) => Level::Low,
            (Level::Floating, _) => Level::Unknown,
            (level, _) => level,
        }
    }
}

/// What holds a net of a group at `volts` above what its domain is kept
/// against, through `siemens`.
#[derive(Clone, Copy)]
struct Hold {
    place: usize,
    domain: u32,
    volts: f64,
    siemens: f64,
}

impl Potentials {
    /// Put the nets of `group` where their drivers and the resistors put them.
    /// Nothing is kept against a leaf, so no other net's voltage depends on
    /// where they are.
    ///
    /// - Where all the nets that they are connected to are in one domain, the
    ///   group is solved in it.
    /// - Where they are not, but those of the drivers that force a net are, it
    ///   is solved with only those drivers, as for a net by itself: see
    ///   [`Potentials::place`].
    /// - Otherwise their voltages are unknown. So they are where a driver
    ///   drives a net to a level that nobody knows, or an element on one is not
    ///   solved: it decides the voltage of the others too.
    pub(super) fn group_place(&mut self, group: &Group, nets: &Nets) {
        // One that is no longer needed is empty.
        let Some(first) = group.nets.first() else { return };
        let clock = nets.nets[first.index()].clock();
        let high = self.group_places(group, nets, Half::High);
        let low = clock.map(|clock| (clock, self.group_places(group, nets, Half::Low)));
        for (index, &net) in group.nets.iter().enumerate() {
            let low = low.as_ref().map(|(clock, low)| (*clock, low[index]));
            self.put(net, high[index], low);
        }
    }

    /// Where the nets of `group` are in `half` of the period of its clock.
    fn group_places(&self, group: &Group, nets: &Nets, half: Half) -> Vec<Place> {
        let states = || group.nets.iter().map(|net| &nets.nets[net.index()]);
        let unknown = || vec![(UNKNOWN_DOMAIN, 0.0); group.nets.len()];
        if group.unsolved || states().any(|net| net.is_mixed() || net.counts.has(Drive::Unknown)) {
            return unknown();
        }
        let hold = |place, (domain, volts), siemens| Hold { place, domain, volts, siemens };
        let mut holds = Vec::new();
        for (place, net) in states().enumerate() {
            let forced = net.drives(half).1.forced(self);
            holds.extend(forced.map(|(to, siemens)| hold(place, to, siemens)));
        }
        let forced = holds.len();
        for (place, net) in states().enumerate() {
            let pulled = net.drives(half).1.pulled(self);
            holds.extend(pulled.map(|(to, siemens)| hold(place, to, siemens)));
        }
        holds.extend(group.ties.iter().map(|tie| hold(tie.from, self.at(tie.to), tie.siemens)));

        let floats = holds.is_empty();
        let in_one = |holds: &[Hold]| holds.iter().all(|hold| hold.domain == holds[0].domain);
        if !in_one(&holds) {
            holds.truncate(forced);
        }
        let Some(&Hold { domain, volts: first, .. }) = holds.first() else {
            return if floats {
                group.nets.iter().copied().map(alone).collect()
            } else {
                unknown()
            };
        };
        if !in_one(&holds) {
            unknown()
        } else if holds.iter().all(|hold| hold.volts == first) {
            // No current flows, so they are all there exactly.
            vec![(domain, first); group.nets.len()]
        } else {
            solve(group, &holds).into_iter().map(|volts| (domain, volts)).collect()
        }
    }
}

/// The voltages of the nets of `group`, which `holds` connect to voltages that
/// are known.
///
/// This takes the nets out one by one, putting resistors between the neighbours
/// of each that do the same (the star-mesh transform, which is Gaussian
/// elimination of Kirchhoff's current law). Conductances are only added,
/// multiplied and divided, never subtracted, so that rounding stays small
/// however far apart the resistances are. A group has a handful of nets, for
/// which a dense matrix is cheap.
fn solve(group: &Group, holds: &[Hold]) -> Vec<f64> {
    let count = group.nets.len();
    // The conductance between each two nets, from each to what is known, and
    // the current that the latter brings in at 0 V.
    let mut between = vec![0.0; count * count];
    let (mut known, mut current) = (vec![0.0; count], vec![0.0; count]);
    for &Link { ends: [a, b], siemens } in &group.links {
        between[a * count + b] += siemens;
        between[b * count + a] += siemens;
    }
    for hold in holds {
        known[hold.place] += hold.siemens;
        current[hold.place] += hold.siemens * hold.volts;
    }
    let mut totals = vec![0.0; count];
    for out in 0..count {
        let row = between[out * count..(out + 1) * count].to_vec();
        let total = known[out] + row[out + 1..].iter().sum::<f64>();
        totals[out] = total;
        for net in out + 1..count {
            if row[net] == 0.0 {
                continue;
            }
            let share = row[net] / total;
            known[net] += share * known[out];
            current[net] += share * current[out];
            for other in out + 1..count {
                if other != net {
                    between[net * count + other] += share * row[other];
                }
            }
        }
    }
    let mut volts = vec![0.0; count];
    for net in (0..count).rev() {
        let row = &between[net * count..(net + 1) * count];
        let from_others: f64 = (net + 1..count).map(|other| row[other] * volts[other]).sum();
        volts[net] = (current[net] + from_others) / totals[net];
    }
    volts
}

#[cfg(test)]
mod tests;
