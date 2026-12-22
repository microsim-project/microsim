//! Groups: the nets that resistors join, whose voltages depend on each other.
//!
//! A leaf is a net that no source holds and that is nobody's rail. Leaves that
//! resistors connect form a group, which is solved as a whole whenever a driver
//! on one of them changes. A net that is held is not part of any group: a
//! resistor to it ends there, as its voltage does not depend on the current.

use std::collections::BTreeSet;

use super::element::Element;
use super::voltage::Potentials;
use super::{Drive, Level, Net, NetId, Nets, Reread, Side, Time, resolve};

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

        let mut levels = Vec::new();
        for &net in &affected {
            let state = &self.nets[net.index()];
            match state.group {
                None => levels.push((net, state.resolve())),
                Some(group) if self.groups[group as usize].nets[0] == net => {
                    levels.extend(self.group_levels(group));
                }
                Some(_) => {}
            }
        }
        for (net, level) in levels {
            match time {
                Some(time) => self.change_level(net, level, time),
                None => {
                    self.nets[net.index()].history.last_mut().expect("never empty").1 = level;
                }
            }
        }
        self.potentials.take();
        self.reread = Reread::All;
        if let Some(time) = time {
            self.recheck.get_or_insert(time);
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

    /// The level of each net of `group`.
    ///
    /// A net that a driver forces is at the level its drivers give it, as
    /// without the resistors. Any other is pulled through them, by what forces
    /// the nets it reaches and by what pulls those on the way. If they pull it
    /// both ways, it is at an unknown level, as with pulls that oppose each
    /// other: its voltage says how it reads.
    fn group_levels(&self, group: u32) -> Vec<(NetId, Level)> {
        let Group { nets, links, ties, unsolved } = &self.groups[group as usize];
        let states = || nets.iter().map(|net| &self.nets[net.index()]);
        let levels: Vec<Level> = states().map(|net| resolve(&net.counts)).collect();
        let fixed: Vec<bool> =
            states().map(|net| net.forced() || net.counts.has(Drive::Unknown)).collect();
        if *unsolved {
            let level = |&level| if level == Level::Conflict { level } else { Level::Unknown };
            return nets.iter().copied().zip(levels.iter().map(level)).collect();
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
        nets.iter().copied().enumerate().map(|(index, net)| (net, level(index))).collect()
    }

    /// Bring the levels of the groups that depend on `net` up to date, after a
    /// driver on it changed at `time`, in the batch being applied.
    pub(super) fn spread(&mut self, net: NetId, time: Time) {
        for group in self.groups_at(net) {
            for (net, level) in self.group_levels(group) {
                self.touch(net, time);
                self.nets[net.index()].note(level, time);
            }
        }
    }
}

impl Net {
    /// The level of a net that is held, for what a resistor connects to it. One
    /// that no driver gives a level is high if it is only ever a VCC or the
    /// positive end of a source, and low if only a GND or a negative one.
    fn held_level(&self) -> Level {
        match (self.resolve(), self.side) {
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
    pub(super) fn place_group(&mut self, group: &Group, nets: &Nets) {
        let states = || group.nets.iter().map(|net| &nets.nets[net.index()]);
        if group.unsolved || states().any(|net| net.counts.has(Drive::Unknown)) {
            group.nets.iter().for_each(|&net| self.put_unknown(net));
            return;
        }
        let hold = |place, to: NetId, siemens| {
            let (domain, volts) = self.at(to);
            Hold { place, domain, volts, siemens }
        };
        let mut holds = Vec::new();
        for (place, net) in states().enumerate() {
            holds.extend(net.tied.forced().map(|(to, siemens)| hold(place, to, siemens)));
        }
        let forced = holds.len();
        for (place, net) in states().enumerate() {
            holds.extend(net.tied.pulled().map(|(to, siemens)| hold(place, to, siemens)));
        }
        holds.extend(group.ties.iter().map(|tie| hold(tie.from, tie.to, tie.siemens)));

        let floats = holds.is_empty();
        let in_one = |holds: &[Hold]| holds.iter().all(|hold| hold.domain == holds[0].domain);
        if !in_one(&holds) {
            holds.truncate(forced);
        }
        let Some(&Hold { domain, volts: first, .. }) = holds.first() else {
            for &net in &group.nets {
                if floats { self.put_alone(net) } else { self.put_unknown(net) }
            }
            return;
        };
        if !in_one(&holds) {
            group.nets.iter().for_each(|&net| self.put_unknown(net));
        } else if holds.iter().all(|hold| hold.volts == first) {
            // No current flows, so they are all there exactly.
            group.nets.iter().for_each(|&net| self.put(net, domain, first));
        } else {
            for (&net, volts) in group.nets.iter().zip(solve(group, &holds)) {
                self.put(net, domain, volts);
            }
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
