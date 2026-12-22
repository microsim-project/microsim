//! The inputs TIx of the channels, each its pin or, for TI1 with TI1S set, the
//! XOR of the pins of channels 1 to 3 (RM0490 rev 6 section 17.3.24).
//!
//! The XOR of a pin at an unclear level is unclear too. Pins that change at the
//! same instant change it once, or not at all.

use super::*;

/// A stretch of an input that was one clock, after `from` and up to `to`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Stretch {
    pub(super) wave: Wave,
    pub(super) from: Time,
    pub(super) to: Time,
}

/// An input, and how far its changes are seen.
#[derive(Clone)]
pub(super) struct Line {
    /// The nets that it is the XOR of, and the level of each at its cursor.
    nets: Vec<(NetId, Cursor, Level)>,
}

impl Line {
    /// The input that is the XOR of `nets`, followed from the start.
    pub(super) fn new(nets: &[NetId]) -> Self {
        Line { nets: nets.iter().map(|&net| (net, Cursor::START, Level::Floating)).collect() }
    }

    /// Follow the input from `time` on.
    pub(super) fn follow_from(&mut self, time: Time, cx: &BusCx) {
        for (net, seen, level) in &mut self.nets {
            (*seen, *level) = (cx.nets.cursor(*net, time), cx.nets.level_at(*net, time));
        }
    }

    /// The net of an input that is just one.
    pub(super) fn net(&self) -> Option<NetId> {
        if let [(net, ..)] = self.nets[..] { Some(net) } else { None }
    }

    /// Take the next stretch up to `now` in one, if the input is a clock in it.
    pub(super) fn pass_clock(&mut self, now: Time, cx: &BusCx) -> Option<Stretch> {
        let [(net, seen, level)] = &mut self.nets[..] else { return None };
        let from = seen.time();
        let (during, wave) = cx.nets.wave_at(*net, from);
        let to = now.min(during.end - Time::from_ps(1));
        wave.edges()?;
        if to <= from || wave.at(from) != *level {
            return None;
        }
        (*seen, *level) = (cx.nets.cursor(*net, to), wave.at(to));
        Some(Stretch { wave, from, to })
    }

    pub(super) fn nets(&self) -> impl Iterator<Item = NetId> + '_ {
        self.nets.iter().map(|&(net, ..)| net)
    }

    /// The level at the last change followed.
    pub(super) fn level(&self) -> Level {
        let mut high = false;
        for &(_, _, level) in &self.nets {
            match level {
                Level::Low => {}
                Level::High => high = !high,
                unclear => return unclear,
            }
        }
        if high { Level::High } else { Level::Low }
    }

    /// The changes up to `now` since the last call.
    pub(super) fn changes(&mut self, now: Time, cx: &BusCx) -> Vec<(Time, Level)> {
        if let [(net, seen, level)] = &mut self.nets[..] {
            let changes = cx.nets.changes_since(*net, seen, now);
            return changes
                .map(|change| (change.time, change.to))
                .inspect(|&(_, to)| *level = to)
                .collect();
        }
        let mut each = Vec::new();
        for (index, (net, seen, _)) in self.nets.iter_mut().enumerate() {
            let changes = cx.nets.changes_since(*net, seen, now);
            each.extend(changes.map(|change| (change.time, index, change.to)));
        }
        each.sort_by_key(|&(time, ..)| time);
        let mut changes = Vec::new();
        for at_once in each.chunk_by(|a, b| a.0 == b.0) {
            let before = self.level();
            for &(_, index, to) in at_once {
                self.nets[index].2 = to;
            }
            if self.level() != before {
                changes.push((at_once[0].0, self.level()));
            }
        }
        changes
    }

    /// The finding for the input at `level` at `time`, read by `by`, if that is
    /// unclear. It names a net at such a level.
    pub(super) fn unclear(
        &self,
        level: Level,
        time: Time,
        by: &'static str,
        cx: &BusCx,
    ) -> Option<Finding<()>> {
        let clear = |net| matches!(cx.nets.level_at(net, time), Level::Low | Level::High);
        let net = self.nets().find(|&net| !clear(net)).or_else(|| self.nets().next())?;
        Finding::unclear_input(level, net, time, by)
    }
}
