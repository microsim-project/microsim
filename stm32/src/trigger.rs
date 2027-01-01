//! The triggers of the STM32U5's peripherals: edges of a signal inside the
//! chip, or of the pin of one of EXTI's lines.
//!
//! The sections and tables cited are those of RM0456 rev 7. The DMAs have
//! [`Edges`], and the peripherals with an autonomous mode [`Triggers`], which
//! the TRIGEN, TRIGSEL and TRIGPOL bits of their AUTOCR select.
// TODO: measure on hardware how many cycles pass from a trigger to what it
// starts. The model has the peripheral see it at the next edge of its clock.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::exti::{Seen, Source};
use crate::{Context, Pin, Shared};

/// The outputs of the comparators, after POLARITY and blanking.
pub const COMP1: &str = "COMP_COMP1_OUT";
pub const COMP2: &str = "COMP_COMP2_OUT";

/// The edges of a source to one level, from when it is first watched.
#[derive(Clone, Debug)]
pub struct Edges {
    source: Source,
    /// What it has seen of that, and up to when.
    seen: Seen,
    until: Time,
    /// The level that an edge goes to.
    to: Level,
    /// What a finding names.
    by: &'static str,
}

impl Edges {
    /// Watch `source` from now on, for falling edges or for rising ones. A pin
    /// at an unclear level is a finding of `by`.
    pub fn new(source: Source, falling: bool, by: &'static str, cx: &mut BusCx) -> Self {
        let to = if falling { Level::Low } else { Level::High };
        let until = cx.time();
        let (_, seen) = Seen::changes(None, cx.nets, source, until, until);
        let edges = Edges { source, seen, until, to, by };
        edges.level_check(source.level_at(cx.nets, until), until, cx);
        edges
    }

    pub fn net(&self) -> NetId {
        self.source.net()
    }

    /// Whether it watches `source` for falling edges, or for rising ones.
    pub fn watches(&self, source: Source, falling: bool) -> bool {
        self.net() == source.net() && (self.to == Level::Low) == falling
    }

    fn level_check(&self, level: Level, time: Time, cx: &mut BusCx) {
        if matches!(self.source, Source::Pin(_))
            && let Some(finding) = Finding::unclear_input(level, self.net(), time, self.by)
        {
            cx.report(finding);
        }
    }

    /// Take the changes up to now, and say whether there was one, and how many
    /// were the edges.
    pub fn take(&mut self, cx: &mut BusCx) -> (bool, usize) {
        let (changed, edges) = self.take_times(cx);
        (changed, edges.len())
    }

    /// The same, with the times of the edges.
    fn take_times(&mut self, cx: &mut BusCx) -> (bool, Vec<Time>) {
        let now = cx.time();
        let (changes, seen) = Seen::changes(Some(self.seen), cx.nets, self.source, self.until, now);
        (self.seen, self.until) = (seen, now);
        for change in &changes {
            self.level_check(change.to, change.time, cx);
        }
        let edges = changes.iter();
        let edges = edges.filter(|change| change.to == self.to && change.from.bit().is_some());
        (!changes.is_empty(), edges.map(|change| change.time).collect())
    }
}

/// The pin that EXTI's `line` is on. Section 23.3.2: "The EXTI mux outputs are
/// available as output signals from the EXTI to trigger other peripherals,
/// whatever the masking".
pub fn exti_pin(line: usize, shared: &Shared) -> Result<Pin, &'static str> {
    line_pin(shared.exti_ports[line], line, shared)
}

/// The pin that EXTI's `line` is on, with `port` selected for it.
pub fn line_pin(port: Option<char>, line: usize, shared: &Shared) -> Result<Pin, &'static str> {
    let port = port.and_then(|port| shared.inputs.get(&port));
    let port = port.ok_or("a trigger on an EXTI line of a port that the chip lacks")?;
    if port.reads_nothing(line) || port.reserved[line].is_some() {
        return Err("a trigger on an EXTI line whose pin is in analog mode or not a GPIO");
    }
    Ok(port.pins[line])
}

/// What an input of a peripheral's trigger multiplexer is on, by the line of
/// EXTI or by the name of the signal.
#[derive(Clone, Copy, Debug)]
pub enum Input {
    Exti(usize),
    Signal(&'static str),
}

#[derive(Clone, Copy)]
enum Wire {
    Exti(usize),
    Signal(NetId),
}

/// The trigger multiplexer of a peripheral with an autonomous mode.
#[derive(Clone)]
pub struct Triggers {
    /// The peripheral's base address, which [`Shared::exti_triggers`] knows it
    /// by.
    base: u32,
    by: &'static str,
    /// The inputs that the chip has and that have a model, by TRIGSEL.
    inputs: Vec<(u32, Wire)>,
    /// The one that it watches, and its line if it is one of EXTI's.
    watched: Option<(Edges, Option<usize>)>,
}

impl Triggers {
    /// The multiplexer of the peripheral at `base`, whose findings name `by`.
    pub fn new(base: u32, by: &'static str, inputs: &[(u32, Input)], cx: &mut Context) -> Self {
        let wire = |&(id, input): &(u32, Input)| match input {
            Input::Exti(line) => Some((id, Wire::Exti(line))),
            Input::Signal(signal) => Some((id, Wire::Signal(cx.signal_of_chip(signal)?))),
        };
        let inputs = inputs.iter().filter_map(wire).collect();
        Triggers { base, by, inputs, watched: None }
    }

    /// Watch input `id` of the multiplexer from now on, for falling edges or
    /// for rising ones, or none.
    pub fn select(
        &mut self,
        selected: Option<(u32, bool)>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.watched = None;
        let mut lines = 0;
        if let Some((id, falling)) = selected {
            let refused = |what| PeripheralFault::Unmodelled { what };
            let wire = self.inputs.iter().find(|&&(known, _)| known == id);
            let &(_, wire) =
                wire.ok_or(refused("a trigger that is reserved or has no model (TRIGSEL)"))?;
            let (source, line) = match wire {
                Wire::Exti(line) => {
                    lines = 1 << line;
                    (Source::Pin(exti_pin(line, cx.shared()).map_err(refused)?), Some(line))
                }
                Wire::Signal(net) => (Source::Signal(net), None),
            };
            self.watched = Some((Edges::new(source, falling, self.by, cx), line));
        }
        cx.shared_mut::<Shared>().exti_triggers.insert(self.base, lines);
        Ok(())
    }

    /// The net of the selected input.
    pub fn net(&self) -> Option<NetId> {
        self.watched.as_ref().map(|(edges, _)| edges.net())
    }

    /// Take the edges up to now, and say whether there was one.
    pub fn take(&mut self, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        Ok(!self.take_times(cx)?.is_empty())
    }

    /// Take the edges up to now, and give the times of them.
    pub fn take_times(&mut self, cx: &mut BusCx) -> Result<Vec<Time>, PeripheralFault> {
        let Some((edges, line)) = &mut self.watched else { return Ok(Vec::new()) };
        let (changed, times) = edges.take_times(cx);
        if let Some(line) = *line
            && changed
        {
            exti_pin(line, cx.shared()).map_err(|what| PeripheralFault::Unmodelled { what })?;
        }
        Ok(times)
    }
}

#[cfg(all(test, feature = "stm32u5"))]
pub mod tests;
