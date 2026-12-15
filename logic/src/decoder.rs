//! Decoders: one active-low output for each value of the select inputs.

use microsim_core::sim::net::Drive;
use microsim_core::sim::{Sim, Time, first};

use crate::{In, Out};

/// An enable input, and the level at which it enables.
#[derive(Clone, Copy)]
pub(crate) struct Enable {
    pub(crate) input: In,
    pub(crate) active: bool,
}

/// The delays of a decoder's outputs.
#[derive(Clone, Copy)]
pub(crate) struct Delays {
    /// After a select input changes.
    pub(crate) select: Time,
    /// After an enable input changes.
    pub(crate) enable: Time,
}

/// How a decoder drives its outputs.
///
/// While any enable is at its inactive level, every output is high,
/// whatever the other inputs do: the function tables mark them X. Else,
/// while any input is not a plain 0 or 1, every output is driven to a
/// level nobody knows. Else the output that the select inputs name, the
/// first one the least significant bit, is low, and the others are high.
fn decode<const S: usize, const E: usize, const Y: usize>(
    select: [In; S],
    enables: [Enable; E],
) -> [Drive; Y] {
    if enables.iter().any(|enable| enable.input.bit() == Some(!enable.active)) {
        return [Drive::High; Y];
    }
    let enabled = enables.iter().all(|enable| enable.input.bit().is_some());
    let index = select
        .iter()
        .rev()
        .try_fold(0, |index, input| Some(index << 1 | usize::from(input.bit()?)));
    match (enabled, index) {
        (true, Some(index)) => {
            std::array::from_fn(|output| if output == index { Drive::Low } else { Drive::High })
        }
        _ => [Drive::Unknown; Y],
    }
}

/// Put a decoder on the board, with its outputs on `outputs`.
///
/// An output follows the select inputs after `delays.select` and the enable
/// inputs after `delays.enable`. When both change at the same instant, it
/// follows after the longer.
pub(crate) fn decoder<const S: usize, const E: usize, const Y: usize>(
    sim: &mut Sim,
    select: [In; S],
    enables: [Enable; E],
    outputs: [Out; Y],
    delays: Delays,
) {
    assert_eq!(Y, 1 << S, "a decoder has an output for each value of its select inputs");
    let mut outputs = outputs;
    sim.spawn(move |_| async move {
        let mut delay = delays.select;
        loop {
            for (output, drive) in outputs.iter_mut().zip(decode::<S, E, Y>(select, enables)) {
                output.drive_after(drive, delay);
            }
            let before = (select.map(In::level), enables.map(|enable| enable.input.level()));
            let changes = select.into_iter().chain(enables.map(|enable| enable.input));
            first(changes.map(In::changed)).await;
            let selected = select.map(In::level) != before.0;
            let enabled = enables.map(|enable| enable.input.level()) != before.1;
            delay = match (selected, enabled) {
                (_, false) => delays.select,
                (false, true) => delays.enable,
                (true, true) => delays.select.max(delays.enable),
            };
        }
    });
}
