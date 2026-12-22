//! Decoders: one active-low output for each value of the select inputs.

use microsim_core::pin::{In, Out};
use microsim_core::sim::net::Drive;
use microsim_core::sim::{Builder, Time, first};

/// An enable input, and the level at which it enables.
#[derive(Clone, Copy)]
pub struct Enable {
    /// The input.
    pub input: In,
    /// Whether it enables while high: `false` for an active-low enable.
    pub active: bool,
}

/// An input of a decoder: a select input or an enable, by its index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input {
    /// A select input, the first the least significant.
    Select(usize),
    /// An enable, in the order the decoder was given them.
    Enable(usize),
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
/// An output follows a change of an input after `delay` of the input, the
/// output's index and what the output is to drive. When several inputs
/// change at the same instant, it follows after the longest of their
/// delays. At power-on, the outputs follow as if every select input had
/// changed.
pub fn decoder<const S: usize, const E: usize, const Y: usize>(
    sim: &mut Builder,
    select: [In; S],
    enables: [Enable; E],
    outputs: [Out; Y],
    delay: impl Fn(Input, usize, Drive) -> Time + Clone + Send + 'static,
) {
    assert_eq!(Y, 1 << S, "a decoder has an output for each value of its select inputs");
    let inputs: Vec<(Input, In)> = (0..S)
        .map(|index| (Input::Select(index), select[index]))
        .chain((0..E).map(|index| (Input::Enable(index), enables[index].input)))
        .collect();
    sim.spawn_powered(move |_| {
        let (inputs, mut outputs) = (inputs.clone(), outputs.clone());
        let delay = delay.clone();
        async move {
            let mut changed: Vec<Input> = (0..S).map(Input::Select).collect();
            loop {
                let drives = decode::<S, E, Y>(select, enables);
                for (index, (output, drive)) in outputs.iter_mut().zip(drives).enumerate() {
                    let by = changed.iter().map(|&input| delay(input, index, drive));
                    output.drive_after(drive, by.max().unwrap_or(Time::ZERO));
                }
                let before: Vec<_> = inputs.iter().map(|(_, pin)| pin.level()).collect();
                first(inputs.iter().map(|(_, pin)| pin.changed())).await;
                changed = inputs
                    .iter()
                    .zip(before)
                    .filter(|((_, pin), was)| pin.level() != *was)
                    .map(|((input, _), _)| *input)
                    .collect();
            }
        }
    });
}
