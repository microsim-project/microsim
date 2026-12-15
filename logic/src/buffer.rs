//! Buffers with 3-state outputs.

use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Sim, Time, first};

use crate::bits::drive;
use crate::{In, Out};

/// The delays of a buffer's output.
#[derive(Clone, Copy)]
pub(crate) struct Delays {
    /// After the input changes, while the output is enabled.
    pub(crate) propagation: Time,
    /// After the output is enabled.
    pub(crate) enable: Time,
    /// After the output is disabled.
    pub(crate) disable: Time,
}

/// Put a buffer on the board: `output` shows `input` while `enabled` of the
/// levels of `controls` says so, and is in the high-impedance state while
/// it says not.
///
/// While the output is enabled, an input that is not a plain 0 or 1 drives
/// the output to a level nobody knows. So does a control that leaves it
/// unknown whether the output is enabled: `enabled` gives `None`. From
/// power-up, the output is driven at once.
pub(crate) fn buffer<const N: usize>(
    sim: &mut Sim,
    input: In,
    controls: [In; N],
    enabled: impl Fn([Level; N]) -> Option<bool> + Send + 'static,
    mut output: Out,
    delays: Delays,
) {
    sim.spawn(move |_| async move {
        let mut was = enabled(controls.map(In::level));
        let mut delay = Time::ZERO;
        loop {
            let drives = match was {
                Some(true) => drive(input.bit()),
                Some(false) => Drive::HighZ,
                None => Drive::Unknown,
            };
            output.drive_after(drives, delay);
            first(controls.into_iter().chain([input]).map(In::changed)).await;
            let is = enabled(controls.map(In::level));
            delay = match (was == is, is) {
                (true, _) => delays.propagation,
                (false, Some(false)) => delays.disable,
                (false, _) => delays.enable,
            };
            was = is;
        }
    });
}

#[cfg(test)]
mod tests;
