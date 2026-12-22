//! Buffers with 3-state outputs.

use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Builder, Time, first};

use crate::bits::drive;

/// The delays of a buffer's output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, after the input changes, while the output is
    /// enabled.
    pub propagation: Delays,
    /// tPZH and tPZL, after the output is enabled, to high or to low.
    pub enable: Delays,
    /// tPHZ and tPLZ, after the output is disabled.
    pub disable: Disable,
}

/// The disable times of a buffer's output, by the level it leaves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Disable {
    /// tPHZ.
    pub from_high: Time,
    /// tPLZ.
    pub from_low: Time,
}

impl Timing {
    /// The same delays to and from either level, for datasheets that give
    /// one of each.
    pub fn same(propagation: Time, enable: Time, disable: Time) -> Timing {
        Timing {
            propagation: Delays { rise: propagation, fall: propagation },
            enable: Delays { rise: enable, fall: enable },
            disable: Disable { from_high: disable, from_low: disable },
        }
    }
}

/// Put a buffer on the board: `output` shows `input` while `enabled` of the
/// levels of `controls` says so, and is in the high-impedance state while
/// it says not.
///
/// While the output is enabled, an input that is not a plain 0 or 1 drives
/// the output to a level nobody knows. So does a control that leaves it
/// unknown whether the output is enabled: `enabled` gives `None`. From
/// power-up, the output is driven at once. A disable from a level nobody
/// knows takes the shorter disable time. A change of the input while the
/// output is still being enabled or disabled takes effect once that is
/// done, if its own delay is shorter.
pub fn buffer<const N: usize>(
    sim: &mut Builder,
    input: In,
    controls: [In; N],
    enabled: impl Fn([Level; N]) -> Option<bool> + Clone + Send + 'static,
    output: Out,
    delays: Timing,
) {
    add(sim, input, false, controls, enabled, output, delays);
}

/// Put an inverting buffer on the board: as [`buffer`], but `output`
/// shows the complement of `input` while it is enabled.
pub fn inverting_buffer<const N: usize>(
    sim: &mut Builder,
    input: In,
    controls: [In; N],
    enabled: impl Fn([Level; N]) -> Option<bool> + Clone + Send + 'static,
    output: Out,
    delays: Timing,
) {
    add(sim, input, true, controls, enabled, output, delays);
}

/// Put a buffer on the board that inverts its input if `invert` says so.
fn add<const N: usize>(
    sim: &mut Builder,
    input: In,
    invert: bool,
    controls: [In; N],
    enabled: impl Fn([Level; N]) -> Option<bool> + Clone + Send + 'static,
    output: Out,
    delays: Timing,
) {
    sim.spawn_powered(move |cx| {
        let (mut output, enabled) = (output.clone(), enabled.clone());
        async move {
            let drives = |enabled: Option<bool>| match enabled {
                Some(true) => drive(input.bit().map(|bit| bit != invert)),
                Some(false) => Drive::HighZ,
                None => Drive::Unknown,
            };
            let mut was = enabled(controls.map(In::level));
            let mut driven = drives(was);
            output.drive_after(driven, Time::ZERO);
            // When the last enable or disable is done.
            let mut switched = Time::ZERO;
            loop {
                first(controls.into_iter().chain([input]).map(In::changed)).await;
                let is = enabled(controls.map(In::level));
                let drive = drives(is);
                let now = cx.now();
                let delay = match (was == is, is) {
                    (true, _) => delays.propagation.to(drive).max(switched.max(now) - now),
                    (false, Some(false)) => match driven {
                        Drive::High => delays.disable.from_high,
                        Drive::Low => delays.disable.from_low,
                        _ => delays.disable.from_high.min(delays.disable.from_low),
                    },
                    (false, _) => delays.enable.to(drive),
                };
                if was != is {
                    switched = now + delay;
                }
                output.drive_after(drive, delay);
                (was, driven) = (is, drive);
            }
        }
    });
}

#[cfg(test)]
mod tests;
