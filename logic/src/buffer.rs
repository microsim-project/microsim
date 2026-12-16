//! Buffers with 3-state outputs.

use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Sim, Time, first};

use crate::bits::drive;
use crate::{In, Out};

/// The delays of a buffer's output.
#[derive(Clone, Copy)]
pub(crate) struct Delays {
    /// tPLH and tPHL, after the input changes, while the output is
    /// enabled.
    pub(crate) propagation: crate::Delays,
    /// tPZH and tPZL, after the output is enabled, to high or to low.
    pub(crate) enable: crate::Delays,
    /// tPHZ and tPLZ, after the output is disabled.
    pub(crate) disable: Disable,
}

/// The disable times of a buffer's output, by the level it leaves.
#[derive(Clone, Copy)]
pub(crate) struct Disable {
    /// tPHZ.
    pub(crate) from_high: Time,
    /// tPLZ.
    pub(crate) from_low: Time,
}

impl Delays {
    /// The same delays to and from either level, for datasheets that give
    /// one of each.
    pub(crate) fn same(propagation: Time, enable: Time, disable: Time) -> Delays {
        Delays {
            propagation: crate::Delays { rise: propagation, fall: propagation },
            enable: crate::Delays { rise: enable, fall: enable },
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
pub(crate) fn buffer<const N: usize>(
    sim: &mut Sim,
    input: In,
    controls: [In; N],
    enabled: impl Fn([Level; N]) -> Option<bool> + Send + 'static,
    mut output: Out,
    delays: Delays,
) {
    sim.spawn(move |cx| async move {
        let drives = |enabled: Option<bool>| match enabled {
            Some(true) => drive(input.bit()),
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
    });
}

#[cfg(test)]
mod tests;
