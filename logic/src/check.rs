//! Checks of input timing, whose misses parts report as findings.

use microsim_core::Finding;
use microsim_core::sim::net::Level;
use microsim_core::sim::{TaskCx, Time};

use crate::In;

/// Report a pulse on `input` that just ended and was too short.
///
/// `before` is its level before this instant's change. `low` and `high`
/// name the pulses that have a minimum duration, with that minimum.
///
/// Only pulses between plain 0s and 1s count: what a pin does while it
/// floats, before the firmware sets it up, is no pulse.
pub fn check_pulse(
    cx: TaskCx,
    input: In,
    before: Level,
    low: Option<(&'static str, Time)>,
    high: Option<(&'static str, Time)>,
) {
    let (Some(was), Some(is)) = (before.bit(), input.bit()) else { return };
    let Some((began, _)) = input.previous() else { return };
    let Some((by, minimum)) = (if was { high } else { low }) else { return };
    if was != is && cx.now() - began < minimum {
        cx.report(Finding::pulse_duration(input.net(), cx.now(), by));
    }
}
