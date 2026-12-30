//! The bounds of a chip's times, as its description gives them: what firmware
//! has to allow for on every chip, where a chip's own value is what it does.

use microsim_core::sim::Time;
pub(crate) use microsim_stm32::limits::{StartUp, Started, least, longest};

/// The start-up time of what no document gives a time for, which counts as
/// started at once.
pub(crate) const START_UP_UNKNOWN: StartUp = StartUp { chip: Time::ZERO, longest: Time::ZERO };
