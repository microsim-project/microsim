//! The bounds of a chip's times, as its description gives them: what firmware
//! has to allow for on every chip, where a chip's own value is what it does.

use microsim_core::sim::Time;
pub(crate) use microsim_stm32::limits::{least, longest};
use microsim_stm32::{Context, Description};

/// A start-up time: this chip's, and the longest that the datasheet gives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct StartUp {
    pub chip: Time,
    pub longest: Time,
}

impl StartUp {
    /// `chip`'s checked parameter `symbol`, a time with a maximum, with this
    /// chip's value from `cx`.
    pub fn of(chip: &Description, symbol: &str, cx: &Context) -> StartUp {
        StartUp { chip: cx.time(symbol), longest: longest(chip, symbol) }
    }
}

/// When something has started: on this chip, and at the latest that the
/// datasheet allows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Started {
    pub chip: Time,
    pub latest: Time,
}

impl Started {
    /// Started `start_up` after `since`.
    pub fn after(since: Time, start_up: StartUp) -> Started {
        Started { chip: since + start_up.chip, latest: since + start_up.longest }
    }

    /// Started once both have.
    pub fn max(self, other: Started) -> Started {
        Started { chip: self.chip.max(other.chip), latest: self.latest.max(other.latest) }
    }
}
