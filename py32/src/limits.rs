//! The bounds of a chip's times, as its description gives them: what firmware
//! has to allow for on every chip, where a chip's own value is what it does.

use microsim_core::sim::Time;
use microsim_stm32::{Context, Description};

/// The maximum of `chip`'s checked parameter `symbol`, a time.
///
/// # Panics
///
/// If the description lacks it, or it has no maximum.
pub(crate) fn longest(chip: &Description, symbol: &str) -> Time {
    let limits = checked(chip, symbol);
    limits.maximum.unwrap_or_else(|| panic!("the description needs {symbol} with a maximum"))
}

/// The minimum of `chip`'s checked parameter `symbol`, a time.
///
/// # Panics
///
/// If the description lacks it, or it has no minimum.
pub(crate) fn least(chip: &Description, symbol: &str) -> Time {
    let limits = checked(chip, symbol);
    limits.minimum.unwrap_or_else(|| panic!("the description needs {symbol} with a minimum"))
}

fn checked(chip: &Description, symbol: &str) -> microsim_core::param::Limits<Time> {
    let parameter = chip.parameters.iter().find(|parameter| parameter.symbol == symbol);
    let parameter = parameter.filter(|parameter| parameter.checked);
    let limits = parameter.and_then(microsim_desc::Parameter::time);
    limits.unwrap_or_else(|| panic!("the description needs a checked parameter {symbol}, a time"))
}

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
