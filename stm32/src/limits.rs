//! The bounds of a chip's times, as its description gives them: what firmware
//! has to allow for on every chip, where a chip's own value is what it does.

use microsim_core::sim::Time;

use crate::Description;

/// The maximum of `chip`'s checked parameter `symbol`, a time.
///
/// # Panics
///
/// If the description lacks it, or it has no maximum.
pub fn longest(chip: &Description, symbol: &str) -> Time {
    let limits = checked(chip, symbol);
    limits.maximum.unwrap_or_else(|| panic!("the description needs {symbol} with a maximum"))
}

/// The minimum of `chip`'s checked parameter `symbol`, a time.
///
/// # Panics
///
/// If the description lacks it, or it has no minimum.
pub fn least(chip: &Description, symbol: &str) -> Time {
    let limits = checked(chip, symbol);
    limits.minimum.unwrap_or_else(|| panic!("the description needs {symbol} with a minimum"))
}

fn checked(chip: &Description, symbol: &str) -> microsim_core::param::Limits<Time> {
    let parameter = chip.parameters.iter().find(|parameter| parameter.symbol == symbol);
    let parameter = parameter.filter(|parameter| parameter.checked);
    let limits = parameter.and_then(microsim_desc::Parameter::time);
    limits.unwrap_or_else(|| panic!("the description needs a checked parameter {symbol}, a time"))
}
