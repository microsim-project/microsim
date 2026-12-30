//! The silicon revisions of a chip that differ from the one its description is
//! of, the newest.
//!
//! A description lists the revisions a chip can be built as under `revisions`.
//! It leaves out those with an erratum that is not modelled, such as the
//! ATtiny45's of revision E and older, whose EEPROM may read wrong at a low
//! voltage (doc2586Q section 27.2.2).

use microsim_desc::Chip;

/// What ends the symbols of the parameters of the standard power-on reset, in a
/// chip whose newest revision has the enhanced one.
const STANDARD: &str = ",standard";

/// How a revision differs from the newest.
struct Older {
    chip: &'static str,
    revision: &'static str,
    /// Whether it has BODS and BODSE, doc2586Q section 7.2.1. "This bit is
    /// unused in devices where software BOD disable has not been implemented
    /// and will read as zero in those devices" (section 7.5.1).
    has_bod_sleep: bool,
}

/// The older revisions. All have the standard power-on reset: doc2586Q section
/// 21.5.2 gives the revisions from which on it is the enhanced one, E of the
/// ATtiny25, G of the ATtiny45 and C of the ATtiny85.
const OLDER: [Older; 3] = [
    Older { chip: "ATtiny25", revision: "D", has_bod_sleep: false },
    Older { chip: "ATtiny45", revision: "F", has_bod_sleep: true },
    Older { chip: "ATtiny85", revision: "B", has_bod_sleep: false },
];

/// `chip` as its revision `name`, one that its description lists.
pub(crate) fn chip_as(chip: &Chip, name: &str) -> Chip {
    let mut chip = chip.clone();
    let older = OLDER.iter().find(|older| older.chip == chip.name && older.revision == name);
    let (standard, mut parameters): (Vec<_>, Vec<_>) =
        chip.parameters.into_iter().partition(|parameter| parameter.symbol.ends_with(STANDARD));
    for mut parameter in standard.into_iter().filter(|_| older.is_some()) {
        parameter.symbol.truncate(parameter.symbol.len() - STANDARD.len());
        parameters.retain(|newest| newest.symbol != parameter.symbol);
        parameters.push(parameter);
    }
    chip.parameters = parameters;
    if older.is_some_and(|older| !older.has_bod_sleep) {
        let cpu = chip.peripherals.iter_mut().find(|peripheral| peripheral.kind == "cpu");
        cpu.expect("a chip has a CPU").variant = None;
    }
    chip
}

#[cfg(test)]
mod tests;
