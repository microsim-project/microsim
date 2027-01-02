//! The silicon revisions of a chip that differ from the one its description is
//! of, the newest.
//!
//! A description lists the revisions a chip can be built as under `revisions`.
//! It leaves out those with an erratum that is not modelled, such as the
//! ATtiny45's of revision E and older, whose EEPROM may read wrong at a low
//! voltage (doc2586Q section 27.2.2).
//!
//! The revisions of the ATmega328P differ in their [`Errata`] alone.

use microsim_desc::Chip;

/// The errata that revisions of a chip have and its models know.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Errata {
    /// "The 32 kHz oscillator does not work as a system clock and if it used as
    /// an asynchronous timer, it is inaccurate": DS80000855C section 2.2.1.
    pub watch_crystal: bool,
    /// "When running the device as a TWI slave with a system clock above 2 MHz,
    /// the data setup time for the first bit after ACK may, in some cases, be
    /// too short": section 2.3.1.
    pub twi_setup: bool,
    /// "If the ACME [...] bit in ADCSRB is set while MUX3 in ADMUX is '1'
    /// [...], all MUXs are turned off until the ACME bit is cleared": section
    /// 2.4.1.
    pub multiplexer: bool,
}

impl Errata {
    /// Those of the chip named `chip` in its revision `name`. DS80000855C
    /// chapter 1 has them by revision.
    pub fn of(chip: &str, name: &str) -> Errata {
        match (chip, name) {
            ("ATmega328P", "A" | "B") => {
                Errata { watch_crystal: true, twi_setup: false, multiplexer: true }
            }
            ("ATmega328P", "D") => {
                Errata { watch_crystal: false, twi_setup: true, multiplexer: true }
            }
            _ => Errata::default(),
        }
    }
}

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
