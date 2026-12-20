//! The MSP430x2xx family, from its description files in `chips/x2xx`.
//!
//! The files cite their sources: the family user's guide SLAU144K and the
//! data sheet of each chip, such as SLAS735J for the MSP430G2553.

use microsim_chipdesc::{Chip, Error};

/// The family file.
const FAMILY: &str = include_str!("../chips/x2xx/family.toml");

/// Every kind of peripheral in the family that a description uses, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc10", include_str!("../chips/x2xx/adc10.toml")),
    ("bcs_plus", include_str!("../chips/x2xx/bcs_plus.toml")),
    ("comparator_a_plus", include_str!("../chips/x2xx/comparator_a_plus.toml")),
    ("flash", include_str!("../chips/x2xx/flash.toml")),
    ("port", include_str!("../chips/x2xx/port.toml")),
    ("port_no_interrupt", include_str!("../chips/x2xx/port_no_interrupt.toml")),
    ("sfr", include_str!("../chips/x2xx/sfr.toml")),
    ("timer_a3", include_str!("../chips/x2xx/timer_a3.toml")),
    ("usci_a", include_str!("../chips/x2xx/usci_a.toml")),
    ("usci_b", include_str!("../chips/x2xx/usci_b.toml")),
    ("wdt_plus", include_str!("../chips/x2xx/wdt_plus.toml")),
];

const MSP430G2553_FILE: &str = include_str!("../chips/x2xx/msp430g2553.toml");

/// The MSP430G2553, as its description files give it.
pub fn msp430g2553() -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, KINDS, MSP430G2553_FILE)
}

#[cfg(test)]
mod tests;
