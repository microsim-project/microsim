//! The MSP430FR4xx and MSP430FR2xx family, from its description files in
//! `chips/fr2xx`.
//!
//! The files cite their sources: the family user's guide SLAU445I and the
//! data sheet of each chip, such as SLASE59F for the MSP430FR2433.

use microsim_desc::{Chip, Error};

/// The family file.
const FAMILY: &str = include_str!("../chips/fr2xx/family.toml");

/// Every kind of peripheral in the family that a description uses, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/fr2xx/adc.toml")),
    ("bakmem", include_str!("../chips/fr2xx/bakmem.toml")),
    ("crc", include_str!("../chips/fr2xx/crc.toml")),
    ("cs", include_str!("../chips/fr2xx/cs.toml")),
    ("eusci_a", include_str!("../chips/fr2xx/eusci_a.toml")),
    ("eusci_b", include_str!("../chips/fr2xx/eusci_b.toml")),
    ("frctl", include_str!("../chips/fr2xx/frctl.toml")),
    ("mpy32", include_str!("../chips/fr2xx/mpy32.toml")),
    ("pmm", include_str!("../chips/fr2xx/pmm.toml")),
    ("port", include_str!("../chips/fr2xx/port.toml")),
    ("port_no_interrupt", include_str!("../chips/fr2xx/port_no_interrupt.toml")),
    ("rtc", include_str!("../chips/fr2xx/rtc.toml")),
    ("sfr", include_str!("../chips/fr2xx/sfr.toml")),
    ("sys", include_str!("../chips/fr2xx/sys.toml")),
    ("timer_a2", include_str!("../chips/fr2xx/timer_a2.toml")),
    ("timer_a3", include_str!("../chips/fr2xx/timer_a3.toml")),
    ("wdt_a", include_str!("../chips/fr2xx/wdt_a.toml")),
];

const MSP430FR2433_FILE: &str = include_str!("../chips/fr2xx/msp430fr2433.toml");

/// The MSP430FR2433, as its description files give it.
pub fn msp430fr2433() -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, KINDS, MSP430FR2433_FILE)
}

#[cfg(test)]
mod tests;
