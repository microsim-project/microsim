//! The MSP430FR4xx and MSP430FR2xx family, from its description files in
//! `chips/fr2xx`.
//!
//! The files cite their sources: the family user's guide SLAU445I and the
//! data sheet of each chip, such as SLASE59F for the MSP430FR2433.
//!
//! [`chip`] builds a chip from its description, with the models in the
//! modules beside it.

use microsim_core::peripheral::Size;
use microsim_desc::{Chip, Error};

pub(crate) mod adc;
pub(crate) mod bakmem;
pub mod chip;
pub(crate) mod crc;
pub(crate) mod cs;
pub(crate) mod eusci_a;
pub(crate) mod eusci_b;
pub(crate) mod frctl;
pub(crate) mod mpy32;
pub(crate) mod pmm;
pub(crate) mod reset;
pub(crate) mod rtc;
pub(crate) mod sfr;
pub(crate) mod sys;
pub(crate) mod tlv;
pub(crate) mod vacant;
pub(crate) mod wdt;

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
    ("tlv", include_str!("../chips/fr2xx/tlv.toml")),
    ("wdt_a", include_str!("../chips/fr2xx/wdt_a.toml")),
];

const MSP430FR2433_FILE: &str = include_str!("../chips/fr2xx/msp430fr2433.toml");

/// The MSP430FR2433, as its description files give it.
pub(crate) fn msp430fr2433() -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, KINDS, MSP430FR2433_FILE)
}

/// What an access of `size` at `offset` reads from the 16-bit register
/// `value`: a byte at an odd offset is its high byte. SLAU445I section 1.14,
/// "the suffix "_L" ... refers to the lower byte".
pub(crate) fn read_lane(value: u16, offset: u32, size: Size) -> u32 {
    match size {
        Size::Byte => u32::from(value >> (8 * (offset & 1)) & 0xFF),
        _ => u32::from(value),
    }
}

/// The 16-bit register `old` after an access of `size` at `offset` writes
/// `value` to it.
pub(crate) fn write_lane(old: u16, offset: u32, size: Size, value: u32) -> u16 {
    match size {
        Size::Byte => {
            let shift = 8 * (offset & 1);
            old & !(0xFF << shift) | (value as u16 & 0xFF) << shift
        }
        _ => value as u16,
    }
}

#[cfg(test)]
mod adc_tests;
#[cfg(test)]
mod crc_tests;
#[cfg(test)]
mod errata_tests;
#[cfg(test)]
mod i2c_tests;
#[cfg(test)]
mod lpmx5_tests;
#[cfg(test)]
mod mpy32_tests;
#[cfg(test)]
mod port_tests;
#[cfg(test)]
mod reference_tests;
#[cfg(test)]
mod rst_tests;
#[cfg(test)]
mod rtc_tests;
#[cfg(test)]
mod snmi_tests;
#[cfg(test)]
mod spi_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod timer_tests;
#[cfg(test)]
mod tlv_tests;
#[cfg(test)]
mod uart_tests;
