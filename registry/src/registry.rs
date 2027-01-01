//! The registry of parts by name: every part of every chip that the
//! enabled families describe, and the parts around them that have a
//! description.
//!
//! A part's name is its ordering code as the chip's description has it,
//! such as `"STM32C031F4P"` or `"ATmega328P-AU"`. It fixes the package. A
//! longer code, with a temperature grade or a packing, is not a name.
//!
//! The registry is a table in this file, with the chips of each family
//! behind the family's feature. Nothing registers itself.

use std::fmt;
use std::sync::OnceLock;

use microsim_core::part::Document;
use microsim_desc::{Chip, Package};
#[cfg(feature = "parts")]
use microsim_parts::description::{Description, UNCONNECTED};

/// A family of chips, which one crate models.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Family {
    /// Microchip's AVR, in [`microsim_avr`].
    Avr,
    /// ST's STM32, in [`microsim_stm32`].
    Stm32,
    /// Puya's PY32, in [`microsim_py32`].
    Py32,
    /// WCH's CH32V, in [`microsim_ch32`].
    Ch32,
    /// ST's STM8, in [`microsim_stm8`].
    Stm8,
    /// TI's MSP430, in [`microsim_msp430`].
    Msp430,
    /// Raspberry Pi's RP2040 and RP2350, in [`microsim_rp`].
    Rp,
    /// Nordic's nRF, in [`microsim_nrf`].
    Nrf,
    /// NXP's LPC, in [`microsim_lpc`].
    Lpc,
    /// Espressif's ESP32-C3, in [`microsim_esp`].
    Esp,
    /// The parts around the chips, such as logic, in [`microsim_parts`].
    Parts,
}

/// A part in the registry.
#[derive(Clone, Copy, Debug)]
pub struct Listing {
    /// The family of the part.
    pub family: Family,
    /// The part's name, as its description spells it.
    name: &'static str,
    /// The part's package, with what is on each pin.
    pub pinout: &'static Package,
    /// What describes the part.
    pub source: Source,
}

/// What describes a part.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub enum Source {
    /// The description of its chip, which has parts in several packages.
    Chip(&'static Chip),
    /// A description of its own, of a part around the chips.
    #[cfg(feature = "parts")]
    Part(&'static Description),
}

impl Listing {
    /// The part's name, such as `"ATmega328P-AU"`.
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// The name of its package, such as `"32A"`.
    pub fn package(&self) -> &'static str {
        &self.pinout.name
    }

    /// Its datasheet, and then its manuals, errata and application notes.
    pub fn documents(&self) -> &'static [Document] {
        match self.source {
            Source::Chip(chip) => &chip.documents,
            #[cfg(feature = "parts")]
            Source::Part(description) => description.documents,
        }
    }

    /// The description of its chip, if it is a chip that has one.
    pub fn chip(&self) -> Option<&'static Chip> {
        match self.source {
            Source::Chip(chip) => Some(chip),
            #[cfg(feature = "parts")]
            Source::Part(_) => None,
        }
    }
}

/// List the checked parts of a family's chips.
#[cfg(any(
    feature = "avr-classic",
    feature = "avr-xt",
    feature = "stm32c0",
    feature = "stm32f3",
    feature = "stm32f4",
    feature = "stm32g0",
    feature = "stm32u5",
    feature = "py32",
    feature = "ch32",
    feature = "stm8",
    feature = "msp430",
    feature = "rp2040",
    feature = "rp2350",
    feature = "nrf",
    feature = "lpc",
    feature = "esp32c3"
))]
fn list<E: fmt::Display>(
    parts: &mut Vec<Listing>,
    family: Family,
    chips: &[fn() -> Result<Chip, E>],
) {
    for load in chips {
        let chip = load().unwrap_or_else(|error| panic!("{error}"));
        // The registry lasts as long as the program.
        let chip: &'static Chip = Box::leak(Box::new(chip));
        let checked = chip.parts.iter().filter(|part| part.checked);
        parts.extend(checked.map(|part| {
            let pinout = chip.packages.iter().find(|package| package.name == part.package);
            let pinout = pinout.expect("a description's parts come in packages it has");
            Listing { family, name: &part.name, pinout, source: Source::Chip(chip) }
        }));
    }
}

/// List the parts around the chips.
#[cfg(feature = "parts")]
fn list_parts(parts: &mut Vec<Listing>) {
    for &description in microsim_parts::DESCRIBED {
        for &(name, package) in description.names {
            // The registry lasts as long as the program.
            let pinout = &*Box::leak(Box::new(pinout(description, package)));
            let source = Source::Part(description);
            parts.push(Listing { family: Family::Parts, name, pinout, source });
        }
    }
}

/// The package called `name` of a part around the chips, whose pads are its
/// pins by name.
#[cfg(feature = "parts")]
fn pinout(description: &Description, name: &str) -> Package {
    let numbered = (1..).zip(description.pins);
    let (unconnected, numbered): (Vec<_>, Vec<_>) =
        numbered.partition(|(_, pin)| **pin == UNCONNECTED);
    let on = |(number, pin): (usize, &&str)| (number.to_string(), vec![(*pin).to_owned()]);
    let (pins, supplies): (Vec<_>, Vec<_>) = numbered
        .into_iter()
        .partition(|(_, pin)| description.signals().any(|signal| signal == **pin));
    Package {
        name: name.to_owned(),
        pins: pins.into_iter().map(on).collect(),
        supplies: supplies.into_iter().map(on).collect(),
        unconnected: unconnected.iter().map(|(number, _)| number.to_string()).collect(),
        count: description.pins.len(),
        checked: true,
    }
}

/// Every part of every chip that the enabled families describe, in the
/// order of the families, their chips and the chips' descriptions, and then
/// the parts around them.
///
/// Only parts that someone has checked against the datasheet are listed.
///
/// # Panics
///
/// If a description does not load. The descriptions are compiled in, and
/// each family's tests load them.
pub fn parts() -> &'static [Listing] {
    static PARTS: OnceLock<Vec<Listing>> = OnceLock::new();
    PARTS.get_or_init(|| {
        #[cfg_attr(
            not(any(
                feature = "avr-classic",
                feature = "avr-xt",
                feature = "stm32c0",
                feature = "stm32f3",
                feature = "stm32f4",
                feature = "stm32g0",
                feature = "stm32u5",
                feature = "py32",
                feature = "ch32",
                feature = "stm8",
                feature = "msp430",
                feature = "rp2040",
                feature = "rp2350",
                feature = "nrf",
                feature = "lpc",
                feature = "esp32c3",
                feature = "parts"
            )),
            expect(unused_mut, reason = "nothing is listed with no family enabled")
        )]
        let mut parts = Vec::new();
        #[cfg(any(feature = "avr-classic", feature = "avr-xt"))]
        list(&mut parts, Family::Avr, microsim_avr::CHIPS);
        #[cfg(any(
            feature = "stm32c0",
            feature = "stm32f3",
            feature = "stm32f4",
            feature = "stm32g0",
            feature = "stm32u5"
        ))]
        list(&mut parts, Family::Stm32, microsim_stm32::CHIPS);
        #[cfg(feature = "py32")]
        list(&mut parts, Family::Py32, microsim_py32::CHIPS);
        #[cfg(feature = "ch32")]
        list(&mut parts, Family::Ch32, microsim_ch32::CHIPS);
        #[cfg(feature = "stm8")]
        list(&mut parts, Family::Stm8, microsim_stm8::CHIPS);
        #[cfg(feature = "msp430")]
        list(&mut parts, Family::Msp430, microsim_msp430::CHIPS);
        #[cfg(any(feature = "rp2040", feature = "rp2350"))]
        list(&mut parts, Family::Rp, microsim_rp::CHIPS);
        #[cfg(feature = "nrf")]
        list(&mut parts, Family::Nrf, microsim_nrf::CHIPS);
        #[cfg(feature = "lpc")]
        list(&mut parts, Family::Lpc, microsim_lpc::CHIPS);
        #[cfg(feature = "esp32c3")]
        list(&mut parts, Family::Esp, microsim_esp::CHIPS);
        #[cfg(feature = "parts")]
        list_parts(&mut parts);
        parts
    })
}

/// The part called `name`, in any case, such as `"atmega328p-au"`.
pub fn find(name: &str) -> Result<&'static Listing, NoSuchPart> {
    find_in(parts(), |part| (part.name(), part.package()), name)
}

/// The one of `parts` called `name`, in any case. `key` gives a part's
/// name and its package.
fn find_in<'a, T>(
    parts: &'a [T],
    key: impl Fn(&'a T) -> (&'a str, &'a str),
    name: &str,
) -> Result<&'a T, NoSuchPart> {
    if let Some(part) = parts.iter().find(|&part| key(part).0.eq_ignore_ascii_case(name)) {
        return Ok(part);
    }
    let shared = |part: &'a T| {
        let pairs = key(part).0.bytes().zip(name.bytes());
        pairs.take_while(|(a, b)| a.eq_ignore_ascii_case(b)).count()
    };
    // The parts that share the longest start with the name, if that is
    // more than half of it. A name that is the start of parts' names, such
    // as "ATmega328P", is shared whole.
    let longest = parts.iter().map(shared).max().unwrap_or(0);
    // Or those that have the name in theirs, as "74HC595" is in
    // "SN74HC595N".
    let within =
        |part: &'a T| !name.is_empty() && key(part).0.to_lowercase().contains(&name.to_lowercase());
    let close = parts
        .iter()
        .filter(|&part| within(part) || longest * 2 > name.len() && shared(part) == longest)
        .map(|part| (key(part).0.to_owned(), key(part).1.to_owned()))
        .collect();
    Err(NoSuchPart { name: name.to_owned(), close })
}

/// A part that the registry does not have, asked for by name.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NoSuchPart {
    /// The name asked for.
    pub name: String,
    /// The parts with names close to it, each with its package.
    pub close: Vec<(String, String)>,
}

impl fmt::Display for NoSuchPart {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "no part is called {}", self.name)?;
        if self.close.is_empty() {
            return Ok(());
        }
        f.write_str(". Close to it: ")?;
        for (index, (name, package)) in self.close.iter().enumerate() {
            let comma = if index == 0 { "" } else { ", " };
            write!(f, "{comma}{name} ({package})")?;
        }
        Ok(())
    }
}

impl std::error::Error for NoSuchPart {}

#[cfg(test)]
mod tests {
    use super::*;

    /// Parts, each with its package.
    const PARTS: &[(&str, &str)] =
        &[("ATmega328P-AU", "32A"), ("ATmega328P-PU", "28P3"), ("STM32C031F4P", "TSSOP20")];

    fn find(name: &str) -> Result<&'static (&'static str, &'static str), NoSuchPart> {
        find_in(PARTS, |&part| part, name)
    }

    #[test]
    fn a_part_is_found_by_its_name_in_any_case() {
        for name in ["ATmega328P-PU", "atmega328p-pu", "ATMEGA328P-PU"] {
            assert_eq!(find(name), Ok(&("ATmega328P-PU", "28P3")));
        }
    }

    /// A name without the ordering code's suffix is not a part, as it does
    /// not say which package: the error lists the parts it starts.
    #[test]
    fn a_name_that_starts_several_parts_is_refused_and_lists_them() {
        let error = find("atmega328p").expect_err("no part has that name");
        assert_eq!(
            error.to_string(),
            "no part is called atmega328p. \
             Close to it: ATmega328P-AU (32A), ATmega328P-PU (28P3)"
        );
    }

    #[test]
    fn a_name_one_letter_off_lists_the_part_it_is_close_to() {
        let error = find("STM32C031F4T").expect_err("no part has that name");
        assert_eq!(error.close, [("STM32C031F4P".to_owned(), "TSSOP20".to_owned())]);
    }

    /// 0019N section 2: pin 38 of the PDIP is NC, pins 11 and 30 GND and pin 40
    /// VCC.
    #[cfg(feature = "parts")]
    #[test]
    fn a_pin_without_a_connection_is_listed_as_such() {
        let listing = super::find("AT27C1024-45PU").unwrap();
        assert_eq!(listing.pinout.unconnected, ["38"]);
        let supplies: Vec<_> = listing.pinout.supplies.iter().map(|(pin, _)| &pin[..]).collect();
        assert_eq!(supplies, ["11", "30", "40"]);
        assert_eq!(listing.pinout.pins.len(), 36);
    }

    /// A longer ordering code, with a temperature grade, is not accepted
    /// as the part it starts with.
    #[test]
    fn a_longer_ordering_code_is_refused() {
        let error = find("STM32C031F4P6").expect_err("no part has that name");
        assert_eq!(error.close, [("STM32C031F4P".to_owned(), "TSSOP20".to_owned())]);
    }

    /// A name without its maker's prefix is not a part either.
    #[test]
    fn a_name_within_parts_names_lists_them() {
        let error = find("mega328p-p").expect_err("no part has that name");
        assert_eq!(error.close, [("ATmega328P-PU".to_owned(), "28P3".to_owned())]);
    }

    #[test]
    fn a_name_close_to_nothing_lists_nothing() {
        let error = find("STM32F103C8T").expect_err("no part has that name");
        assert_eq!(error.close, []);
        assert_eq!(error.to_string(), "no part is called STM32F103C8T");
        let none: &[(&str, &str)] = &[];
        assert_eq!(find_in(none, |&part| part, "").expect_err("nothing is listed").close, []);
    }
}
