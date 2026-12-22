//! The registry of parts by name: every part of every chip that the
//! enabled families describe.
//!
//! A part's name is its ordering code as the chip's description has it,
//! such as `"STM32C031F4P"` or `"ATmega328P-AU"`. It fixes the package. A
//! longer code, with a temperature grade or a packing, is not a name.
//!
//! The registry is a table in this file, with the chips of each family
//! behind the family's feature. Nothing registers itself.

use std::fmt;
use std::sync::OnceLock;

use microsim_desc::Chip;

/// A family of chips, which one crate models.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Family {
    /// Microchip's AVR, in [`avr`](crate::avr).
    Avr,
    /// ST's STM32, in [`stm32`](crate::stm32).
    Stm32,
    /// Puya's PY32, in [`py32`](crate::py32).
    Py32,
    /// ST's STM8, in [`stm8`](crate::stm8).
    Stm8,
    /// TI's MSP430, in [`msp430`](crate::msp430).
    Msp430,
    /// Raspberry Pi's RP2040, in [`rp`](crate::rp).
    Rp,
}

/// A part in the registry.
#[derive(Clone, Copy, Debug)]
pub struct Listing {
    /// The family of its chip.
    pub family: Family,
    /// The description of its chip.
    pub chip: &'static Chip,
    /// The part in the description, with its name as the description
    /// spells it, and its package.
    pub part: &'static microsim_desc::Part,
}

impl Listing {
    /// The part's name, such as `"ATmega328P-AU"`.
    pub fn name(&self) -> &'static str {
        &self.part.name
    }

    /// The name of its package, such as `"32A"`.
    pub fn package(&self) -> &'static str {
        &self.part.package
    }
}

/// List the checked parts of a family's chips.
#[cfg(any(
    feature = "avr",
    feature = "stm32",
    feature = "py32",
    feature = "stm8",
    feature = "msp430",
    feature = "rp"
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
        parts.extend(checked.map(|part| Listing { family, chip, part }));
    }
}

/// Every part of every chip that the enabled families describe, in the
/// order of the families, their chips and the chips' descriptions.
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
                feature = "avr",
                feature = "stm32",
                feature = "py32",
                feature = "stm8",
                feature = "msp430",
                feature = "rp"
            )),
            expect(unused_mut, reason = "nothing is listed with no family enabled")
        )]
        let mut parts = Vec::new();
        #[cfg(feature = "avr")]
        list(&mut parts, Family::Avr, crate::avr::CHIPS);
        #[cfg(feature = "stm32")]
        list(&mut parts, Family::Stm32, crate::stm32::CHIPS);
        #[cfg(feature = "py32")]
        list(&mut parts, Family::Py32, crate::py32::CHIPS);
        #[cfg(feature = "stm8")]
        list(&mut parts, Family::Stm8, crate::stm8::CHIPS);
        #[cfg(feature = "msp430")]
        list(&mut parts, Family::Msp430, crate::msp430::CHIPS);
        #[cfg(feature = "rp")]
        list(&mut parts, Family::Rp, crate::rp::CHIPS);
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
    let close = parts
        .iter()
        .filter(|&part| longest * 2 > name.len() && shared(part) == longest)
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

    /// A longer ordering code, with a temperature grade, is not accepted
    /// as the part it starts with.
    #[test]
    fn a_longer_ordering_code_is_refused() {
        let error = find("STM32C031F4P6").expect_err("no part has that name");
        assert_eq!(error.close, [("STM32C031F4P".to_owned(), "TSSOP20".to_owned())]);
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
