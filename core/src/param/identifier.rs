//! Numbers that tell one chip from another of its kind.

use std::fmt;
use std::str::FromStr;

/// A number that production gives a chip to tell it from others, such as a
/// serial number, of up to 16 bytes.
///
/// It has no limits and no typical value. As text it is its hexadecimal
/// digits, two for each byte, the most significant first.
///
/// ```
/// # use microsim_core::param::Identifier;
/// let serial: Identifier = "00000A1B2C3D".parse()?;
/// assert_eq!(serial, Identifier::new(6, 0x0A1B_2C3D));
/// # Ok::<(), microsim_core::param::ParseIdentifierError>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Identifier {
    bytes: u8,
    value: u128,
}

impl Identifier {
    /// The identifier of `bytes` bytes that is the number `value`.
    ///
    /// # Panics
    ///
    /// If `bytes` is not from 1 to 16, or `value` does not fit in them.
    pub const fn new(bytes: u8, value: u128) -> Identifier {
        assert!(value & !mask(bytes) == 0, "the value does not fit");
        Identifier { bytes, value }
    }

    /// The identifier of `bytes` bytes that has the low bits of `value`.
    pub(super) const fn low(bytes: u8, value: u128) -> Identifier {
        Identifier { bytes, value: value & mask(bytes) }
    }

    /// How many bytes it has.
    pub const fn bytes(self) -> u8 {
        self.bytes
    }

    pub const fn value(self) -> u128 {
        self.value
    }
}

/// The bits of an identifier of `bytes` bytes.
const fn mask(bytes: u8) -> u128 {
    assert!(1 <= bytes && bytes <= 16, "an identifier has 1 to 16 bytes");
    u128::MAX >> (128 - 8 * bytes as u32)
}

impl fmt::Display for Identifier {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:0width$X}", self.value, width = 2 * usize::from(self.bytes))
    }
}

impl FromStr for Identifier {
    type Err = ParseIdentifierError;

    fn from_str(text: &str) -> Result<Identifier, ParseIdentifierError> {
        let digits = text.len();
        let is_hex = text.bytes().all(|digit| digit.is_ascii_hexdigit());
        if !is_hex || !digits.is_multiple_of(2) || !(2..=32).contains(&digits) {
            return Err(ParseIdentifierError { text: text.to_owned() });
        }
        let value = u128::from_str_radix(text, 16).expect("up to 32 hexadecimal digits");
        Ok(Identifier { bytes: (digits / 2) as u8, value })
    }
}

/// Text that is no [`Identifier`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ParseIdentifierError {
    pub text: String,
}

impl fmt::Display for ParseIdentifierError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?} is no identifier: it has two hexadecimal digits for each byte", self.text)
    }
}

impl std::error::Error for ParseIdentifierError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_identifier_is_written_with_two_digits_for_each_byte() {
        for (text, bytes, value) in
            [("00000A1B2C3D", 6, 0x0A1B_2C3D), ("00", 1, 0), (&"F".repeat(32), 16, u128::MAX)]
        {
            assert_eq!(text.parse(), Ok(Identifier::new(bytes, value)));
            assert_eq!(Identifier::new(bytes, value).to_string(), text);
        }
        assert_eq!("0a".parse(), Ok(Identifier::new(1, 10)));
    }

    #[test]
    fn text_that_is_not_whole_bytes_in_hexadecimal_is_no_identifier() {
        for text in ["", "123", "0x12", "+1", "12 34", "1G", &"0".repeat(34)] {
            let error = text.parse::<Identifier>().unwrap_err();
            let why = "is no identifier: it has two hexadecimal digits for each byte";
            assert_eq!(error.to_string(), format!("{text:?} {why}"));
        }
    }

    #[test]
    fn an_identifier_of_the_low_bits_drops_the_others() {
        assert_eq!(Identifier::low(1, 0x1234), Identifier::new(1, 0x34));
        assert_eq!(Identifier::low(16, u128::MAX), Identifier::new(16, u128::MAX));
    }

    #[test]
    #[should_panic(expected = "the value does not fit")]
    fn a_value_too_large_for_its_bytes_panics() {
        Identifier::new(1, 0x100);
    }
}
