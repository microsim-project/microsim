//! Why a part cannot be set up as a test asks.

use std::fmt;

use crate::param::SetError;

/// What a test sets of a part before it is built.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Item {
    /// A parameter of its datasheet, by its symbol.
    Parameter,
    /// A fuse, by its name.
    Fuse,
    /// An option of the option bytes, by its name.
    Option,
    /// The silicon revision, by its name.
    Revision,
    /// A memory that a programmer writes, by its name.
    Memory,
    /// What a memory chip holds.
    Contents,
    /// The unique ID.
    UniqueId,
    /// A word that production programmed, by its address.
    FactoryWord,
}

impl fmt::Display for Item {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Item::Parameter => "parameter",
            Item::Fuse => "fuse",
            Item::Option => "option",
            Item::Revision => "revision",
            Item::Memory => "memory",
            Item::Contents => "contents",
            Item::UniqueId => "unique ID",
            Item::FactoryWord => "factory word",
        })
    }
}

/// Why a part cannot be set up as asked, before it is built.
///
/// ```
/// use microsim_core::param::{Parameters, Row, SetError, Table};
/// use microsim_core::part::SetupError;
/// use microsim_core::sim::Time;
///
/// const TABLE: Table = Table { rows: &[Row::at_most("tpd", Time::from_ns(23))] };
///
/// let error = Parameters::new(TABLE).param("tpd", "24 ns").unwrap_err();
/// assert!(matches!(error, SetupError::Parameter { error: SetError::Outside { .. }, .. }));
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SetupError {
    /// The part has no `item` of the name.
    Unknown {
        /// The part or its chip, where the one asked knows it.
        part: Option<String>,
        item: Item,
        name: String,
        /// The names there are.
        known: Vec<String>,
    },
    /// The part has no such thing as `item` at all, or it is not set this way.
    Unsupported { item: Item, why: String },
    /// The parameter `symbol` does not take the value.
    Parameter { symbol: String, error: SetError },
    /// The fuse or option `name` has too few bits for the value.
    Bits { item: Item, name: String, bits: u32, value: u32 },
    /// The unique ID or the contents have another number of bytes.
    Bytes {
        /// The part, where the one asked knows it.
        part: Option<String>,
        item: Item,
        bytes: usize,
        given: usize,
    },
}

impl SetupError {
    /// The part or chip `part` has no `item` called `name`, only `known`.
    pub fn unknown<K: Into<String>>(
        part: &str,
        item: Item,
        name: impl Into<String>,
        known: impl IntoIterator<Item = K>,
    ) -> SetupError {
        let known = known.into_iter().map(Into::into).collect();
        SetupError::Unknown { part: Some(part.to_owned()), item, name: name.into(), known }
    }

    /// The part has no `item` to set, or not this way, because of `why`.
    pub fn unsupported(item: Item, why: impl Into<String>) -> SetupError {
        SetupError::Unsupported { item, why: why.into() }
    }
}

impl fmt::Display for SetupError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SetupError::Unknown { item: Item::Memory, name, known, .. } => {
                write!(f, "{name} is not a memory to program")?;
                match &known[..] {
                    [] => Ok(()),
                    [only] => write!(f, ": that is {only}"),
                    known => write!(f, ": those are {}", known.join(", ")),
                }
            }
            SetupError::Unknown { part, item, name, known } => {
                if let Some(part) = part {
                    write!(f, "the {part} has ")?;
                }
                write!(f, "no {item} {name}")?;
                // The addresses of a chip's factory words are too many to read.
                if !known.is_empty() && *item != Item::FactoryWord {
                    write!(f, ", only {}", known.join(", "))?;
                }
                Ok(())
            }
            SetupError::Unsupported { why, .. } => f.write_str(why),
            SetupError::Parameter { symbol, error } => write!(f, "parameter {symbol}: {error}"),
            SetupError::Bits { item, name, bits, value } => {
                write!(f, "{item} {name} has {bits} bits, too few for {value:#b}")
            }
            SetupError::Bytes { item: Item::Contents, bytes, given, .. } => {
                write!(f, "it holds {bytes} bytes, not {given}")
            }
            SetupError::Bytes { part, item, bytes, given } => {
                write!(f, "the {item}")?;
                if let Some(part) = part {
                    write!(f, " of the {part}")?;
                }
                write!(f, " has {bytes} bytes, not {given}")
            }
        }
    }
}

impl std::error::Error for SetupError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            SetupError::Parameter { error, .. } => Some(error),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_name_that_a_part_lacks_is_answered_with_those_it_has() {
        let error = |item, known: &[&str]| {
            SetupError::unknown("ATmega328P", item, "X", known.iter().copied()).to_string()
        };
        assert_eq!(error(Item::Fuse, &["A", "B"]), "the ATmega328P has no fuse X, only A, B");
        assert_eq!(error(Item::Fuse, &[]), "the ATmega328P has no fuse X");
        assert_eq!(
            error(Item::Memory, &["a", "b"]),
            "X is not a memory to program: those are a, b"
        );
        assert_eq!(error(Item::Memory, &["a"]), "X is not a memory to program: that is a");
        assert_eq!(error(Item::Memory, &[]), "X is not a memory to program");
    }

    #[test]
    fn a_value_of_another_size_is_answered_with_the_size_it_has_to_have() {
        let name = "CKSEL".to_owned();
        let error = SetupError::Bits { item: Item::Fuse, name, bits: 4, value: 16 };
        assert_eq!(error.to_string(), "fuse CKSEL has 4 bits, too few for 0b10000");
        let bytes = |part: Option<&str>, item| {
            SetupError::Bytes { part: part.map(Into::into), item, bytes: 12, given: 16 }.to_string()
        };
        let id = bytes(Some("STM32C031"), Item::UniqueId);
        assert_eq!(id, "the unique ID of the STM32C031 has 12 bytes, not 16");
        assert_eq!(bytes(None, Item::Contents), "it holds 12 bytes, not 16");
    }

    #[test]
    fn a_value_that_a_parameter_does_not_take_is_the_source_of_the_error() {
        let error = SetupError::Parameter { symbol: "R".into(), error: SetError::ZeroResistance };
        let source = std::error::Error::source(&error).unwrap();
        assert_eq!(source.downcast_ref(), Some(&SetError::ZeroResistance));
    }
}
