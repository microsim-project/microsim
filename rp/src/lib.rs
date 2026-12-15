//! Raspberry Pi's microcontrollers for Microsim.
//!
//! So far this is the RP2040, in [`rp2040`]: its core and memories, with
//! every peripheral on the bus but none of them modelled.

use std::fmt;

pub mod rp2040;

/// Why a chip cannot be built.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    pub message: String,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for Error {}

impl From<microsim_chipdesc::Error> for Error {
    fn from(error: microsim_chipdesc::Error) -> Error {
        Error { message: error.to_string() }
    }
}

fn error<T>(message: impl Into<String>) -> Result<T, Error> {
    Err(Error { message: message.into() })
}
