//! Why a chip cannot be built.

use std::fmt;

use microsim_desc as desc;

/// Why a chip cannot be built from a description.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// The description's files could not be read.
    Description(desc::Error),
    /// The description gives something our models do not fit.
    Unsupported(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Description(error) => write!(f, "cannot read the description: {error}"),
            Error::Unsupported(why) => write!(f, "cannot build the chip: {why}"),
        }
    }
}

impl std::error::Error for Error {}

impl From<desc::Error> for Error {
    fn from(error: desc::Error) -> Self {
        Error::Description(error)
    }
}
