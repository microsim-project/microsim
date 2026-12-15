//! The description of the single-board computer that comes with the
//! crate, in the files of `boards/sbc`: a W65C02S with RAM, ROM, a W65C22
//! and a W65C51N.

use microsim_chipdesc::{Chip, Error};

const FAMILY: &str = include_str!("../boards/sbc/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 2] = [
    ("w65c22", include_str!("../boards/sbc/w65c22.toml")),
    ("w65c51n", include_str!("../boards/sbc/w65c51n.toml")),
];

/// The board file of the single-board computer.
pub const SBC: &str = include_str!("../boards/sbc/sbc.toml");

/// A board of the family from the text of its board file, such as [`SBC`]
/// or an altered copy of it.
pub fn board(text: &str) -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, &KINDS, text)
}

/// The single-board computer's description.
pub fn sbc() -> Result<Chip, Error> {
    board(SBC)
}
