//! The boards that Microsim has, as the texts of their board files.
//!
//! [`load`](crate::load) takes such a text as it takes any other. A board file
//! names one of these boards by its name, as in
//! `board = "arduino-uno-r3-sans-usb"`.
//!
//! The chips of a board have to be there: those of the Arduino Uno take the
//! feature `avr` of `microsim-builder` or of `microsim`.
//!
//! ```
//! use microsim_board::{boards, load};
//!
//! let uno = load(boards::ARDUINO_UNO_R3_SANS_USB)?;
//! assert!(uno.file().pins.contains_key("D13"));
//! # Ok::<(), microsim_board::file::Error>(())
//! ```

/// The Arduino Uno R3 without its USB bridge.
///
/// The firmware is for the ATmega328P, and starts at address 0: there is no
/// boot loader. The end of the file lists what else is left out.
pub const ARDUINO_UNO_R3_SANS_USB: &str = include_str!("../boards/arduino-uno-r3-sans-usb.toml");

/// Every board, by its name.
pub const ALL: &[(&str, &str)] = &[("arduino-uno-r3-sans-usb", ARDUINO_UNO_R3_SANS_USB)];

/// The board file of the board `name`, if Microsim has it.
pub fn find(name: &str) -> Option<&'static str> {
    ALL.iter().find(|(other, _)| *other == name).map(|&(_, text)| text)
}
