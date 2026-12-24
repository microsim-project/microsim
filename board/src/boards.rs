//! The boards that Microsim has, as the texts of their board files.
//!
//! [`load`](crate::load) takes such a text as it takes any other. A board file
//! names one of these boards by its name, as in
//! `board = "arduino-uno-r3-sans-usb"`.
//!
//! The chips of a board have to be there: those of the Arduino Uno take the
//! feature `avr` of `microsim-registry` or of `microsim`, and those of the
//! Raspberry Pi Pico the feature `rp`.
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

/// The Raspberry Pi Pico, powered over USB.
///
/// The firmware is for the RP2040, and goes into the flash. It is required, as
/// the flash's datasheet does not say what a new one holds. The RP2040 runs its
/// boot ROM first, whose image is not part of Microsim, so whoever loads the
/// board gives it, as the memory `"rom"` of `"U1"`:
///
/// ```no_run
/// use microsim_board::{boards, load};
/// use microsim_core::sim::Sim;
///
/// let mut sim = Sim::new();
/// let pico = load(boards::RASPBERRY_PI_PICO)?
///     .memory("U1", "rom", std::fs::read("b2.bin")?)
///     .firmware(std::fs::read("blink.elf")?)
///     .build(&mut sim)?;
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub const RASPBERRY_PI_PICO: &str = include_str!("../boards/raspberry-pi-pico.toml");

/// Every board, by its name.
pub const ALL: &[(&str, &str)] = &[
    ("arduino-uno-r3-sans-usb", ARDUINO_UNO_R3_SANS_USB),
    ("raspberry-pi-pico", RASPBERRY_PI_PICO),
];

/// The board file of the board `name`, if Microsim has it.
pub fn find(name: &str) -> Option<&'static str> {
    ALL.iter().find(|(other, _)| *other == name).map(|&(_, text)| text)
}
