//! The boards that Microsim has, as the texts of their board files.
//!
//! [`load`](crate::load) takes such a text as it takes any other. A board file
//! names one of these boards by its name, as in
//! `board = "arduino-uno-r3-sans-usb"`.
//!
//! The chips of a board have to be there: those of the Arduino Uno take the
//! feature `avr` of `microsim-registry` or of `microsim`, those of the
//! NUCLEO-G071RB the feature `stm32`, those of the Raspberry Pi Pico, the Pico
//! W and the Galactic Unicorn the feature `rp`, those of the XIAO nRF52840 the
//! feature `nrf`, and those of the ESP32-C3 Super Mini the feature `esp`.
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

/// The Raspberry Pi Pico W without its wireless chip, powered over USB.
///
/// The firmware and the boot ROM are given as for the [`RASPBERRY_PI_PICO`].
/// The pins of the RP2040 that go to the wireless chip are open, and so the
/// LED, which is on that chip, is not there. The end of the file lists what
/// else is left out.
pub const RASPBERRY_PI_PICO_W: &str = include_str!("../boards/raspberry-pi-pico-w.toml");

/// Pimoroni's Galactic Unicorn, 53 by 11 RGB LEDs on a Raspberry Pi Pico W,
/// powered over USB.
///
/// The firmware is for the RP2040 of the Pico W, whose boot ROM is given as the
/// memory `"rom"` of `"PICO1.U1"`. The LEDs are not simulated. That of row 10,
/// which is the top one, and column 0 is red while the pin `LA10` is high and
/// `LCR00` low, and green and blue with `LCG00` and `LCB00`. The `LedMatrix` of
/// `microsim-devices` tells how long each is lit. A low level on a button's
/// pin, such as `SWA`, presses it. The end of the file lists what is left out.
pub const GALACTIC_UNICORN: &str = include_str!("../boards/galactic-unicorn.toml");

/// The ESP32-C3 Super Mini, powered over USB.
///
/// The ESP32-C3 needs the image of its boot ROM, which [`Loader::memory`] takes
/// as the memory `rom` of `U1`. The firmware is all that the flash holds, the
/// boot loader, the partition table and the app, as Intel HEX by the flash's
/// own addresses. The pin `LED` is low while the blue LED is on, and a low
/// level on `RST` or `BOOT` presses that button. The end of the file lists what
/// is left out.
///
/// [`Loader::memory`]: crate::file::Loader::memory
pub const ESP32_C3_SUPER_MINI: &str = include_str!("../boards/esp32-c3-super-mini.toml");

/// The NUCLEO-G071RB without its ST-LINK.
///
/// The firmware is for the STM32G071RB. The pin `LD4` is high while the green
/// LED is on, and a low level on `B1` presses the blue button. The end of the
/// file lists what is left out.
pub const NUCLEO_G071RB: &str = include_str!("../boards/nucleo-g071rb.toml");

/// The Seeed Studio XIAO nRF52840, powered over USB.
///
/// The firmware is for the nRF52840, and starts at address 0 unless it brings a
/// boot loader: there is none on the board. The pins `LED_RED`, `LED_GREEN` and
/// `LED_BLUE` are low while the LED of that colour is on, and a low level on
/// `RESET` presses the button. The end of the file lists what is left out.
pub const XIAO_NRF52840: &str = include_str!("../boards/xiao-nrf52840.toml");

/// Every board, by its name.
pub const ALL: &[(&str, &str)] = &[
    ("arduino-uno-r3-sans-usb", ARDUINO_UNO_R3_SANS_USB),
    ("esp32-c3-super-mini", ESP32_C3_SUPER_MINI),
    ("galactic-unicorn", GALACTIC_UNICORN),
    ("nucleo-g071rb", NUCLEO_G071RB),
    ("raspberry-pi-pico", RASPBERRY_PI_PICO),
    ("raspberry-pi-pico-w", RASPBERRY_PI_PICO_W),
    ("xiao-nrf52840", XIAO_NRF52840),
];

/// The board file of the board `name`, if Microsim has it.
pub fn find(name: &str) -> Option<&'static str> {
    ALL.iter().find(|(other, _)| *other == name).map(|&(_, text)| text)
}
