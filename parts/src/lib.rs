//! Models of real parts that sit on a board around a chip, written from
//! their datasheets.
//!
//! A part is held to its datasheet. What firmware does that the datasheet
//! forbids, such as missing a setup time, is a
//! [`Finding`](microsim_core::Finding). What the model does not cover stops
//! the run with a [`Fault`](microsim_core::Fault) that names it. The
//! documentation and tests of each part cite the document they follow.
//!
//! Parts are written as `async` tasks on pins, with
//! [`microsim_logic`]'s [`In`](microsim_logic::In) and
//! [`Out`](microsim_logic::Out). Each family is behind a feature:
//!
//! | Feature  | Parts                                                                        |
//! |----------|------------------------------------------------------------------------------|
//! | `memory` | [`w25q16jv`]: serial flash. [`eeprom_24xx`]: I²C EEPROMs                     |
//! | `io`     | [`mcp23017`], [`mcp23s17`], [`pcf8574`]: I/O expanders. [`pca9685`]: I²C PWM |
//! | `rtc`    | [`ds3231`]: I²C real-time clock                                              |
//! | `sensor` | [`ds18b20`]: 1-Wire thermometer                                              |
//!
//! Parts on a bus share its protocol: [`i2c`] for I²C, [`onewire`] for
//! 1-Wire and [`spi`] for SPI.

#[cfg(feature = "sensor")]
pub mod ds18b20;
#[cfg(feature = "rtc")]
pub mod ds3231;
#[cfg(feature = "memory")]
pub mod eeprom_24xx;
pub mod i2c;
#[cfg(feature = "io")]
pub mod mcp23017;
#[cfg(feature = "io")]
pub mod mcp23s17;
#[cfg(feature = "io")]
mod mcp23x17;
pub mod onewire;
#[cfg(feature = "io")]
pub mod pca9685;
#[cfg(feature = "io")]
pub mod pcf8574;
pub mod spi;
#[cfg(feature = "memory")]
pub mod w25q16jv;
