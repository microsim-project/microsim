//! The protocols of the buses that parts and chips share, at the level of
//! their pins.
//!
//! | Module      | Bus                                                    |
//! |-------------|--------------------------------------------------------|
//! | [`can`]     | CAN: frames, bit timing, and a node                    |
//! | [`i2c`]     | I²C: a target, and the registers behind one            |
//! | [`i2s`]     | I²S and TDM audio: a receiver and a transmitter        |
//! | [`onewire`] | 1-Wire: a target                                       |
//! | [`sd`]      | SD cards: the checksums                                |
//! | [`spi`]     | SPI: a target                                          |
//! | [`usb`]     | USB: signalling, packets and transactions              |
//!
//! I²C, I²S, 1-Wire and SPI each have a `testing` module with a bench that
//! stands in for the controller. The parts that speak these protocols, such as
//! the W25Q16JV, are in `microsim-parts`, and the USB host is in
//! `microsim-devices`.

pub mod can;
mod context;
pub mod i2c;
pub mod i2s;
pub mod onewire;
pub mod sd;
pub mod spi;
pub mod usb;

pub use context::Context;
