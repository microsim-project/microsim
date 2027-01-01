//! Espressif's microcontrollers for Microsim.
//!
//! So far this is the ESP32-C3, in [`esp32c3`], of which the core and some of
//! the peripherals have a model. Each chip needs its feature, and none is on by
//! default.

#[cfg(feature = "esp32c3")]
mod ana_i2c;
#[cfg(feature = "esp32c3")]
mod apb_ctrl;
#[cfg(feature = "esp32c3")]
mod assist_debug;
#[cfg(feature = "esp32c3")]
mod block;
#[cfg(feature = "esp32c3")]
pub mod blueprint;
#[cfg(feature = "esp32c3")]
mod clocks;
#[cfg(feature = "esp32c3")]
mod efuse;
#[cfg(feature = "esp32c3")]
pub mod esp32c3;
#[cfg(feature = "esp32c3")]
mod external;
#[cfg(feature = "esp32c3")]
mod gpio;
#[cfg(feature = "esp32c3")]
mod io_mux;
#[cfg(feature = "esp32c3")]
mod pads;
#[cfg(feature = "esp32c3")]
mod radio;
#[cfg(feature = "esp32c3")]
mod random;
#[cfg(feature = "esp32c3")]
mod registers;
#[cfg(feature = "esp32c3")]
mod rom;
#[cfg(feature = "esp32c3")]
mod rtc_cntl;
#[cfg(feature = "esp32c3")]
mod saradc;
#[cfg(feature = "esp32c3")]
mod sensitive;
#[cfg(feature = "esp32c3")]
mod sha;
#[cfg(feature = "esp32c3")]
mod sigma_delta;
#[cfg(feature = "esp32c3")]
mod signals;
#[cfg(feature = "esp32c3")]
mod system;
#[cfg(feature = "esp32c3")]
mod systimer;
#[cfg(feature = "esp32c3")]
mod timg;
#[cfg(feature = "esp32c3")]
mod uart;
#[cfg(feature = "esp32c3")]
mod usb_device;
#[cfg(feature = "esp32c3")]
mod watchdog;

use microsim_desc::{Chip, Error};

/// The descriptions of the chips this crate models, as the registry of
/// parts by name lists them.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[
    #[cfg(feature = "esp32c3")]
    esp32c3::description,
];

/// What the peripherals of a chip share.
#[cfg(feature = "esp32c3")]
#[derive(Clone)]
struct Shared {
    pads: pads::Pads,
    clocks: clocks::Clocks,
    /// The strapping pins have the chip boot from the flash, and with it the
    /// flash boot protection of the watchdogs. The GPIO samples them.
    boots_from_flash: bool,
    /// SRAM 0 is the cache's. [`sensitive`] sets it.
    cache_has_sram0: bool,
}
