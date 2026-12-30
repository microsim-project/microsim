//! Nordic's microcontrollers for Microsim.
//!
//! So far this is the nRF52840, in [`nrf52840`].

pub mod blueprint;
mod clock;
mod clock_power;
mod easydma;
mod egu;
mod ficr;
mod fpu;
mod gpio;
mod gpiote;
mod interface;
mod lfclk;
pub mod nrf52840;
mod nvmc;
mod pads;
mod power;
mod ppi;
mod pwm;
mod reset;
mod rng;
mod rtc;
mod saadc;
mod serial;
mod spi;
mod spim;
mod spis;
mod temp;
mod timer;
mod twi;
mod twi_bus;
mod twis;
mod uarte;
mod unmodelled;
mod wdt;

use microsim_desc::{Chip, Error};

/// The descriptions of the chips this crate models, as the registry of
/// parts by name lists them.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[nrf52840::description];

/// What the peripherals of a chip share.
#[derive(Clone)]
struct Shared {
    events: ppi::Events,
    lfclk: lfclk::Lfclk,
    pads: pads::Pads,
    /// The pins as they were when the chip went into System OFF, for the GPIO.
    kept: Option<pads::Pads>,
    /// The power-fail comparator warns.
    pofwarn: bool,
}
