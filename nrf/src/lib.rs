//! Nordic's microcontrollers for Microsim.
//!
//! So far this is the nRF52840, in [`nrf52840`].

mod aar;
mod acl;
mod aes;
pub mod blueprint;
mod ccm;
mod ccm_aar;
mod clock;
mod clock_power;
mod comp;
mod easydma;
mod ecb;
mod egu;
mod errata;
mod ficr;
mod fpu;
mod gpio;
mod gpiote;
mod interface;
mod lfclk;
mod mwu;
pub mod nrf52840;
mod nvmc;
mod pads;
mod power;
mod ppi;
mod pwm;
mod qdec;
mod qspi;
mod radio;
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
mod usbd;
mod wait_states;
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
    /// The ports whose DETECT signal is high, or whose LDETECT is in its place:
    /// bit 0 for P0 and bit 1 for P1.
    detect: u8,
    /// The power-fail comparator warns.
    pofwarn: bool,
    /// The HFXO runs.
    hfxo: bool,
    usb: Usb,
    aes: aes::Core,
    /// The analog inputs that an enabled comparator has: bit n is AINn.
    compared: u8,
}

/// What the USBD and what is around it tell each other.
#[derive(Clone, Default)]
struct Usb {
    /// ENABLE of the USBD, which has the regulator of its supply run.
    is_enabled: bool,
    /// The regulator's output is ready.
    is_powered: bool,
    /// The workaround for erratum 187 lets the USBD be enabled.
    can_enable: bool,
}
