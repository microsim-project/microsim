//! NXP's LPC microcontrollers for Microsim.
//!
//! So far this is the LPC55S69, in [`lpc55s69`].

mod adc;
mod anactrl;
pub mod blueprint;
mod boot;
mod bus;
mod clocks;
mod comparator;
mod cpu1;
mod crc;
mod ctimer;
mod dma;
mod fifos;
mod flash;
mod flexcomm;
mod gint;
mod gpio;
mod groups;
mod hashcrypt;
mod i2c;
mod inputmux;
mod inputs;
mod iocon;
pub mod lpc55s69;
mod mailbox;
mod mrt;
mod ostimer;
mod pads;
mod pfr;
mod pint;
mod pll;
mod plu;
mod pmc;
mod power;
mod prince;
mod puf;
mod reset_pin;
mod rng;
mod rom;
mod rtc;
mod sct;
mod security;
mod signals;
mod spi;
mod syscon;
mod usart;
mod usb;
mod usbhost;
mod usbphy;
mod utick;
mod wwdt;

use microsim_core::chip::DomainId;
use microsim_core::sim::Time;
use microsim_desc::{Chip, Error};

/// The descriptions of the chips this crate models, as the registry of
/// parts by name lists them.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[lpc55s69::description];

/// The address bit that divides Secure from Non-secure: memory and peripherals
/// are at an address with it and at the one without (UM11126 rev 2.8 section
/// 2.1.3).
const SECURE: u32 = 1 << 28;

/// What the peripherals of a chip share.
#[derive(Clone)]
struct Shared {
    gates: syscon::Gates,
    clocks: clocks::Tree,
    /// The domains of the function clocks, by [`clocks::Function::index`].
    function_clocks: [DomainId; clocks::FUNCTIONS],
    /// Since a reset, the last clock edge before it of each of
    /// [`clocks::ALWAYS_ON`], which goes on through it.
    always_on_edges: [Option<Time>; clocks::ALWAYS_ON.len()],
    /// The Flexcomm interfaces whose domain ticks twice in a period of the
    /// clock.
    doubled: [bool; pads::INTERFACES],
    pads: pads::Pads,
    /// AUX_BIAS of ANACTRL.
    aux_bias: u32,
    /// Whose the USB ports are.
    ports: usbhost::Ports,
    comparator: comparator::Registers,
    /// The pins of the pin interrupts.
    pin_inputs: inputmux::Selected,
    /// The capture inputs of the CTIMERs.
    captures: inputmux::Captures,
    /// The inputs of the SCTimer.
    sct_inputs: inputmux::SctInputs,
    /// The triggers and requests of the channels of DMA0 and DMA1.
    dma_inputs: [signals::Inputs; signals::DMAS],
    /// The rules of the secure AHB controller.
    security: security::Security,
    /// The keys that the PUF has put into the hold registers of the AES engine
    /// and PRINCE, in the order of their words, the least significant first.
    keys: [Vec<u32>; puf::KEYS],
    /// The registers of PRINCE.
    prince: prince::Registers,
    /// What the boot ROM starts the PUF with.
    activation_code: Option<Vec<u32>>,
    /// SWR_RESET resets the chip, by SWRRESETENABLE of the PMC.
    software_reset: bool,
    /// The low-power mode that the boot ROM goes into or is in.
    low_power: Option<power::LowPower>,
    /// The chip is in deep power-down mode, by this configuration, and what has
    /// woken it, as [`power::LowPower::sources`] has it.
    power_down: Option<power::LowPower>,
    woken_by: u64,
    /// The boot takes as long as after deep power-down mode.
    is_cold: bool,
    /// The highest frequency of the system clock that the chip is made for.
    max_hz: u64,
}

impl Shared {
    /// Whether what is behind `gate` has the clock of the bus, which stops in
    /// deep-sleep mode.
    fn has_bus_clock(&self, gate: syscon::Gate) -> bool {
        gate.check(&self.gates).is_ok() && !self.clocks.is_asleep()
    }
}
