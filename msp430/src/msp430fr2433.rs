//! The MSP430FR2433, built from its description in `chips/fr2xx`.
//!
//! The chip is not complete yet: see [`crate::fr2xx::chip`] for what has a
//! model.
//!
//! # Errata
//!
//! SLAZ664S lists BSL18 for revision A alone and the other advisories for
//! revisions A, B and C. [`Config::revision`] builds the chip as one. The
//! models take them in as follows.
//!
//! - ADC50, of the temperature sensor in LPM3: does not apply, as the
//!   temperature sensor faults, see [`crate::fr2xx::adc`].
//! - ADC63, ADCHI and ADCLO reset by a byte write to ADCCTL2's upper byte: such
//!   a write is undefined, see [`crate::fr2xx::adc`].
//! - BSL18, a blank chip that does not invoke the boot loader: see
//!   [`crate::fr2xx::chip`].
//! - CPU21, CPU22, CPU40 and CPU46: see [`crate::cpux`].
//! - CS13, GC4, GC5 and PMM32, lockups and spurious bit errors in FRAM as the
//!   chip enters or leaves a low-power mode, or runs above 12 MHz: findings of
//!   the chip, see [`crate::fr2xx::chip`].
//! - EEM23, wrong triggers of the debugger's EEM: does not apply, as the EEM is
//!   not modelled.
//! - PORT28, TEST's pulldown with SYSRSTRE cleared: see
//!   [`crate::fr2xx::reset`].
//! - RTC15, of the RTC counter switching from a stopped XT1CLK: does not apply,
//!   as the RTC counting XT1CLK faults, see [`crate::fr2xx::rtc`].
//! - USCI42, a UART's UCTXCPTIFG: see [`crate::uart`].
//! - USCI45, USCI47 and USCI50: see [`crate::fr2xx::eusci_b`].

use std::sync::OnceLock;

pub use microsim_core::param::Param;
pub use microsim_core::sim::Stop;
use microsim_desc::Chip;

pub use crate::fr2xx::chip::{Config, Mcu, Standalone};

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| crate::fr2xx::msp430fr2433().unwrap_or_else(|error| panic!("{error}")))
}
