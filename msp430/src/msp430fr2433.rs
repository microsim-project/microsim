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
//!   temperature sensor faults.
//! - ADC63, ADCHI and ADCLO reset by a byte write to ADCCTL2's upper byte: such
//!   a write is undefined.
//! - BSL18, a blank chip that does not invoke the boot loader: see
//!   [`crate::fr2xx::chip`].
//! - CPU21, CPU22, CPU40 and CPU46: see [`crate::cpux`].
//! - CS13, GC4, GC5 and PMM32, lockups and spurious bit errors in FRAM as the
//!   chip enters or leaves a low-power mode, or runs above 12 MHz: findings of
//!   the chip, see [`crate::fr2xx::chip`].
//! - EEM23, wrong triggers of the debugger's EEM: does not apply, as the EEM is
//!   not modelled.
//! - PORT28, TEST's pulldown with SYSRSTRE cleared: TEST has no model, and
//!   clearing SYSRSTRE faults.
//! - RTC15, of the RTC counter switching from a stopped XT1CLK: does not apply,
//!   as the RTC counting XT1CLK faults.
//! - USCI42, a UART's UCTXCPTIFG, set at the end of each frame: modelled.
//! - USCI45, the clock stretching of an SPI master: does not apply, as BRCLK
//!   from any clock but SMCLK faults.
//! - USCI47, clearing UCSWRST of an SPI slave with UCCKPH set while its clock
//!   is not idle, and USCI50, writing UCxTXBUF while UCxSTE holds a 4-pin
//!   master inactive: undefined.

use std::sync::OnceLock;

pub use microsim_core::param::Param;
pub use microsim_core::sim::Stop;
use microsim_desc::Chip;

pub use crate::fr2xx::chip::{Config, Mcu, Standalone};
pub use crate::fr2xx::tlv::{AdcCalibration, Descriptors, ReferenceCalibration};

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| crate::fr2xx::msp430fr2433().unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests {
    /// Every register has its bits, those that the figures of SLAU445I name,
    /// so that TI's header can witness them. The TLV's are memory, the device
    /// descriptors of SLASE59F table 6-22, and have none.
    #[test]
    fn every_register_has_its_bits() {
        let peripherals = super::device().peripherals.iter().filter(|p| p.name != "TLV");
        let registers = peripherals.flat_map(|p| {
            p.registers.iter().filter(|r| r.bits.is_none()).map(move |r| (&p.name, &r.name))
        });
        assert_eq!(registers.collect::<Vec<_>>(), [] as [(&String, &String); 0]);
    }
}
