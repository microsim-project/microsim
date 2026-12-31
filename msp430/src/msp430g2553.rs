//! The MSP430G2553, built from its description in `chips/x2xx`.
//!
//! # Errata
//!
//! SLAZ440K lists the same advisories for revisions A, B and C. The models
//! take them in as follows.
//!
//! - BCL12, DCO switches that can stop it: undefined, but for the sequence that
//!   loads the calibration constants.
//! - CPU4, PUSH of the constant generator's 4 and 8: the core faults, as what
//!   it pushes is unpredictable.
//! - EEM20, a debugger clearing flags: does not apply. A read by a test bench
//!   is a real access, with the effects of one.
//! - SYS15, LPM3 and LPM4 currents: does not apply, as supply current is not
//!   modelled.
//! - TA12, a compare lost after a write of TAR + 1, and TAB22, TACTL and TAIV
//!   after a watchdog PUC: undefined.
//! - TA16 and TA21, the first count after TACLR: modelled.
//! - USCI20, USCI22, USCI26, USCI29, USCI30 and USCI34, of I2C mode: undefined.
//! - USCI25, UCBxTXIFG after a NACK during a repeated START: reading it is a
//!   finding, and an enabled UCBxTXIE faults.
//! - USCI35, a repeated START in standard mode with SCL above 50 kHz: a finding
//!   of its setup time.
//! - USCI23 and USCI24, automatic baud rate detection: do not apply, as UCABDEN
//!   is not modelled and faults.
//! - USCI40, a USCI_A SPI slave with UCCKPH set: undefined.
//! - XOSC5, a failing crystal that LFXT1's fault detection misses: does not
//!   apply, as the crystal of a board does not fail.

use std::sync::OnceLock;

pub use microsim_core::param::Param;
pub use microsim_core::sim::Stop;
use microsim_desc::Chip;

pub use crate::bcs::Calibrated;
pub use crate::chip::{Config, Mcu, Standalone};
pub use crate::tlv::Adc10Calibration;

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| crate::x2xx::msp430g2553().unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests {
    /// Every register has its bits, those that the figures of SLAU144K name,
    /// so that TI's header can witness them.
    #[test]
    fn every_register_has_its_bits() {
        let registers = super::device().peripherals.iter().flat_map(|p| {
            p.registers.iter().filter(|r| r.bits.is_none()).map(move |r| (&p.name, &r.name))
        });
        assert_eq!(registers.collect::<Vec<_>>(), [] as [(&String, &String); 0]);
    }
}
