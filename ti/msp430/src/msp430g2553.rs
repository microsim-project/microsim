//! The MSP430G2553, built from its description in `chips/x2xx`.
//!
//! # Errata
//!
//! SLAZ440K lists the same advisories for revisions A, B and C. The models
//! take them in as follows.
//!
//! - BCL12, DCO switches that can stop it: undefined, see [`crate::bcs`].
//! - CPU4, PUSH of the constant generator's 4 and 8: the core faults, as what
//!   it pushes is unpredictable.
//! - EEM20, a debugger clearing flags: does not apply. A read by a test bench
//!   is a real access, with the effects of one.
//! - SYS15, LPM3 and LPM4 currents: does not apply, as supply current is not
//!   modelled.
//! - TA12, TA16, TA21 and TAB22: see [`crate::timer_a`].
//! - USCI20, a multi-master transmitter whose slave stretches the ACK, and
//!   USCI29, a call to TRAPINT as an I2C flag clears itself: not detected.
//! - USCI22, USCI25, USCI26, USCI30, USCI34 and USCI35: see [`crate::i2c`].
//! - USCI23 and USCI24, automatic baud rate detection: do not apply, as UCABDEN
//!   is not modelled and faults.
//! - USCI40, a USCI_A SPI slave with UCCKPH set: see [`crate::spi`].
//! - XOSC5, a failing crystal that LFXT1's fault detection misses: does not
//!   apply, as the crystal of a board does not fail.

use std::sync::OnceLock;

use microsim_desc::Chip;

pub use crate::bcs::Calibrated;
pub use crate::chip::{Config, Mcu, Standalone};
pub use crate::tlv::Adc10Calibration;
pub use microsim_core::param::Param;
pub use microsim_core::sim::Stop;

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| crate::x2xx::msp430g2553().unwrap_or_else(|error| panic!("{error}")))
}
