//! What the peripherals of an STM8 chip share, which a reset puts back.

use crate::lsi::{Lsi, Oscillator};

/// What one peripheral sets and others act on.
#[derive(Clone, Debug)]
pub struct Shared {
    /// CFG_GCR.SWD: SWIM is disabled, so that its pin is the port's.
    /// RM0016 rev 14, section 1.3.3.
    pub swim_disabled: bool,
    /// CLK_PCKENR1 and CLK_PCKENR2: the peripheral clock gates, see
    /// [`crate::gate`].
    pub gates: [u8; 2],
    /// The gates of the peripherals that are running, which stay open.
    pub held: [u8; 2],
    /// The LSI, see [`crate::lsi`].
    pub lsi: Oscillator,
}

impl Shared {
    /// As after reset, with the LSI `lsi`: SWIM has its pin, every gate is
    /// open, and the LSI is off. RM0016 rev 14, sections 1.3.3, 9.5 and
    /// 9.9.1.
    pub fn new(lsi: Lsi) -> Shared {
        Shared { swim_disabled: false, gates: [0xFF; 2], held: [0; 2], lsi: Oscillator::new(lsi) }
    }
}
