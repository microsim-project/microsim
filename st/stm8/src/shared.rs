//! What the peripherals of an STM8 chip share, which a reset puts back.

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
}

impl Default for Shared {
    /// As after reset: SWIM has its pin, and every gate is open. RM0016
    /// rev 14, sections 1.3.3 and 9.5.
    fn default() -> Shared {
        Shared { swim_disabled: false, gates: [0xFF; 2], held: [0; 2] }
    }
}
