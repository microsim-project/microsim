//! What the peripherals of an STM8 chip share, which a reset puts back.

/// What one peripheral sets and others act on.
#[derive(Clone, Debug, Default)]
pub struct Shared {
    /// CFG_GCR.SWD: SWIM is disabled, so that its pin is the port's.
    /// RM0016 rev 14, section 1.3.3.
    pub swim_disabled: bool,
}
