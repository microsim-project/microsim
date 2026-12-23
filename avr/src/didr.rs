//! The Digital Input Disable Registers, DIDRn, of the ADC and the analog
//! comparator.
//!
//! "When this bit is written logic one, the digital input buffer on the
//! corresponding ADC pin is disabled. The corresponding PIN Register bit will
//! always read as zero when this bit is set" (DS40002061B section 24.9.5, and
//! 23.3.3 for AIN0 and AIN1. DS40002211A sections 25.2.3, 26.8.6 and 26.8.7,
//! and Atmel-7799E section 22.2.3 say the same). So everything on the pin's
//! digital input reads 0: PINx, and the peripherals that have the pin as an
//! input, such as Timer/Counter1 on T1. The analog functions go on, and so does
//! the TWI, whose SCL and SDA are analog inputs (DS40002061B table 14-7).
//!
//! An external or pin change interrupt that is enabled on a pin whose input is
//! disabled is a fault. The text says that the input is disabled, but
//! DS40002061B tables 14-7 and 14-8 have an enabled pin change interrupt keep
//! it on: DIEOE is PCINTn • PCIE1 + ADCnD, and DIEOV is PCINTn • PCIE1. The
//! tables of the ATmega2560 do not have DIDRn at all. Atmel-7799E table 12-11
//! has an AIN0 ENABLE in both signals of PD1, beside INT1 ENABLE in DIEOE, and
//! does not say what it is.
// TODO: measure on hardware what the input reads with both.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::InputId;

use crate::Shared;

/// The digital inputs that a register's bits disable, by bit, or `None` where
/// it has no such bit.
pub type Bits = [Option<InputId>; 8];

/// What DIDRn and the interrupts have to know of each other, as part of
/// [`Shared`].
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Inputs {
    /// Those that a DIDRn disables.
    disabled: Vec<InputId>,
    /// Those of the enabled external and pin change interrupts.
    interrupting: Vec<InputId>,
}

impl Inputs {
    /// Fault if an interrupt is enabled on a disabled input.
    fn check(&self) -> Result<(), PeripheralFault> {
        if self.disabled.iter().any(|input| self.interrupting.contains(input)) {
            return Err(PeripheralFault::Undefined {
                what: "an external or pin change interrupt on a pin whose digital input is \
                       disabled (DIDRn)",
            });
        }
        Ok(())
    }
}

/// Note that `inputs` are those of the enabled external and pin change
/// interrupts, and fault if one is disabled.
pub(crate) fn interrupts_enabled(
    inputs: Vec<InputId>,
    cx: &mut BusCx,
) -> Result<(), PeripheralFault> {
    if cx.shared::<Shared>().inputs.interrupting != inputs {
        cx.shared_mut::<Shared>().inputs.interrupting = inputs;
    }
    cx.shared::<Shared>().inputs.check()
}

/// One DIDRn.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Didr {
    bits: Bits,
    value: u8,
}

impl Didr {
    pub(crate) fn new(bits: Bits) -> Didr {
        Didr { bits, value: 0 }
    }

    pub(crate) fn read(&self) -> u8 {
        self.value
    }

    /// Write the register. Its reserved bits only read as zero.
    pub(crate) fn write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let before = self.value;
        self.value = 0;
        for (bit, input) in self.bits.iter().enumerate() {
            let Some(input) = *input else { continue };
            let disable = value & 1 << bit;
            self.value |= disable;
            if disable == before & 1 << bit {
                continue;
            }
            cx.enable_input(input, disable == 0);
            let disabled = &mut cx.shared_mut::<Shared>().inputs.disabled;
            if disable == 0 {
                disabled.retain(|&other| other != input);
            } else {
                disabled.push(input);
            }
        }
        cx.shared::<Shared>().inputs.check()
    }

    /// Enable the inputs again that were disabled before a reset, which clears
    /// the register.
    pub(crate) fn start(&self, cx: &mut BusCx) {
        for &input in self.bits.iter().flatten() {
            if !cx.nets.is_input_enabled(input) {
                cx.enable_input(input, true);
            }
        }
    }
}

#[cfg(test)]
mod tests;
