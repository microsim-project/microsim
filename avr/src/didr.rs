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
//! DS40002061B tables 14-7 and 14-8 have an enabled pin change interrupt keep
//! the input on all the same: DIEOE is PCINTn • PCIE1 + ADCnD, and DIEOV is
//! PCINTn • PCIE1. The tables of the ATmega2560 do not have DIDRn at all, but
//! an ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/analog-edges.c`)
//! does as those of the ATmega328P: PINK0 reads 0 with ADC8D set, and with
//! PCINT16 set too, and the level of the pin once PCIE2 is set as well. The pin
//! change logic sees the input as PINx does. With PCIE2 clear, clearing ADC8D
//! of the high pin sets PCIF2, and setting it again does too. With PCIE2 set,
//! neither does.
//!
//! An external interrupt that is enabled on a pin whose input is disabled is a
//! fault. Only the ATmega16U2 has such pins. Its Atmel-7799E table 12-10 has
//! an enabled INT6 keep the input of PD6 on, as the pin change interrupts do,
//! but table 12-11 has an AIN0 ENABLE in both signals of PD1, beside INT1
//! ENABLE in DIEOE, and does not say what it is.
//!
//! The ATtiny25, 45 and 85 are at odds over a disabled input whose pin change
//! interrupt, or the USI's start condition interrupt, is enabled. doc2586Q
//! section 17.13.5 has it "always read as zero", and tables 10-4 and 10-5 have
//! DIEOV be ADCnD, which would disable the input of every pin with a pin change
//! interrupt alone, and so has likely lost a bar. It is a fault on them.
//! DS40002307A section 14.12.5 and tables 10-4 and 10-5 have the ATtiny13A so
//! too, and doc8246B section 17.1.2 and table 10-7 the ATtiny2313A's AIN0 and
//! AIN1.
//!
//! On the ATtiny4, 5, 9 and 10 an enabled INT0 keeps the input of PB2 on, as
//! the pin change interrupts do: INT0 is in both DIEOE and DIEOV of DS40002060A
//! table 11-4.
// TODO: measure on an ATmega16U2, and on an ATtiny85, what the input reads with
// both.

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
    /// Those of the enabled external interrupts.
    external: Vec<InputId>,
    /// Those of the enabled pin change interrupts, which keep their inputs on.
    pin_changes: Vec<InputId>,
    /// Those that the USI keeps on.
    usi: Vec<InputId>,
    /// Those of the USARTs' receivers with start frame detection, which it
    /// keeps on.
    receivers: Vec<InputId>,
    /// Whether it is not known that those interrupts keep a disabled input on.
    undecided: bool,
    /// Whether an enabled external interrupt keeps its input on too.
    external_keeps: bool,
}

impl Inputs {
    /// Whether `input` is on as the registers have it.
    fn on(&self, input: InputId) -> bool {
        !self.disabled.contains(&input)
            || self.pin_changes.contains(&input)
            || self.external_keeps && self.external.contains(&input)
            || self.usi.contains(&input)
            || self.receivers.contains(&input)
    }

    /// Fault if an external interrupt is enabled on a disabled input, unless
    /// it keeps it on.
    fn check(&self) -> Result<(), PeripheralFault> {
        if !self.external_keeps && self.disabled.iter().any(|input| self.external.contains(input)) {
            return Err(PeripheralFault::Undefined {
                what: "an external interrupt on a pin whose digital input is disabled (DIDRn)",
            });
        }
        let kept = |input| self.pin_changes.contains(input) || self.usi.contains(input);
        if self.undecided && self.disabled.iter().any(kept) {
            return Err(PeripheralFault::Undefined {
                what: "a pin change or start condition interrupt on a pin whose digital input is \
                       disabled (DIDRn)",
            });
        }
        Ok(())
    }
}

/// Change the inputs as `change` does, switch on and off those that it
/// switches, and fault if an external interrupt is then enabled on a disabled
/// input.
fn update(cx: &mut BusCx, change: impl FnOnce(&mut Inputs)) -> Result<(), PeripheralFault> {
    let before = cx.shared::<Shared>().inputs.clone();
    let mut after = before.clone();
    change(&mut after);
    if after == before {
        return Ok(());
    }
    let mut touched: Vec<InputId> = [&before, &after]
        .into_iter()
        .flat_map(|inputs| {
            let Inputs { disabled, external, pin_changes, usi, receivers, .. } = inputs;
            [disabled, external, pin_changes, usi, receivers]
        })
        .flatten()
        .copied()
        .collect();
    touched.sort_unstable();
    touched.dedup();
    for input in touched.into_iter().filter(|&input| before.on(input) != after.on(input)) {
        cx.input_enable(input, after.on(input));
    }
    let checked = after.check();
    cx.shared_mut::<Shared>().inputs = after;
    checked
}

/// Note that `external` are the inputs of the enabled external interrupts, and
/// `pin_changes` those of the enabled pin change interrupts, and fault if an
/// external interrupt is enabled on a disabled input.
pub(crate) fn interrupts_enabled(
    external: Vec<InputId>,
    pin_changes: Vec<InputId>,
    cx: &mut BusCx,
) -> Result<(), PeripheralFault> {
    update(cx, |inputs| {
        inputs.external = external;
        inputs.pin_changes = pin_changes;
    })
}

/// Note that the USI keeps the inputs `usi` on. DS40002269A tables 10-4 and
/// 10-5 have USISIE in DIEOE and DIEOV of the pins of SDA and SCL.
pub(crate) fn usi_enabled(usi: Vec<InputId>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
    update(cx, |inputs| inputs.usi = usi)
}

/// Note whether a USART's start frame detection keeps its input `rxd` on.
/// Doc8495H table 10-4 has RXENn and SFDEn in DIEOE and DIEOV of the pin of
/// RXDn.
pub(crate) fn receiver_enabled(
    rxd: InputId,
    keeps: bool,
    cx: &mut BusCx,
) -> Result<(), PeripheralFault> {
    update(cx, |inputs| {
        inputs.receivers.retain(|&other| other != rxd);
        inputs.receivers.extend(keeps.then_some(rxd));
    })
}

/// Have an enabled pin change or start condition interrupt on a disabled input
/// be a fault.
pub(crate) fn interrupts_undecided(cx: &mut BusCx) {
    cx.shared_mut::<Shared>().inputs.undecided = true;
}

/// Have an enabled external interrupt keep a disabled input on.
pub(crate) fn external_interrupts_keep(cx: &mut BusCx) {
    cx.shared_mut::<Shared>().inputs.external_keeps = true;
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
        let mut changed = Vec::new();
        for (bit, input) in self.bits.iter().enumerate() {
            let Some(input) = *input else { continue };
            let disable = value & 1 << bit;
            self.value |= disable;
            if disable != before & 1 << bit {
                changed.push((input, disable != 0));
            }
        }
        update(cx, |inputs| {
            for (input, disable) in changed {
                inputs.disabled.retain(|&other| other != input);
                if disable {
                    inputs.disabled.push(input);
                }
            }
        })
    }

    /// Enable the inputs again that were disabled before a reset, which clears
    /// the register.
    pub(crate) fn start(&self, cx: &mut BusCx) {
        for &input in self.bits.iter().flatten() {
            if !cx.nets.is_input_enabled(input) {
                cx.input_enable(input, true);
            }
        }
    }
}

#[cfg(test)]
mod tests;
