//! INPUTMUX, the input multiplexing: UM11126 rev 2.8 chapter 18.
//!
//! It has the pins of the pin interrupts, PINTSEL0 to PINTSEL7. The inputs of
//! the timers, the DMA and the frequency measurement have no model.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::pads::NAMES;

const PINTSEL: u32 = 0xC0;

/// The pins that PINTSEL0 to PINTSEL7 select, by their numbers through both
/// ports, or [`NO_PIN`].
pub(crate) type Selected = [u32; 8];

/// "Pin number select [...] PIO0_0 to PIO1_31 correspond to numbers 0 to 63"
/// (table 374), and the value after reset, which none has.
const NO_PIN: u32 = 0x7F;

/// Table 374. By table 371 PINTSEL7 resets to 0x1F, which would select PIO0_31.
/// Table 374 and the SVD have all eight as 0x7F.
pub(crate) const RESET: Selected = [NO_PIN; 8];

pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "PINTSEL0", offset: PINTSEL, reset: Some(NO_PIN) },
    Modelled { name: "PINTSEL1", offset: PINTSEL + 4, reset: Some(NO_PIN) },
    Modelled { name: "PINTSEL2", offset: PINTSEL + 8, reset: Some(NO_PIN) },
    Modelled { name: "PINTSEL3", offset: PINTSEL + 12, reset: Some(NO_PIN) },
    Modelled { name: "PINTSEL4", offset: PINTSEL + 16, reset: Some(NO_PIN) },
    Modelled { name: "PINTSEL5", offset: PINTSEL + 20, reset: Some(NO_PIN) },
    Modelled { name: "PINTSEL6", offset: PINTSEL + 24, reset: Some(NO_PIN) },
    Modelled { name: "PINTSEL7", offset: PINTSEL + 28, reset: Some(NO_PIN) },
];

pub(crate) struct Inputmux;

/// The input whose register is at `offset`.
fn input(offset: u32) -> Result<usize, Refused> {
    let input = offset.checked_sub(PINTSEL).map(|from_first| from_first as usize / 4);
    input.filter(|&input| input < RESET.len()).ok_or(Refused::NoModel)
}

/// The pin that the input `input` of the pin interrupts has, by its number.
pub(crate) fn pin_selected(cx: &BusCx, input: usize) -> Option<usize> {
    let pin = cx.shared::<Shared>().pin_inputs[input];
    (pin != NO_PIN).then_some(pin as usize)
}

impl Block for Inputmux {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        Ok(cx.shared::<Shared>().pin_inputs[input(offset)?])
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let input = input(offset)?;
        let shared = cx.shared_mut::<Shared>();
        if value != NO_PIN {
            if value as usize >= NAMES.len() {
                return Err(Refused::Unmodelled("a pin number of 64 or more"));
            }
            if !shared.pads.pin(value as usize).is_bonded() {
                return Err(Refused::Unmodelled("a pin that the package does not have"));
            }
        }
        shared.pin_inputs[input] = value;
        Ok(())
    }

    /// The chip puts back what the peripherals share.
    fn reset(&mut self, _: Reset, _: &mut BusCx) {}

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        cx.shared_mut::<Shared>().pin_inputs = RESET;
        Ok(())
    }
}
