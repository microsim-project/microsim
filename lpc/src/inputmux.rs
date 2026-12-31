//! INPUTMUX, the input multiplexing: UM11126 rev 2.8 chapter 18.
//!
//! It has the pins of the pin interrupts, PINTSEL0 to PINTSEL7, and the capture
//! inputs of the CTIMERs, TIMER0CAPTSEL0 to TIMER4CAPTSEL3. The inputs of the
//! SCTimer, the DMA and the frequency measurement have no model, and neither
//! have captures of the USBs, the comparator and the shared signals of the I2S.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{RESERVED, TIMERS};
use crate::ctimer::INPUTS;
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

/// The values of the registers TIMERiCAPTSELj, by i and j (table 373).
pub(crate) type Captures = [[u32; INPUTS]; TIMERS];

/// The value after reset, which selects no input.
const NO_CAPTURE: u32 = 0x1F;
pub(crate) const CAPTURES_RESET: Captures = [[NO_CAPTURE; INPUTS]; TIMERS];
/// Where the registers of each timer begin.
const CAPTSEL: [u32; TIMERS] = [0x20, 0x40, 0x60, 0x1A0, 0x1C0];

pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "TIMER0CAPTSEL0", offset: CAPTSEL[0], reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER0CAPTSEL1", offset: CAPTSEL[0] + 4, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER0CAPTSEL2", offset: CAPTSEL[0] + 8, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER0CAPTSEL3", offset: CAPTSEL[0] + 12, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER1CAPTSEL0", offset: CAPTSEL[1], reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER1CAPTSEL1", offset: CAPTSEL[1] + 4, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER1CAPTSEL2", offset: CAPTSEL[1] + 8, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER1CAPTSEL3", offset: CAPTSEL[1] + 12, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER2CAPTSEL0", offset: CAPTSEL[2], reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER2CAPTSEL1", offset: CAPTSEL[2] + 4, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER2CAPTSEL2", offset: CAPTSEL[2] + 8, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER2CAPTSEL3", offset: CAPTSEL[2] + 12, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER3CAPTSEL0", offset: CAPTSEL[3], reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER3CAPTSEL1", offset: CAPTSEL[3] + 4, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER3CAPTSEL2", offset: CAPTSEL[3] + 8, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER3CAPTSEL3", offset: CAPTSEL[3] + 12, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER4CAPTSEL0", offset: CAPTSEL[4], reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER4CAPTSEL1", offset: CAPTSEL[4] + 4, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER4CAPTSEL2", offset: CAPTSEL[4] + 8, reset: Some(NO_CAPTURE) },
    Modelled { name: "TIMER4CAPTSEL3", offset: CAPTSEL[4] + 12, reset: Some(NO_CAPTURE) },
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

/// The timer and the number of its capture input whose register is at
/// `offset`.
fn capture(offset: u32) -> Option<(usize, usize)> {
    CAPTSEL.iter().enumerate().find_map(|(timer, first)| {
        let input = offset.checked_sub(*first)? as usize / 4;
        (input < INPUTS).then_some((timer, input))
    })
}

/// The pin that the input `input` of the pin interrupts has, by its number.
pub(crate) fn pin_selected(cx: &BusCx, input: usize) -> Option<usize> {
    let pin = cx.shared::<Shared>().pin_inputs[input];
    (pin != NO_PIN).then_some(pin as usize)
}

impl Block for Inputmux {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let shared = cx.shared::<Shared>();
        match capture(offset) {
            Some((timer, input)) => Ok(shared.captures[timer][input]),
            None => Ok(shared.pin_inputs[input(offset)?]),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if let Some((timer, input)) = capture(offset) {
            match value {
                0x20.. => return Err(Refused::Unmodelled(RESERVED)),
                0x14..=0x18 => {
                    return Err(Refused::Unmodelled(
                        "captures of a USB, the comparator or the shared signals of the I2S",
                    ));
                }
                _ => cx.shared_mut::<Shared>().captures[timer][input] = value,
            }
            return Ok(());
        }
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
        let shared = cx.shared_mut::<Shared>();
        (shared.pin_inputs, shared.captures) = (RESET, CAPTURES_RESET);
        Ok(())
    }
}
