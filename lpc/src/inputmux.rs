//! INPUTMUX, the input multiplexing: UM11126 rev 2.8 chapter 18.
//!
//! It has the pins of the pin interrupts, PINTSEL0 to PINTSEL7, those of the
//! secure pin interrupts, PINTSECSEL0 and PINTSECSEL1, and the capture
//! inputs of the CTIMERs, TIMER0CAPTSEL0 to TIMER4CAPTSEL3, the inputs of the
//! SCTimer, SCT0_INMUX0 to SCT0_INMUX6, and the triggers and the enables of the
//! DMAs. The frequency measurement has no model, and neither have captures of
//! the USBs and the shared signals of the I2S, the SCTimer's inputs from other
//! than pins, CTIMERs and the comparator, and triggers of a DMA by the
//! Hash-Crypt engine.

use microsim_core::peripheral::{BusCx, Reset, Signal};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::clocks::{RESERVED, TIMERS};
use crate::inputs::INPUTS;
use crate::pads::{LineId, NAMES, PORT};
use crate::signals::{CHANNELS, DMAS, Inputs, OUTPUTS, Source, sources};

const PINTSEL: u32 = 0xC0;
const PINTSECSEL: u32 = 0x1E0;
/// The output of the comparator, for a TIMERnCAPTSELm (table 373).
pub(crate) const COMP_OUTPUT: u32 = 0x16;

/// The pins that PINTSEL0 to PINTSEL7 and then PINTSECSEL0 and PINTSECSEL1
/// select, by their numbers through both ports, or that of no pin.
pub(crate) type Selected = [u32; 10];
/// The first of the secure ones.
pub(crate) const SECURE_INPUT: usize = 8;

/// "Pin number select [...] PIO0_0 to PIO1_31 correspond to numbers 0 to 63"
/// (table 374), and the value after reset, which none has.
const NO_PIN: u32 = 0x7F;
/// The same of the secure ones (table 375).
const NO_SECURE_PIN: u32 = 0x3F;

/// Table 374. By table 371 PINTSEL7 resets to 0x1F, which would select PIO0_31.
/// Table 374 and the SVD have all eight as 0x7F.
pub(crate) const RESET: Selected = {
    let mut selected = [NO_PIN; 10];
    (selected[SECURE_INPUT], selected[SECURE_INPUT + 1]) = (NO_SECURE_PIN, NO_SECURE_PIN);
    selected
};

/// The values of the registers TIMERiCAPTSELj, by i and j (table 373).
pub(crate) type Captures = [[u32; INPUTS]; TIMERS];

/// The value after reset, which selects no input.
const NO_CAPTURE: u32 = 0x1F;
pub(crate) const CAPTURES_RESET: Captures = [[NO_CAPTURE; INPUTS]; TIMERS];
/// Where the registers of each timer begin.
const CAPTSEL: [u32; TIMERS] = [0x20, 0x40, 0x60, 0x1A0, 0x1C0];

/// The values of the registers SCT0_INMUX0 to SCT0_INMUX6 (table 372).
pub(crate) type SctInputs = [u32; SCT_MUXES];
pub(crate) const SCT_MUXES: usize = 7;
/// The value after reset, which selects no input.
const NO_SCT_INPUT: u32 = 0x1F;
pub(crate) const SCT_RESET: SctInputs = [NO_SCT_INPUT; SCT_MUXES];
/// The first value for a CTIMER's MAT0, behind those of SCT_GPI0 to SCT_GPI7,
/// and that for the output of the comparator.
const SCT_TIMERS: u32 = 8;
const SCT_COMPARATOR: u32 = 0x11;

/// The line that a value of an SCT0_INMUXn register selects, if it is one.
pub(crate) fn sct_line(select: u32) -> Option<LineId> {
    match select {
        ..SCT_TIMERS => Some(LineId::sct_pin(select as usize)),
        SCT_TIMERS..0xD => Some(LineId::matching((select - SCT_TIMERS) as usize, 0)),
        SCT_COMPARATOR => Some(LineId::COMPARATOR),
        _ => None,
    }
}

/// The channels of each DMA.
const DMA_CHANNELS: [usize; DMAS] = crate::dma::COUNTS;
/// Where the registers of DMA0 and those of DMA1 begin.
const ITRIG: [u32; DMAS] = [0xE0, 0x200];
const OTRIG: [u32; DMAS] = [0x160, 0x240];
const REQ_ENA: [u32; DMAS] = [0x740, 0x760];
const ITRIG_ENA: [u32; DMAS] = [0x780, 0x7A0];
/// The registers that set and clear bits of one follow it at these distances.
const SET: u32 = 0x8;
const CLR: u32 = 0x10;

/// The values after reset, which select nothing (tables 376 to 379).
const NOTHING: [u32; DMAS] = [0x1F, 0xF];
pub(crate) const DMA_RESET: [Inputs; DMAS] = [
    Inputs {
        triggers: [NOTHING[0]; CHANNELS],
        outputs: [NOTHING[0]; OUTPUTS],
        requests_enabled: 0x7F_FFFF,
        triggers_enabled: 0x3F_FFFF,
    },
    Inputs {
        triggers: [NOTHING[1]; CHANNELS],
        outputs: [NOTHING[1]; OUTPUTS],
        requests_enabled: 0x3FF,
        triggers_enabled: 0x7FFF,
    },
];

/// The registers `$name` and a number, of which the first is at `$first`.
macro_rules! numbered {
    ($name:literal, $first:expr, $reset:expr; $($n:literal)*) => {
        &[$(Modelled {
            name: concat!($name, $n),
            offset: $first + 4 * $n,
            reset: Some($reset),
        }),*]
    };
}

/// Tables 371 to 379.
pub(crate) const REGISTERS: [&[Modelled]; 7] = [
    SELECTS,
    numbered!("SCT0_INMUX", 0, NO_SCT_INPUT; 0 1 2 3 4 5 6),
    numbered!("DMA0_ITRIG_INMUX", ITRIG[0], NOTHING[0];
        0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22),
    numbered!("DMA0_OTRIG_INMUX", OTRIG[0], NOTHING[0]; 0 1 2 3),
    numbered!("DMA1_ITRIG_INMUX", ITRIG[1], NOTHING[1]; 0 1 2 3 4 5 6 7 8 9),
    numbered!("DMA1_OTRIG_INMUX", OTRIG[1], NOTHING[1]; 0 1 2 3),
    &[
        Modelled {
            name: "DMA0_REQ_ENA",
            offset: REQ_ENA[0],
            reset: Some(DMA_RESET[0].requests_enabled),
        },
        Modelled { name: "DMA0_REQ_ENA_SET", offset: REQ_ENA[0] + SET, reset: Some(0) },
        Modelled { name: "DMA0_REQ_ENA_CLR", offset: REQ_ENA[0] + CLR, reset: Some(0) },
        Modelled {
            name: "DMA1_REQ_ENA",
            offset: REQ_ENA[1],
            reset: Some(DMA_RESET[1].requests_enabled),
        },
        Modelled { name: "DMA1_REQ_ENA_SET", offset: REQ_ENA[1] + SET, reset: Some(0) },
        Modelled { name: "DMA1_REQ_ENA_CLR", offset: REQ_ENA[1] + CLR, reset: Some(0) },
        Modelled {
            name: "DMA0_ITRIG_ENA",
            offset: ITRIG_ENA[0],
            reset: Some(DMA_RESET[0].triggers_enabled),
        },
        Modelled { name: "DMA0_ITRIG_ENA_SET", offset: ITRIG_ENA[0] + SET, reset: Some(0) },
        Modelled { name: "DMA0_ITRIG_ENA_CLR", offset: ITRIG_ENA[0] + CLR, reset: Some(0) },
        Modelled {
            name: "DMA1_ITRIG_ENA",
            offset: ITRIG_ENA[1],
            reset: Some(DMA_RESET[1].triggers_enabled),
        },
        Modelled { name: "DMA1_ITRIG_ENA_SET", offset: ITRIG_ENA[1] + SET, reset: Some(0) },
        Modelled { name: "DMA1_ITRIG_ENA_CLR", offset: ITRIG_ENA[1] + CLR, reset: Some(0) },
    ],
];

/// Those of the CTIMERs and the pin interrupts.
const SELECTS: &[Modelled] = &[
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
    Modelled { name: "PINTSECSEL0", offset: PINTSECSEL, reset: Some(NO_SECURE_PIN) },
    Modelled { name: "PINTSECSEL1", offset: PINTSECSEL + 4, reset: Some(NO_SECURE_PIN) },
];

/// INPUTMUX, with the base addresses of the DMAs, which hear of what it has for
/// them.
pub(crate) struct Inputmux(pub [u32; DMAS]);

/// A register of a DMA.
#[derive(Clone, Copy, PartialEq, Eq)]
enum OfDma {
    /// The trigger input of a channel.
    Trigger(usize),
    /// The channel whose trigger output is an input.
    Output(usize),
    /// The enables of the requests, or of the triggers.
    Requests(Access),
    Triggers(Access),
}

/// What a register of enables does.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Access {
    Value,
    Set,
    Clear,
}

/// The DMA and the register of it that are at `offset`.
fn of_dma(offset: u32) -> Option<(usize, OfDma)> {
    let number = |first: u32, count: usize| {
        let number = offset.checked_sub(first)? as usize / 4;
        (number < count).then_some(number)
    };
    let access = |first: u32| match offset.checked_sub(first)? {
        0 => Some(Access::Value),
        SET => Some(Access::Set),
        CLR => Some(Access::Clear),
        _ => None,
    };
    (0..DMAS).find_map(|dma| {
        let register = number(ITRIG[dma], DMA_CHANNELS[dma]).map(OfDma::Trigger);
        let register = register.or_else(|| number(OTRIG[dma], OUTPUTS).map(OfDma::Output));
        let register = register.or_else(|| access(REQ_ENA[dma]).map(OfDma::Requests));
        let register = register.or_else(|| access(ITRIG_ENA[dma]).map(OfDma::Triggers));
        Some((dma, register?))
    })
}

/// Read `register` of what `inputs` has for a DMA.
fn dma_read(inputs: &Inputs, register: OfDma) -> Result<u32, Refused> {
    match register {
        OfDma::Trigger(channel) => Ok(inputs.triggers[channel]),
        OfDma::Output(output) => Ok(inputs.outputs[output]),
        OfDma::Requests(Access::Value) => Ok(inputs.requests_enabled),
        OfDma::Triggers(Access::Value) => Ok(inputs.triggers_enabled),
        _ => Err(Refused::Unmodelled("a read of a register that is only written")),
    }
}

/// Write `register` of what `inputs` has for the DMA `dma`.
fn dma_write(inputs: &mut Inputs, dma: usize, register: OfDma, value: u32) -> Result<(), Refused> {
    let (enables, access, all) = match register {
        OfDma::Trigger(channel) => {
            match sources(dma).get(value as usize) {
                Some(&Source::Unmodelled(what)) => return Err(Refused::Unmodelled(what)),
                None if value != NOTHING[dma] => return Err(Refused::Unmodelled(RESERVED)),
                _ => inputs.triggers[channel] = value,
            }
            return Ok(());
        }
        OfDma::Output(output) => {
            if value as usize >= DMA_CHANNELS[dma] && value != NOTHING[dma] {
                return Err(Refused::Unmodelled(RESERVED));
            }
            inputs.outputs[output] = value;
            return Ok(());
        }
        OfDma::Requests(access) => {
            (&mut inputs.requests_enabled, access, DMA_RESET[dma].requests_enabled)
        }
        OfDma::Triggers(access) => {
            (&mut inputs.triggers_enabled, access, DMA_RESET[dma].triggers_enabled)
        }
    };
    if value & !all != 0 {
        return Err(Refused::Unmodelled(RESERVED));
    }
    match access {
        Access::Value => *enables = value,
        Access::Set => *enables |= value,
        Access::Clear => *enables &= !value,
    }
    Ok(())
}

/// The input whose register is at `offset`, by its place in [`Selected`].
fn input(offset: u32) -> Result<usize, Refused> {
    let of = |first: u32, count: u32| Some(offset.checked_sub(first)? / 4).filter(|&n| n < count);
    let secure = || Some(of(PINTSECSEL, 2)? as usize + SECURE_INPUT);
    of(PINTSEL, 8).map(|input| input as usize).or_else(secure).ok_or(Refused::NoModel)
}

/// The timer and the number of its capture input whose register is at
/// `offset`.
fn capture(offset: u32) -> Option<(usize, usize)> {
    CAPTSEL.iter().enumerate().find_map(|(timer, first)| {
        let input = offset.checked_sub(*first)? as usize / 4;
        (input < INPUTS).then_some((timer, input))
    })
}

/// The pin that the input `input` of the pin interrupts has, by its number. The
/// secure ones come from [`SECURE_INPUT`] on.
pub(crate) fn pin_selected(cx: &BusCx, input: usize) -> Option<usize> {
    let pin = cx.shared::<Shared>().pin_inputs[input];
    (pin != RESET[input]).then_some(pin as usize)
}

impl Inputmux {
    /// Tell the DMA `dma` that it has other inputs.
    fn dma_tell(&self, dma: usize, cx: &mut BusCx) {
        cx.peripheral_signal(self.0[dma], Signal { number: 0, data: [0; 2] });
    }
}

impl Block for Inputmux {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let shared = cx.shared::<Shared>();
        if let Some((dma, register)) = of_dma(offset) {
            return dma_read(&shared.dma_inputs[dma], register);
        }
        if let Some(&select) = shared.sct_inputs.get(offset as usize / 4) {
            return Ok(select);
        }
        match capture(offset) {
            Some((timer, input)) => Ok(shared.captures[timer][input]),
            None => Ok(shared.pin_inputs[input(offset)?]),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if let Some((dma, register)) = of_dma(offset) {
            let inputs = &mut cx.shared_mut::<Shared>().dma_inputs[dma];
            dma_write(inputs, dma, register, value)?;
            self.dma_tell(dma, cx);
            return Ok(());
        }
        if (offset as usize) < 4 * SCT_MUXES {
            if value >= 0x20 {
                return Err(Refused::Unmodelled(RESERVED));
            }
            if value < 0x18 && sct_line(value).is_none() {
                let what = "an input of the SCTimer but from a pin, a CTIMER or the comparator";
                return Err(Refused::Unmodelled(what));
            }
            cx.shared_mut::<Shared>().sct_inputs[offset as usize / 4] = value;
            return Ok(());
        }
        if let Some((timer, input)) = capture(offset) {
            match value {
                0x20.. => return Err(Refused::Unmodelled(RESERVED)),
                0x14 | 0x15 | 0x17 | 0x18 => {
                    return Err(Refused::Unmodelled(
                        "captures of a USB or the shared signals of the I2S",
                    ));
                }
                _ => cx.shared_mut::<Shared>().captures[timer][input] = value,
            }
            return Ok(());
        }
        let input = input(offset)?;
        let shared = cx.shared_mut::<Shared>();
        if value != RESET[input] {
            if input >= SECURE_INPUT && value as usize >= PORT {
                return Err(Refused::Unmodelled("a pin number of 32 or more"));
            }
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
        (shared.sct_inputs, shared.dma_inputs) = (SCT_RESET, DMA_RESET);
        (0..DMAS).for_each(|dma| self.dma_tell(dma, cx));
        Ok(())
    }
}
