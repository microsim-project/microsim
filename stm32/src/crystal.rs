//! The crystal oscillators of an STM32, the HSE and the LSE, and their pins:
//! RM0490 rev 6 sections 6.2.1 and 6.2.4 on the C0, RM0444 rev 6 sections 5.2.1
//! and 5.2.5 on the G0.
//!
//! Each has its crystal on the board, between its two pins, unless the HSE is
//! bypassed: see [`crate::bypass`]. RCC looks for it
//! when firmware sets HSEON or LSEON, with [`Accepts::find`], and faults if
//! there is none, or if the oscillator does not take it. The circuits it knows
//! are those of [`microsim_core::chip::oscillator`]. The load capacitors are
//! not checked.
//!
//! The ready flag rises after the start-up time, which "can vary significantly
//! with the crystal manufacturer" (DS12232 rev 5 and DS13867 rev 4, table 39
//! note 4 and table 40 note 3). The crystal gives its own, or else the
//! datasheet's typical one holds. After the enable bit is cleared, the flag
//! "goes low after 6" cycles of the oscillator (RM0490 rev 6 sections 6.4.1 and
//! 6.4.22, RM0444 rev 6 sections 5.4.1 and 5.4.23).
//!
//! RM0490 rev 6 section 8.3.13 and RM0444 rev 6 section 7.3.14: while an
//! oscillator is off, its pins "can be used as GPIOs". While it is on, it
//! "takes control of its associated pins and the GPIO configuration of these
//! pins has no effect". The model has the pins undriven while the oscillator
//! runs: starting it with a port that drives or pulls one is a fault, and so is
//! a write that sets one up otherwise before it stops. The same goes for a GPIO
//! that shares a pin of the package with the oscillator's.
// TODO: measure on hardware: the start-up time of the Nucleo's crystals against
// HSERDY and LSERDY, and whether LSEDRV changes it. DS13867 rev 4 table 40
// gives one typical tSU(LSE) for either drive.

use std::collections::BTreeMap;
use std::ops::RangeInclusive;
use std::task::Waker;

use microsim_core::chip::oscillator::{Pins, Why, crystal_circuit};
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::Time;
use microsim_core::sim::net::Nets;
use microsim_core::{ComponentId, Finding, PeripheralFault};

use crate::oscillator::Oscillator;
use crate::{PortInputs, Taken};

/// The LSE's frequency.
///
/// RM0490 rev 6 section 6.2.4: "The LSE crystal is a 32.768 kHz crystal or
/// ceramic resonator."
pub const LSE_HZ: u64 = 32_768;

/// The cycles of the oscillator for which its ready flag stays set after its
/// enable bit is cleared.
pub(crate) const STOP_CYCLES: u64 = 6;

/// The two pins of a crystal oscillator.
#[derive(Clone, Debug)]
pub struct CrystalPins {
    /// The nets they are on, and the chip's ground.
    pub nets: Pins,
    /// Their GPIOs, each by its port's letter and its number.
    pub pads: [(char, usize); 2],
    /// The other GPIOs that the package has on the same pins.
    pub bonded: Vec<(char, usize)>,
    /// The chip, whose own drivers may not be on the nets.
    pub chip: ComponentId,
}

impl CrystalPins {
    /// Give the pins to the oscillator `taken`, or back to the ports, in the
    /// inputs of the ports.
    pub(crate) fn give(
        &self,
        inputs: &mut BTreeMap<char, PortInputs>,
        taken: Taken,
        to_oscillator: bool,
    ) {
        give(self.pads.iter().chain(&self.bonded), inputs, taken, to_oscillator);
    }

    /// Whether a crystal between the pins still has nothing else on it.
    pub fn runs(&self, nets: &Nets) -> bool {
        matches!(crystal_circuit(nets, self.nets), Ok(Some(_)))
    }

    /// Have the chip poll RCC, as its waits `ids`, when what a pin carries
    /// changes.
    pub fn watch(&self, ids: [u64; 2], waker: &Waker, cx: &mut BusCx) {
        for (id, net) in std::iter::zip(ids, [self.nets.input, self.nets.output]) {
            cx.wait(WaitRequest::Cancel(id, WaitFor::Wave(net)));
            cx.wait(WaitRequest::Wait(id, WaitFor::Wave(net), waker.clone()));
        }
    }

    /// Whether the port has both pins in analog mode.
    pub fn are_analog(&self, inputs: &BTreeMap<char, PortInputs>) -> bool {
        self.pads.iter().all(|&pad| is_analog(pad, inputs))
    }
}

/// Give the pins of `gpios` to the oscillator `taken`, or back to the ports, in
/// the inputs of the ports.
pub(crate) fn give<'a>(
    gpios: impl Iterator<Item = &'a (char, usize)>,
    inputs: &mut BTreeMap<char, PortInputs>,
    taken: Taken,
    to_oscillator: bool,
) {
    for (letter, pin) in gpios {
        let Some(port) = inputs.get_mut(letter) else { continue };
        let reserved = &mut port.reserved[*pin];
        if to_oscillator && reserved.is_none() {
            *reserved = Some(taken);
        } else if !to_oscillator && *reserved == Some(taken) {
            *reserved = None;
        }
    }
}

/// Whether the port has a GPIO in analog mode.
pub(crate) fn is_analog((letter, pin): (char, usize), inputs: &BTreeMap<char, PortInputs>) -> bool {
    inputs.get(&letter).is_none_or(|port| port.analog >> pin & 1 != 0)
}

/// The crystals that an oscillator takes, and what RCC says of others.
#[derive(Clone, Debug)]
pub struct Accepts {
    pub hz: RangeInclusive<u64>,
    /// What findings call the oscillator, such as "the HSE".
    pub name: &'static str,
    /// The start-up time of a crystal of a frequency that does not give its
    /// own.
    pub start_up: fn(u64) -> Time,
    /// The fault of a board without a crystal.
    pub missing: &'static str,
    /// The fault of a port that drives or pulls one of the pins.
    pub driven: &'static str,
    /// The fault of a crystal whose frequency is not in `hz`.
    pub refused: &'static str,
}

/// tSU(LSE), typical: DS13867 rev 4 and DS12232 rev 5, table 40.
const LSE_START_UP: Time = Time::from_secs(2);

/// The HSE. DS12232 rev 5 and DS13867 rev 4, table 39: fOSC_IN is 4 to 48 MHz,
/// and tSU(HSE) 2 ms, typical.
pub const HSE: Accepts = Accepts {
    hz: 4_000_000..=48_000_000,
    name: "the HSE",
    start_up: |_| Time::from_ms(2),
    missing: "the HSE on a board without an HSE crystal (RCC_CR HSEON)",
    driven: "the HSE while a GPIO port drives or pulls one of its pins (RCC_CR HSEON)",
    refused: "a crystal outside the HSE's 4 to 48 MHz (RCC_CR HSEON)",
};

/// The LSE of the C0.
pub const C0_LSE: Accepts = Accepts {
    hz: LSE_HZ..=LSE_HZ,
    name: "the LSE",
    start_up: |_| LSE_START_UP,
    missing: "the LSE on a board without an LSE crystal (RCC_CSR1 LSEON)",
    driven: "the LSE while a GPIO port drives or pulls one of its pins (RCC_CSR1 LSEON)",
    refused: "a crystal of another frequency than the LSE's 32.768 kHz (RCC_CSR1 LSEON)",
};

/// The LSE of a chip whose LSEON is in RCC_BDCR, such as the G0.
pub const LSE: Accepts = Accepts {
    missing: "the LSE on a board without an LSE crystal (RCC_BDCR LSEON)",
    driven: "the LSE while a GPIO port drives or pulls one of its pins (RCC_BDCR LSEON)",
    refused: "a crystal of another frequency than the LSE's 32.768 kHz (RCC_BDCR LSEON)",
    ..C0_LSE
};

impl Accepts {
    /// The oscillator, off, with the crystal that the board has between `pins`,
    /// which are `None` if the part's package does not have both. With it come
    /// the findings over the board, for one that starts at `now`: DS12232 rev 5
    /// figures 18 and 19 and DS13867 rev 4 figures 16 and 17 have the load
    /// capacitors CL1 and CL2 at the ends of the crystal.
    pub fn find(
        &self,
        pins: Option<&CrystalPins>,
        nets: &Nets,
        now: Time,
    ) -> Result<(Oscillator, Vec<Finding<()>>), PeripheralFault> {
        let missing = PeripheralFault::Unmodelled { what: self.missing };
        let Some(pins) = pins else { return Err(missing) };
        let circuit = match crystal_circuit(nets, pins.nets) {
            Ok(circuit) => circuit.ok_or(missing)?,
            Err(found) if found.why == Why::Driven && found.component == pins.chip => {
                return Err(PeripheralFault::Unmodelled { what: self.driven });
            }
            Err(found) => return Err(found.into()),
        };
        let hz = circuit.crystal.frequency.as_hz();
        if !self.hz.contains(&hz) {
            return Err(PeripheralFault::Circuit { part: circuit.component, what: self.refused });
        }
        let start_up = circuit.crystal.start_up.unwrap_or_else(|| (self.start_up)(hz));
        let findings = circuit.missing_capacitors(pins.nets, now, self.name).collect();
        Ok((Oscillator::new(hz, start_up, STOP_CYCLES), findings))
    }
}

#[cfg(all(test, feature = "stm32c0", feature = "stm32g0"))]
mod tests;
