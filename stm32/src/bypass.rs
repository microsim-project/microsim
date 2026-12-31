//! The bypass of an oscillator, the HSE or the LSE: a clock that the board
//! drives into its input pin, in place of a crystal. What follows is the HSE's.
//! RM0490 rev 6 section 6.2.1 on the C0, RM0444 rev 6 section 5.2.1 on the G0.
//!
//! RCC_CR's HSEBYP selects it, and HSEON switches it on. The clock is the one
//! that the pin's input reads then, from the net: its frequency and its edges.
//! OSC_IN belongs to the oscillator while HSEON is set, and OSC_OUT stays a
//! GPIO pin (RM0490 rev 6 section 8.3.13, RM0444 rev 6 section 7.3.14).
//!
//! A clock that is not there when HSEON is set is a fault, and so is one that
//! stops or changes before HSEON is clear.
//!
//! HSERDY rises with a rising edge of the clock from HSEON on: the first on the
//! C0 and the G0, the 512th on the F3, whose RM0316 rev 10 section 9.2.1 has
//! "512 HSE clock pulses" counted after HSEON.
// TODO: measure on hardware when HSERDY rises with HSEBYP set. RM0490 and
// RM0444 do not say, and the model takes the first rising edge.

use std::collections::BTreeMap;
use std::ops::RangeInclusive;
use std::task::Waker;

use microsim_core::chip::oscillator::external_clock;
use microsim_core::peripheral::{BusCx, WaitFor, WaitRequest};
use microsim_core::sim::Time;
use microsim_core::sim::net::{InputId, NetId, Nets, Square};
use microsim_core::{ComponentId, Finding, PeripheralFault};

use crate::oscillator::Oscillator;
use crate::{PortInputs, Taken, crystal};

/// The pin that takes the clock, or the one that LSCO puts out.
#[derive(Clone, Debug)]
pub struct ClockPin {
    pub net: NetId,
    /// Its GPIO, by its port's letter and its number.
    pub pad: (char, usize),
    /// The other GPIOs that the package has on the same pin.
    pub bonded: Vec<(char, usize)>,
    /// The chip, whose own drivers may not be on the net.
    pub chip: ComponentId,
}

impl ClockPin {
    /// Have the pin be `taken`, or give it back to the ports, in the inputs of
    /// the ports.
    pub(crate) fn give(
        &self,
        inputs: &mut BTreeMap<char, PortInputs>,
        taken: Taken,
        is_taken: bool,
    ) {
        let gpios = std::iter::once(&self.pad).chain(&self.bonded);
        crystal::give(gpios, inputs, taken, is_taken);
    }

    /// Whether the port has the pin in analog mode.
    pub fn is_analog(&self, inputs: &BTreeMap<char, PortInputs>) -> bool {
        crystal::is_analog(self.pad, inputs)
    }
}

/// What a bypassed oscillator is called.
#[derive(Debug)]
struct Names {
    name: &'static str,
    missing: &'static str,
    driven: &'static str,
    fraction: &'static str,
    out_of_range: &'static str,
    endless: &'static str,
    changed: &'static str,
}

const HSE: Names = Names {
    name: "the HSE",
    missing: "the HSE bypass without a clock on its pin (RCC_CR HSEBYP and HSEON)",
    driven: "the HSE bypass while a GPIO port drives or pulls its pin (RCC_CR HSEON)",
    fraction: "a clock on the HSE's pin that is not a whole number of hertz",
    out_of_range: "a clock on the HSE's pin outside the datasheet's range (RCC_CR HSEBYP)",
    endless: "a clock on the HSE's pin whose next edge is after all time",
    changed: "a change of the clock on the HSE's pin while HSEON is set",
};

const LSE: Names = Names {
    name: "the LSE",
    missing: "the LSE bypass without a clock on its pin (RCC_BDCR LSEBYP and LSEON)",
    driven: "the LSE bypass while a GPIO port drives or pulls its pin (RCC_BDCR LSEON)",
    fraction: "a clock on the LSE's pin that is not a whole number of hertz",
    out_of_range: "a clock on the LSE's pin outside the datasheet's range (RCC_BDCR LSEBYP)",
    endless: "a clock on the LSE's pin whose next edge is after all time",
    changed: "a change of the clock on the LSE's pin while LSEON is set",
};

/// The clock that the oscillator runs from, as RCC found it on the pin.
#[derive(Clone, Copy, Debug)]
pub struct Bypass {
    names: &'static Names,
    net: NetId,
    input: InputId,
    clock: Square,
}

/// The HSE, off, with the clock on `pin`, for one that is switched on at `now`.
///
/// `pin` is `None` if the part's package does not have it. `hz` has the
/// frequencies that the datasheet allows. The HSE is ready at the `pulses`th
/// rising edge from `now` on. With it comes a finding if the levels of the
/// clock are not sure to reach the input's thresholds.
pub fn find(
    pin: Option<&ClockPin>,
    inputs: &BTreeMap<char, PortInputs>,
    nets: &Nets,
    clock: (&RangeInclusive<u64>, u64),
    now: Time,
) -> Result<(Bypass, Oscillator, Option<Finding<()>>), PeripheralFault> {
    find_for(&HSE, pin, inputs, nets, clock, now)
}

/// [`find`] for the LSE.
pub fn lse_find(
    pin: Option<&ClockPin>,
    inputs: &BTreeMap<char, PortInputs>,
    nets: &Nets,
    clock: (&RangeInclusive<u64>, u64),
    now: Time,
) -> Result<(Bypass, Oscillator, Option<Finding<()>>), PeripheralFault> {
    find_for(&LSE, pin, inputs, nets, clock, now)
}

fn find_for(
    names: &'static Names,
    pin: Option<&ClockPin>,
    inputs: &BTreeMap<char, PortInputs>,
    nets: &Nets,
    (hz, pulses): (&RangeInclusive<u64>, u64),
    now: Time,
) -> Result<(Bypass, Oscillator, Option<Finding<()>>), PeripheralFault> {
    let missing = PeripheralFault::Unmodelled { what: names.missing };
    let Some(pin) = pin else { return Err(missing) };
    if nets.driving(pin.net).contains(&pin.chip) {
        return Err(PeripheralFault::Unmodelled { what: names.driven });
    }
    let (letter, number) = pin.pad;
    let input = inputs.get(&letter).ok_or(missing.clone())?.pads[number].input;
    let external = external_clock(nets, input).ok_or(missing)?;
    let Some(frequency) = external.clock.hz() else {
        return Err(PeripheralFault::Unmodelled { what: names.fraction });
    };
    if !hz.contains(&frequency) {
        return Err(PeripheralFault::Undefined { what: names.out_of_range });
    }
    let after_all_time = PeripheralFault::Unmodelled { what: names.endless };
    let mut ready = external.clock.rise_at_or_after(now).ok_or(after_all_time.clone())?;
    for _ in 1..pulses {
        let next = external.clock.rise_at_or_after(ready + Time::from_ps(1));
        ready = next.ok_or(after_all_time.clone())?;
    }
    let oscillator = Oscillator::new(frequency, ready - now, crystal::STOP_CYCLES);
    let finding = external.levels_check(pin.net, now, names.name);
    Ok((Bypass { names, net: pin.net, input, clock: external.clock }, oscillator, finding))
}

impl Bypass {
    /// Refuse a clock that is no longer the one that the oscillator was
    /// switched on with.
    pub fn check(&self, nets: &Nets) -> Result<(), PeripheralFault> {
        match external_clock(nets, self.input) {
            Some(external) if external.clock == self.clock => Ok(()),
            _ => Err(PeripheralFault::Unmodelled { what: self.names.changed }),
        }
    }

    /// Whether the pin reads no clock any more.
    pub fn has_stopped(&self, nets: &Nets) -> bool {
        external_clock(nets, self.input).is_none()
    }

    /// Have the chip poll RCC, as its wait `id`, when what the net carries
    /// changes.
    pub fn watch(&self, id: u64, waker: &Waker, cx: &mut BusCx) {
        cx.wait(WaitRequest::Cancel(id, WaitFor::Wave(self.net)));
        cx.wait(WaitRequest::Wait(id, WaitFor::Wave(self.net), waker.clone()));
    }
}

#[cfg(all(test, feature = "stm32c0", feature = "stm32g0"))]
mod tests;
