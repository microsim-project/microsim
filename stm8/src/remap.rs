//! Alternate function remapping: which pad carries which alternate function,
//! by the AFR bits of the option byte OPT2.
//!
//! DS6120 rev 15 section 5.3, DS7147 rev 10 section 5.3, DS5855 rev 16
//! section 5.2 and DS5839 rev 13 section 5.2 give the remappings.
//!
//! The FLASH loads OPT2 at reset into what the peripherals share (see
//! [`crate::flash`]), and the ports and the peripherals look up their pads
//! with it as they use them: a [`Route`] gives the pin that carries a
//! function.
//!
//! With an AFR bit set, a pad that the description gives a function under
//! that bit carries it, and not its default alternate functions: "When the
//! remapping option is active, the default alternate function is no longer
//! available." A function that a set bit moves to another pad leaves its
//! default pad: "if the same alternate function is shown twice, it indicates
//! an exclusive choice not a duplication of the function" (table 5 of
//! DS6120 rev 15, note 3). An external interrupt stays, as "Alternate
//! function remapping does not effect GPIO capabilities".
// TODO: check on hardware whether a pad keeps its other default alternate
// functions, such as TIM1_CH4 on the STM8S103's PC4 with AFR7 set, or loses
// them, as the model has it.
//!
//! Not modelled, and a fault at reset: a bit that remaps no pad, which the
//! datasheets reserve; two bits that remap pads of one port, which they
//! forbid ("Do not use more than one remapping option in the same port");
//! and a bit that remaps TLI, which is not modelled. The STM8S207's AFR2 "has
//! priority over AFR3", both on PD0, which the rule of one port leaves a
//! fault.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{InputId, NetId};

use crate::description::PadDescription;
use crate::shared::Shared;

/// The external interrupts' functions, which remapping does not take away.
const EXTI: &str = "EXTI.";

/// When a pad carries a function, by the AFR bits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct When {
    /// The bits that have to be set.
    set: u8,
    /// The bits that have to be clear.
    clear: u8,
}

impl When {
    /// Whether the pad carries the function with the AFR bits `afr`.
    pub fn holds(self, afr: u8) -> bool {
        afr & self.set == self.set && afr & self.clear == 0
    }

    /// Whether some AFR bits make both `self` and `other` hold.
    pub fn overlaps(self, other: When) -> bool {
        (self.set | other.set) & (self.clear | other.clear) == 0
    }
}

/// A pin of the chip: its net, and the input that reads it by the pads'
/// thresholds, which a peripheral that the pin carries reads it through
/// (see [`gpio::input`](crate::gpio::input)).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin {
    pub net: NetId,
    pub input: InputId,
}

/// The pins that can carry a function, each with when it does.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Route(Vec<(When, Pin)>);

impl Route {
    /// The pin that carries the function with the AFR bits `afr`, if one
    /// does.
    pub fn at(&self, afr: u8) -> Option<Pin> {
        self.0.iter().find(|(when, _)| when.holds(afr)).map(|&(_, pin)| pin)
    }

    /// The pin that carries the function now, with the AFR bits the FLASH
    /// loaded.
    pub fn now(&self, cx: &BusCx) -> Option<Pin> {
        self.at(afr(cx))
    }

    /// Every pin that can carry the function.
    pub fn pins(&self) -> impl Iterator<Item = Pin> + '_ {
        self.0.iter().map(|&(_, pin)| pin)
    }

    /// Whether no pin can carry the function.
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

/// The AFR bits that the FLASH loaded at reset.
pub fn afr(cx: &BusCx) -> u8 {
    cx.shared::<Shared>().afr
}

/// The pads of a part, and their functions by the AFR bits.
#[derive(Clone, Debug)]
pub struct Remap {
    pads: Vec<PadDescription>,
}

impl Remap {
    pub fn new(pads: &[PadDescription]) -> Remap {
        Remap { pads: pads.to_vec() }
    }

    /// When `pad` carries `function`, if it can.
    fn when(&self, pad: &PadDescription, function: &str) -> Option<When> {
        if let Some((&bit, _)) = pad.remapped.iter().find(|(_, remapped)| *remapped == function) {
            return Some(When { set: 1 << bit, clear: 0 });
        }
        if !pad.functions.iter().any(|default| default == function) {
            return None;
        }
        if function.starts_with(EXTI) {
            return Some(When { set: 0, clear: 0 });
        }
        // The pad's own remapping, and the function's to another pad, take
        // it away.
        let moved = self
            .pads
            .iter()
            .flat_map(|other| other.remapped.iter().filter(|(_, remapped)| *remapped == function));
        let clear = pad.remapped.keys().chain(moved.map(|(bit, _)| bit));
        Some(When { set: 0, clear: clear.fold(0, |clear, bit| clear | 1 << bit) })
    }

    /// The pins that can carry `function`, from `pin`, the net of each pad
    /// by name. Refused if two can carry it at once.
    pub fn route(&self, function: &str, pin: impl Fn(&str) -> Pin) -> Result<Route, String> {
        let pads = self.pads.iter();
        let carrying: Vec<_> =
            pads.filter_map(|pad| Some((self.when(pad, function)?, pin(&pad.name)))).collect();
        for (index, &(when, _)) in carrying.iter().enumerate() {
            if carrying[..index].iter().any(|&(other, _)| other.overlaps(when)) {
                return Err(format!("{function} is on more than one pin"));
            }
        }
        Ok(Route(carrying))
    }

    /// The functions that `pad` can carry, each with when it does.
    pub fn functions<'a>(
        &'a self,
        pad: &'a PadDescription,
    ) -> impl Iterator<Item = (&'a str, When)> + 'a {
        let functions = pad.functions.iter().chain(pad.remapped.values());
        functions.filter_map(move |function| Some((&function[..], self.when(pad, function)?)))
    }

    /// Check the AFR bits `afr`, as the FLASH loads them at reset.
    pub fn check(&self, afr: u8) -> Result<(), PeripheralFault> {
        for bit in (0..8).filter(|bit| afr & 1 << bit != 0) {
            let remapped = || self.pads.iter().filter(move |pad| pad.remapped.contains_key(&bit));
            if remapped().next().is_none() {
                return Err(PeripheralFault::Undefined {
                    what: "an AFR bit of OPT2 that the datasheet reserves",
                });
            }
            if remapped().any(|pad| pad.remapped[&bit] == "EXTI.TLI") {
                return Err(PeripheralFault::Unmodelled {
                    what: "remapping TLI with an AFR bit of OPT2",
                });
            }
            let others = (0..bit).filter(|other| afr & 1 << other != 0);
            let mut ports = others.flat_map(|other| {
                self.pads.iter().filter(move |pad| pad.remapped.contains_key(&other))
            });
            if ports.any(|pad| remapped().any(|mine| mine.port == pad.port)) {
                return Err(PeripheralFault::Undefined {
                    what: "two AFR bits of OPT2 that remap pads of one port, which the \
                           datasheets forbid",
                });
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
