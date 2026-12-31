//! The pin oscillator of the MSP430G2xx, for capacitive touch: SLAU144K
//! section 8.2.6.
//!
//! PxSEL2 without PxSEL turns a pin into a relaxation oscillator. Its Schmitt
//! trigger's inverted output switches the pin's pullup and pulldown, so the
//! pin charges and discharges its load, and oscillates at a frequency that
//! the load sets. SLAS735J table 12 routes it to Timer0_A3's INCLK and CCI2B.
//!
//! SLAS735J, "Pin-Oscillator Frequency – Ports Px", gives typical frequencies
//! at loads of 10 pF and 20 pF, for each group of pins, which the description
//! has as parameters such as `foP1.x(CL=10pF)`. Charging a capacitor through
//! a resistor takes a time in proportion to its capacitance, so the period is
//! taken as a straight line through those two points. The load is the
//! capacitors from the pin's net to a held net, such as ground, each beside
//! the others, from 10 pF to 100 pF, the range of SLAS735J figure 10. The
//! datasheet's load also has a divider of 100 kohm, which the model leaves
//! out, and its values are at 3 V, which the model takes at any supply.
//!
//! Not modelled, and a fault: a load outside that range, or without a
//! capacitor, of which SLAU144K section 8.2.6 says only that it oscillates at
//! "typical oscillation frequencies of 1 MHz to 3 MHz", an element on the
//! pin's net other than such a capacitor, and anything else that drives or
//! pulls the pin. So does a pin for which the datasheet gives a frequency at
//! one load only, as SLAS735J does for P2.6 and P2.7.

use microsim_core::PeripheralFault;
use microsim_core::sim::net::{Element, NetId, Nets};
use microsim_core::units::{Capacitance, Frequency};

/// The loads at which the datasheet gives the frequency: CL = 10 pF and 20 pF.
pub const LOADS: [Capacitance; 2] = [Capacitance::from_pf(10), Capacitance::from_pf(20)];

/// The lightest load that the model takes, the first of SLAS735J figure 10.
const LIGHTEST: Capacitance = Capacitance::from_pf(10);

/// The heaviest load that the model takes, the last of SLAS735J figure 10.
const HEAVIEST: Capacitance = Capacitance::from_pf(100);

/// The period of a pin's oscillator by its load: a straight line through
/// the periods at the two [`LOADS`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fit {
    /// The frequencies at the two loads, in hertz.
    hz: [u64; 2],
}

impl Fit {
    /// The fit through `frequencies`, those at the two [`LOADS`].
    ///
    /// # Panics
    ///
    /// If a frequency is zero.
    pub fn new(frequencies: [Frequency; 2]) -> Fit {
        let hz = frequencies.map(Frequency::as_hz);
        assert!(hz.iter().all(|&hz| hz > 0), "a pin oscillator of {frequencies:?}");
        Fit { hz }
    }

    /// The frequency with `load` on the pin, if the model takes it, rounded
    /// to the hertz.
    pub fn frequency(self, load: Capacitance) -> Result<Frequency, PeripheralFault> {
        if load < LIGHTEST || load > HEAVIEST {
            return Err(PeripheralFault::Unmodelled {
                what: "the pin oscillator with a load below 10 pF or above 100 pF, beyond what \
                       SLAS735J figure 10 shows",
            });
        }
        // The period 1/f is 1/f1 + (1/f2 - 1/f1) (C - C1) / (C2 - C1), so f is
        // f1 f2 (C2 - C1) / (f2 (C2 - C1) + (f1 - f2) (C - C1)).
        let [f1, f2] = self.hz.map(i128::from);
        let [c1, c2] = LOADS.map(|load| i128::from(load.as_af()));
        let c = i128::from(load.as_af());
        let below = f2 * (c2 - c1) + (f1 - f2) * (c - c1);
        if below <= 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "the pin oscillator with a load at which its fit has no period",
            });
        }
        let above = f1 * f2 * (c2 - c1);
        Ok(Frequency::from_hz(((above + below / 2) / below) as u64))
    }
}

/// The load on `net`, the net of a pin whose oscillator runs: the capacitors
/// from it to held nets, such as ground, each beside the others.
pub fn load(nets: &Nets, net: NetId) -> Result<Capacitance, PeripheralFault> {
    let mut af = 0u64;
    for id in nets.elements_on(net) {
        let Element::Capacitor { ends, capacitance } = nets.element(id) else {
            return Err(PeripheralFault::Unmodelled {
                what: "the pin oscillator with a resistor or a crystal on its pin",
            });
        };
        let other = if ends[0] == net { ends[1] } else { ends[0] };
        if other == net || !nets.is_held(other) {
            return Err(PeripheralFault::Unmodelled {
                what: "the pin oscillator with a capacitor on its pin to a net that no supply \
                       holds",
            });
        }
        af = af.saturating_add(capacitance.as_af());
    }
    if af == 0 {
        return Err(PeripheralFault::Unmodelled {
            what: "the pin oscillator without a capacitor on its pin, whose frequency SLAU144K \
                   section 8.2.6 gives only as 1 MHz to 3 MHz",
        });
    }
    Ok(Capacitance::from_af(af))
}

#[cfg(test)]
mod tests;
