//! A resistor between two nets.
//!
//! A resistor from one of its component's rails to another net pulls that
//! net towards the rail through its resistance, as a pull-up or a pull-down
//! does: the net is at the voltage of the divider it forms with whatever
//! else drives the net. One across the rails changes no voltage, as a
//! source holds them, and neither does one with both ends on one net.
//!
//! A resistor between any other nets connects them: a signal behind it follows
//! what drives the other end, and what loads it. The nets solve all that such
//! resistors connect together. A resistor on a component without rails is one
//! of these, whatever it is on.
//!
//! It has one parameter, `R`, its resistance. A [`Resistor`] says what that can
//! be.

use microsim_core::param::{Limits, Row, Values};
use microsim_core::sim::Builder;
use microsim_core::sim::net::{Element, NetId};
use microsim_core::units::Resistance;
use microsim_logic::package::Package;

/// Two pins, without supply pins.
pub const PACKAGE: Package = Package::passive(2);

/// A resistor as it is sold: what its marking says, and how far it can be off.
///
/// ```
/// # use microsim_core::units::Resistance;
/// # use microsim_parts::passive::resistor::Resistor;
/// // From 9.9 kΩ to 10.1 kΩ.
/// let pull_up = Resistor::new(Resistance::from_ohms(10_000)).tolerance(1.0);
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resistor {
    nominal: Resistance,
    /// In parts per million of the nominal value.
    tolerance: Option<u32>,
}

impl Resistor {
    /// A resistor of `nominal`, whose tolerance is not known. It is exact,
    /// unless a test sets its `R` to another value, which can be any.
    pub const fn new(nominal: Resistance) -> Resistor {
        Resistor { nominal, tolerance: None }
    }

    /// The resistor with a tolerance of `percent` either way, such as 5.0 or
    /// 0.1. Its `R` is anywhere in it, as the simulation or the test chooses.
    ///
    /// It panics unless `percent` is from 0 to below 100.
    #[must_use]
    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "from 0 to a million"
    )]
    pub fn tolerance(self, percent: f64) -> Resistor {
        assert!((0.0..100.0).contains(&percent), "a tolerance of {percent} %");
        Resistor { tolerance: Some((percent * 10_000.0).round() as u32), ..self }
    }

    /// The resistance on its marking.
    pub const fn nominal(&self) -> Resistance {
        self.nominal
    }

    /// Its parameter `R`: the nominal value is the typical one, and the
    /// tolerance gives the minimum and the maximum.
    pub fn parameter(&self) -> Row {
        let nominal = u128::from(self.nominal.as_uohms());
        let of = |ppm: u32| {
            let uohms = nominal * u128::from(ppm) / 1_000_000;
            Resistance::from_uohms(uohms.try_into().expect("a resistance that fits"))
        };
        let limits = Limits {
            minimum: self.tolerance.map(|ppm| of(1_000_000 - ppm)),
            typical: Some(self.nominal),
            maximum: self.tolerance.map(|ppm| of(1_000_000 + ppm)),
        };
        Row { symbol: "R", values: Values::Resistance(limits) }
    }
}

impl From<Resistance> for Resistor {
    fn from(nominal: Resistance) -> Resistor {
        Resistor::new(nominal)
    }
}

/// Put a resistor of `resistance` between the nets `ends`. It panics if
/// `resistance` is zero.
pub fn add(sim: &mut Builder, ends: [NetId; 2], resistance: Resistance) {
    sim.add_element(Element::Resistor { ends, resistance });
}

#[cfg(test)]
mod tests;
