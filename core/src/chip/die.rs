//! A chip's die, as a test reaches it.

use crate::sim::{Quantity, Sim};

/// The die of a chip with a temperature sensor, for a test to give it its
/// temperature.
///
/// It is the [handle](crate::part::Part::handle) of a chip that is built by its
/// name. Until the test sets a temperature, the chip's sensor has none to
/// measure, and converting it stops the run.
#[derive(Clone, Debug)]
pub struct Die {
    temperature: Quantity<f64>,
}

impl Die {
    /// A die whose temperature nobody has set.
    pub fn new(sim: &Sim) -> Die {
        Die { temperature: Quantity::unset(sim) }
    }

    /// Have the chip's sensor measure `celsius` from now on.
    pub fn set_temperature(&self, sim: &mut Sim, celsius: f64) {
        self.temperature.set_now(sim, celsius);
    }

    /// The temperature that the chip's sensor measures, in °C, to set it for
    /// later times.
    pub fn temperature(&self) -> &Quantity<f64> {
        &self.temperature
    }
}
