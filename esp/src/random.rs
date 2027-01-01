//! The random number generator, whose register is in APB_CTRL. TRM 1.4 chapter
//! 24.
//!
//! The numbers are random only to the firmware. They follow from the
//! simulation's seed, see [`microsim_core::sim::Sim::with_seed`], and the
//! chip's reference, so that a run can be repeated. Every read gives the next
//! one, and a reset does not start them over.
//!
//! On hardware a read sooner than the sources of noise have filled the
//! generator gives a number with less entropy, and with no source on "pseudo-
//! random numbers will be returned" (section 24.4). Neither is a finding here.
//!
//! The manual does not have the other registers of APB_CTRL. Touching one is a
//! fault.

use microsim_core::param::draw;
use microsim_core::peripheral::{BusCx, Reset};

use crate::block::{Model, READ_ONLY, Refused};

/// RNG_DATA_REG (register 24.1).
const RND_DATA: u32 = 0xB0;

#[derive(Clone)]
pub(crate) struct Random {
    seed: u64,
    reference: String,
    /// How many numbers were drawn.
    count: u64,
}

impl Random {
    /// The generator of the chip `reference` in a simulation with `seed`.
    pub fn new(seed: u64, reference: &str) -> Random {
        Random { seed, reference: reference.into(), count: 0 }
    }
}

impl Model for Random {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        if offset != RND_DATA {
            return Err(Refused::NoModel);
        }
        let word = draw(self.seed, &self.reference, &format!("RNG {}", self.count));
        self.count += 1;
        Ok(word as u32)
    }

    fn write(&mut self, offset: u32, _: u32, _: &mut BusCx) -> Result<(), Refused> {
        Err(if offset == RND_DATA { READ_ONLY } else { Refused::NoModel })
    }

    fn reset(&mut self, _: &Self, _: Reset, _: &mut BusCx) {}
}
