//! The random number generator. TRM 1.4 chapter 24. Its register is in
//! [`crate::apb_ctrl`].
//!
//! The numbers are random only to the firmware. They follow from the
//! simulation's seed, see [`microsim_core::sim::Sim::with_seed`], and the
//! chip's reference, so that a run can be repeated. Every read gives the next
//! one, and a reset does not start them over.
//!
//! On hardware a read sooner than the sources of noise have filled the
//! generator gives a number with less entropy, and with no source on "pseudo-
//! random numbers will be returned" (section 24.4). Neither is a finding here.

use microsim_core::param::draw;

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

    pub fn next(&mut self) -> u32 {
        let word = draw(self.seed, &self.reference, &format!("RNG {}", self.count));
        self.count += 1;
        word as u32
    }
}
