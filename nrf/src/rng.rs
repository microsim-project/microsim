//! RNG, the random number generator.
//!
//! 4413_417 v1.11 section 6.21. The numbers follow from the simulation's seed
//! and the chip's reference on the board, so that a run can be repeated. A
//! reset does not start them over, as a chip does not repeat its numbers
//! either.
//!
//! # Timing
//!
//! The first number comes tRNG,START and the time for a byte after START, and
//! the others that time apart. The time is the typical one of section 6.21.4.1,
//! always, while on the chip it "may vary from one byte to the next". The
//! numbers are spread evenly without the bias correction too.
//!
//! # What is a fault
//!
//! What the document does not define: a START while the RNG runs, and changing
//! CONFIG then.
// TODO: check on hardware what a second START does.

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;

use crate::interface::{Io, Model, Refused, Short};

const START: u32 = 0x000;
const STOP: u32 = 0x004;
const VALRDY: u32 = 0x100;
const CONFIG: u32 = 0x504;
const VALUE: u32 = 0x508;

/// tRNG,START.
const START_UP: Time = Time::from_us(128);
/// tRNG,RAW and tRNG,BC.
const BYTE: [Time; 2] = [Time::from_us(30), Time::from_us(120)];

#[derive(Clone)]
pub(crate) struct Rng {
    /// What the next number follows from.
    state: u64,
    /// The time at which the next number is ready, if the RNG runs.
    ready: Option<Time>,
    /// DERCEN of CONFIG.
    is_corrected: bool,
    value: u8,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng { state: seed, ready: None, is_corrected: false, value: 0 }
    }

    /// The next number, by SplitMix64.
    fn draw(&mut self) -> u8 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mixed = (self.state ^ self.state >> 30).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        let mixed = (mixed ^ mixed >> 27).wrapping_mul(0x94D0_49BB_1331_11EB);
        (mixed ^ mixed >> 31) as u8
    }

    fn byte(&self) -> Time {
        BYTE[usize::from(self.is_corrected)]
    }
}

impl Model for Rng {
    const SHORTS: &'static [Short] = &[(0, VALRDY, STOP)];

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match task {
            START if self.ready.is_some() => {
                return Err(Refused::Undefined("a START of the RNG while it runs"));
            }
            START => self.ready = Some(io.bus.time() + START_UP + self.byte()),
            STOP => self.ready = None,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn next(&self, io: &Io) -> Option<u64> {
        self.ready.map(|ready| io.bus.clock.edge_at_or_after(ready))
    }

    fn step(&mut self, io: &mut Io) -> Result<(), Refused> {
        self.ready = self.ready.map(|ready| ready + self.byte());
        self.value = self.draw();
        io.event(VALRDY);
        Ok(())
    }

    fn read(&mut self, offset: u32, _: &mut Io) -> Result<u32, Refused> {
        match offset {
            CONFIG => Ok(self.is_corrected.into()),
            VALUE => Ok(self.value.into()),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut Io) -> Result<(), Refused> {
        match offset {
            CONFIG if value > 1 => Err(Refused::Undefined("a reserved bit of the RNG's CONFIG")),
            CONFIG if self.ready.is_some() => {
                Err(Refused::Undefined("a write of the RNG's CONFIG while it runs"))
            }
            CONFIG => {
                self.is_corrected = value == 1;
                Ok(())
            }
            VALUE => Err(Refused::Undefined("a write of VALUE, which can only be read")),
            _ => Err(Refused::NoModel),
        }
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        *self = Rng { state: self.state, ..initial.clone() };
    }
}
