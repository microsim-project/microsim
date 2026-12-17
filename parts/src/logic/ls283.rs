//! The 74LS283: a 4-bit binary full adder with fast carry.
//!
//! Written from Texas Instruments' SN54LS283/SN74LS283 datasheet, SDLS095A,
//! revised March 1988. Other makers' parts behave the same, with their own
//! timing.
//!
//! Σ1 to Σ4 and C4 are the sum of the words A and B and the carry in C0,
//! with C4 the carry out (page 1, description and function table).
//!
//! An output is driven to a level nobody knows while it depends on an
//! input that is not a plain 0 or 1. Each Σ depends on its own A and B and
//! on the carry into its bit. A carry is the majority of the A, B and carry
//! of the bit below, so it is known while two of them are known and agree,
//! whatever the third does. That includes an open input: TTL inputs left
//! open tend to read high, but the datasheet gives them no level.
//!
//! # Timing
//!
//! Each output follows a change of an input after the delay the datasheet
//! gives from that input (page 4). When several inputs change at once, it
//! follows after the longest of their delays. The datasheet gives no delay
//! from A or B to the Σ of a higher bit, which they reach through the
//! carry. The model takes the longer of the delays from A or B to its own
//! Σ and from C0 to any Σ, both of which run through the same look-ahead
//! logic (page 2, logic diagram).

use microsim_core::sim::Sim;
use microsim_core::sim::net::NetId;

use microsim_logic::Delays;
use microsim_logic::package::Package;

use super::adder;

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A1 to A4, A1 the least significant.
    pub a: [NetId; 4],
    /// B1 to B4, B1 the least significant.
    pub b: [NetId; 4],
    /// C0, the carry in.
    pub c0: NetId,
    /// Σ1 to Σ4, Σ1 the least significant.
    pub sum: [NetId; 4],
    /// C4, the carry out.
    pub c4: NetId,
}

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From C0 to any Σ.
    pub carry_in_to_sum: Delays,
    /// From Ai or Bi to Σi.
    pub operand_to_sum: Delays,
    /// From C0 to C4.
    pub carry_in_to_carry: Delays,
    /// From any A or B to C4.
    pub operand_to_carry: Delays,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing {
        carry_in_to_sum: Delays::ns(16, 15),
        operand_to_sum: Delays::ns(15, 15),
        carry_in_to_carry: Delays::ns(11, 11),
        operand_to_carry: Delays::ns(11, 12),
    };

    /// The maximum.
    pub const MAX_5V: Timing = Timing {
        carry_in_to_sum: Delays::ns(24, 24),
        operand_to_sum: Delays::ns(24, 24),
        carry_in_to_carry: Delays::ns(17, 22),
        operand_to_carry: Delays::ns(17, 17),
    };
}

/// What contention findings name the outputs by.
const NAMES: [&str; 5] = ["74LS283 Σ1", "74LS283 Σ2", "74LS283 Σ3", "74LS283 Σ4", "74LS283 C4"];

/// Put a 74LS283 on the board.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let pins =
        adder::Pins { a: pins.a, b: pins.b, carry_in: pins.c0, sum: pins.sum, carry_out: pins.c4 };
    let timing = adder::Timing {
        carry_in_to_sum: [timing.carry_in_to_sum; 4],
        operand_to_sum: timing.operand_to_sum,
        carry_in_to_carry: timing.carry_in_to_carry,
        operand_to_carry: timing.operand_to_carry,
    };
    adder::add(sim, pins, timing, NAMES);
}

/// The pins of the SN74LS283's D and N packages: 16, with VCC on 16 and GND on
/// 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        a: [5, 3, 14, 12].map(&pin),
        b: [6, 2, 15, 11].map(&pin),
        c0: pin(7),
        sum: [4, 1, 13, 10].map(&pin),
        c4: pin(9),
    }
}

#[cfg(test)]
mod tests;
