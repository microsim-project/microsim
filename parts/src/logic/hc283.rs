//! The 74HC283: a 4-bit binary full adder with fast carry.
//!
//! Written from Texas Instruments' CDx4HC283 datasheet, SCHS176 rev E.
//! Other makers' parts behave the same, with their own timing. The 74HCT283
//! of the same datasheet has other input levels and delays, and is not this
//! model.
//!
//! S0 to S3 and COUT are the sum of the words A and B and the carry in CIN,
//! with COUT set "if the sum exceeds 15" (section 7.1).
//!
//! An output is driven to a level nobody knows while it depends on an
//! input that is not a plain 0 or 1. Each S depends on its own A and B and
//! on the carry into its bit. A carry is the majority of the A, B and carry
//! of the bit below, so it is known while two of them are known and agree,
//! whatever the third does. That includes an open input: section 9.1 says
//! that inputs "must not ever be left floating".
//!
//! # Timing
//!
//! Each output follows a change of an input after the delay the datasheet
//! gives from that input (section 5.5), which it gives for each S from
//! CIN. When several inputs change at once, it follows after the longest of
//! their delays. The datasheet gives no delay from A or B to the S of a
//! higher bit, which they reach through the carry. The model takes the
//! longer of the delays from A or B to its own S and from CIN to that
//! higher S. The datasheet gives tPLH and tPHL as one figure, so rising and
//! falling outputs take the same time.

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Sim, Time};

use microsim_logic::Delays;
use microsim_logic::package::Package;

use super::adder;

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 4.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A3, A0 the least significant.
    pub a: [NetId; 4],
    /// B0 to B3, B0 the least significant.
    pub b: [NetId; 4],
    /// CIN, the carry in.
    pub c_in: NetId,
    /// S0 to S3, S0 the least significant.
    pub s: [NetId; 4],
    /// COUT, the carry out.
    pub c_out: NetId,
}

/// The propagation delays, tPLH and tPHL, from the datasheet's section 5.5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From CIN to S0, S1, S2 and S3.
    pub c_in_to_s: [Time; 4],
    /// From An or Bn to Sn.
    pub operand_to_s: Time,
    /// From CIN to COUT.
    pub c_in_to_c_out: Time,
    /// From any A or B to COUT.
    pub operand_to_c_out: Time,
}

impl Timing {
    /// Typical, at VCC = 5 V, 25 °C and a load of 15 pF, the only typical
    /// figures the datasheet gives.
    pub const TYPICAL_5V: Timing = Timing {
        c_in_to_s: [Time::from_ns(13), Time::from_ns(15), Time::from_ns(16), Time::from_ns(19)],
        operand_to_s: Time::from_ns(18),
        c_in_to_c_out: Time::from_ns(16),
        operand_to_c_out: Time::from_ns(16),
    };

    /// The maximum at VCC = 4.5 V, 25 °C and a load of 50 pF.
    pub const MAX_25C_4V5: Timing = Timing {
        c_in_to_s: [Time::from_ns(32), Time::from_ns(36), Time::from_ns(39), Time::from_ns(46)],
        operand_to_s: Time::from_ns(42),
        c_in_to_c_out: Time::from_ns(39),
        operand_to_c_out: Time::from_ns(39),
    };

    /// The maximum over −40 °C to 85 °C, at VCC = 4.5 V and a load of
    /// 50 pF.
    pub const MAX_85C_4V5: Timing = Timing {
        c_in_to_s: [Time::from_ns(40), Time::from_ns(45), Time::from_ns(49), Time::from_ns(58)],
        operand_to_s: Time::from_ns(53),
        c_in_to_c_out: Time::from_ns(49),
        operand_to_c_out: Time::from_ns(49),
    };
}

/// What contention findings name the outputs by.
const NAMES: [&str; 5] = ["74HC283 S0", "74HC283 S1", "74HC283 S2", "74HC283 S3", "74HC283 COUT"];

/// Put a 74HC283 on the board.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing) {
    let pins = adder::Pins {
        a: pins.a,
        b: pins.b,
        carry_in: pins.c_in,
        sum: pins.s,
        carry_out: pins.c_out,
    };
    let both = |time: Time| Delays { rise: time, fall: time };
    let timing = adder::Timing {
        carry_in_to_sum: timing.c_in_to_s.map(both),
        operand_to_sum: both(timing.operand_to_s),
        carry_in_to_carry: both(timing.c_in_to_c_out),
        operand_to_carry: both(timing.operand_to_c_out),
    };
    adder::add(sim, pins, timing, NAMES);
}

/// The pins of the CD74HC283's J, N and D packages: 16, with VCC on 16 and
/// GND on 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        a: [5, 3, 14, 12].map(&pin),
        b: [6, 2, 15, 11].map(&pin),
        c_in: pin(7),
        s: [4, 1, 13, 10].map(&pin),
        c_out: pin(9),
    }
}

#[cfg(test)]
mod tests;
