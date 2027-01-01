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

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::Delays;
use microsim_core::sim::Builder;
use microsim_core::sim::net::NetId;
use microsim_core::units::Voltage;

use super::adder;
use super::outputs::LS_STANDARD;
use super::supply::LS;
use crate::description::{Add, Column, Description};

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

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing {
            carry_in_to_sum: Delays { rise: time("tPLH(C0-S)"), fall: time("tPHL(C0-S)") },
            operand_to_sum: Delays { rise: time("tPLH(A,B-S)"), fall: time("tPHL(A,B-S)") },
            carry_in_to_carry: Delays { rise: time("tPLH(C0-C4)"), fall: time("tPHL(C0-C4)") },
            operand_to_carry: Delays { rise: time("tPLH(A,B-C4)"), fall: time("tPHL(A,B-C4)") },
        }
    }
}

/// What contention findings name the outputs by.
const NAMES: [&str; 5] = ["Σ1", "Σ2", "Σ3", "Σ4", "C4"];

/// Put a 74LS283 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let pins =
        adder::Pins { a: pins.a, b: pins.b, carry_in: pins.c0, sum: pins.sum, carry_out: pins.c4 };
    let timing = adder::Timing {
        carry_in_to_sum: [timing.carry_in_to_sum; 4],
        operand_to_sum: timing.operand_to_sum,
        carry_in_to_carry: timing.carry_in_to_carry,
        operand_to_carry: timing.operand_to_carry,
    };
    adder::add(sim, pins, timing, NAMES, &LS_STANDARD);
}

/// The SN74LS283's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH(C0-S)", TYPICAL.carry_in_to_sum.rise, MAX.carry_in_to_sum.rise),
            Row::delay("tPHL(C0-S)", TYPICAL.carry_in_to_sum.fall, MAX.carry_in_to_sum.fall),
            Row::delay("tPLH(A,B-S)", TYPICAL.operand_to_sum.rise, MAX.operand_to_sum.rise),
            Row::delay("tPHL(A,B-S)", TYPICAL.operand_to_sum.fall, MAX.operand_to_sum.fall),
            Row::delay("tPLH(C0-C4)", TYPICAL.carry_in_to_carry.rise, MAX.carry_in_to_carry.rise),
            Row::delay("tPHL(C0-C4)", TYPICAL.carry_in_to_carry.fall, MAX.carry_in_to_carry.fall),
            Row::delay("tPLH(A,B-C4)", TYPICAL.operand_to_carry.rise, MAX.operand_to_carry.rise),
            Row::delay("tPHL(A,B-C4)", TYPICAL.operand_to_carry.fall, MAX.operand_to_carry.fall),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's SN74LS283, from pages 1 and 4 of its datasheet. The pins S1 to S4
/// are its Σ1 to Σ4.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS283: Description = Description {
    names: &[("SN74LS283D", "D16"), ("SN74LS283N", "N16"), ("SN74LS283NS", "NS16")],
    pins: &[
        "S2", "B2", "A2", "S1", "A1", "B1", "C0", "GND", "C4", "S4", "B4", "A4", "S3", "A3", "B3",
        "VCC",
    ],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS095",
        "A",
        "SN54283, SN54LS283, SN74283, SN74LS283 4-bit binary full adders with fast carry, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls283.pdf",
    )],
    symbols: &[
        ("tPLH(C0-S)", "Delay from C0 to S rising"),
        ("tPHL(C0-S)", "Delay from C0 to S falling"),
        ("tPLH(A,B-S)", "Delay from A or B to S rising"),
        ("tPHL(A,B-S)", "Delay from A or B to S falling"),
        ("tPLH(C0-C4)", "Delay from C0 to C4 rising"),
        ("tPHL(C0-C4)", "Delay from C0 to C4 falling"),
        ("tPLH(A,B-C4)", "Delay from A or B to C4 rising"),
        ("tPHL(A,B-C4)", "Delay from A or B to C4 falling"),
    ],
    columns: &[Column { from: Voltage::from_mv(4750), parameters: TABLE, add: ADD }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS283`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        a: ["A1", "A2", "A3", "A4"].map(pin),
        b: ["B1", "B2", "B3", "B4"].map(pin),
        c0: pin("C0"),
        sum: ["S1", "S2", "S3", "S4"].map(pin),
        c4: pin("C4"),
    }
}

#[cfg(test)]
mod tests;
