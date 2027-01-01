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

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::Delays;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::adder;
use super::outputs::CD74_STANDARD;
use super::supply::HC;
use crate::description::{Add, Column, Description};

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

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing {
            c_in_to_s: [
                "tPLH,tPHL(CIN-S0)",
                "tPLH,tPHL(CIN-S1)",
                "tPLH,tPHL(CIN-S2)",
                "tPLH,tPHL(CIN-S3)",
            ]
            .map(time),
            operand_to_s: time("tPLH,tPHL(A,B-S)"),
            c_in_to_c_out: time("tPLH,tPHL(CIN-COUT)"),
            operand_to_c_out: time("tPLH,tPHL(A,B-COUT)"),
        }
    }
}

/// What contention findings name the outputs by.
const NAMES: [&str; 5] = ["S0", "S1", "S2", "S3", "COUT"];

/// Put a 74HC283 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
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
    adder::add(sim, pins, timing, NAMES, &CD74_STANDARD);
}

/// The CD74HC283's delays at VCC = 2 V, at most over −40 °C to 85 °C. The
/// datasheet gives no typical ones there.
pub const CD74_2V: Table = Table {
    rows: &[
        Row::at_most("tPLH,tPHL(CIN-S0)", Time::from_ns(200)),
        Row::at_most("tPLH,tPHL(CIN-S1)", Time::from_ns(225)),
        Row::at_most("tPLH,tPHL(CIN-S2)", Time::from_ns(245)),
        Row::at_most("tPLH,tPHL(CIN-S3)", Time::from_ns(290)),
        Row::at_most("tPLH,tPHL(A,B-S)", Time::from_ns(265)),
        Row::at_most("tPLH,tPHL(CIN-COUT)", Time::from_ns(245)),
        Row::at_most("tPLH,tPHL(A,B-COUT)", Time::from_ns(245)),
    ],
};

/// The CD74HC283's delays: typical at VCC = 5 V, 25 °C and 15 pF, and at most
/// at VCC = 4.5 V and 50 pF over −40 °C to 85 °C.
pub const CD74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_85C_4V5;
    Table {
        rows: &[
            Row::delay("tPLH,tPHL(CIN-S0)", TYPICAL.c_in_to_s[0], MAX.c_in_to_s[0]),
            Row::delay("tPLH,tPHL(CIN-S1)", TYPICAL.c_in_to_s[1], MAX.c_in_to_s[1]),
            Row::delay("tPLH,tPHL(CIN-S2)", TYPICAL.c_in_to_s[2], MAX.c_in_to_s[2]),
            Row::delay("tPLH,tPHL(CIN-S3)", TYPICAL.c_in_to_s[3], MAX.c_in_to_s[3]),
            Row::delay("tPLH,tPHL(A,B-S)", TYPICAL.operand_to_s, MAX.operand_to_s),
            Row::delay("tPLH,tPHL(CIN-COUT)", TYPICAL.c_in_to_c_out, MAX.c_in_to_c_out),
            Row::delay("tPLH,tPHL(A,B-COUT)", TYPICAL.operand_to_c_out, MAX.operand_to_c_out),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's CD74HC283, from sections 4, 5.2 and 5.5 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static CD74HC283: Description = Description {
    names: &[("CD74HC283E", "N16"), ("CD74HC283M", "D16")],
    pins: &[
        "S1", "B1", "A1", "S0", "A0", "B0", "CIN", "GND", "COUT", "S3", "B3", "A3", "S2", "A2",
        "B2", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&CD74_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCHS176",
        "E",
        "CD54HC283, CD74HC283, CD54HCT283, CD74HCT283 4-bit binary full adder with fast carry, datasheet",
        "https://www.ti.com/lit/ds/symlink/cd74hc283.pdf",
    )],
    symbols: &[
        ("tPLH,tPHL(CIN-S0)", "Delay from CIN to S0"),
        ("tPLH,tPHL(CIN-S1)", "Delay from CIN to S1"),
        ("tPLH,tPHL(CIN-S2)", "Delay from CIN to S2"),
        ("tPLH,tPHL(CIN-S3)", "Delay from CIN to S3"),
        ("tPLH,tPHL(A,B-S)", "Delay from A or B to its S"),
        ("tPLH,tPHL(CIN-COUT)", "Delay from CIN to COUT"),
        ("tPLH,tPHL(A,B-COUT)", "Delay from A or B to COUT"),
    ],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: CD74_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: CD74_4V5, add: ADD },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`CD74HC283`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        a: ["A0", "A1", "A2", "A3"].map(pin),
        b: ["B0", "B1", "B2", "B3"].map(pin),
        c_in: pin("CIN"),
        s: ["S0", "S1", "S2", "S3"].map(pin),
        c_out: pin("COUT"),
    }
}

#[cfg(test)]
mod tests;
