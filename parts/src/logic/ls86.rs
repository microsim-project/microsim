//! The 74LS86: four 2-input XOR gates.
//!
//! Written from Texas Instruments' SN54LS86A/SN74LS86A datasheet, SDLS124,
//! revised March 1988. TI marks the part obsolete. Other makers' parts
//! behave the same, with their own timing.
//!
//! In each gate, Y is high while A and B differ, and low while they are the
//! same (page 1, description). How long Y takes to follow an input depends
//! on the level of the other input (page 4): tPLH and tPHL are longer while
//! it is high. While an input is not a plain 0 or 1, Y is driven to a level
//! nobody knows, after the shorter of tPLH and tPHL. That includes an open
//! input: TTL inputs left open tend to read high, but the datasheet gives
//! them no level.

use microsim_core::param::{Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::Drive;
use microsim_core::sim::{Builder, Time, first};
use microsim_core::units::Voltage;

use super::gates::two_inputs;
use super::outputs::LS_STANDARD;
use super::supply::LS;
use crate::description::{Add, Column, Description};
use crate::gate::TwoInputs;

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A or B to Y while the other input is low.
    pub other_low: Delays,
    /// From A or B to Y while the other input is high.
    pub other_high: Delays,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing =
        Timing { other_low: Delays::ns(12, 10), other_high: Delays::ns(20, 13) };

    /// The maximum.
    pub const MAX_5V: Timing =
        Timing { other_low: Delays::ns(23, 17), other_high: Delays::ns(30, 22) };
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["1Y", "2Y", "3Y", "4Y"];

/// Put a 74LS86 on the board, with its 4 gates on `gates`.
pub fn add(sim: &mut Builder, gates: [TwoInputs; 4], timing: Timing) {
    let through = LS_STANDARD.of(sim);
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a), In::new(sim, pins.b)];
        let output = Out::delayed(sim, pins.y, Time::ZERO, &through).push_pull(sim, name);
        sim.powered_spawn(move |cx| {
            let mut output = output.clone();
            async move {
                loop {
                    let drive = match inputs.map(In::bit) {
                        [Some(a), Some(b)] if a != b => Drive::High,
                        [Some(_), Some(_)] => Drive::Low,
                        _ => Drive::Unknown,
                    };
                    // The delays the level of each input sets for a change of
                    // the other. While an input is not a plain 0 or 1, Y is
                    // unknown whatever the other does.
                    let set_by = inputs.map(|input| match input.bit() {
                        Some(true) => timing.other_high.to(drive),
                        _ => timing.other_low.to(drive),
                    });
                    let [a_changed, b_changed] = inputs.map(|input| input.changed_at() == cx.now());
                    // Both at once leave Y as it was, unless one goes to a
                    // level nobody knows. The datasheet gives no delay for
                    // that, and the longer is taken.
                    let delay = match (a_changed, b_changed) {
                        (true, false) => set_by[1],
                        (false, true) => set_by[0],
                        _ => set_by[0].max(set_by[1]),
                    };
                    output.drive_after(drive, delay);
                    first(inputs.map(In::changed)).await;
                }
            }
        });
    }
}

/// The SN74LS86A's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH(other input low)", TYPICAL.other_low.rise, MAX.other_low.rise),
            Row::delay("tPHL(other input low)", TYPICAL.other_low.fall, MAX.other_low.fall),
            Row::delay("tPLH(other input high)", TYPICAL.other_high.rise, MAX.other_high.rise),
            Row::delay("tPHL(other input high)", TYPICAL.other_high.fall, MAX.other_high.fall),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    let delays =
        |rise, fall| Delays { rise: parameters.time(rise, sim), fall: parameters.time(fall, sim) };
    let timing = Timing {
        other_low: delays("tPLH(other input low)", "tPHL(other input low)"),
        other_high: delays("tPLH(other input high)", "tPHL(other input high)"),
    };
    add(sim, two_inputs(pin), timing);
    None
};

/// TI's SN74LS86A, from pages 1 and 4 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS86A: Description = Description {
    names: &[("SN74LS86AD", "D14"), ("SN74LS86AN", "N14")],
    pins: &["1A", "1B", "1Y", "2A", "2B", "2Y", "GND", "3Y", "3A", "3B", "4Y", "4A", "4B", "VCC"],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS124",
        "1988-03",
        "SN5486, SN54LS86A, SN54S86, SN7486, SN74LS86A, SN74S86 quadruple 2-input exclusive-OR gates, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls86a.pdf",
    )],
    symbols: &[
        ("tPLH(other input low)", "Delay from A or B to Y rising, with the other input low"),
        ("tPHL(other input low)", "Delay from A or B to Y falling, with the other input low"),
        ("tPLH(other input high)", "Delay from A or B to Y rising, with the other input high"),
        ("tPHL(other input high)", "Delay from A or B to Y falling, with the other input high"),
    ],
    columns: &[Column { from: Voltage::from_mv(4750), parameters: TABLE, add: ADD }],
};

#[cfg(test)]
mod tests;
