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

use microsim_core::sim::net::{Drive, NetId, Resistances};
use microsim_core::sim::{Builder, Time, first};

use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out, TwoInputs};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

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
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a), In::new(sim, pins.b)];
        let mut output = Out::delayed(sim, pins.y, Time::ZERO, RESISTANCES).push_pull(sim, name);
        sim.spawn(move |cx| async move {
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
        });
    }
}

/// The pins of the SN74LS86A's D and N packages: 14, with VCC on 14 and GND on
/// 7.
pub const PACKAGE: Package = Package::dip(14);

/// The nets of the gates in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [TwoInputs; 4] {
    [(1, 2, 3), (4, 5, 6), (9, 10, 8), (12, 13, 11)].map(|(a, b, y)| TwoInputs {
        a: pin(a),
        b: pin(b),
        y: pin(y),
    })
}

#[cfg(test)]
mod tests;
