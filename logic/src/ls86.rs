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

use microsim_core::sim::net::Drive;
use microsim_core::sim::{Sim, Time, first};

use crate::{In, Out, TwoInputs};

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A or B to Y while the other input is low.
    pub other_low: Delays,
    /// From A or B to Y while the other input is high.
    pub other_high: Delays,
}

/// tPLH and tPHL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Delays {
    /// tPLH, to Y rising.
    pub rise: Time,
    /// tPHL, to Y falling.
    pub fall: Time,
}

impl Delays {
    /// The delay to `drive`: to a level nobody knows, the shorter.
    fn to(self, drive: Drive) -> Time {
        match drive {
            Drive::High => self.rise,
            Drive::Low => self.fall,
            _ => self.rise.min(self.fall),
        }
    }
}

const fn delays(rise: u64, fall: u64) -> Delays {
    Delays { rise: Time::from_ns(rise), fall: Time::from_ns(fall) }
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing { other_low: delays(12, 10), other_high: delays(20, 13) };

    /// The maximum.
    pub const MAX_5V: Timing = Timing { other_low: delays(23, 17), other_high: delays(30, 22) };
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["74LS86 1Y", "74LS86 2Y", "74LS86 3Y", "74LS86 4Y"];

/// Put a 74LS86 on the board, with its 4 gates on `gates`.
pub fn add(sim: &mut Sim, gates: [TwoInputs; 4], timing: Timing) {
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a), In::new(sim, pins.b)];
        let mut output = Out::delayed(sim, pins.y, Time::ZERO).push_pull(sim, name);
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

#[cfg(test)]
mod tests;
