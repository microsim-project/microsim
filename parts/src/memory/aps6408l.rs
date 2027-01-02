//! The APS6408L-3OBMx: a 64 Mbit pseudo-static RAM on eight data lines at
//! double transfer rate, AP Memory's "Xccela" bus.
//!
//! Written from AP Memory's APS6408L-3OBMx datasheet, revision 4.0, of June
//! 2023.
//!
//! A command starts when CE# falls and ends when it rises. The chip takes the
//! instruction at the first rising edge of CLK, and an address of four bytes at
//! the next two rising and falling edges (section 8.3). The data come with both
//! edges after a latency that counts from the third rising edge, which has the
//! address's third byte. In a read the chip strobes them with DQS/DM. In a
//! write the controller holds DQS/DM high for the bytes that the chip is to
//! leave as they are.
//!
//! # What is modelled
//!
//! All commands of the table in section 8.4, and the mode registers of tables 3
//! to 19 with the latencies, the bursts and the crossing of rows in a linear
//! read. MR0's drive strength reads as it is written, and changes nothing. MR3
//! has Self Refresh Flag at 0 while MR4 allows the slow refresh, as at room
//! temperature, and the bits that are reserved read as 0.
// TODO: measure on hardware: the reserved bits of MR1 to MR3.
//!
//! The chip has to be initialised after power-up, with RESET# or with Global
//! Reset, once tPU has passed (section 7). A command before that stops the run.
//! RESET# "can be left floating", and has a weak pull-up.
//!
//! The memory holds nothing that anybody knows until it is written, and after
//! each reset. Reading it drives levels nobody knows, which are a finding for
//! whoever samples them. [`Psram::memory`] shows what it holds.
//!
//! # Refresh
//!
//! The chip refreshes itself, between commands. A read that comes in the way of
//! it has its data later, by up to the latency once more, unless MR0 has a
//! fixed latency (section 8.5). The datasheet does not say how often. The
//! parameter [`Refresh`] says what the model does: it puts off every read by a
//! number of clocks that follows from the simulation's seed, unless a test asks
//! for something else.
//!
//! No refresh fits in while CE# is low, so CE# may stay low for tCEM at most.
//! Longer is a [`Protocol`](microsim_core::FindingKind::Protocol) finding.
//!
//! # What the datasheet leaves open
//!
//! These stop the run with [`ComponentFault::Undefined`]:
//!
//! - an instruction that is not in the table, or Global Reset after the
//!   initialisation, as it "can be used ONLY as Power-up initialization",
//! - an odd address, or one with the unused bits set,
//! - a mode register that is not there, a write to one that is read-only or
//!   without its byte, and a value that is reserved,
//! - a write of an odd number of bytes, or of none,
//! - RESET# low while CE# is.
//!
//! A linear read past the last row drives levels nobody knows.
//!
//! The partial array self refresh of MR4 stops the run with
//! [`ComponentFault::Unmodelled`].
//!
//! # Timing
//!
//! DQS/DM follows CLK by tDQSCK, and the data are valid tDQSQ after it, and at
//! levels nobody knows in between (figure 9). DQS/DM goes low tCQLZ after the
//! fourth rising edge of a read, and all are released tHZ after CE# rises. Of
//! what table 28 asks of the inputs, [`Requirements`] has what is checked. What
//! misses it is a finding, and the model carries on as if it had been met.
//!
//! [`ComponentFault::Undefined`]: microsim_core::ComponentFault::Undefined
//! [`ComponentFault::Unmodelled`]: microsim_core::ComponentFault::Unmodelled

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};

use super::octal::Lane;
use super::xccela::{self, Kind, Nets};
pub use super::xccela::{Psram, Refresh, Requirements, Timing};
use crate::output::{Loaded, Output, Voltages};

mod described;

pub use described::*;

/// The outputs, from table 25: VOL and VOH are 20% and 80% of VDDQ at 0.2 mA.
const OUTPUT: Output =
    Output::new(&[Voltages::new(2_700, Loaded::limit(540, 200), Loaded::limit(2_160, 200))]);

/// The size of the memory: 64 Mbit.
pub const SIZE: usize = 8 * 1024 * 1024;

static KIND: Kind = Kind {
    size: SIZE,
    die: SIZE,
    row: 1024,
    // Tables 4, 5 and 7: a latency of 5, and 100 Ω.
    mr0: 0b010 << 2 | 0b01,
    // The vendor ID of table 8, and a good die, generation 3 and 64 Mbit, of
    // tables 9 to 11.
    identity: [0b01101, 1 << 7 | 0b10 << 3 | 0b011],
    mr3,
    mr4_reserved: 1 << 4,
    // Tables 5 and 15: 66, 109 and 133 MHz, the last from table 28.
    periods: &[Time::from_ps(15_151), Time::from_ps(9_174), Time::from_ps(7_500)],
    is_wide: false,
    is_reset_again: false,
};

/// MR3: RBX is supported, on 3 V, tables 12 and 13. Its Self Refresh Flag,
/// table 14, goes by MR4's RF, table 16.
fn mr3(mr4: u8) -> u8 {
    const RF: u8 = 1 << 3;
    const SRF: u8 = 1 << 5;
    1 << 7 | 1 << 6 | if mr4 & RF == 0 { SRF } else { 0 }
}

/// The nets the chip's pins are on, by the names of table 2.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// CE#, active low.
    pub ce: NetId,
    pub clk: NetId,
    /// A/DQ0 to A/DQ7.
    pub adq: [NetId; 8],
    /// DQS/DM.
    pub dqs: NetId,
    /// RESET#, active low.
    pub reset: NetId,
}

/// The longest delays and the requirements of the APS6408L-3OBM, for up to
/// 85 °C.
pub const STANDARD: Timing = Timing {
    clock_to_strobe: Time::from_ps(5_500),
    strobe_to_data: Time::from_ps(600),
    clock_to_strobe_low: Time::from_ns(6),
    disable: Time::from_ns(6),
    row_crossing: Time::from_ns(65),
    refresh: Refresh::Random,
    requirements: Requirements {
        // 45% of 7.5 ns.
        clock_pulse: Time::from_ps(3_375),
        ce_before_clk: Time::from_ps(2_500),
        data_before_clk: Time::from_ps(1_100),
        deselect: Time::from_ns(18),
        select: Time::from_us(8),
        cycle: Time::from_ns(60),
        power_up: Time::from_us(150),
        reset_pulse: Time::from_us(1),
        reset: Time::from_us(2),
    },
};

/// The same of the APS6408L-3OBMX, for up to 105 °C.
pub const EXTENDED: Timing = Timing {
    requirements: Requirements { select: Time::from_us(3), ..STANDARD.requirements },
    ..STANDARD
};

/// Put an APS6408L on the board, holding nothing written yet.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) -> Psram {
    let Pins { ce, clk, adq, dqs, reset } = pins;
    let nets = Nets { ce, clk, lower: Lane { data: adq, strobe: dqs }, upper: None, reset };
    xccela::add(sim, &KIND, nets, timing, &OUTPUT)
}

#[cfg(test)]
mod tests;
