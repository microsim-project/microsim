//! The APS512XXN-OBRx: a 512 Mbit pseudo-static RAM on eight or 16 data lines
//! at double transfer rate, AP Memory's "Xccela" bus.
//!
//! Written from AP Memory's APS512XXN-OBRx datasheet, revision 1.3, of August
//! 2022.
//!
//! It is a larger [APS6408L](super::aps6408l), whose module says how a command
//! goes. What it has besides:
//!
//! - 16 data lines, once MR8\[6\] is set. The instruction, the address and the
//!   mode registers stay on A/DQ0 to A/DQ7. An edge of CLK then has a word,
//!   whose upper byte has a strobe and a mask of its own, DQS/DM1. An address
//!   is that of a word, and has bit 10 left out. [`Psram::memory`] shows the
//!   lower byte of a word at twice its address, and the upper one after it.
//! - latencies of 6 and 7, for up to 200 MHz
//! - Global Reset at any time after its power-up, and no RESET#. The datasheet
//!   calls it "a power-up initialization method", and does not say, as the
//!   APS6408L's does, that it is for that alone.
//!
//! A row has 2048 bytes. A linear read that goes on beyond the first of the two
//! dies drives levels nobody knows, as "RA\[14\] boundary cross is NOT
//! supported".
//!
//! # What the datasheet leaves open
//!
//! What stops the run is as with the APS6408L. So does the Halfsleep and the
//! Deep Power Down mode of MR6, with [`ComponentFault::Unmodelled`].
//!
//! MR3's Self Refresh Flag is for a temperature that allows what MR4\[4:3\]
//! enables.
//!
//! # Timing
//!
//! The delays and [`Requirements`] are those of the grade for 200 MHz, which
//! all parts of table 1 have.
//!
//! [`ComponentFault::Unmodelled`]: microsim_core::ComponentFault::Unmodelled

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};

use super::octal::Lane;
use super::xccela::{self, Kind, Nets};
pub use super::xccela::{Psram, Refresh, Requirements, Timing};
use crate::output::{Loaded, Output, Voltages};

mod described;

pub use described::*;

/// The outputs, from table 26: VOL and VOH are 20% and 80% of VDDQ at 0.2 mA.
const OUTPUT: Output =
    Output::new(&[Voltages::new(1_620, Loaded::limit(324, 200), Loaded::limit(1_296, 200))]);

/// The size of the memory: 512 Mbit.
pub const SIZE: usize = 64 * 1024 * 1024;

static KIND: Kind = Kind {
    size: SIZE,
    die: SIZE / 2,
    row: 2048,
    // Tables 4, 5 and 7: a latency of 5, and 25 Ω.
    mr0: 0b010 << 2,
    // Tables 8 and 9: with Halfsleep, and the vendor ID. Tables 10 to 12: a
    // good die, generation 4 and 512 Mbit.
    identity: [1 << 7 | 0b01101, 0b110 << 5 | 0b11 << 3 | 0b110],
    mr3,
    mr4_reserved: 0,
    // Tables 5 and 15: 66, 109, 133, 166 and 200 MHz, the last three from table
    // 29.
    periods: &[
        Time::from_ps(15_151),
        Time::from_ps(9_174),
        Time::from_ps(7_500),
        Time::from_ps(6_000),
        Time::from_ps(5_000),
    ],
    is_wide: true,
    is_reset_again: true,
};

/// MR3: RBX is supported, table 13. Its Self Refresh Flag, table 14, goes by
/// the refresh that MR4\[4:3\] enables, table 16.
fn mr3(mr4: u8) -> u8 {
    let flag = match mr4 >> 3 & 0b11 {
        0b01 => 0b00,
        0b11 => 0b01,
        _ => 0b10,
    };
    1 << 7 | flag << 4
}

/// The nets the chip's pins are on, by the names of table 2.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// CE#, active low.
    pub ce: NetId,
    pub clk: NetId,
    /// A/DQ0 to A/DQ7, and DQ8 to DQ15.
    pub adq: [NetId; 16],
    /// DQS/DM0 and DQS/DM1.
    pub dqs: [NetId; 2],
}

/// The longest delays and the requirements of the APS512XXN-OBR, for up to 85
/// °C: tables 29 and 30.
pub const STANDARD: Timing = Timing {
    clock_to_strobe: Time::from_ps(6_500),
    strobe_to_data: Time::from_ps(400),
    clock_to_strobe_low: Time::from_ns(6),
    disable: Time::from_ns(6),
    row_crossing: Time::from_ns(65),
    refresh: Refresh::Random,
    requirements: Requirements {
        // 45% of 5 ns.
        clock_pulse: Time::from_ps(2_250),
        ce_before_clk: Time::from_ns(2),
        data_before_clk: Time::from_ps(500),
        deselect: Time::from_ns(24),
        select: Time::from_us(4),
        cycle: Time::from_ns(60),
        power_up: Time::from_us(150),
        // It has no RESET#.
        reset_pulse: Time::ZERO,
        reset: Time::from_us(2),
    },
};

/// The same of the APS512XXN-OBRX, for up to 105 °C.
pub const EXTENDED: Timing = Timing {
    requirements: Requirements { select: Time::from_us(1), ..STANDARD.requirements },
    ..STANDARD
};

/// Put an APS512XXN-OBRx on the board, holding nothing written yet.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) -> Psram {
    let Pins { ce, clk, adq, dqs } = pins;
    let [lower, upper] = [0, 1].map(|lane| Lane {
        data: std::array::from_fn(|line| adq[8 * lane + line]),
        strobe: dqs[lane],
    });
    let reset = sim.net_add("RESET# inside an APS512XXN");
    let nets = Nets { ce, clk, lower, upper: Some(upper), reset };
    xccela::add(sim, &KIND, nets, timing, &OUTPUT)
}

#[cfg(test)]
mod tests;
