//! The MT45W4MW16BCGB: a 4M × 16 pseudo-static RAM, CellularRAM 1.5, which
//! reads and writes without a clock, by pages and in bursts.
//!
//! Written from Micron's MT45W4MW16BCGB datasheet, revision F, September 2007,
//! by page.
//!
//! # What is modelled
//!
//! Asynchronous reads and writes, with and without ADV#, page mode, and bursts
//! at a fixed and at a variable latency, with WAIT, the wrapping and the end of
//! a row. Bursts that are suspended, as CLK stops, and bursts that another one
//! interrupts. The bus configuration register (BCR), the refresh configuration
//! register (RCR) and the device identification register (DIDR), through CRE
//! and through the software sequence. Partial-array refresh and deep
//! power-down, which lose what the memory held. The drive strength reads as it
//! is written, and changes nothing. The DIDR has the first version, which the
//! datasheet does not say of any one chip.
//!
//! The memory holds nothing that anybody knows until it is written. Reading it
//! then drives levels nobody knows, which are a finding for whoever samples
//! them. [`Psram::memory`] shows what it holds. What is written to a part of it
//! that is not refreshed is lost at once. On hardware it takes a while.
//!
//! # Refresh
//!
//! The chip refreshes itself while CE# is high. A burst read that comes in the
//! way of it at a variable latency waits for up to twice as long, which WAIT
//! shows (page 17). The datasheet does not say which ones do. [`Refresh`] says
//! what the model does, and [`Timing`]'s constants have none that does.
//!
//! In burst and in page mode, the chip needs an opportunity to refresh every
//! tCEM: CE# high for longer than 15 ns, or while CLK rises (note 2 on page
//! 39). Without one, and where WE# stays low for longer than tCEM without a
//! clock, is a [`Protocol`](microsim_core::FindingKind::Protocol) finding.
//!
//! # What the datasheet leaves open
//!
//! These stop the run with [`ComponentFault::Undefined`]:
//!
//! - a value of a register that is reserved, and a write to the DIDR,
//! - a write before ADV# was low,
//! - a third write of the software sequence that names no register, which a
//!   program that only reads the last word twice and then writes it makes too,
//!   and a fourth access elsewhere,
//! - a burst read with LB# or UB# high, a burst write with OE# low, and one
//!   that goes on after it has wrapped.
//!
//! A burst read that goes on after it has wrapped, or after the end of its row,
//! shows levels nobody knows. What a burst writes after the end of its row is
//! lost, as WAIT says.
//!
//! An asynchronous access after a burst, without CE# high between them, stops
//! the run with [`ComponentFault::Unmodelled`].
//!
//! # Timing
//!
//! What misses one of the [`Requirements`] is a finding, and the model carries
//! on as if it had been met. Between the shortest and the longest delay that
//! the datasheet gives, an output is at a level nobody knows.
//!
//! [`ComponentFault::Undefined`]: microsim_core::ComponentFault::Undefined
//! [`ComponentFault::Unmodelled`]: microsim_core::ComponentFault::Unmodelled

use chip::{Chip, Inputs, Outputs};
use microsim_core::param::{self, Parameters};
use microsim_core::pin::In;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Sim, State, Time};

use super::sparse::Sparse;
use crate::output::{Loaded, Output, Voltages};

mod chip;
mod described;
mod registers;

pub use described::*;

/// The outputs, from table 11: 0.2 VCCQ and 0.8 VCCQ at 0.2 mA, at half the
/// drive strength.
const OUTPUT: Output = Output::new(&[
    Voltages::new(1_700, Loaded::limit(340, 200), Loaded::limit(1_360, 200)),
    Voltages::new(2_500, Loaded::limit(500, 200), Loaded::limit(2_000, 200)),
    Voltages::new(3_300, Loaded::limit(660, 200), Loaded::limit(2_640, 200)),
]);

/// The size of the memory in words of 16 bits.
pub const WORDS: usize = 1 << 22;

/// The nets the chip's pins are on, by the names of table 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A21, A0 the least significant.
    pub address: [NetId; 22],
    /// DQ0 to DQ15, DQ0 the least significant.
    pub data: [NetId; 16],
    pub clk: NetId,
    /// ADV#, address valid, active low.
    pub adv: NetId,
    /// CRE, control register enable.
    pub cre: NetId,
    /// CE#, chip enable, active low.
    pub ce: NetId,
    /// OE#, output enable, active low.
    pub oe: NetId,
    /// WE#, write enable, active low.
    pub we: NetId,
    /// LB# and UB#, the enables of DQ0 to DQ7 and of DQ8 to DQ15, active low.
    pub bytes: [NetId; 2],
    pub wait: NetId,
}

/// Which burst reads come in the way of a refresh, at the variable latency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refresh {
    /// None.
    Never,
    /// All, for as long as it takes at most.
    Always,
    /// Some, and for how long, as follows from the simulation's seed.
    Random,
}

/// The chip's delays, and what it asks of its inputs: tables 16 to 20.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tAA, from the address to the data, at most.
    pub address_to_output: Time,
    /// tAADV, from ADV# low to the data, at most.
    pub adv_to_output: Time,
    /// tAPA, from the address within a page to the data, at most.
    pub page_to_output: Time,
    /// tBA, from LB# or UB# low to the data, at most.
    pub byte_to_output: Time,
    /// tCO, from CE# low to the data, at most.
    pub ce_to_output: Time,
    /// tOE, from OE# low to the data, at most.
    pub oe_to_output: Time,
    /// tBOE, the same in a burst.
    pub burst_oe_to_output: Time,
    /// tABA, from CLK to the first data of a burst read at the variable
    /// latency, at most.
    pub burst_to_output: Time,
    /// tACLK, from CLK to the data, and tKHTL, from CLK to WAIT, at most.
    pub clock_to_output: Time,
    /// The same at the longest latency: 4 if it is variable, 8 if it is fixed.
    pub clock_to_output_longest: Time,
    /// tKOH, from CLK to the end of the data, at least.
    pub clock_hold: Time,
    /// tOH, from the address to the end of the data, at least.
    pub output_hold: Time,
    /// tCEW, from CE# low to WAIT, at most.
    pub ce_to_wait: Time,
    /// tLZ, from CE# low to driven outputs, at least.
    pub ce_to_low_z: Time,
    /// tOLZ, from OE# low to driven outputs, at least.
    pub oe_to_low_z: Time,
    /// tBLZ, from LB# or UB# low to driven outputs, at least.
    pub byte_to_low_z: Time,
    /// tOW, from WE# high to driven outputs, at least.
    pub we_to_low_z: Time,
    /// tHZ, tOHZ, tBHZ and tWHZ, to outputs at high impedance, at most.
    pub disable: Time,
    /// tHZ and tOHZ in a burst.
    pub burst_disable: Time,
    /// What the refresh does to the latency.
    pub refresh: Refresh,
    pub requirements: Requirements,
}

/// What is checked on the inputs.
///
/// Not checked: tRC and tPC, as data of a cycle that is too short are never
/// valid, tWC, which tAW is as long as, the times that are 0, and tAVH in
/// bursts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tAVS, the address before ADV# rises.
    pub address_before_adv: Time,
    /// tAVH, the address after ADV# rises.
    pub address_after_adv: Time,
    /// tCVS, CE# low before ADV# rises.
    pub ce_before_adv: Time,
    /// tVP, ADV# low.
    pub adv_pulse: Time,
    /// tAW, tVS, tBW and tCW: the address, and ADV#, LB#, UB# and CE# low,
    /// before the end of a write.
    pub select_before_end: Time,
    /// tWP, WE# low.
    pub write_pulse: Time,
    /// tWPH, WE# high between writes.
    pub write_gap: Time,
    /// tDW, the data before the end of a write.
    pub data_before_end: Time,
    /// tCPH and tCBPH, CE# high between accesses.
    pub deselect: Time,
    /// tCEM, without an opportunity to refresh.
    pub select: Time,
    /// tCLK, the period of CLK.
    pub clock_period: Time,
    /// The same at a variable latency of 2, from table 6.
    pub clock_period_variable_2: Time,
    /// tKP, CLK high or low.
    pub clock_pulse: Time,
    /// tCSP, CE# before CLK rises.
    pub ce_before_clk: Time,
    /// tSP, the other inputs before CLK rises.
    pub before_clk: Time,
    /// tHD, the inputs after CLK rises.
    pub after_clk: Time,
    /// tPU, from power-up, or from the end of deep power-down, to the first
    /// access.
    pub power_up: Time,
    /// tDPD, in deep power-down.
    pub sleep: Time,
    /// tDPDX, CE# low to end deep power-down.
    pub wake: Time,
}

impl Timing {
    /// The -7013, for 133 MHz.
    pub const MT45W4MW16BCGB_7013: Timing = Timing {
        address_to_output: Time::from_ns(70),
        adv_to_output: Time::from_ns(70),
        page_to_output: Time::from_ns(20),
        byte_to_output: Time::from_ns(70),
        ce_to_output: Time::from_ns(70),
        oe_to_output: Time::from_ns(20),
        burst_oe_to_output: Time::from_ns(20),
        burst_to_output: Time::from_ps(35_500),
        clock_to_output: Time::from_ns(7),
        clock_to_output_longest: Time::from_ps(5_500),
        clock_hold: Time::from_ns(2),
        output_hold: Time::from_ns(5),
        ce_to_wait: Time::from_ps(7_500),
        ce_to_low_z: Time::from_ns(10),
        oe_to_low_z: Time::from_ns(3),
        byte_to_low_z: Time::from_ns(10),
        we_to_low_z: Time::from_ns(5),
        disable: Time::from_ns(8),
        burst_disable: Time::from_ns(7),
        refresh: Refresh::Never,
        requirements: Requirements {
            address_before_adv: Time::from_ns(5),
            address_after_adv: Time::from_ns(2),
            ce_before_adv: Time::from_ns(7),
            adv_pulse: Time::from_ns(5),
            select_before_end: Time::from_ns(70),
            write_pulse: Time::from_ns(45),
            write_gap: Time::from_ns(10),
            data_before_end: Time::from_ns(20),
            deselect: Time::from_ns(5),
            select: Time::from_us(4),
            clock_period: Time::from_ps(7_500),
            clock_period_variable_2: Time::from_ns(15),
            clock_pulse: Time::from_ns(3),
            ce_before_clk: Time::from_ps(2_500),
            before_clk: Time::from_ns(2),
            after_clk: Time::from_ps(1_500),
            power_up: Time::from_us(150),
            sleep: Time::from_us(10),
            wake: Time::from_us(10),
        },
    };

    /// The -701, for 104 MHz.
    pub const MT45W4MW16BCGB_701: Timing = Timing {
        burst_to_output: Time::from_ps(35_900),
        clock_to_output_longest: Time::from_ns(7),
        requirements: Requirements {
            clock_period: Time::from_ps(9_620),
            ce_before_clk: Time::from_ns(3),
            before_clk: Time::from_ns(3),
            after_clk: Time::from_ns(2),
            ..Timing::MT45W4MW16BCGB_7013.requirements
        },
        ..Timing::MT45W4MW16BCGB_7013
    };

    /// The -708, for 80 MHz.
    pub const MT45W4MW16BCGB_708: Timing = Timing {
        burst_to_output: Time::from_ps(46_500),
        clock_to_output: Time::from_ns(9),
        clock_to_output_longest: Time::from_ns(9),
        requirements: Requirements {
            deselect: Time::from_ns(6),
            clock_period: Time::from_ps(12_500),
            clock_period_variable_2: Time::from_ps(19_200),
            clock_pulse: Time::from_ns(4),
            ce_before_clk: Time::from_ns(4),
            ..Timing::MT45W4MW16BCGB_701.requirements
        },
        ..Timing::MT45W4MW16BCGB_701
    };

    /// This timing with the delays of `parameters`, for the component that
    /// `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            address_to_output: time("tAA"),
            adv_to_output: time("tAADV"),
            page_to_output: time("tAPA"),
            byte_to_output: time("tBA"),
            ce_to_output: time("tCO"),
            oe_to_output: time("tOE"),
            burst_oe_to_output: time("tBOE"),
            clock_to_output: time("tACLK"),
            clock_hold: time("tKOH"),
            output_hold: time("tOH"),
            ce_to_wait: time("tCEW"),
            ..self
        }
    }
}

/// What the memory holds: each byte, if anybody knows it. Word `n` is bytes
/// `2 * n`, of DQ0 to DQ7, and `2 * n + 1`.
type Memory = Sparse<Option<u8>>;

/// An MT45W4MW16BCGB on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Psram {
    memory: State<Memory>,
}

impl Psram {
    /// What the memory holds from word `address` on, `count` words: `None`
    /// where nobody knows all the bits.
    pub fn memory(&self, sim: &mut Sim, address: usize, count: usize) -> Vec<Option<u16>> {
        sim.with_state(&self.memory, |memory| {
            (address..address + count)
                .map(|word| {
                    Some(u16::from_le_bytes([memory.get(2 * word)?, memory.get(2 * word + 1)?]))
                })
                .collect()
        })
    }
}

/// What findings name the address inputs by.
const ADDRESS: [&str; 22] = [
    "A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "A9", "A10", "A11", "A12", "A13", "A14",
    "A15", "A16", "A17", "A18", "A19", "A20", "A21",
];

/// What findings name the data inputs and outputs by.
const DATA: [&str; 16] = [
    "DQ0", "DQ1", "DQ2", "DQ3", "DQ4", "DQ5", "DQ6", "DQ7", "DQ8", "DQ9", "DQ10", "DQ11", "DQ12",
    "DQ13", "DQ14", "DQ15",
];

/// Put an MT45W4MW16BCGB on the board, holding nothing written yet.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) -> Psram {
    let through = OUTPUT.of(sim);
    let input = |net, name| In::new(sim, net).named(name);
    let inputs = Inputs {
        address: std::array::from_fn(|bit| input(pins.address[bit], ADDRESS[bit])),
        data: std::array::from_fn(|bit| input(pins.data[bit], DATA[bit])),
        bytes: [input(pins.bytes[0], "LB#"), input(pins.bytes[1], "UB#")],
        clk: input(pins.clk, "CLK"),
        adv: input(pins.adv, "ADV#"),
        cre: input(pins.cre, "CRE"),
        ce: input(pins.ce, "CE#"),
        oe: input(pins.oe, "OE#"),
        we: input(pins.we, "WE#"),
    };
    let outputs = Outputs::new(sim, &pins, &through);
    let memory = sim.state(Memory::new(None));
    let (component, all): (_, &Sim) = (sim.component(), sim);
    let seed = param::draw(all.seed(), &all.component(component).reference, "refresh");
    let kept = memory.clone();
    sim.powered_spawn(move |cx| {
        Chip::new(cx, inputs, outputs.clone(), timing, seed, kept.clone()).run()
    });
    Psram { memory }
}

#[cfg(test)]
mod tests;
