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

use chip::Chip;
use microsim_core::param::{self, Parameters};
use microsim_core::pin::In;
use microsim_core::sim::net::{Drive, Electrical, Electricals, NetId};
use microsim_core::sim::{Builder, Sim, State, Time};

use super::octal::{self, Bus};
use super::sparse::Sparse;
use crate::output::{Loaded, Output, Voltages};

mod chip;
mod described;

pub use described::*;

/// The outputs, from table 25: VOL and VOH are 20% and 80% of VDDQ at 0.2 mA.
const OUTPUT: Output =
    Output::new(&[Voltages::new(2_700, Loaded::limit(540, 200), Loaded::limit(2_160, 200))]);

/// RESET#'s pull-up, of which section 5 only says that it is weak.
const PULL_UP: Electrical = Electrical { pull_up: 100_000.0, ..Electrical::PLACEHOLDER };

/// The size of the memory: 64 Mbit.
pub const SIZE: usize = 8 * 1024 * 1024;

/// The size of a row, which a burst stays within.
const ROW: usize = 1024;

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

/// How the refresh puts off the data of a read with a variable latency, by up
/// to the latency of MR0 once more.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refresh {
    /// Not at all.
    Never,
    /// By the most.
    Most,
    /// By a number of clocks that follows from the simulation's seed.
    Random,
}

/// The chip's delays, and what it asks of its inputs: tables 28 and 29.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tDQSCK, from CLK to DQS/DM.
    pub clock_to_strobe: Time,
    /// tDQSQ, from DQS/DM to the data.
    pub strobe_to_data: Time,
    /// tCQLZ, from CLK rising to DQS/DM low.
    pub clock_to_strobe_low: Time,
    /// tHZ, from CE# rising to the outputs at high impedance.
    pub disable: Time,
    /// tRBXwait, how long a read waits between two rows.
    pub row_crossing: Time,
    /// What the refresh does to the latency of a read.
    pub refresh: Refresh,
    pub requirements: Requirements,
}

/// What is checked on the inputs.
///
/// Not checked: the hold times, and CE# rising relative to CLK.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tCH and tCL, CLK high or low.
    pub clock_pulse: Time,
    /// tCSP, CE# low before CLK rises.
    pub ce_before_clk: Time,
    /// tSP and tDS, A/DQ and DM before an edge of CLK.
    pub data_before_clk: Time,
    /// tCPH, CE# high between commands.
    pub deselect: Time,
    /// tCEM, CE# low at most.
    pub select: Time,
    /// tRC, from the first rising edge of a command to that of the next.
    pub cycle: Time,
    /// tPU, from power-up to the initialisation.
    pub power_up: Time,
    /// tRP, RESET# low.
    pub reset_pulse: Time,
    /// tRST, from a reset to a command.
    pub reset: Time,
}

impl Timing {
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
        requirements: Requirements { select: Time::from_us(3), ..Timing::STANDARD.requirements },
        ..Timing::STANDARD
    };

    /// This timing with the delays of `parameters`, for the component that
    /// `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            clock_to_strobe: time("tDQSCK"),
            strobe_to_data: time("tDQSQ"),
            clock_to_strobe_low: time("tCQLZ"),
            disable: time("tHZ"),
            row_crossing: time("tRBXwait"),
            ..self
        }
    }
}

/// What the memory holds: each byte, if anybody knows it.
type Memory = Sparse<Option<u8>>;

/// An APS6408L on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Psram {
    memory: State<Memory>,
}

impl Psram {
    /// What the memory holds from `address` on, `count` bytes: `None` where
    /// nothing was written.
    pub fn memory(&self, sim: &mut Sim, address: usize, count: usize) -> Vec<Option<u8>> {
        sim.with_state(&self.memory, |memory| memory.read(address..address + count))
    }
}

/// What the chip's findings name its inputs and requirements.
const LABELS: octal::Labels = octal::Labels {
    select: "CE#",
    clock: "CLK",
    data: ["A/DQ0", "A/DQ1", "A/DQ2", "A/DQ3", "A/DQ4", "A/DQ5", "A/DQ6", "A/DQ7"],
    strobe: "DQS/DM",
    select_setup: "CE# before CLK↑ (tCSP)",
    data_setup: "A/DQ and DM before CLK (tSP, tDS)",
    deselect: "CE# high (tCPH)",
    clock_high: "CLK high (tCH)",
    clock_low: "CLK low (tCL)",
    clock_period: "the clock for the latency code",
};

/// Put an APS6408L on the board, holding nothing written yet.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) -> Psram {
    let through: Electricals = (&OUTPUT.of(sim)).into();
    let pull_up = sim.driver_add(pins.reset, PULL_UP);
    let reset = In::new(sim, pins.reset).named("RESET#");
    let ce = In::new(sim, pins.ce).named("CE#");
    let nets = octal::Nets {
        select: pins.ce,
        clock: pins.clk,
        data: pins.adq,
        strobe: pins.dqs,
        error: None,
    };
    let required = timing.requirements;
    let requirements = octal::Requirements {
        select_setup: required.ce_before_clk,
        data_setup: required.data_before_clk,
        deselect: required.deselect,
        clock_pulse: required.clock_pulse,
    };
    let bus = Bus::new(sim, nets, reset, &LABELS, requirements, timing.disable, &through);
    let memory = sim.state(Memory::new(None));
    let (component, all): (_, &Sim) = (sim.component(), sim);
    let seed = param::draw(all.seed(), &all.component(component).reference, "refresh");
    let kept = memory.clone();
    sim.powered_spawn(move |cx| {
        cx.drive(pull_up, Drive::PullUp);
        Chip::new(cx, bus.clone(), [reset, ce], timing, seed, kept.clone()).run()
    });
    sim.powered_spawn(move |cx| octal::select_watch(cx, ce, required.select, chip::TOO_LONG));
    Psram { memory }
}

#[cfg(test)]
mod tests;
