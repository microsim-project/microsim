//! AP Memory's pseudo-static RAMs on its "Xccela" bus, of which [`Kind`] says
//! how each differs: see [`aps6408l`](super::aps6408l) and
//! [`aps512xxn`](super::aps512xxn).

use chip::Chip;
use microsim_core::param::{self, Parameters};
use microsim_core::pin::In;
use microsim_core::sim::net::{Drive, Electrical, Electricals, NetId};
use microsim_core::sim::{Builder, Sim, State, Time};

use super::octal::{self, Bus, Lane};
use super::sparse::Sparse;
use crate::output::Output;

mod chip;

/// RESET#'s pull-up, of which section 5 of the APS6408L's datasheet only says
/// that it is weak.
const PULL_UP: Electrical = Electrical { pull_up: 100_000.0, ..Electrical::PLACEHOLDER };

/// What differs between the chips.
#[derive(Debug)]
pub(super) struct Kind {
    /// The size of the memory in bytes.
    pub size: usize,
    /// The size of a die, which a linear read does not go on beyond.
    pub die: usize,
    /// The size of a row, which a burst stays within.
    pub row: usize,
    /// MR0 after a reset. MR4 and MR8 are the same in all.
    pub mr0: u8,
    /// MR1 and MR2.
    pub identity: [u8; 2],
    /// MR3, which depends on MR4.
    pub mr3: fn(u8) -> u8,
    /// The bits of MR4 that are reserved.
    pub mr4_reserved: u8,
    /// The shortest period of CLK for each latency, from 3 on.
    pub periods: &'static [Time],
    /// It has 16 data lines, which MR8\[6\] turns on, and MR6.
    pub is_wide: bool,
    /// It takes Global Reset after its initialisation too.
    pub is_reset_again: bool,
}

/// The nets of the chip's pins.
#[derive(Clone, Copy, Debug)]
pub(super) struct Nets {
    pub ce: NetId,
    pub clk: NetId,
    pub lower: Lane<NetId>,
    pub upper: Option<Lane<NetId>>,
    /// RESET#, which a chip without the pin has inside.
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

/// The chip's delays, and what it asks of its inputs.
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
    /// tRP, RESET# low, on a chip that has it.
    pub reset_pulse: Time,
    /// tRST, from a reset to a command.
    pub reset: Time,
}

impl Timing {
    /// This timing with the delays of `parameters`, for the component that
    /// `sim` builds.
    pub(super) fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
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

/// The RAM on the board, as seen by a test.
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
    upper: Some(Lane {
        data: ["DQ8", "DQ9", "DQ10", "DQ11", "DQ12", "DQ13", "DQ14", "DQ15"],
        strobe: "DQS/DM1",
    }),
    select_setup: "CE# before CLK↑ (tCSP)",
    data_setup: "A/DQ and DM before CLK (tSP, tDS)",
    deselect: "CE# high (tCPH)",
    clock_high: "CLK high (tCH)",
    clock_low: "CLK low (tCL)",
    clock_period: "the clock for the latency code",
};

/// Put a chip on the board, holding nothing written yet.
pub(super) fn add(
    sim: &mut Builder,
    kind: &'static Kind,
    nets: Nets,
    timing: Timing,
    output: &'static Output,
) -> Psram {
    let through: Electricals = (&output.of(sim)).into();
    let pull_up = sim.driver_add(nets.reset, PULL_UP);
    let reset = In::new(sim, nets.reset).named("RESET#");
    let ce = In::new(sim, nets.ce).named("CE#");
    let nets = octal::Nets {
        select: nets.ce,
        clock: nets.clk,
        data: nets.lower.data,
        strobe: nets.lower.strobe,
        upper: nets.upper,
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
        Chip::new(cx, kind, bus.clone(), [reset, ce], timing, seed, kept.clone()).run()
    });
    sim.powered_spawn(move |cx| octal::select_watch(cx, ce, required.select, chip::TOO_LONG));
    Psram { memory }
}
