//! The W956D8MBYA and W956A8MBYA: 64 Mbit HyperRAMs, pseudo-static RAMs on
//! HyperBus, for 1.8 V and 3 V.
//!
//! Written from Winbond's W956D8MBYA / W956A8MBYA datasheet, revision A01-006,
//! of 29 July 2022.
//!
//! A transaction starts when CS# falls and ends when it rises. The chip takes
//! six bytes of command and address with the first six edges of CK (section
//! 7.1), and says with RWDS whether the latency comes twice. The latency counts
//! from the fourth edge, and the data come with both edges after it (figures 27
//! to 31). In a read the chip strobes them with RWDS. In a write the controller
//! holds RWDS high for the bytes that the chip is to leave as they are.
//!
//! # What is modelled
//!
//! Reads and writes of the memory and of the registers, with the latencies and
//! the bursts of Configuration Register 0, Hybrid Sleep, Deep Power Down and
//! RESET#. The drive strength reads as it is written, and changes nothing.
//!
//! The memory holds nothing that anybody knows until it is written, nor after
//! RESET# or Deep Power Down. Reading it drives levels nobody knows, which are
//! a finding for whoever samples them. [`HyperRam::memory`] shows what it
//! holds.
//!
//! The first byte of a word is that at the even address.
//!
//! # Refresh
//!
//! The chip refreshes itself between transactions. One that comes in the way of
//! it has the latency twice, as RWDS says, and with the fixed latency each has
//! (section 9.4.4). The datasheet does not say which ones do. The parameter
//! [`Refresh`] says what the model does: it goes by the simulation's seed,
//! unless a test asks for something else.
//!
//! No refresh fits in while CS# is low, so CS# may stay low for tCSM at most.
//! Longer is a [`Protocol`](microsim_core::FindingKind::Protocol) finding.
//!
//! # What the datasheet leaves open
//!
//! These stop the run with [`ComponentFault::Undefined`]:
//!
//! - CS# that falls or rises while CK is high, or rises within the command and
//!   address,
//! - an address beyond the memory, and a register that is not there,
//! - a write to a register that is read-only, that is not linear or not of a
//!   single word, and a value that is reserved,
//! - RESET# low while CS# is.
//!
//! The chip "may" hold RWDS low for a while where a read crosses "memory array
//! boundaries" (section 7.2). The model never does.
//!
//! The differential clock and the partial array refresh of Configuration
//! Register 1 stop the run with [`ComponentFault::Unmodelled`]. CK# is not
//! connected inside the model, as the chip does not use it with a single-ended
//! clock.
//!
//! # Timing
//!
//! Tables 21 to 24 have columns by the clock. The model has the longest delay
//! of them, and asks for the least that one of them does, so a slow clock may
//! miss what its own column asks for. RWDS follows CK by tCKDS, and the data
//! are valid tDSS after it, and at levels nobody knows in between. The clock is
//! held to what table 8 has for the latency.
//!
//! What misses one of the [`Requirements`] is a finding, and the model carries
//! on as if it had been met.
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

/// The outputs, from section 11.3.1: 0.2 V from the rails at 0.1 mA.
const OUTPUT_1V8: Output =
    Output::new(&[Voltages::new(1_700, Loaded::limit(200, 100), Loaded::limit(1_500, 100))]);
const OUTPUT_3V: Output =
    Output::new(&[Voltages::new(2_700, Loaded::limit(200, 100), Loaded::limit(2_500, 100))]);

/// RESET#'s pull-up, the strongest that section 11.3.3 allows: 15 µA at 3.6 V.
const PULL_UP: Electrical = Electrical { pull_up: 240_000.0, ..Electrical::PLACEHOLDER };

/// The size of the memory in bytes: 64 Mbit.
pub const SIZE: usize = 8 * 1024 * 1024;

/// The nets the chip's pins are on, by the names of section 4.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// CS#, active low.
    pub cs: NetId,
    pub ck: NetId,
    /// DQ0 to DQ7.
    pub dq: [NetId; 8],
    pub rwds: NetId,
    /// RESET#, active low.
    pub reset: NetId,
}

/// Which transactions come in the way of a refresh, with the variable latency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refresh {
    /// None.
    Never,
    /// All.
    Always,
    /// Some, which follow from the simulation's seed.
    Random,
}

/// The chip's delays, and what it asks of its inputs: tables 15, 17 and 21 to
/// 26.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tDSV, from CS# falling to RWDS.
    pub select_to_strobe: Time,
    /// tCKDSR, from CK to RWDS low after the command and address of a read.
    pub clock_to_strobe_low: Time,
    /// tCKDS, from CK to RWDS in a read.
    pub clock_to_strobe: Time,
    /// tDSS, from RWDS to the data.
    pub strobe_to_data: Time,
    /// tDSZ and tOZ, to the outputs at high impedance.
    pub disable: Time,
    /// What the refresh does to the latency.
    pub refresh: Refresh,
    pub requirements: Requirements,
}

/// What is checked on the inputs.
///
/// Not checked: the hold times, the longest period of CK, and that the
/// controller holds RWDS low before the data of a write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tCKHP, CK high or low.
    pub clock_pulse: Time,
    /// tCSS, CS# low before CK rises.
    pub cs_before_ck: Time,
    /// tIS, DQ and RWDS before an edge of CK.
    pub data_before_ck: Time,
    /// tCSHI, CS# high between transactions.
    pub deselect: Time,
    /// tRWR, from CS# rising to the fourth edge of CK of the next transaction.
    pub recovery: Time,
    /// tCSM, CS# low at most.
    pub select: Time,
    /// tVCS, from power-up to the first transaction.
    pub power_up: Time,
    /// tRP, RESET# low.
    pub reset_pulse: Time,
    /// tRH, from RESET# high to CS# low.
    pub reset: Time,
}

impl Timing {
    /// The timing of the W956D8MBYA, for 1.8 V.
    pub const LOW_VOLTAGE: Timing = Timing {
        select_to_strobe: Time::from_ns(12),
        clock_to_strobe_low: Time::from_ps(5_500),
        clock_to_strobe: Time::from_ps(5_500),
        strobe_to_data: Time::from_ps(800),
        disable: Time::from_ns(6),
        refresh: Refresh::Random,
        requirements: Requirements {
            // 45% of 5 ns.
            clock_pulse: Time::from_ps(2_250),
            cs_before_ck: Time::from_ns(3),
            data_before_ck: Time::from_ps(500),
            deselect: Time::from_ns(6),
            recovery: Time::from_ns(35),
            select: Time::from_us(4),
            power_up: Time::from_us(150),
            reset_pulse: Time::from_ns(200),
            reset: Time::from_ns(200),
        },
    };

    /// The timing of the W956A8MBYA, for 3 V.
    pub const STANDARD: Timing = Timing {
        clock_to_strobe_low: Time::from_ns(7),
        clock_to_strobe: Time::from_ns(7),
        disable: Time::from_ns(7),
        ..Timing::LOW_VOLTAGE
    };

    /// This timing with the delays of `parameters`, for the component that
    /// `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            select_to_strobe: time("tDSV"),
            clock_to_strobe_low: time("tCKDSR"),
            clock_to_strobe: time("tCKDS"),
            strobe_to_data: time("tDSS"),
            disable: time("tDSZ"),
            ..self
        }
    }
}

/// What the memory holds: each byte, if anybody knows it.
type Memory = Sparse<Option<u8>>;

/// A HyperRAM on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct HyperRam {
    memory: State<Memory>,
}

impl HyperRam {
    /// What the memory holds from `address` on, `count` bytes: `None` where
    /// nothing was written.
    pub fn memory(&self, sim: &mut Sim, address: usize, count: usize) -> Vec<Option<u8>> {
        sim.with_state(&self.memory, |memory| memory.read(address..address + count))
    }
}

/// What the chip's findings name its inputs and requirements.
const LABELS: octal::Labels = octal::Labels {
    select: "CS#",
    clock: "CK",
    data: ["DQ0", "DQ1", "DQ2", "DQ3", "DQ4", "DQ5", "DQ6", "DQ7"],
    strobe: "RWDS",
    upper: None,
    select_setup: "CS# before CK↑ (tCSS)",
    data_setup: "DQ and RWDS before CK (tIS)",
    deselect: "CS# high (tCSHI)",
    clock_high: "CK high (tCKHP)",
    clock_low: "CK low (tCKHP)",
    clock_period: "the clock for the latency",
};

/// Put a W956A8MBYA, for 3 V, on the board, holding nothing written yet.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) -> HyperRam {
    place(sim, pins, timing, &OUTPUT_3V)
}

/// Put a W956D8MBYA, for 1.8 V, on the board, holding nothing written yet.
pub fn add_low_voltage(sim: &mut Builder, pins: Pins, timing: Timing) -> HyperRam {
    place(sim, pins, timing, &OUTPUT_1V8)
}

fn place(sim: &mut Builder, pins: Pins, timing: Timing, output: &'static Output) -> HyperRam {
    let through: Electricals = (&output.of(sim)).into();
    let pull_up = sim.driver_add(pins.reset, PULL_UP);
    let reset = In::new(sim, pins.reset).named("RESET#");
    let cs = In::new(sim, pins.cs).named("CS#");
    let nets = octal::Nets {
        select: pins.cs,
        clock: pins.ck,
        data: pins.dq,
        strobe: pins.rwds,
        upper: None,
        error: None,
    };
    let required = timing.requirements;
    let requirements = octal::Requirements {
        select_setup: required.cs_before_ck,
        data_setup: required.data_before_ck,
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
        Chip::new(cx, bus.clone(), [reset, cs], timing, seed, kept.clone()).run()
    });
    sim.powered_spawn(move |cx| octal::select_watch(cx, cs, required.select, chip::TOO_LONG));
    HyperRam { memory }
}

#[cfg(test)]
mod tests;
