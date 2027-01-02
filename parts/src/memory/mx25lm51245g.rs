//! The MX25LM51245G: a 512 Mbit flash on one or eight data lines, at single or
//! double transfer rate, Macronix's "OctaFlash".
//!
//! Written from Macronix's MX25LM51245G datasheet, PM2357 revision 1.1, of June
//! 2020.
//!
//! The chip starts in the SPI mode, with an instruction of a byte on SIO0 and
//! data on SIO1. Configuration Register 2 switches it to the octal ones, STR
//! OPI and DTR OPI, in which the instruction has a second byte, its complement,
//! and an address has always four (section 8). At double transfer rate the
//! second byte of each two of the memory comes first (figure 43), and DQS
//! strobes what the chip sends.
//!
//! # What is modelled
//!
//! The reads, programs and erases of the memory in the three modes, with the
//! wrapped bursts of Set Burst Length, the status, configuration and security
//! registers, block protection, the identification, deep power-down, and the
//! resets by RESET# and by instructions. A program and an erase take their
//! time, during which the chip refuses most instructions. DEFDOPI# and DEFSOPI#
//! can be programmed, once, and hold from the next reset on.
//!
//! An OPI instruction whose second byte is no complement does nothing but to
//! set CRCERR, as the register's table has it. An instruction with the wrong
//! number of clocks does nothing.
//!
//! The error correction finds no errors in the memory. But a second program of
//! one of its 16-byte chunks without an erase between disables it there
//! (section 12-1), and each read of such a chunk is recorded in Configuration
//! Register 2 and pulls ECS# low, unless its ECS bits have that otherwise. ECS#
//! follows the clock by tECSV, from the chunk's first byte to the first after
//! it.
//!
//! The strength of the outputs (ODS) reads as it is written, and changes
//! nothing. The bits of the status and the configuration register that are
//! reserved read as 0.
// TODO: measure on hardware: the reserved bits, and when ECS# goes low.
//!
//! These have no model and stop the run with [`ComponentFault::Unmodelled`]:
//!
//! - Read SFDP Mode, as the datasheet has none of its contents,
//! - suspend and resume, the secured OTP and Write Security Register,
//! - fast boot, the preamble bits, DQS at single transfer rate and its
//!   pre-cycle, and the parity check,
//! - advanced sector protection with its passwords,
//! - power that comes back after a write that its loss cut short.
//!
//! # What the datasheet leaves open
//!
//! These stop the run with [`ComponentFault::Undefined`]:
//!
//! - an instruction that is not in the tables, "which will potentially enter
//!   the hidden mode" (section 8, note 1),
//! - an address that the memory does not have, or an odd one at double transfer
//!   rate,
//! - a program without data,
//! - a value of a register that is reserved or not allowed,
//! - a reset while the chip is busy: "data could be lost".
//!
//! What comes after the three bytes of the identification are levels nobody
//! knows.
//!
//! # Timing
//!
//! Outputs follow CLK by tCLQV, or tCHQV at double transfer rate, and are held
//! for tCLQX. In between they are at levels nobody knows. DQS comes tDQSQ
//! before the data, so both are at their latest (figure 4), and the data are
//! held up to tQHS before its next edge. All are released tSHQZ after CS#
//! rises. Of what the datasheet asks of the inputs, [`Requirements`] has what
//! is checked. What misses it is a finding, and the model carries on as if it
//! had been met.
//!
//! # Power
//!
//! The chip keeps its memory and its non-volatile bits without power, and loses
//! the rest.
//!
//! [`ComponentFault::Undefined`]: microsim_core::ComponentFault::Undefined
//! [`ComponentFault::Unmodelled`]: microsim_core::ComponentFault::Unmodelled

use std::collections::BTreeSet;

use chip::Chip;
use microsim_core::param::Parameters;
use microsim_core::pin::In;
use microsim_core::sim::net::{Drive, Electrical, Electricals, NetId};
use microsim_core::sim::{Builder, Sim, State, Time};

use super::octal::{self, Bus};
use super::sparse::Sparse;
use crate::output::{Loaded, Output, Voltages};

mod chip;
mod described;

pub use described::*;

/// The outputs, from table 23, which gives VOL and VOH at 100 µA only.
const OUTPUT: Output =
    Output::new(&[Voltages::new(2_700, Loaded::limit(200, 100), Loaded::limit(2_500, 100))]);

/// RESET#'s pull-up while nothing is connected to it: note 1 of table 2.
const PULL_UP: Electrical = Electrical { pull_up: 100_000.0, ..Electrical::PLACEHOLDER };

/// The size of the memory: 512 Mbit.
pub const SIZE: usize = 64 * 1024 * 1024;

/// The sizes of a page, which a program stays within, of a sector and of a
/// block.
const PAGE: usize = 256;
const SECTOR: usize = 4 * 1024;
const BLOCK: usize = 64 * 1024;
/// The size of a chunk of the error correction, table 18.
const CHUNK: usize = 16;

/// The nets the chip's pins are on, by the names of table 2.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// CS#, active low.
    pub cs: NetId,
    pub sclk: NetId,
    /// SIO0 to SIO7, of which the first two are SI and SO in the SPI mode.
    pub sio: [NetId; 8],
    pub dqs: NetId,
    /// RESET#, active low.
    pub reset: NetId,
    /// ECS#, open drain and active low, which only the BGA has.
    pub ecs: Option<NetId>,
}

/// What the chip keeps without power.
#[derive(Clone, Debug)]
struct Stored {
    memory: Sparse<u8>,
    /// The chunks that were programmed twice since they were erased.
    doubled: BTreeSet<usize>,
    /// BP3 to BP0 of the status register.
    status: u8,
    /// TB of the configuration register.
    configuration: u8,
    /// Configuration Register 2 at 40000000h.
    defaults: u8,
    /// Until when a write goes on, which a loss of power cuts short.
    writing_until: Option<Time>,
}

/// An MX25LM51245G on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Flash {
    stored: State<Stored>,
}

impl Flash {
    /// What the memory holds from `address` on, `count` bytes, with the data of
    /// a program or an erase that still goes on.
    pub fn memory(&self, sim: &mut Sim, address: usize, count: usize) -> Vec<u8> {
        sim.with_state(&self.stored, |stored| stored.memory.read(address..address + count))
    }
}

/// The chip's delays, and what it asks of its inputs: table 24.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tCLQV and tCHQV, from CLK to the data.
    pub clock_to_output: Time,
    /// tCLQX, for how long the data are held after CLK falls.
    pub output_hold: Time,
    /// tDQSQ, from DQS to the data.
    pub strobe_to_data: Time,
    /// tQHS, from the end of the data to the next edge of DQS.
    pub strobe_hold_skew: Time,
    /// tSHQZ, from CS# rising to the outputs at high impedance.
    pub disable: Time,
    /// tECSV, from CLK to ECS#.
    pub clock_to_error: Time,
    /// How long the chip is busy after its instructions.
    pub cycles: Cycles,
    pub requirements: Requirements,
}

/// How long the chip is busy, from CS# rising: table 24.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cycles {
    /// tW, a write of the status or the configuration register.
    pub status: Time,
    /// tW2N, a write of a non-volatile bit of Configuration Register 2.
    pub defaults: Time,
    /// tPP, a program of a page.
    pub program: Time,
    /// tSE, an erase of a sector.
    pub sector: Time,
    /// tBE, an erase of a block.
    pub block: Time,
    /// tCE, an erase of the whole memory.
    pub chip: Time,
}

impl Cycles {
    /// The longest times.
    pub const MAX: Cycles = Cycles {
        status: Time::from_ms(40),
        defaults: Time::from_us(60),
        program: Time::from_us(750),
        sector: Time::from_ms(400),
        block: Time::from_ms(2_000),
        chip: Time::from_ms(300_000),
    };
}

/// What is checked on the inputs.
///
/// Not checked: the hold times, CS# rising relative to CLK, and the 1 ns that
/// the data need before CLK at double transfer rate and up to 100 MHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tCH and tCL, CLK high or low.
    pub clock_pulse: Time,
    /// tSLCH, CS# low before CLK rises.
    pub cs_before_clk: Time,
    /// tDVCH at single transfer rate, SIO before CLK rises.
    pub data_before_clk: Time,
    /// tDVCH and tDVCL at double transfer rate, SIO before an edge of CLK.
    pub data_before_edge: Time,
    /// tSHSL after a read, CS# high.
    pub deselect: Time,
    /// tSHSL after a write, an erase or a program, and tW2V.
    pub write_deselect: Time,
    /// tVSL, from power-up to the first instruction.
    pub power_up: Time,
    /// tRLRH, RESET# low.
    pub reset_pulse: Time,
    /// tRHSL, from RESET# high to the next instruction.
    pub reset: Time,
    /// tREADY1, from RESET# low to the next instruction, for a chip in standby.
    pub standby_reset: Time,
    /// tREADY2, the same with an instruction going on, and after Reset Memory.
    pub other_reset: Time,
    /// tDP, from Deep Power-down to its beginning.
    pub down: Time,
    /// tCRDP, CS# low to end deep power-down.
    pub release_pulse: Time,
    /// tRES1, from the end of deep power-down to the next instruction.
    pub release: Time,
}

impl Timing {
    /// The longest delays, for a load of 30 pF, and the requirements.
    pub const MAX: Timing = Timing {
        clock_to_output: Time::from_ns(8),
        output_hold: Time::from_ns(1),
        strobe_to_data: Time::from_ns(1),
        strobe_hold_skew: Time::from_ps(1_200),
        disable: Time::from_ns(8),
        clock_to_error: Time::from_ns(10),
        cycles: Cycles::MAX,
        requirements: Requirements {
            // 45% of 1 / 133 MHz, rounded up.
            clock_pulse: Time::from_ps(3_384),
            cs_before_clk: Time::from_ps(4_500),
            data_before_clk: Time::from_ns(2),
            data_before_edge: Time::from_ps(800),
            deselect: Time::from_ns(10),
            write_deselect: Time::from_ns(40),
            power_up: Time::from_ms(3),
            reset_pulse: Time::from_us(10),
            reset: Time::from_us(10),
            standby_reset: Time::from_us(35),
            other_reset: Time::from_us(40),
            down: Time::from_us(10),
            release_pulse: Time::from_ns(20),
            release: Time::from_us(30),
        },
    };

    /// This timing with the delays and the cycles of `parameters`, for the
    /// component that `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        let cycles = Cycles {
            status: time("tW"),
            defaults: time("tW2N"),
            program: time("tPP"),
            sector: time("tSE"),
            block: time("tBE"),
            chip: time("tCE"),
        };
        Timing {
            clock_to_output: time("tCLQV"),
            strobe_to_data: time("tDQSQ"),
            disable: time("tSHQZ"),
            clock_to_error: time("tECSV"),
            cycles,
            ..self
        }
    }
}

/// What the chip's findings name its inputs and requirements.
const LABELS: octal::Labels = octal::Labels {
    select: "CS#",
    clock: "SCLK",
    data: ["SIO0", "SIO1", "SIO2", "SIO3", "SIO4", "SIO5", "SIO6", "SIO7"],
    strobe: "DQS",
    upper: None,
    select_setup: "CS# before SCLK↑ (tSLCH)",
    data_setup: "SIO before SCLK (tDVCH, tDVCL)",
    deselect: "CS# high (tSHSL)",
    clock_high: "SCLK high (tCH)",
    clock_low: "SCLK low (tCL)",
    clock_period: "the clock for the instruction and its dummy cycles",
};

/// Put an MX25LM51245G on the board. Its memory holds `image` from address 0,
/// and is erased, all ones, after it, as the chip is delivered (section 16-1).
///
/// # Panics
///
/// If the image is larger than the memory.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing, image: &[u8]) -> Flash {
    assert!(image.len() <= SIZE, "an MX25LM51245G holds {SIZE} bytes, not {}", image.len());
    let through: Electricals = (&OUTPUT.of(sim)).into();
    let mut memory = Sparse::new(0xFF);
    for (address, &byte) in image.iter().enumerate().filter(|&(_, &byte)| byte != 0xFF) {
        memory.set(address, byte);
    }
    let stored = sim.state(Stored {
        memory,
        doubled: BTreeSet::new(),
        status: 0,
        configuration: 0,
        defaults: 0xFF,
        writing_until: None,
    });
    let pull_up = sim.driver_add(pins.reset, PULL_UP);
    let reset = In::new(sim, pins.reset).named("RESET#");
    let cs = In::new(sim, pins.cs).named("CS#");
    let nets = octal::Nets {
        select: pins.cs,
        clock: pins.sclk,
        data: pins.sio,
        strobe: pins.dqs,
        upper: None,
        error: pins.ecs,
    };
    let required = timing.requirements;
    let requirements = octal::Requirements {
        select_setup: required.cs_before_clk,
        data_setup: required.data_before_clk,
        deselect: required.deselect,
        clock_pulse: required.clock_pulse,
    };
    let bus = Bus::new(sim, nets, reset, &LABELS, requirements, timing.disable, &through);
    let writes = sim.signal();
    let kept = stored.clone();
    sim.powered_spawn(move |cx| {
        cx.drive(pull_up, Drive::PullUp);
        Chip::new(cx, bus.clone(), [reset, cs], timing, kept.clone(), writes).run()
    });
    let kept = stored.clone();
    sim.powered_spawn(move |cx| {
        let mut kept = kept.clone();
        async move {
            loop {
                writes.wait().await;
                if let Some(until) = kept.get(|stored| stored.writing_until) {
                    cx.delay(until - cx.now()).await;
                    kept.with(|stored| stored.writing_until = None);
                }
            }
        }
    });
    Flash { stored }
}

#[cfg(test)]
mod tests;
