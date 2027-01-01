//! The P25Q16H: a 16 Mbit serial flash memory, read over SPI on one, two or
//! four data lines.
//!
//! Written from Puya's P25Q16H datasheet, version 2.1, whose sections the model
//! and its tests cite.
//!
//! An instruction starts when CS# falls and ends when it rises. The chip takes
//! the instruction code, and what follows it, from SI on the rising edges of
//! SCLK, and shifts its answer out on SO on the falling edges, the most
//! significant bit first (section 8). SPI modes 0 and 3 both work that way. SO
//! is at high impedance except while an answer is shifted out. The chip is an
//! [`spi`] target.
//!
//! # What is modelled
//!
//! All instructions of figure 10-1, but the Program/Erase Suspend (75h and B0h)
//! of an operation that it suspends, and the Active Status Interrupt (25h).
//! These stop the run with [`ComponentFault::Unmodelled`], which names them. So
//! does a low HOLD# as the chip is selected while the Quad Enable bit is 0, and
//! a write that sets both SRP1 and SRP0, which only parts of special order
//! have.
//!
//! A program or an erase, and a write of the status or the configure register,
//! needs Write Enable (06h) first, and is ignored without it, as is one that
//! ends in the middle of a byte. It takes the times of tables 5-3 and 5-4 from
//! the rise of CS#, for which WIP is set and the chip takes the reads of the
//! registers alone. The memory has the new data from the start of it, which
//! only a test can see.
//!
//! A program or an erase of memory that the block protect bits protect is
//! ignored, and Write Enable stays in effect. The exception is Block Erase
//! (52h), of which section 10.21 says that it resets Write Enable.
//!
//! Programming clears bits and sets none. Section 10.24 has it "for programming
//! the memory to be “0”".
//!
//! Reserved bits of the configure register read as 0.
//!
//! Each chip has a 128-bit unique ID of its own, so it is the parameter `UID`
//! of a part built by its name. Unless a test sets it, it follows from the
//! simulation's seed and the part's reference.
//!
//! # What the datasheet leaves open
//!
//! A code that is not an instruction is ignored, as section 8 has it. For what
//! follows the last byte of an ID that does not repeat, and for the SFDP
//! between and after its tables, SO is driven to a level nobody knows, which is
//! a finding for whoever samples it.
//!
//! A read that gets to the end of the memory goes on at address 0, which the
//! datasheet does say. So does one from an address beyond the memory, on the
//! P25Q16H of a Seeed Studio XIAO nRF52840 Sense: it leaves out A23 to A21.
//!
//! These stop the run with [`ComponentFault::Undefined`]:
//!
//! - an instruction that uses four data lines while Quad Enable is 0,
//! - a program or an erase beyond the memory, a program without data, and a
//!   security register at another address than the three have,
//! - a write of the volatile status register that sets a lock bit of a security
//!   register, or that comes after both Write Enable (06h) and Write Enable for
//!   Volatile Status Register (50h),
//! - a write of the configure register while SRP1 and SRP0 lock the status
//!   register,
//! - the IDs of 90h, 92h and 94h at another address than 0 and 1, or with mode
//!   bits that would begin a continuous read,
//! - a reset (99h) while the chip is busy, of which section 10.40 says that
//!   data "could be damaged or lost".
//!
//! # Continuous read
//!
//! After a 2READ (BBh) or a 4READ (EBh) with M5 and M4 of its mode bits at 1
//! and 0, the next instruction starts at the address of the same read, and so
//! on until one has other mode bits. FFh ends that too. On four lines it does
//! as any mode bits with M4 at 1 do, which it has at IO0. On two lines CS#
//! rises before the mode bits. Any other instruction that ends there stops the
//! run, as nothing says which mode the chip is in after it.
//!
//! # Timing
//!
//! SO follows the falling edge of SCLK by tCLQV and is released tSHQZ after CS#
//! rises (table 5-3). Of what that table asks of the inputs, [`Requirements`]
//! has what is checked. What misses it is a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) or
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) finding, and the model
//! carries on as if it had been met.
//!
//! So is a CS# that falls before the chip is in deep power-down, back from it
//! or done with a reset: tDP, tRES1, tRES2 and tReady.
//!
//! # Power
//!
//! The chip keeps its memory, its security registers, the non-volatile bits of
//! its status register and its configure register without power, and loses the
//! rest. The datasheet does not say what a write does that a loss of power cuts
//! short, so the run stops when the power returns after one.
//!
//! [`ComponentFault::Undefined`]: microsim_core::ComponentFault::Undefined
//! [`ComponentFault::Unmodelled`]: microsim_core::ComponentFault::Unmodelled
// TODO: measure on hardware whether a protected 52h alone clears WEL. It does
// on the chip of the XIAO, where the others were not tried.

use chip::{Chip, Volatile};
use microsim_core::param::{Identifier, Parameters, Params};
use microsim_core::pin::In;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Sim, State, Time};
use microsim_proto::spi::{self, Clock, ClockLabels, Labels, QuadLabels, Target};

use super::serial_nor::Bus;
use crate::output::{Loaded, Output, Voltages};

mod chip;
mod described;
mod sfdp;

pub use described::*;

/// The outputs, from table 5-2, which gives VOL and VOH at 100 µA only, and the
/// 5 mA of section 5.1.
const OUTPUT: Output =
    Output::new(&[Voltages::new(2_300, Loaded::limit(200, 100), Loaded::limit(2_100, 100))])
        .at_most(5);

/// The size of the memory: 16 Mbit.
pub const SIZE: usize = 2 * 1024 * 1024;

/// The size of a page, which a program stays within, and with DP set.
const PAGE: usize = 256;
const LONG_PAGE: usize = 512;

/// The nets the chip's pins are on. Pin names as in the datasheet's section 3.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// CS#, active low.
    pub cs: NetId,
    pub sclk: NetId,
    /// SI, or IO0.
    pub si: NetId,
    /// SO, or IO1.
    pub so: NetId,
    /// WP#, active low, or IO2.
    pub wp: NetId,
    /// HOLD#, active low, or IO3.
    pub hold: NetId,
}

/// What the chip keeps without power.
#[derive(Clone, Debug)]
struct Stored {
    memory: Vec<u8>,
    /// The three security registers.
    security: [[u8; LONG_PAGE]; 3],
    /// The non-volatile bits of the status register, S7 to S0 and S15 to S8.
    status: [u8; 2],
    configure: u8,
    /// Until when a write goes on, which a loss of power cuts short.
    writing_until: Option<Time>,
}

/// A P25Q16H on the board, as seen by a test.
#[derive(Clone, Debug)]
pub struct Flash {
    stored: State<Stored>,
}

impl Flash {
    /// What the memory holds, with the data of a program or an erase that still
    /// goes on.
    pub fn memory(&self, sim: &mut Sim) -> Vec<u8> {
        sim.with_state(&self.stored, |stored| stored.memory.clone())
    }
}

/// Output delays and what the chip asks of its inputs, from table 5-3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tCLQV, clock low to output valid, with 30 pF.
    pub clock_to_output: Time,
    /// tSHQZ, output disable time after CS# rises.
    pub disable: Time,
    /// How long the chip is busy after its instructions.
    pub cycles: Cycles,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// How long the chip is busy, from CS# rising, or has to be left alone: tables
/// 5-3 and 5-4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cycles {
    /// tW, a write of the non-volatile status register or of the configure
    /// register.
    pub status: Time,
    /// tPP, a program of a page or of a security register.
    pub program: Time,
    /// tPE, an erase of a page.
    pub page_erase: Time,
    /// tSE, an erase of a sector or of a security register.
    pub sector: Time,
    /// tBE1, an erase of a block of 32 Kbyte.
    pub half_block: Time,
    /// tBE2, an erase of a block of 64 Kbyte.
    pub block: Time,
    /// tCE, an erase of the whole memory.
    pub chip: Time,
    /// tDP, until the chip is in deep power-down.
    pub power_down: Time,
    /// tRES1, a release from it without a read of the electronic ID.
    pub release: Time,
    /// tRES2, a release from it with one.
    pub release_with_id: Time,
    /// tReady, a reset.
    pub reset: Time,
}

impl Cycles {
    /// The longest times.
    pub const MAX: Cycles = Cycles {
        status: Time::from_ms(12),
        program: Time::from_ms(3),
        page_erase: Time::from_ms(20),
        sector: Time::from_ms(20),
        half_block: Time::from_ms(20),
        block: Time::from_ms(20),
        chip: Time::from_ms(20),
        power_down: Time::from_us(3),
        release: Time::from_us(8),
        release_with_id: Time::from_us(8),
        reset: Time::from_us(30),
    };
}

/// What is checked on the inputs.
///
/// Not checked: the set-up and hold times of CS# and HOLD# relative to SCLK,
/// the hold time of SI, tVSL, the time from power-up to the first instruction,
/// and the set-up and hold times of WP#.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tCH and tCL, clock high or low.
    pub clock_pulse: Time,
    /// The same for the clocks of a READ (03h) after its code, whose highest
    /// frequency is lower.
    pub read_clock_pulse: Time,
    /// tDVCH, SI before SCLK↑, and the same for all four of IO0 to IO3 where
    /// they are inputs.
    pub si_before_sclk: Time,
    /// tSHSL, CS# high between instructions.
    pub deselect: Time,
    /// tSHSL after a program, an erase or a write of a register.
    pub write_deselect: Time,
}

impl Timing {
    /// The maximum delays and minimum requirements, which are the same at every
    /// supply.
    pub const MAX: Timing = Timing {
        clock_to_output: Time::from_ns(7),
        disable: Time::from_ns(6),
        cycles: Cycles::MAX,
        requirements: Requirements {
            clock_pulse: Time::from_ps(4_500),
            // 45% of 1 / 55 MHz, rounded up.
            read_clock_pulse: Time::from_ps(8_182),
            si_before_sclk: Time::from_ns(2),
            deselect: Time::from_ns(20),
            write_deselect: Time::from_ns(30),
        },
    };

    /// This timing with the delays and the cycles of `parameters`, for the
    /// component that `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        let cycles = Cycles {
            status: time("tW"),
            program: time("tPP"),
            page_erase: time("tPE"),
            sector: time("tSE"),
            half_block: time("tBE1"),
            block: time("tBE2"),
            chip: time("tCE"),
            ..self.cycles
        };
        Timing { clock_to_output: time("tCLQV"), disable: time("tSHQZ"), cycles, ..self }
    }
}

/// What the chip's findings name its inputs and requirements.
const LABELS: Labels = Labels {
    cs: "CS#",
    clk: "SCLK",
    di: "SI",
    clock: ClockLabels { high: "SCLK high", low: "SCLK low" },
    data_setup: "SI before SCLK↑",
    deselect: "CS# high",
};

// What the findings name the time that CS# is high after some instructions.
const WRITE_DESELECT: &str = "CS# high after a write";
const POWER_DOWN_DESELECT: &str = "CS# high after Deep Power-down";
const RELEASE_DESELECT: &str = "CS# high after the release from deep power-down";
const RESET_DESELECT: &str = "CS# high after a reset";

/// What the chip's findings name IO0 to IO3 where they are inputs.
const QUAD_LABELS: QuadLabels =
    QuadLabels { io: ["IO0", "IO1", "IO2", "IO3"], data_setup: "IO before SCLK↑" };

/// What the findings name the clock of READ (03h) after its code.
static READ_CLOCK: ClockLabels = ClockLabels { high: "SCLK high, READ", low: "SCLK low, READ" };

/// Put a P25Q16H on the board. Its memory holds `image` from address 0, and is
/// erased, all ones, after it.
///
/// Its unique ID follows from the simulation's seed and the component's
/// reference, as that of a part built by its name without the parameter `UID`
/// does. See [`add_with_unique_id`].
///
/// # Panics
///
/// If the image is larger than the memory.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing, image: &[u8]) -> Flash {
    let id = Params::default().identifier("UID", 16, sim, sim.component());
    add_with_unique_id(sim, pins, timing, image, id)
}

/// Put a P25Q16H on the board as [`add`] does, with the 128-bit unique ID `id`,
/// which Read Unique ID (4Bh) shifts out.
///
/// # Panics
///
/// If the image is larger than the memory, or `id` has other than 16 bytes.
pub fn add_with_unique_id(
    sim: &mut Builder,
    pins: Pins,
    timing: Timing,
    image: &[u8],
    id: Identifier,
) -> Flash {
    assert_eq!(id.bytes(), 16, "a P25Q16H's unique ID has 128 bits");
    assert!(image.len() <= SIZE, "a P25Q16H holds {SIZE} bytes, not {}", image.len());
    let mut memory = image.to_vec();
    memory.resize(SIZE, 0xFF);
    let stored = sim.state(Stored {
        memory,
        security: [[0xFF; LONG_PAGE]; 3],
        // "Initial Delivery State", section 5.5.
        status: [0; 2],
        configure: 0,
        writing_until: None,
    });
    let hold = In::new(sim, pins.hold).named("HOLD#");
    let wp = In::new(sim, pins.wp).named("WP#");
    let target = target(sim, pins, timing);
    let required = timing.requirements;
    let pulse = required.read_clock_pulse;
    let (kept, writes) = (stored.clone(), sim.signal());
    sim.powered_spawn(move |cx| {
        let chip = Chip {
            cx,
            bus: Bus { spi: target.clone() },
            wp,
            hold,
            id: id.value(),
            cycles: timing.cycles,
            read_clock: Clock { high: pulse, low: pulse },
            write_deselect: required.write_deselect,
            stored: kept.clone(),
            writes,
            volatile: Volatile::default(),
        };
        chip.run()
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

/// The chip's side of the bus.
fn target(sim: &mut Builder, pins: Pins, timing: Timing) -> Target {
    let (through, required) = (OUTPUT.of(sim), timing.requirements);
    let bus = spi::Pins { cs: pins.cs, clk: pins.sclk, di: pins.si, r#do: pins.so };
    let spi_timing = spi::Timing {
        output_valid: timing.clock_to_output,
        disable: timing.disable,
        requirements: spi::Requirements {
            clock: Clock { high: required.clock_pulse, low: required.clock_pulse },
            data_setup: required.si_before_sclk,
            deselect: required.deselect,
        },
    };
    Target::new(sim, bus, spi_timing, &LABELS, &through).with_four_lines(
        sim,
        pins.wp,
        pins.hold,
        &QUAD_LABELS,
    )
}

#[cfg(test)]
mod tests;
