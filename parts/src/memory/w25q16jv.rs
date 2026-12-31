//! The W25Q16JV: a 16 Mbit serial flash memory, read over SPI on one data
//! line or four.
//!
//! Written from Winbond's W25Q16JV datasheet, revision H. Its sections
//! are numbered unreliably, so the model and its tests cite the headings
//! and pages instead.
//!
//! An instruction starts when /CS falls and ends when it rises. The chip
//! takes the instruction code, and what follows it, from DI on the rising
//! edges of CLK, and shifts its answer out on DO on the falling edges, the
//! most significant bit first ("Standard SPI Instructions", page 8). SPI
//! modes 0 and 3 both work that way. DO is at high impedance except while
//! an answer is shifted out. The chip is an [`spi`] target.
//!
//! # What is modelled
//!
//! All instructions of the tables on pages 20 and 21, but Read SFDP Register
//! (5Ah), whose contents are in an application note, and Erase / Program
//! Suspend (75h) of an operation that it suspends. These stop the run with
//! [`ComponentFault::Unmodelled`], which names them. So does a low /HOLD while
//! the chip is selected and the Quad Enable bit is 0.
//!
//! A program or an erase, and a write of the non-volatile status registers,
//! needs Write Enable (06h) first, and is ignored without it, as is one that
//! ends in the middle of a byte. It takes the times of page 62 from the rise of
//! /CS, for which BUSY is set and the chip takes the reads of the status
//! registers alone ("Erase/Write In Progress (BUSY)", page 11). The memory has
//! the new data from the start of it, which only a test can see.
//!
//! A program or an erase of memory that the block protect bits, or with WPS the
//! individual locks, protect is ignored, and Write Enable stays in effect. The
//! status registers are protected by SRP, with /WP low while Quad Enable is 0,
//! and by SRL.
//!
//! Programming clears bits and sets none, as in every NOR flash. The datasheet
//! only has it on "previously erased (FFh) memory locations".
// TODO: measure on hardware: what programming a byte that is not erased gives
// (the model: the bits that are 1 in both).
//!
//! The output driver strength, DRV1 and DRV0, reads as it is written, and
//! changes nothing. Reserved bits of the status registers read as 0, and so do
//! the bits of a Read Block Lock above the lock.
//!
//! Each chip has a 64-bit unique ID of its own, so it is the parameter `UID`
//! of a part built by its name. Unless a test sets it, it follows from the
//! simulation's seed and the part's reference.
//!
//! # What the datasheet leaves open
//!
//! A code that is not in the tables stops the run with
//! [`ComponentFault::Undefined`]. For a read beyond the memory, and after
//! the last byte of an ID that does not repeat, DO is driven to a level nobody
//! knows, which is a finding for whoever samples it.
//!
//! These stop the run too:
//!
//! - an instruction that uses four data lines while Quad Enable is 0,
//! - a program or an erase beyond the memory, a program without data, and a
//!   security register at another address than the three have,
//! - a write of more bytes than the status registers have, or of the volatile
//!   status registers that sets a lock bit of a security register,
//! - a write of the status registers after both Write Enable (06h) and Volatile
//!   SR Write Enable (50h),
//! - Reset Device (99h) while the chip is busy, of which page 56 says "Data
//!   corruption may happen".
//!
//! FFh is the exception. It is not in the tables either, but the RP2040's
//! boot ROM sends it to every flash chip before it reads from it, to end a
//! continuous read on parts that have one, and boards with this chip boot.
//! So the model takes FFh as hardware shows it: the chip ignores what
//! follows until /CS rises.
//!
//! # Continuous read
//!
//! Fast Read Quad I/O takes eight mode bits, M7 to M0, after the address.
//! The datasheet only says that they "should be set to Fxh". The second
//! stage that boots a Raspberry Pi Pico from this chip, `boot2_w25q080.S`
//! of the Pico SDK, sets them to A0h instead, and relies on what follows:
//! "if MSBs == 0xa, the next read does not require the 0xeb instruction
//! prefix". Picos boot, so the model does that. After mode bits of Axh,
//! the next instruction starts at the address of a Fast Read Quad I/O, and
//! so on until one has mode bits of Fxh.
//!
//! The RP2350's boot ROM reads its flash with Fast Read Dual I/O and Fast Read
//! Quad I/O and mode bits of 00h, which its `varm_generic_flash.c` calls "no
//! continuous read". It goes on to send instructions, so the model takes 0xh as
//! Fxh.
//!
//! Other mode bits stop the run with [`ComponentFault::Undefined`], as do mode
//! bits other than Fxh and 0xh in the instructions on two data lines and in
//! Manufacturer/Device ID Quad I/O (94h). So does a
//! /CS that rises before the mode bits of a read without its code, as nothing
//! says which mode the chip is in after that.
//!
//! # Timing
//!
//! DO follows the falling edge of CLK by tCLQV and is released tSHQZ after
//! /CS rises ("AC Electrical Characteristics", page 61). Of what that
//! table asks of the inputs, [`Requirements`] has what is checked. What
//! misses it is a [`PulseDuration`](microsim_core::FindingKind::PulseDuration)
//! or [`SetupTime`](microsim_core::FindingKind::SetupTime) finding, and
//! the model carries on as if it had been met.
//!
//! The chip ignores everything for tRST after Reset Device, and for tRES1 or
//! tRES2 after Release Power-down.
//!
//! # Power
//!
//! The chip keeps its memory, its security registers and the non-volatile bits
//! of its status registers without power, and loses the rest. When the power
//! returns, /CS has to fall before the chip takes an instruction ("Chip Select
//! (/CS)", page 7). The datasheet does not say what a program, an erase or a
//! write of the status registers does that a loss of power cuts short, so the
//! run stops when the power returns after one.
//!
//! [`ComponentFault::Undefined`]: microsim_core::ComponentFault::Undefined
//! [`ComponentFault::Unmodelled`]: microsim_core::ComponentFault::Unmodelled

use chip::Chip;
use microsim_core::param::{Identifier, Parameters, Params};
use microsim_core::pin::In;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Sim, State, Time};
use microsim_proto::spi::{self, Clock, ClockLabels, Labels, QuadLabels, Target};

use crate::output::{Loaded, Output, Voltages};

mod chip;
mod described;
mod protection;

pub use described::*;

/// The outputs, from section 10.4, which gives VOL and VOH at 100 µA only. The
/// datasheet gives no maximum current.
const OUTPUT: Output =
    Output::new(&[Voltages::new(2_700, Loaded::limit(200, 100), Loaded::limit(2_500, 100))]);

/// The size of the memory: 16 Mbit.
pub const SIZE: usize = 2 * 1024 * 1024;

/// The nets the chip's pins are on. Pin names as in the datasheet's
/// section 3.3. /CS, /WP and /HOLD are active low.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub cs: NetId,
    pub clk: NetId,
    /// DI, or IO0.
    pub di: NetId,
    /// DO, or IO1.
    pub r#do: NetId,
    /// /WP, or IO2.
    pub wp: NetId,
    /// /HOLD, or IO3.
    pub hold: NetId,
}

/// Which of the parts it is, by the ordering option at the end of the part
/// number ("Device ID and Instruction Set Tables", page 19, and "Quad
/// Enable (QE)", page 14).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Part {
    /// W25Q16JV-IQ or -JQ: Quad Enable is fixed at 1, so /HOLD does
    /// nothing.
    Iq,
    /// W25Q16JV-IM or -JM: Quad Enable is 0 from the factory, and firmware may
    /// set it.
    Im,
}

impl Part {
    /// The memory type and capacity of the JEDEC ID, ID15 to ID0.
    fn device_id(self) -> [u8; 2] {
        match self {
            Part::Iq => [0x40, 0x15],
            Part::Im => [0x70, 0x15],
        }
    }

    /// The status registers from the factory, pages 11 to 15: the driver
    /// strength is 25%, and of the others only QE differs from 0.
    fn status(self) -> [u8; 3] {
        let quad_enable = match self {
            Part::Iq => QUAD_ENABLE,
            Part::Im => 0,
        };
        [0, quad_enable, DRIVER_STRENGTH]
    }
}

/// QE, S9, in Status Register-2.
const QUAD_ENABLE: u8 = 1 << 1;
/// DRV1 and DRV0, S22 and S21, in Status Register-3.
const DRIVER_STRENGTH: u8 = 0b11 << 5;

/// What the chip keeps without power.
#[derive(Clone, Debug)]
struct Stored {
    memory: Vec<u8>,
    /// The three security registers.
    security: [[u8; PAGE]; 3],
    /// The non-volatile bits of the status registers.
    status: [u8; 3],
    /// Until when a write goes on, which a loss of power cuts short.
    writing_until: Option<Time>,
}

/// The size of a page, which a program stays within, and of a security
/// register.
const PAGE: usize = 256;

/// A W25Q16JV on the board, as seen by a test.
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

/// Output delays and what the chip asks of its inputs, from the
/// datasheet's "AC Electrical Characteristics", page 61.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tCLQV, clock low to output valid.
    pub clock_to_output: Time,
    /// tSHQZ, output disable time after /CS rises.
    pub disable: Time,
    /// How long the chip is busy after its instructions.
    pub cycles: Cycles,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// How long the chip is busy, from /CS rising, or takes nothing: page 62.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cycles {
    /// tW, a write of the non-volatile status registers.
    pub status: Time,
    /// tPP, a program of a page or of a security register.
    pub program: Time,
    /// tSE, an erase of a sector or of a security register.
    pub sector: Time,
    /// tBE1, an erase of a block of 32 Kbyte.
    pub half_block: Time,
    /// tBE2, an erase of a block of 64 Kbyte.
    pub block: Time,
    /// tCE, an erase of the whole memory.
    pub chip: Time,
    /// tRES1, a release from power-down without a read of the ID.
    pub release: Time,
    /// tRES2, a release from power-down with one.
    pub release_with_id: Time,
    /// tRST, a reset.
    pub reset: Time,
}

impl Cycles {
    /// The longest times.
    pub const MAX: Cycles = Cycles {
        status: Time::from_ms(15),
        program: Time::from_ms(3),
        sector: Time::from_ms(400),
        half_block: Time::from_ms(1_600),
        block: Time::from_ms(2_000),
        chip: Time::from_ms(25_000),
        release: Time::from_us(3),
        release_with_id: Time::from_ns(1_800),
        reset: Time::from_us(30),
    };
}

/// What is checked on the inputs.
///
/// Not checked: the set-up and hold times of /CS relative to CLK, the hold
/// time of DI, the times from power-up to the first instruction and the first
/// write, and the set-up and hold times of /WP.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tCLH and tCLL, clock high or low: 45% of the period of the highest
    /// clock frequency.
    pub clock_pulse: Time,
    /// tCRLH and tCRLL, the same for the clocks of a Read Data (03h)
    /// instruction after its code, whose highest frequency is lower.
    pub read_clock_pulse: Time,
    /// tDVCH, DI before CLK↑, and the same for all four of IO0 to IO3
    /// where they are inputs.
    pub di_before_clk: Time,
    /// tSHSL1, /CS high between instructions.
    pub deselect: Time,
    /// tSHSL2, /CS high after a program, an erase or a write of the status
    /// registers.
    pub write_deselect: Time,
}

impl Timing {
    /// The maximum delays and minimum requirements at VCC = 2.7 V to 3.0 V,
    /// where the highest clock frequency is 104 MHz, and 50 MHz for Read Data.
    pub const MAX_2V7: Timing = Timing {
        requirements: Requirements {
            // 45% of 1 / 104 MHz, rounded up.
            clock_pulse: Time::from_ps(4327),
            ..Timing::MAX_3V0.requirements
        },
        ..Timing::MAX_3V0
    };

    /// The maximum delays and minimum requirements at VCC = 3.0 V to
    /// 3.6 V, where the highest clock frequency is 133 MHz, and 50 MHz for
    /// Read Data.
    pub const MAX_3V0: Timing = Timing {
        clock_to_output: Time::from_ns(6),
        disable: Time::from_ns(7),
        cycles: Cycles::MAX,
        requirements: Requirements {
            // 45% of 1 / 133 MHz, rounded up.
            clock_pulse: Time::from_ps(3384),
            read_clock_pulse: Time::from_ns(9),
            di_before_clk: Time::from_ns(1),
            deselect: Time::from_ns(10),
            write_deselect: Time::from_ns(50),
        },
    };

    /// This timing with the delays and the cycles of `parameters`, for the
    /// component that `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        let cycles = Cycles {
            status: time("tW"),
            program: time("tPP"),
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
    cs: "/CS",
    clk: "CLK",
    di: "DI",
    clock: ClockLabels { high: "CLK high", low: "CLK low" },
    data_setup: "DI before CLK↑",
    deselect: "/CS high",
};

/// What the findings name the time that /CS is high after a write.
const WRITE_DESELECT: &str = "/CS high after a write";

/// What the chip's findings name IO0 to IO3 where they are inputs.
const QUAD_LABELS: QuadLabels =
    QuadLabels { io: ["IO0", "IO1", "IO2", "IO3"], data_setup: "IO before CLK↑" };

/// What the findings name the clock of Read Data (03h) after its code.
static READ_CLOCK: ClockLabels =
    ClockLabels { high: "CLK high, Read Data", low: "CLK low, Read Data" };

/// Put a W25Q16JV on the board. Its memory holds `image` from address 0,
/// and is erased, all ones, after it.
///
/// Its unique ID follows from the simulation's seed and the component's
/// reference, as that of a part built by its name without the parameter
/// `UID` does. See [`add_with_unique_id`].
///
/// # Panics
///
/// If the image is larger than the memory.
pub fn add(sim: &mut Builder, pins: Pins, part: Part, timing: Timing, image: &[u8]) -> Flash {
    let id = Params::default().identifier("UID", 8, sim, sim.component());
    add_with_unique_id(sim, pins, part, timing, image, id)
}

/// Put a W25Q16JV on the board as [`add`] does, with the 64-bit unique ID
/// `id`, which Read Unique ID Number (4Bh) shifts out.
///
/// # Panics
///
/// If the image is larger than the memory, or `id` has other than 8 bytes.
pub fn add_with_unique_id(
    sim: &mut Builder,
    pins: Pins,
    part: Part,
    timing: Timing,
    image: &[u8],
    id: Identifier,
) -> Flash {
    assert_eq!(id.bytes(), 8, "a W25Q16JV's unique ID has 64 bits");
    let id = id.value() as u64;
    let through = OUTPUT.of(sim);
    assert!(image.len() <= SIZE, "a W25Q16JV holds {SIZE} bytes, not {}", image.len());
    let mut memory = image.to_vec();
    memory.resize(SIZE, 0xFF);
    let stored = sim.state(Stored {
        memory,
        security: [[0xFF; PAGE]; 3],
        status: part.status(),
        writing_until: None,
    });
    let hold = In::new(sim, pins.hold).named("/HOLD");
    let wp = In::new(sim, pins.wp).named("/WP");
    let required = timing.requirements;
    let clock = |pulse| Clock { high: pulse, low: pulse };
    let bus = spi::Pins { cs: pins.cs, clk: pins.clk, di: pins.di, r#do: pins.r#do };
    let spi_timing = spi::Timing {
        output_valid: timing.clock_to_output,
        disable: timing.disable,
        requirements: spi::Requirements {
            clock: clock(required.clock_pulse),
            data_setup: required.di_before_clk,
            deselect: required.deselect,
        },
    };
    let target = Target::new(sim, bus, spi_timing, &LABELS, &through).with_four_lines(
        sim,
        pins.wp,
        pins.hold,
        &QUAD_LABELS,
    );
    let read_clock = clock(required.read_clock_pulse);
    let (kept, writes) = (stored.clone(), sim.signal());
    sim.powered_spawn(move |cx| {
        let chip = Chip::new(cx, target.clone(), [wp, hold], part, id, kept.clone(), writes);
        let chip = chip.with_timing(timing.cycles, read_clock, required.write_deselect);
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

#[cfg(test)]
mod tests;
