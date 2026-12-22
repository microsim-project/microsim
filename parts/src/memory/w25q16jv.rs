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
//! Of the instruction set tables on pages 20 and 21, these:
//!
//! - Read Data (03h),
//! - Read Status Register-1 (05h) and Register-2 (35h),
//! - Read JEDEC ID (9Fh),
//! - Read Unique ID Number (4Bh),
//! - Fast Read Quad I/O (EBh), without Set Burst with Wrap.
//!
//! Any other instruction of the tables stops the run with
//! [`ComponentFault::Unmodelled`], which names it. So does a low /HOLD while
//! the chip is selected and the Quad Enable bit is 0. Nothing can change the
//! memory or the status registers yet, so the chip is never busy.
//!
//! Each chip has a 64-bit unique ID of its own, so it is the parameter `UID`
//! of a part built by its name. Unless a test sets it, it follows from the
//! simulation's seed and the part's reference.
//!
//! # What the datasheet leaves open
//!
//! A code that is not in the tables stops the run with
//! [`ComponentFault::Undefined`]. For an address beyond the memory, and after
//! the last byte of the JEDEC ID, DO is driven to a level nobody knows, which
//! is a finding for whoever samples it.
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
//! Other mode bits stop the run with [`ComponentFault::Undefined`]. So does a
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
//! # Power
//!
//! The chip keeps its memory without power, and leaves continuous read. When
//! the power returns, /CS has to fall before the chip takes an instruction
//! ("Chip Select (/CS)", page 7).

use std::sync::Arc;

use microsim_core::ComponentFault;
use microsim_core::param::{Identifier, Parameters, Params, Row, Table};
use microsim_core::pin::In;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, TaskCx, Time};
use microsim_core::units::Voltage;
use microsim_proto::spi::{self, Clock, ClockLabels, Deselected, Labels, QuadLabels, Target};

use crate::description::{Column, Contents, Description, Supply};
use crate::output::{Loaded, Output, Voltages};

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
    /// W25Q16JV-IM or -JM: Quad Enable is 0 from the factory.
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

    /// Status Register-2 from the factory: only QE, S9, differs.
    fn status_2(self) -> u8 {
        match self {
            Part::Iq => QUAD_ENABLE,
            Part::Im => 0,
        }
    }
}

/// QE, S9, in Status Register-2.
const QUAD_ENABLE: u8 = 0b10;

/// The manufacturer ID of Winbond, MF7 to MF0.
const MANUFACTURER: u8 = 0xEF;

/// Output delays and what the chip asks of its inputs, from the
/// datasheet's "AC Electrical Characteristics", page 61.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tCLQV, clock low to output valid.
    pub clock_to_output: Time,
    /// tSHQZ, output disable time after /CS rises.
    pub disable: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// What is checked on the inputs.
///
/// Not checked: the set-up and hold times of /CS relative to CLK, the hold
/// time of DI, and the time from power-up to the first instruction.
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
        requirements: Requirements {
            // 45% of 1 / 133 MHz, rounded up.
            clock_pulse: Time::from_ps(3384),
            read_clock_pulse: Time::from_ns(9),
            di_before_clk: Time::from_ns(1),
            deselect: Time::from_ns(10),
        },
    };

    /// This timing with the tCLQV and tSHQZ of `parameters`, for the component
    /// that `sim` builds.
    fn with(self, parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing { clock_to_output: time("tCLQV"), disable: time("tSHQZ"), ..self }
    }
}

/// The instructions of the tables on pages 20 and 21 that have no model,
/// by code.
const UNMODELLED: &[(u8, &str)] = &[
    (0x06, "the W25Q16JV's Write Enable (06h)"),
    (0x50, "the W25Q16JV's Volatile SR Write Enable (50h)"),
    (0x04, "the W25Q16JV's Write Disable (04h)"),
    (0xAB, "the W25Q16JV's Release Power-down / ID (ABh)"),
    (0x90, "the W25Q16JV's Manufacturer/Device ID (90h)"),
    (0x0B, "the W25Q16JV's Fast Read (0Bh)"),
    (0x02, "the W25Q16JV's Page Program (02h)"),
    (0x20, "the W25Q16JV's Sector Erase (20h)"),
    (0x52, "the W25Q16JV's Block Erase (52h)"),
    (0xD8, "the W25Q16JV's Block Erase (D8h)"),
    (0xC7, "the W25Q16JV's Chip Erase (C7h)"),
    (0x60, "the W25Q16JV's Chip Erase (60h)"),
    (0x01, "the W25Q16JV's Write Status Register-1 (01h)"),
    (0x31, "the W25Q16JV's Write Status Register-2 (31h)"),
    (0x15, "the W25Q16JV's Read Status Register-3 (15h)"),
    (0x11, "the W25Q16JV's Write Status Register-3 (11h)"),
    (0x5A, "the W25Q16JV's Read SFDP Register (5Ah)"),
    (0x44, "the W25Q16JV's Erase Security Register (44h)"),
    (0x42, "the W25Q16JV's Program Security Register (42h)"),
    (0x48, "the W25Q16JV's Read Security Register (48h)"),
    (0x7E, "the W25Q16JV's Global Block Lock (7Eh)"),
    (0x98, "the W25Q16JV's Global Block Unlock (98h)"),
    (0x3D, "the W25Q16JV's Read Block Lock (3Dh)"),
    (0x36, "the W25Q16JV's Individual Block Lock (36h)"),
    (0x39, "the W25Q16JV's Individual Block Unlock (39h)"),
    (0x75, "the W25Q16JV's Erase / Program Suspend (75h)"),
    (0x7A, "the W25Q16JV's Erase / Program Resume (7Ah)"),
    (0xB9, "the W25Q16JV's Power-down (B9h)"),
    (0x66, "the W25Q16JV's Enable Reset (66h)"),
    (0x99, "the W25Q16JV's Reset Device (99h)"),
    (0x3B, "the W25Q16JV's Fast Read Dual Output (3Bh)"),
    (0xBB, "the W25Q16JV's Fast Read Dual I/O (BBh)"),
    (0x92, "the W25Q16JV's Mftr./Device ID Dual I/O (92h)"),
    (0x32, "the W25Q16JV's Quad Input Page Program (32h)"),
    (0x6B, "the W25Q16JV's Fast Read Quad Output (6Bh)"),
    (0x94, "the W25Q16JV's Mftr./Device ID Quad I/O (94h)"),
    (0x77, "the W25Q16JV's Set Burst with Wrap (77h)"),
];

/// What the chip's findings name its inputs and requirements.
const LABELS: Labels = Labels {
    cs: "/CS",
    clk: "CLK",
    di: "DI",
    clock: ClockLabels { high: "CLK high", low: "CLK low" },
    data_setup: "DI before CLK↑",
    deselect: "/CS high",
};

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
pub fn add(sim: &mut Builder, pins: Pins, part: Part, timing: Timing, image: &[u8]) {
    let id = Params::default().identifier("UID", 8, sim, sim.component());
    add_with_unique_id(sim, pins, part, timing, image, id);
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
) {
    assert_eq!(id.bytes(), 8, "a W25Q16JV's unique ID has 64 bits");
    let id = id.value() as u64;
    let through = OUTPUT.of(sim);
    assert!(image.len() <= SIZE, "a W25Q16JV holds {SIZE} bytes, not {}", image.len());
    let mut memory = image.to_vec();
    memory.resize(SIZE, 0xFF);
    let memory: Arc<[u8]> = memory.into();
    let hold = In::new(sim, pins.hold).named("/HOLD");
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
    sim.spawn_powered(move |cx| {
        let (mut target, memory) = (target.clone(), memory.clone());
        async move {
            // The last Fast Read Quad I/O left the chip in continuous read:
            // the next instruction has no code.
            let mut continuous = false;
            loop {
                target.select().await;
                if part == Part::Im && hold.sample() == Some(false) {
                    cx.fault(ComponentFault::Unmodelled { what: "the W25Q16JV's /HOLD" });
                }
                let chip = Chip { part, read_clock, memory: &memory, id };
                let _: Result<(), Deselected> =
                    instruction(&cx, &mut target, chip, &mut continuous).await;
            }
        }
    });
}

/// Take the address and the mode bits of a "Fast Read Quad I/O (EBh)",
/// page 31, from all four pins. Returns the address, and sets whether the
/// chip is in continuous read from here on.
async fn quad_address(
    cx: &TaskCx,
    spi: &mut Target,
    continuous: &mut bool,
) -> Result<usize, Deselected> {
    let mut address = 0;
    for _ in 0..3 {
        address = address << 8 | usize::from(spi.receive_quad().await?);
    }
    let mode = spi.receive_quad().await?;
    // See the module's documentation.
    *continuous = match mode >> 4 {
        0xF => false,
        0xA => true,
        _ => {
            cx.fault(ComponentFault::Undefined {
                what: "what a W25Q16JV does with mode bits that are neither Fxh nor Axh",
            });
            false
        }
    };
    Ok(address)
}

/// The rest of a Fast Read Quad I/O: four dummy clocks, and then the data
/// on all four pins.
async fn quad_data(spi: &mut Target, memory: &[u8], mut address: usize) -> Result<(), Deselected> {
    spi.skip(4).await?;
    while let Some(&byte) = memory.get(address) {
        spi.send_quad(byte).await?;
        address += 1;
    }
    // As for Read Data: nothing says that addresses wrap.
    spi.send_quad_unknown().await
}

/// What a chip answers instructions with.
#[derive(Clone, Copy)]
struct Chip<'a> {
    part: Part,
    /// The clock that Read Data (03h) needs.
    read_clock: Clock,
    memory: &'a [u8],
    /// The unique ID.
    id: u64,
}

/// Carry out one instruction, until /CS rises.
async fn instruction(
    cx: &TaskCx,
    spi: &mut Target,
    chip: Chip<'_>,
    continuous: &mut bool,
) -> Result<(), Deselected> {
    let Chip { part, read_clock, memory, id } = chip;
    if *continuous {
        let address = match quad_address(cx, spi, continuous).await {
            Ok(address) => address,
            Err(deselected) => {
                cx.fault(ComponentFault::Undefined {
                    what: "which mode a W25Q16JV in continuous read is in after /CS rises before \
                           the mode bits",
                });
                return Err(deselected);
            }
        };
        quad_data(spi, memory, address).await?;
        return Err(spi.ignore().await);
    }
    let code = spi.receive().await?;
    match code {
        0xEB if part.status_2() & QUAD_ENABLE != 0 => {
            let address = quad_address(cx, spi, continuous).await?;
            quad_data(spi, memory, address).await?;
        }
        // Page 31: "The Quad Enable bit (QE) of Status Register-2 must be
        // set to enable the Fast Read Quad I/O Instruction."
        0xEB => cx.fault(ComponentFault::Undefined {
            what: "what a W25Q16JV does with Fast Read Quad I/O (EBh) while Quad Enable is 0",
        }),
        // "Read Data (03h)", page 26.
        0x03 => {
            spi.retime(read_clock, &READ_CLOCK);
            let mut address = 0;
            for _ in 0..3 {
                address = address << 8 | usize::from(spi.receive().await?);
            }
            while let Some(&byte) = memory.get(address) {
                spi.send(byte).await?;
                address += 1;
            }
            // The datasheet has no address above the memory's last, and
            // does not say that addresses wrap.
            spi.transmit(0, 0xFF).await?;
        }
        // "Read Status Register-1 (05h), Status Register-2 (35h)", page
        // 23. Register-1 is all factory defaults, 0, with the chip neither
        // busy nor write enabled.
        0x05 | 0x35 => {
            let status = if code == 0x05 { 0 } else { part.status_2() };
            loop {
                spi.send(status).await?;
            }
        }
        // "Read JEDEC ID (9Fh)", page 47.
        0x9F => {
            let [memory_type, capacity] = part.device_id();
            for byte in [MANUFACTURER, memory_type, capacity] {
                spi.send(byte).await?;
            }
            // Note 2 on page 21, about answers that repeat, is not on this
            // instruction.
            spi.transmit(0, 0xFF).await?;
        }
        // "Read Unique ID Number (4Bh)", page 46: "followed by a four bytes
        // of dummy clocks. After which, the 64-bit ID is shifted out", UID63
        // first (table 1, page 20), as every answer is the most significant
        // bit first.
        0x4B => {
            for _ in 0..4 {
                spi.receive().await?;
            }
            for byte in id.to_be_bytes() {
                spi.send(byte).await?;
            }
            // As for the JEDEC ID, note 2 on page 21 is not on this
            // instruction.
            spi.transmit(0, 0xFF).await?;
        }
        // Not an instruction, and ignored: see the module's documentation.
        0xFF => {}
        _ => {
            let unmodelled = UNMODELLED.iter().find(|&&(other, _)| other == code);
            cx.fault(match unmodelled {
                Some(&(_, what)) => ComponentFault::Unmodelled { what },
                None => ComponentFault::Undefined {
                    what: "what a W25Q16JV does with a code that is not an instruction",
                },
            });
        }
    }
    Err(spi.ignore().await)
}

/// The pins of the packages with eight pins or pads, from section 3.3. IO0 to
/// IO3 are DI, DO, WP and HOLD.
const PINS: &[&str] = &["CS", "DO", "WP", "GND", "DI", "CLK", "HOLD", "VCC"];

/// The supply of the operating ranges on page 57.
const SUPPLY: Supply = Supply::vcc_to_gnd_between(2_700, 3_600);

/// The datasheet does not say what a new chip holds.
const CONTENTS: Option<Contents> = Some(Contents { bytes: SIZE, new: None });

/// The delays of page 61, which are the same at every supply.
const PARAMETERS: Table = Table {
    rows: &[
        Row::at_most("tCLQV", Timing::MAX_3V0.clock_to_output),
        Row::at_most("tSHQZ", Timing::MAX_3V0.disable),
        // "Read Unique ID Number (4Bh)", page 46: "a factory-set read-only
        // 64-bit number that is unique to each W25Q16JV device".
        Row::identifier("UID", 8),
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        cs: pin("CS"),
        clk: pin("CLK"),
        di: pin("DI"),
        r#do: pin("DO"),
        wp: pin("WP"),
        hold: pin("HOLD"),
    }
}

/// Winbond's W25Q16JV-IQ and -JQ, whose Quad Enable is fixed at 1.
///
/// Its names are the product numbers of page 72, without the WLCSP.
pub static W25Q16JV_Q: Description = Description {
    names: &[
        ("W25Q16JVSNIQ", "SN"),
        ("W25Q16JVSSIQ", "SS"),
        ("W25Q16JVUXIQ", "UX"),
        ("W25Q16JVUUIQ", "UU"),
        ("W25Q16JVXGIQ", "XG"),
        ("W25Q16JVZPIQ", "ZP"),
        ("W25Q16JVSNJQ", "SN"),
        ("W25Q16JVSSJQ", "SS"),
        ("W25Q16JVUXJQ", "UX"),
        ("W25Q16JVUUJQ", "UU"),
        ("W25Q16JVXGJQ", "XG"),
        ("W25Q16JVZPJQ", "ZP"),
    ],
    pins: PINS,
    supply: SUPPLY,
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    columns: &[
        Column {
            from: Voltage::from_mv(2_700),
            parameters: PARAMETERS,
            add: |sim, pin, parameters, contents| {
                let timing = Timing::MAX_2V7.with(parameters, sim);
                let id = parameters.identifier("UID", sim);
                add_with_unique_id(sim, pinout(pin), Part::Iq, timing, contents, id);
                None
            },
        },
        Column {
            from: Voltage::from_mv(3_000),
            parameters: PARAMETERS,
            add: |sim, pin, parameters, contents| {
                let timing = Timing::MAX_3V0.with(parameters, sim);
                let id = parameters.identifier("UID", sim);
                add_with_unique_id(sim, pinout(pin), Part::Iq, timing, contents, id);
                None
            },
        },
    ],
};

/// Winbond's W25Q16JV-IM and -JM, whose Quad Enable is 0 from the factory.
///
/// Its names are the product numbers of page 73.
pub static W25Q16JV_M: Description = Description {
    names: &[
        ("W25Q16JVSNIM", "SN"),
        ("W25Q16JVSSIM", "SS"),
        ("W25Q16JVUXIM", "UX"),
        ("W25Q16JVUUIM", "UU"),
        ("W25Q16JVZPIM", "ZP"),
        ("W25Q16JVSNJM", "SN"),
        ("W25Q16JVSSJM", "SS"),
        ("W25Q16JVUXJM", "UX"),
        ("W25Q16JVUUJM", "UU"),
        ("W25Q16JVZPJM", "ZP"),
    ],
    pins: PINS,
    supply: SUPPLY,
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    columns: &[
        Column {
            from: Voltage::from_mv(2_700),
            parameters: PARAMETERS,
            add: |sim, pin, parameters, contents| {
                let timing = Timing::MAX_2V7.with(parameters, sim);
                let id = parameters.identifier("UID", sim);
                add_with_unique_id(sim, pinout(pin), Part::Im, timing, contents, id);
                None
            },
        },
        Column {
            from: Voltage::from_mv(3_000),
            parameters: PARAMETERS,
            add: |sim, pin, parameters, contents| {
                let timing = Timing::MAX_3V0.with(parameters, sim);
                let id = parameters.identifier("UID", sim);
                add_with_unique_id(sim, pinout(pin), Part::Im, timing, contents, id);
                None
            },
        },
    ],
};

#[cfg(test)]
mod tests;
