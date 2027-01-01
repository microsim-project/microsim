//! The SAIs, the serial audio interfaces of the STM32U5: RM0456 rev 7 chapter
//! 69.
//!
//! It has two blocks, A and B, each of which sends or receives the samples of
//! audio frames over SD, with a FIFO of eight samples. A frame goes by the bit
//! clock SCK and the frame synchronisation FS. A master makes both, and a slave
//! follows them, from its pins, with SYNCEN from the other block, or on a chip
//! with two SAIs from the block that SYNCOUT of the other one selects. The
//! registers give a frame its bits, its slots, and where in them the samples
//! are, which makes I2S, the justified formats, TDM and PCM: `frame` has
//! that, and `bus` the lines.
//!
//! A master divides the kernel clock that SAI1SEL or SAI2SEL in RCC_CCIPR2
//! selects. MCLK
//! has it over MCKDIV. SCK has the same with NODIV, and is otherwise made from
//! MCLK, of which a frame then has 256 or 512 cycles.
//!
//! The blocks have mono and mute, the detection of mute frames, TRIS, the
//! flags, the interrupt and the DMA requests.
//!
//! Where the manual leaves something open or contradicts itself, the model
//! has:
//!
//! - A sample leaves the FIFO with the first bit of its slot, and arrives there
//!   with the last bit of the sample.
//! - The bits of SAI_xDR above a received sample are 0, and those above one to
//!   be sent are ignored.
//! - A master transmitter that waits for its first sample has SD as between two
//!   slots that are not active.
//! - A master has a cycle of SCK before its first FS, so that a slave can tell
//!   its edge.
//! - A slave makes MCLK with MCKEN, by table 708 and section 69.4.8, though
//!   section 69.4.3 has the pin unused.
//! - A block whose SAIEN is cleared stops with the edge of SCK that ends its
//!   last frame. A slave that no master clocks keeps SAIEN set.
//! - After a late FS, a slave waits for the next one.
//! - A MUTECNT of 0 never sets MUTEDET.
//! - MCLK is high for half of its period, also with an odd divider, and the
//!   first half of an odd period of SCK is the longer one.
//! - A frame length of a master with NODIV clear that is not a power of two
//!   sets WCKCFG, as the register has it. Section 69.4.14 asks for one that is
//!   not between 8 and 256 besides.
//! - Any bit may be written to SAI_xCLRFR.
// TODO: measure these on hardware.
//!
//! Not modelled, and a fault: the SPDIF output and AC'97 (PRTCFG), companding
//! (COMP), the PDM interface (SAI_PDMCR), a SYNCIN other than that of table
//! 707, taking the clocks of a block that is synchronous itself, or of none, an
//! SCK as fast as the kernel clock, a clock on the pin AUDIOCLK, and Stop mode
//! or a stopped clock while a block is enabled.

use std::collections::VecDeque;

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::clocks::{Apb, apb_of};
use crate::dmamux::Requests;
use crate::gate::{Gate, Hold};
use crate::late::{self, Delay};
use crate::u5::Line;
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal, supply, u5,
};

mod bus;
mod frame;

use frame::{Format, Progress};

pub mod reg {
    pub const GCR: u32 = 0x00;
    /// The registers of block A. Those of block B are [`BLOCK`] after them.
    pub const CR1: u32 = 0x04;
    pub const CR2: u32 = 0x08;
    pub const FRCR: u32 = 0x0C;
    pub const SLOTR: u32 = 0x10;
    pub const IM: u32 = 0x14;
    pub const SR: u32 = 0x18;
    pub const CLRFR: u32 = 0x1C;
    pub const DR: u32 = 0x20;
    pub const BLOCK: u32 = 0x20;
    pub const PDMCR: u32 = 0x44;
    pub const PDMDLY: u32 = 0x48;
}

// SAI_GCR, section 69.6.1.
pub const SYNCIN: u32 = 0b11;
pub const SYNCOUT: u32 = 0b11 << 4;

// SAI_xCR1, section 69.6.2.
/// MODE's low bit: the block receives.
pub const RECEIVE: u32 = 1 << 0;
/// MODE's high bit: the block is a slave.
pub const SLAVE: u32 = 1 << 1;
const PRTCFG: u32 = 0b11 << 2;
pub const DS: u32 = 0b111 << 5;
/// DS for samples of 16 bits. Lower values are for shorter ones.
const DS_16: u32 = 0b100;
pub const LSBFIRST: u32 = 1 << 8;
pub const CKSTR: u32 = 1 << 9;
const SYNCEN: u32 = 0b11 << 10;
/// SYNCEN at 01: the block goes by the clocks of the other one.
pub const SYNCHRONOUS: u32 = 0b01 << 10;
/// SYNCEN at 10: it goes by those of the other SAI.
pub const EXTERNAL: u32 = 0b10 << 10;
pub const MONO: u32 = 1 << 12;
pub const OUTDRIV: u32 = 1 << 13;
pub const SAIEN: u32 = 1 << 16;
pub const DMAEN: u32 = 1 << 17;
pub const NODIV: u32 = 1 << 19;
pub const MCKDIV: u32 = 0b11_1111 << 20;
pub const OSR: u32 = 1 << 26;
pub const MCKEN: u32 = 1 << 27;
const CR1_BITS: u32 = MCKEN
    | OSR
    | MCKDIV
    | NODIV
    | DMAEN
    | SAIEN
    | OUTDRIV
    | MONO
    | SYNCEN
    | CKSTR
    | LSBFIRST
    | DS
    | PRTCFG
    | SLAVE
    | RECEIVE;
/// What may change while the block is enabled: the manual has the others, but
/// for MONO, "configured when the audio block is disabled".
const CR1_LIVE: u32 = DMAEN | SAIEN | MONO | MCKEN;

// SAI_xCR2, section 69.6.3.
pub const FTH: u32 = 0b111;
pub const FFLUSH: u32 = 1 << 3;
pub const TRIS: u32 = 1 << 4;
pub const MUTE: u32 = 1 << 5;
pub const MUTEVAL: u32 = 1 << 6;
pub const MUTECNT: u32 = 0b11_1111 << 7;
const COMP: u32 = 0b11 << 14;
const CR2_BITS: u32 = 0xFFFF;

// SAI_xFRCR, section 69.6.4.
pub const FRL: u32 = 0xFF;
pub const FSALL: u32 = 0x7F << 8;
pub const FSDEF: u32 = 1 << 16;
pub const FSPOL: u32 = 1 << 17;
pub const FSOFF: u32 = 1 << 18;
const FRCR_BITS: u32 = FSOFF | FSPOL | FSDEF | FSALL | FRL;
const FRCR_RESET: u32 = 7;

// SAI_xSLOTR, section 69.6.5.
pub const FBOFF: u32 = 0b1_1111;
pub const SLOTSZ: u32 = 0b11 << 6;
pub const NBSLOT: u32 = 0b1111 << 8;
pub const SLOTEN: u32 = 0xFFFF << 16;
const SLOTR_BITS: u32 = SLOTEN | NBSLOT | SLOTSZ | FBOFF;

// SAI_xSR, section 69.6.7. SAI_xIM and SAI_xCLRFR have the bits at the same
// places.
pub const OVRUDR: u32 = 1 << 0;
pub const MUTEDET: u32 = 1 << 1;
pub const WCKCFG: u32 = 1 << 2;
pub const FREQ: u32 = 1 << 3;
pub const AFSDET: u32 = 1 << 5;
pub const LFSDET: u32 = 1 << 6;
const IM_BITS: u32 = 0x7F;

/// "Each FIFO is an 8-word FIFO" (section 69.4.9).
const FIFO: usize = 8;

const BY: &str = "an SAI";
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The signals of the model.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("MCLK_A", Direction::Out),
    ("SCK_A", Direction::Both),
    ("FS_A", Direction::Both),
    ("SD_A", Direction::Both),
    ("MCLK_B", Direction::Out),
    ("SCK_B", Direction::Both),
    ("FS_B", Direction::Both),
    ("SD_B", Direction::Both),
];

/// The registers the model has, for the description's tests.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "GCR", offset: reg::GCR, reset: Some(0) },
    ModelledRegister { name: "ACR1", offset: 0x04, reset: Some(0x40) },
    ModelledRegister { name: "ACR2", offset: 0x08, reset: Some(0) },
    ModelledRegister { name: "AFRCR", offset: 0x0C, reset: Some(7) },
    ModelledRegister { name: "ASLOTR", offset: 0x10, reset: Some(0) },
    ModelledRegister { name: "AIM", offset: 0x14, reset: Some(0) },
    ModelledRegister { name: "ASR", offset: 0x18, reset: Some(8) },
    ModelledRegister { name: "ACLRFR", offset: 0x1C, reset: Some(0) },
    ModelledRegister { name: "ADR", offset: 0x20, reset: None },
    ModelledRegister { name: "BCR1", offset: 0x24, reset: Some(0x40) },
    ModelledRegister { name: "BCR2", offset: 0x28, reset: Some(0) },
    ModelledRegister { name: "BFRCR", offset: 0x2C, reset: Some(7) },
    ModelledRegister { name: "BSLOTR", offset: 0x30, reset: Some(0) },
    ModelledRegister { name: "BIM", offset: 0x34, reset: Some(0) },
    ModelledRegister { name: "BSR", offset: 0x38, reset: Some(8) },
    ModelledRegister { name: "BCLRFR", offset: 0x3C, reset: Some(0) },
    ModelledRegister { name: "BDR", offset: 0x40, reset: None },
    ModelledRegister { name: "PDMCR", offset: reg::PDMCR, reset: Some(0) },
    ModelledRegister { name: "PDMDLY", offset: reg::PDMDLY, reset: Some(0) },
];

const RESERVED: &str = "setting a reserved bit in an SAI register";
const WHILE_ENABLED: &str =
    "a change of the configuration of an SAI block while it is enabled (SAI_xCR1 SAIEN)";

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The value of `field` in `register`.
fn field(register: u32, field: u32) -> u32 {
    (register & field) >> field.trailing_zeros()
}

/// The lines of a block.
#[derive(Clone)]
struct Pins {
    mclk: DriverId,
    sck: DriverId,
    /// Through what delays them.
    fs: DriverId,
    sd: DriverId,
    delays: [late::Shared; 2],
    /// What the block puts out.
    mclk_out: NetId,
    sck_out: NetId,
    fs_out: NetId,
    /// What the pins show.
    sck_in: NetId,
    fs_in: NetId,
    sd_in: NetId,
}

impl Pins {
    fn add(name: &str, block: char, cx: &mut Context) -> Pins {
        let signal = |line: &str| format!("{name}_{line}_{block}");
        let [mclk_out, sck_out, fs_out, sd_out] =
            ["MCLK", "SCK", "FS", "SD"].map(|line| cx.signal(&signal(line)));
        let [sck_in, fs_in, sd_in] =
            ["SCK", "FS", "SD"].map(|line| cx.signal(&input_signal(&signal(line))));
        let delays = [late::Shared::default(), late::Shared::default()];
        Pins {
            mclk: cx.sim.driver_add(mclk_out, INTERNAL),
            sck: cx.sim.driver_add(sck_out, INTERNAL),
            fs: late::add(cx.sim, &signal("FS"), fs_out, &delays[0]),
            sd: late::add(cx.sim, &signal("SD"), sd_out, &delays[1]),
            delays,
            mclk_out,
            sck_out,
            fs_out,
            sck_in,
            fs_in,
            sd_in,
        }
    }
}

/// What an SAI tells the other one of the chip, for the synchronisation between
/// them (section 69.4.4).
#[derive(Clone, Copy, Debug, Default)]
pub struct External {
    /// The block that SYNCOUT selects, if any.
    source: Option<Source>,
    /// It has a block enabled that goes by the clocks of the other SAI.
    follows: bool,
}

/// Where a block that is not synchronous has its clocks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Source {
    sck: NetId,
    fs: NetId,
    /// Whether it makes them, so that they do not come from pins.
    is_master: bool,
    /// It is synchronous itself, and has none.
    is_synchronous: bool,
}

/// A block.
#[derive(Clone)]
struct Block {
    pins: Pins,
    cr1: u32,
    cr2: u32,
    frcr: u32,
    slotr: u32,
    im: u32,
    /// SAI_xSR without FREQ and FLVL.
    flags: u32,
    fifo: VecDeque<u32>,
    /// SAIEN was cleared, and reads as set until the block has stopped.
    ends: bool,
    /// The edge of the kernel clock with which MCLK started, while it runs.
    mclk_since: Option<u64>,
    progress: Progress,
}

impl Block {
    fn new(pins: Pins) -> Block {
        Block {
            pins,
            cr1: 0x40,
            cr2: 0,
            frcr: FRCR_RESET,
            slotr: 0,
            im: 0,
            flags: 0,
            fifo: VecDeque::new(),
            ends: false,
            mclk_since: None,
            progress: Progress::default(),
        }
    }

    fn is_enabled(&self) -> bool {
        self.cr1 & SAIEN != 0
    }

    fn is_master(&self) -> bool {
        self.cr1 & SLAVE == 0
    }

    fn receives(&self) -> bool {
        self.cr1 & RECEIVE != 0
    }

    fn source(&self) -> Source {
        let is_master = self.is_master();
        let (sck, fs) = match is_master {
            true => (self.pins.sck_out, self.pins.fs_out),
            false => (self.pins.sck_in, self.pins.fs_in),
        };
        Source { sck, fs, is_master, is_synchronous: self.cr1 & SYNCEN != 0 }
    }

    /// Whether MCLK runs: table 708. The value of NODIV is ignored in a slave
    /// (section 69.4.8).
    fn has_mclk(&self) -> bool {
        let with_frames = self.is_enabled() && self.is_master() && self.cr1 & NODIV == 0;
        self.cr1 & MCKEN != 0 || with_frames
    }

    /// The cycles of the kernel clock in one of MCLK: "MCKDIV = 0 gives the
    /// same result as MCKDIV = 1".
    fn mclk_cycles(&self) -> u64 {
        field(self.cr1, MCKDIV).max(1).into()
    }

    /// The same in one of SCK, with a frame length that NODIV allows.
    fn sck_cycles(&self) -> u64 {
        let ratio = if self.cr1 & NODIV != 0 {
            1
        } else {
            (256 << field(self.cr1, OSR)) / (field(self.frcr, FRL) + 1)
        };
        self.mclk_cycles() * u64::from(ratio)
    }

    /// FLVL in SAI_xSR (section 69.6.7).
    fn level(&self) -> u32 {
        match (self.fifo.len(), self.receives()) {
            (0, _) => 0,
            (FIFO, _) => 5,
            (words, true) => words as u32 / 2 + 1,
            (words, false) => (words as u32).div_ceil(2),
        }
    }

    /// FREQ in SAI_xSR (section 69.4.9).
    fn is_requesting(&self) -> bool {
        let is_filled = self.level() > self.cr2 & FTH;
        is_filled == self.receives()
    }

    fn sr(&self) -> u32 {
        self.level() << 16 | self.flags | if self.is_requesting() { FREQ } else { 0 }
    }
}

/// The registers, and what the blocks know.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// The APB that clocks it.
    apb: Apb,
    /// What the gate was told last.
    told: Hold,
    irq: u32,
    requests: Requests,
    /// Which of the two SAIs of the chip it is, if there are two.
    place: Option<usize>,
    gcr: u32,
    blocks: [Block; 2],
}

/// Add an SAI.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("an SAI has an interrupt") };
    let has_two = chip.peripheral("SAI2").is_some();
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        apb: apb_of(chip, name).unwrap_or(Apb::Two),
        told: Hold::Idle,
        irq,
        requests: Requests::named(name, ["A", "B"], cx),
        place: has_two.then(|| usize::from(name == "SAI2")),
        gcr: 0,
        blocks: ['A', 'B'].map(|block| Block::new(Pins::add(name, block, cx))),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, bus::behaviour));
}

impl Regs {
    /// Act on what a write or a block has changed: drive the DMA requests, and
    /// tell the gate whether the SAI needs its clock.
    fn note(&mut self, cx: &mut BusCx) {
        let levels = [0, 1].map(|index| {
            let block = &self.blocks[index];
            block.cr1 & DMAEN != 0 && block.is_requesting()
        });
        for (driver, drive) in self.requests.changes(levels) {
            cx.drive(driver, drive);
        }
        let is_on = self
            .blocks
            .iter()
            .any(|block| block.is_enabled() || block.has_mclk() || block.mclk_since.is_some());
        let what = "stopping the clock of an SAI with a block enabled, or that makes MCLK";
        let hold = if is_on { Hold::Unstoppable(what) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    /// Put the outputs of a block between two frames where they are then. They
    /// are driven "when SAIEN is set", or with OUTDRIV at once (section
    /// 69.6.2).
    fn outputs_rest(&self, index: usize, cx: &mut BusCx) {
        let block = &self.blocks[index];
        let is_driven = block.cr1 & (OUTDRIV | SAIEN) != 0;
        let makes_clocks = is_driven && block.is_master();
        let level = |is_driven: bool, high: bool| match (is_driven, high) {
            (false, _) => Drive::HighZ,
            (true, false) => Drive::Low,
            (true, true) => Drive::High,
        };
        let format = Format::of(block);
        cx.drive(block.pins.sck, level(makes_clocks, format.samples_rising));
        cx.drive(block.pins.fs, level(makes_clocks, !format.active_high));
        let sends = is_driven && !block.receives() && block.cr2 & TRIS == 0;
        cx.drive(block.pins.sd, level(sends, false));
    }

    // ---- the synchronisation with the other SAI ----

    /// What the other SAI of the chip tells this one.
    fn other<'a>(&self, cx: &'a BusCx) -> Option<&'a External> {
        self.place.map(|place| &cx.shared::<Shared>().u5.sais[1 - place])
    }

    /// The block whose clocks the other SAI may take.
    fn source(&self) -> Option<Source> {
        match field(self.gcr, SYNCOUT) {
            0 => None,
            number => Some(self.blocks[number as usize - 1].source()),
        }
    }

    /// Tell the other SAI what there is for it.
    fn publish(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(place) = self.place else { return Ok(()) };
        let is_followed = self.other(cx).is_some_and(|other| other.follows);
        let is_follower = |block: &Block| block.is_enabled() && block.cr1 & SYNCEN == EXTERNAL;
        let mine = &mut cx.shared_mut::<Shared>().u5.sais[place];
        let old = mine.source;
        *mine = External { source: self.source(), follows: self.blocks.iter().any(is_follower) };
        if is_followed && mine.source != old {
            return undefined(
                "changing SYNCOUT, MODE or SYNCEN of an SAI that the other one is synchronous with",
            );
        }
        Ok(())
    }

    /// Where a block that is a slave has its clocks.
    fn clocks_of(&self, index: usize, cx: &BusCx) -> Option<Source> {
        let (block, other) = (&self.blocks[index], &self.blocks[1 - index]);
        let block = if block.cr1 & SYNCEN == SYNCHRONOUS { other } else { block };
        match block.cr1 & SYNCEN {
            EXTERNAL => self.other(cx)?.source,
            _ => Some(block.source()),
        }
    }

    fn gcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.place.is_none() {
            return match value {
                0 => Ok(()),
                _ => refused("the synchronisation of an SAI with another (SAI_GCR)"),
            };
        }
        if value & !(SYNCIN | SYNCOUT) != 0 {
            return refused(RESERVED);
        }
        if field(value, SYNCOUT) == 3 {
            return undefined("a reserved synchronisation output of an SAI (SAI_GCR SYNCOUT)");
        }
        if value != self.gcr && self.blocks.iter().any(Block::is_enabled) {
            return undefined("a change of SAI_GCR while a block of the SAI is enabled");
        }
        self.gcr = value;
        self.publish(cx)
    }

    /// Whether there are clocks of the other SAI for a block that is enabled
    /// with SYNCEN at 10.
    fn external_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        // Table 707: SAI1 has SYNCIN at 1 for SAI2, and SAI2 at 0 for SAI1.
        if self.place.is_some_and(|place| field(self.gcr, SYNCIN) as usize != 1 - place) {
            return undefined("a reserved synchronisation input of an SAI (SAI_GCR SYNCIN)");
        }
        match self.other(cx).and_then(|other| other.source) {
            None => undefined("an SAI synchronous with another whose SYNCOUT selects no block"),
            Some(source) if source.is_synchronous => {
                undefined("an SAI synchronous with a block of another that is synchronous itself")
            }
            Some(_) => Ok(()),
        }
    }

    // ---- SAI_xCR1 ----

    fn cr1_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & !CR1_BITS != 0 {
            return refused(RESERVED);
        }
        let old = self.blocks[index].cr1;
        match field(value, PRTCFG) {
            0 => {}
            1 => return refused("the SPDIF output of an SAI (SAI_xCR1 PRTCFG)"),
            2 => return refused("the AC'97 protocol of an SAI (SAI_xCR1 PRTCFG)"),
            _ => return undefined("a reserved protocol of an SAI (SAI_xCR1 PRTCFG)"),
        }
        if value & SYNCEN == SYNCEN && self.place.is_some() {
            return undefined("a reserved synchronisation of an SAI block (SAI_xCR1 SYNCEN)");
        }
        if value & SYNCEN > SYNCHRONOUS && self.place.is_none() {
            return undefined(
                "an SAI synchronous with another (SAI_xCR1 SYNCEN), which is not there",
            );
        }
        if old & value & MCKEN != 0 && (old ^ value) & MCKDIV != 0 {
            return undefined("a change of MCKDIV of an SAI with MCKEN set (RM0456 rev 7 69.4.8)");
        }
        if old & SAIEN != 0 {
            if (old ^ value) & !CR1_LIVE != 0 {
                return undefined(WHILE_ENABLED);
            }
            if old & !value & MCKEN != 0 {
                return undefined("clearing MCKEN of an SAI with SAIEN set (RM0456 rev 7 69.4.8)");
            }
            let block = &mut self.blocks[index];
            // It "reads back 0" only when it is off. Until then, "the enable
            // command is not taken into account".
            block.ends |= value & SAIEN == 0;
            block.cr1 = value | SAIEN;
            return Ok(());
        }
        let other = &self.blocks[1 - index];
        if (old ^ value) & (SLAVE | SYNCEN) != 0
            && other.is_enabled()
            && other.cr1 & SYNCEN == SYNCHRONOUS
        {
            return undefined(
                "changing MODE or SYNCEN of an SAI block that the other one is synchronous with",
            );
        }
        self.blocks[index].cr1 = value;
        if value & SAIEN != 0 {
            self.start(index, cx)?;
        }
        self.publish(cx)?;
        self.outputs_rest(index, cx);
        if self.blocks[index].has_mclk() {
            let hz = cx.clock.hz() / self.blocks[index].mclk_cycles();
            // DS14216 rev 5 table 137: fMCK.
            self.frequency_check(self.blocks[index].pins.mclk_out, hz, 50_000_000, cx);
        }
        Ok(())
    }

    /// SAIEN is set.
    fn start(&mut self, index: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let block = &self.blocks[index];
        let format = Format::of(block);
        let is_low = is_low(supply::vdd(cx));
        let line = u5::line(cx);
        if block.is_master() {
            if block.cr1 & SYNCEN != 0 {
                return undefined("a synchronous block of an SAI (SAI_xCR1 SYNCEN) as a master");
            }
            if block.cr1 & NODIV == 0 && !(format.bits >= 8 && format.bits.is_power_of_two()) {
                // "When the WCKCFG bit is set, the audio block is automatically
                // disabled" (section 69.4.14).
                let block = &mut self.blocks[index];
                block.flags |= WCKCFG;
                block.cr1 &= !SAIEN;
                return Ok(());
            }
            format.check()?;
            if format.sync >= format.bits {
                return undefined("an SAI with an FS as long as the frame (SAI_xFRCR FSALL)");
            }
            if format.has_sides && 2 * format.sync != format.bits {
                return refused("an SAI master with FSDEF whose FS is not half of the frame");
            }
            if block.sck_cycles() == 1 {
                return refused("an SCK of an SAI as fast as its kernel clock");
            }
            let hz = cx.clock.hz() / block.sck_cycles();
            if 2 * hz > self.pclk(cx) {
                return undefined("an SAI with an SCK above half of its APB clock");
            }
            self.frequency_check(block.pins.sck_out, hz, fastest(block.cr1, is_low, line), cx);
        } else {
            format.check()?;
            let others = self.blocks[1 - index].cr1 & SYNCEN;
            match block.cr1 & SYNCEN {
                SYNCHRONOUS if others == SYNCHRONOUS => {
                    return undefined("two blocks of an SAI that are synchronous with each other");
                }
                EXTERNAL => self.external_check(cx)?,
                // "The other audio block is then configured as synchronous with
                // the second SAI audio block through SYNCEN[1:0] bits."
                SYNCHRONOUS if others == EXTERNAL => self.external_check(cx)?,
                _ => {}
            }
        }
        // DS14216 rev 5 table 137, DS13086 rev 10 table 151 and DS13633 rev 3
        // table 150: tv(FS), th(FS), tv(SD) and th(SD).
        let fs = if is_low { 23_000 } else { 16_000 };
        let sd = match (is_low, block.is_master(), line == Line::U585) {
            (false, true, _) => 19_000,
            (false, false, false) => 18_000,
            (false, false, true) => 16_500,
            (true, false, true) => 24_000,
            (true, _, _) => 27_500,
        };
        let delay = |hold, valid| Delay { hold: Time::from_ps(hold), valid: Time::from_ps(valid) };
        block.pins.delays[0].set(delay(7_000, fs));
        block.pins.delays[1].set(delay(8_000, sd));
        let block = &mut self.blocks[index];
        block.ends = false;
        block.progress = Progress::default();
        Ok(())
    }

    fn pclk(&self, cx: &BusCx) -> u64 {
        let clocks = &cx.shared::<Shared>().clocks;
        clocks.hclk() / clocks.divider(self.apb)
    }

    fn frequency_check(&self, net: NetId, hz: u64, fastest: u64, cx: &mut BusCx) {
        if hz > fastest {
            cx.report(Finding::clock_frequency(net, cx.time(), BY));
        }
    }

    /// A block has ended its last frame.
    fn stop(&mut self, index: usize, cx: &mut BusCx) {
        let block = &mut self.blocks[index];
        block.ends = false;
        block.cr1 &= !SAIEN;
        // Its source stays what it is.
        let _: Result<(), PeripheralFault> = self.publish(cx);
        self.outputs_rest(index, cx);
        self.note(cx);
    }

    // ---- accesses ----

    fn offset(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("an SAI with its clock disabled in RCC");
        }
        // "The peripheral registers have to be accessed by words" (section
        // 69.6). But the example SAI_AudioPlay of ST's STM32CubeU5, which plays
        // on an evaluation board, has the GPDMA write SAI_xDR by half-words for
        // samples of 16 bits.
        let offset = addr - self.base;
        let is_half = size == Size::Half
            && matches!(block_of(offset), Some((index, reg::DR))
                if field(self.blocks[index].cr1, DS) <= DS_16);
        if size != Size::Word && !is_half {
            return undefined("an access to a register of an SAI that is not of a word");
        }
        Ok(offset)
    }

    fn block_read(&mut self, index: usize, offset: u32) -> Result<u32, PeripheralFault> {
        let block = &mut self.blocks[index];
        Ok(match offset {
            reg::CR1 => block.cr1,
            reg::CR2 => block.cr2,
            reg::FRCR => block.frcr,
            reg::SLOTR => block.slotr,
            reg::IM => block.im,
            reg::SR => block.sr(),
            reg::CLRFR => 0,
            _ => match block.fifo.pop_front().filter(|_| block.receives()) {
                Some(sample) => sample,
                None => return undefined("a read of SAI_xDR without a received sample"),
            },
        })
    }

    fn block_write(
        &mut self,
        index: usize,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let block = &mut self.blocks[index];
        let is_enabled = block.is_enabled();
        match offset {
            reg::CR1 => return self.cr1_write(index, value, cx),
            reg::CR2 => {
                if value & !CR2_BITS != 0 {
                    return refused(RESERVED);
                }
                if value & COMP != 0 {
                    return refused("companding in an SAI (SAI_xCR2 COMP)");
                }
                if value & FTH > 4 {
                    return undefined("a reserved FIFO threshold of an SAI (SAI_xCR2 FTH)");
                }
                if is_enabled && (value ^ block.cr2) & TRIS != 0 {
                    return undefined(WHILE_ENABLED);
                }
                if value & FFLUSH != 0 {
                    block.fifo.clear();
                }
                block.cr2 = value & !FFLUSH;
                if !is_enabled {
                    self.outputs_rest(index, cx);
                }
            }
            reg::FRCR | reg::SLOTR => {
                let (register, bits) = match offset {
                    reg::FRCR => (&mut block.frcr, FRCR_BITS),
                    _ => (&mut block.slotr, SLOTR_BITS),
                };
                if value & !bits != 0 {
                    return refused(RESERVED);
                }
                if is_enabled && value != *register {
                    return undefined(WHILE_ENABLED);
                }
                if offset == reg::SLOTR && field(value, SLOTSZ) == 3 {
                    return undefined("a reserved slot size of an SAI (SAI_xSLOTR SLOTSZ)");
                }
                *register = value;
                if !is_enabled {
                    self.outputs_rest(index, cx);
                }
            }
            reg::IM if value & !IM_BITS != 0 => return refused(RESERVED),
            reg::IM => block.im = value,
            reg::CLRFR => block.flags &= !value,
            // Read-only.
            reg::SR => {}
            _ if block.receives() => {
                return undefined("a write of SAI_xDR of a block that receives");
            }
            // It "loads the FIFO provided the FIFO is not full".
            _ if block.fifo.len() < FIFO => block.fifo.push_back(value),
            _ => {}
        }
        Ok(())
    }
}

/// Whether `vdd`, in microvolts, is in the lower range of DS14216 rev 5 table
/// 137. Without a voltage it is not.
fn is_low(vdd: Option<i64>) -> bool {
    matches!(vdd, Some(..2_700_000))
}

/// The fastest SCK of DS14216 rev 5 table 137, DS13086 rev 10 table 151 or
/// DS13633 rev 3 table 150, with VDDIOX below 2.7 V or not.
fn fastest(cr1: u32, is_low: bool, line: Line) -> u64 {
    match (cr1 & SLAVE == 0, cr1 & RECEIVE != 0) {
        (true, true) => 21_500_000,
        (false, true) => 50_000_000,
        (false, false) if line == Line::U585 => {
            if is_low {
                20_500_000
            } else {
                30_000_000
            }
        }
        _ if is_low => 18_000_000,
        (true, false) => 26_000_000,
        (false, false) => 27_500_000,
    }
}

/// The block whose register is at `offset`, and that of the register in block
/// A.
fn block_of(offset: u32) -> Option<(usize, u32)> {
    let index = offset.checked_sub(reg::CR1)? / reg::BLOCK;
    (index < 2).then_some((index as usize, offset - index * reg::BLOCK))
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.offset(addr, size, cx)?;
        let value = match (offset, block_of(offset)) {
            (reg::GCR, _) => self.gcr,
            (reg::PDMCR | reg::PDMDLY, _) => 0,
            (_, Some((index, offset))) => self.block_read(index, offset)?,
            _ => return Err(self.names.no_model(offset)),
        };
        self.note(cx);
        Ok(value)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate.kernel_check(cx)?;
        let offset = self.offset(addr, size, cx)?;
        match (offset, block_of(offset)) {
            (reg::GCR, _) => self.gcr_write(value, cx)?,
            (reg::PDMCR | reg::PDMDLY, _) if value == 0 => {}
            (reg::PDMCR | reg::PDMDLY, _) => {
                return refused("the PDM interface of an SAI (SAI_PDMCR and SAI_PDMDLY)");
            }
            (_, Some((index, offset))) => self.block_write(index, offset, value, cx)?,
            _ => return Err(self.names.no_model(offset)),
        }
        self.note(cx);
        Ok(())
    }
}

impl Registers for Regs {
    /// Section 69.5, table 715.
    fn interrupts(&self, _: u64) -> u64 {
        let is_requested = self.blocks.iter().any(|block| block.sr() & block.im & IM_BITS != 0);
        u64::from(is_requested) << self.irq
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.told != Hold::Idle {
            return refused("Stop mode with a block of an SAI enabled, or while it makes MCLK");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.clone_from(initial);
        self.publish(cx)
    }
}

#[cfg(test)]
mod tests;
