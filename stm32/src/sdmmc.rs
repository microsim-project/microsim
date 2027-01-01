//! The SDMMC interface of the STM32U5 to an SD card or an e•MMC: RM0456 rev 7
//! chapter 31.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]) in the clock
//! domain of its kernel clock. The registers are [`Regs`]. One part of the
//! function makes SDMMC_CK, and at each of its rising edges takes a step in the
//! command path and one in the data path, the state machines that the manual
//! calls CPSM and DPSM: see `bus.rs`, `command.rs` and `data.rs`. The other is
//! the IDMA, which moves the data between the FIFO and the memory: see
//! `idma.rs`. What only SDIO cards have, their interrupts and Read Wait, is in
//! `sdio.rs`.
//!
//! The model has commands with every kind of response, the busy signal after
//! one, and transfers of blocks and SDIO multibyte transfers on one, four or
//! eight lines at single data rate, through the FIFO or with the IDMA, which
//! has a single buffer or a linked list of them. Hardware flow control stops
//! SDMMC_CK while the FIFO cannot follow, and so does power saving while the
//! bus is idle. DTHOLD holds a transfer between two blocks, to suspend it.
//!
//! CMD and D0 to D7 are at high impedance while the interface does not drive
//! them, so a card needs its pull-up resistors: a line that floats as it is
//! sampled is a finding.
//!
//! Some of what the hardware does is in no document. In the model:
//!
//! - a command written in the first 74 cycles of SDMMC_CK waits for their end
//! - the flags of the FIFO are 0 while no data is transferred, as after a reset
//! - a transfer to the card starts with the first word in the FIFO, as the DPSM
//!   has it, where section 31.5.4 also has it wait "until FIFO is full"
//! - with hardware flow control, SDMMC_CK stops low after the bit that fills or
//!   empties the FIFO, if the block goes on
//! - an end bit that is low is a CRC error
//! - the IDMA takes a cycle of the kernel clock for each access
//! - the IDMA loads an item of its linked list as soon as the buffer before it
//!   is done, unless it has moved all data. SDMMC_IDMALAR, SDMMC_IDMABASER and
//!   SDMMC_IDMABSIZER then read as the item has them.
//! - a transfer that fails or is aborted opens the interrupt period of an SDIO
//!   card as a last block does, and one that is held leaves that to the
//!   response to a suspend command
//! - Read Wait has D2 low at the second edge after a block
//! - an IDMA that fails between two blocks to the card is an underrun, once the
//!   FIFO is empty
//! - a read of the empty FIFO is a finding, and takes the word that comes next.
//!   SD_FindSCR of ST's HAL reads two words as soon as there is one, and then
//!   waits for DATAEND, which would never come if the second word stayed.
// TODO: measure these on hardware, and what HWFC_EN changes in TXFIFOE and
// RXFIFOF, which section 31.10.2 announces and section 31.10.11 does not have.
//!
//! Not modelled, and a fault:
//!
//! - CLKDIV at 0, as the model does not follow the high time of a kernel clock
//! - double data rate, the bus speed modes of BUSSPEED, and the clocks of
//!   SELCLKRX for what is received
//! - the voltage switch, boot mode, the stream mode of e•MMC, its interrupt
//!   mode and commands that wait for the end of data
//! - the direction signals for a voltage transceiver.
//!
//! What the manual rules out is a fault too, such as a change of a setting
//! while the state machine that uses it is active. That "at least seven
//! sdmmc_hclk clock periods are needed between two write accesses" to
//! SDMMC_CLKCR and SDMMC_CMDR is not checked.

use std::collections::VecDeque;

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::gate::{Gate, Hold};
use crate::gtzc::{self, Source};
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal, instance_index, late,
};

mod bus;
mod command;
mod data;
mod idma;
mod sdio;

use idma::Idma;
use sdio::Period;

/// The electrical characteristics of the drivers on nets inside the chip.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// What the findings name.
const BY: &str = "an SDMMC";

pub mod reg {
    pub const POWER: u32 = 0x00;
    pub const CLKCR: u32 = 0x04;
    pub const ARGR: u32 = 0x08;
    pub const CMDR: u32 = 0x0C;
    pub const RESPCMDR: u32 = 0x10;
    pub const RESP1R: u32 = 0x14;
    pub const RESP2R: u32 = 0x18;
    pub const RESP3R: u32 = 0x1C;
    pub const RESP4R: u32 = 0x20;
    pub const DTIMER: u32 = 0x24;
    pub const DLENR: u32 = 0x28;
    pub const DCTRL: u32 = 0x2C;
    pub const DCNTR: u32 = 0x30;
    pub const STAR: u32 = 0x34;
    pub const ICR: u32 = 0x38;
    pub const MASKR: u32 = 0x3C;
    pub const IDMACTRLR: u32 = 0x50;
    pub const IDMABSIZER: u32 = 0x54;
    pub const IDMABASER: u32 = 0x58;
    pub const IDMALAR: u32 = 0x64;
    pub const IDMABAR: u32 = 0x68;
    /// SDMMC_FIFOR0. The other fifteen follow it.
    pub const FIFOR: u32 = 0x80;
}

// SDMMC_POWER, section 31.10.1.
pub const PWRCTRL: u32 = 0b11;
pub const POWER_CYCLE: u32 = 0b10;
pub const POWER_ON: u32 = 0b11;
const VSWITCH: u32 = 0b11 << 2;
const DIRPOL: u32 = 1 << 4;

// SDMMC_CLKCR, section 31.10.2.
pub const CLKDIV: u32 = 0x3FF;
pub const PWRSAV: u32 = 1 << 12;
pub const WIDBUS: u32 = 0b11 << 14;
pub const WIDE_4: u32 = 1 << 14;
pub const WIDE_8: u32 = 2 << 14;
pub const NEGEDGE: u32 = 1 << 16;
pub const HWFC_EN: u32 = 1 << 17;
pub const DDR: u32 = 1 << 18;
pub const BUSSPEED: u32 = 1 << 19;
pub const SELCLKRX: u32 = 0b11 << 20;

// SDMMC_CMDR, section 31.10.4.
pub const CMDINDEX: u32 = 0x3F;
pub const CMDTRANS: u32 = 1 << 6;
pub const CMDSTOP: u32 = 1 << 7;
pub const WAITRESP: u32 = 0b11 << 8;
pub const SHORT: u32 = 0b01 << 8;
pub const SHORT_NO_CRC: u32 = 0b10 << 8;
pub const LONG: u32 = 0b11 << 8;
pub const WAITINT: u32 = 1 << 10;
pub const WAITPEND: u32 = 1 << 11;
pub const CPSMEN: u32 = 1 << 12;
pub const DTHOLD: u32 = 1 << 13;
pub const BOOTMODE: u32 = 1 << 14;
pub const BOOTEN: u32 = 1 << 15;
pub const CMDSUSPEND: u32 = 1 << 16;

// SDMMC_DCTRL, section 31.10.9.
pub const DTEN: u32 = 1 << 0;
pub const DTDIR: u32 = 1 << 1;
pub const DTMODE: u32 = 0b11 << 2;
pub const MULTIBYTE: u32 = 0b01 << 2;
pub const STREAM: u32 = 0b10 << 2;
pub const DBLOCKSIZE: u32 = 0xF << 4;
/// The transfer ends with a STOP_TRANSMISSION command.
pub const STOPPED: u32 = 0b11 << 2;
pub const RWSTART: u32 = 1 << 8;
pub const RWSTOP: u32 = 1 << 9;
pub const RWMOD: u32 = 1 << 10;
pub const SDIOEN: u32 = 1 << 11;
pub const BOOTACKEN: u32 = 1 << 12;
pub const FIFORST: u32 = 1 << 13;

// SDMMC_STAR, section 31.10.11. SDMMC_ICR has the static ones, and SDMMC_MASKR
// those that request the interrupt, at the same places.
pub const CCRCFAIL: u32 = 1 << 0;
pub const DCRCFAIL: u32 = 1 << 1;
pub const CTIMEOUT: u32 = 1 << 2;
pub const DTIMEOUT: u32 = 1 << 3;
pub const TXUNDERR: u32 = 1 << 4;
pub const RXOVERR: u32 = 1 << 5;
pub const CMDREND: u32 = 1 << 6;
pub const CMDSENT: u32 = 1 << 7;
pub const DATAEND: u32 = 1 << 8;
pub const DHOLD: u32 = 1 << 9;
pub const DBCKEND: u32 = 1 << 10;
pub const DABORT: u32 = 1 << 11;
pub const DPSMACT: u32 = 1 << 12;
pub const CPSMACT: u32 = 1 << 13;
pub const TXFIFOHE: u32 = 1 << 14;
pub const RXFIFOHF: u32 = 1 << 15;
pub const TXFIFOF: u32 = 1 << 16;
pub const RXFIFOF: u32 = 1 << 17;
pub const TXFIFOE: u32 = 1 << 18;
pub const RXFIFOE: u32 = 1 << 19;
pub const BUSYD0: u32 = 1 << 20;
pub const BUSYD0END: u32 = 1 << 21;
pub const SDIOIT: u32 = 1 << 22;
pub const IDMATE: u32 = 1 << 27;
pub const IDMABTC: u32 = 1 << 28;
/// The bits of SDMMC_ICR: 28 to 21 and 11 to 0.
const STATIC: u32 = 0x1FE0_0FFF;
/// The bits of SDMMC_MASKR, section 31.10.13: without IDMATE, the hardware
/// status flags, and TXFIFOF.
const MASK: u32 = 0x17E6_CFFF;

// SDMMC_IDMACTRLR, section 31.10.15.
pub const IDMAEN: u32 = 1 << 0;
pub const IDMABMODE: u32 = 1 << 1;
/// IDMABNDT of SDMMC_IDMABSIZER, for the linked list.
const IDMABNDT: u32 = 0xFFF << 5;

// SDMMC_IDMALAR, section 31.10.18.
pub const ULA: u32 = 1 << 31;
pub const ULS: u32 = 1 << 30;
pub const ABR: u32 = 1 << 29;
pub const IDMALA: u32 = 0xFFFC;

/// The size of the FIFO in words.
const FIFO: usize = 16;

/// The cycles of SDMMC_CK for which the interface is still disabled after its
/// power-on.
const DISABLED: u32 = 74;

/// The signals that the model has.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("CK", Direction::Out),
    ("CMD", Direction::Both),
    ("D0", Direction::Both),
    ("D1", Direction::Both),
    ("D2", Direction::Both),
    ("D3", Direction::Both),
    ("D4", Direction::Both),
    ("D5", Direction::Both),
    ("D6", Direction::Both),
    ("D7", Direction::Both),
];

/// One of the registers, whose reset values are all 0.
const fn register(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers, with the reset values of section 31.10.
pub const REGISTERS: &[ModelledRegister] = &[
    register("POWER", reg::POWER),
    register("CLKCR", reg::CLKCR),
    register("ARGR", reg::ARGR),
    register("CMDR", reg::CMDR),
    register("RESPCMDR", reg::RESPCMDR),
    register("RESP1R", reg::RESP1R),
    register("RESP2R", reg::RESP2R),
    register("RESP3R", reg::RESP3R),
    register("RESP4R", reg::RESP4R),
    register("DTIMER", reg::DTIMER),
    register("DLENR", reg::DLENR),
    register("DCTRL", reg::DCTRL),
    register("DCNTR", reg::DCNTR),
    register("STAR", reg::STAR),
    register("ICR", reg::ICR),
    register("MASKR", reg::MASKR),
    register("IDMACTRLR", reg::IDMACTRLR),
    register("IDMABSIZER", reg::IDMABSIZER),
    register("IDMABASER", reg::IDMABASER),
    register("IDMALAR", reg::IDMALAR),
    register("IDMABAR", reg::IDMABAR),
    register("FIFOR0", reg::FIFOR),
    register("FIFOR1", reg::FIFOR + 0x04),
    register("FIFOR2", reg::FIFOR + 0x08),
    register("FIFOR3", reg::FIFOR + 0x0C),
    register("FIFOR4", reg::FIFOR + 0x10),
    register("FIFOR5", reg::FIFOR + 0x14),
    register("FIFOR6", reg::FIFOR + 0x18),
    register("FIFOR7", reg::FIFOR + 0x1C),
    register("FIFOR8", reg::FIFOR + 0x20),
    register("FIFOR9", reg::FIFOR + 0x24),
    register("FIFOR10", reg::FIFOR + 0x28),
    register("FIFOR11", reg::FIFOR + 0x2C),
    register("FIFOR12", reg::FIFOR + 0x30),
    register("FIFOR13", reg::FIFOR + 0x34),
    register("FIFOR14", reg::FIFOR + 0x38),
    register("FIFOR15", reg::FIFOR + 0x3C),
];

/// Add an SDMMC, with its signals.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("an SDMMC has one interrupt") };
    let clk = cx.signal(&format!("{name}_CK"));
    let delay = late::Shared::default();
    let mut line = |signal: &str| {
        let signal = format!("{name}_{signal}");
        let output = cx.signal(&signal);
        Line {
            driver: late::add(cx.sim, &signal, output, &delay),
            input: cx.signal(&input_signal(&signal)),
        }
    };
    let pins = Pins {
        cmd: line("CMD"),
        data: ["D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7"].map(&mut line),
        ck: cx.sim.driver_add(clk, INTERNAL),
        ck_out: clk,
        delay,
    };
    let regs = Regs {
        index: instance_index(name),
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        source: gtzc::securable(name).expect("the TZSC has an SDMMC"),
        told: Hold::Idle,
        irq,
        pins,
        power: 0,
        clkcr: 0,
        argr: 0,
        cmdr: 0,
        response: (0, [0; 4]),
        dtimer: 0,
        dlenr: 0,
        dctrl: 0,
        dcount: 0,
        flags: 0,
        maskr: 0,
        idmactrlr: 0,
        idmabsizer: 0,
        idmabaser: 0,
        idmalar: 0,
        idmabar: 0,
        fifo: VecDeque::new(),
        overread: 0,
        command: None,
        data: None,
        is_over: false,
        is_aborted: false,
        is_busy: false,
        is_stalled: false,
        is_paused: false,
        is_held: false,
        period: Period::Open,
        idma: None,
        wanted: Outputs::RELEASED,
        outputs: Outputs::RELEASED,
        sampled: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(name, description.base, last, Async::new(regs, bus::behaviour));
}

/// A line that goes both ways: the driver, whose changes come late, and the
/// signal that reads it.
#[derive(Clone, Copy)]
struct Line {
    driver: DriverId,
    input: NetId,
}

#[derive(Clone)]
struct Pins {
    ck: DriverId,
    /// What SDMMC_CK's driver drives.
    ck_out: NetId,
    cmd: Line,
    data: [Line; 8],
    delay: late::Shared,
}

/// What the interface drives CMD and the data lines to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Outputs {
    cmd: Drive,
    data: [Drive; 8],
}

impl Outputs {
    const RELEASED: Outputs = Outputs::all(Drive::HighZ);

    const fn all(drive: Drive) -> Outputs {
        Outputs { cmd: drive, data: [drive; 8] }
    }
}

/// A command as the command path has it.
#[derive(Clone, Copy, Debug)]
struct Command {
    cmdr: u32,
    argument: u32,
}

/// What the data path is active for.
#[derive(Clone, Copy, Debug)]
enum Work {
    /// A transfer in blocks of so many bytes, from the card or to it, started
    /// by DTEN or by a command.
    Transfer { receives: bool, block: u32, by_dten: bool },
    /// The busy signal after a response, which ended `waited` cycles before.
    Busy { waited: u64 },
}

#[derive(Clone)]
pub struct Regs {
    /// Which of the SDMMCs it is, from 0.
    index: usize,
    base: u32,
    names: Names,
    gate: Gate,
    /// Its place in the GTZC.
    source: Source,
    /// What the gate was last told.
    told: Hold,
    irq: u32,
    pins: Pins,
    power: u32,
    clkcr: u32,
    argr: u32,
    cmdr: u32,
    /// SDMMC_RESPCMDR and SDMMC_RESP1R to SDMMC_RESP4R.
    response: (u32, [u32; 4]),
    dtimer: u32,
    dlenr: u32,
    dctrl: u32,
    dcount: u32,
    /// The static flags.
    flags: u32,
    maskr: u32,
    idmactrlr: u32,
    idmabsizer: u32,
    idmabaser: u32,
    idmalar: u32,
    idmabar: u32,
    fifo: VecDeque<u32>,
    /// The words that were read before they came.
    overread: u32,
    /// What the command path is active for.
    command: Option<Command>,
    data: Option<Work>,
    /// The transfer has ended early, and moves no more data.
    is_over: bool,
    /// The command path has signalled an abort. Without a transfer it means
    /// nothing, and the next one clears it.
    is_aborted: bool,
    /// The card is busy after a response.
    is_busy: bool,
    /// The data path cannot go on, and SDMMC_CK stops for that.
    is_stalled: bool,
    /// SDMMC_CK is stopped for a Read Wait.
    is_paused: bool,
    /// The transfer goes no further than what is in the FIFO.
    is_held: bool,
    /// The interrupt period of an SDIO card.
    period: Period,
    idma: Option<Idma>,
    /// What the paths want on the lines, and what is driven.
    wanted: Outputs,
    outputs: Outputs,
    /// The lines sampled at the last edge: CMD, and D0 to D7 above it.
    sampled: u32,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The fault of a reserved bit.
const RESERVED: &str = "a reserved bit of an SDMMC register";

/// The value of the bits `field` of a register at `value`.
fn field(value: u32, field: u32) -> u32 {
    (value & field) >> field.trailing_zeros()
}

/// The first of `features` that `value` has, as a fault.
fn features_check(value: u32, features: &[(u32, &'static str)]) -> Result<(), PeripheralFault> {
    match features.iter().find(|feature| value & feature.0 != 0) {
        Some(&(_, what)) => refused(what),
        None => Ok(()),
    }
}

impl Regs {
    fn is_on(&self) -> bool {
        self.power == POWER_ON
    }

    /// Whether the command path or the data path is active.
    fn is_active(&self) -> bool {
        self.command.is_some() || self.data.is_some()
    }

    /// The data lines that are in use.
    fn lines(&self) -> usize {
        match self.clkcr & WIDBUS {
            0 => 1,
            WIDE_4 => 4,
            _ => 8,
        }
    }

    fn has_idma(&self) -> bool {
        self.idmactrlr & IDMAEN != 0
    }

    // ---- the flags ----

    fn star(&self) -> u32 {
        let is = |is: bool, flag: u32| if is { flag } else { 0 };
        let words = self.fifo.len();
        let (receives, sends) = match self.data {
            Some(Work::Transfer { receives, .. }) => (receives, !receives),
            _ => (false, false),
        };
        self.flags
            | is(self.command.is_some(), CPSMACT)
            | is(self.data.is_some(), DPSMACT)
            | is(self.is_busy, BUSYD0)
            // Tables 288 and 289.
            | is(sends && words == FIFO, TXFIFOF)
            | is(sends && words == 0, TXFIFOE)
            | is(sends && words <= FIFO / 2, TXFIFOHE)
            | is(receives && words == FIFO, RXFIFOF)
            | is(receives && words == 0, RXFIFOE)
            | is(receives && words >= FIFO / 2, RXFIFOHF)
    }

    /// Tell the gate whether the interface is at work.
    fn note(&mut self, cx: &mut BusCx) {
        let hold = if self.is_active() { Hold::Working(BY) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    // ---- the transfers ----

    /// Have the data path become active for the transfer that SDMMC_DCTRL and
    /// SDMMC_DLENR have, which is one with data.
    fn transfer_start(&mut self, by_dten: bool) -> Result<(), PeripheralFault> {
        if self.data.is_some() {
            return undefined("a data transfer of an SDMMC while its data path is active");
        }
        let mode = self.dctrl & DTMODE;
        let block = match (mode, field(self.dctrl, DBLOCKSIZE)) {
            (STREAM, _) => return refused("the stream mode of an SDMMC (SDMMC_DCTRL DTMODE)"),
            (DTMODE, _) if by_dten => {
                return undefined(
                    "a transfer that ends with a command (SDMMC_DCTRL DTMODE) started by DTEN",
                );
            }
            // Section 31.10.8: "For an SDMMC multibyte transfer the value in
            // the data length register must be between 1 and 512."
            (MULTIBYTE, _) if self.dlenr > 512 => {
                return undefined("an SDIO multibyte transfer of more than 512 bytes");
            }
            (MULTIBYTE, _) => self.dlenr,
            (_, 0xF) => return undefined("the reserved block length of SDMMC_DCTRL's DBLOCKSIZE"),
            (_, size) => 1 << size,
        };
        // Section 31.10.9: "the transfered data is truncated at a multiple of
        // DBLOCKSIZE."
        self.dcount = self.dlenr - self.dlenr % block;
        if self.dcount == 0 {
            return undefined("a data transfer of an SDMMC of less than a block");
        }
        let receives = self.dctrl & DTDIR != 0;
        if self.has_idma() {
            let is_list = self.idmactrlr & IDMABMODE != 0;
            if is_list && self.idmabsizer == 0 {
                return undefined("a buffer without a size for an SDMMC's IDMA (IDMABNDT)");
            }
            let buffer = is_list.then_some(self.idmabsizer);
            self.idma = Some(Idma::new(self.idmabaser, self.dcount, buffer));
        }
        if by_dten {
            self.period = Period::Closed;
        }
        self.data_start(Work::Transfer { receives, block, by_dten });
        Ok(())
    }

    fn data_start(&mut self, work: Work) {
        self.data = Some(work);
        self.is_over = false;
        self.is_aborted = false;
    }

    /// Set a flag that says how the transfer went. An error of the IDMA shows
    /// with the first one after it.
    fn transfer_flag(&mut self, flag: u32) {
        self.flags |= flag;
        if self.idma.as_mut().is_some_and(Idma::error_take) {
            self.flags |= IDMATE;
        }
    }

    /// Whether SDMMC_CK stops while the FIFO cannot follow.
    fn has_flow_control(&self) -> bool {
        self.clkcr & HWFC_EN != 0
    }

    /// The data path is idle again, which sets `flag`.
    ///
    /// Section 31.10.9: DTEN "is cleared by hardware when data transfer
    /// completes", and FIFORST "when DPSM gets inactive".
    fn data_end(&mut self, flag: u32) {
        self.transfer_flag(flag);
        let is_transfer = matches!(self.data, Some(Work::Transfer { .. }));
        if is_transfer && self.dcount > 0 && flag != DHOLD {
            self.period = Period::AFTER_LAST;
        }
        self.data = None;
        self.is_aborted = false;
        self.is_stalled = false;
        self.idma = None;
        self.fifo_reset();
        self.dctrl &= !(DTEN | FIFORST);
    }

    /// Whether the data path may not begin another block.
    fn is_holding(&self) -> bool {
        self.cmdr & DTHOLD != 0
    }

    /// Whether the stalled transfer may go on: section 31.7, "until the
    /// transmit FIFO is half full or all data according DATALENGTH has been
    /// stored, or until the receive FIFO is half empty".
    fn may_go_on(&self) -> bool {
        match self.data {
            // "On an IDMA linked list transfer error, the hardware flow control
            // is disabled."
            _ if self.has_failed() => true,
            Some(Work::Transfer { receives: true, .. }) => self.fifo.len() <= FIFO / 2,
            _ if self.dctrl & FIFORST != 0 => true,
            _ => {
                let left = self.dcount.div_ceil(4) as usize;
                self.fifo.len() >= left.min(FIFO / 2)
            }
        }
    }

    // ---- registers ----

    fn power_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(DIRPOL | VSWITCH | PWRCTRL) != 0 {
            return refused(RESERVED);
        }
        features_check(
            value,
            &[
                (VSWITCH, "the voltage switch of an SDMMC (SDMMC_POWER VSWITCH and VSWITCHEN)"),
                (DIRPOL, "the direction signals of an SDMMC (SDMMC_POWER DIRPOL)"),
            ],
        )?;
        let state = value & PWRCTRL;
        // Section 31.10.1: "When written 01, PWRCTRL value does not change",
        // and from 11 "any further write is ignored".
        if self.is_on() || state == 0b01 {
            return Ok(());
        }
        let level = match state {
            POWER_ON => {
                if self.clkcr & CLKDIV == 0 {
                    return refused(UNDIVIDED);
                }
                Drive::HighZ
            }
            POWER_CYCLE => Drive::Low,
            // Written 0, unlike after a reset.
            _ => Drive::High,
        };
        self.power = state;
        let ck = if level == Drive::High { Drive::High } else { Drive::Low };
        cx.drive(self.pins.ck, ck);
        self.outputs_drive(Outputs::all(level), cx);
        Ok(())
    }

    /// Drive CMD and the data lines to `outputs` from now on.
    fn outputs_drive(&mut self, outputs: Outputs, cx: &mut BusCx) {
        self.wanted = outputs;
        self.outputs = outputs;
        cx.drive(self.pins.cmd.driver, outputs.cmd);
        for (line, drive) in self.pins.data.iter().zip(outputs.data) {
            cx.drive(line.driver, drive);
        }
    }

    fn clkcr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        const BITS: u32 = SELCLKRX | BUSSPEED | DDR | HWFC_EN | NEGEDGE | WIDBUS | PWRSAV | CLKDIV;
        if value & !BITS != 0 || value & WIDBUS == WIDBUS {
            return refused(RESERVED);
        }
        if value != self.clkcr && self.is_active() {
            return undefined("a change of SDMMC_CLKCR while CPSMACT or DPSMACT is set");
        }
        features_check(
            value,
            &[
                (DDR, "the double data rate of an SDMMC (SDMMC_CLKCR DDR)"),
                (BUSSPEED, "the bus speed modes of an SDMMC (SDMMC_CLKCR BUSSPEED)"),
                (SELCLKRX, "a receive clock of an SDMMC other than its own (SDMMC_CLKCR SELCLKRX)"),
            ],
        )?;
        if self.is_on() && value & CLKDIV == 0 {
            return refused(UNDIVIDED);
        }
        self.clkcr = value;
        Ok(())
    }

    fn cmdr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(CMDSUSPEND | 0xFFFF) != 0 {
            return refused(RESERVED);
        }
        if self.command.is_some() {
            // The bits "can only be written by firmware when CPSM is disabled",
            // but for DTHOLD.
            if (value ^ self.cmdr) & !DTHOLD != 0 {
                return undefined("a write of SDMMC_CMDR while CPSMEN is set");
            }
            self.cmdr = value;
            return Ok(());
        }
        features_check(
            value,
            &[
                (BOOTEN | BOOTMODE, "the boot mode of an SDMMC (SDMMC_CMDR BOOTEN and BOOTMODE)"),
                (WAITPEND, "a command of an SDMMC that waits for data (SDMMC_CMDR WAITPEND)"),
                (WAITINT, "the interrupt mode of an SDMMC (SDMMC_CMDR WAITINT)"),
            ],
        )?;
        self.cmdr = value;
        if value & CPSMEN == 0 {
            return Ok(());
        }
        if self.is_paused {
            // "During Read Wait with SDMMC_CK stopped no command is sent and
            // CPSMEN is kept 0."
            self.cmdr &= !CPSMEN;
            return Ok(());
        }
        if !self.is_on() {
            return undefined("a command of an SDMMC that is not on (SDMMC_POWER PWRCTRL)");
        }
        if value & CMDTRANS != 0 {
            // Section 31.10.8: "when requested by a CPSMEN and CMDTRANS = 1
            // also no command is transfered. DTEN and CPSMEN are cleared to 0."
            if self.dlenr == 0 {
                self.cmdr &= !CPSMEN;
                return Ok(());
            }
            if self.dctrl & DTDIR == 0 && value & WAITRESP == 0 {
                return undefined("an SDMMC's command with data to the card and no response");
            }
        }
        // Section 31.10.4 has "When DTEN = 1, no command is transfered" too.
        // ST's SD_FindSCR, SD_SendSDStatus and others of its HAL set DTEN and
        // then send the command that the data answers, so the model goes by
        // those.
        self.command = Some(Command { cmdr: value, argument: self.argr });
        Ok(())
    }

    fn dctrl_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !0x3FFF != 0 {
            return refused(RESERVED);
        }
        const READ_WAIT: u32 = RWSTART | RWSTOP;
        if value & BOOTACKEN != 0 {
            return refused("the boot acknowledgment of an SDMMC (SDMMC_DCTRL BOOTACKEN)");
        }
        if self.data.is_some() {
            if (value ^ self.dctrl) & !(FIFORST | READ_WAIT) != 0 {
                return undefined("a change of SDMMC_DCTRL while DPSMACT is set");
            }
            self.dctrl = self.dctrl & !READ_WAIT | value & READ_WAIT;
            if value & RWSTOP != 0 {
                self.is_paused = false;
            }
            if !self.has_idma() {
                self.dctrl |= value & FIFORST;
                if value & FIFORST != 0 {
                    self.fifo_reset();
                }
            }
            return Ok(());
        }
        // FIFORST "can only be written by firmware when IDMAEN = 0 and DPSM is
        // active".
        self.dctrl = value & !FIFORST;
        if value & DTEN == 0 {
            return Ok(());
        }
        if !self.is_on() {
            return undefined("a transfer of an SDMMC that is not on (SDMMC_POWER PWRCTRL)");
        }
        if self.dlenr == 0 {
            self.dctrl &= !DTEN;
            return Ok(());
        }
        self.transfer_start(true)
    }

    fn fifo_reset(&mut self) {
        self.fifo.clear();
        self.overread = 0;
    }

    fn fifo_check(&self, receives: bool) -> Result<(), PeripheralFault> {
        if self.has_idma() {
            // Table 287.
            return undefined("an access to the FIFO of an SDMMC with IDMAEN set");
        }
        match self.data {
            Some(Work::Transfer { receives: is, .. }) if is == receives => Ok(()),
            _ => undefined(
                "an access to the FIFO of an SDMMC without a transfer in its direction (DPSMACT)",
            ),
        }
    }

    fn fifo_read(&mut self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.fifo_check(true)?;
        match self.fifo.pop_front() {
            Some(word) => {
                cx.wake();
                Ok(word)
            }
            None => {
                self.overread += 1;
                cx.report(Finding::undefined_register(cx.time(), "SDMMC_FIFOR with an empty FIFO"));
                Ok(0)
            }
        }
    }

    fn fifo_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        self.fifo_check(false)?;
        if self.fifo.len() == FIFO {
            return undefined("a write to the full FIFO of an SDMMC");
        }
        self.fifo.push_back(value);
        Ok(())
    }

    /// Take a write to a register of the data path or the IDMA, which "can only
    /// be written by firmware when DPSM is inactive".
    fn data_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let (register, bits) = match offset {
            reg::DTIMER => (&mut self.dtimer, u32::MAX),
            reg::DLENR => (&mut self.dlenr, 0x1FF_FFFF),
            reg::IDMACTRLR => (&mut self.idmactrlr, IDMABMODE | IDMAEN),
            reg::IDMABSIZER => (&mut self.idmabsizer, IDMABNDT),
            reg::IDMALAR => (&mut self.idmalar, ULA | ULS | ABR | IDMALA),
            reg::IDMABAR => (&mut self.idmabar, !0b11),
            _ => (&mut self.idmabaser, !0b11),
        };
        if value & !bits != 0 {
            return refused(RESERVED);
        }
        let is_changed = std::mem::replace(register, value) != value;
        if is_changed && self.data.is_some() {
            return undefined("a change of an SDMMC's transfer while DPSMACT is set");
        }
        Ok(())
    }

    /// The offset of the register that an access is to.
    fn target(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("an SDMMC with its clock disabled in RCC");
        }
        if size != Size::Word {
            // Section 31.10: they "trigger an AHB bus error".
            return Err(PeripheralFault::BadDataAddress { addr });
        }
        Ok(addr - self.base)
    }
}

const UNDIVIDED: &str = "an SDMMC_CK at the frequency of the kernel clock (SDMMC_CLKCR CLKDIV 0)";

const FIFO_LAST: u32 = reg::FIFOR + 4 * (FIFO as u32 - 1);

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = self.target(addr, size, cx)?;
        Ok(match offset {
            reg::POWER => self.power,
            reg::CLKCR => self.clkcr,
            reg::ARGR => self.argr,
            reg::CMDR => self.cmdr,
            reg::RESPCMDR => self.response.0,
            reg::RESP1R..=reg::RESP4R => self.response.1[(offset - reg::RESP1R) as usize / 4],
            reg::DTIMER => self.dtimer,
            reg::DLENR => self.dlenr,
            reg::DCTRL => self.dctrl,
            reg::DCNTR => self.dcount,
            reg::STAR => self.star(),
            // Write-only.
            reg::ICR => 0,
            reg::MASKR => self.maskr,
            reg::IDMACTRLR => self.idmactrlr,
            reg::IDMABSIZER => self.idmabsizer,
            reg::IDMABASER => self.idmabaser,
            reg::IDMALAR => self.idmalar,
            reg::IDMABAR => self.idmabar,
            reg::FIFOR..=FIFO_LAST => self.fifo_read(cx)?,
            _ => return Err(self.names.no_model(offset)),
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.gate.kernel_check(cx)?;
        let offset = self.target(addr, size, cx)?;
        match offset {
            reg::POWER => self.power_write(value, cx)?,
            reg::CLKCR => self.clkcr_write(value)?,
            reg::ARGR if self.command.is_some() && value != self.argr => {
                return undefined("a write of SDMMC_ARGR while CPSMEN is set");
            }
            reg::ARGR => self.argr = value,
            reg::CMDR => self.cmdr_write(value)?,
            // Read-only.
            reg::RESPCMDR..=reg::RESP4R | reg::DCNTR | reg::STAR => {}
            reg::DCTRL => self.dctrl_write(value)?,
            reg::ICR if value & !STATIC != 0 => return refused(RESERVED),
            reg::ICR => self.flags &= !value,
            reg::MASKR if value & !MASK != 0 => return refused(RESERVED),
            reg::MASKR => self.maskr = value,
            reg::DTIMER
            | reg::DLENR
            | reg::IDMACTRLR
            | reg::IDMABSIZER
            | reg::IDMABASER
            | reg::IDMALAR
            | reg::IDMABAR => self.data_write(offset, value)?,
            reg::FIFOR..=FIFO_LAST => self.fifo_write(value)?,
            _ => return Err(self.names.no_model(offset)),
        }
        self.note(cx);
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        if self.star() & self.maskr != 0 { 1 << self.irq } else { 0 }
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        cx.shared_mut::<Shared>().u5.delay_blocks.sdmmcs[self.index].input = None;
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
