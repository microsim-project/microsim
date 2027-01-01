//! The flexible static memory controller of the STM32U575 and STM32U585: RM0456
//! rev 7 chapter 27.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]) on HCLK: the
//! registers are [`Regs`], and the function makes the accesses to the memories
//! on the pins. The 256 Mbytes from 0x6000_0000 are four banks of 64 Mbytes,
//! each with a chip select, a type of memory, a width and times of its own.
//! Those from 0x8000_0000 are for a NAND flash.
//!
//! The model has the asynchronous modes, 1, 2, A, B, C, D and the multiplexed
//! one, and the synchronous ones, multiplexed and not. An asynchronous access
//! has the phases of figures 121 to 133. Changes of the outputs are at the
//! edges of HCLK, without the few nanoseconds of tables 128 to 139 of DS13086
//! rev 10. Data that changes in the 15 ns before NOE rises, which is
//! tsu(Data_NOE) there, is a finding.
//!
//! A synchronous access is as in figures 59 and 60 of DS13086. Data and NWAIT
//! that change right before FMC_CLK rises, within tsu(DV-CLKH) and
//! tsu(NWAIT-CLKH), are a finding. The hold times after it are not checked, nor
//! the 80 MHz that FMC_CLK has at most.
//!
//! An access to the NAND flash is as in figure 139. NWAIT can extend it, and
//! hold NCE low after it until the memory is ready. The ECC takes what goes to
//! and comes from the data section, and edges and levels of INT request the
//! interrupt. Data that changes in the 10 ns before NOE rises is a finding.
//!
//! An access that is wider than the memory is split. A write goes into a FIFO
//! of 16 entries, unless WFDIS is set, and a read waits until that is empty.
//!
//! Where the documents disagree or leave something out, the model has it this
//! way:
//!
//! - BUSTURN is "BUSTURN HCLK" in the tables of the modes, and one more in the
//!   description of FMC_BTRx. The model goes by the latter, between two
//!   accesses to one bank. Between two banks it has one cycle.
//! - An example at DATAST has its phase a cycle longer, against the values
//!   before it. The model goes by those, as does the datasheet.
//! - With an address hold phase of a cycle, tables 132 and 134 of DS13086 rev
//!   10 have NE low for as long as without one. The model goes by figures 132
//!   and 133 of the manual.
//! - In a multiplexed write, NWE falls at the end of ADDSET, as in figure 133,
//!   and the address stays until the end of ADDHLD.
//! - An access starts at an edge of HCLK right after the one on the bus, if
//!   nothing is in its way, and a read is answered as its data is read.
//! - Between accesses NE, NOE, NWE, NL and NBL are high, D is at high
//!   impedance, and A keeps the last address.
//! - Figures 59 and 60 of DS13086 take the first data at the third edge of
//!   FMC_CLK after the one that has the address, for a DATLAT of 0. Figures 136
//!   and 137 of the manual have it one later. The model goes by the datasheet,
//!   which fits "the number of memory clock cycles (+2) to issue to the memory
//!   before reading/writing the first data".
//! - With an odd count of cycles in a period of FMC_CLK, its low phase is the
//!   longer one.
//! - CSCOUNT counts cycles of HCLK, as the description of FMC_PCSCNTR has it.
//!   Section 27.6.4 has cycles of FMC_CLK "for synchronous accesses". NE rises
//!   after the word with which the count is over, or before the next one. A
//!   word that takes longer by itself is not cut short.
//! - Each access of the bus is one of its own to the memory, also the beats of
//!   a burst of the GPDMA. It is aligned, so none crosses a page, and CPSIZE
//!   has nothing to split.
//! - In the multiplexed mode A0 to A15 are at a level nobody knows, and so is
//!   the half of D that a byte write leaves out.
//! - ALE and CLE are A17 and A16, and an access to the NAND flash leaves them
//!   as they are after it. NCE rises for a cycle between two, also between the
//!   parts of one.
//! - The data of a write to the NAND flash come a cycle sooner in table 141 of
//!   DS13086 than MEMHIZ + 1 after NCE, as figure 139 has it, which is what the
//!   model goes by. Likewise NWE and NOE fall MEMSET + 1 after NCE, which the
//!   tables have as "max 3 × tHCLK" for a MEMSET of 1.
//! - TAR and TCLR add to the address setup of a read with which ALE or CLE
//!   falls, as their formulas have it.
//! - INT sets the flags of FMC_SR whatever their enables are, and ILS for as
//!   long as it is high.
// TODO: measure these on hardware.
//!
//! Not modelled, and a fault:
//!
//! - FMC_CLK at the frequency of HCLK (CLKDIV at 0)
//! - a NAND flash next to a memory on bank 1 or 2, as NCE is on the pads of NE1
//!   and NE2, and the manual does not say how they are told apart
//! - a byte read of a NAND flash of 16 bits with the ECC
//! - accesses to the registers that are narrower than a word.
//!
//! What the manual rules out is a fault too, such as a mode that does not fit
//! the type of the memory, a phase with a reserved length, and a byte write to
//! a NOR flash of 16 bits. Table 222 has that as not allowed, while section
//! 27.4.1 says that "Write transactions and Read transactions are allowed". So
//! is changing the settings of a bank before its writes are through, and what
//! tables 239 to 242 do not have for a synchronous access, such as EXTMOD. So
//! are reading FMC_ECCR with writes in the FIFO, and after more bytes than
//! ECCPS has.
//!
//! Of the errata in ES0499 rev 12, a synchronous read has the two dummy cycles
//! of section 2.5.1, and a write that section 2.5.3 is about is a finding on
//! revision X. So is a read of a NAND flash that waits while that is busy, with
//! the times of section 2.5.2.
//!
//! By section 27.2 MBKEN, FMCEN, WREN and PBKEN "can be changed on-the-fly".
//! The manual does not say what becomes of the writes in the FIFO. Here they go
//! on as they were taken. FMCEN with CCLKEN is a fault then, as FMC_CLK would
//! stop under them, and so is ECCEN with data for the NAND flash, as its ECC
//! would be of a part of them.
// TODO: measure this on hardware.
//!
//! The section has firmware clear FMCEN before it changes more. The model takes
//! the changes without it too, as ST's HAL_SRAM_Init makes them so for a second
//! bank.

use std::collections::VecDeque;

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{DriverId, Electrical, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::gate::{Gate, Hold};
use crate::u5::Line;
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

mod access;
mod nand;

use access::{Access, Asynchronous, Burst, Manner, Mode, behaviour};
use nand::Nand;

/// The electrical characteristics of the drivers on nets inside the chip.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// Those of bank 1. The ones of the next banks follow 8 bytes apart.
pub mod reg {
    pub const BCR1: u32 = 0x000;
    pub const BTR1: u32 = 0x004;
    pub const PCSCNTR: u32 = 0x020;
    pub const PCR: u32 = 0x080;
    pub const SR: u32 = 0x084;
    pub const PMEM: u32 = 0x088;
    pub const PATT: u32 = 0x08C;
    pub const ECCR: u32 = 0x094;
    pub const BWTR1: u32 = 0x104;
}

// FMC_BCRx, section 27.6.6.
pub const MBKEN: u32 = 1 << 0;
pub const MUXEN: u32 = 1 << 1;
pub const MTYP: u32 = 0b11 << 2;
pub const MWID: u32 = 0b11 << 4;
pub const FACCEN: u32 = 1 << 6;
/// "Reserved, must be kept at reset value", which is 1.
const BIT_7: u32 = 1 << 7;
pub const BURSTEN: u32 = 1 << 8;
pub const WAITPOL: u32 = 1 << 9;
pub const WAITCFG: u32 = 1 << 11;
pub const WREN: u32 = 1 << 12;
pub const WAITEN: u32 = 1 << 13;
pub const EXTMOD: u32 = 1 << 14;
pub const ASYNCWAIT: u32 = 1 << 15;
pub const CPSIZE: u32 = 0b111 << 16;
pub const CBURSTRW: u32 = 1 << 19;
pub const CCLKEN: u32 = 1 << 20;
pub const WFDIS: u32 = 1 << 21;
pub const NBLSET: u32 = 0b11 << 22;
pub const FMCEN: u32 = 1 << 31;
const BCR: u32 = MBKEN
    | MUXEN
    | MTYP
    | MWID
    | FACCEN
    | BIT_7
    | BURSTEN
    | WAITPOL
    | WAITCFG
    | WREN
    | WAITEN
    | EXTMOD
    | ASYNCWAIT
    | CPSIZE
    | CBURSTRW
    | CCLKEN
    | WFDIS
    | NBLSET
    | FMCEN;

// FMC_BTRx and FMC_BWTRx.
pub const ADDSET: u32 = 0xF;
pub const ADDHLD: u32 = 0xF << 4;
pub const DATAST: u32 = 0xFF << 8;
pub const BUSTURN: u32 = 0xF << 16;
pub const CLKDIV: u32 = 0xF << 20;
pub const DATLAT: u32 = 0xF << 24;
pub const ACCMOD: u32 = 0b11 << 28;
pub const DATAHLD: u32 = 0b11 << 30;
/// "Reserved, must be kept at reset value" in FMC_BWTRx, where that is 1.
/// FMC_BTRx has DATLAT and CLKDIV there, for the synchronous modes.
const BWTR_RESERVED: u32 = 0xFF << 20;

// FMC_PCSCNTR.
pub const CSCOUNT: u32 = 0xFFFF;
/// CNTB1EN. Those of the next banks follow.
pub const CNTB1EN: u32 = 1 << 16;
const PCSCNTR: u32 = CSCOUNT | 0xF << 16;

// The values of MTYP.
pub const SRAM: u32 = 0;
pub const PSRAM: u32 = 1;
pub const NOR: u32 = 2;

/// The banks for NOR flash, PSRAM and SRAM, and the one for NAND flash: figure
/// 120.
pub const WINDOW: u32 = 0x6000_0000;
const NAND_WINDOW: u32 = 0x8000_0000;
const WINDOW_SIZE: u32 = 0x1000_0000;
/// Table 213: bits 27 and 26 of the address select one of the four.
pub const BANK_SIZE: u32 = 0x400_0000;

/// The index of the NAND flash's bank, after those of the four.
const NAND: usize = 4;

/// How many writes the FIFO has room for: section 27.2 has a "Write FIFO with
/// 16 x32-bit depth".
const FIFO: usize = 16;

/// What the findings name.
const BY: &str = "the FSMC";

/// The signals that the model has. AD0 to AD15 are D0 to D15, CLE and ALE are
/// A16 and A17, and NCE is NE1 and NE2.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("A0", Direction::Out),
    ("A1", Direction::Out),
    ("A2", Direction::Out),
    ("A3", Direction::Out),
    ("A4", Direction::Out),
    ("A5", Direction::Out),
    ("A6", Direction::Out),
    ("A7", Direction::Out),
    ("A8", Direction::Out),
    ("A9", Direction::Out),
    ("A10", Direction::Out),
    ("A11", Direction::Out),
    ("A12", Direction::Out),
    ("A13", Direction::Out),
    ("A14", Direction::Out),
    ("A15", Direction::Out),
    ("A16", Direction::Out),
    ("A17", Direction::Out),
    ("A18", Direction::Out),
    ("A19", Direction::Out),
    ("A20", Direction::Out),
    ("A21", Direction::Out),
    ("A22", Direction::Out),
    ("A23", Direction::Out),
    ("A24", Direction::Out),
    ("A25", Direction::Out),
    ("D0", Direction::Both),
    ("D1", Direction::Both),
    ("D2", Direction::Both),
    ("D3", Direction::Both),
    ("D4", Direction::Both),
    ("D5", Direction::Both),
    ("D6", Direction::Both),
    ("D7", Direction::Both),
    ("D8", Direction::Both),
    ("D9", Direction::Both),
    ("D10", Direction::Both),
    ("D11", Direction::Both),
    ("D12", Direction::Both),
    ("D13", Direction::Both),
    ("D14", Direction::Both),
    ("D15", Direction::Both),
    ("NE1", Direction::Out),
    ("NE2", Direction::Out),
    ("NE3", Direction::Out),
    ("NE4", Direction::Out),
    ("NOE", Direction::Out),
    ("NWE", Direction::Out),
    ("NL", Direction::Out),
    ("NBL0", Direction::Out),
    ("NBL1", Direction::Out),
    ("CLK", Direction::Out),
    ("NWAIT", Direction::In),
    ("INT", Direction::In),
];

const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(reset) }
}

/// The registers, with the reset values of sections 27.6.6 and 27.7.7.
pub const REGISTERS: &[ModelledRegister] = &[
    register("BCR1", reg::BCR1, BCR_RESET[0]),
    register("BTR1", reg::BTR1, TIMES_RESET),
    register("BCR2", reg::BCR1 + 8, BCR_RESET[1]),
    register("BTR2", reg::BTR1 + 8, TIMES_RESET),
    register("BCR3", reg::BCR1 + 16, BCR_RESET[2]),
    register("BTR3", reg::BTR1 + 16, TIMES_RESET),
    register("BCR4", reg::BCR1 + 24, BCR_RESET[3]),
    register("BTR4", reg::BTR1 + 24, TIMES_RESET),
    register("PCSCNTR", reg::PCSCNTR, 0),
    register("PCR", reg::PCR, nand::PCR_RESET),
    register("SR", reg::SR, nand::FEMPT),
    register("PMEM", reg::PMEM, nand::SPACE_RESET),
    register("PATT", reg::PATT, nand::SPACE_RESET),
    register("ECCR", reg::ECCR, 0),
    register("BWTR1", reg::BWTR1, TIMES_RESET),
    register("BWTR2", reg::BWTR1 + 8, TIMES_RESET),
    register("BWTR3", reg::BWTR1 + 16, TIMES_RESET),
    register("BWTR4", reg::BWTR1 + 24, TIMES_RESET),
];

const BCR_RESET: [u32; 4] = [0x30DB, 0x30D2, 0x30D2, 0x30D2];
const TIMES_RESET: u32 = 0x0FFF_FFFF;

/// Add the FSMC, with its signals and the banks of the memories.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the FSMC has one interrupt") };
    let mut driver = |signal: &str| {
        let net = cx.signal(&format!("{name}_{signal}"));
        cx.sim.driver_add(net, INTERNAL)
    };
    let drivers = Drivers {
        address: std::array::from_fn(|bit| driver(&format!("A{bit}"))),
        data: std::array::from_fn(|bit| driver(&format!("D{bit}"))),
        ne: std::array::from_fn(|bank| driver(&format!("NE{}", bank + 1))),
        nbl: std::array::from_fn(|lane| driver(&format!("NBL{lane}"))),
        noe: driver("NOE"),
        nwe: driver("NWE"),
        nl: driver("NL"),
        clk: driver("CLK"),
    };
    let mut input = |signal: &str| cx.signal(&format!("{name}_{}", input_signal(signal)));
    let data_in = std::array::from_fn(|bit| input(&format!("D{bit}")));
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(name),
        told: Hold::Idle,
        drivers,
        data_in,
        nwait: cx.signal(&format!("{name}_NWAIT")),
        int: cx.signal(&format!("{name}_INT")),
        irq,
        bcr: BCR_RESET,
        btr: [TIMES_RESET; 4],
        bwtr: [TIMES_RESET; 4],
        pcscntr: 0,
        nand: Nand::new(),
        has_nand: false,
        has_bank: false,
        clock: None,
        fifo: VecDeque::new(),
        waiting: None,
        is_busy: false,
        drops_byte_bursts: cx.is_revision_of(Line::U585, &["W", "U"]),
        setups: if cx.shared.u5.line == Line::U595 { access::U595 } else { access::U585 },
        places: cx.is_revision_of(Line::U585, &["X"]).then(Places::default),
    };
    let last = description.base + description.size - 1;
    let id = cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
    for window in [WINDOW, NAND_WINDOW] {
        cx.builder.claim(id, window, window + (WINDOW_SIZE - 1));
    }
}

#[derive(Clone, Copy)]
struct Drivers {
    address: [DriverId; 26],
    data: [DriverId; 16],
    ne: [DriverId; 4],
    nbl: [DriverId; 2],
    noe: DriverId,
    nwe: DriverId,
    nl: DriverId,
    clk: DriverId,
}

/// FMC_CLK while it runs by itself.
#[derive(Clone, Copy, Debug)]
struct Clock {
    /// A cycle in which it falls, and its period in cycles.
    falls: u64,
    period: u64,
}

/// What was last written to each place of the FIFO, for ES0499 rev 12 section
/// 2.5.3.
#[derive(Clone, Debug, Default)]
struct Places {
    next: usize,
    /// The first of several writes to consecutive addresses.
    starts: [bool; FIFO],
    /// The end of the last write, if that was not a byte of the sequence.
    end: Option<u32>,
}

impl Places {
    /// Note a write. Returns whether it is a byte at the place of the first
    /// write of a burst.
    fn note(&mut self, addr: u32, bytes: usize) -> bool {
        let place = self.next;
        if self.end == Some(addr) {
            self.starts[(place + FIFO - 1) % FIFO] = true;
        }
        self.next = (place + 1) % FIFO;
        self.end = Some(addr + bytes as u32);
        std::mem::take(&mut self.starts[place]) && bytes == 1
    }
}

/// An access that the bus waits for.
#[derive(Clone)]
enum Waiting {
    Read(Access),
    /// A write that the FIFO has no room for.
    Write(Access),
    /// A write that is in the FIFO, until that is empty, as WFDIS has it.
    Written,
}

#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was last told.
    told: Hold,
    drivers: Drivers,
    /// The signals that read D0 to D15.
    data_in: [NetId; 16],
    nwait: NetId,
    int: NetId,
    irq: u32,
    bcr: [u32; 4],
    btr: [u32; 4],
    bwtr: [u32; 4],
    pcscntr: u32,
    nand: Nand,
    /// The NAND flash was accessed, and a memory on bank 1 or 2.
    has_nand: bool,
    has_bank: bool,
    /// FMC_CLK, as CCLKEN has it run.
    clock: Option<Clock>,
    /// The writes that are not through yet. The first one is under way.
    fifo: VecDeque<Access>,
    waiting: Option<Waiting>,
    /// An access is on the pins.
    is_busy: bool,
    /// ES0499 rev 12 section 2.5.4, which has revisions W and U.
    drops_byte_bursts: bool,
    /// Revision X has section 2.5.3.
    places: Option<Places>,
    setups: access::Setups,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The value of the bits `field` of a register at `value`.
fn field(value: u32, field: u32) -> u32 {
    (value & field) >> field.trailing_zeros()
}

/// What a register is of a bank, which is the index.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Register {
    Control(usize),
    Times(usize),
    WriteTimes(usize),
}

impl Register {
    fn at(offset: u32) -> Option<Register> {
        let bank = (offset % 0x20 / 8) as usize;
        match (offset & !0x1F, offset % 8) {
            (0x000, 0) => Some(Register::Control(bank)),
            (0x000, 4) => Some(Register::Times(bank)),
            (0x100, 4) => Some(Register::WriteTimes(bank)),
            _ => None,
        }
    }
}

impl Regs {
    fn register(&mut self, register: Register) -> &mut u32 {
        match register {
            Register::Control(bank) => &mut self.bcr[bank],
            Register::Times(bank) => &mut self.btr[bank],
            Register::WriteTimes(bank) => &mut self.bwtr[bank],
        }
    }

    fn register_write(
        &mut self,
        register: Register,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let is_kept = match register {
            Register::Control(_) => value & !BCR == 0 && value & BIT_7 != 0,
            Register::Times(_) => true,
            // ST's HAL leaves these as they are after a reset.
            Register::WriteTimes(_) => value & BWTR_RESERVED == BWTR_RESERVED,
        };
        if !is_kept {
            return refused("changing a reserved bit in a register of the FSMC");
        }
        let changed = *self.register(register) ^ value;
        if changed == 0 {
            return Ok(());
        }
        // What may change on the fly does not reach the writes in the FIFO. But
        // FMCEN stops the clock that they may need.
        let on_the_fly = match register {
            Register::Control(0) if self.bcr[0] & CCLKEN != 0 => MBKEN | WREN,
            Register::Control(_) => MBKEN | WREN | FMCEN,
            _ => 0,
        };
        // Those that only BCR1 has are for all the banks.
        let (Register::Control(bank) | Register::Times(bank) | Register::WriteTimes(bank)) =
            register;
        let is_common = match register {
            Register::Control(0) => changed & (FMCEN | WFDIS | CCLKEN) != 0,
            Register::Times(0) => self.bcr[0] & CCLKEN != 0,
            _ => false,
        };
        let is_used = |access: &Access| access.bank == bank || is_common;
        if changed & !on_the_fly != 0 && self.fifo.iter().any(is_used) {
            return undefined("a change of the settings of a bank of the FSMC during an access");
        }
        *self.register(register) = value;
        if self.period() == Some(1) {
            return refused(UNDIVIDED);
        }
        let psram = std::array::from_fn(|bank| {
            self.drops_byte_bursts && field(self.bcr[bank], MTYP) == PSRAM
        });
        cx.shared_mut::<Shared>().u5.fsmc_drops_byte_bursts = psram;
        Ok(())
    }

    /// The period of FMC_CLK in cycles, if it runs all the time: "Bank 1 must
    /// be configured in Synchronous mode to generate the FMC_CLK continuous
    /// clock".
    fn period(&self) -> Option<u64> {
        let bcr = self.bcr[0];
        let is_running =
            bcr & (FMCEN | CCLKEN) == FMCEN | CCLKEN && bcr & (BURSTEN | CBURSTRW) != 0;
        is_running.then(|| u64::from(field(self.btr[0], CLKDIV)) + 1)
    }

    /// Check an access to one of the banks, and find out how to make it.
    fn access(
        &self,
        addr: u32,
        bytes: usize,
        value: Option<u32>,
        cx: &BusCx,
    ) -> Result<Access, PeripheralFault> {
        if self.bcr[0] & FMCEN == 0 {
            return undefined("an access to a memory with the FSMC disabled (FMC_BCR1 FMCEN)");
        }
        if addr >= NAND_WINDOW {
            let (cycle, width) = self.nand.access(addr, bytes, value.is_some())?;
            return Ok(Access {
                addr,
                bytes,
                value,
                by_core: !cx.outside(),
                bank: NAND,
                width,
                manner: Manner::Nand(cycle),
                turn: 1,
                count: None,
                has_lanes: false,
                is_suspect: false,
            });
        }
        let bank = ((addr - WINDOW) / BANK_SIZE) as usize;
        let bcr = self.bcr[bank];
        let (is_nor, is_write) = (field(bcr, MTYP) == NOR, value.is_some());
        // Section 27.4, and WREN in section 27.6.6.
        let is_refused =
            bcr & MBKEN == 0 || is_nor && bcr & FACCEN == 0 || is_write && bcr & WREN == 0;
        if is_refused {
            return Err(PeripheralFault::BadDataAddress { addr });
        }
        let width = match field(bcr, MWID) {
            0 => 1,
            1 => 2,
            _ => return undefined("a reserved MWID in FMC_BCRx"),
        };
        if is_nor && is_write && bytes < width {
            return undefined("a byte write to a NOR flash of 16 bits");
        }
        let is_synchronous = bcr & if is_write { CBURSTRW } else { BURSTEN } != 0;
        let times = if is_write && bcr & EXTMOD != 0 { self.bwtr[bank] } else { self.btr[bank] };
        let manner = if is_synchronous {
            Manner::Synchronous(self.burst(bcr, times, is_write)?)
        } else {
            let mode = mode(bcr, times)?;
            Manner::Asynchronous(Asynchronous {
                mode,
                phases: phases(bcr, times, mode, is_write)?,
                wait: (bcr & ASYNCWAIT != 0).then_some(bcr & WAITPOL != 0),
            })
        };
        let is_counted = self.pcscntr & CNTB1EN << bank != 0;
        let count = u64::from(self.pcscntr & CSCOUNT);
        Ok(Access {
            addr,
            bytes,
            value,
            by_core: !cx.outside(),
            bank,
            width,
            manner,
            turn: u64::from(field(times, BUSTURN)) + 1,
            count: (is_counted && count != 0).then_some(count),
            has_lanes: !is_nor,
            is_suspect: false,
        })
    }

    /// How a synchronous access goes: section 27.6.5, and tables 239 to 242.
    fn burst(&self, bcr: u32, times: u32, is_write: bool) -> Result<Burst, PeripheralFault> {
        let kind = field(bcr, MTYP);
        if !(kind == PSRAM || kind == NOR && !is_write) {
            return undefined("a synchronous access of the FSMC to that type of memory");
        }
        if bcr & (EXTMOD | ASYNCWAIT) != 0 || field(times, ACCMOD) != 0 {
            return undefined("a synchronous access of the FSMC with EXTMOD, ASYNCWAIT or ACCMOD");
        }
        let is_multiplexed = bcr & MUXEN != 0;
        if is_multiplexed && field(bcr, MWID) == 0 {
            return undefined("a memory of 8 bits with FMC_BCRx's MUXEN");
        }
        if is_write && bcr & WAITEN != 0 && bcr & WAITCFG != 0 {
            // "The memory must issue NWAIT signal one cycle in advance,
            // accordingly WAITCFG must be programmed to 0."
            return undefined("a synchronous write of the FSMC with WAITCFG");
        }
        if field(bcr, CPSIZE) > 4 {
            return undefined("a reserved CPSIZE in FMC_BCRx");
        }
        let period = match (self.bcr[0] & CCLKEN != 0, self.period()) {
            (false, _) => u64::from(field(times, CLKDIV)) + 1,
            (true, Some(period)) => period,
            (true, None) => {
                return undefined("a synchronous access with CCLKEN and bank 1 asynchronous");
            }
        };
        if period == 1 {
            return refused(UNDIVIDED);
        }
        Ok(Burst {
            period,
            first: u64::from(field(times, DATLAT)) + 3,
            wait: (bcr & WAITEN != 0).then_some(bcr & WAITPOL != 0),
            is_early: bcr & WAITCFG == 0,
            is_multiplexed,
        })
    }

    /// Take an access to one of the banks. The data of a read come later.
    fn memory(
        &mut self,
        addr: u32,
        size: Size,
        value: Option<u32>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let bytes = size.bytes() as usize;
        let mut access = self.access(addr, bytes, value, cx)?;
        self.has_nand |= access.bank == NAND;
        self.has_bank |= access.bank < 2;
        if self.has_nand && self.has_bank {
            return refused("a NAND flash on the FSMC next to a memory on NE1 or NE2");
        }
        let Some(value) = value else {
            cx.defer()?;
            self.waiting = Some(Waiting::Read(access));
            return Ok(());
        };
        if self.bcr[0] & WFDIS == 0
            && let Some(places) = &mut self.places
        {
            access.is_suspect = places.note(addr, bytes) && access.is_synchronous();
            if self.is_busy && self.fifo.front().is_some_and(|access| access.is_suspect) {
                let by = "a write while the FSMC sends a byte to a synchronous PSRAM (ES0499 rev 12 section 2.5.3)";
                cx.report(Finding::erratum(cx.time(), by));
            }
        }
        if self.fifo.len() == FIFO {
            cx.defer()?;
            self.waiting = Some(Waiting::Write(access));
        } else {
            if self.bcr[0] & WFDIS != 0 {
                cx.defer()?;
                self.waiting = Some(Waiting::Written);
            }
            self.fifo.push_back(access);
        }
        if !cx.outside() {
            cx.shared_mut::<Shared>().u5.dcache.write(addr, bytes, value);
        }
        Ok(())
    }

    /// Write a register of the NAND flash controller, if `offset` is one.
    fn nand_write(&mut self, offset: u32, value: u32) -> Result<bool, PeripheralFault> {
        let writes = || self.fifo.iter().filter(|access| access.bank == NAND);
        let has_writes = writes().next().is_some();
        let times = match offset {
            reg::PCR => {
                let has_data = writes()
                    .any(|access| matches!(access.manner, Manner::Nand(cycle) if cycle.is_data));
                self.nand.pcr_write(value, has_writes, has_data)?;
                return Ok(true);
            }
            reg::SR => {
                self.nand.sr_write(value)?;
                return Ok(true);
            }
            // Read-only.
            reg::ECCR => return Ok(true),
            reg::PMEM => &mut self.nand.pmem,
            reg::PATT => &mut self.nand.patt,
            _ => return Ok(false),
        };
        if *times != value && has_writes {
            return undefined(
                "a change of FMC_PMEM or FMC_PATT during an access to the NAND flash",
            );
        }
        *times = value;
        Ok(true)
    }

    /// Read a register of the NAND flash controller.
    fn nand_read(&self, offset: u32) -> Result<Option<u32>, PeripheralFault> {
        Ok(Some(match offset {
            reg::PCR => self.nand.pcr,
            reg::SR => self.nand.sr | if self.fifo.is_empty() { nand::FEMPT } else { 0 },
            reg::PMEM => self.nand.pmem,
            reg::PATT => self.nand.patt,
            reg::ECCR if !self.fifo.is_empty() => {
                // "the software must consequently wait until the FIFO is empty"
                return undefined("the ECC of the FSMC with writes in the FIFO");
            }
            reg::ECCR => self.nand.eccr()?,
            _ => return Ok(None),
        }))
    }

    /// The access to make next, if there is one.
    fn next(&self) -> Option<Access> {
        match (self.fifo.front(), &self.waiting) {
            (Some(access), _) | (None, Some(Waiting::Read(access))) => Some(access.clone()),
            _ => None,
        }
    }

    /// Tell the gate whether there are accesses to make, or one is under way.
    fn note(&mut self, cx: &mut BusCx) {
        let hold =
            if self.is_busy || self.next().is_some() { Hold::Working(BY) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
    }

    fn check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.gate.is_on(cx) {
            Ok(())
        } else {
            refused("the FSMC with its clock disabled in RCC")
        }
    }
}

/// The mode of an access that has the times `times`: section 27.6.4.
fn mode(bcr: u32, times: u32) -> Result<Mode, PeripheralFault> {
    let kind = field(bcr, MTYP);
    let is_nor = match kind {
        SRAM | PSRAM => false,
        NOR => true,
        _ => return undefined("a reserved MTYP in FMC_BCRx"),
    };
    if bcr & MUXEN != 0 {
        if bcr & EXTMOD != 0 {
            // Table 237.
            return undefined("the extended modes of the FSMC (EXTMOD) with MUXEN");
        }
        if kind == SRAM {
            // "valid only with NOR and PSRAM memories"
            return undefined("an SRAM with FMC_BCRx's MUXEN");
        }
        if field(bcr, MWID) == 0 {
            // Tables 219 and 221 have "16-bit multiplexed I/O" alone.
            return undefined("a memory of 8 bits with FMC_BCRx's MUXEN");
        }
        return Ok(Mode::Multiplexed);
    }
    if bcr & EXTMOD == 0 {
        return Ok(if is_nor { Mode::Two } else { Mode::One });
    }
    match (field(times, ACCMOD), is_nor) {
        (0, false) => Ok(Mode::A),
        (1, true) => Ok(Mode::B),
        (2, true) => Ok(Mode::C),
        (3, _) => Ok(Mode::D),
        // Tables 225, 228 and 231.
        _ => undefined("an ACCMOD of the FSMC that does not fit the type of the memory"),
    }
}

/// How long the phases of an access take, in cycles of HCLK.
#[derive(Clone, Copy, Debug)]
struct Phases {
    /// From NBL to NE.
    lanes: u64,
    address: u64,
    /// In mode D and the multiplexed one, and 0 in the others.
    address_hold: u64,
    data: u64,
    data_hold: u64,
    /// NE is high for that long between the parts of an access too.
    splits: bool,
}

fn phases(bcr: u32, times: u32, mode: Mode, is_write: bool) -> Result<Phases, PeripheralFault> {
    let time = |bits| u64::from(field(times, bits));
    let has_hold = matches!(mode, Mode::D | Mode::Multiplexed);
    if time(DATAST) == 0 {
        return undefined("an access of the FSMC with a DATAST of 0, which is reserved");
    }
    if has_hold && time(ADDHLD) == 0 {
        return undefined("an access of the FSMC with an ADDHLD of 0, which is reserved");
    }
    // "In Muxed mode or mode D, the minimum value for ADDSET is 1. In mode 1
    // and PSRAM memory, the minimum value for ADDSET is 1." Table 224 has 0 for
    // mode 1.
    let needs_address = has_hold || mode == Mode::One && field(bcr, MTYP) == PSRAM;
    if needs_address && time(ADDSET) == 0 {
        return undefined("an access of the FSMC with an ADDSET of 0 in a mode that needs 1");
    }
    if bcr & ASYNCWAIT != 0 && time(DATAST) < 4 {
        // "DATAST ≥ 4 × HCLK" at least.
        return undefined("an access of the FSMC with ASYNCWAIT and a DATAST below 4");
    }
    let is_nor = field(bcr, MTYP) == NOR;
    Ok(Phases {
        // Tables 228 and 231: "Don't care" for a NOR flash.
        lanes: if is_nor { 0 } else { u64::from(field(bcr, NBLSET)) },
        address: time(ADDSET),
        address_hold: if has_hold { time(ADDHLD) } else { 0 },
        data: time(DATAST),
        data_hold: time(DATAHLD) + u64::from(is_write),
        // Sections 27.4 and 27.4.1.
        splits: time(BUSTURN) != 0 || mode == Mode::D,
    })
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(cx)?;
        let offset = addr.wrapping_sub(self.base);
        if (WINDOW..NAND_WINDOW + WINDOW_SIZE).contains(&addr) {
            self.memory(addr, size, None, cx)?;
            self.note(cx);
            return Ok(0);
        }
        if size != Size::Word {
            return refused(NARROW);
        }
        match Register::at(offset) {
            Some(register) => Ok(*self.register(register)),
            None if offset == reg::PCSCNTR => Ok(self.pcscntr),
            None => self.nand_read(offset)?.ok_or_else(|| self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(cx)?;
        let offset = addr.wrapping_sub(self.base);
        if (WINDOW..NAND_WINDOW + WINDOW_SIZE).contains(&addr) {
            self.memory(addr, size, Some(value), cx)?;
            self.note(cx);
            return Ok(());
        }
        if size != Size::Word {
            return refused(NARROW);
        }
        match Register::at(offset) {
            Some(register) => self.register_write(register, value, cx),
            None if offset == reg::PCSCNTR && value & !PCSCNTR != 0 => {
                refused("changing a reserved bit in a register of the FSMC")
            }
            None if offset == reg::PCSCNTR && !self.fifo.is_empty() => {
                undefined("a change of FMC_PCSCNTR during an access")
            }
            None if offset == reg::PCSCNTR => {
                self.pcscntr = value;
                Ok(())
            }
            None if self.nand_write(offset, value)? => Ok(()),
            None => Err(self.names.no_model(offset)),
        }
    }
}

const UNDIVIDED: &str = "an FMC_CLK at the frequency of HCLK (FMC_BTRx CLKDIV at 0)";
const NARROW: &str = "a byte or halfword access to a register of the FSMC";

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.nand.is_requesting()) << self.irq
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.is_busy {
            return refused("Stop mode during an access of the FSMC");
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.waiting.is_some() {
            return undefined("a reset of the FSMC while the bus waits for it");
        }
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        shared.u5.fsmc_drops_byte_bursts = [false; 4];
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
