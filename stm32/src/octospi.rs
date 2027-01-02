//! The OCTOSPI interface of the STM32U5 to an external serial memory: RM0456
//! rev 7 chapter 28.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]) in the clock
//! domain of its kernel clock: the registers are [`Regs`], and the function
//! carries out the commands on the pins. A command has an instruction, an
//! address, alternate bytes, dummy cycles and data, each on one line, two, four
//! or eight, or without some of them. In indirect mode firmware starts one by
//! writing the last register that it needs, and moves the data through the
//! FIFO. In automatic status-polling mode the interface repeats a read until
//! the status matches. In memory-mapped mode a read of the 256 Mbytes from
//! 0x9000_0000, or for OCTOSPI2 from 0x7000_0000, is a read of the memory,
//! which goes on into the FIFO for the next ones. The bus waits for what is not
//! there yet.
//!
//! A phase may be at double transfer rate, with a level at each edge of CLK.
//! The outputs then change a while after the edge, or a quarter of a cycle with
//! DHQC: see `late.rs`. On eight lines a cycle has two bytes, whose order
//! MTYP gives, and DQS may strobe them in a read: see `strobe.rs`.
//!
//! A write to the memory in its window goes into the FIFO, and out in a command
//! that goes on for as long as the addresses follow each other. NCS stays low
//! after it until there is another access, a timeout or an abort. On eight
//! lines at double transfer rate, DQS is high for a byte that is not written.
//! The interface waits for the second byte of two until another access needs
//! the bus, so firmware has to read once before an abort, as section 28.4.19
//! has it. An abort that loses data is a fault. DQSE is needed in OCTOSPI_WCCR
//! for any write, as section 2.3.1 of ES0587 rev 6 has it.
//!
//! The delay block, such as DLYBOS1, delays DQS, or without it the interface's
//! own sampling clock, unless DLYBYP is set: see [`crate::dlyb`]. FRCK has CLK
//! run on for its calibration, until an abort. A command is a fault until FRCK
//! is clear again.
//!
//! The time that the interface needs between a register write and NCS, the pins
//! outside a command, and how it takes a read that skips bytes, are in no
//! document. In the model NCS falls at the next cycle of the kernel clock, IO0
//! to IO7 are at high impedance while NCS is high, and a read of the word that
//! follows what the FIFO has goes on with the command, while one of any other
//! address starts another. The FIFO keeps the word that was read last. TCF is
//! set as NCS rises. An abort takes effect at the end of a cycle of CLK.
// TODO: measure these on hardware, and that several alternate bytes go out with
// the highest first, as an instruction's do. And whether the second byte of two
// is waited for, how DHQC of OCTOSPI_TCR bears on writes in the window, and
// that DQS is high for a byte that is left out, which RM0456 does not say.
//!
//! Not modelled, and a fault:
//!
//! - the Macronix RAM mode
//! - DQS in a read that is not on eight lines at double transfer rate, and such
//!   a read without DQS from a memory of type 1
//! - two memories (DMM), and one on IO4 to IO7 (MSEL)
//! - writes in the window to a region that an OTFDEC decrypts
//! - PRESCALER at 0, as the model does not follow the high time of a kernel
//!   clock
//! - an undefined length (DLR at its most) without an address
//! - a read without DQS whose sampling the delay block delays to the next edge
//!   of CLK or beyond, at double transfer rate or with SSHIFT
//! - accesses narrower than a word but for OCTOSPI_DR, and those not at its
//!   lowest byte.
//!
//! On HyperBus a transaction has a command and address of six bytes instead of
//! the phases, and OCTOSPI_HLCR has its latency, which comes twice if the
//! memory drives DQS high meanwhile, or with LM. The byte at an even address is
//! the first of its word. TRWR holds NCS high for longer between all
//! transactions. NCLK is not modelled.
//!
//! REFRESH ends a command after as many cycles of CLK as its description in
//! section 28.7.5 has, which go on while the command is stalled. It goes on in
//! another command.
//!
//! With a WRAPSIZE, only a refill of DCACHE1 is a wrapped read, "for data size
//! = 4 bytes". The model does not have it, so a read by the core with DCACHE1
//! enabled is a fault. The others are as without WRAPSIZE.
//!
//! What the manual rules out is a fault too: a command of a single phase that
//! is no instruction, a read without a data phase, and one on several lines
//! without a dummy cycle.
//!
//! On the STM32U575 and STM32U585 the signals go through [`crate::octospim`],
//! which may have both interfaces share a bus. One then waits for the bus
//! before NCS falls. MAXTRAN ends a command for the other interface, in the
//! same way as REFRESH, and has no effect otherwise (section 28.4.7). The extra
//! cycles of CLK after a read, of which section 28.4.5 has "up to six", are
//! left out.
//!
//! The HSPI of the STM32U599 and STM32U5A9 is the same with more lines: see
//! [`hspi`].
//!
//! The model does not check for two errata of ES0587 rev 6: that of section
//! 2.3.4, in which a read that follows a narrow one gets the wrong bytes, and
//! that of section 2.3.6, in which a write to an odd address is lost if the
//! next access follows it at once.

use std::collections::VecDeque;

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Electrical, NetId};
use microsim_core::{Finding, PeripheralFault};

use crate::dlyb::Input;
use crate::dmamux::Requests;
use crate::gate::{Gate, Hold};
use crate::otfdec::Event;
use crate::u5::Line;
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal, instance_index, late, octospim,
};

mod command;
pub mod hspi;
mod run;
mod strobe;
mod timeline;

use command::Format;
use run::behaviour;
use timeline::{Edges, Output, Outputs};

/// The electrical characteristics of the drivers on nets inside the chip.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

pub mod reg {
    pub const CR: u32 = 0x000;
    pub const DCR1: u32 = 0x008;
    pub const DCR2: u32 = 0x00C;
    pub const DCR3: u32 = 0x010;
    pub const DCR4: u32 = 0x014;
    pub const SR: u32 = 0x020;
    pub const FCR: u32 = 0x024;
    pub const DLR: u32 = 0x040;
    pub const AR: u32 = 0x048;
    pub const DR: u32 = 0x050;
    pub const PSMKR: u32 = 0x080;
    pub const PSMAR: u32 = 0x088;
    pub const PIR: u32 = 0x090;
    pub const CCR: u32 = 0x100;
    pub const TCR: u32 = 0x108;
    pub const IR: u32 = 0x110;
    pub const ABR: u32 = 0x120;
    pub const LPTR: u32 = 0x130;
    pub const WPCCR: u32 = 0x140;
    pub const WPTCR: u32 = 0x148;
    pub const WPIR: u32 = 0x150;
    pub const WPABR: u32 = 0x160;
    pub const WCCR: u32 = 0x180;
    pub const WTCR: u32 = 0x188;
    pub const WIR: u32 = 0x190;
    pub const WABR: u32 = 0x1A0;
    pub const HLCR: u32 = 0x200;
}

// OCTOSPI_CR, section 28.7.1. The STM32U5 has neither BERRIE nor ADOFFEN (table
// 250).
pub const EN: u32 = 1 << 0;
pub const ABORT: u32 = 1 << 1;
pub const DMAEN: u32 = 1 << 2;
pub const TCEN: u32 = 1 << 3;
pub const DMM: u32 = 1 << 6;
pub const MSEL: u32 = 1 << 7;
pub const FTHRES: u32 = 0x1F << 8;
pub const TEIE: u32 = 1 << 16;
pub const TCIE: u32 = 1 << 17;
pub const FTIE: u32 = 1 << 18;
pub const SMIE: u32 = 1 << 19;
pub const TOIE: u32 = 1 << 20;
pub const APMS: u32 = 1 << 22;
pub const PMM: u32 = 1 << 23;
pub const FMODE: u32 = 0b11 << 28;
/// The bits that "can be modified only when BUSY = 0".
const CR_IDLE: u32 = FMODE | PMM | APMS | DMM | TCEN;
const CR_BITS: u32 =
    CR_IDLE | MSEL | FTHRES | TEIE | TCIE | FTIE | SMIE | TOIE | DMAEN | ABORT | EN;

// OCTOSPI_DCR1, section 28.7.2, without ADOFF (table 250).
pub const CKMODE: u32 = 1 << 0;
pub const FRCK: u32 = 1 << 1;
pub const DLYBYP: u32 = 1 << 3;
pub const CSHT: u32 = 0x3F << 8;
pub const DEVSIZE: u32 = 0x1F << 16;
pub const MTYP: u32 = 0b111 << 24;

// OCTOSPI_DCR2 and OCTOSPI_DCR3, sections 28.7.3 and 28.7.4.
pub const PRESCALER: u32 = 0xFF;
pub const WRAPSIZE: u32 = 0b111 << 16;
pub const MAXTRAN: u32 = 0xFF;
pub const CSBOUND: u32 = 0x1F << 16;

// OCTOSPI_SR, section 28.7.6. OCTOSPI_FCR has the bits of TEF, TCF, SMF and TOF
// at the same places (section 28.7.7).
pub const TEF: u32 = 1 << 0;
pub const TCF: u32 = 1 << 1;
pub const FTF: u32 = 1 << 2;
pub const SMF: u32 = 1 << 3;
pub const TOF: u32 = 1 << 4;
pub const BUSY: u32 = 1 << 5;
const CLEARED: u32 = TEF | TCF | SMF | TOF;

// OCTOSPI_CCR, section 28.7.14.
pub const IMODE: u32 = 0b111;
pub const IDTR: u32 = 1 << 3;
pub const ISIZE: u32 = 0b11 << 4;
pub const ADMODE: u32 = 0b111 << 8;
pub const ADDTR: u32 = 1 << 11;
pub const ADSIZE: u32 = 0b11 << 12;
pub const ABMODE: u32 = 0b111 << 16;
pub const ABDTR: u32 = 1 << 19;
pub const ABSIZE: u32 = 0b11 << 20;
pub const DMODE: u32 = 0b111 << 24;
pub const DDTR: u32 = 1 << 27;
pub const DQSE: u32 = 1 << 29;
pub const SIOO: u32 = 1 << 31;
/// The bits of OCTOSPI_WPCCR and OCTOSPI_WCCR too, which have no SIOO.
const FORMAT: u32 =
    IMODE | IDTR | ISIZE | ADMODE | ADDTR | ADSIZE | ABMODE | ABDTR | ABSIZE | DMODE | DDTR | DQSE;

// OCTOSPI_TCR, section 28.7.15.
pub const DCYC: u32 = 0x1F;
pub const DHQC: u32 = 1 << 28;
pub const SSHIFT: u32 = 1 << 30;

// OCTOSPI_HLCR, section 28.7.27.
pub const LM: u32 = 1 << 0;
pub const WZL: u32 = 1 << 1;
pub const TACC: u32 = 0xFF << 8;
pub const TRWR: u32 = 0xFF << 16;

// The values of FMODE.
const INDIRECT_WRITE: u32 = 0;
const INDIRECT_READ: u32 = 1;
const POLLING: u32 = 2;
const MEMORY_MAPPED: u32 = 3;

/// What differs between the registers of the OCTOSPI and of the HSPI.
#[derive(Debug)]
struct Interface {
    /// The size of the FIFO in bytes.
    fifo: usize,
    /// The bits of CR.
    cr: u32,
    /// Those of them that "can be modified only when BUSY = 0".
    cr_idle: u32,
    /// FTHRES in CR.
    threshold: u32,
    /// The bits that the registers of [`STORED`] do not have.
    lacks: &'static [(u32, u32)],
}

/// Section 28.4.9 has the size of the FIFO.
const OCTOSPI: Interface =
    Interface { fifo: 32, cr: CR_BITS, cr_idle: CR_IDLE, threshold: FTHRES, lacks: &[] };

/// Where the memories of OCTOSPI1 and OCTOSPI2 are in memory-mapped mode, and
/// how much of each: section 28.4.11 and table 6.
pub const WINDOWS: [u32; 2] = [0x9000_0000, 0x7000_0000];
pub const WINDOW_SIZE: u32 = 0x1000_0000;

/// What the findings name.
const BY: &str = "an OCTOSPI or HSPI";

/// The signals that the model has. NCLK is for HyperBus.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("CLK", Direction::Out),
    ("NCS", Direction::Out),
    ("IO0", Direction::Both),
    ("IO1", Direction::Both),
    ("IO2", Direction::Both),
    ("IO3", Direction::Both),
    ("IO4", Direction::Both),
    ("IO5", Direction::Both),
    ("IO6", Direction::Both),
    ("IO7", Direction::Both),
    ("DQS", Direction::Both),
];

/// One of the registers, whose reset values are all 0.
const fn register(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers, with the reset values of section 28.7.
pub const REGISTERS: &[ModelledRegister] = &[
    register("CR", reg::CR),
    register("DCR1", reg::DCR1),
    register("DCR2", reg::DCR2),
    register("DCR3", reg::DCR3),
    register("DCR4", reg::DCR4),
    register("SR", reg::SR),
    register("FCR", reg::FCR),
    register("DLR", reg::DLR),
    register("AR", reg::AR),
    register("DR", reg::DR),
    register("PSMKR", reg::PSMKR),
    register("PSMAR", reg::PSMAR),
    register("PIR", reg::PIR),
    register("CCR", reg::CCR),
    register("TCR", reg::TCR),
    register("IR", reg::IR),
    register("ABR", reg::ABR),
    register("LPTR", reg::LPTR),
    register("WPCCR", reg::WPCCR),
    register("WPTCR", reg::WPTCR),
    register("WPIR", reg::WPIR),
    register("WPABR", reg::WPABR),
    register("WCCR", reg::WCCR),
    register("WTCR", reg::WTCR),
    register("WIR", reg::WIR),
    register("WABR", reg::WABR),
    register("HLCR", reg::HLCR),
];

/// The registers that hold what is written, with the bits that they have, in
/// the order of [`Regs::stored`].
const STORED: [(u32, u32); 23] = [
    (reg::DCR1, MTYP | DEVSIZE | CSHT | DLYBYP | FRCK | CKMODE),
    (reg::DCR2, WRAPSIZE | PRESCALER),
    (reg::DCR3, CSBOUND | MAXTRAN),
    (reg::DCR4, u32::MAX),
    (reg::DLR, u32::MAX),
    (reg::AR, u32::MAX),
    (reg::PSMKR, u32::MAX),
    (reg::PSMAR, u32::MAX),
    (reg::PIR, 0xFFFF),
    (reg::CCR, SIOO | FORMAT),
    (reg::TCR, SSHIFT | DHQC | DCYC),
    (reg::IR, u32::MAX),
    (reg::ABR, u32::MAX),
    (reg::LPTR, 0xFFFF),
    // Those of wrapped reads, which no access in the model asks for.
    (reg::WPCCR, FORMAT),
    (reg::WPTCR, SSHIFT | DHQC | DCYC),
    (reg::WPIR, u32::MAX),
    (reg::WPABR, u32::MAX),
    // Those of writes in memory-mapped mode.
    (reg::WCCR, FORMAT),
    (reg::WTCR, DCYC),
    (reg::WIR, u32::MAX),
    (reg::WABR, u32::MAX),
    // For HyperBus.
    (reg::HLCR, TRWR | TACC | WZL | LM),
];

/// Add an OCTOSPI, with its signals and the window of memory-mapped mode.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let ncs = cx.signal(&format!("{name}_NCS"));
    let clk = cx.signal(&format!("{name}_CLK"));
    let delay = late::Shared::default();
    let mut output = |signal: &str| {
        let signal = format!("{name}_{signal}");
        let net = cx.signal(&signal);
        (cx.sim.driver_add(net, INTERNAL), late::add(cx.sim, &signal, net, &delay))
    };
    let io = LINES.map(&mut output);
    let (dqs, dqs_late) = output("DQS");
    let mut input = |signal: &str| cx.signal(&format!("{name}_{}", input_signal(signal)));
    let inputs = LINES.map(&mut input).to_vec();
    let strobes = vec![input("DQS")];
    let edges = Edges {
        ncs: cx.sim.driver_add(ncs, INTERNAL),
        clk: cx.sim.driver_add(clk, INTERNAL),
        io: io.map(|(driver, _)| driver),
        late: io.map(|(_, late)| late),
        dqs,
        dqs_late,
    };
    let pins = Pins { clk_out: clk, outputs: Outputs::Edges(edges), inputs, strobes, delay };
    let index = instance_index(name);
    let limits = match cx.shared.u5.line {
        Line::U545 => &command::U545,
        Line::U585 => &command::U585,
        Line::U595 => &command::U595,
    };
    let bus_changed = chip.peripheral("OCTOSPIM").map(|_| cx.signal(octospim::CHANGED));
    let mut regs = Regs::new(description, &OCTOSPI, WINDOWS[index], Some(limits), pins, cx);
    regs.index = Some(index);
    regs.bus_changed = bus_changed;
    regs.otfdec_event = Some(Event::new(index, cx));
    regs.corrupts_skipped =
        cx.is_revision_of(Line::U585, &["X"]) || cx.shared.u5.line == Line::U595;
    regs.add(description, cx);
}

const LINES: [&str; 8] = ["IO0", "IO1", "IO2", "IO3", "IO4", "IO5", "IO6", "IO7"];

#[derive(Clone)]
struct Pins {
    /// What CLK's driver drives.
    clk_out: NetId,
    outputs: Outputs,
    /// The signals that read IO0 to IO7, or of the HSPI to IO15.
    inputs: Vec<NetId>,
    /// The one that reads DQS, or the HSPI's DQS0 and DQS1.
    strobes: Vec<NetId>,
    /// That of the changes of the data lines and DQS that come late.
    delay: late::Shared,
}

/// What the interface does while it is busy.
#[derive(Clone, Debug)]
enum Job {
    /// A command of indirect mode, with the bytes of its data, or None if they
    /// have no end.
    Indirect {
        format: Format,
        address: Option<u32>,
        bytes: Option<u64>,
    },
    /// The reads of `bytes` bytes in automatic status-polling mode.
    Polling {
        format: Format,
        address: Option<u32>,
        bytes: u32,
    },
    MemoryMapped,
    /// CLK runs on, with NCS high.
    FreeRunning,
}

/// An access that the bus waits for.
#[derive(Clone, Copy, Debug)]
enum Waiting {
    /// Of OCTOSPI_DR, of so many bytes.
    Read(usize),
    Write(u32, usize),
    /// The address in the memory, how many bytes, and whether the core reads.
    Memory(u32, usize, bool),
    /// The address in the memory, the value and its bytes.
    MemoryWrite(u32, u32, usize),
}

/// What ends a command or a job early.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stop {
    /// ABORT was set.
    Abort,
    /// EN was cleared.
    Disable,
}

/// What firmware writes last to start a command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Trigger {
    Instruction,
    Address,
    Data,
}

#[derive(Clone)]
pub struct Regs {
    interface: &'static Interface,
    /// Which of the OCTOSPIs it is, from 0. None for the HSPI.
    index: Option<usize>,
    /// What only the HSPI has.
    hspi: Option<hspi::State>,
    /// Where its memory is in memory-mapped mode.
    window: u32,
    base: u32,
    names: Names,
    gate: Gate,
    /// What the gate was last told.
    told: Hold,
    irq: u32,
    pins: Pins,
    request: Requests<1>,
    cr: u32,
    /// TEF, TCF, SMF and TOF.
    flags: u32,
    stored: [u32; STORED.len()],
    /// OCTOSPI_AR was written since the last command took it.
    is_ar_new: bool,
    /// Tells the OTFDEC of its flags. The HSPI has none.
    otfdec_event: Option<Event>,
    fifo: VecDeque<u8>,
    /// What is wrong with bytes that memory-mapped mode has read ahead, by the
    /// address. It matters once one is asked for: a RAM that was not written
    /// there has nothing that anybody knows.
    wrong: Vec<(u32, Finding<()>)>,
    /// In memory-mapped mode, the address of the first byte in the FIFO.
    head: u32,
    /// In memory-mapped mode, the FIFO has what is written to the memory.
    is_writing: bool,
    /// Some of that is not through yet.
    is_sending: bool,
    /// OCTOSPI_AR has had an odd address that no indirect write has taken, on
    /// eight lines at double transfer rate with DQSE set.
    is_misaligned: bool,
    /// The status that was read last in automatic status-polling mode, and
    /// whether that sets FTF.
    status: Option<(u32, bool)>,
    /// With SIOO, a command since the last write of OCTOSPI_CCR sent the
    /// instruction.
    is_instruction_sent: bool,
    /// What the function has to do next.
    job: Option<Job>,
    /// It has a job, or does one.
    running: bool,
    stopping: Option<Stop>,
    waiting: Option<Waiting>,
    /// The first cycle at which NCS may fall again.
    free_at: u64,
    /// The word of the memory after the one that the last read was of, if that
    /// left the last bytes of its own.
    skipped: Option<u32>,
    /// The STM32U575 and STM32U585 of revision X, and the STM32U595 and
    /// STM32U5A5.
    corrupts_skipped: bool,
    /// Changes with the state of the bus that the OCTOSPIs share, on a chip
    /// with an OCTOSPIM.
    bus_changed: Option<NetId>,
    /// None for the HSPI, which has others.
    limits: Option<&'static command::Limits>,
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The fault of a reserved bit.
const RESERVED: &str = "a reserved bit of an OCTOSPI or HSPI register";

const UNADDRESSED: &str = "an OCTOSPI or HSPI in memory-mapped mode without an address phase";

const NARROW: &str = "a byte or halfword access to an OCTOSPI or HSPI register other than DR";

/// The value of the bits `field` of a register at `value`.
fn field(value: u32, field: u32) -> u32 {
    (value & field) >> field.trailing_zeros()
}

impl Regs {
    /// The registers of an interface as after a reset.
    fn new(
        description: &PeripheralDescription,
        interface: &'static Interface,
        window: u32,
        limits: Option<&'static command::Limits>,
        pins: Pins,
        cx: &mut Context,
    ) -> Regs {
        let name = &description.name;
        let &[irq] = description.interrupts.as_slice() else { panic!("{name} has one interrupt") };
        Regs {
            interface,
            index: None,
            hspi: None,
            bus_changed: None,
            limits,
            window,
            base: description.base,
            names: Names::new(description),
            gate: cx.gate(name),
            told: Hold::Idle,
            irq,
            pins,
            request: Requests::named(name, ["DR"], cx),
            cr: 0,
            flags: 0,
            stored: [0; STORED.len()],
            is_ar_new: false,
            otfdec_event: None,
            fifo: VecDeque::new(),
            wrong: Vec::new(),
            head: 0,
            is_writing: false,
            is_sending: false,
            is_misaligned: false,
            status: None,
            is_instruction_sent: false,
            job: None,
            running: false,
            stopping: None,
            waiting: None,
            free_at: 0,
            skipped: None,
            corrupts_skipped: false,
        }
    }

    /// Add the interface to the chip, with the window of memory-mapped mode.
    fn add(self, description: &PeripheralDescription, cx: &mut Context) {
        let (window, last) = (self.window, description.base + description.size - 1);
        let regs = Async::new(self, behaviour);
        let id = cx.builder.peripheral(&description.name, description.base, last, regs);
        cx.builder.claim(id, window, window + (WINDOW_SIZE - 1));
    }

    /// The value of the register at `offset`, one of [`STORED`].
    fn get(&self, offset: u32) -> u32 {
        let index = STORED.iter().position(|stored| stored.0 == offset);
        self.stored[index.expect("one of the registers that hold what is written")]
    }

    fn is_on(&self) -> bool {
        self.cr & EN != 0
    }

    fn mode(&self) -> u32 {
        field(self.cr, FMODE)
    }

    /// The bytes that the memory has, as DEVSIZE says.
    fn memory_bytes(&self) -> u64 {
        2 << field(self.get(reg::DCR1), DEVSIZE)
    }

    /// The bytes of the memory that the window reaches.
    fn window_bytes(&self) -> u64 {
        self.memory_bytes().min(u64::from(WINDOW_SIZE))
    }

    // ---- the flags ----

    /// Section 28.4.18: "BUSY is reset once the OCTOSPI has completed the
    /// requested command sequence and the FIFO is empty."
    fn is_busy(&self) -> bool {
        self.running || self.mode() == INDIRECT_READ && !self.fifo.is_empty()
    }

    /// FTF, section 28.4.9, which is 0 after a reset although the FIFO is empty
    /// (section 28.7.6), so it needs EN.
    fn ftf(&self) -> bool {
        let threshold = field(self.cr, self.interface.threshold) as usize;
        match self.mode() {
            _ if !self.is_on() => false,
            INDIRECT_WRITE => self.interface.fifo - self.fifo.len() > threshold,
            INDIRECT_READ => self.fifo.len() > threshold || !self.running && !self.fifo.is_empty(),
            POLLING => self.status.is_some_and(|(_, is_new)| is_new),
            _ => false,
        }
    }

    fn sr(&self) -> u32 {
        let level = if self.mode() == POLLING { 0 } else { self.fifo.len() as u32 };
        let ftf = if self.ftf() { FTF } else { 0 };
        let busy = if self.is_busy() { BUSY } else { 0 };
        self.flags | ftf | busy | level << 8
    }

    /// Whether a flag requests the interrupt: table 257. The enables are 16
    /// bits above the flags.
    fn is_requesting(&self) -> bool {
        const {
            assert!(TEIE == TEF << 16 && TCIE == TCF << 16 && FTIE == FTF << 16);
            assert!(SMIE == SMF << 16 && TOIE == TOF << 16);
        }
        self.sr() & self.cr >> 16 & (CLEARED | FTF) != 0
    }

    /// Change something, and drive the DMA's request and tell the gate as that
    /// has them.
    fn noting<T>(&mut self, cx: &mut BusCx, change: impl FnOnce(&mut Self, &mut BusCx) -> T) -> T {
        let result = change(self, cx);
        // Section 28.4.9: "If DMAEN = 1, a DMA transfer is initiated when the
        // FTF is set", in indirect mode.
        let is_indirect = matches!(self.mode(), INDIRECT_WRITE | INDIRECT_READ);
        let requests = self.cr & DMAEN != 0 && is_indirect && self.ftf();
        for (driver, drive) in self.request.changes([requests]) {
            cx.drive(driver, drive);
        }
        let hold = if self.running { Hold::Working(BY) } else { Hold::Idle };
        if std::mem::replace(&mut self.told, hold) != hold {
            cx.shared_mut::<Shared>().gates.hold_set(self.gate, hold);
        }
        result
    }

    // ---- the pins ----

    /// Drive NCS and CLK as they are between commands: sections 28.4.20 and
    /// 28.7.2.
    fn rest(&mut self, cx: &mut BusCx) {
        self.pins.drive(Output::Ncs, Drive::High, false, Time::ZERO, cx);
        let is_high = self.get(reg::DCR1) & CKMODE != 0;
        let clk = if is_high { Drive::High } else { Drive::Low };
        self.pins.drive(Output::Clk, clk, false, Time::ZERO, cx);
    }

    /// Give the OCTOSPI's delay block the clock that it calibrates on, or none.
    fn calibrate(&self, input: Option<Input>, cx: &mut BusCx) {
        if let Some(index) = self.index {
            cx.shared_mut::<Shared>().u5.delay_blocks.octospis[index].input = input;
        }
    }

    // ---- the commands ----

    /// Start a command if a write of `by` is the last that it needs: sections
    /// 28.4.9 and 28.4.15. Returns whether it is refused with TEF.
    ///
    /// Section 28.4.15 has a command of automatic status-polling mode without
    /// an address start "as soon as OCTOSPI_CCR is written". Section 28.4.10
    /// has it "begin in the same manner as in indirect-read mode", which is
    /// with OCTOSPI_IR. ST's HAL_OSPI_AutoPolling writes that last, after
    /// OCTOSPI_CCR in indirect-write mode, so the model goes by it.
    fn trigger(&mut self, by: Trigger, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mode = self.mode();
        if !self.is_on() || self.running || mode == MEMORY_MAPPED {
            return Ok(());
        }
        let ccr = self.get(reg::CCR);
        let has_address = ccr & ADMODE != 0;
        let last = if mode == INDIRECT_WRITE && ccr & DMODE != 0 {
            Trigger::Data
        } else if has_address {
            Trigger::Address
        } else {
            Trigger::Instruction
        };
        if by != last {
            return Ok(());
        }
        let format = self.format()?;
        if mode != INDIRECT_WRITE && ccr & DMODE == 0 {
            // Section 28.4.4: "This configuration must be used only in
            // indirect-write mode."
            return undefined("an OCTOSPI's or HSPI's read without a data phase (CCR DMODE)");
        }
        if has_address && !std::mem::take(&mut self.is_ar_new) {
            // Section 28.4.9: "The OCTOSPI_AR register must be updated even if
            // the start address is the same".
            return undefined("an OCTOSPI's or HSPI's write without a write of AR before it");
        }
        let address = has_address.then(|| self.get(reg::AR));
        let pairs = (format.unit() as u32).max(2);
        if mode == INDIRECT_WRITE && address.is_some_and(|address| address.is_multiple_of(pairs)) {
            self.misaligned_check(cx);
        }
        self.is_misaligned = false;
        // Table 256: without a mask "ADDR[0] is set to 0" and "DLR[0] is set to
        // 1". Table 268: on 16 lines, so are ADDR[1:0] and DLR[1:0].
        let low = if format.masks() { 0 } else { format.unit() as u32 - 1 };
        let address = address.map(|address| address & !low);
        let size = self.memory_bytes();
        let left = address.map(|address| size.saturating_sub(u64::from(address)));
        let length = u64::from(self.get(reg::DLR) | low) + 1;
        if mode == POLLING {
            if left == Some(0) {
                return self.error();
            }
            // Section 28.4.15: "If more data is requested in OCTOSPI_DLR, it is
            // ignored, and only 4 bytes are read."
            self.start(Job::Polling { format, address, bytes: length.min(4) as u32 });
            return Ok(());
        }
        let bytes = match left {
            _ if ccr & DMODE == 0 => Some(0),
            None if length == 1 << 32 => {
                return refused("an OCTOSPI's or HSPI's undefined length (DLR) without an address");
            }
            // Section 28.7.8: "Continue reading indefinitely if DEVSIZE =
            // 0x1F."
            Some(_) if length == 1 << 32 && size == 1 << 32 => None,
            Some(left) if length == 1 << 32 => Some(left),
            _ => Some(length),
        };
        if let (Some(_), INDIRECT_WRITE, Some(address)) = (&self.hspi, mode, address) {
            hspi::write_check(address, bytes)?;
        }
        if left.is_some_and(|left| left == 0 || bytes.is_some_and(|bytes| bytes > left)) {
            return self.error();
        }
        self.start(Job::Indirect { format, address, bytes });
        Ok(())
    }

    /// Section 28.4.17: "TEF is set as soon as the access is triggered". The
    /// memory sees no command.
    fn error(&mut self) -> Result<(), PeripheralFault> {
        self.flags |= TEF;
        self.fifo.clear();
        Ok(())
    }

    fn start(&mut self, job: Job) {
        self.job = Some(job);
        self.running = true;
        self.status = None;
        if let Some(hspi) = &mut self.hspi {
            hspi.is_calibrated = true;
        }
    }

    /// The job is over, as it has come to its end or was stopped.
    fn finish(&mut self) {
        let is_write = self.mode() == INDIRECT_WRITE;
        let stopped = self.stopping.take();
        if stopped == Some(Stop::Abort) || stopped.is_none() && self.mode() != POLLING {
            self.flags |= TCF;
        }
        // Section 28.4.9: "the extra bytes are flushed from the FIFO at the end
        // of the write operation".
        if stopped.is_some() || is_write {
            self.fifo.clear();
            self.is_writing = false;
        }
    }

    /// Report the erratum of an odd address in OCTOSPI_AR that no indirect
    /// write has taken, as the memory is written another way.
    fn misaligned_check(&mut self, cx: &mut BusCx) {
        if std::mem::take(&mut self.is_misaligned) {
            let by = "an OCTOSPI or HSPI may stop or corrupt a write after an odd address in AR \
                      (ES0587 rev 6 section 2.3.3, ES0553 rev 6 section 2.6.3)";
            cx.report(Finding::erratum(cx.time(), by));
        }
    }

    // ---- the FIFO ----

    /// Take `bytes` bytes from the FIFO, the first of them the lowest, or as
    /// many as there are.
    fn fifo_take(&mut self, bytes: usize) -> u32 {
        let taken = self.fifo.drain(..bytes.min(self.fifo.len()));
        taken.enumerate().fold(0, |value, (index, byte)| value | u32::from(byte) << (8 * index))
    }

    fn fifo_put(&mut self, value: u32, bytes: usize) {
        self.fifo.extend(&value.to_le_bytes()[..bytes]);
    }

    /// The bytes of the memory at `address`, if the FIFO has them. It keeps the
    /// word that they end in.
    ///
    /// Section 28.4.9: "when the application reads several times in a row at
    /// the same location, the data is provided from the RX FIFO".
    fn memory_take(&mut self, address: u32, bytes: usize) -> Option<u32> {
        if self.is_writing || !self.has_next(address) {
            return None;
        }
        self.memory_drop(address);
        let from = (address - self.head) as usize;
        let taken = self.fifo.iter().skip(from).take(bytes);
        if taken.len() < bytes {
            return None;
        }
        Some(
            taken
                .enumerate()
                .fold(0, |value, (index, &byte)| value | u32::from(byte) << (8 * index)),
        )
    }

    /// Put what is written to the memory at `address` into the FIFO. Returns
    /// whether it could take it: it needs room, and holds one run of bytes.
    fn memory_put(&mut self, address: u32, value: u32, bytes: usize) -> bool {
        if self.fifo.is_empty() {
            self.head = address;
        }
        let is_next = address == self.head + self.fifo.len() as u32;
        let takes = is_next && self.fifo.len() + bytes <= self.interface.fifo;
        if takes {
            self.fifo_put(value, bytes);
            self.is_sending = true;
        }
        takes
    }

    /// Whether the FIFO has the word around `address`, or gets it next.
    fn has_next(&self, address: u32) -> bool {
        address >= self.head && address & !3 <= self.head + self.fifo.len() as u32
    }

    /// Drop what is before the word around `address`.
    fn memory_drop(&mut self, address: u32) {
        let before = (address & !3).saturating_sub(self.head);
        self.fifo.drain(..before as usize);
        self.head += before;
        self.wrong.retain(|&(at, _)| at >= address & !3);
    }

    /// The answer to the access that the bus waits for, if there is one now.
    fn answer(&mut self, cx: &mut BusCx) -> Option<Result<u32, PeripheralFault>> {
        let answer = match self.waiting? {
            Waiting::Read(bytes) if self.fifo.len() >= bytes || !self.running => {
                Ok(self.fifo_take(bytes))
            }
            Waiting::Write(value, bytes) if self.fifo.len() + bytes <= self.interface.fifo => {
                // What comes after the end is flushed with the rest.
                if self.running {
                    self.fifo_put(value, bytes);
                }
                Ok(0)
            }
            Waiting::Memory(address, bytes, by_core) => match self.memory_take(address, bytes) {
                Some(value) => self.memory_pass(address, bytes, by_core, value, cx),
                // Section 28.4.17: "An abort is received while a read or write
                // burst is ongoing."
                None if !self.running => {
                    Err(PeripheralFault::BadDataAddress { addr: self.window + address })
                }
                None => return None,
            },
            Waiting::MemoryWrite(address, ..) if !self.running => {
                Err(PeripheralFault::BadDataAddress { addr: self.window + address })
            }
            Waiting::MemoryWrite(address, value, bytes)
                if self.memory_put(address, value, bytes) =>
            {
                Ok(0)
            }
            _ => return None,
        };
        self.waiting = None;
        Some(answer)
    }

    // ---- registers ----

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !self.interface.cr != 0 {
            return refused(RESERVED);
        }
        let value = if self.hspi.is_some() { hspi::cr_mirror(value) } else { value };
        octospim::enable(self.index, value & EN != 0, cx)?;
        let kept = if self.is_busy() { self.interface.cr_idle } else { 0 };
        self.cr = (self.cr & kept | value & !kept) & !ABORT;
        let stop = if value & EN == 0 {
            Stop::Disable
        } else if value & ABORT != 0 {
            Stop::Abort
        } else {
            return Ok(());
        };
        if self.is_writing && self.is_sending {
            // Section 28.4.19: "After a memory-mapped write, the software must
            // perform a dummy read followed by a synchronization barrier, then
            // an abort."
            return undefined("an OCTOSPI or HSPI stopped before a write to its memory is through");
        }
        if self.running {
            self.stopping.get_or_insert(stop);
        } else if self.is_busy() {
            // The command is over, and the FIFO has data of it.
            self.stopping = Some(stop);
            self.finish();
        } else {
            self.fifo.clear();
        }
        cx.wake();
        Ok(())
    }

    /// Take a write of one of [`STORED`], while BUSY is clear.
    fn stored_write(
        &mut self,
        index: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (offset, bits) = STORED[index];
        let lacks = self.interface.lacks.iter().find(|lacks| lacks.0 == offset);
        let bits = bits & !lacks.map_or(0, |lacks| lacks.1);
        if value & !bits != 0 {
            return refused(RESERVED);
        }
        if offset == reg::AR && self.mode() == MEMORY_MAPPED {
            // Section 28.7.9: "This register can be modified only when BUSY = 0
            // and FMODE ≠ 11."
            return Ok(());
        }
        if offset == reg::DCR1 && value & FRCK != 0 {
            if !self.is_on() {
                return undefined(
                    "an OCTOSPI's or HSPI's free-running clock (DCR1 FRCK) without EN",
                );
            }
            if self.mode() == MEMORY_MAPPED {
                return undefined(
                    "an OCTOSPI's or HSPI's free-running clock (DCR1 FRCK) in memory-mapped mode",
                );
            }
            self.prescaler_check()?;
        }
        self.stored[index] = value;
        match offset {
            reg::DCR1 => {
                self.rest(cx);
                if value & FRCK != 0 {
                    // Section 28.7.2: "Once the bit has been set to 1, the BSY
                    // bit is set, the NCS signal remains set to 1 and the clock
                    // is sent."
                    (self.job, self.running) = (Some(Job::FreeRunning), true);
                    cx.wake();
                }
            }
            reg::CCR => self.is_instruction_sent = false,
            reg::IR => return self.trigger(Trigger::Instruction, cx),
            reg::AR => {
                self.is_ar_new = true;
                // ES0587 rev 6 section 2.3.3.
                const PAIRS: u32 = DMODE & 4 << 24 | DDTR | DQSE;
                let ccr = self.get(reg::CCR);
                let pairs = if field(ccr, DMODE) == 5 { 4 } else { 2 };
                let is_odd = !value.is_multiple_of(pairs) && ccr & PAIRS == PAIRS;
                self.is_misaligned |= is_odd && self.mode() == INDIRECT_WRITE;
                return self.trigger(Trigger::Address, cx);
            }
            _ => {}
        }
        Ok(())
    }

    fn dr_read(&mut self, bytes: usize, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match self.mode() {
            INDIRECT_READ if self.fifo.len() < bytes && self.running => {
                cx.defer()?;
                self.waiting = Some(Waiting::Read(bytes));
                Ok(0)
            }
            INDIRECT_READ => {
                if self.fifo.len() < bytes {
                    let by = "a read of an OCTOSPI's or HSPI's DR beyond the data of the command";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                // The FIFO has room again.
                cx.wake();
                Ok(self.fifo_take(bytes))
            }
            POLLING => {
                let Some((status, is_new)) = &mut self.status else {
                    return undefined("an OCTOSPI's or HSPI's DR before the first status was read");
                };
                *is_new = false;
                Ok(*status)
            }
            // Section 28.4.15: "Any access to OCTOSPI_DR in this mode returns
            // zero."
            MEMORY_MAPPED => Ok(0),
            _ => undefined("a read of an OCTOSPI's or HSPI's DR in indirect-write mode"),
        }
    }

    fn dr_write(
        &mut self,
        value: u32,
        bytes: usize,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match self.mode() {
            MEMORY_MAPPED => return Ok(()),
            INDIRECT_WRITE if !self.is_on() => {
                return refused("a write of an OCTOSPI's or HSPI's DR while EN is clear");
            }
            INDIRECT_WRITE if self.get(reg::CCR) & DMODE == 0 => {
                return undefined(
                    "a write of an OCTOSPI's or HSPI's DR for a command without data",
                );
            }
            INDIRECT_WRITE => {}
            _ => return undefined("a write of an OCTOSPI's or HSPI's DR in a mode that reads"),
        }
        if self.fifo.len() + bytes > self.interface.fifo {
            // Only a command that runs has it full.
            cx.defer()?;
            self.waiting = Some(Waiting::Write(value, bytes));
            return Ok(());
        }
        self.fifo_put(value, bytes);
        self.trigger(Trigger::Data, cx)
    }

    /// Read the memory in memory-mapped mode.
    fn memory_read(
        &mut self,
        address: u32,
        bytes: usize,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        // Section 28.4.17 has "an AHB slave error" for these.
        let has_data = self.get(reg::CCR) & DMODE != 0;
        if !self.is_mapped(address, bytes) || !has_data {
            return Err(PeripheralFault::BadDataAddress { addr: self.window + address });
        }
        let is_refill = !cx.outside() && cx.shared::<Shared>().u5.dcache.is_enabled();
        if is_refill && self.get(reg::DCR2) & WRAPSIZE != 0 {
            return refused(
                "an OCTOSPI's or HSPI's wrapped reads (DCR2 WRAPSIZE), as DCACHE1 refills its \
                 lines",
            );
        }
        if !self.running || self.is_writing {
            let format = self.format()?;
            if format.address.is_none() {
                return undefined(UNADDRESSED);
            }
        }
        if !self.running {
            self.misaligned_check(cx);
            self.memory_read_from(address);
            self.start(Job::MemoryMapped);
        }
        let word = address & !3;
        let is_skipped = self.skipped.replace(word + 4) == Some(word);
        if (address + bytes as u32).is_multiple_of(4) || is_refill {
            self.skipped = None;
        }
        if let Some(value) = self.memory_take(address, bytes) {
            // The FIFO may have room again.
            cx.wake();
            return self.memory_pass(address, bytes, !cx.outside(), value, cx);
        }
        if is_skipped && self.corrupts_skipped {
            let by = "a read of an OCTOSPI's memory right after one that left bytes of the word \
                      before, which may return wrong data (ES0499 rev 12 sections 2.6.5 and \
                      2.6.7, ES0553 rev 6 section 2.5.6)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        cx.defer()?;
        self.waiting = Some(Waiting::Memory(address, bytes, !cx.outside()));
        Ok(0)
    }

    /// Whether the memory is in its window, and has `bytes` bytes at `address`:
    /// the others are errors on the bus.
    fn is_mapped(&self, address: u32, bytes: usize) -> bool {
        let is_beyond = u64::from(address) + bytes as u64 > self.window_bytes();
        self.is_on() && self.mode() == MEMORY_MAPPED && !is_beyond && self.stopping.is_none()
    }

    /// Have the FIFO take what is read from the memory from `address` on. A
    /// read on eight lines at double transfer rate is from an even one.
    fn memory_read_from(&mut self, address: u32) {
        let unit = self.format().map_or(1, |format| format.unit() as u32);
        self.head = address & !(unit - 1);
        self.fifo.clear();
        self.wrong.clear();
        self.is_writing = false;
        self.skipped = None;
    }

    /// Write the memory in memory-mapped mode.
    fn memory_write(
        &mut self,
        address: u32,
        bytes: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let addr = self.window + address;
        // ES0587 rev 6 section 2.3.1: with DQSE clear, there is "an error
        // response for every memory-mapped write request".
        let is_writable = self.get(reg::WCCR) & DMODE != 0 && self.get(reg::WCCR) & DQSE != 0;
        if !self.is_mapped(address, bytes) || !is_writable {
            return Err(PeripheralFault::BadDataAddress { addr });
        }
        if let Some(index) = self.index
            && cx.shared::<Shared>().u5.otfdecs[index].decrypts(addr)?
        {
            return refused("a write to an OCTOSPI's memory in a region that an OTFDEC decrypts");
        }
        if !self.running || !self.is_writing {
            if self.write_format()?.address.is_none() {
                return undefined(UNADDRESSED);
            }
            // What was read ahead is of no use any more.
            self.fifo.clear();
            self.is_writing = true;
        }
        if !self.running {
            self.misaligned_check(cx);
            self.start(Job::MemoryMapped);
        }
        if self.memory_put(address, value, bytes) {
            cx.wake();
        } else {
            cx.defer()?;
            self.waiting = Some(Waiting::MemoryWrite(address, value, bytes));
        }
        if !cx.outside() {
            cx.shared_mut::<Shared>().u5.dcache.write(addr, bytes, value);
        }
        Ok(())
    }

    /// Pass what the memory has at `address` on to the bus: the OTFDEC decrypts
    /// it, and DCACHE1 has what the core reads.
    fn memory_pass(
        &mut self,
        address: u32,
        bytes: usize,
        by_core: bool,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let addr = self.window + address;
        let asked = address..address + bytes as u32;
        for (_, finding) in self.wrong.extract_if(.., |(at, _)| asked.contains(at)) {
            cx.report(finding);
        }
        let mut value = value;
        if let (Some(index), Some(event)) = (self.index, &self.otfdec_event) {
            event.clock_check(addr, cx)?;
            let otfdec = &mut cx.shared_mut::<Shared>().u5.otfdecs[index];
            value = otfdec.decrypt(addr, bytes as u32, value)?;
        }
        if by_core {
            cx.shared_mut::<Shared>().u5.dcache.read(addr, bytes, value)?;
        }
        if let Some(event) = &mut self.otfdec_event {
            event.pass_on(cx);
        }
        Ok(value)
    }

    /// Take an access to the window while the OTFDEC encrypts, which cuts the
    /// bus off from the OCTOSPI (RM0456 rev 7 section 52.5.3).
    fn encrypt(
        &mut self,
        address: u32,
        size: Size,
        plain: Option<u32>,
        cx: &mut BusCx,
    ) -> Result<u32, PeripheralFault> {
        let addr = self.window + address;
        let (Some(index), Some(event)) = (self.index, &mut self.otfdec_event) else {
            unreachable!("the HSPI has no OTFDEC")
        };
        event.clock_check(addr, cx)?;
        let shared = cx.shared_mut::<Shared>();
        if shared.u5.dcache.is_enabled() {
            return undefined("an access to a region that an OTFDEC encrypts with DCACHE1 enabled");
        }
        let value = match plain {
            Some(value) => shared.u5.otfdecs[index].plain_write(addr, size, value).map(|()| 0),
            None => shared.u5.otfdecs[index].cipher_read(addr, size),
        }?;
        event.pass_on(cx);
        Ok(value)
    }

    /// The register that an access is to, or the address in the memory.
    fn target(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<Target, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("an OCTOSPI or HSPI with its clock disabled in RCC");
        }
        let otfdecs = &cx.shared::<Shared>().u5.otfdecs;
        let encrypts = self.index.is_some_and(|index| otfdecs[index].encrypts());
        if (self.window..=self.window + (WINDOW_SIZE - 1)).contains(&addr) {
            return Ok(match encrypts {
                true => Target::Encrypted(addr - self.window),
                false => Target::Memory(addr - self.window),
            });
        }
        if encrypts {
            // Section 52.6.1: "When ENC bit is set, no access to OCTOSPI must
            // be done".
            return undefined("an access to an OCTOSPI's registers with OTFDEC_CR's ENC set");
        }
        let offset = addr - self.base;
        match size {
            _ if offset == reg::DR => Ok(Target::Data),
            Size::Word => Ok(Target::Register(offset)),
            _ if offset & !3 == reg::DR => {
                // Section 28.7.10.
                refused(
                    "an access to an OCTOSPI's or HSPI's DR that is not \"aligned to the \
                         bottom\"",
                )
            }
            _ => refused(NARROW),
        }
    }
}

/// What an access is to.
enum Target {
    Register(u32),
    /// OCTOSPI_DR.
    Data,
    Memory(u32),
    /// The same, while the OTFDEC encrypts.
    Encrypted(u32),
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let target = self.target(addr, size, cx)?;
        let bytes = size.bytes() as usize;
        self.noting(cx, |regs, cx| match target {
            Target::Memory(address) => regs.memory_read(address, bytes, cx),
            Target::Encrypted(address) => regs.encrypt(address, size, None, cx),
            Target::Data => regs.dr_read(bytes, cx),
            Target::Register(reg::CR) => Ok(regs.cr),
            Target::Register(reg::SR) => Ok(regs.sr()),
            // Write-only.
            Target::Register(reg::FCR) => Ok(0),
            Target::Register(offset) => match STORED.iter().position(|stored| stored.0 == offset) {
                Some(index) => Ok(regs.stored[index]),
                None => regs.calibration_read(offset),
            },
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
        let target = self.target(addr, size, cx)?;
        let bytes = size.bytes() as usize;
        self.noting(cx, |regs, cx| match target {
            Target::Memory(address) => regs.memory_write(address, bytes, value, cx),
            Target::Encrypted(address) => regs.encrypt(address, size, Some(value), cx).map(|_| ()),
            Target::Data => regs.dr_write(value, bytes, cx),
            Target::Register(reg::CR) => regs.cr_write(value, cx),
            Target::Register(reg::FCR) if value & !CLEARED != 0 => refused(RESERVED),
            Target::Register(reg::FCR) => {
                regs.flags &= !value;
                Ok(())
            }
            // Read-only.
            Target::Register(reg::SR) => Ok(()),
            Target::Register(offset) => {
                match STORED.iter().position(|stored| stored.0 == offset) {
                    // Section 28.4.15: "any register write operation when BUSY
                    // = 1 has no effect and is not signaled with an error
                    // response."
                    Some(_) if regs.is_busy() => Ok(()),
                    Some(index) => regs.stored_write(index, value, cx),
                    None => regs.calibration_write(offset, value),
                }
            }
        })
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        if self.is_requesting() { 1 << self.irq } else { 0 }
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().gates.hold_set(self.gate, Hold::Idle);
        self.calibrate(None, cx);
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod tests;
