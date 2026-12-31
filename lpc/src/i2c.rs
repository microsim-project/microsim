//! The I2C function of a Flexcomm interface: UM11126 rev 2.8 chapter 32.
//!
//! # What is modelled
//!
//! The master and the slave, together or alone, in Standard-mode, Fast-mode and
//! Fast-mode Plus: repeated starts, clock stretching, arbitration, the four
//! slave addresses with the qualifier, both time-outs and their interrupts.
//!
//! With MSTDMA or SLVDMA the DMA has the data: the state to receive or to
//! transmit is a request to it, and no longer pending, and its read or write of
//! the data goes on with the next byte. The automatic operation acknowledges an
//! address, or ignores it, without the program. With AUTONACK that goes for all
//! four addresses, by table 621, where table 627 only has the first. Table 627
//! has SLVPENDING for an address that is acknowledged so. Table 619 has it go
//! "without intervention", as here.
//!
//! A fault when selected: the monitor and High-speed mode. So are commands in a
//! state that the manual does not have them for, SLVNACK in the state to
//! transmit, a line on two pins at once and a change of CLKDIV or MSTTIME while
//! the master is at work.
//!
//! # Timing model
//!
//! A unit is CLKDIV + 1 periods of the function clock. The master holds SCL low
//! for MSTSCLLOW + 2 units, and leaves it high for MSTSCLHIGH + 2, counted from
//! when the line is high. "I2C bus specification parameters tBUF and tSU;STA
//! have the same values" as the low time, and "tSU;STO and tHD;STA" as the high
//! one (table 617). SDA is read as SCL rises.
//!
//! Section 32.7.2.1 also has "DIVVAL must be 1", but its table 626 has 14. Any
//! value works here.
//!
//! Master and slave change SDA a unit after SCL falls, and release a stretched
//! SCL no less than a unit after they changed SDA, as section 32.7.2.1 has it
//! for the slave. MSTPENDING and SLVPENDING are set as SCL falls: after the
//! acknowledge of an address or of transmitted data, and before that of what is
//! received.
// TODO: measure on hardware: when SDA changes after SCL falls, when it is read,
// how long the interface takes to see a line change, when MSTPENDING is set
// after a stop, whether MSTSTART in the state to receive sends a NACK first, as
// MSTSTOP does (the model: yes), and what MSTCONTINUE does in the idle state
// (the model: clear the error flags, and a fault without one). And of the
// automatic operation: whether SLVPENDING shows for an address that is
// acknowledged, and what AUTONACK does with the addresses 1 to 3. And what a
// write of a byte to MSTDAT does without MSTDMA.

use std::pin::Pin;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{first, join};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::Shared;
use crate::bus::{Bus, Modelled, Refused};
use crate::clocks::Function;
use crate::fifos::check;
use crate::flexcomm::{Flexcomm, is_clocked};
use crate::pads::{CTS, INTERFACES, LINES, Line, LineId, RTS, RXD, TXD, line_doubt};

const CFG: u32 = 0x800;
const STAT: u32 = 0x804;
const INTENSET: u32 = 0x808;
const INTENCLR: u32 = 0x80C;
const TIMEOUT: u32 = 0x810;
const CLKDIV: u32 = 0x814;
const INTSTAT: u32 = 0x818;
const MSTCTL: u32 = 0x820;
const MSTTIME: u32 = 0x824;
const MSTDAT: u32 = 0x828;
const SLVCTL: u32 = 0x840;
const SLVDAT: u32 = 0x844;
const SLVADR0: u32 = 0x848;
const SLVADR3: u32 = 0x854;
const SLVQUAL0: u32 = 0x858;

/// The registers (table 606).
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CFG", offset: CFG, reset: Some(0) },
    Modelled { name: "STAT", offset: STAT, reset: Some(MSTPENDING | SLVNOTSTR) },
    Modelled { name: "INTENSET", offset: INTENSET, reset: Some(0) },
    Modelled { name: "INTENCLR", offset: INTENCLR, reset: None },
    Modelled { name: "TIMEOUT", offset: TIMEOUT, reset: Some(0xFFFF) },
    Modelled { name: "CLKDIV", offset: CLKDIV, reset: Some(0) },
    Modelled { name: "INTSTAT", offset: INTSTAT, reset: Some(0) },
    Modelled { name: "MSTCTL", offset: MSTCTL, reset: Some(0) },
    Modelled { name: "MSTTIME", offset: MSTTIME, reset: Some(0x77) },
    Modelled { name: "MSTDAT", offset: MSTDAT, reset: Some(0) },
    Modelled { name: "SLVCTL", offset: SLVCTL, reset: Some(0) },
    Modelled { name: "SLVDAT", offset: SLVDAT, reset: Some(0) },
    Modelled { name: "SLVADR0", offset: SLVADR0, reset: Some(SADISABLE) },
    Modelled { name: "SLVADR1", offset: 0x84C, reset: Some(SADISABLE) },
    Modelled { name: "SLVADR2", offset: 0x850, reset: Some(SADISABLE) },
    Modelled { name: "SLVADR3", offset: SLVADR3, reset: Some(SADISABLE) },
    Modelled { name: "SLVQUAL0", offset: SLVQUAL0, reset: Some(0) },
];

/// What PID of the interface reads as with this function (table 606).
pub(crate) const ID: u32 = 0xE030_1300;

/// CFG (table 607).
const MSTEN: u32 = 1 << 0;
const SLVEN: u32 = 1 << 1;
const TIMEOUTEN: u32 = 1 << 3;
const CFG_BITS: u32 = MSTEN | SLVEN | TIMEOUTEN;
const CFG_UNMODELLED: [(u32, &str); 2] = [
    (1 << 2 | 1 << 4, "the monitor of an I2C (MONEN, MONCLKSTR)"),
    (1 << 5, "the High-speed mode of an I2C (HSCAPABLE)"),
];

/// STAT (table 608), INTENSET, INTENCLR and INTSTAT.
const MSTPENDING: u32 = 1 << 0;
const MSTSTATE_AT: u32 = 1;
const MSTARBLOSS: u32 = 1 << 4;
const MSTSTSTPERR: u32 = 1 << 6;
const SLVPENDING: u32 = 1 << 8;
const SLVSTATE_AT: u32 = 9;
const SLVNOTSTR: u32 = 1 << 11;
const SLVIDX_AT: u32 = 12;
const SLVSEL: u32 = 1 << 14;
const SLVDESEL: u32 = 1 << 15;
const EVENTTIMEOUT: u32 = 1 << 24;
const SCLTIMEOUT: u32 = 1 << 25;
/// Those that stay until the program clears them.
const LATCHED: u32 = MSTARBLOSS | MSTSTSTPERR | SLVDESEL | EVENTTIMEOUT | SCLTIMEOUT;
const INTERRUPTS: u32 = LATCHED | MSTPENDING | SLVPENDING | SLVNOTSTR;
const MONITOR_INTERRUPTS: (u32, &str) =
    (1 << 16 | 1 << 17 | 1 << 19, "the interrupts of the monitor of an I2C");

/// MSTCTL (table 616).
const MSTCONTINUE: u32 = 1 << 0;
const MSTSTART: u32 = 1 << 1;
const MSTSTOP: u32 = 1 << 2;
const MSTDMA: u32 = 1 << 3;

/// MSTTIME (table 617).
const MSTSCLHIGH_AT: u32 = 4;
const MSTTIME_BITS: u32 = 0x77;

/// SLVCTL (table 619).
const SLVCONTINUE: u32 = 1 << 0;
const SLVNACK: u32 = 1 << 1;
const SLVDMA: u32 = 1 << 3;
const AUTOACK: u32 = 1 << 8;
const AUTOMATCHREAD: u32 = 1 << 9;

/// SLVADRn (tables 621 and 622).
const SADISABLE: u32 = 1 << 0;
/// Only SLVADR0 has it.
const AUTONACK: u32 = 1 << 15;
/// SLVQUAL0 (table 623).
const QUALMODE0: u32 = 1 << 0;

/// "Fast-mode Plus, up to 1 Mbits/s" (section 32.2).
const MAX_HZ: u64 = 1_000_000;

const NAMES: [&str; INTERFACES] =
    ["I2C0", "I2C1", "I2C2", "I2C3", "I2C4", "I2C5", "I2C6", "I2C7", "I2C8"];

/// The two lines of the interface that SCL and SDA can be on (table 601).
const SCL: [usize; 2] = [TXD, RTS];
const SDA: [usize; 2] = [RXD, CTS];

/// The states of the master, by their numbers in MSTSTATE.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum MasterState {
    Idle,
    Receive,
    Transmit,
    AddressNacked,
    DataNacked,
}

/// What a program tells the master to do.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Command {
    Continue,
    Start,
    Stop,
}

#[derive(Clone)]
struct Master {
    /// What it waits for, or None while it is at work.
    pending: Option<MasterState>,
    command: Option<Command>,
    /// MSTDMA.
    dma: bool,
    /// MSTDAT as written, and as read.
    transmit: u8,
    received: u8,
    /// It holds the line low.
    scl_low: bool,
    sda_low: bool,
}

impl Master {
    fn new() -> Master {
        Master {
            pending: Some(MasterState::Idle),
            command: None,
            dma: false,
            transmit: 0,
            received: 0,
            scl_low: false,
            sda_low: false,
        }
    }

    /// Whether it waits for the DMA.
    fn is_for_dma(&self) -> bool {
        self.dma && matches!(self.pending, Some(MasterState::Receive | MasterState::Transmit))
    }
}

/// The states of the slave, by their numbers in SLVSTATE.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SlaveState {
    Address,
    Receive,
    Transmit,
}

#[derive(Clone)]
struct Slave {
    /// The state it is in, or was in last.
    state: SlaveState,
    is_pending: bool,
    /// SLVDMA, AUTOACK and AUTOMATCHREAD of SLVCTL.
    control: u32,
    /// Whether to acknowledge, once the program says so.
    answer: Option<bool>,
    /// The address that was matched.
    index: u32,
    is_selected: bool,
    /// SLVDAT as written, and as read.
    transmit: u8,
    received: u8,
    scl_low: bool,
    sda_low: bool,
}

impl Slave {
    fn new() -> Slave {
        Slave {
            state: SlaveState::Address,
            is_pending: false,
            control: 0,
            answer: None,
            index: 0,
            is_selected: false,
            transmit: 0,
            received: 0,
            scl_low: false,
            sda_low: false,
        }
    }

    /// Whether it waits for the DMA.
    fn is_for_dma(&self) -> bool {
        self.is_pending && self.control & SLVDMA != 0 && self.state != SlaveState::Address
    }
}

/// What the automatic operation does with an address (table 627).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Automatic {
    /// Nothing: the program has to answer.
    Off,
    Acknowledge,
    Ignore,
}

#[derive(Clone)]
pub(crate) struct I2c {
    number: usize,
    lines: [Line; LINES.len()],
    cfg: u32,
    /// The [`LATCHED`] flags of STAT.
    flags: u32,
    intenset: u32,
    timeout: u32,
    clkdiv: u32,
    msttime: u32,
    addresses: [u32; 4],
    qualifier: u32,
    master: Master,
    slave: Slave,
    /// "There has been a start condition more recently than a stop condition"
    /// (section 32.7.3).
    is_bus_busy: bool,
    /// The tick of the last stop.
    stopped: Option<u64>,
}

impl I2c {
    pub fn new(number: usize, lines: [Line; LINES.len()]) -> I2c {
        I2c {
            number,
            lines,
            cfg: 0,
            flags: 0,
            intenset: 0,
            timeout: 0xFFFF,
            clkdiv: 0,
            msttime: 0x77,
            addresses: [SADISABLE; 4],
            qualifier: 0,
            master: Master::new(),
            slave: Slave::new(),
            is_bus_busy: false,
            stopped: None,
        }
    }

    /// The name that findings know it by.
    fn name(&self) -> &'static str {
        NAMES[self.number]
    }

    /// Its name, if it is clocking the bus.
    pub fn at_work(&self) -> Option<&'static str> {
        self.master.pending.is_none().then(|| self.name())
    }

    /// Pull the lines low as the master and the slave say. No one drives them
    /// high.
    fn lines_drive(&self, cx: &mut BusCx) {
        let scl_low = self.master.scl_low || self.slave.scl_low;
        let sda_low = self.master.sda_low || self.slave.sda_low;
        for (lines, low) in [(SCL, scl_low), (SDA, sda_low)] {
            for line in lines {
                cx.drive(self.lines[line].out.1, if low { Drive::Low } else { Drive::HighZ });
            }
        }
    }

    /// The nets that SCL and SDA can be read from.
    fn nets(&self) -> [NetId; 4] {
        [SCL[0], SCL[1], SDA[0], SDA[1]].map(|line| self.lines[line].input.0)
    }

    /// The line of the interface that is on a pin, of the two in `lines`, and
    /// its level.
    fn line(&self, lines: [usize; 2], cx: &BusCx) -> (usize, Level) {
        let [first, second] = lines.map(|line| (line, cx.nets.level(self.lines[line].input.0)));
        if first.1 == Level::Floating { second } else { first }
    }

    fn is_high(&self, lines: [usize; 2], cx: &BusCx) -> bool {
        self.line(lines, cx).1 == Level::High
    }

    /// The ticks of a unit of time, a period of the clock behind CLKDIV.
    fn unit(&self) -> u64 {
        u64::from(self.clkdiv + 1)
    }

    /// The ticks for which the master holds SCL low, and leaves it high.
    fn times(&self) -> (u64, u64) {
        let time = |at: u32| self.unit() * u64::from((self.msttime >> at & 7) + 2);
        (time(0), time(MSTSCLHIGH_AT))
    }

    /// STAT.
    fn stat(&self) -> u32 {
        let master = self.master.pending;
        let slave = &self.slave;
        let flag = |set: bool, flag: u32| if set { flag } else { 0 };
        self.flags
            | master.map_or(0, |state| (state as u32) << MSTSTATE_AT)
            // "The MSTPENDING flag is not set when the DMA is handling an
            // event", and SLVPENDING neither.
            | flag(master.is_some() && !self.master.is_for_dma(), MSTPENDING)
            | flag(slave.is_pending && !slave.is_for_dma(), SLVPENDING)
            | (slave.state as u32) << SLVSTATE_AT
            | flag(!slave.scl_low, SLVNOTSTR)
            | slave.index << SLVIDX_AT
            | flag(slave.is_selected, SLVSEL)
    }

    /// INTSTAT.
    fn intstat(&self) -> u32 {
        self.stat() & self.intenset
    }

    pub fn is_requesting(&self) -> bool {
        self.intstat() != 0
    }

    /// Whether it requests a transfer of the DMA as a slave, and as a master.
    pub fn dma_requests(&self) -> (bool, bool) {
        (self.slave.is_for_dma(), self.master.is_for_dma())
    }

    /// Go on with the next byte, as the DMA has read or written one in the
    /// `master` or in the slave: "acknowledges are handled implicitly" (section
    /// 32.7.7).
    fn dma_go_on(&mut self, master: bool, receives: bool, cx: &mut BusCx) {
        if master {
            let is_for_it = self.master.pending
                == Some(if receives { MasterState::Receive } else { MasterState::Transmit });
            if self.master.is_for_dma() && is_for_it {
                (self.master.pending, self.master.command) = (None, Some(Command::Continue));
                cx.wake();
            }
        } else {
            let state = if receives { SlaveState::Receive } else { SlaveState::Transmit };
            if self.slave.is_for_dma() && self.slave.state == state {
                (self.slave.is_pending, self.slave.answer) = (false, Some(true));
                cx.wake();
            }
        }
    }

    /// What the automatic operation does with `byte`, which has the slave
    /// address `index`.
    fn automatic(&mut self, byte: u8, index: u32) -> Automatic {
        let control = self.slave.control;
        let direction = control & AUTOMATCHREAD != 0;
        if control & AUTOACK != 0 && index == 0 && direction == (byte & 1 != 0) {
            self.slave.control = control & !AUTOACK | SLVDMA;
            return Automatic::Acknowledge;
        }
        if self.addresses[0] & AUTONACK != 0 { Automatic::Ignore } else { Automatic::Off }
    }

    /// The number of the slave address that `byte` has in its upper 7 bits, if
    /// one does.
    fn matched(&self, byte: u8) -> Option<u32> {
        let address = u32::from(byte >> 1);
        let matches = |n: usize| {
            let own = self.addresses[n];
            let (lowest, qualifier) = (own >> 1 & 0x7F, self.qualifier >> 1);
            let is_match = match (n, self.qualifier & QUALMODE0) {
                // "Any bit in this field which is set to 1 will cause an
                // automatic match of the corresponding bit".
                (0, 0) => (address ^ lowest) & !qualifier == 0,
                (0, _) if qualifier != 0 => (lowest..=qualifier).contains(&address),
                _ => address == lowest,
            };
            own & SADISABLE == 0 && is_match
        };
        (0..self.addresses.len()).find(|&n| matches(n)).map(|n| n as u32)
    }

    /// Have the slave be selected or not.
    fn slave_select(&mut self, on: bool) {
        // SLVDESEL "is specifically caused by the SLVSEL flag changing from 1
        // to 0".
        if self.slave.is_selected && !on {
            self.flags |= SLVDESEL;
        }
        self.slave.is_selected = on;
    }

    /// Report a function that is given work without a function clock.
    fn clock_check(&self, cx: &mut BusCx) {
        if !is_clocked(self.number, cx) {
            cx.report(Finding::clock_stopped(cx.time(), self.name()));
        }
    }

    /// Read less than a word, which only the data take.
    pub fn narrow_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            MSTDAT | SLVDAT => self.read(offset, cx),
            _ => Err(Refused::Unmodelled("a read of less than a word")),
        }
    }

    /// Write less than a word: the data, with MSTDMA or SLVDMA.
    ///
    /// Section 32.7.1 has "only word writes", but NXP's driver of the DMA,
    /// `fsl_i2c_dma.c`, writes MSTDAT in bytes. So the program can not.
    pub fn narrow_write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            MSTDAT if self.master.dma => self.write(offset, value, cx),
            SLVDAT if self.slave.control & SLVDMA != 0 => self.write(offset, value, cx),
            _ => Err(Refused::Unmodelled("a write of less than a word")),
        }
    }

    pub fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CFG => Ok(self.cfg),
            STAT => Ok(self.stat()),
            INTENSET => Ok(self.intenset),
            TIMEOUT => Ok(self.timeout),
            CLKDIV => Ok(self.clkdiv),
            INTSTAT => Ok(self.intstat()),
            // The bits that start something are only written.
            MSTCTL => Ok(if self.master.dma { MSTDMA } else { 0 }),
            SLVCTL => Ok(self.slave.control),
            MSTTIME => Ok(self.msttime),
            MSTDAT => {
                self.dma_go_on(true, true, cx);
                Ok(self.master.received.into())
            }
            SLVDAT => {
                self.dma_go_on(false, true, cx);
                Ok(self.slave.received.into())
            }
            SLVADR0..=SLVADR3 => Ok(self.addresses[((offset - SLVADR0) / 4) as usize]),
            SLVQUAL0 => Ok(self.qualifier),
            INTENCLR => Err(Refused::Unmodelled("a read of a register that is only written")),
            _ => Err(Refused::NoModel),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            CFG => {
                check(value, CFG_BITS, &CFG_UNMODELLED)?;
                self.configure(value, cx);
            }
            STAT => self.flags &= !(value & LATCHED),
            INTENSET | INTENCLR => {
                check(value, INTERRUPTS, &[MONITOR_INTERRUPTS])?;
                match offset {
                    INTENSET => self.intenset |= value,
                    _ => self.intenset &= !value,
                }
            }
            TIMEOUT => {
                check(value, 0xFFFF, &[])?;
                // "These are hard-wired to 0xF."
                let value = value | 0xF;
                let is_used = self.cfg & TIMEOUTEN != 0 && self.is_bus_busy;
                if value != self.timeout && is_used {
                    return Err(Refused::Unmodelled(
                        "another TIMEOUT of an I2C while time-outs are on and the bus is busy",
                    ));
                }
                self.timeout = value;
            }
            CLKDIV | MSTTIME => {
                check(value, if offset == CLKDIV { 0xFFFF } else { MSTTIME_BITS }, &[])?;
                let at_work = self.master.pending.is_none();
                let register = if offset == CLKDIV { &mut self.clkdiv } else { &mut self.msttime };
                if *register != value && at_work {
                    return Err(Refused::Unmodelled(
                        "another CLKDIV or MSTTIME of an I2C whose master is at work",
                    ));
                }
                *register = value;
            }
            MSTCTL => return self.master_command(value, cx),
            MSTDAT => {
                check(value, 0xFF, &[])?;
                if self.master.pending.is_none() {
                    return Err(Refused::Unmodelled(
                        "a write to MSTDAT of an I2C whose master is at work",
                    ));
                }
                self.master.transmit = value as u8;
                self.dma_go_on(true, false, cx);
            }
            SLVCTL => return self.slave_command(value, cx),
            SLVDAT => {
                check(value, 0xFF, &[])?;
                self.slave.transmit = value as u8;
                self.dma_go_on(false, false, cx);
            }
            SLVADR0..=SLVADR3 => {
                let automatic = if offset == SLVADR0 { AUTONACK } else { 0 };
                check(value, 0xFF | automatic, &[])?;
                self.addresses[((offset - SLVADR0) / 4) as usize] = value;
            }
            SLVQUAL0 => {
                check(value, 0xFF, &[])?;
                self.qualifier = value;
            }
            INTSTAT => {
                return Err(Refused::Unmodelled("a write to a register that is only read"));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// Have CFG be `value`. "When disabled, configurations settings [...] are
    /// not changed, but the [...] function is internally reset."
    fn configure(&mut self, value: u32, cx: &mut BusCx) {
        let changes = value ^ self.cfg;
        self.cfg = value;
        if changes & MSTEN != 0 {
            let Master { transmit, received, .. } = self.master;
            self.master = Master { transmit, received, ..Master::new() };
        }
        if changes & SLVEN != 0 {
            let Slave { transmit, received, .. } = self.slave;
            self.slave = Slave { transmit, received, ..Slave::new() };
        }
        self.lines_drive(cx);
    }

    /// Do what a write of `value` to MSTCTL asks for.
    fn master_command(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        check(value, MSTCONTINUE | MSTSTART | MSTSTOP | MSTDMA, &[])?;
        self.master.dma = value & MSTDMA != 0;
        let command = match value & !MSTDMA {
            0 => return Ok(()),
            MSTCONTINUE => Command::Continue,
            MSTSTART => Command::Start,
            MSTSTOP => Command::Stop,
            _ => return Err(Refused::Unmodelled("more than one command in MSTCTL of an I2C")),
        };
        // "Only write to this register when the master is pending".
        let Some(state) = self.master.pending.filter(|_| self.cfg & MSTEN != 0) else {
            return Err(Refused::Unmodelled(
                "a command in MSTCTL of an I2C whose master is not pending",
            ));
        };
        let errors = self.flags & (MSTARBLOSS | MSTSTSTPERR);
        if command == Command::Continue {
            // "It is also cleared automatically a 1 is written to
            // MSTCONTINUE."
            self.flags &= !errors;
        }
        match (state, command) {
            (_, Command::Start)
            | (MasterState::Receive | MasterState::Transmit, _)
            | (MasterState::AddressNacked | MasterState::DataNacked, Command::Stop) => {}
            (MasterState::Idle, Command::Continue) if errors != 0 => return Ok(()),
            _ => {
                return Err(Refused::Unmodelled(
                    "a command in MSTCTL of an I2C that MSTSTATE does not allow",
                ));
            }
        }
        self.clock_check(cx);
        (self.master.pending, self.master.command) = (None, Some(command));
        Ok(())
    }

    /// Do what a write of `value` to SLVCTL asks for.
    fn slave_command(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        const CONTROL: u32 = SLVDMA | AUTOACK | AUTOMATCHREAD;
        check(value, SLVCONTINUE | SLVNACK | CONTROL, &[])?;
        self.slave.control = value & CONTROL;
        let acknowledges = match value & !CONTROL {
            0 => return Ok(()),
            SLVCONTINUE => true,
            SLVNACK => false,
            _ => return Err(Refused::Unmodelled("more than one command in SLVCTL of an I2C")),
        };
        if !self.slave.is_pending {
            return Err(Refused::Unmodelled(
                "a command in SLVCTL of an I2C whose slave is not pending",
            ));
        }
        if self.slave.state == SlaveState::Transmit && !acknowledges {
            return Err(Refused::Unmodelled("SLVNACK of an I2C slave that transmits"));
        }
        self.clock_check(cx);
        (self.slave.is_pending, self.slave.answer) = (false, Some(acknowledges));
        Ok(())
    }
}

type I2cCx = Cx<Bus<Flexcomm>>;

/// Use the I2C, and what a register access gets.
fn i2c<T>(cx: &I2cCx, access: impl for<'b> FnOnce(&mut I2c, &mut BusCx<'b>) -> T) -> T {
    cx.access(|bus, cx| access(&mut bus.block.i2c, cx))
}

/// Change the I2C's state, and pull its lines low by it.
fn change(cx: &I2cCx, change: impl FnOnce(&mut I2c)) {
    i2c(cx, |i2c, cx| {
        change(i2c);
        i2c.lines_drive(cx);
    });
}

/// The next tick, for what follows a write or a change of a line.
fn next_tick(cx: &I2cCx) -> u64 {
    i2c(cx, |_, cx| cx.next_edge())
}

/// Wait for a line to change, or for the tick `until` if there is one.
async fn lines_changed(cx: &I2cCx, until: Option<u64>) {
    let nets = cx.regs(|bus| bus.block.i2c.nets());
    let mut waits: Vec<_> = nets.into_iter().map(|net| cx.changed(net)).collect();
    waits.extend(until.map(|tick| cx.until(tick)));
    first(waits).await;
}

/// Do what the interface does with this function.
pub(crate) async fn run(cx: &I2cCx) {
    let master = enabled(cx, |i2c| i2c.cfg & MSTEN != 0, || Box::pin(master(cx)));
    let slave = enabled(cx, |i2c| i2c.cfg & SLVEN != 0, || Box::pin(slave(cx)));
    join(bus_watch(cx), join(master, slave)).await;
}

type Task<'a> = Pin<Box<dyn Future<Output = ()> + Send + 'a>>;

/// Run `task` while a function `is_on`. The chip polls the interface after each
/// write, so one that turns it off is seen before the next.
async fn enabled<'a>(cx: &'a I2cCx, is_on: fn(&I2c) -> bool, task: impl Fn() -> Task<'a>) {
    loop {
        let now = cx.regs(|bus| is_on(&bus.block.i2c));
        let over = async {
            while cx.regs(|bus| is_on(&bus.block.i2c)) == now {
                cx.written().await;
            }
        };
        if now {
            let over: Pin<Box<dyn Future<Output = ()> + Send + '_>> = Box::pin(over);
            first([task(), over]).await;
        } else {
            over.await;
        }
    }
}

/// What the lines do.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Event {
    /// SCL rises, with SDA high or not.
    Rise(bool),
    Fall,
    Start,
    Stop,
}

/// The lines as they were at the last event.
struct Wires {
    scl: bool,
    sda: bool,
}

impl Wires {
    fn new(cx: &I2cCx) -> Wires {
        let [scl, sda] = [SCL, SDA].map(|line| i2c(cx, |i2c, cx| i2c.is_high(line, cx)));
        Wires { scl, sda }
    }

    /// What they did since, if something. SDA that changes with SCL is data.
    fn follow(&mut self, cx: &I2cCx) -> Option<Event> {
        let now = Wires::new(cx);
        let before = std::mem::replace(self, now);
        match (before.scl, self.scl) {
            (false, true) => Some(Event::Rise(self.sda)),
            (true, false) => Some(Event::Fall),
            (true, true) if before.sda != self.sda => {
                Some(if self.sda { Event::Stop } else { Event::Start })
            }
            _ => None,
        }
    }

    async fn event(&mut self, cx: &I2cCx) -> Event {
        loop {
            if let Some(event) = self.follow(cx) {
                return event;
            }
            lines_changed(cx, None).await;
        }
    }
}

/// Follow the bus: whether it is busy, the time-outs, and levels that are not
/// clear.
async fn bus_watch(cx: &I2cCx) {
    let mut wires = Wires::new(cx);
    let mut unclear = [false; 2];
    // The last event, and the last fall of SCL if it is low, until they gave a
    // time-out.
    let (mut event_at, mut low_at) = (None, None);
    loop {
        let now = cx.now();
        if let Some(event) = wires.follow(cx) {
            event_at = Some(now);
            low_at = if event == Event::Fall { Some(now) } else { None };
            cx.regs(|bus| {
                let i2c = &mut bus.block.i2c;
                match event {
                    Event::Start => i2c.is_bus_busy = true,
                    Event::Stop => (i2c.is_bus_busy, i2c.stopped) = (false, Some(now)),
                    Event::Rise(_) | Event::Fall => {}
                }
            });
        }
        for (line, unclear) in [SCL, SDA].into_iter().zip(&mut unclear) {
            line_check(cx, line, unclear);
        }
        // "Both types of time-out are generated only when the I2C bus is
        // considered busy".
        let limit = cx.regs(|bus| {
            let i2c = &bus.block.i2c;
            let is_on = i2c.cfg & TIMEOUTEN != 0 && i2c.is_bus_busy;
            is_on.then(|| i2c.unit() * u64::from(i2c.timeout + 1))
        });
        let mut next: Option<u64> = None;
        for (since, flag) in [(&mut event_at, EVENTTIMEOUT), (&mut low_at, SCLTIMEOUT)] {
            let Some(end) = limit.and_then(|limit| Some((*since)? + limit)) else { continue };
            if end <= now {
                cx.regs(|bus| bus.block.i2c.flags |= flag);
                *since = None;
            } else {
                next = Some(next.map_or(end, |next| next.min(end)));
            }
        }
        let nets = cx.regs(|bus| bus.block.i2c.nets());
        let mut waits: Vec<_> = nets.into_iter().map(|net| cx.changed(net)).collect();
        waits.push(cx.written());
        waits.extend(next.map(|tick| cx.until(tick)));
        first(waits).await;
    }
}

/// Report a line that has no clear level while a function is enabled, once, and
/// refuse one on two pins.
fn line_check(cx: &I2cCx, lines: [usize; 2], was_unclear: &mut bool) {
    let is_doubled = i2c(cx, |i2c, cx| {
        let (line, level) = i2c.line(lines, cx);
        let is_unclear = i2c.cfg & (MSTEN | SLVEN) != 0 && level == Level::Unknown;
        if is_unclear && !*was_unclear {
            line_doubt(cx, LineId::flexcomm(i2c.number, line), i2c.name());
        }
        *was_unclear = is_unclear;
        lines.iter().all(|&line| cx.nets.level(i2c.lines[line].input.0) != Level::Floating)
    });
    if is_doubled {
        cx.fault(PeripheralFault::Unmodelled { what: "a line of an I2C on two pins at once" });
    }
}

/// Why a master gives up.
enum Lost {
    /// Another master has the bus.
    Arbitration,
    /// "A start or stop was detected at a time when it is not allowed" (table
    /// 608).
    StartStop,
}

/// Do the transfers of a master.
async fn master(cx: &I2cCx) {
    loop {
        // The registers only take a start in this state.
        command(cx).await;
        let lost = transfer(cx).await;
        change(cx, |i2c| {
            i2c.flags |= match lost {
                Ok(()) => 0,
                Err(Lost::Arbitration) => MSTARBLOSS,
                Err(Lost::StartStop) => MSTSTSTPERR,
            };
            let master = &mut i2c.master;
            (master.scl_low, master.sda_low) = (false, false);
            master.pending = Some(MasterState::Idle);
        });
    }
}

/// Wait for the program's next command to the master.
async fn command(cx: &I2cCx) -> Command {
    loop {
        if let Some(command) = cx.regs(|bus| bus.block.i2c.master.command.take()) {
            return command;
        }
        cx.written().await;
    }
}

/// Have the master be pending in `state`, and wait for the next command.
async fn pend(cx: &I2cCx, state: MasterState) -> Command {
    cx.regs(|bus| bus.block.i2c.master.pending = Some(state));
    command(cx).await
}

/// Do a transfer, from the start that the program asked for to a stop.
async fn transfer(cx: &I2cCx) -> Result<(), Lost> {
    let mut clock = Clock::start(cx).await?;
    loop {
        // The registers do not take another MSTDAT meanwhile.
        let address = cx.regs(|bus| bus.block.i2c.master.transmit);
        let mut next = if !clock.byte_send(address).await? {
            pend(cx, MasterState::AddressNacked).await
        } else if address & 1 != 0 {
            loop {
                let byte = clock.byte_receive().await?;
                cx.regs(|bus| bus.block.i2c.master.received = byte);
                let next = pend(cx, MasterState::Receive).await;
                // A stop is "preceded by a NACK".
                clock.bit_send(next != Command::Continue).await?;
                if next != Command::Continue {
                    break next;
                }
            }
        } else {
            pend(cx, MasterState::Transmit).await
        };
        while next == Command::Continue {
            let byte = cx.regs(|bus| bus.block.i2c.master.transmit);
            let state = match clock.byte_send(byte).await? {
                true => MasterState::Transmit,
                false => MasterState::DataNacked,
            };
            next = pend(cx, state).await;
        }
        match next {
            Command::Stop => return clock.stop().await,
            _ => clock.start_again().await?,
        }
    }
}

/// The master's hold of the bus. SCL is low between its functions.
struct Clock<'a> {
    cx: &'a I2cCx,
    unit: u64,
    low: u64,
    high: u64,
    /// The tick at which SCL fell.
    fell: u64,
}

impl Clock<'_> {
    /// Begin a transfer "at the next allowed time", once the bus was free for
    /// as long as SCL is held low.
    async fn start(cx: &I2cCx) -> Result<Clock<'_>, Lost> {
        let (unit, (low, high)) = i2c(cx, |i2c, cx| {
            let time = cx.time();
            let (low, high) = i2c.times();
            let clock = cx.shared::<Shared>().clocks.function(Function::Flexcomm(i2c.number), time);
            if clock.is_some_and(|(rate, _)| rate.nominal_hz > MAX_HZ * (low + high)) {
                let (kind, by) = (FindingKind::SpeedGrade, "an SCL of an I2C above 1 MHz");
                cx.report(Finding { kind, net: None, time, by, component: () });
            }
            for lines in [SCL, SDA] {
                // A line without a pin.
                let (line, level) = i2c.line(lines, cx);
                if level == Level::Floating {
                    let net = i2c.lines[line].input.0;
                    cx.report(Finding::floating_input(net, time, i2c.name()));
                }
            }
            (i2c.unit(), (low, high))
        });
        loop {
            let (is_free, stopped) = i2c(cx, |i2c, cx| {
                let is_free = !i2c.is_bus_busy && i2c.is_high(SCL, cx) && i2c.is_high(SDA, cx);
                (is_free, i2c.stopped)
            });
            let from = stopped.map_or(0, |stopped| stopped + low).max(next_tick(cx));
            if is_free && from <= cx.now() {
                break;
            }
            lines_changed(cx, is_free.then_some(from)).await;
        }
        let mut clock = Clock { cx, unit, low, high, fell: 0 };
        clock.start_hold().await?;
        Ok(clock)
    }

    /// Pull SDA low while SCL is high, and SCL after it.
    async fn start_hold(&mut self) -> Result<(), Lost> {
        change(self.cx, |i2c| i2c.master.sda_low = true);
        self.hold(self.high).await?;
        self.fall();
        Ok(())
    }

    /// Pull SCL low.
    fn fall(&mut self) {
        change(self.cx, |i2c| i2c.master.scl_low = true);
        self.fell = self.cx.now();
    }

    /// Have SDA be `high`, as far as this master is concerned, and let SCL rise
    /// once it was low for long enough. Whether SDA is high then.
    async fn rise(&mut self, high: bool) -> bool {
        let cx = self.cx;
        let changes = (self.fell + self.unit).max(next_tick(cx));
        cx.until(changes).await;
        change(cx, |i2c| i2c.master.sda_low = !high);
        cx.until((self.fell + self.low).max(changes + self.unit)).await;
        change(cx, |i2c| i2c.master.scl_low = false);
        // A slave or another master may hold it.
        while !i2c(cx, |i2c, cx| i2c.is_high(SCL, cx)) {
            lines_changed(cx, None).await;
        }
        i2c(cx, |i2c, cx| i2c.is_high(SDA, cx))
    }

    /// Leave the lines alone for `count` ticks, or until another master pulls
    /// SCL low.
    async fn hold(&mut self, count: u64) -> Result<(), Lost> {
        let cx = self.cx;
        let mut wires = Wires::new(cx);
        let end = next_tick(cx) + count;
        while cx.now() < end {
            lines_changed(cx, Some(end)).await;
            match wires.follow(cx) {
                Some(Event::Fall) => break,
                // Its own start is still to come on the line.
                Some(Event::Start) if i2c(cx, |i2c, _| i2c.master.sda_low) => {}
                Some(Event::Start | Event::Stop) => return Err(Lost::StartStop),
                Some(Event::Rise(_)) | None => {}
            }
        }
        cx.until(next_tick(cx)).await;
        Ok(())
    }

    /// Clock a bit with SDA `high`, as far as this master is concerned. Whether
    /// it was.
    async fn bit(&mut self, high: bool) -> Result<bool, Lost> {
        let seen = self.rise(high).await;
        self.hold(self.high).await?;
        self.fall();
        Ok(seen)
    }

    /// Send a bit, unless another master sends a low one instead.
    async fn bit_send(&mut self, high: bool) -> Result<(), Lost> {
        if self.rise(high).await != high {
            return Err(Lost::Arbitration);
        }
        self.hold(self.high).await?;
        self.fall();
        Ok(())
    }

    /// Send `byte`. Whether a slave acknowledges it.
    async fn byte_send(&mut self, byte: u8) -> Result<bool, Lost> {
        for n in (0..8).rev() {
            self.bit_send(byte >> n & 1 != 0).await?;
        }
        Ok(!self.bit(true).await?)
    }

    /// Receive a byte, and do not acknowledge it yet.
    async fn byte_receive(&mut self) -> Result<u8, Lost> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.bit(true).await?);
        }
        Ok(byte)
    }

    /// Send a repeated start.
    async fn start_again(&mut self) -> Result<(), Lost> {
        if !self.rise(true).await {
            return Err(Lost::Arbitration);
        }
        self.hold(self.low).await?;
        self.start_hold().await
    }

    /// Send a stop.
    async fn stop(&mut self) -> Result<(), Lost> {
        self.rise(false).await;
        self.hold(self.high).await
    }
}

/// Why a slave leaves a transfer, or does not go on with a byte.
enum Ended {
    Start,
    Stop,
}

/// Take part in the transfers that a master addresses to the slave.
async fn slave(cx: &I2cCx) {
    let mut target = Target { cx, wires: Wires::new(cx) };
    let mut started = false;
    loop {
        while !started {
            started = target.wires.event(cx).await == Event::Start;
        }
        let ended = target.transfer().await;
        change(cx, |i2c| (i2c.slave.scl_low, i2c.slave.sda_low) = (false, false));
        started = matches!(ended, Err(Ended::Start));
        if let Err(Ended::Stop) = ended {
            cx.regs(|bus| bus.block.i2c.slave_select(false));
        }
    }
}

/// The slave's side of the bus.
struct Target<'a> {
    cx: &'a I2cCx,
    wires: Wires,
}

impl Target<'_> {
    /// Take in an address, and what follows it if it is for the slave. Then
    /// there is nothing to do until the next start.
    async fn transfer(&mut self) -> Result<(), Ended> {
        let cx = self.cx;
        let address = self.byte_receive().await?;
        let Some(index) = cx.regs(|bus| bus.block.i2c.matched(address)) else {
            // "It is cleared when another address cycle presents an address
            // that does not match".
            cx.regs(|bus| bus.block.i2c.slave_select(false));
            return Ok(());
        };
        cx.regs(|bus| {
            let slave = &mut bus.block.i2c.slave;
            (slave.index, slave.received) = (index, address);
        });
        let acknowledges = match cx.regs(|bus| bus.block.i2c.automatic(address, index)) {
            Automatic::Off => self.pend(SlaveState::Address, false).await,
            Automatic::Acknowledge => true,
            Automatic::Ignore => {
                cx.regs(|bus| bus.block.i2c.slave_select(false));
                return Ok(());
            }
        };
        cx.regs(|bus| bus.block.i2c.slave_select(acknowledges));
        if !acknowledges {
            self.release().await;
            return Ok(());
        }
        let is_read = address & 1 != 0;
        self.acknowledge(true).await?;
        if is_read {
            loop {
                self.pend(SlaveState::Transmit, true).await;
                if !self.byte_send().await? {
                    // "When the master NACKs slave data".
                    cx.regs(|bus| bus.block.i2c.slave_select(false));
                    return Ok(());
                }
            }
        }
        self.sda_set(false).await;
        loop {
            let byte = self.byte_receive().await?;
            cx.regs(|bus| bus.block.i2c.slave.received = byte);
            let acknowledges = self.pend(SlaveState::Receive, false).await;
            self.acknowledge(acknowledges).await?;
            self.sda_set(false).await;
        }
    }

    /// The next rise or fall of SCL.
    async fn edge(&mut self) -> Result<Event, Ended> {
        match self.wires.event(self.cx).await {
            Event::Start => Err(Ended::Start),
            Event::Stop => Err(Ended::Stop),
            edge => Ok(edge),
        }
    }

    /// Take in 8 bits, until SCL falls after the last.
    async fn byte_receive(&mut self) -> Result<u8, Ended> {
        let (mut byte, mut count) = (0, 0);
        while count < 8 || self.wires.scl {
            if let Event::Rise(bit) = self.edge().await? {
                byte = byte << 1 | u8::from(bit);
                count += 1;
            }
        }
        Ok(byte)
    }

    /// Stretch SCL, which has just fallen, and be pending in `state`. Whether
    /// to acknowledge what came. If this `ends` an acknowledge, let go of SDA
    /// meanwhile.
    async fn pend(&mut self, state: SlaveState, ends: bool) -> bool {
        let cx = self.cx;
        change(cx, |i2c| {
            let slave = &mut i2c.slave;
            (slave.scl_low, slave.is_pending, slave.state) = (true, true, state);
        });
        let answer = async {
            loop {
                if let Some(answer) = cx.regs(|bus| bus.block.i2c.slave.answer.take()) {
                    return answer;
                }
                cx.written().await;
            }
        };
        if ends { join(self.sda_set(false), answer).await.1 } else { answer.await }
    }

    /// Wait for a unit, and have SDA be low or not.
    async fn sda_set(&self, low: bool) {
        self.unit().await;
        change(self.cx, |i2c| i2c.slave.sda_low = low);
    }

    /// Wait for a unit of time.
    async fn unit(&self) {
        let unit = self.cx.regs(|bus| bus.block.i2c.unit());
        self.cx.until(next_tick(self.cx) + unit).await;
    }

    /// Let go of SCL "one clock time of CLKDIV" after the last change of SDA.
    async fn release(&self) {
        self.unit().await;
        change(self.cx, |i2c| i2c.slave.scl_low = false);
    }

    /// Answer a byte, with a low bit if it `is_ack`, until SCL falls after it.
    async fn acknowledge(&mut self, is_ack: bool) -> Result<(), Ended> {
        change(self.cx, |i2c| i2c.slave.sda_low = is_ack);
        self.release().await;
        while self.edge().await? != Event::Fall {}
        Ok(())
    }

    /// Send SLVDAT. Whether the master acknowledges it.
    async fn byte_send(&mut self) -> Result<bool, Ended> {
        let byte = self.cx.regs(|bus| bus.block.i2c.slave.transmit);
        change(self.cx, |i2c| i2c.slave.sda_low = byte & 0x80 == 0);
        self.release().await;
        for n in (0..8).rev() {
            while self.edge().await? != Event::Fall {}
            self.sda_set(n > 0 && byte >> (n - 1) & 1 == 0).await;
        }
        let acknowledged = loop {
            if let Event::Rise(bit) = self.edge().await? {
                break !bit;
            }
        };
        while self.edge().await? != Event::Fall {}
        Ok(acknowledged)
    }
}
