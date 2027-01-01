//! The two-wire interface. DS40002204A chapter 26.
//!
//! The master, in [`master`], and the slave, in [`slave`], work side by side on
//! the same pins, so that the master can address the slave of the same chip.
//! Both pull SCL and SDA low or let them go. The port keeps the pull-ups.
//!
//! # The state of the bus
//!
//! While the master is on, a START and a STOP change it as figure 26-4 has
//! them. A START of another master leaves an unknown state unknown. Those that
//! do not follow a multiple of nine bits, and a STOP right after a START, set
//! BUSERR of the master and of the slave, but not those that the master makes
//! itself.
//!
//! # Holding SCL
//!
//! What ends a byte sets a flag, and the TWI holds SCL low until the firmware
//! answers. The datasheet has several accesses clear the flags, some of which
//! answer nothing: reading MDATA or SDATA other than in smart mode, writing
//! SDATA likewise, and the command RECVTRANS of a master that sends. After
//! those SCL stays low until the command or the byte comes, as section 26.5.9
//! has it: "the slave always waits for a new slave command before continuing".
//!
//! # Silicon errata
//!
//! - [`Erratum::TwiTimeOut`] and [`Erratum::TwiQuickCommand`]: TIMEOUT and QCEN
//!   of MCTRLA read as 0 whatever is written.
//! - [`Erratum::TwiStart`]: a write of MADDR within two cycles of the one that
//!   enables the master faults.
//! - [`Erratum::TwiExtraPulse`]: a master in smart mode gives a clock pulse
//!   more after it has sent a NACK, with SDA let go, which the errata do not
//!   say.
//!
//! # Not modelled
//!
//! These fault: TIMEOUT, as no document says what an inactive bus is and how
//! the time depends on the baud rate, the command REPSTART, as none says which
//! address follows, clearing RIF, WIF, DIF or APIF by writing a one while SCL
//! is held for them, a collision of the slave, the general call address with
//! the read bit, a START on a bus that is idle and low, sleep modes that stop
//! the clock while the master is at work, and settings that are to be made
//! before the TWI is enabled. The filter of the inputs is not modelled.

mod master;
mod slave;

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Time, first, join};
use microsim_core::{Finding, PeripheralFault};

use super::description::ModelledRegister;
use super::errata::{Errata, Erratum};
use super::pins::{Drives, Input, Output, Shared};

const CTRLA: u32 = 0x00;
const DBGCTRL: u32 = 0x02;
const MCTRLA: u32 = 0x03;
const MCTRLB: u32 = 0x04;
const MSTATUS: u32 = 0x05;
const MBAUD: u32 = 0x06;
const MADDR: u32 = 0x07;
const MDATA: u32 = 0x08;
const SCTRLA: u32 = 0x09;
const SCTRLB: u32 = 0x0A;
const SSTATUS: u32 = 0x0B;
const SADDR: u32 = 0x0C;
const SDATA: u32 = 0x0D;
const SADDRMASK: u32 = 0x0E;

const fn zeroed(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers. Section 26.4.
pub const REGISTERS: &[ModelledRegister] = &[
    zeroed("CTRLA", CTRLA),
    zeroed("DBGCTRL", DBGCTRL),
    zeroed("MCTRLA", MCTRLA),
    zeroed("MCTRLB", MCTRLB),
    zeroed("MSTATUS", MSTATUS),
    zeroed("MBAUD", MBAUD),
    zeroed("MADDR", MADDR),
    zeroed("MDATA", MDATA),
    zeroed("SCTRLA", SCTRLA),
    zeroed("SCTRLB", SCTRLB),
    zeroed("SSTATUS", SSTATUS),
    zeroed("SADDR", SADDR),
    zeroed("SDATA", SDATA),
    zeroed("SADDRMASK", SADDRMASK),
];

/// The bits of CTRLA. Section 26.5.1.
const SDASETUP: u8 = 1 << 4;
const SDAHOLD: u8 = 0b11 << 2;
const FMPEN: u8 = 1 << 1;

/// BUSERR of MSTATUS and SSTATUS.
const BUSERR: u8 = 1 << 2;

/// The interrupts.
#[derive(Clone, Copy, Debug)]
pub struct Interrupts {
    pub slave: u32,
    pub master: u32,
}

/// The TWI's signals.
#[derive(Clone, Debug)]
pub struct Wires {
    pub scl: Output,
    pub scl_in: Input,
    pub sda: Output,
    pub sda_in: Input,
}

/// SCL or SDA.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Line {
    Scl,
    Sda,
}

/// Who pulls a line low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Side {
    Master,
    Slave,
}

/// BUSSTATE. Section 26.5.5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BusState {
    Unknown,
    Idle,
    Owner,
    Busy,
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    errata: Errata,
    interrupts: Interrupts,
    wires: Wires,
    ctrla: u8,
    dbgctrl: u8,
    /// Which side pulls which line low.
    pulls: [[bool; 2]; 2],
    state: BusState,
    /// The cycle of the last STOP.
    stopped: Option<u64>,
    /// The master is about to see a START or STOP of its own.
    is_own: bool,
    master: master::Regs,
    slave: slave::Regs,
    /// The main clock stands still for the CPU.
    asleep: bool,
}

pub type Twi = Async<Regs>;

/// The TWI at `base`.
pub fn new(base: u16, interrupts: Interrupts, wires: Wires, errata: Errata) -> Twi {
    let regs = Regs {
        base: base.into(),
        errata,
        interrupts,
        wires,
        ctrla: 0,
        dbgctrl: 0,
        pulls: [[false; 2]; 2],
        state: BusState::Unknown,
        stopped: None,
        is_own: false,
        master: master::Regs::default(),
        slave: slave::Regs::default(),
        asleep: false,
    };
    // The others see what the first makes of the bus.
    Async::new(regs, |cx| async move {
        join(monitor(&cx), join(master::behaviour(&cx), slave::behaviour(&cx))).await;
    })
}

/// The lines as someone last saw them.
struct Seen<'a> {
    cx: &'a Cx<Regs>,
    nets: Vec<NetId>,
    scl: Level,
    sda: Level,
}

/// What happened to the lines. SCL rises with SDA high or low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Event {
    Rise(bool),
    Fall,
    Start,
    Stop,
}

impl<'a> Seen<'a> {
    fn new(cx: &'a Cx<Regs>) -> Seen<'a> {
        let nets = cx.regs(|regs| {
            let Wires { scl_in, sda_in, .. } = &regs.wires;
            scl_in.nets().chain(sda_in.nets()).collect()
        });
        let level = |line| cx.access(|regs, bus| regs.level(line, bus));
        Seen { cx, nets, scl: level(Line::Scl), sda: level(Line::Sda) }
    }

    /// What a line has now, with a finding if that has become unclear.
    fn look(&self, line: Line, seen: Level) -> Level {
        self.cx.access(|regs, bus| {
            let level = regs.level(line, bus);
            if level != seen {
                regs.level_check(line, level, bus);
            }
            level
        })
    }

    /// Whether something happened since the last look. A line at an unclear
    /// level counts as high.
    fn event(&mut self) -> Option<Event> {
        let is_high = |level| level != Level::Low;
        let scl = self.look(Line::Scl, self.scl);
        let sda = self.look(Line::Sda, self.sda);
        let was_scl = is_high(std::mem::replace(&mut self.scl, scl));
        let was_sda = is_high(std::mem::replace(&mut self.sda, sda));
        match (was_scl, is_high(scl), was_sda, is_high(sda)) {
            (false, true, _, sda) => Some(Event::Rise(sda)),
            (true, false, ..) => Some(Event::Fall),
            (true, true, true, false) => Some(Event::Start),
            (true, true, false, true) => Some(Event::Stop),
            _ => None,
        }
    }

    /// Wait until a line changes, a register is written, or the cycle `until`.
    async fn wait(&self, until: Option<u64>) {
        let mut waits: Vec<Wait<_>> = vec![self.cx.written()];
        waits.extend(self.nets.iter().map(|&net| self.cx.changed(net)));
        waits.extend(until.map(|cycle| self.cx.until(cycle)));
        first(waits).await;
    }
}

/// Follow the state of the bus while the master is on.
async fn monitor(cx: &Cx<Regs>) {
    loop {
        while !cx.regs(|regs| regs.master.is_on()) {
            cx.written().await;
        }
        let mut seen = Seen::new(cx);
        // How often SCL has risen since the last START.
        let mut bits: Option<u64> = None;
        while cx.regs(|regs| regs.master.is_on()) {
            match seen.event() {
                Some(Event::Rise(_)) => bits = bits.map(|bits| bits + 1),
                Some(event @ (Event::Start | Event::Stop)) => {
                    let is_misplaced = bits.is_some_and(|bits| bits % 9 != 1);
                    bits = (event == Event::Start).then_some(0);
                    cx.access(|regs, bus| regs.condition(event, is_misplaced, bus));
                }
                Some(Event::Fall) | None => {}
            }
            seen.wait(None).await;
        }
    }
}

impl Regs {
    /// What `line` has now.
    fn level(&self, line: Line, cx: &mut BusCx) -> Level {
        let input = match line {
            Line::Scl => &self.wires.scl_in,
            Line::Sda => &self.wires.sda_in,
        };
        match input.pin(cx.shared::<Shared>()) {
            Ok(pin) => cx.nets.reading_at(pin.input, cx.time()),
            Err(fault) => {
                cx.fault(fault);
                Level::High
            }
        }
    }

    /// Report `level` of `line` if it is not a plain one.
    fn level_check(&self, line: Line, level: Level, cx: &mut BusCx) {
        let input = if line == Line::Scl { &self.wires.scl_in } else { &self.wires.sda_in };
        if let Ok(pin) = input.pin(cx.shared::<Shared>())
            && let Some(finding) = Finding::unclear_input(level, pin.net, cx.time(), "the TWI")
        {
            cx.report(finding);
        }
    }

    /// Have `side` pull `line` low, or let it go.
    fn pull(&mut self, side: Side, line: Line, low: bool, cx: &mut BusCx) {
        let is_low = |regs: &Regs| regs.pulls.iter().any(|lines| lines[line as usize]);
        let was_low = is_low(self);
        self.pulls[side as usize][line as usize] = low;
        let sinks = is_low(self);
        if sinks != was_low {
            let output = if line == Line::Scl { &self.wires.scl } else { &self.wires.sda };
            output.drive(Drives { sinks, ..Drives::default() }, cx);
        }
    }

    /// Have `side` let go of both lines.
    fn release(&mut self, side: Side, cx: &mut BusCx) {
        self.pull(side, Line::Scl, false, cx);
        self.pull(side, Line::Sda, false, cx);
    }

    /// The cycles from the fall of SCL to a change of SDA of `side`. Table
    /// 36-21, by its typical values.
    fn hold_cycles(&self, side: Side, cx: &BusCx) -> u64 {
        let setting = usize::from((self.ctrla & SDAHOLD) >> 2);
        let hold = Time::from_ns([150, 200, 400, 550][setting]);
        let cycle = cx.clock.time_of_edge(cx.cycle + 1) - cx.time();
        let cycles = hold.as_ps().div_ceil(cycle.as_ps());
        // "4 x tCLK_PER" for a master.
        cycles.max(if side == Side::Master { 4 } else { 1 })
    }

    /// A START or a STOP is on the bus. Section 26.3.2.2.2.
    fn condition(&mut self, event: Event, is_misplaced: bool, cx: &mut BusCx) {
        if event == Event::Stop {
            self.stopped = Some(cx.cycle);
        }
        if std::mem::take(&mut self.is_own) {
            if event == Event::Stop {
                self.state = BusState::Idle;
            }
            return;
        }
        if is_misplaced {
            self.master.error_set();
            self.slave.error_set();
        }
        let was = self.state;
        self.state = match (event, was) {
            (Event::Stop, _) => BusState::Idle,
            (_, BusState::Unknown) => BusState::Unknown,
            _ => BusState::Busy,
        };
        if was == BusState::Owner {
            self.master_lose(cx);
        }
    }

    fn is_enabled(&self) -> bool {
        self.master.is_on() || self.slave.is_on()
    }

    fn ctrla_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        let value = value & (SDASETUP | SDAHOLD | FMPEN);
        if value != self.ctrla && self.is_enabled() {
            return Err(PeripheralFault::Undefined {
                what: "a change of TWI.CTRLA with the TWI enabled, which has to come before",
            });
        }
        self.ctrla = value;
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = match addr - self.base {
            CTRLA => self.ctrla,
            DBGCTRL => self.dbgctrl,
            offset @ MCTRLA..=MDATA => self.master_read(offset, cx)?,
            offset @ SCTRLA..=SADDRMASK => self.slave_read(offset, cx)?,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        };
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        match addr - self.base {
            CTRLA => self.ctrla_write(value),
            // What halts the TWI while a debugger halts the CPU, which the
            // simulation does not do to a chip.
            DBGCTRL => {
                self.dbgctrl = value & 1;
                Ok(())
            }
            offset @ MCTRLA..=MDATA => self.master_write(offset, value, cx),
            offset @ SCTRLA..=SADDRMASK => self.slave_write(offset, value, cx),
            _ => Err(PeripheralFault::BadDataAddress { addr }),
        }
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let slave = self.slave.is_requesting(cycle, self.asleep);
        let master = self.master.is_requesting(cycle);
        u64::from(slave) << self.interrupts.slave | u64::from(master) << self.interrupts.master
    }

    /// The access of a data register, which is an answer in smart mode, wakes
    /// the function with this.
    fn signal(&mut self, _: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }

    /// "The master will stop operation in all sleep modes", and the slave goes
    /// on: section 26.3.5. Idle mode has the interrupt of the master wake the
    /// chip (table 11-1), so that the master is taken to go on in it.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        self.asleep = mode.is_some();
        if self.asleep && self.master.is_at_work() {
            return Err(PeripheralFault::Unmodelled {
                what: "a sleep mode that stops the clock while the TWI is at work as master",
            });
        }
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

/// Have the function run, though nothing was written.
fn wake(base: u32, cx: &mut BusCx) {
    cx.peripheral_signal(base, Signal { number: 0, data: [0; 2] });
}

#[cfg(test)]
mod tests;
