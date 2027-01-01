//! The TWI as master. DS40002204A section 26.3.2.2.
//!
//! # Timing
//!
//! SCL is low for BAUD + 5 cycles from its fall, and high for as many from when
//! it reads high (section 26.3.2.2.1), so that a slave can stretch the clock,
//! or until another master pulls it low. The master changes SDA four cycles
//! after SCL falls, or later by SDAHOLD (table 36-21), and reads it as SCL
//! rises.
//!
//! A START pulls SDA low, and SCL BAUD + 5 cycles later, as long after the last
//! STOP. A repeated START and a STOP let SCL go, and change SDA as long after
//! it reads high.
// TODO: measure on an ATtiny1614 when a START follows the write of MADDR, the
// hold and set-up times of a START and a STOP, and the extra clock pulse of
// smart mode.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::Level;

use super::{
    BUSERR, BusState, Erratum, Line, MADDR, MBAUD, MCTRLA, MCTRLB, MSTATUS, Seen, Side, wake,
};

/// The bits of MCTRLA. Section 26.5.3.
const RIEN: u8 = 1 << 7;
const WIEN: u8 = 1 << 6;
const QCEN: u8 = 1 << 4;
const TIMEOUT: u8 = 0b11 << 2;
const SMEN: u8 = 1 << 1;
const ENABLE: u8 = 1 << 0;

/// The bits of MCTRLB. Section 26.5.4.
const FLUSH: u8 = 1 << 3;
const ACKACT: u8 = 1 << 2;
const MCMD: u8 = 0b11;
const REPSTART: u8 = 1;
const RECVTRANS: u8 = 2;
const STOP: u8 = 3;

/// The bits of MSTATUS. Section 26.5.5.
const RIF: u8 = 1 << 7;
const WIF: u8 = 1 << 6;
const CLKHOLD: u8 = 1 << 5;
const RXACK: u8 = 1 << 4;
const ARBLOST: u8 = 1 << 3;
const BUSSTATE: u8 = 0b11;
const IDLE: u8 = 1;

/// The cycles from the write that enables the master to the first in which a
/// write of MADDR works, with [`Erratum::TwiStart`]. DS80000886C section
/// 2.10.2.
const ENABLING: u64 = 3;

/// What a quick command does not do: "the TWI will accept a Stop command"
/// (section 26.3.3.4).
const QUICK: PeripheralFault = PeripheralFault::Undefined {
    what: "anything but a STOP after a quick command (TWI.MCTRLA.QCEN)",
};

/// What the master holds SCL low for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Held {
    /// The next byte to send.
    Write,
    /// The answer to a byte that came in.
    Read,
    /// The slave that it wants to read from did not acknowledge.
    Refused,
    /// The STOP of a quick command.
    Quick,
}

/// What the master is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Phase {
    #[default]
    Free,
    Shifting,
    Stopping,
    Held(Held),
}

/// What the master is to do.
#[derive(Clone, Copy, Debug)]
enum Action {
    /// A START, or a repeated one, and the address.
    Address(u8),
    Write(u8),
    Read,
    Stop,
}

#[derive(Clone, Copy, Debug)]
struct Order {
    /// Whether to acknowledge the byte that came in, before.
    acknowledge: Option<bool>,
    action: Action,
}

/// The master's registers.
#[derive(Clone, Debug, Default)]
pub struct Regs {
    mctrla: u8,
    acknowledges_not: bool,
    /// The flags of MSTATUS.
    flags: u8,
    mbaud: u8,
    maddr: u8,
    mdata: u8,
    phase: Phase,
    order: Option<Order>,
    /// The cycle in which it was enabled, and in which RIF or WIF was set.
    enabled: u64,
    raised: u64,
    /// How often what it did was cut short.
    cuts: u32,
}

/// The master was disabled, or has lost the bus.
struct Cut;

pub async fn behaviour(cx: &Cx<super::Regs>) {
    loop {
        if let Some(order) = cx.regs(|regs| regs.master.order.take()) {
            // The state is as whatever cut it short has left it.
            let _ = Bus::new(cx).act(order).await;
        } else {
            cx.written().await;
        }
    }
}

/// The master's side of the bus.
struct Bus<'a> {
    seen: Seen<'a>,
    cx: &'a Cx<super::Regs>,
    cuts: u32,
    /// The cycle in which SCL last fell.
    fell: u64,
    /// Half a period of SCL, and how long SDA stays after SCL has fallen.
    half: u64,
    hold: u64,
}

impl<'a> Bus<'a> {
    fn new(cx: &'a Cx<super::Regs>) -> Bus<'a> {
        let (half, hold, cuts) = cx.access(|regs, bus| {
            let half = u64::from(regs.master.mbaud) + 5;
            (half, regs.hold_cycles(Side::Master, bus), regs.master.cuts)
        });
        Bus { seen: Seen::new(cx), cx, cuts, fell: cx.now(), half, hold }
    }

    fn check(&self) -> Result<(), Cut> {
        if self.cx.regs(|regs| regs.master.cuts) == self.cuts { Ok(()) } else { Err(Cut) }
    }

    fn pull(&self, line: Line, low: bool) {
        self.cx.access(|regs, bus| regs.pull(Side::Master, line, low, bus));
    }

    fn is_high(&self, line: Line) -> bool {
        self.cx.access(|regs, bus| regs.level(line, bus)) != Level::Low
    }

    async fn until(&self, cycle: u64) -> Result<(), Cut> {
        while self.cx.now() < cycle {
            self.seen.wait(Some(cycle)).await;
            self.check()?;
        }
        Ok(())
    }

    fn scl_pull(&mut self) {
        self.pull(Line::Scl, true);
        self.fell = self.cx.now();
    }

    /// Let SCL go at the end of its low half, and wait until it is high.
    async fn scl_release(&self) -> Result<(), Cut> {
        self.until(self.fell + self.half.max(self.hold + 1)).await?;
        self.pull(Line::Scl, false);
        while !self.is_high(Line::Scl) {
            self.seen.wait(None).await;
            self.check()?;
        }
        Ok(())
    }

    /// One clock with SDA high or low. SDA as SCL rose. If it is low and was
    /// `sent` high, another master has won the bus.
    async fn clock(&mut self, high: bool, is_sent: bool) -> Result<bool, Cut> {
        self.until(self.fell + self.hold).await?;
        self.pull(Line::Sda, !high);
        self.scl_release().await?;
        let bit = self.is_high(Line::Sda);
        if is_sent && high && !bit {
            return self.lose();
        }
        let end = self.cx.now() + self.half;
        while self.cx.now() < end && self.is_high(Line::Scl) {
            self.seen.wait(Some(end)).await;
            self.check()?;
        }
        self.scl_pull();
        Ok(bit)
    }

    /// Give the bus up to another master.
    fn lose<T>(&self) -> Result<T, Cut> {
        self.cx.access(|regs, bus| {
            regs.state = BusState::Busy;
            regs.master_lose(bus);
        });
        Err(Cut)
    }

    async fn act(&mut self, Order { acknowledge, action }: Order) -> Result<(), Cut> {
        if let Some(acknowledge) = acknowledge {
            self.clock(!acknowledge, true).await?;
            let has_pulse = self
                .cx
                .regs(|regs| regs.master.is_smart() && regs.errata.has(Erratum::TwiExtraPulse));
            if !acknowledge && has_pulse {
                self.clock(true, false).await?;
            }
        }
        match action {
            Action::Address(address) => {
                if self.cx.regs(|regs| regs.state == BusState::Owner) {
                    self.start_repeat().await?;
                } else {
                    self.start().await?;
                }
                let is_acknowledged = self.send(address).await?;
                if is_acknowledged && self.cx.regs(|regs| regs.master.mctrla & QCEN != 0) {
                    // Section 26.3.3.4.
                    let now = self.cx.now();
                    let flag = if address & 1 == 0 { WIF } else { RIF };
                    self.cx.regs(|regs| {
                        regs.master.flags &= !RXACK;
                        regs.master.raise(flag, Held::Quick, now);
                    });
                    return Ok(());
                }
                if is_acknowledged && address & 1 != 0 {
                    return self.receive().await;
                }
                let held = if address & 1 == 0 { Held::Write } else { Held::Refused };
                self.sent(is_acknowledged, held);
            }
            Action::Write(byte) => {
                let is_acknowledged = self.send(byte).await?;
                self.sent(is_acknowledged, Held::Write);
            }
            Action::Read => self.receive().await?,
            Action::Stop => self.stop().await?,
        }
        Ok(())
    }

    /// Send a byte. Whether the slave has acknowledged it.
    async fn send(&mut self, byte: u8) -> Result<bool, Cut> {
        for bit in (0..8).rev() {
            self.clock(byte >> bit & 1 != 0, true).await?;
        }
        Ok(!self.clock(true, false).await?)
    }

    fn sent(&self, is_acknowledged: bool, held: Held) {
        let now = self.cx.now();
        self.cx.regs(|regs| {
            let flags = regs.master.flags & !RXACK;
            regs.master.flags = flags | if is_acknowledged { 0 } else { RXACK };
            regs.master.raise(WIF, held, now);
        });
    }

    async fn receive(&mut self) -> Result<(), Cut> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.clock(true, false).await?);
        }
        let now = self.cx.now();
        self.cx.regs(|regs| {
            regs.master.flags &= !RXACK;
            regs.master.mdata = byte;
            regs.master.raise(RIF, Held::Read, now);
        });
        Ok(())
    }

    /// Wait until the bus is idle, and make a START.
    async fn start(&mut self) -> Result<(), Cut> {
        while self.cx.regs(|regs| regs.state) != BusState::Idle {
            self.seen.wait(None).await;
            self.check()?;
        }
        if let Some(stopped) = self.cx.regs(|regs| regs.stopped) {
            self.until(stopped + self.half).await?;
        }
        if self.cx.regs(|regs| regs.state) != BusState::Idle {
            // Another master was faster.
            return Box::pin(self.start()).await;
        }
        if !self.is_high(Line::Scl) || !self.is_high(Line::Sda) {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "a START of the TWI on a bus that is idle and low",
            });
            return Err(Cut);
        }
        self.cx.regs(|regs| (regs.state, regs.is_own) = (BusState::Owner, true));
        self.condition_end().await
    }

    /// Pull SDA low for a START, and then SCL.
    async fn condition_end(&mut self) -> Result<(), Cut> {
        self.pull(Line::Sda, true);
        self.until(self.cx.now() + self.half).await?;
        self.scl_pull();
        Ok(())
    }

    async fn start_repeat(&mut self) -> Result<(), Cut> {
        self.until(self.fell + self.hold).await?;
        self.pull(Line::Sda, false);
        self.scl_release().await?;
        self.until(self.cx.now() + self.half).await?;
        if !self.is_high(Line::Sda) {
            return self.lose();
        }
        self.cx.regs(|regs| regs.is_own = true);
        self.condition_end().await
    }

    async fn stop(&mut self) -> Result<(), Cut> {
        self.until(self.fell + self.hold).await?;
        self.pull(Line::Sda, true);
        self.scl_release().await?;
        self.until(self.cx.now() + self.half).await?;
        self.cx.regs(|regs| regs.is_own = true);
        self.pull(Line::Sda, false);
        while self.cx.regs(|regs| regs.state) == BusState::Owner {
            self.seen.wait(None).await;
            self.check()?;
        }
        self.cx.regs(|regs| {
            // The next START may have been asked for already.
            if regs.master.phase == Phase::Stopping {
                regs.master.phase = Phase::Free;
            }
        });
        Ok(())
    }
}

impl Regs {
    pub fn is_on(&self) -> bool {
        self.mctrla & ENABLE != 0
    }

    fn is_smart(&self) -> bool {
        self.mctrla & SMEN != 0
    }

    pub fn is_at_work(&self) -> bool {
        self.phase != Phase::Free || self.order.is_some()
    }

    pub fn is_requesting(&self, cycle: u64) -> bool {
        // RIEN and WIEN have the places of RIF and WIF.
        self.flags & self.mctrla & (RIEN | WIEN) != 0 && self.raised < cycle
    }

    pub fn error_set(&mut self) {
        self.flags |= BUSERR;
    }

    fn raise(&mut self, flag: u8, held: Held, cycle: u64) {
        self.flags |= flag;
        self.phase = Phase::Held(held);
        self.raised = cycle;
    }

    /// Drop what the master is doing.
    fn cut(&mut self) {
        self.cuts = self.cuts.wrapping_add(1);
        (self.phase, self.order) = (Phase::Free, None);
    }

    /// Have the master do `action`, after the answer to a byte that came in.
    fn command(&mut self, action: Action) {
        let has_read = self.phase == Phase::Held(Held::Read);
        self.order =
            Some(Order { acknowledge: has_read.then_some(!self.acknowledges_not), action });
        self.phase = if matches!(action, Action::Stop) { Phase::Stopping } else { Phase::Shifting };
    }
}

impl super::Regs {
    /// The master has lost the bus. Section 26.3.2.2.3, case M4.
    pub fn master_lose(&mut self, cx: &mut BusCx) {
        self.master.cut();
        self.master.flags |= WIF | ARBLOST;
        self.master.raised = cx.cycle;
        self.release(Side::Master, cx);
    }

    /// Have the master at rest, on a bus in the state `state`.
    fn master_stop(&mut self, state: BusState, cx: &mut BusCx) {
        self.master.cut();
        self.master.flags = 0;
        (self.state, self.is_own) = (state, false);
        self.release(Side::Master, cx);
    }

    pub fn master_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        let master = &mut self.master;
        Ok(match offset {
            MCTRLA => master.mctrla,
            MCTRLB => u8::from(master.acknowledges_not) * ACKACT,
            MSTATUS => {
                let holds = matches!(master.phase, Phase::Held(_));
                master.flags | (u8::from(holds) * CLKHOLD) | self.state as u8
            }
            MBAUD => master.mbaud,
            MADDR => master.maddr,
            _ => {
                if master.phase == Phase::Shifting {
                    return Err(PeripheralFault::Undefined {
                        what: "a read of TWI.MDATA while a byte is on the bus",
                    });
                }
                let value = master.mdata;
                master.flags &= !(RIF | WIF);
                let is_byte = master.phase == Phase::Held(Held::Read);
                if is_byte && master.is_smart() && !master.acknowledges_not {
                    master.command(Action::Read);
                    wake(self.base, cx);
                }
                value
            }
        })
    }

    pub fn master_write(
        &mut self,
        offset: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        match offset {
            MCTRLA => {
                let was_on = self.master.is_on();
                let has = |erratum, bits| if self.errata.has(erratum) { 0 } else { bits };
                let timeout = has(Erratum::TwiTimeOut, TIMEOUT);
                if value & timeout != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the time-out of an inactive bus (TWI.MCTRLA.TIMEOUT)",
                    });
                }
                let quick = has(Erratum::TwiQuickCommand, QCEN);
                self.master.mctrla = value & (RIEN | WIEN | quick | SMEN | ENABLE);
                if self.master.is_on() != was_on {
                    self.master_stop(BusState::Unknown, cx);
                    self.master.enabled = cx.cycle;
                }
            }
            MCTRLB => return self.mctrlb_write(value, cx),
            MSTATUS => return self.mstatus_write(value),
            MBAUD if self.master.is_on() && value != self.master.mbaud => {
                return undefined("a write of TWI.MBAUD with the master enabled");
            }
            MBAUD => self.master.mbaud = value,
            MADDR => return self.maddr_write(value, cx),
            _ => {
                if self.master.phase != Phase::Held(Held::Write) {
                    return undefined("a write of TWI.MDATA while the master waits for no byte");
                }
                self.master.flags &= !(RIF | WIF);
                self.master.mdata = value;
                self.master.command(Action::Write(value));
            }
        }
        Ok(())
    }

    fn maddr_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let master = &mut self.master;
        if !master.is_on() {
            return Err(PeripheralFault::Undefined {
                what: "a write of TWI.MADDR with the master disabled",
            });
        }
        if self.errata.has(Erratum::TwiStart) && cx.cycle - master.enabled < ENABLING {
            return Err(PeripheralFault::Undefined {
                what: "a write of TWI.MADDR right after the master is enabled, whose START an \
                       erratum has it take for a STOP",
            });
        }
        if master.phase == Phase::Shifting {
            return Err(PeripheralFault::Undefined {
                what: "a write of TWI.MADDR while a byte is on the bus",
            });
        }
        if master.phase == Phase::Held(Held::Quick) {
            return Err(QUICK);
        }
        master.flags &= !(RIF | WIF | ARBLOST | BUSERR);
        (master.maddr, master.mdata) = (value, value);
        if self.state == BusState::Unknown {
            // So it is in Microchip's simulator. The datasheet does not say
            // what comes of it.
            master.flags |= WIF | BUSERR;
            master.raised = cx.cycle;
            return Ok(());
        }
        master.command(Action::Address(value));
        Ok(())
    }

    fn mctrlb_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.master.acknowledges_not = value & ACKACT != 0;
        if value & FLUSH != 0 {
            if self.master.is_on() {
                self.master_stop(BusState::Idle, cx);
            }
            return Ok(());
        }
        let action = match (value & MCMD, self.master.phase) {
            (0, _) => return Ok(()),
            (_, Phase::Free | Phase::Shifting | Phase::Stopping) => {
                return Err(PeripheralFault::Undefined {
                    what: "a command to the master while it does not hold SCL (TWI.MCTRLB.MCMD)",
                });
            }
            (REPSTART | RECVTRANS, Phase::Held(Held::Quick)) => return Err(QUICK),
            (REPSTART, _) => {
                return Err(PeripheralFault::Unmodelled {
                    what: "the command REPSTART, for which no document says what address follows \
                           (TWI.MCTRLB.MCMD)",
                });
            }
            (RECVTRANS, Phase::Held(Held::Refused)) => {
                return Err(PeripheralFault::Undefined {
                    what: "a read from a slave that has not acknowledged (TWI.MCTRLB.MCMD)",
                });
            }
            (RECVTRANS, Phase::Held(Held::Write)) => None,
            (RECVTRANS, _) => Some(Action::Read),
            (command, _) => {
                debug_assert_eq!(command, STOP);
                Some(Action::Stop)
            }
        };
        self.master.flags &= !(RIF | WIF | ARBLOST);
        if let Some(action) = action {
            self.master.command(action);
        }
        Ok(())
    }

    fn mstatus_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        let master = &mut self.master;
        let is_held = matches!(master.phase, Phase::Held(_));
        if is_held && value & (RIF | WIF | CLKHOLD) != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "clearing RIF, WIF or CLKHOLD by writing a one while the master holds SCL \
                       (TWI.MSTATUS)",
            });
        }
        master.flags &= !(value & (RIF | WIF | ARBLOST | BUSERR));
        // "The bus state logic cannot be forced into any other state."
        if value & BUSSTATE == IDLE && master.is_on() {
            if self.state == BusState::Owner {
                return Err(PeripheralFault::Undefined {
                    what: "forcing the bus idle while the master owns it (TWI.MSTATUS.BUSSTATE)",
                });
            }
            self.state = BusState::Idle;
        }
        Ok(())
    }
}
