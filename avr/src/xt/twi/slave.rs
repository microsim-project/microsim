//! The TWI as slave. DS40002204A section 26.3.2.3.
//!
//! After a START the slave takes the address byte. If it is the slave's, it
//! sets APIF, and holds SCL before the acknowledge (figure 26-6). A byte that
//! it receives sets DIF and holds SCL likewise. As it is read from, it does so
//! for the first byte to send, and after the master's acknowledge of each,
//! which RXACK has. The commands of table 26-3 answer. In smart mode an access
//! of SDATA does too.
//!
//! A STOP sets APIF, with AP clear, if PIEN is set, of any transfer on the bus.
//! If that is not cleared by then, SCL is held from its next fall.
//!
//! The slave changes SDA by SDAHOLD after SCL falls (table 36-21), and lets SCL
//! go four or eight cycles after SDA has the answer, by SDASETUP.
//!
//! In the sleep modes that stop the clock an address wakes the chip, and
//! nothing else of the slave's does (table 11-1).
//!
//! The ATtiny441's slave (`twi_slave.rs`) is much the same.
// TODO: measure on an ATtiny1614 whether a STOP of a transfer with another
// slave sets APIF.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;

use super::{
    BUSERR, Event, Line, SADDR, SADDRMASK, SCTRLA, SCTRLB, SDASETUP, SSTATUS, Seen, Side, wake,
};

/// The bits of SCTRLA. Section 26.5.9.
const DIEN: u8 = 1 << 7;
const APIEN: u8 = 1 << 6;
const PIEN: u8 = 1 << 5;
const PMEN: u8 = 1 << 2;
const SMEN: u8 = 1 << 1;
const ENABLE: u8 = 1 << 0;

/// The bits of SCTRLB. Section 26.5.10.
const ACKACT: u8 = 1 << 2;
const SCMD: u8 = 0b11;
const COMPTRANS: u8 = 2;

/// The bits of SSTATUS. Section 26.5.11.
const DIF: u8 = 1 << 7;
const APIF: u8 = 1 << 6;
const CLKHOLD: u8 = 1 << 5;
const RXACK: u8 = 1 << 4;
const DIR: u8 = 1 << 1;
const AP: u8 = 1 << 0;

/// The bit of SADDR that has the slave answer the general call, and that of
/// SADDRMASK that makes that a second address.
const GENERAL_CALL: u8 = 1 << 0;
const ADDREN: u8 = 1 << 0;

/// What the slave waits for an answer to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Question {
    Stop,
    Address,
    /// A byte that came in.
    Received,
    /// The next byte to send.
    ToSend,
}

#[derive(Clone, Copy, Debug)]
struct Answer {
    /// Pull SDA low for the acknowledge, if one is due.
    acknowledges: bool,
    /// Wait for the next START: the command COMPTRANS.
    completes: bool,
}

/// The slave's registers.
#[derive(Clone, Debug, Default)]
pub struct Regs {
    sctrla: u8,
    acknowledges_not: bool,
    /// SSTATUS but for CLKHOLD.
    status: u8,
    saddr: u8,
    sdata: u8,
    saddrmask: u8,
    question: Option<Question>,
    answer: Option<Answer>,
    raised: u64,
}

/// What ends the slave's part in a transfer.
enum End {
    Start,
    Stop,
    /// The slave was disabled, or has faulted.
    Disabled,
}

pub async fn behaviour(cx: &Cx<super::Regs>) {
    loop {
        while !cx.regs(|regs| regs.slave.is_on()) {
            cx.written().await;
        }
        Bus::new(cx).serve().await;
        // What faulted leaves it enabled.
        cx.written().await;
    }
}

/// The slave's side of the bus.
struct Bus<'a> {
    seen: Seen<'a>,
    cx: &'a Cx<super::Regs>,
    /// The cycle in which SCL last fell.
    fell: u64,
}

impl<'a> Bus<'a> {
    fn new(cx: &'a Cx<super::Regs>) -> Bus<'a> {
        Bus { seen: Seen::new(cx), cx, fell: cx.now() }
    }

    async fn serve(&mut self) {
        let mut is_started = false;
        loop {
            let end = if is_started { self.transfer().await.err() } else { None };
            // Once its part is over, the slave waits for the next START.
            let end = match end {
                Some(end) => end,
                None => self.condition().await,
            };
            match end {
                End::Start => is_started = true,
                End::Stop => is_started = false,
                End::Disabled => return,
            }
        }
    }

    async fn condition(&mut self) -> End {
        loop {
            if let Err(end) = self.edge().await {
                return end;
            }
        }
    }

    fn check(&self) -> Result<(), End> {
        if self.cx.regs(|regs| regs.slave.is_on()) { Ok(()) } else { Err(End::Disabled) }
    }

    /// The next edge of SCL, unless a START or a STOP comes first: SDA as it
    /// rises, or nothing as it falls.
    async fn edge(&mut self) -> Result<Option<bool>, End> {
        loop {
            match self.seen.event() {
                Some(Event::Rise(bit)) => return Ok(Some(bit)),
                Some(Event::Fall) => {
                    self.fell = self.cx.now();
                    return Ok(None);
                }
                Some(Event::Start) => return Err(End::Start),
                Some(Event::Stop) => {
                    let now = self.cx.now();
                    self.cx.regs(|regs| {
                        if regs.slave.sctrla & PIEN != 0 && !regs.asleep {
                            regs.slave.status &= !AP;
                            regs.slave.ask(APIF, Question::Stop, now);
                        }
                    });
                    return Err(End::Stop);
                }
                None => {
                    self.seen.wait(None).await;
                    self.check()?;
                }
            }
        }
    }

    async fn rise(&mut self) -> Result<bool, End> {
        loop {
            if let Some(bit) = self.edge().await? {
                return Ok(bit);
            }
        }
    }

    async fn fall(&mut self) -> Result<(), End> {
        while self.edge().await?.is_some() {}
        Ok(())
    }

    async fn until(&self, cycle: u64) -> Result<(), End> {
        while self.cx.now() < cycle {
            self.seen.wait(Some(cycle)).await;
            self.check()?;
        }
        Ok(())
    }

    fn pull(&self, line: Line, low: bool) {
        self.cx.access(|regs, bus| regs.pull(Side::Slave, line, low, bus));
    }

    /// Have SDA `high` once the hold time after the fall of SCL is over.
    async fn put(&self, high: bool) -> Result<(), End> {
        let hold = self.cx.access(|regs, bus| regs.hold_cycles(Side::Slave, bus));
        self.until(self.fell + hold).await?;
        self.pull(Line::Sda, !high);
        Ok(())
    }

    /// One clock with SDA `high` by the slave.
    async fn clock(&mut self, high: bool) -> Result<bool, End> {
        let bit = self.rise().await?;
        if high && !bit {
            self.cx.fault(PeripheralFault::Unmodelled {
                what: "a collision, with SDA held low where the TWI as slave sends a one or does \
                       not acknowledge (TWI.SSTATUS.COLL)",
            });
            return Err(End::Disabled);
        }
        self.fall().await?;
        Ok(bit)
    }

    /// Hold SCL, which has fallen, until the firmware answers.
    async fn hold(&self) -> Result<Answer, End> {
        self.pull(Line::Scl, true);
        self.put(true).await?;
        loop {
            if let Some(answer) = self.cx.regs(|regs| regs.slave.answer.take()) {
                return Ok(answer);
            }
            self.cx.written().await;
            self.check()?;
        }
    }

    async fn ask(&self, flag: u8, question: Question) -> Result<Answer, End> {
        let now = self.cx.now();
        self.cx.regs(|regs| regs.slave.ask(flag, question, now));
        self.hold().await
    }

    /// Let SCL go once SDA has been `high` for the set-up time.
    async fn release(&self, high: bool) -> Result<(), End> {
        self.pull(Line::Sda, !high);
        let is_long = self.cx.regs(|regs| regs.ctrla & SDASETUP != 0);
        self.until(self.cx.now() + if is_long { 8 } else { 4 }).await?;
        self.pull(Line::Scl, false);
        Ok(())
    }

    /// A byte from the master, up to the fall that ends its eighth bit.
    async fn byte(&mut self) -> Result<u8, End> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.rise().await?);
            self.fall().await?;
        }
        Ok(byte)
    }

    /// The ninth clock of a byte from the master.
    async fn acknowledge(&mut self, answer: Answer) -> Result<(), End> {
        self.release(!answer.acknowledges).await?;
        self.clock(!answer.acknowledges).await?;
        Ok(())
    }

    /// Take what follows a START. Once this returns, the slave has no more part
    /// in the transfer.
    async fn transfer(&mut self) -> Result<(), End> {
        self.fall().await?;
        if self.cx.regs(|regs| regs.slave.question == Some(Question::Stop)) {
            self.hold().await?;
            self.pull(Line::Scl, false);
        }
        let address = self.byte().await?;
        let is_own = self.cx.access(|regs, bus| {
            regs.slave.answer = None;
            regs.slave.address_match(address).map_err(|fault| bus.fault(fault))
        });
        if !is_own.map_err(|()| End::Disabled)? {
            return Ok(());
        }
        let answer = self.ask(APIF, Question::Address).await?;
        self.acknowledge(answer).await?;
        if !answer.acknowledges || answer.completes {
            self.put(true).await
        } else if address & 1 != 0 {
            self.transmit().await
        } else {
            self.receive().await
        }
    }

    /// The master writes, from the fall that ends the acknowledge of the
    /// address.
    async fn receive(&mut self) -> Result<(), End> {
        loop {
            self.put(true).await?;
            let byte = self.byte().await?;
            self.cx.regs(|regs| regs.slave.sdata = byte);
            let answer = self.ask(DIF, Question::Received).await?;
            self.acknowledge(answer).await?;
            if answer.completes {
                return self.put(true).await;
            }
        }
    }

    /// The master reads, from the fall that ends the acknowledge of the
    /// address.
    async fn transmit(&mut self) -> Result<(), End> {
        let mut is_acknowledged = true;
        loop {
            let answer = self.ask(DIF, Question::ToSend).await?;
            if answer.completes || !is_acknowledged {
                self.pull(Line::Scl, false);
                return Ok(());
            }
            let byte = self.cx.regs(|regs| regs.slave.sdata);
            let bit = |bit: u8| byte << bit & 0x80 != 0;
            self.release(bit(0)).await?;
            for next in 1..=8 {
                self.clock(bit(next - 1)).await?;
                self.put(next == 8 || bit(next)).await?;
            }
            is_acknowledged = !self.rise().await?;
            self.fall().await?;
            self.cx.regs(|regs| {
                let status = regs.slave.status & !RXACK;
                regs.slave.status = status | if is_acknowledged { 0 } else { RXACK };
            });
        }
    }
}

impl Regs {
    pub fn is_on(&self) -> bool {
        self.sctrla & ENABLE != 0
    }

    fn is_smart(&self) -> bool {
        self.sctrla & SMEN != 0
    }

    pub fn is_requesting(&self, cycle: u64, asleep: bool) -> bool {
        let is_data = self.status & DIF != 0 && self.sctrla & DIEN != 0 && !asleep;
        let is_address = self.status & APIF != 0 && self.sctrla & APIEN != 0;
        (is_data || is_address) && self.raised < cycle
    }

    pub fn error_set(&mut self) {
        self.status |= BUSERR;
    }

    /// Set `flag` for `question`.
    fn ask(&mut self, flag: u8, question: Question, cycle: u64) {
        self.status = self.status & !(DIF | APIF) | flag;
        (self.question, self.answer) = (Some(question), None);
        self.raised = cycle;
    }

    /// Whether `address` with its direction is the slave's. If so SDATA, DIR
    /// and AP have it. Sections 26.3.2.3.1, 26.5.12 and 26.5.14.
    fn address_match(&mut self, address: u8) -> Result<bool, PeripheralFault> {
        let is_second = self.saddrmask & ADDREN != 0;
        let mask = if is_second { 0 } else { self.saddrmask };
        let is_own = (address ^ self.saddr) & !mask & !1 == 0
            || is_second && address >> 1 == self.saddrmask >> 1;
        let is_general = self.saddr & GENERAL_CALL != 0 && address >> 1 == 0;
        if !(is_own || is_general || self.sctrla & PMEN != 0) {
            return Ok(false);
        }
        if is_general && address & 1 != 0 {
            return Err(PeripheralFault::Undefined {
                what: "the general call address with the read bit, for the TWI as slave",
            });
        }
        self.sdata = address;
        let direction = if address & 1 != 0 { DIR } else { 0 };
        self.status = self.status & !DIR | AP | direction;
        Ok(true)
    }

    /// Answer the question that there is. Table 26-3. COMPTRANS has no
    /// acknowledge action while the master reads, so that its address is not
    /// acknowledged.
    fn respond(&mut self, completes: bool) {
        let is_read = self.status & DIR != 0;
        let acknowledges = !self.acknowledges_not && !(completes && is_read);
        if self.question.take().is_some_and(|question| question != Question::Stop) {
            self.answer = Some(Answer { acknowledges, completes });
        } else {
            self.answer = Some(Answer { acknowledges: false, completes: false });
        }
        self.status &= !(DIF | APIF);
    }

    /// An access of SDATA. Whether it is an answer. Section 26.5.13.
    fn data_access(&mut self, is_write: bool) -> Result<bool, PeripheralFault> {
        let Some(question) = self.question else {
            return Err(PeripheralFault::Undefined {
                what: "an access of TWI.SDATA while the slave does not hold SCL",
            });
        };
        let is_due = match question {
            Question::Stop => true,
            Question::Address | Question::Received => self.is_smart() && !is_write,
            Question::ToSend => self.is_smart() && is_write,
        };
        if is_due {
            self.respond(false);
        } else {
            self.status &= !(DIF | APIF);
        }
        Ok(is_due)
    }
}

impl super::Regs {
    pub fn slave_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        let slave = &mut self.slave;
        Ok(match offset {
            SCTRLA => slave.sctrla,
            SCTRLB => u8::from(slave.acknowledges_not) * ACKACT,
            SSTATUS => {
                let holds = self.pulls[Side::Slave as usize][Line::Scl as usize];
                slave.status | (u8::from(holds) * CLKHOLD)
            }
            SADDR => slave.saddr,
            SADDRMASK => slave.saddrmask,
            _ => {
                let value = slave.sdata;
                if slave.data_access(false)? {
                    wake(self.base, cx);
                }
                value
            }
        })
    }

    pub fn slave_write(
        &mut self,
        offset: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let slave = &mut self.slave;
        match offset {
            SCTRLA => {
                let was_on = slave.is_on();
                slave.sctrla = value & (DIEN | APIEN | PIEN | PMEN | SMEN | ENABLE);
                if was_on && !slave.is_on() {
                    let is_held = slave.question.is_some_and(|question| question != Question::Stop);
                    if is_held {
                        return Err(PeripheralFault::Undefined {
                            what: "disabling the slave while it holds SCL (TWI.SCTRLA.ENABLE)",
                        });
                    }
                    (slave.question, slave.answer) = (None, None);
                    slave.status = 0;
                    self.release(Side::Slave, cx);
                }
            }
            SCTRLB => return slave.sctrlb_write(value),
            SSTATUS => return slave.sstatus_write(value),
            SADDR => slave.saddr = value,
            SADDRMASK => slave.saddrmask = value,
            _ => {
                slave.sdata = value;
                slave.data_access(true)?;
            }
        }
        Ok(())
    }
}

impl Regs {
    fn sctrlb_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        self.acknowledges_not = value & ACKACT != 0;
        let what = match (value & SCMD, self.question) {
            (0, _) => return Ok(()),
            (1, _) => "a reserved command to the slave (TWI.SCTRLB.SCMD)",
            (_, None) => "a command to the slave while it does not hold SCL (TWI.SCTRLB.SCMD)",
            (command, Some(_)) => {
                self.respond(command == COMPTRANS);
                return Ok(());
            }
        };
        Err(PeripheralFault::Undefined { what })
    }

    fn sstatus_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        self.status &= !(value & BUSERR);
        if value & (DIF | APIF) == 0 || self.question.is_none() {
            return Ok(());
        }
        if self.question == Some(Question::Stop) {
            if value & APIF != 0 {
                self.respond(false);
            }
            return Ok(());
        }
        Err(PeripheralFault::Unmodelled {
            what: "clearing DIF or APIF by writing a one while the slave holds SCL \
                   (TWI.SSTATUS)",
        })
    }
}
