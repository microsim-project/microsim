//! TWIS, the slaves on the two-wire bus with EasyDMA.
//!
//! 4413_417 v1.11 section 6.32. The slave acknowledges its addresses. It then
//! holds SCL low until firmware has prepared the buffer for the direction, and
//! while firmware suspends it.
//!
//! # Timing
//!
//! WRITE and READ come as the slave begins to acknowledge the address, and
//! RXSTARTED and TXSTARTED once the acknowledge bit is over and the buffer is
//! ready, which it is 1.5 µs after PREPARERX or PREPARETX. PTR and MAXCNT are
//! taken over then. SDA changes 500 ns after SCL falls, and 300 ns or more
//! before SCL rises after the slave held it.
//!
//! # Errors
//!
//! A byte beyond the receive buffer is not acknowledged, and sets both OVERFLOW
//! and DNACK, "NACK sent after receiving a data byte", as on an
//! nRF52840-QIAA-D. RXD.AMOUNT has the bytes in the buffer from then on.
//!
//! # What is a fault
//!
//! What the document does not define or allow: changing the addresses, or
//! disabling the slave, while it is enabled or addressed, a buffer outside the
//! RAM, and pins that are not configured as table 55 has them.

use microsim_core::peripheral::Size;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{InputId, Level, NetId};

use crate::easydma::Buffer;
use crate::interface::{Block, Io, Refused, Short};
use crate::pads::{input_read, pin_output};
use crate::serial::{Mode, Serial, act};
use crate::twi_bus::{HOLD, SCL, SDA, SETUP};

const STOP: u32 = 0x014;
const SUSPEND: u32 = 0x01C;
const RESUME: u32 = 0x020;
const PREPARERX: u32 = 0x030;
const PREPARETX: u32 = 0x034;
const STOPPED: u32 = 0x104;
const ERROR: u32 = 0x124;
const RXSTARTED: u32 = 0x14C;
const TXSTARTED: u32 = 0x150;
const WRITE: u32 = 0x164;
const READ: u32 = 0x168;
const ERRORSRC: u32 = 0x4D0;
const MATCH: u32 = 0x4D4;
const ADDRESS1: u32 = 0x58C;
const CONFIG: u32 = 0x594;

pub(crate) const SHORTS: [Short; 2] = [(13, WRITE, SUSPEND), (14, READ, SUSPEND)];

/// ERRORSRC.
const OVERFLOW: u32 = 1;
const DNACK: u32 = 1 << 2;
const OVERREAD: u32 = 1 << 3;

/// tTWIS,START, "Time from PREPARERX/PREPARETX task to ready to
/// receive/transmit", 1.5 µs, in cycles.
const START: u64 = 96;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Direction {
    /// The master writes, and the slave receives.
    Write = 0,
    Read = 1,
}

#[derive(Clone)]
pub(crate) struct Twis {
    errorsrc: u32,
    matched: u32,
    /// ADDRESS\[1\].
    address: u32,
    config: u32,
    /// The cycles from which on the slave is ready for each direction, if it
    /// was prepared for it.
    prepared: [Option<u64>; 2],
    is_suspended: bool,
    /// STOP was triggered, and STOPPED has not come.
    stopping: bool,
    /// The master has addressed it.
    is_addressed: bool,
}

impl Twis {
    pub fn new() -> Twis {
        Twis {
            errorsrc: 0,
            matched: 0,
            address: 0,
            config: 1,
            prepared: [None; 2],
            is_suspended: false,
            stopping: false,
            is_addressed: false,
        }
    }

    pub fn is_busy(&self) -> bool {
        self.is_addressed || self.stopping
    }

    /// Forget what it was prepared for.
    pub fn idle(&mut self) {
        (self.prepared, self.is_suspended) = ([None; 2], false);
        (self.stopping, self.is_addressed) = (false, false);
    }

    /// Whether the register at `offset` is one that only the TWIS has.
    pub fn has(offset: u32) -> bool {
        [ERRORSRC, MATCH, ADDRESS1, CONFIG].contains(&offset)
    }

    /// Read a register that only the TWIS has.
    pub fn read(&self, offset: u32) -> Result<u32, Refused> {
        Ok(match offset {
            ERRORSRC => self.errorsrc,
            MATCH => self.matched,
            ADDRESS1 => self.address,
            CONFIG => self.config,
            _ => return Err(Refused::NoModel),
        })
    }

    /// Write a register that only the TWIS has.
    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        match offset {
            ERRORSRC => self.errorsrc &= !value,
            MATCH => {
                return Err(Refused::Undefined("a write of MATCH, which can only be read"));
            }
            ADDRESS1 => self.address = value,
            CONFIG if value > 3 => return Err(Refused::Undefined("a reserved value of CONFIG")),
            CONFIG => self.config = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    pub fn task(&mut self, task: u32, io: &Io) -> Result<(), Refused> {
        match task {
            STOP => self.stopping = true,
            SUSPEND => self.is_suspended = true,
            RESUME => self.is_suspended = false,
            PREPARERX => self.prepared[Direction::Write as usize] = Some(io.bus.cycle + START),
            PREPARETX => self.prepared[Direction::Read as usize] = Some(io.bus.cycle + START),
            _ => return Err(Refused::Undefined("a task of another interface than the TWIS")),
        }
        Ok(())
    }

    fn error(&mut self, source: u32, io: &mut Io) {
        self.errorsrc |= source;
        io.event(ERROR);
    }
}

impl Serial {
    /// Which of the addresses `address` is, if it listens to it.
    fn twis_match(&self, address: u32) -> Option<u32> {
        let addresses = [self.address, self.twis.address];
        (0..2).find(|&n| self.twis.config >> n & 1 != 0 && addresses[n as usize] == address)
    }
}

type SerialCx = Cx<Block<Serial>>;
type Line = (NetId, InputId);

fn state<T>(cx: &SerialCx, of: impl FnOnce(&mut Twis) -> T) -> T {
    cx.regs(|block| of(&mut block.model.twis))
}

/// What ends a sequence.
#[derive(Clone, Copy, PartialEq, Eq)]
enum End {
    /// A START condition.
    Start,
    /// A STOP condition.
    Stop,
    /// The task STOP, or that the slave was disabled.
    Halted,
}

/// A change of SCL.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Edge {
    /// It rose, while SDA had this level.
    Rise(bool),
    Fall,
}

/// The bus as the slave sees it.
struct Slave<'a> {
    cx: &'a SerialCx,
    scl: Line,
    sda: Line,
    /// The last levels of SCL and SDA.
    levels: [bool; 2],
    /// The cycle at which SCL fell last.
    fell: u64,
    /// The slave holds SCL low.
    is_held: bool,
}

/// Wait for the master, and answer it until it stops.
pub(crate) async fn step(cx: &SerialCx) {
    let lines = cx.access(|block, bus| [SCL, SDA].map(|signal| block.model.input(signal, bus)));
    let [scl, sda] = lines.map(|line| line.expect("it was checked"));
    let mut slave = Slave { cx, scl, sda, levels: [false; 2], fell: 0, is_held: false };
    slave.levels = slave.read();
    let mut end = slave.quiet().await;
    while end == End::Start {
        let mut transfer = None;
        let Err(ended) = slave.sequence(&mut transfer).await;
        end = ended;
        slave.release();
        cx.regs(|block| {
            let serial = &mut block.model;
            match transfer {
                Some((Direction::Write, buffer)) => serial.rxd.amount = buffer.done,
                Some((Direction::Read, buffer)) => serial.txd.amount = buffer.done,
                None => {}
            }
        });
        if end == End::Start {
            state(cx, |twis| twis.is_addressed = false);
        }
    }
    act(cx, |serial, io| {
        // The STOP condition of a transfer with another slave is none of its
        // business.
        if serial.twis.is_busy() {
            serial.twis.idle();
            io.event(STOPPED);
        }
        Ok(())
    });
}

impl Slave<'_> {
    fn read(&self) -> [bool; 2] {
        let lines = [(self.scl, "a TWIS's SCL"), (self.sda, "a TWIS's SDA")];
        let read = |(line, what)| self.cx.access(|_, bus| input_read(bus, line, what));
        lines.map(|line| read(line) != Level::Low)
    }

    fn drive(&self, signal: usize, high: bool) {
        self.cx.access(|block, bus| {
            if let Some(pin) = block.model.pin(signal) {
                pin_output(bus, pin, high);
            }
        });
    }

    /// Let go of the bus.
    fn release(&mut self) {
        self.is_held = false;
        if self.is_enabled() {
            self.drive(SDA, true);
            self.drive(SCL, true);
        }
    }

    fn is_enabled(&self) -> bool {
        self.cx.regs(|block| block.model.mode == Mode::Twis)
    }

    fn is_halted(&self) -> bool {
        !self.is_enabled() || state(self.cx, |twis| twis.stopping)
    }

    /// Wait for the next change of SCL, or a condition.
    async fn edge(&mut self) -> Result<Edge, End> {
        loop {
            if self.is_halted() {
                return Err(End::Halted);
            }
            let levels = self.read();
            match (std::mem::replace(&mut self.levels, levels), levels) {
                ([true, true], [true, false]) => return Err(End::Start),
                ([true, false], [true, true]) => return Err(End::Stop),
                ([false, _], [true, sda]) => return Ok(Edge::Rise(sda)),
                ([true, _], [false, _]) => {
                    self.fell = self.cx.now();
                    return Ok(Edge::Fall);
                }
                _ => {
                    let lines = [self.scl, self.sda].map(|line| self.cx.changed(line.0));
                    first(lines.into_iter().chain([self.cx.written()])).await;
                }
            }
        }
    }

    /// Wait for a condition.
    async fn quiet(&mut self) -> End {
        loop {
            if let Err(end) = self.edge().await {
                return end;
            }
        }
    }

    /// Read SDA with the next pulse of SCL, and wait until that ends.
    async fn bit(&mut self) -> Result<bool, End> {
        let mut bit = false;
        loop {
            match self.edge().await? {
                Edge::Rise(sda) => bit = sda,
                Edge::Fall => return Ok(bit),
            }
        }
    }

    async fn byte_receive(&mut self) -> Result<u8, End> {
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.bit().await?);
        }
        Ok(byte)
    }

    /// Put SDA at `high`, or release it, and let SCL go if the slave holds it.
    async fn put(&mut self, high: bool) {
        self.cx.until(self.fell + HOLD).await;
        self.drive(SDA, high);
        if self.is_held {
            self.cx.clocks(SETUP).await;
            self.drive(SCL, true);
            self.is_held = false;
        }
    }

    /// Hold SCL low until the slave is `ready`, from the cycle that gives on,
    /// and not suspended.
    async fn stretch(&mut self, ready: impl Fn(&Twis) -> Option<u64>) -> Result<(), End> {
        loop {
            if self.is_halted() {
                return Err(End::Halted);
            }
            let from = state(self.cx, |twis| ready(twis).filter(|_| !twis.is_suspended));
            if from.is_some_and(|from| from <= self.cx.now()) {
                return Ok(());
            }
            self.drive(SCL, false);
            self.is_held = true;
            let from = from.map(|from| self.cx.until(from));
            first(from.into_iter().chain([self.cx.written()])).await;
        }
    }

    /// Take part in what follows a START condition. `transfer` gets the buffer
    /// and how much of it is done.
    async fn sequence(
        &mut self,
        transfer: &mut Option<(Direction, Buffer)>,
    ) -> Result<std::convert::Infallible, End> {
        let byte = u32::from(loop {
            // The end of the START condition is an edge too.
            if self.edge().await? == Edge::Fall {
                break self.byte_receive().await?;
            }
        });
        let Some(matched) = self.cx.regs(|block| block.model.twis_match(byte >> 1)) else {
            return Err(self.quiet().await);
        };
        let direction = if byte & 1 == 0 { Direction::Write } else { Direction::Read };
        act(self.cx, |serial, io| {
            (serial.twis.is_addressed, serial.twis.matched) = (true, matched);
            io.event(if direction == Direction::Write { WRITE } else { READ });
            Ok(())
        });
        self.put(false).await;
        self.bit().await?;
        self.stretch(|twis| twis.prepared[direction as usize]).await?;
        act(self.cx, |serial, io| {
            serial.twis.prepared[direction as usize] = None;
            let (channel, event) = match direction {
                Direction::Write => (&mut serial.rxd, RXSTARTED),
                Direction::Read => (&mut serial.txd, TXSTARTED),
            };
            *transfer = Some((direction, channel.buffer(serial.ram)?));
            io.event(event);
            Ok(())
        });
        let Some((_, buffer)) = transfer else { return Err(End::Halted) };
        match direction {
            Direction::Write => self.receive(buffer).await,
            Direction::Read => self.send(buffer).await,
        }
    }

    fn error(&self, source: u32) {
        act(self.cx, |serial, io| {
            serial.twis.error(source, io);
            Ok(())
        });
    }

    /// Receive bytes. "the extra bytes are discarded and NACKed by the slave."
    async fn receive(&mut self, buffer: &mut Buffer) -> Result<std::convert::Infallible, End> {
        loop {
            self.put(true).await;
            let byte = self.byte_receive().await?;
            let has_room = buffer.done < buffer.size;
            if has_room {
                let address = buffer.address + buffer.done;
                let stored = self.cx.bus_write(address, Size::Byte, byte.into()).await;
                stored.expect("the buffer is in the RAM");
                buffer.done += 1;
            } else {
                self.cx.regs(|block| block.model.rxd.amount = buffer.done);
                self.error(OVERFLOW | DNACK);
            }
            self.put(!has_room).await;
            self.bit().await?;
            self.stretch(|_| Some(0)).await?;
        }
    }

    /// Send bytes, and ORC after the end of the buffer, until the master does
    /// not acknowledge one.
    async fn send(&mut self, buffer: &mut Buffer) -> Result<std::convert::Infallible, End> {
        loop {
            let byte = if buffer.done < buffer.size {
                let byte = self.cx.bus_read(buffer.address + buffer.done, Size::Byte).await;
                buffer.done += 1;
                byte.expect("the buffer is in the RAM") as u8
            } else {
                self.error(OVERREAD);
                self.cx.regs(|block| block.model.orc)
            };
            for bit in (0..8).rev() {
                self.put(byte >> bit & 1 != 0).await;
                self.bit().await?;
            }
            self.put(true).await;
            if self.bit().await? {
                return Err(self.quiet().await);
            }
            self.stretch(|_| Some(0)).await?;
        }
    }
}
