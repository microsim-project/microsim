//! TWI and TWIM, the masters of the two-wire bus, without and with EasyDMA.
//!
//! 4413_417 v1.11 sections 6.29 and 6.31. A start task begins a sequence: a
//! START condition, the address, and bytes in one direction. At the end of each
//! byte the interface does what was asked of it meanwhile: suspend, stop, or go
//! on with a repeated START. With nothing to do it holds SCL low.
//!
//! The TWI has a register for a byte in each direction and holds SCL low until
//! firmware has written or read it. The TWIM takes the bytes from the RAM, and
//! puts them there. [`crate::twi_bus`] has the timing on the bus.
//!
//! # Timing
//!
//! The START condition comes 1.5 µs after the task. TXSTARTED and RXSTARTED
//! come with the task, or with the repeated START, as PTR and MAXCNT are taken
//! over then. LASTTX, LASTRX and BB come with the start of a byte.
//!
//! The TWI is suspended after the last bit of a byte that it receives, before
//! the acknowledge bit, as figure 174 has it. Otherwise it is after the
//! acknowledge bit.
// TODO: check on hardware when TXSTARTED, RXSTARTED and BB come, and whether BB
// comes before the address as well.
//!
//! # Errors
//!
//! After a byte that the slave does not acknowledge the interface waits for
//! STOP: "The STOP task must be issued [...] in software as part of the error
//! handler". A start task that was triggered before is forgotten.
//!
//! # What is a fault
//!
//! What the document does not define or allow: a start task of the TWIM before
//! LASTTX, LASTRX or STOPPED, or of the TWI before TXDSENT, a STOP of the TWIM
//! while it is suspended, a read of no bytes, a buffer outside the RAM, writing
//! TXD before TXDSENT, reading RXD without RXDREADY, and pins that are not
//! configured as table 52 has them. A RESUME of an interface that is not
//! suspended does nothing, which Nordic's drivers count on.
//!
//! ERRORSRC's OVERRUN never comes, as the clock is stretched.

use microsim_core::peripheral::Size;
use microsim_core::peripheral::task::Cx;

use crate::easydma::Buffer;
use crate::interface::{Block, Io, Refused, Short};
use crate::serial::{Mode, Serial, act};
use crate::twi_bus::TwiBus;

const STARTRX: u32 = 0x000;
const STARTTX: u32 = 0x008;
const STOP: u32 = 0x014;
const SUSPEND: u32 = 0x01C;
const RESUME: u32 = 0x020;
const STOPPED: u32 = 0x104;
const RXDREADY: u32 = 0x108;
const TXDSENT: u32 = 0x11C;
const ERROR: u32 = 0x124;
const BB: u32 = 0x138;
const SUSPENDED: u32 = 0x148;
const RXSTARTED: u32 = 0x14C;
const TXSTARTED: u32 = 0x150;
const LASTRX: u32 = 0x15C;
const LASTTX: u32 = 0x160;

pub(crate) const SHORTS: [Short; 8] = [
    (0, BB, SUSPEND),
    (1, BB, STOP),
    (7, LASTTX, STARTRX),
    (8, LASTTX, SUSPEND),
    (9, LASTTX, STOP),
    (10, LASTRX, STARTTX),
    (11, LASTRX, SUSPEND),
    (12, LASTRX, STOP),
];

/// ERRORSRC.
const ANACK: u32 = 1 << 1;
const DNACK: u32 = 1 << 2;

/// tTWI,START, "Time from STARTRX/STARTTX task to transmission started", 1.5 µs
/// (sections 6.29.9.1 and 6.31.8.1), in cycles.
const START: u64 = 96;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Direction {
    Write = 0,
    Read = 1,
}

#[derive(Clone, Default)]
pub(crate) struct Twi {
    pub errorsrc: u32,
    /// A start task was triggered, and its sequence has yet to begin.
    pending: Option<Direction>,
    /// From the first start task until STOPPED.
    is_running: bool,
    /// The cycle of the first START condition, and the one from which on the
    /// bus has been free for long enough.
    start: u64,
    free: u64,
    /// The buffer of the sequence.
    buffer: Option<Buffer>,
    /// LASTTX or LASTRX has come.
    is_last: bool,
    /// STOP was triggered, and STOPPED has not come.
    stopping: bool,
    /// SUSPEND was triggered, and SUSPENDED has not come.
    suspending: bool,
    is_suspended: bool,
    /// The slave did not acknowledge a byte.
    has_failed: bool,
    /// The TWI's TXD, unless the byte has been sent, and whether it is being
    /// sent, and its RXD, unless it was read.
    txd: Option<u8>,
    is_sending: bool,
    rxd: Option<u8>,
}

impl Twi {
    pub fn is_busy(&self) -> bool {
        self.is_running || self.stopping
    }

    /// Forget all but the registers and when the bus is free.
    pub fn idle(&mut self) {
        *self = Twi { errorsrc: self.errorsrc, free: self.free, ..Twi::default() };
    }

    /// Whether the sequence is to end, with a STOP or a repeated START.
    fn ends(&self) -> bool {
        self.stopping || self.pending.is_some() || self.has_failed
    }

    /// Whether the TWI has a byte to send that it has not sent.
    fn has_unsent(&self) -> bool {
        self.txd.is_some() && !self.has_failed
    }

    fn error(&mut self, source: u32, io: &mut Io) {
        self.errorsrc |= source;
        self.has_failed = true;
        self.pending = None;
        io.event(ERROR);
    }

    /// Read RXD, for which the clock may be stretched.
    pub fn read(&mut self, io: &mut Io) -> Result<u32, Refused> {
        let byte = self.rxd.take();
        io.wake();
        byte.map(u32::from).ok_or(Refused::Undefined("a read of the TWI's RXD without RXDREADY"))
    }

    /// Write TXD.
    pub fn write(&mut self, byte: u8) -> Result<(), Refused> {
        if self.txd.is_some() {
            return Err(Refused::Undefined("a write of the TWI's TXD before TXDSENT"));
        }
        self.txd = Some(byte);
        Ok(())
    }
}

impl Serial {
    pub fn twi_task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        let is_twim = self.mode == Mode::Twim;
        match task {
            STARTTX => self.sequence_begin(Direction::Write, io)?,
            STARTRX => self.sequence_begin(Direction::Read, io)?,
            STOP if is_twim && self.twi.is_suspended => {
                return Err(Refused::Undefined("a STOP of a suspended TWIM"));
            }
            STOP if !is_twim && self.twi.has_unsent() && !self.twi.is_sending => {
                return Err(Refused::Undefined("a STOP of the TWI before TXDSENT"));
            }
            STOP => self.twi.stopping = true,
            // "A SUSPEND task has no effect unless the TWI master is actively
            // involved in a transfer."
            SUSPEND => self.twi.suspending = self.twi.is_running && !self.twi.is_suspended,
            RESUME => (self.twi.suspending, self.twi.is_suspended) = (false, false),
            _ => return Err(Refused::Undefined("a task of another interface than the TWI")),
        }
        Ok(())
    }

    fn sequence_begin(&mut self, direction: Direction, io: &mut Io) -> Result<(), Refused> {
        let is_twim = self.mode == Mode::Twim;
        let twi = &self.twi;
        // "the STARTTX or STARTRX tasks should not be triggered again until the
        // TWI master has issued a LASTRX, LASTTX, or STOPPED event."
        let too_early = if is_twim { !twi.is_last } else { twi.has_unsent() };
        if twi.stopping || twi.has_failed || twi.pending.is_some() || twi.is_running && too_early {
            return Err(Refused::Undefined("a start of a two-wire interface that is not ready"));
        }
        self.twi_bus(io.bus)?;
        self.twi.pending = Some(direction);
        if !self.twi.is_running {
            self.twi.is_running = true;
            self.twi.start = self.twi.free.max(io.bus.cycle + START);
            self.buffer_take(direction, io)?;
        }
        Ok(())
    }

    /// Take over the buffer of a sequence that begins.
    fn buffer_take(&mut self, direction: Direction, io: &mut Io) -> Result<(), Refused> {
        if self.mode == Mode::Twi {
            return Ok(());
        }
        let (channel, event) = match direction {
            Direction::Write => (&mut self.txd, TXSTARTED),
            Direction::Read => (&mut self.rxd, RXSTARTED),
        };
        let buffer = channel.buffer(self.ram)?;
        if direction == Direction::Read && buffer.size == 0 {
            return Err(Refused::Undefined("a read of no bytes of the TWIM"));
        }
        (self.twi.buffer, self.twi.is_last) = (Some(buffer), false);
        io.event(event);
        Ok(())
    }
}

type SerialCx = Cx<Block<Serial>>;

fn state<T>(cx: &SerialCx, of: impl FnOnce(&mut Twi) -> T) -> T {
    cx.regs(|block| of(&mut block.model.twi))
}

/// Do what was started, until STOP, or stop.
pub(crate) async fn step(cx: &SerialCx) {
    let (is_running, start, stopping) = state(cx, |twi| (twi.is_running, twi.start, twi.stopping));
    if is_running {
        cx.until(start).await;
        let mut bus = None;
        act(cx, |serial, io| {
            bus = Some(serial.twi_bus(io.bus)?);
            Ok(())
        });
        let Some(bus) = bus else { return };
        run(cx, bus).await;
    }
    if is_running || stopping {
        act(cx, |serial, io| {
            serial.twi.idle();
            io.event(STOPPED);
            Ok(())
        });
    } else {
        cx.written().await;
    }
}

/// Do sequences from the first START condition to the STOP condition.
async fn run(cx: &SerialCx, mut bus: TwiBus) {
    bus.start(cx).await;
    while let Some(direction) = state(cx, |twi| twi.pending.take()) {
        let address = cx.regs(|block| block.model.address);
        let byte = (address << 1) as u8 | direction as u8;
        if bus.byte_send(cx, byte).await {
            data(cx, &mut bus, direction).await;
        } else {
            act(cx, |serial, io| {
                serial.twi.error(ANACK, io);
                Ok(())
            });
        }
        let has_failed = state(cx, |twi| twi.has_failed);
        // On an nRF52840-QIAA-D the last transfer's AMOUNT was still there
        // after the ERROR of a byte that was not acknowledged, before a STOP.
        if !has_failed {
            amount_update(cx, direction);
        }
        let goes_on = next_wait(cx).await;
        if has_failed {
            amount_update(cx, direction);
        }
        if !goes_on {
            break;
        }
        act(cx, |serial, io| match serial.twi.pending {
            Some(direction) => serial.buffer_take(direction, io),
            None => Ok(()),
        });
        bus.restart(cx).await;
    }
    bus.stop(cx).await;
    let free = cx.now() + bus.free;
    state(cx, |twi| twi.free = free);
}

/// Have AMOUNT count what the TWIM transferred.
fn amount_update(cx: &SerialCx, direction: Direction) {
    cx.regs(|block| {
        let serial = &mut block.model;
        if let Some(buffer) = serial.twi.buffer.take() {
            match direction {
                Direction::Write => serial.txd.amount = buffer.done,
                Direction::Read => serial.rxd.amount = buffer.done,
            }
        }
    });
}

async fn data(cx: &SerialCx, bus: &mut TwiBus, direction: Direction) {
    match (state(cx, |twi| twi.buffer), direction) {
        (None, Direction::Write) => bytes_send(cx, bus).await,
        (None, Direction::Read) => bytes_receive(cx, bus).await,
        (Some(buffer), Direction::Write) => buffer_send(cx, bus, buffer).await,
        (Some(buffer), Direction::Read) => buffer_receive(cx, bus, buffer).await,
    }
}

/// Wait while the interface is suspended, and suspend it if that was asked for.
async fn suspended(cx: &SerialCx) {
    loop {
        act(cx, |serial, io| {
            if serial.twi.suspending {
                (serial.twi.suspending, serial.twi.is_suspended) = (false, true);
                io.event(SUSPENDED);
            }
            Ok(())
        });
        if !state(cx, |twi| twi.is_suspended) {
            return;
        }
        cx.written().await;
    }
}

/// Hold the bus until there is a STOP, or another sequence, which it returns.
async fn next_wait(cx: &SerialCx) -> bool {
    loop {
        suspended(cx).await;
        let (stopping, starts) = state(cx, |twi| (twi.stopping, twi.pending.is_some()));
        if stopping || starts {
            return !stopping;
        }
        cx.written().await;
    }
}

/// Generate the event that a byte begins, `last` or not.
fn byte_begin(cx: &SerialCx, event: u32, last: bool) {
    act(cx, |serial, io| {
        if last {
            serial.twi.is_last = true;
            io.event(event);
        }
        Ok(())
    });
}

/// Send what is in the TWIM's `buffer`.
async fn buffer_send(cx: &SerialCx, bus: &mut TwiBus, buffer: Buffer) {
    for n in 0..buffer.size {
        suspended(cx).await;
        if state(cx, |twi| twi.ends()) {
            return;
        }
        byte_begin(cx, LASTTX, n + 1 == buffer.size);
        let byte = cx.bus_read(buffer.address + n, Size::Byte).await;
        let byte = byte.expect("the buffer is in the RAM") as u8;
        let acknowledged = bus.byte_send(cx, byte).await;
        act(cx, |serial, io| {
            // "In case of NACK error, includes the NACK'ed byte."
            serial.twi.buffer = Some(Buffer { done: n + 1, ..buffer });
            if !acknowledged {
                serial.twi.error(DNACK, io);
            }
            Ok(())
        });
    }
}

/// Fill the TWIM's `buffer`. The last byte is not acknowledged, nor is one
/// before that during which STOP is triggered.
async fn buffer_receive(cx: &SerialCx, bus: &mut TwiBus, buffer: Buffer) {
    for n in 0..buffer.size {
        suspended(cx).await;
        let last = n + 1 == buffer.size;
        byte_begin(cx, LASTRX, last);
        let byte = bus.byte_receive(cx).await;
        let ends = last || state(cx, |twi| twi.ends());
        bus.bit(cx, ends).await;
        let stored = cx.bus_write(buffer.address + n, Size::Byte, byte.into()).await;
        stored.expect("the buffer is in the RAM");
        state(cx, |twi| twi.buffer = Some(Buffer { done: n + 1, ..buffer }));
        if ends {
            return;
        }
    }
}

/// Send the bytes that firmware writes to TXD. "the TWI master will stretch the
/// clock until the CPU has written a byte to the TXD register."
async fn bytes_send(cx: &SerialCx, bus: &mut TwiBus) {
    loop {
        suspended(cx).await;
        if state(cx, |twi| twi.ends()) {
            return;
        }
        let Some(byte) = state(cx, |twi| twi.txd) else {
            cx.written().await;
            continue;
        };
        state(cx, |twi| twi.is_sending = true);
        byte_begin(cx, BB, true);
        let acknowledged = bus.byte_send(cx, byte).await;
        act(cx, |serial, io| {
            (serial.twi.txd, serial.twi.is_sending) = (None, false);
            if !acknowledged {
                serial.twi.error(DNACK, io);
            }
            io.event(TXDSENT);
            Ok(())
        });
    }
}

/// Receive bytes to RXD, until STOP or a start task. "the TWI master will delay
/// sending the ACK/NACK bit by stretching the clock until the CPU has extracted
/// the received byte".
async fn bytes_receive(cx: &SerialCx, bus: &mut TwiBus) {
    loop {
        byte_begin(cx, BB, true);
        let byte = bus.byte_receive(cx).await;
        act(cx, |serial, io| {
            serial.twi.rxd = Some(byte);
            io.event(RXDREADY);
            Ok(())
        });
        loop {
            suspended(cx).await;
            if state(cx, |twi| twi.rxd.is_none()) {
                break;
            }
            cx.written().await;
        }
        let ends = state(cx, |twi| twi.ends());
        bus.bit(cx, ends).await;
        if ends {
            return;
        }
        suspended(cx).await;
    }
}
