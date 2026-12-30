//! UARTE, the UARTs with EasyDMA, and UART, the one without, which shares its
//! registers with UARTE0.
//!
//! 4413_417 v1.11 sections 6.33 and 6.34. ENABLE says which of the two it is.
//! Section 6.33 leaves out much of what section 6.34 has, and where nothing
//! speaks against it the UART does as the UARTE.
//!
//! # Timing
//!
//! A bit takes a whole number of periods of the 16 MHz clock, which gives the
//! "actual rate" of each value of BAUDRATE. A frame starts 1 µs after STARTTX,
//! and the next one right after it. The receiver listens from 1 µs after
//! STARTRX, reads each bit in its middle, and a byte is there with the middle
//! of its first stop bit. It is in the RAM at that cycle too, if there is a
//! buffer.
//!
//! TXSTARTED and RXSTARTED come with the tasks, as PTR and MAXCNT are taken
//! over then. The document gives no time for them, and nrfx's driver counts on
//! RXSTARTED within a few cycles.
//!
//! STOPRX has the receiver go on for the time of four frames. Bytes that come
//! until then go to the buffer, if it has room, or stay in the FIFO.
//!
//! # The FIFO
//!
//! The UART's has six bytes (section 6.33.5). Of the UARTE's the document says
//! only that a buffer for all of it needs more than four, and it has five here.
//! A byte that comes while it is full is lost, as section 6.34.3 says. The
//! description of ERRORSRC has the previous one lost.
// TODO: check on hardware how many bytes the UARTE's FIFO has, and which one an
// overrun loses.
//!
//! # What is a fault
//!
//! What the document does not define or allow: tasks while it is not enabled, a
//! start before the last transfer has ended, FLUSHRX before RXTO, changing the
//! pins while it is enabled, disabling it before it has stopped, values of
//! BAUDRATE without a rate, a buffer outside the RAM, and of the UART writing
//! TXD before TXDRDY or reading RXD without RXDRDY. An input whose buffer is
//! disconnected in PIN_CNF is one too, as nothing says what the UART sees.

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Size};
use microsim_core::sim::net::{InputId, Level, NetId};
use microsim_core::sim::{first, join};

use crate::Shared;
use crate::interface::{self, Block, Io, Model, Refused, Short};
use crate::nvmc::Area;
use crate::pads::{Use, pin_output, pin_release, pin_take};
use crate::ppi::PERIOD;

const STARTRX: u32 = 0x000;
const STOPRX: u32 = 0x004;
const STARTTX: u32 = 0x008;
const STOPTX: u32 = 0x00C;
const SUSPEND: u32 = 0x01C;
const FLUSHRX: u32 = 0x02C;
const CTS: u32 = 0x100;
const NCTS: u32 = 0x104;
const RXDRDY: u32 = 0x108;
const ENDRX: u32 = 0x110;
const TXDRDY: u32 = 0x11C;
const ENDTX: u32 = 0x120;
const ERROR: u32 = 0x124;
const RXTO: u32 = 0x144;
const RXSTARTED: u32 = 0x14C;
const TXSTARTED: u32 = 0x150;
const TXSTOPPED: u32 = 0x158;
const ERRORSRC: u32 = 0x480;
const ENABLE: u32 = 0x500;
const PSEL: u32 = 0x508;
const PSEL_END: u32 = PSEL + 4 * 4;
const RXD: u32 = 0x518;
const TXD: u32 = 0x51C;
const BAUDRATE: u32 = 0x524;
const RXD_PTR: u32 = 0x534;
const RXD_MAXCNT: u32 = 0x538;
const RXD_AMOUNT: u32 = 0x53C;
const TXD_PTR: u32 = 0x544;
const TXD_MAXCNT: u32 = 0x548;
const TXD_AMOUNT: u32 = 0x54C;
const CONFIG: u32 = 0x56C;

/// ERRORSRC.
const OVERRUN: u32 = 1;
const PARITY_ERROR: u32 = 1 << 1;
const FRAMING: u32 = 1 << 2;
const BREAK: u32 = 1 << 3;

/// CONFIG.
const HWFC: u32 = 1;
const PARITY: u32 = 7 << 1;
const STOP: u32 = 1 << 4;

/// CONNECT of the PSEL registers: disconnected.
const DISCONNECTED: u32 = 1 << 31;

/// The signals, in the order of their PSEL registers.
const RTS: usize = 0;
const TX: usize = 1;
const CTS_IN: usize = 2;
const RX: usize = 3;

/// BAUDRATE: the values that it has a rate for.
const RATES: [u32; 18] = [
    0x0004_F000,
    0x0009_D000,
    0x0013_B000,
    0x0027_5000,
    0x003A_F000,
    0x004E_A000,
    0x0075_C000,
    0x0080_0000,
    0x009D_0000,
    0x00E5_0000,
    0x00EB_0000,
    0x013A_9000,
    0x01D6_0000,
    0x03B0_0000,
    0x0400_0000,
    0x0740_0000,
    0x0F00_0000,
    0x1000_0000,
];

/// tUARTE,START, "Time from STARTRX/STARTTX task to transmission started", 1 µs
/// (section 6.34.10.1), in cycles.
const START: u64 = 64;

/// "Data received when the internal RX FIFO is filled up, will be lost."
const UARTE_FIFO: usize = 5;
/// "a FIFO capable of storing six incoming RXD bytes".
const UART_FIFO: usize = 6;
/// The UART "will deactivate the RTS signal when there is only space for four
/// more bytes in the receiver FIFO".
const SPARE: usize = 4;

/// What ENABLE has it be.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Off = 0,
    Uart = 4,
    Uarte = 8,
}

/// The buffer of an EasyDMA channel. The first `taken` bytes have been, or are
/// being, transferred, and the first `done` have been.
#[derive(Clone, Copy)]
struct Buffer {
    address: u32,
    size: u32,
    taken: u32,
    done: u32,
}

/// The registers of an EasyDMA channel.
#[derive(Clone, Copy, Default)]
struct Channel {
    ptr: u32,
    maxcnt: u32,
    amount: u32,
}

impl Channel {
    /// The buffer of a transfer that starts, which must be in `ram`.
    ///
    /// "If the TXD.PTR and the RXD.PTR are not pointing to the Data RAM region,
    /// an EasyDMA transfer may result in a HardFault or RAM corruption."
    fn buffer(&self, (start, size): Area) -> Result<Buffer, Refused> {
        let first = u64::from(self.ptr);
        let ram = u64::from(start)..=u64::from(start) + u64::from(size);
        if self.maxcnt != 0
            && !(ram.contains(&first) && ram.contains(&(first + u64::from(self.maxcnt))))
        {
            return Err(Refused::Undefined("an EasyDMA buffer outside the RAM"));
        }
        Ok(Buffer { address: self.ptr, size: self.maxcnt, taken: 0, done: 0 })
    }
}

#[derive(Clone, Default)]
struct Transmitter {
    /// The transfer, and the cycle at which it starts.
    buffer: Option<(Buffer, u64)>,
    /// STOPTX was triggered, and TXSTOPPED has not come.
    stopping: bool,
    /// Of the UART: STARTTX was triggered, the byte in TXD, and whether it is
    /// being sent.
    started: bool,
    byte: Option<u8>,
    sending: bool,
}

#[derive(Clone, Default)]
struct Receiver {
    /// It listens from this cycle on.
    from: Option<u64>,
    /// The buffer of a STARTRX, and the cycle at which that takes effect.
    starting: Option<(Buffer, u64)>,
    buffer: Option<Buffer>,
    /// The cycle at which it stops, after STOPRX.
    stops: Option<u64>,
    /// FLUSHRX was triggered.
    flushing: Option<Buffer>,
    fifo: VecDeque<u8>,
    /// RTS stays inactive until the FIFO is empty.
    full: bool,
    /// Counts the times that it stopped, so that a frame under way is dropped.
    epoch: u64,
}

#[derive(Clone)]
pub(crate) struct Uarte {
    ram: Area,
    /// The UART shares the registers.
    has_uart: bool,
    mode: Mode,
    psel: [u32; 4],
    baudrate: u32,
    config: u32,
    errorsrc: u32,
    rxd: Channel,
    txd: Channel,
    tx: Transmitter,
    rx: Receiver,
    /// The last clear level of CTS.
    cts: Option<Level>,
}

/// A frame on the line.
#[derive(Clone, Copy)]
struct Frame {
    /// The cycles of a bit.
    bit: u64,
    parity: bool,
    stop: u64,
}

impl Frame {
    /// The bits before the stop bits.
    fn stop_bit(&self) -> u64 {
        9 + u64::from(self.parity)
    }

    fn length(&self) -> u64 {
        (self.stop_bit() + self.stop) * self.bit
    }

    /// The levels of the bits, the first in bit 0.
    fn bits(&self, byte: u8) -> u32 {
        let mut bits = u32::from(byte) << 1 | 0b11 << self.stop_bit();
        if self.parity {
            bits |= (byte.count_ones() & 1) << 9;
        }
        bits
    }
}

impl Uarte {
    /// One with buffers in `ram`, and with the UART if `has_uart`.
    pub fn new(ram: Area, has_uart: bool) -> Uarte {
        Uarte {
            ram,
            has_uart,
            mode: Mode::Off,
            psel: [u32::MAX; 4],
            baudrate: 0x0400_0000,
            config: 0,
            errorsrc: 0,
            rxd: Channel::default(),
            txd: Channel::default(),
            tx: Transmitter::default(),
            rx: Receiver::default(),
            cts: None,
        }
    }

    fn frame(&self) -> Frame {
        Frame {
            // The table of BAUDRATE has 16 MHz divided by this as the actual
            // rates.
            bit: (1 << 32) / u64::from(self.baudrate) * PERIOD,
            parity: self.config & PARITY != 0,
            stop: if self.config & STOP == 0 { 1 } else { 2 },
        }
    }

    fn flow_control(&self) -> bool {
        self.config & HWFC != 0
    }

    /// The number of the pin of `signal`, if it has one.
    fn pin(&self, signal: usize) -> Option<usize> {
        let psel = self.psel[signal];
        (psel & DISCONNECTED == 0).then_some(psel as usize & 0x3F)
    }

    /// The pins that it has while it is enabled.
    fn pins(&self) -> impl Iterator<Item = (usize, Use)> {
        // "If flow control is not enabled, the interface will behave as if the
        // CTS and RTS lines are kept active all the time."
        let flow_control = self.flow_control();
        [(RTS, Use::Output(true)), (TX, Use::Output(true)), (CTS_IN, Use::Input), (RX, Use::Input)]
            .into_iter()
            .filter(move |&(signal, _)| flow_control || signal == TX || signal == RX)
            .filter_map(|(signal, uses)| Some((self.pin(signal)?, uses)))
    }

    /// The net and the input of `signal`, if its pin is on the package.
    fn input(&self, signal: usize, bus: &BusCx) -> Option<(NetId, InputId)> {
        bus.shared::<Shared>().pads.pin(self.pin(signal)?)?.input()
    }

    /// Refuse to read `signal` if the input buffer of its pin is disconnected.
    fn input_check(&self, signal: usize, bus: &BusCx) -> Result<(), Refused> {
        let pin = self.pin(signal).and_then(|pin| bus.shared::<Shared>().pads.pin(pin));
        if pin.is_some_and(|pin| !pin.is_connected()) {
            return Err(Refused::Undefined("an input of a UART without its input buffer"));
        }
        Ok(())
    }

    /// Whether the other side lets it send.
    fn may_send(&self, bus: &mut BusCx) -> Result<bool, Refused> {
        if !self.flow_control() {
            return Ok(true);
        }
        self.input_check(CTS_IN, bus)?;
        let Some((net, input)) = self.input(CTS_IN, bus) else {
            return Err(Refused::Undefined("flow control without a pin for CTS"));
        };
        let (since, reads) = bus.nets.reading_stretch_at(input, bus.time());
        if let Some(finding) = Finding::unclear_input(reads, net, since, "a UART's CTS") {
            bus.report(finding);
        }
        Ok(reads == Level::Low)
    }

    /// Drive RTS, which is active low.
    fn rts_drive(&mut self, bus: &mut BusCx) {
        let size = if self.mode == Mode::Uart { UART_FIFO } else { UARTE_FIFO };
        let held = self.rx.fifo.len();
        // "The RTS signal will first be activated again when the FIFO has been
        // emptied".
        self.rx.full = held + SPARE >= size || self.rx.full && held != 0;
        let is_active = self.rx.from.is_some() && self.rx.stops.is_none() && !self.rx.full;
        if self.flow_control()
            && self.mode != Mode::Off
            && let Some(pin) = self.pin(RTS)
        {
            pin_output(bus, pin, !is_active);
        }
    }

    fn enable(&mut self, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        let mode = match value {
            0 => Mode::Off,
            4 if self.has_uart => Mode::Uart,
            8 => Mode::Uarte,
            _ => return Err(Refused::Undefined("a reserved value of ENABLE")),
        };
        if mode == self.mode {
            return Ok(());
        }
        if self.mode != Mode::Off {
            // "if STOPTX and/or STOPRX is sent, software shall wait until the
            // TXSTOPPED and/or RXTO event is received in response, before
            // disabling the peripheral".
            let tx = &self.tx;
            if tx.buffer.is_some() || tx.byte.is_some() || tx.stopping || self.rx.stops.is_some() {
                return Err(Refused::Undefined("disabling a UART that has not stopped"));
            }
            if mode != Mode::Off {
                return Err(Refused::Undefined("a UART that becomes the other while enabled"));
            }
            let pins: Vec<_> = self.pins().collect();
            pins.into_iter().for_each(|(pin, uses)| pin_release(bus, pin, uses));
            self.tx = Transmitter::default();
            self.rx = Receiver { epoch: self.rx.epoch + 1, ..Receiver::default() };
            self.cts = None;
        }
        self.mode = mode;
        if mode != Mode::Off {
            for (pin, uses) in self.pins().collect::<Vec<_>>() {
                pin_take(bus, pin, uses)?;
            }
        }
        Ok(())
    }

    /// Refuse to change how frames are while there may be any.
    fn idle_check(&self) -> Result<(), Refused> {
        let tx = &self.tx;
        if tx.buffer.is_some() || tx.byte.is_some() || self.rx.from.is_some() {
            return Err(Refused::Undefined("a change of BAUDRATE or CONFIG of a started UART"));
        }
        Ok(())
    }

    fn receive_start(&mut self, io: &mut Io) -> Result<(), Refused> {
        let now = io.bus.cycle;
        if self.mode == Mode::Uarte {
            if self.rx.starting.is_some() || self.rx.buffer.is_some() {
                return Err(Refused::Undefined("STARTRX before the last buffer's ENDRX"));
            }
            self.rx.starting = Some((self.rxd.buffer(self.ram)?, now + START));
            io.event(RXSTARTED);
        }
        self.rx.from.get_or_insert(now + START);
        self.rx.stops = None;
        Ok(())
    }

    /// "the UART is able to receive bytes for a period of time equal to the
    /// time needed to send four bytes on the configured baud rate."
    fn receive_stop(&mut self, now: u64) {
        self.rx.stops.get_or_insert(now + 4 * self.frame().length());
    }

    /// The tasks of the UART.
    fn uart_task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        let now = io.bus.cycle;
        match task {
            STARTRX => self.receive_start(io)?,
            STOPRX => self.receive_stop(now),
            STARTTX => self.tx.started = true,
            // "A UART transmission sequence is stopped immediately".
            STOPTX if self.tx.sending => {
                return Err(Refused::Undefined("STOPTX while the UART sends a byte"));
            }
            STOPTX => (self.tx.started, self.tx.byte) = (false, None),
            // "an ongoing TXD byte transmission will be completed before the
            // UART is suspended", and the receiver does as for a STOPRX.
            SUSPEND => {
                self.tx.started = false;
                self.receive_stop(now);
            }
            _ => return Err(Refused::Undefined("a task of the UARTE while it is the UART")),
        }
        Ok(())
    }

    /// The tasks of the UARTE.
    fn uarte_task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        let now = io.bus.cycle;
        match task {
            STARTRX => self.receive_start(io)?,
            STOPRX => self.receive_stop(now),
            STARTTX if self.tx.buffer.is_some() => {
                return Err(Refused::Undefined("STARTTX before the last buffer's ENDTX"));
            }
            STARTTX => {
                self.tx.buffer = Some((self.txd.buffer(self.ram)?, now + START));
                io.event(TXSTARTED);
            }
            STOPTX => self.tx.stopping = true,
            FLUSHRX if self.rx.from.is_some() || self.rx.flushing.is_some() => {
                return Err(Refused::Undefined("FLUSHRX before RXTO"));
            }
            FLUSHRX => self.rx.flushing = Some(self.rxd.buffer(self.ram)?),
            _ => return Err(Refused::Undefined("a task of the UART while it is the UARTE")),
        }
        Ok(())
    }

    /// A byte has come.
    fn receive(&mut self, byte: u8, io: &mut Io) {
        let size = if self.mode == Mode::Uart { UART_FIFO } else { UARTE_FIFO };
        if self.rx.fifo.len() == size {
            self.error(OVERRUN, io);
            return;
        }
        self.rx.fifo.push_back(byte);
        // The UART's comes "every time a new byte is moved to the RXD
        // register", which is where the FIFO's first byte is.
        if self.mode == Mode::Uarte || self.rx.fifo.len() == 1 {
            io.event(RXDRDY);
        }
    }

    fn error(&mut self, source: u32, io: &mut Io) {
        self.errorsrc |= source;
        io.event(ERROR);
    }

    /// The next byte for the buffer, and its address.
    fn stored(&mut self) -> Option<(u32, u8)> {
        let buffer = self.rx.buffer.as_mut().filter(|buffer| buffer.taken < buffer.size)?;
        let byte = self.rx.fifo.pop_front()?;
        buffer.taken += 1;
        Some((buffer.address + buffer.taken - 1, byte))
    }

    /// Generate ENDRX if the buffer is full, or in any case if `end`.
    fn buffer_end(&mut self, end: bool, io: &mut Io) {
        if let Some(buffer) = self.rx.buffer
            && (end || buffer.done == buffer.size)
        {
            self.rx.buffer = None;
            self.rxd.amount = buffer.done;
            io.event(ENDRX);
        }
    }

    /// The cycle at which the receiver has to start, stop or flush.
    fn receive_due(&self) -> Option<u64> {
        let start = self.rx.starting.map(|(_, cycle)| cycle);
        start.into_iter().chain(self.rx.stops).chain(self.rx.flushing.map(|_| 0)).min()
    }

    fn undefined_register(offset: u32) -> Refused {
        match offset {
            RXD => Refused::Undefined("a read of RXD without RXDRDY"),
            _ => Refused::Undefined("a write of TXD before STARTTX or TXDRDY"),
        }
    }
}

impl Model for Uarte {
    const SHORTS: &'static [Short] =
        &[(3, CTS, STARTRX), (4, NCTS, STOPRX), (5, ENDRX, STARTRX), (6, ENDRX, STOPRX)];

    /// Only the UART has those of CTS (section 6.33.10).
    fn shortcuts(&self) -> u32 {
        if self.has_uart { 0xF << 3 } else { 3 << 5 }
    }

    fn task(&mut self, task: u32, io: &mut Io) -> Result<(), Refused> {
        match self.mode {
            Mode::Off => return Err(Refused::Undefined("a task of a UART that is not enabled")),
            Mode::Uart => self.uart_task(task, io)?,
            Mode::Uarte => self.uarte_task(task, io)?,
        }
        self.rts_drive(io.bus);
        Ok(())
    }

    fn nets(&self, bus: &BusCx) -> Vec<NetId> {
        let cts = self.flow_control() && self.mode != Mode::Off;
        let cts = cts.then(|| self.input(CTS_IN, bus)).flatten();
        cts.into_iter().map(|(net, _)| net).collect()
    }

    /// Generate CTS or NCTS as the pin changes.
    fn wake(&mut self, io: &mut Io) -> Result<(), Refused> {
        if !self.flow_control() || self.mode == Mode::Off {
            return Ok(());
        }
        let Some((_, input)) = self.input(CTS_IN, io.bus) else { return Ok(()) };
        let level = io.bus.nets.reading_at(input, io.bus.time());
        let event = match level {
            Level::Low => CTS,
            Level::High => NCTS,
            _ => return Ok(()),
        };
        let before = self.cts.replace(level);
        if before.is_some_and(|before| before != level) {
            self.input_check(CTS_IN, io.bus)?;
            io.event(event);
        }
        Ok(())
    }

    fn read(&mut self, offset: u32, io: &mut Io) -> Result<u32, Refused> {
        Ok(match offset {
            ERRORSRC => self.errorsrc,
            ENABLE => self.mode as u32,
            PSEL..PSEL_END => self.psel[(offset - PSEL) as usize / 4],
            RXD if self.has_uart => {
                let byte = (self.mode == Mode::Uart).then(|| self.rx.fifo.pop_front()).flatten();
                let byte = byte.ok_or_else(|| Uarte::undefined_register(offset))?;
                if !self.rx.fifo.is_empty() {
                    io.event(RXDRDY);
                }
                self.rts_drive(io.bus);
                byte.into()
            }
            TXD if self.has_uart => {
                return Err(Refused::Undefined("a read of TXD, which can only be written"));
            }
            BAUDRATE => self.baudrate,
            RXD_PTR => self.rxd.ptr,
            RXD_MAXCNT => self.rxd.maxcnt,
            RXD_AMOUNT => self.rxd.amount,
            TXD_PTR => self.txd.ptr,
            TXD_MAXCNT => self.txd.maxcnt,
            TXD_AMOUNT => self.txd.amount,
            CONFIG => self.config,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, io: &mut Io) -> Result<(), Refused> {
        match offset {
            ERRORSRC => self.errorsrc &= !value,
            ENABLE => {
                self.enable(value, io.bus)?;
                self.wake(io)?;
            }
            // They "must only be configured when the UARTE is disabled."
            PSEL..PSEL_END if self.mode != Mode::Off => {
                return Err(Refused::Undefined("a write of a PSEL register of an enabled UART"));
            }
            PSEL..PSEL_END => self.psel[(offset - PSEL) as usize / 4] = value,
            TXD if self.has_uart => {
                if self.mode != Mode::Uart || !self.tx.started || self.tx.byte.is_some() {
                    return Err(Uarte::undefined_register(offset));
                }
                self.tx.byte = Some(value as u8);
            }
            BAUDRATE if !RATES.contains(&value) => {
                return Err(Refused::Undefined("a BAUDRATE that the document has no rate for"));
            }
            BAUDRATE => {
                self.idle_check()?;
                self.baudrate = value;
            }
            RXD_PTR => self.rxd.ptr = value,
            TXD_PTR => self.txd.ptr = value,
            RXD_MAXCNT | TXD_MAXCNT if value > 0xFFFF => {
                return Err(Refused::Undefined("a MAXCNT above 0xFFFF"));
            }
            RXD_MAXCNT => self.rxd.maxcnt = value,
            TXD_MAXCNT => self.txd.maxcnt = value,
            RXD_AMOUNT | TXD_AMOUNT => {
                return Err(Refused::Undefined("a write of AMOUNT, which can only be read"));
            }
            CONFIG
                if value & !(HWFC | PARITY | STOP) != 0
                    || ![0, PARITY].contains(&(value & PARITY)) =>
            {
                return Err(Refused::Undefined("a reserved value of CONFIG"));
            }
            CONFIG => {
                self.idle_check()?;
                if self.mode != Mode::Off && (value ^ self.config) & HWFC != 0 {
                    return Err(Refused::Undefined("a change of HWFC of an enabled UART"));
                }
                self.config = value;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// The GPIO takes its pins back by itself.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

type Uart = Cx<Block<Uarte>>;

/// Send and receive.
pub(crate) async fn run(cx: Uart) {
    let line = join(transmit(&cx), listen(&cx));
    join(join(line, buffers(&cx)), interface::run(cx)).await;
}

/// Do something that can generate events.
fn act(cx: &Uart, act: impl FnOnce(&mut Uarte, &mut Io) -> Result<(), Refused>) {
    cx.access(|block, bus| block.drive(bus, act));
}

fn event(cx: &Uart, event: u32) {
    act(cx, |_, io| {
        io.event(event);
        Ok(())
    });
}

async fn transmit(cx: &Uart) {
    loop {
        let (buffer, byte, stops) = cx.regs(|block| {
            let tx = &block.model.tx;
            (tx.buffer, tx.byte, tx.stopping)
        });
        if let Some((buffer, start)) = buffer {
            cx.until(start).await;
            buffer_send(cx, buffer).await;
        } else if let Some(byte) = byte {
            byte_send(cx, byte).await;
        } else if stops {
            // "A TXSTOPPED event will be generated when the UARTE transmitter
            // has stopped."
            act(cx, |uarte, io| {
                uarte.tx.stopping = false;
                io.event(TXSTOPPED);
                Ok(())
            });
        } else {
            cx.written().await;
        }
    }
}

/// Send what is in `buffer`, until STOPTX. "If the ENDTX event has not already
/// been generated when the UARTE transmitter has come to a stop, the UARTE will
/// generate the ENDTX event explicitly".
async fn buffer_send(cx: &Uart, buffer: Buffer) {
    let stops = || cx.regs(|block| block.model.tx.stopping);
    let mut sent = 0;
    while sent < buffer.size && !stops() {
        clear_to_send(cx, stops).await;
        if stops() {
            break;
        }
        let byte = cx.bus_read(buffer.address + sent, Size::Byte).await;
        frame_send(cx, byte.expect("the buffer is in the RAM") as u8).await;
        sent += 1;
        event(cx, TXDRDY);
    }
    act(cx, |uarte, io| {
        uarte.tx.buffer = None;
        uarte.txd.amount = sent;
        io.event(ENDTX);
        Ok(())
    });
}

/// Send the byte in the UART's TXD.
async fn byte_send(cx: &Uart, byte: u8) {
    let stops = || cx.regs(|block| block.model.tx.byte.is_none());
    clear_to_send(cx, stops).await;
    if stops() {
        return;
    }
    cx.regs(|block| block.model.tx.sending = true);
    frame_send(cx, byte).await;
    act(cx, |uart, io| {
        (uart.tx.byte, uart.tx.sending) = (None, false);
        io.event(TXDRDY);
        Ok(())
    });
}

/// Wait until CTS is active, or `stops`.
async fn clear_to_send(cx: &Uart, stops: impl Fn() -> bool) {
    while !stops() {
        let mut may_send = false;
        act(cx, |uarte, io| {
            may_send = uarte.may_send(io.bus)?;
            Ok(())
        });
        if may_send {
            return;
        }
        let cts = cx.access(|block, bus| block.model.input(CTS_IN, bus));
        let cts = cts.map(|(net, _)| cx.changed(net));
        first(cts.into_iter().chain([cx.written()])).await;
    }
}

async fn frame_send(cx: &Uart, byte: u8) {
    let (frame, pin) = cx.regs(|block| (block.model.frame(), block.model.pin(TX)));
    let bits = frame.bits(byte);
    for bit in 0..frame.stop_bit() + frame.stop {
        if let Some(pin) = pin {
            cx.access(|_, bus| pin_output(bus, pin, bits >> bit & 1 != 0));
        }
        cx.clocks(frame.bit).await;
    }
}

/// Start and stop the receiver, and flush its FIFO.
async fn buffers(cx: &Uart) {
    loop {
        match cx.regs(|block| block.model.receive_due()) {
            None => cx.written().await,
            Some(cycle) if cycle > cx.now() => {
                first([cx.until(cycle), cx.written()]).await;
            }
            Some(_) => receiver_step(cx).await,
        }
    }
}

async fn receiver_step(cx: &Uart) {
    let now = cx.now();
    let rx = cx.regs(|block| block.model.rx.clone());
    if let Some((buffer, start)) = rx.starting
        && start <= now
    {
        cx.regs(|block| {
            let rx = &mut block.model.rx;
            (rx.starting, rx.buffer) = (None, Some(buffer));
        });
        store(cx).await;
    } else if let Some(buffer) = rx.flushing {
        cx.regs(|block| block.model.rx.buffer = Some(buffer));
        store(cx).await;
        // "The UARTE will generate the ENDRX event after completing the FLUSHRX
        // task even if the RX FIFO was empty or if the RX buffer does not get
        // filled up."
        act(cx, |uarte, io| {
            uarte.rx.flushing = None;
            uarte.buffer_end(true, io);
            Ok(())
        });
    } else {
        act(cx, |uarte, io| {
            uarte.buffer_end(true, io);
            Ok(())
        });
        // ENDRX can have started it again, through a shortcut.
        act(cx, |uarte, io| {
            if uarte.rx.stops.is_some_and(|stops| stops <= now) {
                (uarte.rx.stops, uarte.rx.from) = (None, None);
                uarte.rx.epoch += 1;
                io.event(RXTO);
            }
            Ok(())
        });
    }
}

/// Move what is in the FIFO to the buffer.
async fn store(cx: &Uart) {
    while let Some((address, byte)) = cx.regs(|block| block.model.stored()) {
        let stored = cx.bus_write(address, Size::Byte, byte.into()).await;
        stored.expect("the buffer is in the RAM");
        cx.regs(|block| {
            if let Some(buffer) = &mut block.model.rx.buffer {
                buffer.done += 1;
            }
        });
    }
    act(cx, |uarte, io| {
        uarte.buffer_end(false, io);
        uarte.rts_drive(io.bus);
        Ok(())
    });
}

/// Receive frames while the receiver listens.
async fn listen(cx: &Uart) {
    loop {
        let from = cx.regs(|block| block.model.rx.from);
        let line = cx.access(|block, bus| block.model.input(RX, bus));
        match (from, line) {
            (Some(from), Some(_)) if from > cx.now() => {
                first([cx.until(from), cx.written()]).await;
            }
            (Some(_), Some(line)) => line_listen(cx, line).await,
            _ => cx.written().await,
        }
    }
}

/// What RXD reads at the cycle being processed. Not clear is a finding.
fn line_read(cx: &Uart, (net, input): (NetId, InputId)) -> Level {
    cx.access(|_, bus| {
        let (since, reads) = bus.nets.reading_stretch_at(input, bus.time());
        if let Some(finding) = Finding::unclear_input(reads, net, since, "a UART's RXD") {
            bus.report(finding);
        }
        reads
    })
}

/// Receive frames until the receiver stops.
async fn line_listen(cx: &Uart, line: (NetId, InputId)) {
    let epoch = cx.regs(|block| block.model.rx.epoch);
    let listens = || cx.regs(|block| block.model.rx.epoch == epoch);
    let mut was_high = false;
    while listens() {
        match line_read(cx, line) {
            Level::High => was_high = true,
            Level::Low if was_high => {
                let start = cx.now();
                act(cx, |uarte, io| uarte.input_check(RX, io.bus));
                was_high = frame_receive(cx, line, start, listens).await;
                continue;
            }
            _ => {}
        }
        first([cx.changed(line.0), cx.written()]).await;
    }
}

/// Receive the frame whose start bit began at the cycle `start`. Returns
/// whether the line was high at its end.
async fn frame_receive(
    cx: &Uart,
    line: (NetId, InputId),
    start: u64,
    listens: impl Fn() -> bool,
) -> bool {
    let frame = cx.regs(|block| block.model.frame());
    let mut bits = 0;
    for bit in 0..=frame.stop_bit() {
        cx.until(start + bit * frame.bit + frame.bit / 2).await;
        if !listens() {
            return true;
        }
        let high = line_read(cx, line) != Level::Low;
        // No start bit, but a shorter pulse.
        if bit == 0 && high {
            return true;
        }
        bits |= u32::from(high) << bit;
    }
    let byte = (bits >> 1) as u8;
    if bits >> frame.stop_bit() & 1 == 0 {
        // "If there was a framing error (wrong stop bit), that specific byte
        // will NOT be stored into Data RAM".
        act(cx, |uarte, io| {
            uarte.error(FRAMING, io);
            Ok(())
        });
        if bits == 0 {
            break_detect(cx, line, start + (frame.stop_bit() + 1) * frame.bit, listens).await;
        }
        return false;
    }
    act(cx, |uarte, io| {
        // "If the error was a parity error, the received byte will still be
        // transferred into Data RAM".
        if frame.parity && (byte.count_ones() ^ bits >> 9) & 1 != 0 {
            uarte.error(PARITY_ERROR, io);
        }
        uarte.receive(byte, io);
        Ok(())
    });
    store(cx).await;
    true
}

/// Find a break in a frame without a high level, which has its first stop bit
/// up to the cycle `end`.
///
/// "The serial data input is '0' for longer than the length of a data frame.
/// (The data frame length is 10 bits without parity bit, and 11 bits with
/// parity bit)."
async fn break_detect(cx: &Uart, line: (NetId, InputId), end: u64, listens: impl Fn() -> bool) {
    while cx.now() <= end {
        first([cx.until(end + 1), cx.changed(line.0)]).await;
        if line_read(cx, line) != Level::Low {
            return;
        }
    }
    if listens() {
        act(cx, |uarte, io| {
            uarte.error(BREAK, io);
            Ok(())
        });
    }
}
