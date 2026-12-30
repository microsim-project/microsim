//! SPI, the SPI master without DMA, and what it shares with the SPIM: the pins
//! and the bytes on them.
//!
//! 4413_417 v1.11 sections 6.24 and 6.25.
//!
//! # Timing
//!
//! A byte starts 1 µs after it was written to TXD, or right after the last one
//! if that is later. A bit takes a period of the rate in FREQUENCY. MOSI
//! changes at its start, and MISO is read in its middle, where one of SCK's
//! edges is: the leading one if CPHA is 0. READY comes with the end of the last
//! bit. The document has it "after a short delay".
//!
//! # What is a fault
//!
//! What the document does not define: writing TXD while it and its buffer have
//! bytes to send, reading RXD without READY, a byte that comes while RXD and
//! its buffer are both unread, and a SCK without a pin whose input buffer is
//! connected. MISO may be without a pin, and then reads as zeros.
// TODO: check on hardware what RXD reads without a pin for MISO.

use std::collections::VecDeque;

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{InputId, Level, NetId};

use crate::interface::{Block, Io, Refused};
use crate::pads::{Use, input_read, pin_output};
use crate::serial::{Mode, Serial, act};

const READY: u32 = 0x108;

/// The signals, in the order of their PSEL registers.
pub(crate) const SCK: usize = 0;
pub(crate) const MOSI: usize = 1;
pub(crate) const MISO: usize = 2;

/// CONFIG.
pub(crate) const LSB_FIRST: u32 = 1;
pub(crate) const CPHA: u32 = 1 << 1;
pub(crate) const CPOL: u32 = 1 << 2;

/// FREQUENCY: its values, and the cycles of half a period. SPI and SPIM0 to
/// SPIM2 have the first seven.
const RATES: [(u32, u64); 9] = [
    (0x0200_0000, 256),
    (0x0400_0000, 128),
    (0x0800_0000, 64),
    (0x1000_0000, 32),
    (0x2000_0000, 16),
    (0x4000_0000, 8),
    (0x8000_0000, 4),
    (0x0A00_0000, 2),
    (0x1400_0000, 1),
];
const SLOW: usize = 7;

/// tSPI,START, "Time from writing TXD register to transmission started", 1 µs
/// (section 6.24.3.1), and tSPIM,START (section 6.25.7.1), in cycles.
pub(crate) const START: u64 = 64;

/// "The TXD and RXD registers are double-buffered".
const DOUBLE: usize = 2;

#[derive(Clone, Default)]
pub(crate) struct Spi {
    /// What was last written to TXD.
    pub txd: u8,
    /// The bytes in TXD and its buffer, and the cycles from which on they can
    /// be sent. The first may be being sent.
    tx: VecDeque<(u8, u64)>,
    /// The bytes in RXD and its buffer.
    rx: VecDeque<u8>,
}

impl Spi {
    pub fn is_busy(&self) -> bool {
        !self.tx.is_empty()
    }

    /// Read RXD. "The double buffered byte will be moved from RXD-1 to RXD as
    /// soon as the first byte is extracted from RXD", with a READY event.
    pub fn read(&mut self, io: &mut Io) -> Result<u32, Refused> {
        let byte = self.rx.pop_front();
        let byte = byte.ok_or(Refused::Undefined("a read of the SPI's RXD without READY"))?;
        if !self.rx.is_empty() {
            io.event(READY);
        }
        Ok(byte.into())
    }

    /// A byte has been sent, and `byte` has come.
    fn received(&mut self, byte: u8, io: &mut Io) -> Result<(), Refused> {
        self.tx.pop_front();
        if self.rx.len() == DOUBLE {
            return Err(Refused::Undefined("a byte that comes while the SPI's RXD is full"));
        }
        self.rx.push_back(byte);
        if self.rx.len() == 1 {
            io.event(READY);
        }
        Ok(())
    }
}

impl Serial {
    /// The pins of the SPI and the SPIM.
    pub fn spi_pins(&self) -> Vec<(usize, Use)> {
        // Table 44.
        let signals =
            [(SCK, Use::Output(self.sck_idle())), (MOSI, Use::Output(false)), (MISO, Use::Input)];
        let pins = signals.into_iter().filter_map(|(signal, uses)| Some((self.pin(signal)?, uses)));
        let more = (self.mode == Mode::Spim).then(|| self.spim_pins());
        pins.chain(more.into_iter().flatten()).collect()
    }

    fn sck_idle(&self) -> bool {
        self.config & CPOL != 0
    }

    /// Put SCK at its level between bytes, as CONFIG has changed.
    pub fn spi_idle(&self, bus: &mut BusCx) {
        if [Mode::Spi, Mode::Spim].contains(&self.mode)
            && let Some(pin) = self.pin(SCK)
        {
            pin_output(bus, pin, self.sck_idle());
        }
    }

    /// Write TXD.
    pub fn spi_write(&mut self, byte: u8, io: &mut Io) -> Result<(), Refused> {
        self.line(0, io.bus)?;
        // "The SCK must always be connected to a pin, and that pin's input
        // buffer must always be connected for the SPI to work."
        if !self.is_input_connected(SCK, io.bus) {
            return Err(Refused::Undefined("the SPI without the input buffer of its SCK"));
        }
        if self.spi.tx.len() == DOUBLE {
            return Err(Refused::Undefined("a write of the SPI's TXD while it is full"));
        }
        self.spi.txd = byte;
        self.spi.tx.push_back((byte, io.bus.cycle + START));
        Ok(())
    }

    /// The line as CONFIG and FREQUENCY have it, on which MISO is read `delay`
    /// cycles after SCK's edge.
    pub fn line(&self, delay: u64, bus: &BusCx) -> Result<Line, Refused> {
        let rates = if self.spim.is_full { &RATES[..] } else { &RATES[..SLOW] };
        let rate = rates.iter().find(|(value, _)| *value == self.frequency);
        let &(_, half) = rate.ok_or(Refused::Undefined(
            "a FREQUENCY that the document has no rate for of the interface",
        ))?;
        if self.config & !(LSB_FIRST | CPHA | CPOL) != 0 {
            return Err(Refused::Undefined("a reserved value of CONFIG"));
        }
        if self.pin(MISO).is_some() && !self.is_input_connected(MISO, bus) {
            return Err(Refused::Undefined("an SPI's MISO without its input buffer"));
        }
        Ok(Line {
            half,
            delay,
            lsb_first: self.config & LSB_FIRST != 0,
            phase: self.config & CPHA != 0,
            idle: self.sck_idle(),
            sck: self.pin(SCK),
            mosi: self.pin(MOSI),
            miso: self.input(MISO, bus),
            samples: VecDeque::new(),
            bits: 0,
            count: 0,
            received: VecDeque::new(),
        })
    }
}

type SerialCx = Cx<Block<Serial>>;

/// Send the next byte in TXD, if there is one, and those that follow.
pub(crate) async fn step(cx: &SerialCx) {
    let next = || cx.regs(|block| block.model.spi.tx.front().copied());
    let Some((_, start)) = next() else {
        cx.written().await;
        return;
    };
    cx.until(start).await;
    let mut line = None;
    act(cx, |serial, io| {
        line = Some(serial.line(0, io.bus)?);
        Ok(())
    });
    let Some(mut line) = line else { return };
    while let Some((byte, start)) = next()
        && start <= cx.now()
    {
        line.byte_send(cx, byte, true).await;
        line.rest(cx);
        let byte = line.received.pop_front().unwrap_or_default();
        act(cx, |serial, io| serial.spi.received(byte, io));
    }
}

/// An SPI bus with a master.
pub(crate) struct Line {
    /// The cycles of half a period of SCK.
    half: u64,
    /// The cycles from SCK's edge until MISO is read.
    delay: u64,
    lsb_first: bool,
    /// CPHA: MISO is read at the trailing edge.
    phase: bool,
    /// CPOL: SCK's level between bytes.
    idle: bool,
    sck: Option<usize>,
    mosi: Option<usize>,
    miso: Option<(NetId, InputId)>,
    /// The cycles at which MISO is still to be read, and whether anybody wants
    /// to know what it reads.
    samples: VecDeque<(u64, bool)>,
    /// The bits read of a byte, and how many.
    bits: u8,
    count: u8,
    /// The bytes that have come.
    pub received: VecDeque<u8>,
}

impl Line {
    fn drive(&self, cx: &SerialCx, pin: Option<usize>, high: bool) {
        if let Some(pin) = pin {
            cx.access(|_, bus| pin_output(bus, pin, high));
        }
    }

    /// Send `byte`, from the cycle being processed on, until the end of its
    /// last bit. What comes with it is only looked at if it is `wanted`.
    pub async fn byte_send(&mut self, cx: &SerialCx, byte: u8, wanted: bool) {
        let byte = if self.lsb_first { byte.reverse_bits() } else { byte };
        let start = cx.now();
        for bit in 0..8 {
            let middle = start + (2 * bit + 1) * self.half;
            self.samples.push_back((middle + self.delay, wanted));
            self.drive(cx, self.sck, self.idle != self.phase);
            self.drive(cx, self.mosi, byte << bit & 0x80 != 0);
            self.wait(cx, middle).await;
            self.drive(cx, self.sck, self.idle == self.phase);
            self.wait(cx, middle + self.half).await;
        }
    }

    /// Put SCK at its level between bytes.
    pub fn rest(&self, cx: &SerialCx) {
        self.drive(cx, self.sck, self.idle);
    }

    /// Read what is still to be read of the bytes that were sent.
    pub async fn finish(&mut self, cx: &SerialCx) {
        while let Some((last, _)) = self.samples.back() {
            self.wait(cx, *last).await;
        }
    }

    /// Wait until the cycle `end`, and read MISO when that is due.
    async fn wait(&mut self, cx: &SerialCx, end: u64) {
        while let Some((due, wanted)) = self.samples.front().copied()
            && due <= end
        {
            cx.until(due).await;
            self.samples.pop_front();
            self.sample(cx, wanted);
        }
        cx.until(end).await;
    }

    fn sample(&mut self, cx: &SerialCx, wanted: bool) {
        let level = self.miso.filter(|_| wanted);
        let level = level.map(|miso| cx.access(|_, bus| input_read(bus, miso, "an SPI's MISO")));
        let high = level.is_some_and(|level| level != Level::Low);
        self.bits = self.bits << 1 | u8::from(high);
        self.count += 1;
        if self.count == 8 {
            let byte = if self.lsb_first { self.bits.reverse_bits() } else { self.bits };
            self.received.push_back(byte);
            self.count = 0;
        }
    }
}
