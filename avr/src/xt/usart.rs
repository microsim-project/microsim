//! The USART, in asynchronous, synchronous and master SPI mode. DS40002204A
//! chapter 24.
//!
//! # Timing
//!
//! The baud rate generator runs while the receiver or the transmitter is on,
//! and starts as the first of them is enabled. Its tick `n` comes `n * BAUD /
//! 64` cycles after that, rounded down to a cycle, so that the fraction of BAUD
//! spreads over the ticks. A bit lasts 16 ticks, or 8 with CLK2X.
//!
//! A frame starts at the first tick from the second cycle after the write of
//! TXDATA. The transmitter holds two characters besides the one it sends:
//! TXDATA goes on to the transmit buffer once that is empty (DS80000886C
//! section 3.3.1). DREIF says that TXDATA is empty. TXCIF is set as the last
//! stop bit ends with nothing left to send.
//!
//! The receiver samples RXD at each tick, through a synchroniser of two cycles.
//! The first sample that is low after RXD fell is sample 1 of a start bit. Each
//! bit is what the majority of samples 8, 9 and 10 say, or of samples 4, 5 and
//! 6 with CLK2X. RXCIF is set at the last of these of the first stop bit. Two
//! frames wait in the buffer, and a third in the shift register, which the next
//! start bit loses with BUFOVF.
//!
//! The start of the generator, the second cycle after a write and the rounding
//! are those of Microchip's simulator. Its receiver samples up to three cycles
//! later than this one.
//!
//! # Synchronous and master SPI mode
//!
//! A bit lasts two ticks, `BAUD[15:6]` cycles each. The direction of the XCK
//! pin makes the USART a master or a slave. INVEN of the pin inverts XCK, so
//! that here TXD always changes at the rising edge and RXD is sampled at the
//! falling one. A synchronous master's clock runs while the USART is on. In
//! master SPI mode XCK rises and falls eight times for each byte, the first
//! time half a bit after TXD has the first data bit, or with UCPHA together
//! with it.
//!
//! # Auto-baud and infrared mode
//!
//! See [`auto_baud`] and [`infrared`].
//!
//! # Errata
//!
//! Those of every chip of the 0- and 1-series, by the sections of DS80000886C:
//!
//! - 2.11.1: a transmitter that is disabled with the receiver off keeps TXD
//!   until a register of the USART is written.
//! - 2.11.4: in open-drain mode TXD is driven high all the same if DIR has it
//!   as an output.
//!
//! Those of some:
//!
//! - [`Erratum::UsartFalseStart`]: a read of RXDATAL that takes a frame with
//!   FERR while RXD is still low starts a frame.
//! - [`Erratum::UsartStartOfFrame`]: a read that clears RXCIF while the next
//!   frame comes in, with SFDEN set, has that frame start again at the next
//!   falling edge. That faults.
//! - [`Erratum::UsartSyncField`]: in LINAUTO mode each bit of the sync field is
//!   measured.
//! - [`Erratum::UsartDeafAfterSync`]: nothing is received after an inconsistent
//!   sync field until the receiver is enabled anew.
//!
//! # The tinyAVR 2-series
//!
//! DS40002234B chapter 24. RS485 is a single bit, which has XDIR go with the
//! frames. XCK as a master's clock is an event. Some have the erratum of
//! open-drain mode, [`Erratum::UsartOpenDrain`], and none that of a disabled
//! transmitter.
//!
//! # Not modelled
//!
//! These fault: RS-485 mode in the modes other than asynchronous, a wait for a
//! break while the receiver is off or at work, the synchronous mode in standby
//! and power-down mode, and power-down mode during a frame.
//!
//! # Not settled
//!
//! What a write of TXDATA does with the transmitter off faults. In Microchip's
//! simulator the data stays unsent when it is then enabled, which the datasheet
//! does not say.
// TODO: measure on an ATtiny1614 when a frame starts after the write of TXDATA
// and the enabling of the transmitter, how the ticks of a fractional BAUD are
// spread, when the flags are set, how far apart the edges of a sync field may
// be, what ends the idle state after an inconsistent one, and where in a bit an
// infrared pulse may be.

mod auto_baud;
mod infrared;

use std::collections::VecDeque;
use std::ops::Bound;

use microsim_core::peripheral::task::{Async, Cx, Registers, Wait};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::net::{Level, NetId, Nets};
use microsim_core::sim::{Time, first, join};
use microsim_core::{Finding, PeripheralFault};

use super::description::{ModelledRegister, Series};
use super::errata::{Errata, Erratum};
use super::pins::{Drives, Input, Output, Pin, Shared};
use super::slpctrl::Mode;
use super::temp::Temp;
use crate::frame::{Format, Parity, Received};

const RXDATAL: u32 = 0x00;
const RXDATAH: u32 = 0x01;
const TXDATAL: u32 = 0x02;
const TXDATAH: u32 = 0x03;
const STATUS: u32 = 0x04;
const CTRLA: u32 = 0x05;
const CTRLB: u32 = 0x06;
const CTRLC: u32 = 0x07;
const BAUD: u32 = 0x08;
/// Only some chips have it.
const CTRLD: u32 = 0x0A;
const DBGCTRL: u32 = 0x0B;
const EVCTRL: u32 = 0x0C;
const TXPLCTRL: u32 = 0x0D;
const RXPLCTRL: u32 = 0x0E;

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RXDATAL", offset: RXDATAL, reset: Some(0) },
    ModelledRegister { name: "RXDATAH", offset: RXDATAH, reset: Some(0) },
    ModelledRegister { name: "TXDATAL", offset: TXDATAL, reset: Some(0) },
    ModelledRegister { name: "TXDATAH", offset: TXDATAH, reset: Some(0) },
    ModelledRegister { name: "STATUS", offset: STATUS, reset: Some(DREIF) },
    ModelledRegister { name: "CTRLA", offset: CTRLA, reset: Some(0) },
    ModelledRegister { name: "CTRLB", offset: CTRLB, reset: Some(0) },
    ModelledRegister { name: "CTRLC", offset: CTRLC, reset: Some(0x03) },
    ModelledRegister { name: "BAUD", offset: BAUD, reset: Some(0) },
    ModelledRegister { name: "CTRLD", offset: CTRLD, reset: Some(0) },
    ModelledRegister { name: "DBGCTRL", offset: DBGCTRL, reset: Some(0) },
    ModelledRegister { name: "EVCTRL", offset: EVCTRL, reset: Some(0) },
    ModelledRegister { name: "TXPLCTRL", offset: TXPLCTRL, reset: Some(0) },
    ModelledRegister { name: "RXPLCTRL", offset: RXPLCTRL, reset: Some(0) },
];

/// The bits of STATUS and RXDATAH. Sections 24.5.2 and 24.5.5.
const RXCIF: u8 = 1 << 7;
const TXCIF: u8 = 1 << 6;
const DREIF: u8 = 1 << 5;
const RXSIF: u8 = 1 << 4;
const ISFIF: u8 = 1 << 3;
const BDF: u8 = 1 << 1;
const WFB: u8 = 1 << 0;
const BUFOVF: u8 = 1 << 6;
const FERR: u8 = 1 << 2;
const PERR: u8 = 1 << 1;

/// The bits of CTRLA. Section 24.5.6.
const RXCIE: u8 = 1 << 7;
const TXCIE: u8 = 1 << 6;
const DREIE: u8 = 1 << 5;
const RXSIE: u8 = 1 << 4;
const LBME: u8 = 1 << 3;
const ABEIE: u8 = 1 << 2;
const RS485_DIRECTION: u8 = 1 << 1;
const RS485_XDIR: u8 = 1 << 0;

/// The bits of CTRLB. Section 24.5.7.
const RXEN: u8 = 1 << 7;
const TXEN: u8 = 1 << 6;
const SFDEN: u8 = 1 << 4;
const ODME: u8 = 1 << 3;
const RXMODE: u8 = 0b11 << 1;
const CLK2X: u8 = 1 << 1;
const GENAUTO: u8 = 2 << 1;
const LINAUTO: u8 = 3 << 1;
const MPCM: u8 = 1 << 0;

/// The bits of CTRLC. Sections 24.5.8 and 24.5.9.
const CMODE: u8 = 0b11 << 6;
const ASYNCHRONOUS: u8 = 0 << 6;
const IRCOM: u8 = 2 << 6;
const PMODE: u8 = 0b11 << 4;
const SBMODE: u8 = 1 << 3;
const CHSIZE: u8 = 0b111;
const LOW_BYTE_FIRST: u8 = 6;
const UDORD: u8 = 1 << 2;
const UCPHA: u8 = 1 << 1;

/// The bit of EVCTRL. Section 24.5.12.
const IREI: u8 = 1 << 0;

/// Where [`Regs::others`] has TXPLCTRL, RXPLCTRL and CTRLD.
const TXPL_COPY: usize = 1;
const RXPL_COPY: usize = 2;
const CTRLD_COPY: usize = 3;

/// The least BAUD, one cycle to a tick. Section 24.3.2.2.1.
const LEAST_BAUD: u16 = 64;

/// The cycles from the write that enables the USART to tick 0, and from a write
/// of TXDATA to the first in which its frame can start.
const START_CYCLES: u64 = 3;
const SEND_CYCLES: u64 = 2;

/// The cycles that an input takes through its synchroniser.
const SYNCHRONISER_CYCLES: u64 = 2;

/// What the USART names itself as in findings.
const RECEIVER: &str = "the USART's receiver";
const SLAVE: &str = "the USART as a synchronous slave";

/// The requests of the interrupts RXC, DRE and TXC.
#[derive(Clone, Copy, Debug)]
pub struct Interrupts {
    pub receive: u32,
    pub empty: u32,
    pub transmit: u32,
}

/// The USART's signals.
#[derive(Clone, Debug)]
pub struct Wires {
    pub txd: Output,
    /// TXD, which the receiver has in loop-back mode.
    pub txd_in: Input,
    pub rxd: Input,
    pub xck: Output,
    pub xck_in: Input,
    pub xdir: Output,
    /// The net of the event that the infrared mode can have in place of RXD.
    pub event: NetId,
}

/// What the receiver has as RXD.
#[derive(Clone, Copy, Debug)]
enum Line {
    Pin(Pin),
    Event(NetId),
}

impl Line {
    fn net(self) -> NetId {
        match self {
            Line::Pin(pin) => pin.net,
            Line::Event(net) => net,
        }
    }

    /// Whether it is high just before `time`, or the level if that is not a
    /// plain one.
    fn before(self, nets: &Nets, time: Time) -> Result<bool, Level> {
        match self {
            Line::Pin(pin) => pin.before(nets, time),
            Line::Event(net) => {
                let level = nets.level_before(net, time);
                level.bit().ok_or(level)
            }
        }
    }

    /// Whether it is high now, or the level.
    fn now(self, nets: &Nets) -> Result<bool, Level> {
        match self {
            Line::Pin(pin) => pin.now(nets),
            Line::Event(net) => nets.level(net).bit().ok_or(nets.level(net)),
        }
    }

    /// When the level that it has at `time` began.
    fn began(self, nets: &Nets, time: Time) -> Time {
        match self {
            Line::Pin(pin) => nets.reading_stretch_at(pin.input, time).0,
            Line::Event(net) => nets.stretch_at(net, time).0,
        }
    }

    /// The first change after `after`, or also at it if `too`, and up to now,
    /// to high or else to low.
    fn edge_found(self, after: Time, too: bool, high: bool, cx: &BusCx) -> Option<Time> {
        let start = if too { Bound::Included(after) } else { Bound::Excluded(after) };
        let range = (start, Bound::Included(cx.time()));
        let changes = match self {
            Line::Pin(pin) => cx.nets.reading_changes_in(pin.input, range),
            Line::Event(net) => cx.nets.changes_in(net, range),
        };
        let is_inverted = matches!(self, Line::Pin(Pin { is_inverted: true, .. }));
        let level = if high != is_inverted { Level::High } else { Level::Low };
        changes.into_iter().find(|change| change.to == level).map(|change| change.time)
    }

    /// The same. A line whose level is no plain one is a finding.
    fn edge_after(self, after: Time, too: bool, high: bool, cx: &mut BusCx) -> Option<Time> {
        if let Err(level) = self.now(cx.nets)
            && let Some(finding) = Finding::unclear_input(level, self.net(), cx.time(), RECEIVER)
        {
            cx.report(finding);
        }
        self.edge_found(after, too, high, cx)
    }
}

/// A frame that comes in, from its start bit on.
#[derive(Clone, Copy, Debug)]
struct Reception {
    format: Format,
    line: Line,
    /// When the line fell.
    fell: Time,
    /// The tick of sample 1 of the start bit.
    start: u64,
    /// The ticks of a bit.
    bit: u64,
}

impl Reception {
    /// The ticks of the samples that vote on the bit `number`.
    fn samples(&self, number: u64) -> [u64; 3] {
        let middle = self.start + number * self.bit + self.bit / 2;
        [middle - 1, middle, middle + 1]
    }

    /// What the bit `number` is, once its samples are over.
    fn vote(&self, cx: &Cx<Regs>, number: u64) -> bool {
        let highs = self.samples(number).into_iter().filter(|&tick| {
            let time = cx.regs(|regs| regs.cycle_of(tick)) - SYNCHRONISER_CYCLES;
            let read = cx.nets(|nets, clock| self.line.before(nets, clock.time_of_edge(time)));
            if let Err(level) = read {
                let time = cx.nets(|_, clock| clock.time_of_edge(time));
                cx.report(
                    Finding::unclear_input(level, self.line.net(), time, RECEIVER)
                        .expect("it is no plain level"),
                );
            }
            read == Ok(true)
        });
        highs.count() >= 2
    }
}

/// How the bits go.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Setup {
    Asynchronous(Format),
    Synchronous(Format),
    Infrared(Format),
    Spi {
        lsb_first: bool,
        /// The second edge of XCK samples, not the first.
        phase: bool,
    },
}

impl Setup {
    /// What CTRLC selects. Sections 24.5.8 and 24.5.9.
    fn of(ctrlc: u8) -> Result<Setup, PeripheralFault> {
        if ctrlc & CMODE == CMODE {
            let (lsb_first, phase) = (ctrlc & UDORD != 0, ctrlc & UCPHA != 0);
            return Ok(Setup::Spi { lsb_first, phase });
        }
        let reserved = |what| Err(PeripheralFault::Undefined { what });
        let data = match ctrlc & CHSIZE {
            size @ 0..=3 => 5 + size,
            6 | 7 => 9,
            _ => return reserved("a reserved character size (USART.CTRLC.CHSIZE)"),
        };
        let parity = match (ctrlc & PMODE) >> 4 {
            0 => None,
            2 => Some(Parity::Even),
            3 => Some(Parity::Odd),
            _ => return reserved("a reserved parity mode (USART.CTRLC.PMODE)"),
        };
        let format = Format { data, parity, stop: if ctrlc & SBMODE != 0 { 2 } else { 1 } };
        Ok(match ctrlc & CMODE {
            ASYNCHRONOUS => Setup::Asynchronous(format),
            IRCOM => Setup::Infrared(format),
            _ => Setup::Synchronous(format),
        })
    }
}

/// The shift registers in synchronous mode.
#[derive(Clone, Copy, Debug, Default)]
struct Shifters {
    /// The bits that are still to be sent, the next one lowest, and how many
    /// they are.
    tx: (u16, u8),
    /// The bits that have come in, the start bit lowest, and how many they are.
    rx: (u16, u8),
    /// RXD was high at the last sample.
    rx_high: bool,
    /// The time up to which a slave has taken XCK's edges, and that of the
    /// last.
    seen: Time,
    last: Option<Time>,
}

/// Which flag was set last in which cycle, by their index here.
const RECEIVED: usize = 0;
const STARTED: usize = 1;
const EMPTIED: usize = 2;
const SENT: usize = 3;
const INCONSISTENT: usize = 4;

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    errata: Errata,
    interrupts: Interrupts,
    wires: Wires,
    /// How long the main clock may take to start from standby mode.
    clock_start_up: Time,
    series: Series,
    ctrla: u8,
    ctrlb: u8,
    ctrlc: u8,
    setup: Setup,
    baud: u16,
    temp: Temp,
    /// DBGCTRL, TXPLCTRL, RXPLCTRL and CTRLD.
    others: [u8; 4],
    evctrl: u8,
    auto: auto_baud::State,
    transmitted: bool,
    started: bool,
    /// The bytes that TXDATAL and TXDATAH last had.
    txdata: [u8; 2],
    /// What waits to be sent: TXDATA, and the transmit buffer before it.
    queue: VecDeque<u16>,
    /// The cycle in which the transmitter last got something to send, or was
    /// enabled.
    sendable: u64,
    sending: bool,
    /// The transmitter has TXD.
    has_txd: bool,
    /// The transmitter was disabled with the receiver off, and no register has
    /// been written since: DS80000886C section 2.11.1.
    is_stuck: bool,
    received: VecDeque<Received>,
    /// The frame that waits in the shift register.
    shifted: Option<Received>,
    overflow: bool,
    receiving: bool,
    /// The time up to which the receiver has looked for a start bit, and
    /// whether the line was low then. It can fall later in that instant.
    looked: (Time, bool),
    /// The cycle in which a read took a frame with FERR while RXD was low.
    false_start: Option<u64>,
    shifters: Shifters,
    /// The cycle of tick 0.
    origin: u64,
    /// The sleep mode, if it stops the main clock.
    asleep: Option<u32>,
    /// The cycle in which each flag was last set.
    raised: [u64; 5],
}

pub type Usart = Async<Regs>;

/// The USART at `base`, on a chip whose main clock may take `clock_start_up` to
/// start from standby mode.
pub fn new(
    base: u16,
    interrupts: Interrupts,
    wires: Wires,
    clock_start_up: Time,
    series: Series,
    errata: Errata,
) -> Usart {
    let regs = Regs {
        base: base.into(),
        errata,
        interrupts,
        wires,
        clock_start_up,
        series,
        ctrla: 0,
        ctrlb: 0,
        ctrlc: 0x03,
        setup: Setup::Asynchronous(Format { data: 8, parity: None, stop: 1 }),
        baud: 0,
        temp: Temp::default(),
        others: [0; 4],
        evctrl: 0,
        auto: auto_baud::State::default(),
        transmitted: false,
        started: false,
        txdata: [0; 2],
        queue: VecDeque::new(),
        sendable: 0,
        sending: false,
        has_txd: false,
        is_stuck: false,
        received: VecDeque::new(),
        shifted: None,
        overflow: false,
        receiving: false,
        looked: (Time::ZERO, false),
        false_start: None,
        shifters: Shifters::default(),
        origin: 0,
        asleep: None,
        raised: [0; 5],
    };
    Async::new(regs, |cx| async move {
        join(join(transmit(&cx), receive(&cx)), synchronous(&cx)).await;
    })
}

/// Send what is written to TXDATA, but in synchronous mode.
async fn transmit(cx: &Cx<Regs>) {
    loop {
        while cx.regs(|regs| regs.queue.is_empty() || matches!(regs.setup, Setup::Synchronous(_))) {
            cx.written().await;
        }
        cx.access(Regs::baud_check);
        let mut tick = cx.regs(|regs| {
            let align = if matches!(regs.setup, Setup::Spi { .. }) { 2 } else { 1 };
            regs.tick_from(regs.sendable + SEND_CYCLES).next_multiple_of(align)
        });
        cx.until(cx.regs(|regs| regs.cycle_of(tick))).await;
        cx.regs(|regs| regs.sending = true);
        let bit = cx.regs(|regs| regs.ticks_per_bit());
        let rs485 = cx.regs(|regs| regs.ctrla & (RS485_XDIR | RS485_DIRECTION));
        if rs485 != 0 {
            // "The XDIR pin goes high one baud clock cycle in advance of data
            // being shifted out": section 24.3.3.2.6.
            cx.access(|regs, bus| regs.line_direct(true, bus));
            tick += bit;
            cx.until(cx.regs(|regs| regs.cycle_of(tick))).await;
        }
        while let Some((data, setup)) = cx.access(Regs::take) {
            tick = match setup {
                Setup::Asynchronous(format) | Setup::Infrared(format) => {
                    frame_send(cx, format, data, tick, bit).await
                }
                Setup::Spi { lsb_first, phase } => {
                    byte_transfer(cx, lsb_first, phase, data as u8, tick).await
                }
                Setup::Synchronous(_) => unreachable!("`synchronous` sends these"),
            };
        }
        cx.access(|regs, bus| {
            if rs485 != 0 {
                regs.line_direct(false, bus);
            }
            regs.sent(bus);
        });
    }
}

/// Send a frame from `tick` on. The tick at its end.
async fn frame_send(cx: &Cx<Regs>, format: Format, data: u16, mut tick: u64, bit: u64) -> u64 {
    for high in format.frame(data) {
        cx.access(|regs, bus| regs.txd_put(high, bus));
        let next = cx.regs(|regs| regs.cycle_of(tick + bit));
        if !high && let Some(pulse) = cx.regs(|regs| regs.pulse()) {
            let end = cx.regs(|regs| regs.pulse_end(pulse, tick));
            if end < next {
                cx.until(end).await;
                cx.access(|regs, bus| regs.txd_put(true, bus));
            }
        }
        tick += bit;
        cx.until(next).await;
    }
    tick
}

/// Send and receive a byte in master SPI mode from `tick` on. The tick at its
/// end.
async fn byte_transfer(
    cx: &Cx<Regs>,
    lsb_first: bool,
    phase: bool,
    data: u8,
    mut tick: u64,
) -> u64 {
    cx.access(Regs::transfer_start);
    let mut received = 0;
    for index in 0..8u8 {
        let bit = if lsb_first { index } else { 7 - index };
        cx.access(|regs, bus| {
            regs.txd_put(data >> bit & 1 != 0, bus);
            regs.wires.xck.drive(Drives::value(phase), bus);
        });
        tick += 1;
        cx.until(cx.regs(|regs| regs.cycle_of(tick))).await;
        received |= u8::from(cx.access(Regs::miso_sample)) << bit;
        cx.access(|regs, bus| {
            regs.wires.xck.drive(Drives::value(!phase), bus);
            if index == 7 {
                regs.transfer_received(received, bus);
            }
        });
        tick += 1;
        cx.until(cx.regs(|regs| regs.cycle_of(tick))).await;
    }
    cx.access(|regs, bus| regs.wires.xck.drive(Drives::value(false), bus));
    tick
}

/// Receive frames in asynchronous and infrared mode.
async fn receive(cx: &Cx<Regs>) {
    let nets: Vec<NetId> = cx.regs(|regs| {
        let wires = &regs.wires;
        wires.rxd.nets().chain(wires.txd_in.nets()).chain([wires.event]).collect()
    });
    let mut is_due = false;
    loop {
        if !std::mem::take(&mut is_due) {
            let mut waits: Vec<Wait<_>> = nets.iter().map(|&net| cx.changed(net)).collect();
            waits.push(cx.written());
            first(waits).await;
        }
        let Some(reception) = cx.access(Regs::start_look) else { continue };
        if cx.regs(|regs| regs.pulse().is_some()) {
            infrared::frame_take(cx, &reception).await;
            // The next pulse can have come by now.
            is_due = true;
            continue;
        }
        if cx.regs(|regs| std::mem::take(&mut regs.auto.takes_any_break)) {
            auto_baud::synchronise(cx, reception.line, reception.fell).await;
            continue;
        }
        if !is_received(cx, reception.samples(0)[2]).await {
            continue;
        }
        if reception.vote(cx, 0) {
            // A false start bit.
            cx.access(Regs::reception_end);
            continue;
        }
        cx.regs(Regs::start_bit);
        if cx.regs(|regs| regs.is_auto_baud()) && !auto_baud::is_frame(cx, &reception).await {
            continue;
        }
        let stop = reception.format.stop_bit();
        if !is_received(cx, reception.samples(stop)[2]).await {
            continue;
        }
        let frame = reception.format.received(|number| reception.vote(cx, number));
        cx.access(|regs, bus| {
            regs.reception_end(bus);
            regs.frame_received(reception.format, frame, bus);
        });
        auto_baud::rest_take(cx, &reception).await;
    }
}

/// Wait until `tick`. Whether the receiver has stayed on.
async fn is_received(cx: &Cx<Regs>, tick: u64) -> bool {
    let cycle = cx.regs(|regs| regs.cycle_of(tick));
    while cx.regs(|regs| regs.receiving) && cx.now() < cycle {
        first([cx.until(cycle), cx.written()]).await;
    }
    cx.regs(|regs| regs.receiving)
}

/// Run the synchronous mode, edge by edge of XCK.
async fn synchronous(cx: &Cx<Regs>) {
    let nets: Vec<NetId> = cx.regs(|regs| regs.wires.xck_in.nets().collect());
    let mut was_master = None;
    loop {
        let Some(xck) = cx.access(Regs::synchronous_pin) else {
            if was_master.take() == Some(true) {
                cx.access(|regs, bus| regs.wires.xck.drive(Drives::default(), bus));
            }
            cx.written().await;
            continue;
        };
        if was_master != Some(xck.is_output) {
            let is_first = was_master.replace(xck.is_output).is_none();
            cx.access(|regs, bus| regs.role_take(is_first, xck, bus));
        }
        let waits = || {
            let changes = nets.iter().map(|&net| cx.changed(net));
            changes.chain([cx.written()]).collect::<Vec<_>>()
        };
        let now = cx.now();
        if xck.is_output {
            let tick = cx.regs(|regs| regs.tick_from(now + 1));
            let mut waits = waits();
            waits.push(cx.until(cx.regs(|regs| regs.cycle_of(tick))));
            let due = waits.len() - 1;
            if first(waits).await.0 != due {
                continue;
            }
            let high = tick.is_multiple_of(2);
            cx.access(|regs, bus| {
                regs.wires.xck.drive(Drives::value(high), bus);
                let time = bus.time();
                regs.xck_edge(high, time, bus);
            });
        } else {
            let Some((time, level)) = cx.access(|regs, bus| regs.xck_next(xck, bus)) else {
                first(waits()).await;
                continue;
            };
            let edge = cx.nets(|_, clock| clock.edge_at_or_after(time));
            let cycle = edge + SYNCHRONISER_CYCLES;
            if now < cycle {
                first([cx.until(cycle), cx.written()]).await;
                continue;
            }
            cx.access(|regs, bus| {
                regs.xck_check(xck, time, level, bus);
                regs.xck_edge((level == Level::High) != xck.is_inverted, time, bus);
            });
        }
    }
}

impl Regs {
    fn is_on(&self, bit: u8) -> bool {
        self.ctrlb & bit != 0
    }

    /// Whether the baud rate generator runs.
    fn runs(&self) -> bool {
        self.is_on(RXEN) || self.is_on(TXEN) || self.is_sending()
    }

    fn is_sending(&self) -> bool {
        self.sending || !self.queue.is_empty()
    }

    // The baud rate generator.

    fn ticks_per_bit(&self) -> u64 {
        match self.setup {
            Setup::Asynchronous(_) if self.ctrlb & RXMODE == CLK2X => 8,
            Setup::Asynchronous(_) | Setup::Infrared(_) => 16,
            Setup::Synchronous(_) | Setup::Spi { .. } => 2,
        }
    }

    /// The cycles of 64 ticks. The fraction of BAUD has no effect in the
    /// synchronous modes: section 24.3.2.2.1.
    fn period(&self) -> u64 {
        let is_asynchronous = matches!(self.setup, Setup::Asynchronous(_) | Setup::Infrared(_));
        u64::from(if is_asynchronous { self.baud } else { self.baud & !0x3F })
    }

    /// The cycle of tick `tick`.
    fn cycle_of(&self, tick: u64) -> u64 {
        self.origin + tick * self.period() / 64
    }

    /// The first tick from `cycle` on.
    fn tick_from(&self, cycle: u64) -> u64 {
        // The first tick whose time, rounded down, is not less.
        (cycle.saturating_sub(self.origin) * 64).div_ceil(self.period())
    }

    /// Whether BAUD is one that there is.
    fn baud_check(&mut self, cx: &mut BusCx) {
        if self.baud < LEAST_BAUD {
            cx.fault(PeripheralFault::Undefined {
                what: "a frame with a baud rate setting below 64 (USART.BAUD)",
            });
            // The machine stops, and a tick has to come some time.
            self.baud = LEAST_BAUD;
        }
    }

    // The transmitter.

    /// The next character to send, if there is one.
    fn take(&mut self, cx: &mut BusCx) -> Option<(u16, Setup)> {
        if self.queue.len() == 2 {
            self.raised[EMPTIED] = cx.cycle;
        }
        Some((self.queue.pop_front()?, self.setup))
    }

    /// Everything is sent.
    fn sent(&mut self, cx: &mut BusCx) {
        self.sending = false;
        self.transmitted = true;
        self.raised[SENT] = cx.cycle;
        if self.has_txd {
            self.txd_put(true, cx);
        }
        self.txd_release(cx);
    }

    /// Have TXD high or low. In open-drain mode it is only pulled low, unless
    /// DIR has it as an output: DS80000886C section 2.11.4, and
    /// [`Erratum::UsartOpenDrain`].
    fn txd_put(&mut self, high: bool, cx: &mut BusCx) {
        let has_erratum =
            self.series == Series::ZeroAndOne || self.errata.has(Erratum::UsartOpenDrain);
        self.wires.txd.drive(
            match self.is_on(ODME) {
                true if !has_erratum => Drives { sinks: !high, ..Drives::INPUT },
                is_open => Drives { sinks: is_open && !high, ..Drives::value(high) },
            },
            cx,
        );
    }

    /// Let go of TXD if the transmitter is off and has nothing more to send.
    /// "The pin is automatically configured as an input by hardware": section
    /// 24.3.2.3.1.
    fn txd_release(&mut self, cx: &mut BusCx) {
        if self.has_txd && !self.is_on(TXEN) && !self.is_sending() && !self.is_stuck {
            self.has_txd = false;
            self.wires.txd.drive(Drives::default(), cx);
            self.wires.txd.direct(false, cx);
        }
    }

    /// Turn the RS-485 line around. Section 24.3.3.2.6.
    fn line_direct(&mut self, sends: bool, cx: &mut BusCx) {
        if self.ctrla & RS485_XDIR != 0 {
            self.wires.xdir.drive(Drives::value(sends), cx);
        }
        if self.ctrla & RS485_DIRECTION != 0 {
            self.wires.txd.direct(sends, cx);
        }
    }

    /// Take a character from TXDATA.
    fn send(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.is_on(TXEN) {
            return Err(PeripheralFault::Unmodelled {
                what: "a write of USART.TXDATA with the transmitter off",
            });
        }
        // "Data written to the DATA bits when the DREIF flag is not set will be
        // ignored": section 24.5.3.
        if self.queue.len() < 2 {
            if !self.is_sending() {
                self.sendable = cx.cycle;
            }
            let [low, high] = self.txdata;
            self.queue.push_back(u16::from_le_bytes([low, high & 1]));
        }
        Ok(())
    }

    // The receiver.

    /// What the receiver has as RXD. In infrared mode it can be an event, and
    /// "the input from the USART's RXD pin is automatically disabled": section
    /// 24.5.12.
    fn rxd(&self, cx: &BusCx) -> Result<Line, PeripheralFault> {
        let is_event = matches!(self.setup, Setup::Infrared(_)) && self.evctrl & IREI != 0;
        let is_loop = self.ctrla & LBME != 0;
        if is_event && is_loop {
            return Err(PeripheralFault::Undefined {
                what: "the loop-back mode together with the event input of the infrared mode \
                       (USART.EVCTRL.IREI)",
            });
        }
        if is_event {
            return Ok(Line::Event(self.wires.event));
        }
        let input = if is_loop { &self.wires.txd_in } else { &self.wires.rxd };
        input.pin(cx.shared::<Shared>()).map(Line::Pin)
    }

    /// Have the receiver look for a start bit from now on.
    fn look_from_now(&mut self, cx: &BusCx) {
        let is_low = self.rxd(cx).is_ok_and(|line| line.now(cx.nets) != Ok(true));
        self.looked = (cx.time(), is_low);
    }

    /// Look for the start of a frame.
    fn start_look(&mut self, cx: &mut BusCx) -> Option<Reception> {
        let (looked, was_low) = self.looked;
        self.look_from_now(cx);
        let false_start = self.false_start.take();
        let (Setup::Asynchronous(format) | Setup::Infrared(format)) = self.setup else {
            return None;
        };
        let is_deaf = self.auto.is_deaf || self.asleep.is_some() && !self.is_on(SFDEN);
        if !self.is_on(RXEN) || self.receiving || is_deaf {
            return None;
        }
        let line = match self.rxd(cx) {
            Ok(line) => line,
            Err(fault) => {
                cx.fault(fault);
                return None;
            }
        };
        let fell = if self.pulse().is_some() {
            // A pulse can be over.
            line.edge_after(looked, !was_low, false, cx)
        } else {
            let is_low = line.now(cx.nets) != Ok(true);
            let is_new = |fell| fell > looked || fell == looked && !was_low;
            Some(line.began(cx.nets, cx.time())).filter(|&fell| is_low && is_new(fell))
        };
        let edge = false_start.or(fell.map(|fell| cx.clock.edge_at_or_after(fell)))?;
        self.baud_check(cx);
        if self.asleep.is_some() {
            self.wake(cx);
        }
        self.receiving = true;
        Some(Reception {
            format,
            line,
            fell: fell.unwrap_or(cx.time()),
            start: self.tick_from(edge + SYNCHRONISER_CYCLES + 1),
            bit: self.ticks_per_bit(),
        })
    }

    /// A start bit has begun in standby mode, with the start-of-frame detection
    /// on. Section 24.3.4.2.
    fn wake(&mut self, cx: &mut BusCx) {
        // "The rest of the data frame can be received, provided that the baud
        // rate is slow enough in relation to the oscillator start-up time": it
        // has to run before the samples of the start bit.
        let half = self.cycle_of(self.ticks_per_bit() / 2 - 1) - self.origin;
        let half = cx.clock.time_of_edge(cx.cycle + half) - cx.time();
        if half < self.clock_start_up {
            cx.fault(PeripheralFault::Unmodelled {
                what: "a frame that wakes the chip and is too fast for the start-up of its clock",
            });
        }
        if !self.started {
            self.raised[STARTED] = cx.cycle;
        }
        self.started = true;
    }

    /// A start bit has come in, which a frame that waits in the shift register
    /// is lost to.
    fn start_bit(&mut self) {
        self.overflow |= self.shifted.take().is_some();
    }

    /// The receiver goes back to looking for a start bit.
    fn reception_end(&mut self, cx: &mut BusCx) {
        self.receiving = false;
        self.look_from_now(cx);
    }

    /// A frame has come in. Section 24.3.4.3: with MPCM set, only one with an
    /// address gets into the buffer, whose ninth data bit is high, or whose
    /// first stop bit if there are fewer.
    fn frame_received(&mut self, format: Format, mut frame: Received, cx: &mut BusCx) {
        if self.is_auto_baud() {
            // "The bit is automatically cleared when the next data are
            // received": section 24.5.5.
            self.auto.is_detected = false;
            if self.auto.needs_break {
                return;
            }
            self.lin_frame(&mut frame, format.parity.is_some());
        }
        let is_address = if format.data == 9 { frame.data >> 8 != 0 } else { !frame.frame_error };
        if is_address || !self.is_on(MPCM) {
            self.keep(frame, cx.cycle);
        }
    }

    fn keep(&mut self, frame: Received, cycle: u64) {
        if self.received.len() == 2 {
            self.shifted = Some(frame);
            return;
        }
        if self.received.is_empty() {
            self.raised[RECEIVED] = cycle;
        }
        self.received.push_back(frame);
    }

    /// Take the frame that was read out of the buffer.
    fn take_received(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.overflow = false;
        let taken = self.received.pop_front();
        self.received.extend(self.shifted.take());
        let is_asynchronous = matches!(self.setup, Setup::Asynchronous(_));
        let has = |erratum| self.errata.has(erratum);
        if has(Erratum::UsartStartOfFrame)
            && self.is_on(SFDEN)
            && self.receiving
            && taken.is_some()
            && self.received.is_empty()
        {
            return Err(PeripheralFault::Undefined {
                what: "a read of USART.RXDATA with SFDEN set while a frame comes in, which an \
                       erratum has start again",
            });
        }
        if taken.is_some_and(|frame| frame.frame_error)
            && has(Erratum::UsartFalseStart)
            && is_asynchronous
            && !self.receiving
            && self.rxd(cx)?.now(cx.nets) == Ok(false)
        {
            self.false_start = Some(cx.cycle);
        }
        Ok(())
    }

    // Master SPI mode.

    fn transfer_start(&mut self, cx: &mut BusCx) {
        match self.wires.xck_in.pin(cx.shared::<Shared>()) {
            Ok(pin) if pin.is_output => {}
            Ok(_) => cx.fault(PeripheralFault::Undefined {
                what: "a byte in master SPI mode with the XCK pin as an input",
            }),
            Err(fault) => cx.fault(fault),
        }
        self.receiving = self.is_on(RXEN);
        // Without BUFOVF, which "is not used in Master SPI mode".
        self.shifted = self.shifted.take().filter(|_| !self.receiving);
    }

    /// Whether RXD is high, as XCK samples it.
    fn miso_sample(&mut self, cx: &mut BusCx) -> bool {
        self.receiving && self.sample(cx.time(), cx)
    }

    /// Whether RXD is high at `time`.
    fn sample(&mut self, time: Time, cx: &mut BusCx) -> bool {
        let line = match self.rxd(cx) {
            Ok(line) => line,
            Err(fault) => {
                cx.fault(fault);
                return false;
            }
        };
        let read = line.before(cx.nets, time);
        if let Some(finding) =
            read.err().and_then(|level| Finding::unclear_input(level, line.net(), time, RECEIVER))
        {
            cx.report(finding);
        }
        read == Ok(true)
    }

    fn transfer_received(&mut self, data: u8, cx: &mut BusCx) {
        if std::mem::take(&mut self.receiving) {
            let data = data.into();
            self.keep(Received { data, frame_error: false, parity_error: false }, cx.cycle);
        }
    }

    // Synchronous mode.

    /// The XCK pin, while the USART is on in synchronous mode.
    fn synchronous_pin(&mut self, cx: &mut BusCx) -> Option<Pin> {
        if !matches!(self.setup, Setup::Synchronous(_)) || !self.runs() {
            return None;
        }
        self.baud_check(cx);
        match self.wires.xck_in.pin(cx.shared::<Shared>()) {
            Ok(pin) => Some(pin),
            Err(fault) => {
                cx.fault(fault);
                None
            }
        }
    }

    /// Become a master or a slave on `xck`. `is_first` as the mode starts.
    fn role_take(&mut self, is_first: bool, xck: Pin, cx: &mut BusCx) {
        if !is_first && (self.is_sending() || self.receiving) {
            cx.fault(PeripheralFault::Undefined {
                what: "a change of the direction of the XCK pin during a frame",
            });
        }
        let rx_high = self.rxd(cx).is_ok_and(|line| line.now(cx.nets) == Ok(true));
        self.shifters = Shifters { rx_high, seen: cx.time(), ..Shifters::default() };
        if !xck.is_output
            && let Some(finding) =
                Finding::unclear_input(cx.nets.reading(xck.input), xck.net, cx.time(), SLAVE)
        {
            cx.report(finding);
        }
    }

    /// The first edge of XCK that a slave has not taken.
    fn xck_next(&mut self, xck: Pin, cx: &mut BusCx) -> Option<(Time, Level)> {
        let unseen = (Bound::Excluded(self.shifters.seen), Bound::Included(cx.time()));
        let change = cx.nets.reading_changes_in(xck.input, unseen).next()?;
        Some((change.time, change.to))
    }

    /// A slave takes the edge of XCK at `time` to `level`. "The clock signal
    /// has to be sampled at least twice for each rising and falling edge":
    /// section 24.3.3.1.2.
    fn xck_check(&mut self, xck: Pin, time: Time, level: Level, cx: &mut BusCx) {
        self.shifters.seen = time;
        if let Some(finding) = Finding::unclear_input(level, xck.net, time, SLAVE) {
            cx.report(finding);
        }
        let cycle = cx.clock.time_of_edge(cx.cycle + 1) - cx.time();
        if self.shifters.last.replace(time).is_some_and(|last| time - last < cycle * 2) {
            cx.report(Finding::clock_frequency(xck.net, time, SLAVE));
        }
    }

    /// An edge of XCK at `time`: a rising one changes TXD, and at a falling one
    /// RXD is sampled. Section 24.3.3.1.1.
    fn xck_edge(&mut self, rises: bool, time: Time, cx: &mut BusCx) {
        let Setup::Synchronous(format) = self.setup else { return };
        if rises {
            self.txd_change(format, cx);
        } else if self.is_on(RXEN) {
            self.rxd_take(format, time, cx);
        }
    }

    fn txd_change(&mut self, format: Format, cx: &mut BusCx) {
        if self.shifters.tx.1 == 0 {
            let is_due = self.sending || self.sendable + SEND_CYCLES <= cx.cycle;
            let next = if is_due { self.take(cx) } else { None };
            let Some((data, _)) = next else {
                if self.sending {
                    self.sent(cx);
                }
                return;
            };
            self.sending = true;
            self.shifters.tx = format
                .frame(data)
                .fold((0, 0), |(bits, n), bit| (bits | u16::from(bit) << n, n + 1));
        }
        let (bits, n) = self.shifters.tx;
        self.txd_put(bits & 1 != 0, cx);
        self.shifters.tx = (bits >> 1, n - 1);
    }

    fn rxd_take(&mut self, format: Format, time: Time, cx: &mut BusCx) {
        let high = self.sample(time, cx);
        let was_high = std::mem::replace(&mut self.shifters.rx_high, high);
        if self.shifters.rx.1 == 0 {
            if high || !was_high {
                return;
            }
            self.receiving = true;
            self.start_bit();
        }
        let (bits, n) = &mut self.shifters.rx;
        *bits |= u16::from(high) << *n;
        *n += 1;
        if u64::from(*n) > format.stop_bit() {
            let bits = std::mem::take(&mut self.shifters.rx).0;
            self.receiving = false;
            self.frame_received(format, format.received(|n| bits >> n & 1 != 0), cx);
        }
    }

    // The registers.

    /// Whether the high byte of the data is accessed last, not the low one.
    fn is_low_first(&self) -> bool {
        !matches!(self.setup, Setup::Spi { .. }) && self.ctrlc & CHSIZE == LOW_BYTE_FIRST
    }

    fn status(&self) -> u8 {
        (if self.received.is_empty() { 0 } else { RXCIF })
            | (if self.transmitted { TXCIF } else { 0 })
            | (if self.queue.len() < 2 { DREIF } else { 0 })
            | (if self.started { RXSIF } else { 0 })
            | (if self.auto.is_inconsistent { ISFIF } else { 0 })
            | (if self.auto.is_detected { BDF } else { 0 })
    }

    /// Set the mode and the format, or fault if the USART is at work.
    fn ctrlc_write(&mut self, value: u8) -> Result<(), PeripheralFault> {
        let setup = Setup::of(value)?;
        if setup != self.setup && (self.is_sending() || self.receiving) {
            return Err(PeripheralFault::Undefined {
                what: "a change of the mode or the frame format during a frame (USART.CTRLC)",
            });
        }
        self.check(setup, self.ctrla, self.ctrlb)?;
        let is_spi = matches!(setup, Setup::Spi { .. });
        self.ctrlc = if is_spi { value & (CMODE | UDORD | UCPHA) } else { value };
        self.setup = setup;
        Ok(())
    }

    /// Whether the settings go together.
    fn check(&self, setup: Setup, ctrla: u8, ctrlb: u8) -> Result<(), PeripheralFault> {
        let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
        if matches!(setup, Setup::Asynchronous(_)) {
            return Ok(());
        }
        if ctrla & (RS485_XDIR | RS485_DIRECTION) != 0 {
            return unmodelled("RS-485 mode other than in asynchronous mode (USART.CTRLA.RS485)");
        }
        if ctrlb & SFDEN != 0 {
            // "The Start-of-Frame detection works in Asynchronous mode only":
            // section 24.3.4.2.
            return Err(PeripheralFault::Undefined {
                what: "start-of-frame detection other than in asynchronous mode \
                       (USART.CTRLB.SFDEN)",
            });
        }
        if ctrlb & RXMODE != 0 {
            // "For synchronous operation, the RXMODE bits should always be
            // written to 0x00. RXMODE must be 0x00 when the USART Communication
            // mode is configured to IRCOM": section 24.5.7.
            return Err(PeripheralFault::Undefined {
                what: "double speed or an auto-baud mode other than in asynchronous mode \
                       (USART.CTRLB.RXMODE)",
            });
        }
        if ctrlb & MPCM != 0 && matches!(setup, Setup::Spi { .. }) {
            return unmodelled("multi-processor mode in master SPI mode (USART.CTRLB.MPCM)");
        }
        Ok(())
    }

    fn ctrlb_write(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.check(self.setup, self.ctrla, value)?;
        let was = std::mem::replace(&mut self.ctrlb, value & !(1 << 5));
        if (was ^ self.ctrlb) & RXMODE != 0 && (self.is_sending() || self.receiving) {
            return Err(PeripheralFault::Undefined {
                what: "a change of the receiver mode during a frame (USART.CTRLB.RXMODE)",
            });
        }
        if was & (RXEN | TXEN) == 0 && !self.is_sending() && self.runs() {
            self.origin = cx.cycle + START_CYCLES;
        }
        if was & !self.ctrlb & RXEN != 0 {
            // "The operation is immediate": section 24.3.2.4.2.
            self.received.clear();
            (self.shifted, self.overflow, self.false_start) = (None, false, None);
            self.receiving = false;
            self.shifters.rx = (0, 0);
            // "Disabling the receiver will reset the auto-baud detection
            // logic": section 24.5.7. The flags stay.
            let auto_baud::State { is_inconsistent, is_detected, .. } = self.auto;
            self.auto =
                auto_baud::State { is_inconsistent, is_detected, ..auto_baud::State::default() };
        }
        if !was & self.ctrlb & RXEN != 0 {
            self.look_from_now(cx);
        }
        if self.is_on(TXEN) {
            self.is_stuck = false;
            if !self.has_txd || (was ^ self.ctrlb) & ODME != 0 && !self.sending {
                self.has_txd = true;
                self.txd_put(true, cx);
            }
        } else if was & TXEN != 0 {
            self.is_stuck = self.series == Series::ZeroAndOne && !self.is_on(RXEN);
        }
        if self.is_on(TXEN) || self.is_on(RXEN) {
            if matches!(self.setup, Setup::Spi { .. }) && !self.sending {
                self.wires.xck.drive(Drives::value(false), cx);
            }
        } else if matches!(self.setup, Setup::Spi { .. }) && !self.is_sending() {
            self.wires.xck.drive(Drives::default(), cx);
        }
        self.txd_release(cx);
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let front = self.received.front().copied();
        let value = match addr - self.base {
            RXDATAL => {
                if !self.is_low_first() {
                    self.take_received(cx)?;
                }
                front.map_or(0, |frame| frame.data as u8)
            }
            RXDATAH => {
                let overflow = if self.overflow { BUFOVF } else { 0 };
                if self.is_low_first() {
                    self.take_received(cx)?;
                }
                overflow
                    | front.map_or(0, |frame| {
                        RXCIF
                            | (if frame.frame_error { FERR } else { 0 })
                            | (if frame.parity_error { PERR } else { 0 })
                            | (frame.data >> 8) as u8
                    })
            }
            TXDATAL => self.txdata[0],
            TXDATAH => self.txdata[1],
            STATUS => self.status(),
            CTRLA => self.ctrla,
            CTRLB => self.ctrlb,
            CTRLC => self.ctrlc,
            BAUD => self.temp.read(self.baud, false),
            offset if offset == BAUD + 1 => self.temp.read(self.baud, true),
            DBGCTRL => self.others[0],
            EVCTRL => self.evctrl,
            TXPLCTRL => self.others[TXPL_COPY],
            RXPLCTRL => self.others[RXPL_COPY],
            CTRLD => self.others[CTRLD_COPY],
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
        let offset = addr - self.base;
        if offset != CTRLB && std::mem::take(&mut self.is_stuck) {
            self.txd_release(cx);
        }
        match offset {
            RXDATAL | RXDATAH => {}
            TXDATAL => {
                self.txdata[0] = value;
                if !self.is_low_first() {
                    self.send(cx)?;
                }
            }
            TXDATAH => {
                self.txdata[1] = value & 1;
                if self.is_low_first() {
                    self.send(cx)?;
                }
            }
            STATUS => {
                self.transmitted &= value & TXCIF == 0;
                self.started &= value & RXSIF == 0;
                self.auto_clear(value, cx);
                if value & WFB != 0 {
                    self.any_break_take()?;
                }
            }
            CTRLA => {
                let value = match self.series {
                    Series::ZeroAndOne => value,
                    Series::Two => value & !RS485_DIRECTION,
                };
                self.check(self.setup, value, self.ctrlb)?;
                let changed = self.ctrla ^ value;
                if changed & (LBME | RS485_XDIR | RS485_DIRECTION) != 0
                    && (self.is_sending() || self.receiving)
                {
                    return Err(PeripheralFault::Undefined {
                        what: "a change of the loop-back or the RS-485 mode during a frame \
                               (USART.CTRLA)",
                    });
                }
                self.ctrla = value;
                if changed & RS485_XDIR != 0 {
                    let is_on = value & RS485_XDIR != 0;
                    self.wires.xdir.drive(Drives::of(is_on.then_some(false)), cx);
                }
            }
            CTRLB => self.ctrlb_write(value, cx)?,
            CTRLC => self.ctrlc_write(value)?,
            _ if offset & !1 == BAUD => {
                let Some(baud) = self.temp.write(value, offset != BAUD) else { return Ok(()) };
                if baud != self.baud && (self.is_sending() || self.receiving) {
                    return Err(PeripheralFault::Undefined {
                        what: "a change of the baud rate during a frame (USART.BAUD)",
                    });
                }
                self.baud = baud;
                self.origin = cx.cycle + START_CYCLES;
            }
            DBGCTRL => self.others[0] = value & 1,
            EVCTRL => {
                let value = value & IREI;
                if value != self.evctrl && self.receiving {
                    return Err(PeripheralFault::Undefined {
                        what: "a change of the receiver's input during a frame (USART.EVCTRL)",
                    });
                }
                self.evctrl = value;
                self.look_from_now(cx);
            }
            TXPLCTRL => self.pulse_write(TXPL_COPY, value)?,
            RXPLCTRL => self.pulse_write(RXPL_COPY, value & 0x7F)?,
            CTRLD => self.others[CTRLD_COPY] = value & 0xC0,
            _ => return Err(PeripheralFault::BadDataAddress { addr }),
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// RXSIF and ISFIF request the interrupt RXC too.
    fn interrupts(&self, cycle: u64) -> u64 {
        let Interrupts { receive, empty, transmit } = self.interrupts;
        let sources = [
            (RXCIF, RXCIE, RECEIVED, receive),
            (RXSIF, RXSIE, STARTED, receive),
            (ISFIF, ABEIE, INCONSISTENT, receive),
            (DREIF, DREIE, EMPTIED, empty),
            (TXCIF, TXCIE, SENT, transmit),
        ];
        let status = self.status();
        let requested = sources.into_iter().filter(|&(flag, enable, index, _)| {
            status & flag != 0 && self.ctrla & enable != 0 && self.raised[index] < cycle
        });
        requested.fold(0, |lines, (_, _, _, line)| lines | 1 << line)
    }

    /// "The SLEEP instruction will not shut down the oscillator if there is
    /// ongoing communication": section 24.3.4.2.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() {
            // What came in during the sleep is lost.
            if self.asleep.is_some() && !self.is_on(SFDEN) {
                self.look_from_now(cx);
            }
        }
        self.asleep = mode;
        if mode.is_some() && self.runs() && matches!(self.setup, Setup::Synchronous(_)) {
            return Err(PeripheralFault::Unmodelled {
                what: "a sleep mode that stops the main clock in synchronous mode",
            });
        }
        if mode == Some(Mode::PowerDown.code()) && (self.is_sending() || self.receiving) {
            return Err(PeripheralFault::Unmodelled { what: "power-down mode during a frame" });
        }
        Ok(true)
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests;
#[cfg(test)]
mod two_tests;
