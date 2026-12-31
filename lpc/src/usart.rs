//! The USART function of a Flexcomm interface: UM11126 rev 2.8 chapter 33.
//!
//! # What is modelled
//!
//! Asynchronous operation: characters of 7, 8 or 9 bits, parity, one or two
//! stop bits, the polarity of the lines, loopback, the transmitter's flow
//! control by CTS, breaks, address detection by software, both FIFOs and all
//! interrupts but that of the autobaud function.
//!
//! A fault when selected: synchronous mode, the 32 kHz mode, LIN mode,
//! autobaud, automatic address matching, RTS as the output enable of RS-485,
//! flow control in loopback mode, and the wake-ups for the DMA. So are a read
//! of an empty receive FIFO, a character for a FIFO that is not enabled, and a
//! change of CFG, BRG or OSR while a character is on the line, which the manual
//! has the program avoid. When RTS changes is not in the manual, so that its
//! pin has an unknown level.
//!
//! # Timing model
//!
//! A bit lasts (OSR + 1) × (BRG + 1) cycles of the function clock. The
//! transmitter begins a character at the first edge of the function clock at or
//! after the write of it, and those behind it follow without a gap.
//!
//! The receiver takes "three samples of incoming data on consecutive oversample
//! clocks, as close to the center of a bit time as can be done" (section
//! 33.7.8), counted from the edge of the function clock at which it finds the
//! line low: with an OSR of 16 the 7th to the 9th clock, and with one of 5 the
//! first three after "one oversample clock". Two of them decide the bit. A
//! start bit that is high by them is none. The character is in the FIFO from
//! the last sample of its stop bit, after which the receiver waits for the next
//! start bit.
//!
//! A baud rate above the 10 Mbit/s that the data sheet gives is a finding, as
//! is a function clock that is off when it is needed.
// TODO: measure on hardware: whether the holding register behind the transmit
// FIFO takes a character out of it early, and the buffer register before the
// receive FIFO holds a 17th, the phase of the baud rate clock against a write,
// whether TXIDLE goes low with the write of a character (the model: yes, also
// of one that waits for CTS), the
// level of TXD while the USART is disabled (the model: that of no character),
// whether a start bit needs a high line after a framing error (the model: yes),
// when RTS goes high, and what CTS reads as in loopback mode (the model: 0, as
// of a receiver that is ready), and what a write but of CFG does while the
// USART is disabled. The manual says that only CFG can be written then, and
// then has the program write BRG so. Here all can be. And what a write of a
// byte to FIFOWR does without DMATX.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{first, join};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::Shared;
use crate::bus::{Bus, Modelled, Refused};
use crate::clocks::Function;
use crate::fifos::{self, FIFOWR, Fifos, check};
use crate::flexcomm::{Flexcomm, is_clocked};
use crate::pads::{CTS, INTERFACES, LINES, Line, LineId, RTS, RXD, TXD, line_doubt};

const CFG: u32 = 0x000;
const CTL: u32 = 0x004;
const STAT: u32 = 0x008;
const INTENSET: u32 = 0x00C;
const INTENCLR: u32 = 0x010;
const BRG: u32 = 0x020;
const INTSTAT: u32 = 0x024;
const OSR: u32 = 0x028;
const ADDR: u32 = 0x02C;

/// The registers but those of the FIFOs (table 631).
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CFG", offset: CFG, reset: Some(0) },
    Modelled { name: "CTL", offset: CTL, reset: Some(0) },
    Modelled { name: "STAT", offset: STAT, reset: None },
    Modelled { name: "INTENSET", offset: INTENSET, reset: Some(0) },
    Modelled { name: "INTENCLR", offset: INTENCLR, reset: None },
    Modelled { name: "BRG", offset: BRG, reset: Some(0) },
    Modelled { name: "INTSTAT", offset: INTSTAT, reset: Some(0) },
    Modelled { name: "OSR", offset: OSR, reset: Some(0xF) },
    Modelled { name: "ADDR", offset: ADDR, reset: Some(0) },
];

/// What PID of the interface reads as with this function (table 631).
pub(crate) const ID: u32 = 0xE010_2100;

/// "The size for the USART FIFO is 16 entries" (table 650).
const DEPTH: usize = 16;
/// SIZE of FIFOCFG, for 16 entries of 8 bits (table 641).
const SIZE: u32 = 0;
pub(crate) const FIFO_REGISTERS: &[Modelled] = &fifos::registers(DEPTH, SIZE);

/// CFG (table 632).
const ENABLE: u32 = 1 << 0;
const DATALEN_AT: u32 = 2;
const PARITYSEL_AT: u32 = 4;
const STOPLEN: u32 = 1 << 6;
const CTSEN: u32 = 1 << 9;
const LOOP: u32 = 1 << 15;
const RXPOL: u32 = 1 << 22;
const TXPOL: u32 = 1 << 23;
/// Bits that only do something with others, which are refused: CLKPOL, SYNCMST,
/// OETA and OEPOL.
const CFG_IDLE: u32 = 1 << 12 | 1 << 14 | 1 << 18 | 1 << 21;
const CFG_BITS: u32 = ENABLE
    | 3 << DATALEN_AT
    | 3 << PARITYSEL_AT
    | STOPLEN
    | CTSEN
    | LOOP
    | RXPOL
    | TXPOL
    | CFG_IDLE;
const CFG_UNMODELLED: [(u32, &str); 5] = [
    (1 << 7, "the 32 kHz mode of a USART (MODE32K)"),
    (1 << 8, "the LIN mode of a USART (LINMODE)"),
    (1 << 11, "the synchronous mode of a USART (SYNCEN)"),
    (1 << 19, "the automatic address matching of a USART (AUTOADDR)"),
    (1 << 20, "RTS as an output enable for RS-485 (OESEL)"),
];

/// CTL (table 633).
const TXBRKEN: u32 = 1 << 1;
const ADDRDET: u32 = 1 << 2;
const TXDIS: u32 = 1 << 6;
const CTL_BITS: u32 = TXBRKEN | ADDRDET | TXDIS;
const CTL_UNMODELLED: [(u32, &str); 2] = [
    (1 << 8 | 1 << 9, "the continuous clock of a USART (CC, CLRCCONRX)"),
    (1 << 16, "the autobaud function of a USART (AUTOBAUD)"),
];

/// STAT (table 634), INTENSET, INTENCLR and INTSTAT.
const RXIDLE: u32 = 1 << 1;
const TXIDLE: u32 = 1 << 3;
const CTS_HIGH: u32 = 1 << 4;
const DELTACTS: u32 = 1 << 5;
const TXDISSTAT: u32 = 1 << 6;
const RXBRK: u32 = 1 << 10;
const DELTARXBRK: u32 = 1 << 11;
const START: u32 = 1 << 12;
const FRAMERR: u32 = 1 << 13;
const PARITYERR: u32 = 1 << 14;
const RXNOISE: u32 = 1 << 15;
const ABERR: u32 = 1 << 16;
/// Those that stay until the program clears them.
const LATCHED: u32 = DELTACTS | DELTARXBRK | START | FRAMERR | PARITYERR | RXNOISE | ABERR;
const INTERRUPTS: u32 = LATCHED | TXIDLE | TXDISSTAT;

/// "Maximum bit rates of 10 Mbit/s in asynchronous mode" (LPC55S6x rev 2.5
/// section 7.15.4).
const MAX_BAUD: u64 = 10_000_000;

/// A character of 9 bits at most.
const DATA: u32 = 0x1FF;

/// "Received break is signaled when the RX input remains low for 16 bit times"
/// (section 33.7.9).
const BREAK_BITS: u64 = 16;

const NAMES: [&str; INTERFACES] =
    ["USART0", "USART1", "USART2", "USART3", "USART4", "USART5", "USART6", "USART7", "USART8"];

#[derive(Clone)]
pub(crate) struct Usart {
    number: usize,
    lines: [Line; LINES.len()],
    cfg: u32,
    ctl: u32,
    /// The [`LATCHED`] flags of STAT.
    flags: u32,
    intenset: u32,
    brg: u32,
    osr: u32,
    addr: u32,
    /// The received characters have their flags as in FIFORD.
    fifos: Fifos<u16>,
    /// A character is on its way out, or in.
    sending: bool,
    receiving: bool,
    /// What the shift register gives, low during a start bit.
    shifted: bool,
    /// RXBRK of STAT.
    is_break: bool,
    /// Counts how often the USART was turned on or off.
    pub epoch: u64,
}

impl Usart {
    pub fn new(number: usize, lines: [Line; LINES.len()]) -> Usart {
        Usart {
            number,
            lines,
            cfg: 0,
            ctl: 0,
            flags: 0,
            intenset: 0,
            brg: 0,
            osr: 0xF,
            addr: 0,
            fifos: Fifos::new(DEPTH, SIZE),
            sending: false,
            receiving: false,
            shifted: true,
            is_break: false,
            epoch: 0,
        }
    }

    /// The name that findings know it by.
    fn name(&self) -> &'static str {
        NAMES[self.number]
    }

    /// Its name, if there is a character on a line.
    pub fn at_work(&self) -> Option<&'static str> {
        (self.sending || self.receiving).then(|| self.name())
    }

    pub fn is_enabled(&self) -> bool {
        self.cfg & ENABLE != 0
    }

    /// Drive the lines, as the interface gets this function.
    pub fn start(&self, cx: &mut BusCx) {
        self.txd_drive(cx);
        cx.drive(self.lines[RTS].out.1, Drive::Unknown);
    }

    /// Drive TXD as the shift register, a break and the polarity have it.
    fn txd_drive(&self, cx: &mut BusCx) {
        let is_break = self.is_enabled() && self.ctl & TXBRKEN != 0;
        let high = (self.shifted && !is_break) != (self.cfg & TXPOL != 0);
        cx.drive(self.lines[TXD].out.1, if high { Drive::High } else { Drive::Low });
    }

    /// The function clocks that a bit lasts.
    fn bit(&self) -> u64 {
        u64::from(self.osr + 1) * u64::from(self.brg + 1)
    }

    /// The bits of a character's data.
    fn data_bits(&self) -> u32 {
        7 + (self.cfg >> DATALEN_AT & 3)
    }

    /// The parity bit of a character with `data`, if it has one.
    fn parity(&self, data: u32) -> Option<bool> {
        let odd = data.count_ones() % 2 == 1;
        match self.cfg >> PARITYSEL_AT & 3 {
            2 => Some(odd),
            3 => Some(!odd),
            _ => None,
        }
    }

    /// The net that the receiver listens to.
    fn rxd(&self) -> NetId {
        match self.cfg & LOOP {
            0 => self.lines[RXD].input.0,
            _ => self.lines[TXD].out.0,
        }
    }

    /// Whether RXD is as without a character while its net is at `level`, if
    /// that is clear.
    fn rxd_is_idle(&self, level: Level) -> Option<bool> {
        let inverted = self.cfg & RXPOL != 0;
        match level {
            Level::High => Some(!inverted),
            Level::Low => Some(inverted),
            _ => None,
        }
    }

    /// Whether CTS lets the transmitter begin a character.
    fn is_clear_to_send(&self, cx: &BusCx) -> bool {
        self.cfg & CTSEN == 0 || cx.nets.level(self.lines[CTS].input.0) == Level::Low
    }

    /// The edge of the function clock at which the transmitter can begin with
    /// the next character, if there is one.
    fn due(&self, cx: &BusCx) -> Option<u64> {
        let on = self.is_enabled() && self.ctl & TXDIS == 0;
        let due = on && !self.fifos.tx.is_empty() && self.is_clear_to_send(cx);
        due.then(|| cx.next_edge())
    }

    /// Take the next character out of the transmit FIFO: its bits from the
    /// start bit on, how many they are, and the clocks that each lasts.
    fn send(&mut self, cx: &mut BusCx) -> Option<(u32, u32, u64)> {
        let data = u32::from(self.fifos.tx.pop_front()?);
        self.sending = true;
        self.baud_check(cx);
        let mut length = 1 + self.data_bits();
        let mut bits = (data & ((1 << self.data_bits()) - 1)) << 1;
        if let Some(parity) = self.parity(bits >> 1) {
            bits |= u32::from(parity) << length;
            length += 1;
        }
        let stop_bits = if self.cfg & STOPLEN != 0 { 2 } else { 1 };
        for _ in 0..stop_bits {
            bits |= 1 << length;
            length += 1;
        }
        Some((bits, length, self.bit()))
    }

    /// Give a bit to TXD.
    fn shift(&mut self, bit: bool, cx: &mut BusCx) {
        self.shifted = bit;
        self.txd_drive(cx);
    }

    /// Report a baud rate that the USART is not made for.
    fn baud_check(&self, cx: &mut BusCx) {
        let time = cx.time();
        let clock = cx.shared::<Shared>().clocks.function(Function::Flexcomm(self.number), time);
        if clock.is_some_and(|(rate, _)| rate.nominal_hz > MAX_BAUD * self.bit()) {
            let (kind, by) = (FindingKind::SpeedGrade, "a baud rate of a USART above 10 Mbit/s");
            cx.report(Finding { kind, net: None, time, by, component: () });
        }
    }

    /// Report a USART that is given work without a function clock.
    fn clock_check(&self, cx: &mut BusCx) {
        if self.is_enabled() && !is_clocked(self.number, cx) {
            cx.report(Finding::clock_stopped(cx.time(), self.name()));
        }
    }

    /// Take in a character with the `bits` that follow its start bit, among
    /// them the parity and the stop bit. One of them had a sample that
    /// disagreed if `noise`.
    fn received(&mut self, bits: u32, noise: bool) -> Result<(), &'static str> {
        self.receiving = false;
        let count = self.data_bits();
        let data = bits & ((1 << count) - 1);
        let parity = self.parity(data);
        let mut errors = if noise { RXNOISE } else { 0 };
        if parity.is_some_and(|parity| u32::from(parity) != bits >> count & 1) {
            errors |= PARITYERR;
        }
        if bits >> (count + u32::from(parity.is_some())) & 1 == 0 {
            errors |= FRAMERR;
        }
        self.flags |= errors;
        // "The USART receiver ignores incoming data that does not have the most
        // significant bit of the data (typically the 9th bit) = 1" (table 633).
        if self.ctl & ADDRDET != 0 && data >> (count - 1) == 0 {
            return Ok(());
        }
        self.fifos.received(data | errors)
    }

    /// STAT.
    fn stat(&self, cx: &BusCx) -> u32 {
        let flag = |set: bool, flag: u32| if set { flag } else { 0 };
        let cts = cx.nets.level(self.lines[CTS].input.0) != Level::Low;
        self.flags
            | self.levels()
            | flag(!self.receiving, RXIDLE)
            | flag(cts && self.cfg & LOOP == 0, CTS_HIGH)
            | flag(self.is_break, RXBRK)
    }

    /// The flags of STAT that request interrupts and show what is so now. The
    /// transmitter is idle once it has sent the FIFO's characters.
    fn levels(&self) -> u32 {
        let on = self.is_enabled() && self.ctl & TXDIS == 0;
        let idle = if self.sending || on && !self.fifos.tx.is_empty() { 0 } else { TXIDLE };
        let disabled = !self.sending && self.ctl & TXDIS != 0;
        idle | if disabled { TXDISSTAT } else { 0 }
    }

    /// INTSTAT.
    fn intstat(&self) -> u32 {
        (self.flags | self.levels()) & self.intenset
    }

    /// Whether it requests its interrupt: "While Enable = 0, all USART
    /// interrupts and DMA transfers are disabled" (table 632).
    pub fn is_requesting(&self) -> bool {
        self.is_enabled() && self.fifos.pending(self.intstat() != 0) != 0
    }

    /// Whether it requests a transfer of the DMA to receive, and to transmit.
    pub fn dma_requests(&self) -> (bool, bool) {
        let (receives, transmits) = self.fifos.dma_requests();
        (receives && self.is_enabled(), transmits && self.is_enabled())
    }

    pub fn narrow_read(&mut self, offset: u32, size: Size, cx: &mut BusCx) -> Result<u32, Refused> {
        self.fifos.narrow_read(offset, size, cx)
    }

    /// Write less than a word: a character for FIFOWR with DMATX.
    ///
    /// Section 33.7.1 has "only word writes", but NXP's driver of the DMA,
    /// `fsl_usart_dma.c`, writes FIFOWR in bytes. So the program can not.
    pub fn narrow_write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            FIFOWR if self.fifos.is_dma_filled() => self.write(FIFOWR, value, cx),
            _ => Err(Refused::Unmodelled("a write of less than a word")),
        }
    }

    pub fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CFG => Ok(self.cfg),
            CTL => Ok(self.ctl),
            STAT => Ok(self.stat(cx)),
            INTENSET => Ok(self.intenset),
            BRG => Ok(self.brg),
            INTSTAT => Ok(self.intstat()),
            OSR => Ok(self.osr),
            ADDR => Ok(self.addr),
            INTENCLR => Err(Refused::Unmodelled("a read of a register that is only written")),
            _ => self.fifos.read(offset, self.intstat() != 0, cx),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let refused = |what| Err(Refused::Unmodelled(what));
        match offset {
            CFG => return self.configure(value, cx),
            CTL => {
                check(value, CTL_BITS, &CTL_UNMODELLED)?;
                self.ctl = value;
                self.txd_drive(cx);
            }
            STAT => self.flags &= !(value & LATCHED),
            INTENSET => {
                check(value, INTERRUPTS, &[])?;
                self.intenset |= value;
            }
            INTENCLR => {
                check(value, INTERRUPTS, &[])?;
                self.intenset &= !value;
            }
            BRG | OSR => {
                check(value, if offset == BRG { 0xFFFF } else { 0xF }, &[])?;
                let register = if offset == BRG { &mut self.brg } else { &mut self.osr };
                if *register != value && (self.sending || self.receiving) {
                    return refused("another baud rate of a USART with a character on the line");
                }
                if offset == OSR && value < 4 {
                    return refused("an oversampling of a USART below 5 (OSR)");
                }
                *register = value;
            }
            ADDR => {
                check(value, 0xFF, &[])?;
                self.addr = value;
            }
            FIFOWR => {
                check(value, DATA, &[])?;
                let was_empty = self.fifos.tx.is_empty();
                self.fifos.send(value as u16)?;
                if was_empty {
                    self.clock_check(cx);
                }
            }
            INTSTAT => {
                return refused("a write to a register that is only read");
            }
            _ => return self.fifos.write(offset, value),
        }
        Ok(())
    }

    /// Have CFG be `value`.
    fn configure(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let refused = |what| Err(Refused::Unmodelled(what));
        check(value, CFG_BITS, &CFG_UNMODELLED)?;
        if value >> DATALEN_AT & 3 == 3 || value >> PARITYSEL_AT & 3 == 1 {
            return refused("a reserved DATALEN or PARITYSEL of a USART");
        }
        if value & (LOOP | CTSEN) == LOOP | CTSEN {
            return refused("the flow control of a USART in loopback mode");
        }
        let (enabled, stays) = (self.is_enabled(), value & ENABLE != 0);
        if enabled && stays && value != self.cfg && (self.sending || self.receiving) {
            return refused("another CFG of a USART with a character on the line");
        }
        self.cfg = value;
        if enabled != stays {
            // "The USART is disabled and the internal state machine and
            // counters are reset."
            (self.sending, self.receiving, self.shifted) = (false, false, true);
            self.is_break = false;
            self.epoch += 1;
            self.clock_check(cx);
        }
        self.txd_drive(cx);
        Ok(())
    }
}

/// Send and receive for as long as the USART is enabled.
pub(crate) async fn run(cx: &Cx<Bus<Flexcomm>>) {
    let line = join(transmit(cx), receive(cx));
    join(line, join(break_watch(cx), cts_watch(cx))).await;
}

/// Use the USART, and what a register access gets.
fn usart<T>(
    cx: &Cx<Bus<Flexcomm>>,
    access: impl for<'b> FnOnce(&mut Usart, &mut BusCx<'b>) -> T,
) -> T {
    cx.access(|bus, cx| access(&mut bus.block.usart, cx))
}

/// Send the characters of the transmit FIFO.
async fn transmit(cx: &Cx<Bus<Flexcomm>>) {
    let cts = usart(cx, |usart, _| usart.lines[CTS].input.0);
    loop {
        let due = usart(cx, |usart, cx| {
            usart.sending = false;
            usart.due(cx)
        });
        match due {
            None => {
                first([cx.written(), cx.changed(cts)]).await;
                continue;
            }
            Some(due) if due > cx.now() => {
                first([cx.until(due), cx.written(), cx.changed(cts)]).await;
                continue;
            }
            _ => {}
        }
        let Some((bits, length, bit)) = usart(cx, Usart::send) else { continue };
        let start = cx.now();
        for n in 0..length {
            usart(cx, |usart, cx| usart.shift(bits >> n & 1 != 0, cx));
            cx.until(start + u64::from(n + 1) * bit).await;
        }
    }
}

/// Whether RXD is as without a character. A level that is not clear is a
/// finding, and nobody knows.
fn rxd_look(cx: &Cx<Bus<Flexcomm>>) -> Option<bool> {
    usart(cx, |usart, cx| {
        let level = cx.nets.level(usart.rxd());
        let idle = usart.rxd_is_idle(level);
        if idle.is_none() && level != Level::Floating && usart.fifos.receives() {
            line_doubt(cx, LineId::flexcomm(usart.number, RXD), usart.name());
        }
        idle
    })
}

/// Receive characters into the receive FIFO.
async fn receive(cx: &Cx<Bus<Flexcomm>>) {
    // The line was idle since the last character.
    let mut marking = false;
    loop {
        let idle = rxd_look(cx);
        if !(marking && idle == Some(false)) {
            marking |= idle == Some(true);
            let (rxd, receives) = usart(cx, |usart, _| (usart.rxd(), usart.fifos.receives()));
            // The level is looked at again only once it changes, so that what
            // is unclear about it is reported once.
            loop {
                first([cx.changed(rxd), cx.written()]).await;
                let same = usart(cx, |usart, cx| {
                    let same = (usart.rxd(), usart.fifos.receives()) == (rxd, receives);
                    same && usart.rxd_is_idle(cx.nets.level(rxd)) == idle
                });
                if !same {
                    break;
                }
            }
            continue;
        }
        let taken = usart(cx, |_, cx| cx.next_edge());
        if taken > cx.now() {
            first([cx.until(taken), cx.written()]).await;
            continue;
        }
        marking = false;
        let (osr, brg) = usart(cx, |usart, cx| {
            usart.receiving = true;
            usart.flags |= START;
            usart.baud_check(cx);
            (u64::from(usart.osr + 1), u64::from(usart.brg + 1))
        });
        let begin = cx.now();
        // The value of a bit by two of its three samples, and whether the third
        // disagrees.
        let sample = async |bit: u64| {
            let mut idle = 0;
            for clock in osr / 2 - 1..osr / 2 + 2 {
                cx.until(begin + (bit * osr + clock) * brg).await;
                idle += u32::from(rxd_look(cx) == Some(true));
            }
            (idle >= 2, matches!(idle, 1 | 2))
        };
        let (high, _) = sample(0).await;
        if high {
            usart(cx, |usart, _| usart.receiving = false);
            continue;
        }
        let count = usart(cx, |usart, _| {
            u64::from(usart.data_bits()) + 1 + u64::from(usart.parity(0).is_some())
        });
        let (mut bits, mut noise) = (0, false);
        for n in 0..count {
            let (bit, disagrees) = sample(n + 1).await;
            bits |= u32::from(bit) << n;
            noise |= disagrees;
        }
        if let Err(what) = usart(cx, |usart, _| usart.received(bits, noise)) {
            cx.fault(PeripheralFault::Unmodelled { what });
        }
    }
}

/// Find breaks on RXD, and their ends.
async fn break_watch(cx: &Cx<Bus<Flexcomm>>) {
    loop {
        let (rxd, bit) = usart(cx, |usart, _| (usart.rxd(), usart.bit()));
        let is_low =
            || usart(cx, |usart, cx| usart.rxd_is_idle(cx.nets.level(usart.rxd())) == Some(false));
        if !is_low() {
            first([cx.changed(rxd), cx.written()]).await;
            continue;
        }
        let end = usart(cx, |_, cx| cx.next_edge()) + BREAK_BITS * bit;
        if first([cx.changed(rxd), cx.until(end)]).await.0 == 0 {
            continue;
        }
        let set = |on: bool| {
            usart(cx, |usart, _| {
                usart.is_break = on;
                usart.flags |= DELTARXBRK;
            });
        };
        set(true);
        while is_low() {
            first([cx.changed(rxd), cx.written()]).await;
        }
        set(false);
    }
}

/// Note the changes of CTS.
async fn cts_watch(cx: &Cx<Bus<Flexcomm>>) {
    let cts = usart(cx, |usart, _| usart.lines[CTS].input.0);
    loop {
        usart(cx, |usart, cx| {
            if usart.cfg & CTSEN != 0 && cx.nets.level(cts) == Level::Unknown {
                line_doubt(cx, LineId::flexcomm(usart.number, CTS), usart.name());
            }
        });
        let before = cx.level(cts);
        first([cx.changed(cts), cx.written()]).await;
        if cx.level(cts) != before {
            usart(cx, |usart, _| usart.flags |= DELTACTS);
        }
    }
}
