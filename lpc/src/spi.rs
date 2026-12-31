//! The SPI function of a Flexcomm interface: UM11126 rev 2.8 chapter 34.
//!
//! # What is modelled
//!
//! Master and slave, all four modes, frames of 4 to 16 bits in either order,
//! the four slave selects, the delays, stalls, both FIFOs, loopback and all
//! interrupts.
//!
//! A fault: TXIGNORE of a master, or set with more than the control half of
//! FIFOWR, a master's frame for no slave or for another one before the end of
//! the transfer, a change of CFG, DLY or DIV during a transfer, and a slave
//! select that ends within a frame. So are the wake-ups for the DMA,
//! a read of an empty receive FIFO, and data for a FIFO that is not
//! enabled.
//!
//! # Timing model
//!
//! The interface is in a domain that ticks at twice its function clock, so that
//! SCK has an edge in the middle of its period also with DIVVAL 0. A half of
//! the period is DIVVAL + 1 ticks.
//!
//! The transfers of a master are as figures 115 to 119 have them. The select is
//! asserted at the first tick at or after the write of the data, and SCK has
//! its first edge a period and PRE_DELAY later. Frames follow each other
//! without a gap but for FRAME_DELAY. The select is released half a period,
//! FRAME_DELAY and POST_DELAY after the last edge, and stays so for
//! TRANSFER_DELAY and a period. MISO is read at the edge that captures it, and
//! a frame is in the receive FIFO from the edge that captures its last bit.
//! MISO that changes less than the set-up time of the data sheet before is a
//! finding.
//!
//! With CPHA 0 the last edge of a frame has the next one's first bit, so that a
//! master without more data stalls before it, unless the transfer ends. With a
//! full receive FIFO it stalls before the last bit is captured.
//!
//! A slave does without the function clock: "the SCK from the external master
//! is used directly" (section 34.7.4.1). Its MISO changes at once, not after
//! the 8 to 21 ns of the data sheet, LPC55S6x rev 2.5 table 36.
//!
//! What the figures leave open has an unknown level: a master's MOSI where they
//! show no bit, and the MISO of a slave that has nothing to send.
// TODO: measure on hardware: the time from the write of the data to the select
// and whether it and the end of a stall are in step with a free running
// divider, the level of MOSI between frames, whether the transmit FIFO has
// ENABLETX and ENABLERX set after reset, as table 654 has it (the model: no, by
// table 662), when an entry leaves the transmit FIFO, MSTIDLE while a master
// waits for data with CPHA 1 (the model: set), whether a read of INTSTAT clears
// SSA and SSD (the model: yes, by section 34.6.8), what a slave sends when it
// has no data, and what it does with a frame that is cut off.

use std::future::pending;

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::Shared;
use crate::bus::{Bus, Modelled, Refused};
use crate::clocks::Function;
use crate::fifos::{self, FIFOWR, Fifos, check};
use crate::flexcomm::{Flexcomm, is_clocked};
use crate::pads::{
    HIGH_SPEED, INTERFACES, LINES, Line, LineId, MISO, MOSI, SCK, SSEL0, line_doubt,
};

const CFG: u32 = 0x400;
const DLY: u32 = 0x404;
const STAT: u32 = 0x408;
const INTENSET: u32 = 0x40C;
const INTENCLR: u32 = 0x410;
const DIV: u32 = 0x424;
const INTSTAT: u32 = 0x428;
/// The control bits of FIFOWR, its upper half.
const CONTROL: u32 = FIFOWR + 2;

/// The registers but those of the FIFOs (table 654).
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CFG", offset: CFG, reset: Some(0) },
    Modelled { name: "DLY", offset: DLY, reset: Some(0) },
    Modelled { name: "STAT", offset: STAT, reset: Some(MSTIDLE) },
    Modelled { name: "INTENSET", offset: INTENSET, reset: Some(0) },
    Modelled { name: "INTENCLR", offset: INTENCLR, reset: None },
    Modelled { name: "DIV", offset: DIV, reset: Some(0) },
    Modelled { name: "INTSTAT", offset: INTSTAT, reset: Some(0) },
];

/// "The size of the SPI FIFO is 8 entries" (table 671).
const DEPTH: usize = 8;
/// SIZE of FIFOCFG, for 8 entries of 16 bits (table 662).
const SIZE: u32 = 1;
pub(crate) const FIFO_REGISTERS: &[Modelled] = &fifos::registers(DEPTH, SIZE);

/// What PID of the interface reads as with this function (table 654).
pub(crate) const ID: u32 = 0xE020_1200;

/// CFG (table 655).
const ENABLE: u32 = 1 << 0;
const MASTER: u32 = 1 << 2;
const LSBF: u32 = 1 << 3;
const CPHA: u32 = 1 << 4;
const CPOL: u32 = 1 << 5;
const LOOP: u32 = 1 << 7;
/// SPOL0, with those of the other selects behind it.
const SPOL_AT: u32 = 8;
const CFG_BITS: u32 = ENABLE | MASTER | LSBF | CPHA | CPOL | LOOP | SELECTS << SPOL_AT;

/// DLY (table 656), in periods of SCK.
const PRE_DELAY_AT: u32 = 0;
const POST_DELAY_AT: u32 = 4;
const FRAME_DELAY_AT: u32 = 8;
const TRANSFER_DELAY_AT: u32 = 12;

/// STAT (table 657), INTENSET, INTENCLR and INTSTAT.
const SSA: u32 = 1 << 4;
const SSD: u32 = 1 << 5;
const STALLED: u32 = 1 << 6;
const ENDTRANSFER: u32 = 1 << 7;
const MSTIDLE: u32 = 1 << 8;
const INTERRUPTS: u32 = SSA | SSD | MSTIDLE;

/// The control bits (table 668), as in FIFOWR. The selects are active low.
const TXSSEL_AT: u32 = 16;
const EOT: u32 = 1 << 20;
const EOF: u32 = 1 << 21;
const RXIGNORE: u32 = 1 << 22;
const TXIGNORE: u32 = 1 << 23;
const LEN_AT: u32 = 24;
const CONTROL_BITS: u32 = 0x0FFF_0000;

/// FIFORD (table 669). The selects are active low.
const RXSSEL_AT: u32 = 16;
const SOT: u32 = 1 << 20;

/// The four slave selects, one bit each.
const SELECTS: u32 = 0xF;

/// The rates of SCK that LPC55S6x rev 2.5 sections 11.11 and 11.12 allow a
/// master, a slave that receives and one that also sends, and the time that
/// data has to be there before it is captured (tables 36 and 37).
struct Limits {
    master_hz: u64,
    receive_hz: u64,
    transmit_hz: u64,
    setup: Time,
}
const LIMITS: Limits = Limits {
    master_hz: 32_000_000,
    receive_hz: 50_000_000,
    transmit_hz: 16_000_000,
    setup: Time::from_ns(5),
};
const HIGH_SPEED_LIMITS: Limits = Limits {
    master_hz: 50_000_000,
    receive_hz: 50_000_000,
    transmit_hz: 25_000_000,
    setup: Time::from_ns(4),
};

const NAMES: [&str; INTERFACES] =
    ["SPI0", "SPI1", "SPI2", "SPI3", "SPI4", "SPI5", "SPI6", "SPI7", "SPI8"];

/// An entry of the transmit FIFO.
#[derive(Clone, Copy)]
struct Entry {
    data: u32,
    control: u32,
}

/// The bits that a frame with `control` has.
fn length(control: u32) -> u32 {
    (control >> LEN_AT & 0xF) + 1
}

/// The selects that `control` asserts.
fn selects(control: u32) -> u32 {
    !(control >> TXSSEL_AT) & SELECTS
}

#[derive(Clone)]
pub(crate) struct Spi {
    number: usize,
    lines: [Line; LINES.len()],
    cfg: u32,
    dly: u32,
    div: u32,
    /// SSA, SSD and ENDTRANSFER of STAT.
    flags: u32,
    stalled: bool,
    intenset: u32,
    /// The control bits for what is written to FIFOWR next, once there are any.
    control: Option<u32>,
    fifos: Fifos<Entry>,
    /// The master is not idle.
    busy: bool,
    /// The selects that are asserted, by a master or for a slave.
    selected: u32,
    /// The next frame is the first of a transfer.
    first: bool,
    /// SCK of a master is not at rest.
    clocked: bool,
    /// What a master gives MOSI, or a slave MISO.
    data: Drive,
    /// Counts how often the SPI was turned on or off.
    pub epoch: u64,
}

impl Spi {
    pub fn new(number: usize, lines: [Line; LINES.len()]) -> Spi {
        Spi {
            number,
            lines,
            cfg: 0,
            dly: 0,
            div: 0,
            flags: 0,
            stalled: false,
            intenset: 0,
            control: None,
            fifos: Fifos::new(DEPTH, SIZE),
            busy: false,
            selected: 0,
            first: false,
            clocked: false,
            data: Drive::Unknown,
            epoch: 0,
        }
    }

    /// The name that findings know it by.
    fn name(&self) -> &'static str {
        NAMES[self.number]
    }

    fn limits(&self) -> &'static Limits {
        if self.number == HIGH_SPEED { &HIGH_SPEED_LIMITS } else { &LIMITS }
    }

    pub fn is_enabled(&self) -> bool {
        self.cfg & ENABLE != 0
    }

    fn is_master(&self) -> bool {
        self.cfg & MASTER != 0
    }

    /// Its name, if it is clocking a frame out.
    pub fn at_work(&self) -> Option<&'static str> {
        self.busy.then(|| self.name())
    }

    /// Drive the lines as the state has them. A master drives them "regardless
    /// of the state of the enable bit", and a slave MISO "when the SPI block is
    /// enabled" and it is selected (table 652).
    pub fn lines_drive(&self, cx: &mut BusCx) {
        let level = |high: bool| if high { Drive::High } else { Drive::Low };
        let (is_master, spol) = (self.is_master(), self.cfg >> SPOL_AT);
        let out = |line: usize| match line {
            SCK if is_master => level(self.clocked != (self.cfg & CPOL != 0)),
            MOSI if is_master => self.data,
            MISO if !is_master && self.is_enabled() && self.selected != 0 => self.data,
            SCK | MOSI | MISO => Drive::HighZ,
            _ if is_master => {
                let select = line - SSEL0;
                level((self.selected >> select & 1) == (spol >> select & 1))
            }
            _ => Drive::HighZ,
        };
        for (n, line) in self.lines.iter().enumerate() {
            cx.drive(line.out.1, out(n));
        }
    }

    /// Half a period of SCK, in ticks.
    fn half(&self) -> u64 {
        u64::from(self.div + 1)
    }

    /// The delay at `at` in DLY, in ticks.
    fn delay(&self, at: u32) -> u64 {
        2 * self.half() * u64::from(self.dly >> at & 0xF)
    }

    /// The bit `n` of `length`, counted in the order that they are sent, of
    /// `data`.
    fn bit(&self, data: u32, n: u32, length: u32) -> Drive {
        if self.cfg & LSBF != 0 && data >> n & 1 != 0
            || self.cfg & LSBF == 0 && data >> (length - 1 - n) & 1 != 0
        {
            Drive::High
        } else {
            Drive::Low
        }
    }

    /// The data that has the captured `bits`, of which the last is the lowest.
    fn data_of(&self, bits: u32, length: u32) -> u32 {
        if self.cfg & LSBF != 0 { bits.reverse_bits() >> (32 - length) } else { bits }
    }

    /// Put the frame `data`, which came with `control`, in the receive FIFO.
    fn received(&mut self, data: u32, control: u32) -> Result<(), &'static str> {
        let sot = if std::mem::take(&mut self.first) { SOT } else { 0 };
        if control & RXIGNORE != 0 {
            return Ok(());
        }
        self.fifos.received(data | sot | (!self.selected & SELECTS) << RXSSEL_AT)
    }

    /// Have the selects `selected` be asserted.
    fn select(&mut self, selected: u32) {
        if selected & !self.selected != 0 {
            self.flags |= SSA;
        }
        if self.selected & !selected != 0 {
            self.flags |= SSD;
        }
        self.first |= self.selected == 0 && selected != 0;
        self.selected = selected;
    }

    /// Report an SCK that is too fast, as a master begins a frame.
    fn clock_check(&self, cx: &mut BusCx) {
        let time = cx.time();
        let clock = cx.shared::<Shared>().clocks.function(Function::Flexcomm(self.number), time);
        let max_hz = self.limits().master_hz;
        if clock.is_some_and(|(rate, _)| rate.nominal_hz > max_hz * u64::from(self.div + 1)) {
            cx.report(too_fast(time, self.number));
        }
    }

    /// Report a master that is given work without a function clock.
    fn running_check(&self, cx: &mut BusCx) {
        if self.is_enabled() && self.is_master() && !is_clocked(self.number, cx) {
            cx.report(Finding::clock_stopped(cx.time(), self.name()));
        }
    }

    /// STAT.
    fn stat(&self) -> u32 {
        self.flags
            | if self.stalled { STALLED } else { 0 }
            | if self.is_idle() { MSTIDLE } else { 0 }
    }

    /// Whether "the transmit holding register is empty and the transmitter is
    /// not in the process of sending data" (table 657).
    fn is_idle(&self) -> bool {
        let waits = self.is_enabled() && self.is_master() && !self.fifos.tx.is_empty();
        !(self.busy || waits)
    }

    /// INTSTAT.
    fn intstat(&self) -> u32 {
        self.stat() & self.intenset
    }

    pub fn is_requesting(&self) -> bool {
        self.fifos.pending(self.intstat() != 0) != 0
    }

    /// Whether it requests a transfer of the DMA to receive, and to transmit.
    pub fn dma_requests(&self) -> (bool, bool) {
        self.fifos.dma_requests()
    }

    pub fn narrow_read(&mut self, offset: u32, size: Size, cx: &mut BusCx) -> Result<u32, Refused> {
        self.fifos.narrow_read(offset, size, cx)
    }

    pub fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CFG => Ok(self.cfg),
            DLY => Ok(self.dly),
            STAT => Ok(self.stat()),
            INTENSET => Ok(self.intenset),
            DIV => Ok(self.div),
            INTSTAT => {
                // "Reading the register clears the bits."
                let value = self.intstat();
                self.flags &= !(value & (SSA | SSD));
                Ok(value)
            }
            INTENCLR => Err(Refused::Unmodelled("a read of a register that is only written")),
            _ => self.fifos.read(offset, self.intstat() != 0, cx),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            CFG => return self.configure(value, cx),
            DLY | DIV => {
                check(value, 0xFFFF, &[])?;
                let in_transfer = self.is_master() && self.selected != 0;
                let register = if offset == DLY { &mut self.dly } else { &mut self.div };
                if *register != value && in_transfer {
                    return Err(Refused::Unmodelled("another DLY or DIV of an SPI in a transfer"));
                }
                *register = value;
            }
            STAT => {
                self.flags &= !(value & (SSA | SSD));
                // It "is cleared when the transmitter becomes idle", which it
                // is outside of a transfer.
                if self.is_master() && self.selected != 0 {
                    self.flags |= value & ENDTRANSFER;
                }
            }
            INTENSET => {
                check(value, INTERRUPTS, &[])?;
                self.intenset |= value;
            }
            INTENCLR => {
                check(value, INTERRUPTS, &[])?;
                self.intenset &= !value;
            }
            INTSTAT => {
                return Err(Refused::Unmodelled("a write to a register that is only read"));
            }
            FIFOWR => {
                // "This bit can only be set by writing to the upper 16 bits
                // only of FIFOWR".
                if value & TXIGNORE != 0 {
                    return Err(Refused::Unmodelled(
                        "TXIGNORE of an SPI in a write that is not of the upper half of FIFOWR",
                    ));
                }
                self.control_set(value & !0xFFFF)?;
                return self.send(value & 0xFFFF, cx);
            }
            _ => return self.fifos.write(offset, value),
        }
        Ok(())
    }

    /// Write less than a word, which only FIFOWR takes: data alone, or control
    /// bits alone (section 34.6.15).
    pub fn narrow_write(
        &mut self,
        offset: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        match (offset, size) {
            (FIFOWR, _) => self.send(value, cx),
            (CONTROL, Size::Half) => self.control_set(value << 16),
            _ => Err(Refused::Unmodelled("a write of less than a word")),
        }
    }

    /// Have the control bits be `control`, unless that is 0, which "will not
    /// modify the control settings".
    fn control_set(&mut self, control: u32) -> Result<(), Refused> {
        if control == 0 {
            return Ok(());
        }
        check(control, CONTROL_BITS, &[])?;
        if length(control) < 4 {
            return Err(Refused::Unmodelled("a reserved LEN of an SPI, below 4 bits"));
        }
        self.control = Some(control);
        Ok(())
    }

    /// Put `data` in the transmit FIFO, with the control bits.
    fn send(&mut self, data: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let Some(control) = self.control else {
            return Err(Refused::Unmodelled("data for an SPI before any control bits (FIFOWR)"));
        };
        self.fifos.send(Entry { data, control })?;
        self.running_check(cx);
        Ok(())
    }

    /// Have CFG be `value`.
    fn configure(&mut self, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        check(value, CFG_BITS, &[])?;
        let changes = value ^ self.cfg;
        if self.is_enabled() && changes & ENABLE == 0 && changes != 0 && self.selected != 0 {
            return Err(Refused::Unmodelled("another CFG of an SPI in a transfer"));
        }
        self.cfg = value;
        if changes != 0 {
            // "The internal state machine and counters are reset."
            (self.busy, self.stalled, self.clocked) = (false, false, false);
            (self.selected, self.first, self.data) = (0, false, Drive::Unknown);
            self.flags &= !ENDTRANSFER;
            self.epoch += 1;
            self.lines_drive(cx);
            if !self.fifos.tx.is_empty() {
                self.running_check(cx);
            }
        }
        Ok(())
    }
}

/// The finding for a clock that the SPI `number` is not made for.
fn too_fast(time: Time, number: usize) -> Finding<()> {
    let by = match number {
        HIGH_SPEED => "the clock of the high-speed SPI",
        _ => "the clock of an SPI",
    };
    Finding { kind: FindingKind::SpeedGrade, net: None, time, by, component: () }
}

type SpiCx = Cx<Bus<Flexcomm>>;

/// Send and receive for as long as the SPI is enabled.
pub(crate) async fn run(cx: &SpiCx) {
    let done = match spi(cx, |spi, _| spi.is_master()) {
        true => master(cx).await,
        false => slave(cx).await,
    };
    if let Err(what) = done {
        cx.fault(PeripheralFault::Unmodelled { what });
        pending::<()>().await;
    }
}

/// Use the SPI, and what a register access gets.
fn spi<T>(cx: &SpiCx, access: impl for<'b> FnOnce(&mut Spi, &mut BusCx<'b>) -> T) -> T {
    cx.access(|bus, cx| access(&mut bus.block.spi, cx))
}

/// Change the SPI's state, and drive its lines by it.
fn change(cx: &SpiCx, change: impl FnOnce(&mut Spi)) {
    spi(cx, |spi, cx| {
        change(spi);
        spi.lines_drive(cx);
    });
}

/// Read `net`, which carries the line `line`, as it is captured now.
///
/// A level that is not clear is a finding, and reads as 0. So is one that
/// changed too late.
fn capture(cx: &SpiCx, net: NetId, line: usize) -> u32 {
    spi(cx, |spi, cx| {
        let time = cx.time();
        let (since, level) = cx.nets.stretch_at(net, time);
        match level {
            // No pin has the line.
            Level::Floating => {
                if let Some(finding) = Finding::unclear_input(level, net, time, spi.name()) {
                    cx.report(finding);
                }
            }
            Level::High | Level::Low if since > Time::ZERO && since + spi.limits().setup > time => {
                cx.report(Finding::setup_time(net, time, "tDS, the data of an SPI to SCK"));
            }
            Level::High | Level::Low => {}
            _ => line_doubt(cx, LineId::flexcomm(spi.number, line), spi.name()),
        }
        u32::from(level == Level::High)
    })
}

/// Have a master go on at the tick `at`, or stall until `may` lets it. The tick
/// at which it goes on.
async fn stall(cx: &SpiCx, at: u64, may: impl Fn(&Spi) -> bool) -> u64 {
    cx.until(at).await;
    if !cx.regs(|bus| may(&bus.block.spi)) {
        cx.regs(|bus| bus.block.spi.stalled = true);
        wait(cx, may).await;
        cx.regs(|bus| bus.block.spi.stalled = false);
    }
    cx.now()
}

/// Wait for `may` to be so, and then for the next tick.
async fn wait(cx: &SpiCx, may: impl Fn(&Spi) -> bool) {
    while !cx.regs(|bus| may(&bus.block.spi)) {
        cx.written().await;
    }
    cx.until(spi(cx, |_, cx| cx.next_edge())).await;
}

/// Do the transfers of a master.
async fn master(cx: &SpiCx) -> Result<(), &'static str> {
    loop {
        wait(cx, |spi| !spi.fifos.tx.is_empty()).await;
        let end = transfer(cx).await?;
        cx.until(end).await;
        spi(cx, |spi, _| {
            spi.busy = false;
            spi.flags &= !ENDTRANSFER;
        });
    }
}

/// Whether a master has another frame to send, or is told that there is none.
fn goes_on(spi: &Spi) -> bool {
    !spi.fifos.tx.is_empty() || spi.flags & ENDTRANSFER != 0
}

/// Do a transfer, from the assertion of a select to its release. The tick from
/// which on there can be another.
async fn transfer(cx: &SpiCx) -> Result<u64, &'static str> {
    // The FIFO may have been emptied meanwhile.
    let Some(mut entry) = cx.regs(|bus| bus.block.spi.fifos.tx.pop_front()) else {
        return Ok(cx.now());
    };
    let selected = selects(entry.control);
    if selected == 0 {
        return Err("a frame of an SPI master that asserts no slave select");
    }
    let cpha = cx.regs(|bus| bus.block.spi.cfg & CPHA != 0);
    let (half, pre) = cx.regs(|bus| (bus.block.spi.half(), bus.block.spi.delay(PRE_DELAY_AT)));
    change(cx, |spi| {
        spi.busy = true;
        spi.select(selected);
    });
    let mut edge = cx.now() + 2 * half + pre;
    let release = loop {
        if entry.control & TXIGNORE != 0 {
            return Err("TXIGNORE of an SPI master");
        }
        if selects(entry.control) != selected {
            return Err("another slave select of an SPI master without EOT before it");
        }
        let last = frame_send(cx, entry, edge, half).await?;
        let ends = entry.control & EOT != 0;
        if !ends && !cx.regs(|bus| goes_on(&bus.block.spi)) {
            // With CPHA 1 the frame is complete, and this is no stall.
            cx.regs(|bus| bus.block.spi.busy = false);
            wait(cx, goes_on).await;
            cx.regs(|bus| bus.block.spi.busy = true);
        }
        // "As if the EOT flag had been set prior to the last transmission",
        // with "any specified FRAME_DELAY" (table 657).
        let forced = cx.regs(|bus| bus.block.spi.flags & ENDTRANSFER != 0);
        let delay = match entry.control & EOF != 0 || forced {
            true => cx.regs(|bus| bus.block.spi.delay(FRAME_DELAY_AT)),
            false => 0,
        };
        let next = cx.now().max(last + half) + delay;
        let following = match ends || forced {
            true => None,
            false => cx.regs(|bus| bus.block.spi.fifos.tx.pop_front()),
        };
        let Some(following) = following else {
            if !cpha {
                change(cx, |spi| spi.data = Drive::Unknown);
            }
            break next + cx.regs(|bus| bus.block.spi.delay(POST_DELAY_AT));
        };
        (entry, edge) = (following, next);
    };
    cx.until(release).await;
    change(cx, |spi| {
        spi.select(0);
        spi.data = Drive::Unknown;
    });
    Ok(release + 2 * half + cx.regs(|bus| bus.block.spi.delay(TRANSFER_DELAY_AT)))
}

/// Send the frame of `entry`, with the first edge of SCK at the tick `edge` and
/// a `half` between two. The tick of the last.
async fn frame_send(
    cx: &SpiCx,
    entry: Entry,
    mut edge: u64,
    half: u64,
) -> Result<u64, &'static str> {
    let Entry { data, control } = entry;
    let count = length(control);
    let ignores = control & RXIGNORE != 0;
    let has_room = |spi: &Spi| ignores || !spi.fifos.is_rx_full();
    let (cpha, net) = spi(cx, |spi, cx| {
        spi.clock_check(cx);
        let net = match spi.cfg & LOOP {
            0 => spi.lines[MISO].input.0,
            _ => spi.lines[MOSI].out.0,
        };
        (spi.cfg & CPHA != 0, net)
    });
    if !cpha {
        change(cx, |spi| spi.data = spi.bit(data, 0, count));
    }
    let mut bits = 0;
    let mut bit_take = |is_last: bool| {
        if ignores {
            return Ok(());
        }
        bits = bits << 1 | capture(cx, net, MISO);
        let received = |spi: &mut Spi| spi.received(spi.data_of(bits, count), control);
        if is_last { cx.regs(|bus| received(&mut bus.block.spi)) } else { Ok(()) }
    };
    for n in 0..count {
        let is_last = n + 1 == count;
        let leading = stall(cx, edge, |spi| cpha || !is_last || has_room(spi)).await;
        if !cpha {
            bit_take(is_last)?;
        }
        change(cx, |spi| {
            spi.clocked = true;
            if cpha {
                spi.data = spi.bit(data, n, count);
            }
        });
        let may = |spi: &Spi| match cpha {
            _ if !is_last => true,
            true => has_room(spi),
            false => control & EOT != 0 || goes_on(spi),
        };
        let trailing = stall(cx, leading + half, may).await;
        if cpha {
            bit_take(is_last)?;
        }
        change(cx, |spi| {
            spi.clocked = false;
            if !cpha && !is_last {
                spi.data = spi.bit(data, n + 1, count);
            }
        });
        edge = trailing + half;
    }
    if ignores {
        cx.regs(|bus| bus.block.spi.first = false);
    }
    Ok(edge - half)
}

/// A frame that a slave takes part in.
#[derive(Clone, Copy)]
struct Frame {
    control: u32,
    /// What it sends, or None if it has nothing.
    data: Option<u32>,
    /// The bits that were captured, and how many they are.
    bits: u32,
    count: u32,
}

/// A slave.
struct Slave<'a> {
    cx: &'a SpiCx,
    nets: [NetId; LINES.len()],
    cpha: bool,
    /// The level that SCK rests at.
    rest: Level,
    /// SCK is not at rest.
    clocked: bool,
    /// SCK has no clear level while the slave is selected.
    unclear: bool,
    frame: Option<Frame>,
    /// The control bits of the last entry of the transmit FIFO.
    control: Option<u32>,
    /// When the last frame had its last leading edge.
    leading: Option<Time>,
}

/// Take part in the transfers of a master.
async fn slave(cx: &SpiCx) -> Result<(), &'static str> {
    let mut slave = spi(cx, |spi, _| Slave {
        cx,
        nets: spi.lines.map(|line| line.input.0),
        cpha: spi.cfg & CPHA != 0,
        rest: if spi.cfg & CPOL != 0 { Level::High } else { Level::Low },
        clocked: false,
        unclear: false,
        frame: None,
        control: None,
        leading: None,
    });
    let mut levels = [Level::Floating; LINES.len()];
    loop {
        levels[SCK] = cx.level(slave.nets[SCK]);
        for line in SSEL0..LINES.len() {
            let level = cx.level(slave.nets[line]);
            let changed = std::mem::replace(&mut levels[line], level) != level;
            if changed && level == Level::Unknown {
                slave.doubt(line);
            }
        }
        slave.selects_follow(&levels)?;
        slave.clock_follow(levels[SCK])?;
        // Data that comes late is still in time before the first edge.
        if slave.frame.is_none() && !slave.cpha && cx.regs(|bus| bus.block.spi.selected != 0) {
            slave.next_show();
        }
        let ssel = |n: usize| cx.changed(slave.nets[SSEL0 + n]);
        let sck = cx.changed(slave.nets[SCK]);
        first([sck, ssel(0), ssel(1), ssel(2), ssel(3), cx.written()]).await;
    }
}

impl Slave<'_> {
    /// Report what is unclear about the pin of `line`.
    fn doubt(&self, line: usize) {
        spi(self.cx, |spi, cx| line_doubt(cx, LineId::flexcomm(spi.number, line), spi.name()));
    }

    /// Be selected or not, as `levels` say.
    fn selects_follow(&mut self, levels: &[Level; LINES.len()]) -> Result<(), &'static str> {
        let (before, spol) =
            self.cx.regs(|bus| (bus.block.spi.selected, bus.block.spi.cfg >> SPOL_AT));
        let selected = (0..4)
            .filter(|n| {
                let active = if spol >> n & 1 != 0 { Level::High } else { Level::Low };
                levels[SSEL0 + n] == active
            })
            .fold(0, |selects, n| selects | 1 << n);
        if selected == before {
            return Ok(());
        }
        if before == 0 {
            self.clocked = false;
            if !matches!(levels[SCK], Level::Floating | Level::Unknown) && levels[SCK] != self.rest
            {
                return Err("an SPI slave that is selected while SCK is not at rest (CPOL)");
            }
        }
        if selected == 0 {
            if let Some(frame) = self.frame.take()
                && frame.count < length(frame.control)
            {
                return Err("a slave select of an SPI slave that ends within a frame");
            }
            self.leading = None;
        }
        change(self.cx, |spi| {
            spi.select(selected);
            if before == 0 {
                spi.data = Drive::Unknown;
            }
        });
        Ok(())
    }

    /// Take in an edge of SCK, if `level` is one while the slave is selected.
    fn clock_follow(&mut self, level: Level) -> Result<(), &'static str> {
        let is_clear = matches!(level, Level::High | Level::Low);
        let clocked = level != self.rest;
        let is_selected = self.cx.regs(|bus| bus.block.spi.selected != 0);
        let is_unclear = is_selected && level == Level::Unknown;
        if is_unclear && !self.unclear {
            self.doubt(SCK);
        }
        self.unclear = is_unclear;
        if !is_selected || !is_clear || clocked == self.clocked {
            return Ok(());
        }
        self.clocked = clocked;
        let mut frame = match self.frame {
            Some(frame) => frame,
            None => self.begin()?,
        };
        if clocked {
            self.speed_check(&frame);
        }
        if clocked == self.cpha {
            // An edge that shifts. With CPHA 0 the last one of a frame has the
            // first bit of the next.
            self.frame = Some(frame).filter(|frame| frame.count < length(frame.control));
            if self.frame.is_some() {
                self.show(frame.control, frame.data, frame.count);
            }
            return Ok(());
        }
        if frame.control & RXIGNORE == 0 {
            frame.bits = frame.bits << 1 | capture(self.cx, self.nets[MOSI], MOSI);
        }
        frame.count += 1;
        let is_last = frame.count == length(frame.control);
        self.frame = if is_last && self.cpha { None } else { Some(frame) };
        match is_last {
            true => self.cx.regs(|bus| {
                let spi = &mut bus.block.spi;
                spi.received(spi.data_of(frame.bits, frame.count), frame.control)
            }),
            false => Ok(()),
        }
    }

    /// Take the next frame out of the transmit FIFO, or do without.
    fn begin(&mut self) -> Result<Frame, &'static str> {
        let entry = self.cx.regs(|bus| bus.block.spi.fifos.tx.pop_front());
        self.control = entry.map(|entry| entry.control).or(self.control);
        let control = self.control.ok_or("a frame for an SPI slave without control bits")?;
        let data = match entry {
            // "When configured with TXIGNORE = 1, the slave will set the data
            // to always 0."
            _ if control & TXIGNORE != 0 => Some(0),
            Some(entry) => Some(entry.data),
            None => {
                self.cx.regs(|bus| bus.block.spi.fifos.underrun());
                None
            }
        };
        Ok(Frame { control, data, bits: 0, count: 0 })
    }

    /// Have MISO be the bit `n` of `data`, for a frame with `control`.
    fn show(&self, control: u32, data: Option<u32>, n: u32) {
        change(self.cx, |spi| {
            let bit = data.map(|data| spi.bit(data, n, length(control)));
            spi.data = bit.unwrap_or(Drive::Unknown);
        });
    }

    /// Have MISO be the first bit of the frame that comes next.
    fn next_show(&self) {
        let entry = self.cx.regs(|bus| bus.block.spi.fifos.tx.front().copied());
        let control = entry.map(|entry| entry.control).or(self.control).unwrap_or(0);
        let data = if control & TXIGNORE != 0 { Some(0) } else { entry.map(|entry| entry.data) };
        self.show(control, data, 0);
    }

    /// Report a master that is faster than the slave, at a leading edge.
    fn speed_check(&mut self, frame: &Frame) {
        let net = self.nets[SCK];
        let before = self.leading;
        let time = spi(self.cx, |spi, cx| {
            let time = cx.time();
            let max_hz = match frame.control & TXIGNORE {
                0 => spi.limits().transmit_hz,
                _ => spi.limits().receive_hz,
            };
            let period = Time::from_ps(1_000_000_000_000 / max_hz);
            if before.is_some_and(|before| time < before + period) {
                cx.report(Finding::clock_frequency(net, time, "the SCK of an SPI slave"));
            }
            time
        });
        self.leading = Some(time);
    }
}
