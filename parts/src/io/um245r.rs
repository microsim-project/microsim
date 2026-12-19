//! The UM245R: a module with an FT245R, a USB to parallel FIFO interface,
//! on a 24-pin DIP.
//!
//! Written from FTDI's UM245R datasheet, FT_000202 version 1.05, and its
//! FT245R datasheet, FT_000052 version 2.15, by section. The module's
//! datasheet repeats the chip's timing (its section 4.4 and 4.5).
//!
//! The board side is modelled: D0 to D7, RD#, WR, RXF# and TXE#. The USB
//! side is the bench's: [`Usb::send`] gives the board bytes, as the USB
//! host would, and [`Usb::received`] takes the bytes the board wrote. USB
//! itself is not modelled: it is taken to be configured from power-up,
//! bytes the host sends are there at once, and the host takes the bytes
//! the board writes at once, so the transmit buffer never fills. The bytes
//! the host sends wait in the host until the board reads them, however
//! many there are. RST# is taken to be left unconnected, which the module's
//! datasheet allows (section 4.2), and PWE# and the module's supply pins
//! are not modelled.
//!
//! # Reads
//!
//! While RXF# is low, there is a byte to read (FT245R section 3.2). RD#
//! falling fetches it, and the outputs drive it while RD# is low (figure
//! 3.3, table 3.9):
//!
//! - The outputs drive from RD# falling, at levels nobody knows until T3, at
//!   most 50 ns, has passed, and then show the byte.
//! - When RD# rises, the outputs are at levels nobody knows, and float 25 ns
//!   later. T4, how long the byte holds, is at least 0, and the datasheets give
//!   no time by which the outputs float: 25 ns is the model's.
//! - RXF# is at a level nobody knows for T5, at most 25 ns, after RD# rises,
//!   then high for T6, 80 ns, the least the datasheet gives. It then goes low
//!   if there is another byte.
//!
//! RD# falling while RXF# is not low is a
//! [`Busy`](microsim_core::FindingKind::Busy) finding: "When high, do not
//! read data from the FIFO." RD# low from power-up fetches nothing, and the
//! outputs drive levels nobody knows. So they do while RD# is at a level
//! nobody knows.
//!
//! # Writes
//!
//! A write is a strobe on WR, high then low, while TXE# is low: the byte on
//! D0 to D7 is written when WR falls (FT245R section 3.2, figure 3.4,
//! table 3.10). TXE# is then at a level nobody knows for T11, at most
//! 25 ns, and high for T12, 80 ns, the least the datasheet gives, before it
//! goes low again. T11's minimum is 5 ns in the FT245R's datasheet and 0 in
//! the module's, so the model takes 0. WR falling while TXE# is not low is
//! a [`Busy`](microsim_core::FindingKind::Busy) finding, and the byte is
//! not written. WR high from power-up is no strobe, so WR falling then
//! writes nothing.
//!
//! What reads and writes ask of RD#, WR and the data (tables 3.9 and 3.10)
//! is checked, and what misses it is reported as a
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) finding:
//! T1, T2, T7, T8 and T9. T10, the data held after WR falls, is 0, so it
//! cannot be missed. Data that floats or is at a level nobody knows when WR
//! writes it is a finding. So is RD# at a level nobody knows while RXF# is
//! low, or WR while TXE# is low, as either may hide an edge that fetches or
//! writes a byte. Until RD# and WR have had a plain level, from power-up,
//! they are not findings, as nothing on a board has settled yet.
//!
//! D0 to D7, RD# and WR are pulled up to VCCIO by 200 kΩ inside the chip
//! (FT245R table 3.4, note 3).

use std::collections::VecDeque;

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, NetId, Resistances};
use microsim_core::sim::task::Wait;
use microsim_core::sim::{Builder, Signal, Sim, State, TaskCx, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the module's pins are on, by the names of the UM245R's table
/// 4.1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// DB0 to DB7, DB0 the least significant.
    pub data: [NetId; 8],
    /// RD#, read strobe, active low.
    pub rd: NetId,
    /// WR, write strobe, active high.
    pub wr: NetId,
    /// TXE#, low while a byte can be written.
    pub txe: NetId,
    /// RXF#, low while there is a byte to read.
    pub rxf: NetId,
}

/// The times of reads and writes, from the FT245R's tables 3.9 and 3.10,
/// and what the module asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// T3, RD# active to valid data, at most.
    pub rd_to_data: Time,
    /// From RD# inactive to the outputs floating: the model's, as the
    /// datasheets give none.
    pub rd_to_float: Time,
    /// T5, RD# inactive to RXF#, at most.
    pub rd_to_rxf: Time,
    /// T6, RXF# inactive after a read, at least.
    pub rxf_high: Time,
    /// T11, WR inactive to TXE#, at most.
    pub wr_to_txe: Time,
    /// T12, TXE# inactive after a write, at least.
    pub txe_high: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// What reads and writes ask of the inputs, from the FT245R's tables 3.9
/// and 3.10.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// T1, RD# active pulse width.
    pub rd_low: Time,
    /// T2, RD# to RD# pre-charge time: 50 ns plus T6.
    pub rd_high: Time,
    /// T7, WR active pulse width.
    pub wr_high: Time,
    /// T8, WR to WR pre-charge time.
    pub wr_low: Time,
    /// T9, valid data setup to WR falling edge.
    pub data_before_wr: Time,
}

impl Requirements {
    /// The UM245R's, which are the FT245R's.
    pub const UM245R: Requirements = Requirements {
        rd_low: Time::from_ns(50),
        rd_high: Time::from_ns(130),
        wr_high: Time::from_ns(50),
        wr_low: Time::from_ns(50),
        data_before_wr: Time::from_ns(20),
    };
}

impl Timing {
    /// The UM245R's.
    pub const UM245R: Timing = Timing {
        rd_to_data: Time::from_ns(50),
        rd_to_float: Time::from_ns(25),
        rd_to_rxf: Time::from_ns(25),
        rxf_high: Time::from_ns(80),
        wr_to_txe: Time::from_ns(25),
        txe_high: Time::from_ns(80),
        requirements: Requirements::UM245R,
    };
}

/// What findings name the data pins by.
const DATA: [&str; 8] = ["DB0", "DB1", "DB2", "DB3", "DB4", "DB5", "DB6", "DB7"];

/// The bytes between the board and the USB host.
#[derive(Debug, Default)]
struct Fifo {
    /// Sent by the host, for the board to read.
    to_board: VecDeque<u8>,
    /// Written by the board, for the host to take.
    from_board: Vec<u8>,
}

/// The USB side of a UM245R on the board: the bench, as the USB host.
#[derive(Clone, Debug)]
pub struct Usb {
    fifo: State<Fifo>,
    sent: Signal,
}

impl Usb {
    /// Send `bytes` to the board, as the USB host. RXF# goes low at once if
    /// the board is not reading.
    pub fn send(&self, sim: &mut Sim, bytes: &[u8]) {
        sim.with_state(&self.fifo, |fifo| fifo.to_board.extend(bytes));
        sim.raise(self.sent);
    }

    /// Take the bytes the board has written since the last call, in order.
    pub fn received(&self, sim: &mut Sim) -> Vec<u8> {
        sim.with_state(&self.fifo, |fifo| std::mem::take(&mut fifo.from_board))
    }
}

/// A read while RD# is low: when RD# fell, and the byte it fetched, if any.
#[derive(Clone, Copy, Debug)]
struct Read {
    fell: Time,
    byte: Option<u8>,
}

/// Put a UM245R on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) -> Usb {
    let fifo = sim.state(Fifo::default());
    let sent = sim.signal();
    for net in pins.data.into_iter().chain([pins.rd, pins.wr]) {
        let pull_up = sim.add_driver(net, RESISTANCES);
        sim.drive(pull_up, Drive::PullUp);
    }
    let mut module = Um245r {
        data: std::array::from_fn(|bit| In::new(sim, pins.data[bit]).named(DATA[bit])),
        outputs: (0..8)
            .map(|bit| {
                Out::delayed(sim, pins.data[bit], Time::ZERO, RESISTANCES).push_pull(sim, DATA[bit])
            })
            .collect(),
        rd: In::new(sim, pins.rd).named("RD#"),
        wr: In::new(sim, pins.wr).named("WR"),
        rxf: Out::delayed(sim, pins.rxf, Time::ZERO, RESISTANCES).push_pull(sim, "RXF#"),
        txe: Out::delayed(sim, pins.txe, Time::ZERO, RESISTANCES).push_pull(sim, "TXE#"),
        timing,
        fifo: fifo.clone(),
        sent,
        waiting: false,
        read: None,
        rd_rose: None,
        wr_rose: None,
        wr_fell: None,
        levels: None,
        rd_clear: None,
        wr_clear: None,
    };
    sim.spawn(move |cx| async move {
        loop {
            module.step(cx);
            first(module.waits(cx)).await;
        }
    });
    Usb { fifo, sent }
}

/// A UM245R on the board: its pins, its FIFOs and what its task has seen of
/// RD# and WR.
struct Um245r {
    data: [In; 8],
    outputs: Vec<Out>,
    rd: In,
    wr: In,
    rxf: Out,
    txe: Out,
    timing: Timing,
    fifo: State<Fifo>,
    sent: Signal,
    /// Whether the host had a byte waiting at the start of this instant.
    waiting: bool,
    read: Option<Read>,
    rd_rose: Option<Time>,
    wr_rose: Option<Time>,
    wr_fell: Option<Time>,
    /// The levels of RD# and WR when last looked at.
    levels: Option<(Option<bool>, Option<bool>)>,
    /// The last plain level of RD#, `None` until it has had one.
    rd_clear: Option<bool>,
    /// The last plain level of WR, `None` until it has had one.
    wr_clear: Option<bool>,
}

impl Um245r {
    /// How RXF# is driven at `at`.
    fn rxf_at(&self, at: Time) -> Drive {
        let timing = self.timing;
        match (self.read, self.rd_rose) {
            (Some(Read { byte: Some(_), .. }), _) => Drive::Low,
            (_, Some(rose)) if at < rose + timing.rd_to_rxf => Drive::Unknown,
            (_, Some(rose)) if at < rose + timing.rd_to_rxf + timing.rxf_high => Drive::High,
            _ if self.waiting => Drive::Low,
            _ => Drive::High,
        }
    }

    /// How TXE# is driven at `at`.
    fn txe_at(&self, at: Time) -> Drive {
        let timing = self.timing;
        match self.wr_fell {
            Some(fell) if at < fell + timing.wr_to_txe => Drive::Unknown,
            Some(fell) if at < fell + timing.wr_to_txe + timing.txe_high => Drive::High,
            _ => Drive::Low,
        }
    }

    /// Act on RD# and WR as they are now, and drive the outputs.
    fn step(&mut self, cx: TaskCx) {
        self.waiting = self.fifo.get(|fifo| !fifo.to_board.is_empty());
        let (rd_is, wr_is) = (self.rd.bit(), self.wr.bit());
        let (rd_changed, wr_changed) = match self.levels {
            Some((rd_was, wr_was)) => (rd_is != rd_was, wr_is != wr_was),
            None => (true, true),
        };
        self.levels = Some((rd_is, wr_is));
        if rd_changed {
            self.rd_changed(cx, rd_is);
        }
        if wr_changed {
            self.wr_changed(cx, wr_is);
        }
        self.drive_outputs(cx.now(), rd_is);
    }

    /// RD#: a fetch when it falls, the end of the read when it rises.
    fn rd_changed(&mut self, cx: TaskCx, rd_is: Option<bool>) {
        let (at, required) = (cx.now(), self.timing.requirements);
        match (self.rd_clear, rd_is) {
            // An edge may hide in a level nobody knows, which matters only if
            // there is a byte to fetch.
            (Some(_), None) => {
                if self.rxf_at(at) == Drive::Low {
                    self.rd.sample();
                }
            }
            (Some(true), Some(false)) => {
                if let Some(rose) = self.rd_rose
                    && at - rose < required.rd_high
                {
                    let by = "T2, RD# to RD# pre-charge";
                    cx.report(Finding::pulse_duration(self.rd.net(), at, by));
                }
                let byte = if self.rxf_at(at) == Drive::Low {
                    self.fifo.with(|fifo| fifo.to_board.pop_front())
                } else {
                    cx.report(Finding::busy(at, "RD# while RXF# is high"));
                    None
                };
                self.read = Some(Read { fell: at, byte });
            }
            // Low from power-up: the outputs drive, with nothing fetched.
            (None, Some(false)) => self.read = Some(Read { fell: at, byte: None }),
            (Some(false), Some(true)) => {
                if let Some(done) = self.read.take()
                    && at - done.fell < required.rd_low
                {
                    let by = "T1, RD# active pulse width";
                    cx.report(Finding::pulse_duration(self.rd.net(), at, by));
                }
                self.rd_rose = Some(at);
            }
            _ => {}
        }
        self.rd_clear = rd_is.or(self.rd_clear);
    }

    /// WR: a strobe high, then low, writes the byte when it falls.
    fn wr_changed(&mut self, cx: TaskCx, wr_is: Option<bool>) {
        let (at, required) = (cx.now(), self.timing.requirements);
        match (self.wr_clear, wr_is) {
            // An edge may hide in a level nobody knows, which matters only if
            // a byte can be written.
            (Some(_), None) => {
                if self.txe_at(at) == Drive::Low {
                    self.wr.sample();
                }
            }
            (Some(false), Some(true)) => {
                if let Some(fell) = self.wr_fell
                    && at - fell < required.wr_low
                {
                    let by = "T8, WR to WR pre-charge";
                    cx.report(Finding::pulse_duration(self.wr.net(), at, by));
                }
                self.wr_rose = Some(at);
            }
            // High from power-up is no strobe.
            (Some(true), Some(false)) => {
                if let Some(rose) = self.wr_rose.take() {
                    self.write(cx, rose);
                }
            }
            _ => {}
        }
        self.wr_clear = wr_is.or(self.wr_clear);
    }

    /// Write the byte on D0 to D7 for the host, at the end of a strobe that
    /// rose at `rose`.
    fn write(&mut self, cx: TaskCx, rose: Time) {
        let (at, required) = (cx.now(), self.timing.requirements);
        if at - rose < required.wr_high {
            let by = "T7, WR active pulse width";
            cx.report(Finding::pulse_duration(self.wr.net(), at, by));
        }
        for input in self.data {
            if at - input.changed_at() < required.data_before_wr {
                let by = "T9, data before WR falls";
                cx.report(Finding::setup_time(input.net(), at, by));
            }
        }
        if self.txe_at(at) == Drive::Low {
            let byte = self
                .data
                .iter()
                .enumerate()
                .fold(0, |byte, (bit, input)| byte | u8::from(input.is_high()) << bit);
            self.fifo.with(|fifo| fifo.from_board.push(byte));
        } else {
            cx.report(Finding::busy(at, "WR while TXE# is high"));
        }
        self.wr_fell = Some(at);
    }

    /// Drive RXF#, TXE# and D0 to D7 as they are at `at`.
    fn drive_outputs(&mut self, at: Time, rd_is: Option<bool>) {
        let timing = self.timing;
        let (rxf, txe) = (self.rxf_at(at), self.txe_at(at));
        self.rxf.drive_after(rxf, Time::ZERO);
        self.txe.drive_after(txe, Time::ZERO);
        let drives = match (self.read, self.rd_rose) {
            _ if rd_is.is_none() => [Drive::Unknown; 8],
            (Some(Read { fell, .. }), _) if at < fell + timing.rd_to_data => [Drive::Unknown; 8],
            (Some(Read { byte, .. }), _) => {
                std::array::from_fn(|bit| drive(byte.map(|byte| byte >> bit & 1 != 0)))
            }
            (None, Some(rose)) if at < rose + timing.rd_to_float => [Drive::Unknown; 8],
            (None, _) => [Drive::HighZ; 8],
        };
        for (output, drive) in self.outputs.iter_mut().zip(drives) {
            output.drive_after(drive, Time::ZERO);
        }
    }

    /// What the task waits for: RD# or WR, a byte from the host, or the next
    /// change of an output.
    fn waits(&self, cx: TaskCx) -> Vec<Wait> {
        let (timing, at) = (self.timing, cx.now());
        let due = [
            self.read.map(|read| read.fell + timing.rd_to_data),
            self.rd_rose.map(|rose| rose + timing.rd_to_float),
            self.rd_rose.map(|rose| rose + timing.rd_to_rxf),
            self.rd_rose.map(|rose| rose + timing.rd_to_rxf + timing.rxf_high),
            self.wr_fell.map(|fell| fell + timing.wr_to_txe),
            self.wr_fell.map(|fell| fell + timing.wr_to_txe + timing.txe_high),
        ]
        .into_iter()
        .flatten()
        .filter(|&due| due > at)
        .min();
        let mut waits: Vec<Wait> = vec![self.rd.changed(), self.wr.changed(), self.sent.wait()];
        if let Some(due) = due {
            waits.push(cx.until(due));
        }
        waits
    }
}

/// The pins of the UM245R's 24-pin DIP: VCC on 15 and 21, GND on 7 and 24.
/// The model does not use VIO on 4, PWE# on 11, SLD on 13, USB on 14, PU2
/// on 16, PU1 on 17, 3V3 on 19 and RST# on 20.
pub const PACKAGE: Package =
    Package { pins: 24, vcc: Some(15), gnd: Some(7), second_vcc: Some(21), second_gnd: Some(24) };

/// The nets of the module's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        data: [1, 5, 3, 10, 2, 8, 9, 6].map(&pin),
        rd: pin(12),
        wr: pin(18),
        txe: pin(22),
        rxf: pin(23),
    }
}

#[cfg(test)]
mod tests;
