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
//! many there are, also while the module has no power. PWE# is low while it
//! has, as it is when the module is configured. RST# can be left unconnected
//! or be high (section 4.2). A low on it, which resets the module, stops the
//! run.
//!
//! # Power
//!
//! The module is powered from VCC, and VIO is the supply of its interface,
//! whose levels it sets. VCC is 4.0 V to 5.25 V (table 6.2), which its clock
//! needs (table 6.12), though table 4.1 allows an external supply from 3.3 V.
//! The board has to supply it, also as the module would from the USB bus with
//! jumper J2 fitted: J1, J2, and USB, SLD, PU1 and PU2, which belong to the USB
//! side, are not modelled. 3V3 is the output of the regulator, at its typical
//! 3.3 V (FT245R table 5.2), which can supply VIO.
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
use std::future::pending;

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electrical, Level, NetId, Rails};
use microsim_core::sim::task::Wait;
use microsim_core::sim::{Builder, Signal, Sim, State, TaskCx, Time, first};
use microsim_core::units::Voltage;
use microsim_core::{ComponentFault, Finding};

use crate::bits::drive;
use crate::description::{Column, Description, Second, Supply};
use crate::output::{Loaded, Output, Voltages};

/// The outputs by VIO, from the FT245R's tables 5.3 to 5.6, at its standard
/// drive level, and the maximum current of its table 5.1. The tables' other
/// limits are left out: some have no drop at all.
const OUTPUT: Output = Output::new(&[
    Voltages::new(1_800, Loaded::volts(100, 180, 500), Loaded::volts(1_620, 1_320, 200)),
    Voltages::new(2_800, Loaded::volts(400, 500, 2_000), Loaded::volts(2_600, 2_100, 1_000)),
    Voltages::new(3_300, Loaded::volts(400, 500, 2_000), Loaded::volts(2_700, 2_200, 1_000)),
    Voltages::new(5_000, Loaded::volts(400, 600, 2_000), Loaded::volts(4_100, 3_200, 2_000)),
])
.at_most(24);

/// The pull-ups of the inputs, of 200 kΩ (FT245R table 3.4, note 3).
const PULL_UP: Electrical = Electrical { pull_up: 200_000.0, ..Electrical::PLACEHOLDER };

/// What the regulator drives 3V3 through. It holds its voltage under load.
const REGULATOR: Electrical = Electrical::PLACEHOLDER;

/// The voltage of 3V3, typically (FT245R table 5.2).
const REGULATED: f64 = 3.3;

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
    /// PWE#, low while the module is configured by USB.
    pub pwe: NetId,
    /// RST#, reset, active low.
    pub rst: NetId,
    /// 3V3, the regulator's output.
    pub regulated: NetId,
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
    let through = OUTPUT.of(sim);
    let fifo = sim.state(Fifo::default());
    let sent = sim.signal();
    let mut steady: Vec<_> = pins
        .data
        .into_iter()
        .chain([pins.rd, pins.wr])
        .map(|net| (sim.driver_add(net, PULL_UP), Drive::PullUp))
        .collect();
    let pwe = sim.driver_add(pins.pwe, &through);
    sim.push_pull(pwe, "PWE#");
    steady.push((pwe, Drive::Low));
    regulator(sim, pins.regulated);
    let module = Um245r {
        data: std::array::from_fn(|bit| In::new(sim, pins.data[bit]).named(DATA[bit])),
        outputs: (0..8)
            .map(|bit| {
                Out::delayed(sim, pins.data[bit], Time::ZERO, &through).push_pull(sim, DATA[bit])
            })
            .collect(),
        rd: In::new(sim, pins.rd).named("RD#"),
        wr: In::new(sim, pins.wr).named("WR"),
        rxf: Out::delayed(sim, pins.rxf, Time::ZERO, &through).push_pull(sim, "RXF#"),
        txe: Out::delayed(sim, pins.txe, Time::ZERO, &through).push_pull(sim, "TXE#"),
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
    sim.powered_spawn(move |cx| {
        let mut module = module.clone();
        for &(driver, drive) in &steady {
            cx.drive(driver, drive);
        }
        async move {
            loop {
                module.step(cx);
                first(module.waits(cx)).await;
            }
        }
    });
    let rst = pins.rst;
    sim.powered_spawn(move |cx| async move {
        loop {
            if cx.nets(|nets| nets.level(rst)) == Level::Low {
                cx.fault(ComponentFault::Unmodelled { what: "a reset of the UM245R by RST#" });
            }
            cx.changed(rst).await;
        }
    });
    Usb { fifo, sent }
}

/// Hold `net`, 3V3, at its voltage while the module has power.
///
/// Without power the output is pulled to 0 V, as the capacitor on it (table
/// 4.1, 3V3) discharges. The datasheets do not give how fast, so it is at once.
fn regulator(sim: &mut Builder, net: NetId) {
    let Rails { gnd, .. } = sim.rails(sim.component()).expect("a part is built on its rails");
    // What it drives high from: a net inside the module.
    let vcc = sim.net_add("UM245R 3V3");
    sim.source_add(vcc, gnd, REGULATED);
    let component = sim.component();
    let output = sim.nets_mut().driver_add_on(net, component, Rails { vcc, gnd }, REGULATOR);
    // From the start, so that a VIO that is on 3V3 is there with VCC.
    sim.drive(output, Drive::High);
    // This is not one of the tasks that end without power. It takes the output
    // up again after `Builder::power_from`, at the same instant.
    sim.spawn(move |cx| async move {
        loop {
            cx.while_powered(pending::<()>()).await;
            cx.drive(output, Drive::PullDown);
            cx.power_on().await;
            cx.drive(output, Drive::High);
        }
    });
}

/// A UM245R on the board: its pins, its FIFOs and what its task has seen of
/// RD# and WR.
#[derive(Clone)]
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
        self.outputs_drive(cx.now(), rd_is);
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
    fn outputs_drive(&mut self, at: Time, rd_is: Option<bool>) {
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

/// The UM245R, a module on a 24-pin DIP, with the pins of table 4.1.
///
/// The supplies are those of table 6.2. The times are those of the FT245R's
/// tables 3.9 and 3.10, but for T11, whose minimum is that of the module's
/// table 4.5.
pub static UM245R: Description = Description {
    names: &[("UM245R", "DIP-24")],
    pins: &[
        "DB0", "DB4", "DB2", "VIO", "DB1", "DB7", "GND", "DB5", "DB6", "DB3", "PWE", "RD", "SLD",
        "USB", "VCC", "PU2", "PU1", "WR", "3V3", "RST", "VCC", "TXE", "RXF", "GND",
    ],
    supply: Some(Supply {
        io: Some(Second { name: "VIO", range: Supply::vcc_to_gnd_between(1_800, 5_250).range }),
        ..Supply::vcc_to_gnd_between(4_000, 5_250)
    }),
    outputs: &[&OUTPUT],
    contents: None,
    documents: &[
        Document::new(
            "FT_000202",
            "1.05",
            "UM245R USB - parallel FIFO development module datasheet",
            "https://ftdichip.com/wp-content/uploads/2020/08/DS_UM245R.pdf",
        ),
        Document::new(
            "FT_000052",
            "2.15",
            "FT245R USB FIFO IC datasheet",
            "https://ftdichip.com/wp-content/uploads/2020/08/DS_FT245R.pdf",
        ),
    ],
    symbols: &[
        ("T3", "Delay from RD active to valid data"),
        ("T5", "Delay from RD inactive to RXF inactive"),
        ("T6", "Time that RXF stays inactive after a read"),
        ("T11", "Delay from WR inactive to TXE inactive"),
        ("T12", "Time that TXE stays inactive after a write"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4_000),
        parameters: Table {
            rows: &[
                Row::between("T3", Time::from_ns(20), Timing::UM245R.rd_to_data),
                Row::between("T5", Time::ZERO, Timing::UM245R.rd_to_rxf),
                Row::at_least("T6", Timing::UM245R.rxf_high),
                Row::between("T11", Time::ZERO, Timing::UM245R.wr_to_txe),
                Row::at_least("T12", Timing::UM245R.txe_high),
            ],
        },
        add: place,
    }],
};

/// Add a UM245R with the times of `parameters`, whose handle is the [`Usb`]
/// side.
fn place(
    sim: &mut Builder,
    pin: &dyn Fn(&str) -> NetId,
    parameters: &Parameters,
    _: &[u8],
) -> Option<Handle> {
    let rxf_high = parameters.time("T6", sim);
    let timing = Timing {
        rd_to_data: parameters.time("T3", sim),
        rd_to_rxf: parameters.time("T5", sim),
        rxf_high,
        wr_to_txe: parameters.time("T11", sim),
        txe_high: parameters.time("T12", sim),
        requirements: Requirements {
            // T2 is 50 ns more than T6.
            rd_high: Time::from_ns(50) + rxf_high,
            ..Requirements::UM245R
        },
        ..Timing::UM245R
    };
    let pins = Pins {
        data: DATA.map(pin),
        rd: pin("RD"),
        wr: pin("WR"),
        txe: pin("TXE"),
        rxf: pin("RXF"),
        pwe: pin("PWE"),
        rst: pin("RST"),
        regulated: pin("3V3"),
    };
    Some(Handle::new(add(sim, pins, timing)))
}

#[cfg(test)]
mod tests;
