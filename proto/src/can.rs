//! CAN 2.0 and CAN FD: what the controllers of chips and the nodes of a test
//! bench share to take part in the traffic of a bus.
//!
//! Written from Robert Bosch's CAN Specification 2.0 of September 1991, whose
//! part B has frames in the Standard Format and the Extended Format. The
//! sections cited are those of part B. CAN FD is from Bosch's CAN with Flexible
//! Data-Rate, version 1.0 of April 17th, 2012, whose sections are cited as
//! "CAN FD section 8", and its CRC field as ISO 11898-1:2015 has it from an
//! article by Bosch's Arthur Mutter in the CAN Newsletter 1/2015.
//!
//! # The bus
//!
//! A bus is either dominant, a 0, or recessive, a 1. It is dominant if any node
//! drives it so. Here it is one net that is low while dominant, and that a
//! pull-up, which is the board's to add, holds high while recessive. CANH and
//! CANL are not modelled.
//!
//! A controller has a push-pull TX and an RX, and is on the bus through a
//! [`transceiver`]. A node that has none, such as one of a test bench, is on it
//! with [`Connection::on_bus`].
//!
//! # A node
//!
//! [`Node`] sends and receives [`Frame`]s bit by bit. It arbitrates,
//! acknowledges, signals errors and overload, counts errors, and goes bus off
//! and recovers from it (sections 3, 7 and 8). Whose node it is, such as the
//! registers of a controller, is its [`Host`]: it offers the frame to send next
//! and hears of each [`Event`].
//!
//! A frame that lost arbitration or met an error is offered again as long as
//! the host does so. The bus then has it as soon as it is idle.
//!
//! # Bit timing
//!
//! The node counts the time quanta of [`BitTiming`] on a clock of its own. It
//! synchronises to the edges from recessive to dominant, hard while the bus is
//! idle, else by no more than the jump width (section 10). Nodes whose clocks
//! are too far apart, or whose bit rates differ, therefore get errors as on
//! hardware. These are part of the protocol, and not findings.
//!
//! # CAN FD
//!
//! A node takes part in CAN FD [`with_flexible`](Node::with_flexible). Its
//! frames have up to 64 bytes, and can have a data phase at a higher bit rate,
//! with bits of [`Flexible::data`]. A transmitter then checks its bits against
//! the bus within the shorter bit, unless it compensates the transceiver's
//! delay. In a frame that does not switch the rate, the data phase is as the
//! rest: the transmitter resynchronises, and does not compensate.
//!
//! # Inside a chip
//!
//! A [`Node`] runs as a task, or inside a chip as part of an `async`
//! peripheral: see [`Context`]. The peripheral has to be in an oscillator of
//! its own, whose clock is the one that [`Node::new`] takes. A controller that
//! is reset drops the node, and starts another with the counters that it keeps.
// TODO: measure on hardware: how a controller's input lags the bus by its
// synchroniser, and whether it takes three samples of a bit.

use std::collections::VecDeque;
use std::future::pending;
use std::pin::{Pin, pin};

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Clock, Time, first};

pub use self::flexible::{Compensation, CrcField, Flexible};
use self::frame::Bits;
pub use self::frame::{Fragment, Frame, Id};
use crate::Context;

mod flexible;
mod frame;

#[cfg(test)]
mod tests;

/// The electrical characteristics of the drivers.
// TODO: those of a transceiver on CANH and CANL, once nets have two wires.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// The bits of an error flag and an overload flag (sections 3.2.3 and 3.2.4).
const FLAG: u32 = 6;

/// The bits of an error delimiter and an overload delimiter (the same).
const DELIMITER: u32 = 8;

/// The bits of END OF FRAME (section 3.2.1).
const END_OF_FRAME: u32 = 7;

/// The bits of an intermission, and those that an error passive transmitter
/// waits after one (section 3.2.5).
const INTERMISSION: u32 = 3;
const SUSPEND_TRANSMISSION: u32 = 8;

/// The equal bits after which a stuff bit follows (section 6).
const STUFFED_AFTER: u32 = 5;

/// The recessive bits in a row that a node waits for before it takes part, and
/// how often one that is bus off does (section 8, rule 12).
const IDLE_BITS: u32 = 11;
const RECOVERY: u8 = 128;

/// The error count from which a node is error passive, and that from which it
/// is bus off (section 8, rules 9 and 10).
const PASSIVE: u16 = 128;
const BUS_OFF: u16 = 256;

/// The TX and RX of a controller.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// Low to have the bus dominant.
    pub tx: NetId,
    /// Low while the bus is dominant.
    pub rx: NetId,
}

/// The driver and the net that connect a node, for [`Node::new`].
///
/// A chip makes it as it is built, before its peripherals run.
#[derive(Clone, Copy, Debug)]
pub struct Connection {
    tx: DriverId,
    /// What it drives for a recessive bit.
    recessive: Drive,
    rx: NetId,
    by: &'static str,
}

impl Connection {
    /// Connect through the TX and RX of a controller, of which it drives TX
    /// push-pull, high from now on. `by` names the node in findings, such as "a
    /// CAN controller".
    pub fn new(sim: &mut Builder, pins: Pins, by: &'static str) -> Connection {
        let tx = sim.driver_add(pins.tx, ELECTRICAL);
        sim.push_pull(tx, by);
        sim.drive(tx, Drive::High);
        Connection { tx, recessive: Drive::High, rx: pins.rx, by }
    }

    /// Connect to the bus itself, as if through a transceiver without delays.
    pub fn on_bus(sim: &mut Builder, bus: NetId, by: &'static str) -> Connection {
        Connection { tx: sim.driver_add(bus, ELECTRICAL), recessive: Drive::HighZ, rx: bus, by }
    }

    /// Have the node send nothing, for when a [`Node`] was dropped while it
    /// did.
    pub fn release(&self, cx: &impl Context) {
        self.drive(cx, RECESSIVE);
    }

    /// Drive a recessive bit, which is `true`, or a dominant one, for a host
    /// that has changed [`Mode::forced`] and does not wait for the next bit.
    pub fn drive(&self, cx: &impl Context, bit: bool) {
        cx.drive(self.tx, if bit == DOMINANT { Drive::Low } else { self.recessive });
    }
}

/// Connect the controller on `pins` to `bus`, as a transceiver does. Each way
/// takes half of `loop_delay`, the time from TX to RX.
///
/// A TX that nothing drives leaves the bus recessive, as the pull-up of a
/// transceiver's TXD does.
pub fn transceiver(sim: &mut Builder, pins: Pins, bus: NetId, loop_delay: Time) {
    let delay = Time::from_ps(loop_delay.as_ps() / 2);
    let to_bus = sim.driver_add(bus, ELECTRICAL);
    let to_rx = sim.driver_add(pins.rx, ELECTRICAL);
    sim.push_pull(to_rx, "a CAN transceiver");
    sim.drive(to_rx, Drive::High);
    let ways = [(pins.tx, to_bus, Drive::HighZ), (bus, to_rx, Drive::High)];
    for (from, to, recessive) in ways {
        sim.spawn(move |cx| async move {
            // The level that is under way, and when it arrives.
            let mut under_way = Vec::new();
            let mut last = false;
            loop {
                let level = cx.level(from);
                if matches!(level, Level::Unknown | Level::Conflict) {
                    let by = "a CAN transceiver";
                    cx.report(Finding::unknown_input(from, cx.now(), by));
                }
                let dominant = level == Level::Low;
                if dominant != last {
                    under_way.push((cx.now() + delay, dominant));
                    last = dominant;
                }
                while let Some(&(at, dominant)) = under_way.first()
                    && at <= cx.now()
                {
                    cx.drive(to, if dominant { Drive::Low } else { recessive });
                    under_way.remove(0);
                }
                match under_way.first() {
                    Some(&(at, _)) => _ = first([cx.changed(from), cx.until(at)]).await,
                    None => cx.changed(from).await,
                }
            }
        });
    }
}

/// How a node divides its bits (section 10). A bit is a quantum that its edge
/// is expected in, then `before_sample` quanta to the sample point, then
/// `after_sample` quanta.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BitTiming {
    /// The cycles of the node's clock in a time quantum.
    pub prescaler: u32,
    /// The quanta of PROP_SEG and PHASE_SEG1.
    pub before_sample: u32,
    /// The quanta of PHASE_SEG2.
    pub after_sample: u32,
    /// The resynchronisation jump width, in quanta.
    pub jump_width: u32,
}

impl BitTiming {
    /// The time quanta of a bit.
    pub fn quanta(&self) -> u32 {
        1 + self.before_sample + self.after_sample
    }
}

/// What a node does besides taking part.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mode {
    /// Hear itself alone, and send nothing. No frame of its own lacks an
    /// acknowledgement then.
    pub internal: bool,
    /// The same, but it sends its frames, without regard for the bus.
    pub deaf: bool,
    /// Acknowledge what it sends.
    pub acknowledges_itself: bool,
    /// Neither acknowledge frames nor signal errors or overload.
    pub silent: bool,
    /// Drive this bit, recessive if it is `true`, whatever the node sends, as a
    /// controller's test mode does. The node goes on as if it drove its own.
    /// Once this is gone, it does from the next bit on.
    pub forced: Option<bool>,
}

impl Mode {
    fn hears_itself(self) -> bool {
        self.internal || self.deaf
    }
}

/// TRANSMIT ERROR COUNT and RECEIVE ERROR COUNT (section 8).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    /// A node with 256 or more is bus off.
    pub transmit: u16,
    /// 255 at most. In a node that is bus off, how often it has seen the 11
    /// recessive bits that it has to see 128 times to recover.
    pub receive: u8,
}

impl Counters {
    /// Whether a node with these is error passive (section 8, rule 9), or bus
    /// off.
    pub fn is_passive(&self) -> bool {
        self.transmit >= PASSIVE || u16::from(self.receive) >= PASSIVE
    }

    /// Whether a node with these is bus off (section 8, rule 10).
    pub fn is_bus_off(&self) -> bool {
        self.transmit >= BUS_OFF
    }
}

/// The types of error of section 7.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ErrorKind {
    /// The bus was not as the node drove it.
    Bit {
        /// The node drove a recessive bit.
        recessive: bool,
    },
    /// A sixth equal bit where a stuff bit has to be.
    Stuff,
    /// The CRC sequence is not that of the frame.
    Crc,
    /// A dominant bit where the frame has a recessive one by its form.
    Form,
    /// No node acknowledged the frame.
    Acknowledgement,
}

/// What a node tells its host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// A frame starts, which the node transmits, or which it receives.
    Started { transmits: bool },
    /// The node lost arbitration and now receives the frame. The first bit of
    /// the identifier is at 0.
    ArbitrationLost { position: u8 },
    /// A frame is valid for its receivers (section 5), and has been
    /// acknowledged.
    Received(Frame),
    /// The frame that the node sent is valid for its transmitter (section 5).
    Transmitted,
    /// The node found an error, and signals it next.
    Error { kind: ErrorKind, transmits: bool },
    /// The node has recovered from being bus off.
    Recovered,
}

/// Whose node it is.
pub trait Host: Send {
    /// The frame to send, if there is one. The node asks for it whenever it may
    /// start one, also when the last was not sent.
    fn frame(&mut self) -> Option<Frame>;

    /// Wait until [`Host::frame`] or [`Host::mode`] may answer otherwise.
    fn changed(&mut self) -> impl Future<Output = ()> + Send;

    /// What the node does besides taking part. It asks for each bit.
    fn mode(&self) -> Mode {
        Mode::default()
    }

    /// Whether the node signals errors with a flag and counts them. One that
    /// does not takes an error as a protocol exception: it sends nothing until
    /// the bus was recessive for 11 bits. The node asks at each error.
    fn signals_errors(&self) -> bool {
        true
    }

    /// Whether the node sends an overload frame where the protocol has one. One
    /// that does not waits as after an error that it does not signal.
    fn signals_overload(&self) -> bool {
        true
    }

    /// How many times a node that is bus off waits for 11 recessive bits before
    /// it takes part again. The specification has 128.
    fn recoveries(&self) -> u8 {
        RECOVERY
    }

    /// How many bits longer the node leaves the bus idle after a frame that it
    /// has transmitted, before it sends another.
    fn pause(&self) -> u32 {
        0
    }

    /// Hear of what has happened, as it does.
    fn event(&mut self, event: Event);

    /// Hear what arrived of a frame that the node was receiving when it met the
    /// error of the last [`Event::Error`].
    fn damaged(&mut self, fragment: Fragment) {
        let _ = fragment;
    }

    /// The frame under way has switched to the higher bit rate of CAN FD. It
    /// has it until the CRC delimiter, or an error.
    fn data_phase(&mut self) {}

    /// The node takes a frame with a recessive reserved bit after FDF as a
    /// protocol exception: see [`Flexible::has_exceptions`].
    fn exception(&mut self) {}

    /// The secondary sample point of the frame of CAN FD that the node sends is
    /// at `position`, in the quanta of [`Compensation`].
    fn compensated(&mut self, position: u32) {
        let _ = position;
    }

    /// The error counters have changed. With them the node may have become
    /// error passive or bus off, or ended being so.
    fn counted(&mut self, counters: Counters) {
        let _ = counters;
    }
}

/// What a node does after a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Next {
    Interframe,
    Overload,
    /// Signal an error of which the host has heard, with whether the node was
    /// error passive before it, and with a TRANSMIT ERROR COUNT that is to go
    /// up only if another node signals one too.
    Error {
        passive: bool,
        if_dominant: bool,
    },
    /// Wait for the bus to be idle, after an error that is not signalled.
    Exception,
}

/// How a node goes on after the space between frames.
enum Bus {
    Idle,
    /// A frame starts, whose SOF was the last bit.
    Started(Option<Frame>),
    /// The node is bus off, or had a protocol exception.
    Off,
}

const DOMINANT: bool = false;
const RECESSIVE: bool = true;

/// A node of the bus, as [the module](self) describes it.
pub struct Node<C, H> {
    cx: C,
    host: H,
    connection: Connection,
    clock: Clock,
    /// The timing of the bits under way.
    timing: BitTiming,
    /// That of all bits but those of a data phase at a higher rate.
    nominal: BitTiming,
    flexible: Option<Flexible>,
    /// The frame under way is in a data phase at a higher rate.
    is_fast: bool,
    /// Measure the transceiver's delay with the next bit.
    measures: Option<Compensation>,
    /// The cycles of `clock` from the start of a bit to the secondary sample
    /// point, once they are known for the frame that the node sends.
    secondary: Option<u64>,
    /// The bits to compare at a secondary sample point, and when.
    checks: VecDeque<(Time, bool)>,
    /// The first bit sent that was another there.
    mismatch: Option<bool>,
    /// The edge of `clock` that the quanta count from.
    origin: u64,
    /// The quantum at which the next bit starts.
    next: u64,
    /// The last sample.
    last: bool,
    counters: Counters,
    /// The node transmits the frame, or did the last.
    transmits: bool,
    /// The last frame was one that the node has transmitted without an error.
    transmitted: bool,
}

impl<C: Context, H: Host> Node<C, H> {
    /// A node on `connection`, from the task or peripheral that `cx` is the
    /// context of, with the bit timing that `timing` has on `clock`. `counters`
    /// are 0 but for a controller that was reset and keeps them.
    ///
    /// The clock has to run, and to go on as it does. In a peripheral, it is
    /// the one that the peripheral runs on.
    ///
    /// # Panics
    ///
    /// If `timing` has a prescaler or a segment of 0.
    pub fn new(
        cx: C,
        connection: Connection,
        clock: Clock,
        timing: BitTiming,
        counters: Counters,
        host: H,
    ) -> Node<C, H> {
        let BitTiming { prescaler, before_sample, after_sample, .. } = timing;
        assert!(prescaler > 0 && before_sample > 0 && after_sample > 0, "a segment of no length");
        let origin = clock.edge_at_or_after(cx.now());
        Node {
            cx,
            host,
            connection,
            clock,
            timing,
            nominal: timing,
            flexible: None,
            is_fast: false,
            measures: None,
            secondary: None,
            checks: VecDeque::new(),
            mismatch: None,
            origin,
            next: 0,
            last: RECESSIVE,
            counters,
            transmits: false,
            transmitted: false,
        }
    }

    /// The same node, but one that takes part in CAN FD: it can send frames of
    /// it, and receives them. One without takes the bit FDF as reserved, and
    /// signals errors in such frames.
    ///
    /// # Panics
    ///
    /// If the data phase has a prescaler or a segment of 0, or the compensation
    /// has a quantum of 0.
    #[must_use]
    pub fn with_flexible(mut self, flexible: Flexible) -> Node<C, H> {
        let BitTiming { prescaler, before_sample, after_sample, .. } = flexible.data;
        assert!(prescaler > 0 && before_sample > 0 && after_sample > 0, "a segment of no length");
        let has_quantum = flexible.compensation.is_none_or(|by| by.quantum > 0);
        assert!(has_quantum, "a quantum of no length");
        self.flexible = Some(flexible);
        self
    }

    /// Take part in the traffic: first wait for the bus to be recessive for 11
    /// bits, or, for a node that is bus off, for as long as it takes to
    /// recover.
    pub async fn run(mut self) {
        self.integrate().await;
        loop {
            let (mut sending, mut start) = self.idle().await;
            loop {
                let next = self.message(sending, start).await;
                match self.after(next).await {
                    Bus::Idle => break,
                    Bus::Started(frame) => (sending, start) = (frame, DOMINANT),
                    Bus::Off => {
                        self.integrate().await;
                        break;
                    }
                }
            }
        }
    }

    // ---- bits ----

    fn time_of(&self, quantum: u64) -> Time {
        self.clock.time_of_edge(self.cycle_of(quantum))
    }

    /// The cycle of `clock` that is under way.
    fn cycle(&self) -> u64 {
        let now = self.cx.now();
        let edge = self.clock.edge_at_or_after(now);
        if self.clock.time_of_edge(edge) > now { edge - 1 } else { edge }
    }

    /// The quantum that is under way.
    fn quantum(&self) -> u64 {
        (self.cycle() - self.origin) / u64::from(self.timing.prescaler)
    }

    /// The edge of `clock` at which `quantum` starts.
    fn cycle_of(&self, quantum: u64) -> u64 {
        self.origin + quantum * u64::from(self.timing.prescaler)
    }

    /// Go on with `timing` from the sample point of the last bit, which is now
    /// (CAN FD section 8).
    fn retime(&mut self, timing: BitTiming) {
        self.origin = self.cycle_of(self.next - u64::from(self.timing.after_sample));
        self.timing = timing;
        self.next = timing.after_sample.into();
    }

    /// Return from the higher bit rate, if the node is at it.
    fn rate_restore(&mut self) {
        if std::mem::take(&mut self.is_fast) {
            self.retime(self.nominal);
        }
        self.checks.clear();
    }

    /// Drive `bit`, or what the host forces. The host may have driven another
    /// since the last bit, so this does not go by that.
    fn drive(&self, bit: bool) {
        self.connection.drive(&self.cx, self.host.mode().forced.unwrap_or(bit));
    }

    /// Wait for the start of `quantum`, or for the bus to go dominant before
    /// it, and return the quantum of that.
    async fn edge_before(&self, quantum: u64) -> Option<u64> {
        let end = self.time_of(quantum);
        loop {
            let now = self.cx.now();
            if now >= end {
                return None;
            }
            self.cx.within(end - now, self.cx.changed(self.connection.rx)).await?;
            if !self.host.mode().hears_itself() && self.cx.level(self.connection.rx) == Level::Low {
                return Some(self.quantum());
            }
        }
    }

    /// Send a bit and return the sample of it, at the sample point.
    ///
    /// With `hard`, an edge starts the bit anew, however far off it is. The
    /// node resynchronises once at most from one sample point to the next, and
    /// only if it sampled the last bit as recessive (section 10). While it
    /// sends a dominant bit, a late edge is its own, which it passes over. "A
    /// Transmitter shall not resynchronize while it transmits in the CAN FD
    /// DATA-PHASE" (CAN FD section 8).
    async fn bit(&mut self, bit: bool, hard: bool) -> bool {
        let sends_fast = self.is_fast && self.transmits;
        if let Some(position) = self.secondary
            && sends_fast
        {
            return self.bit_compensated(bit, position).await;
        }
        let limit = if hard { u64::MAX } else { self.timing.jump_width.into() };
        let mut synchronises = self.last == RECESSIVE && !sends_fast;
        if synchronises && let Some(edge) = self.edge_before(self.next).await {
            self.next -= (self.next - edge).min(limit);
            synchronises = false;
        }
        self.cx.until(self.time_of(self.next)).await;
        let mode = self.host.mode();
        self.drive(if mode.internal { RECESSIVE } else { bit });
        let to_sample = 1 + u64::from(self.timing.before_sample);
        if synchronises
            && bit == RECESSIVE
            && let Some(edge) = self.edge_before(self.next + to_sample).await
        {
            self.next += edge.saturating_sub(self.next).min(limit);
        }
        let sample = self.time_of(self.next + to_sample);
        if let Some(compensation) = self.measures.take() {
            self.delay_measure(compensation, sample).await;
        }
        self.cx.until(sample).await;
        self.next += u64::from(self.timing.quanta());
        self.last = if mode.hears_itself() { bit } else { self.sample() };
        self.last
    }

    /// Send a bit of the data phase that is compared at the secondary sample
    /// point, `position` cycles from its start. What was compared until the
    /// sample point is in `mismatch`.
    async fn bit_compensated(&mut self, bit: bool, position: u64) -> bool {
        self.check_until(self.time_of(self.next)).await;
        self.drive(bit);
        let at = self.clock.time_of_edge(self.cycle_of(self.next) + position);
        self.checks.push_back((at, bit));
        let to_sample = 1 + u64::from(self.timing.before_sample);
        self.check_until(self.time_of(self.next + to_sample)).await;
        self.next += u64::from(self.timing.quanta());
        self.last = bit;
        bit
    }

    /// Wait until `time`, and compare the bits whose secondary sample point
    /// comes before.
    async fn check_until(&mut self, time: Time) {
        while let Some(&(at, sent)) = self.checks.front()
            && at <= time
        {
            self.cx.until(at).await;
            if self.sample() != sent {
                self.mismatch.get_or_insert(sent);
            }
            self.checks.pop_front();
        }
        self.cx.until(time).await;
    }

    /// Measure how long the edge that the node has just sent takes to come
    /// back, until `end`, the sample point (CAN FD section 8.1). A window that
    /// is still open then ends there.
    async fn delay_measure(&mut self, compensation: Compensation, end: Time) {
        let Compensation { quantum, offset, least, most } = compensation;
        let start = self.cycle_of(self.next);
        let quantum = u64::from(quantum);
        let least = u64::from(least.saturating_sub(offset));
        let hears_itself = self.host.mode().hears_itself();
        let delay = loop {
            let passed = (self.cycle() - start) / quantum;
            let is_back = self.cx.level(self.connection.rx) == Level::Low;
            if hears_itself {
                break least;
            }
            let now = self.cx.now();
            if is_back && (passed >= least || now >= end) {
                break passed.max(least);
            }
            let earliest = self.clock.time_of_edge(start + least * quantum);
            let until = if is_back { earliest.min(end) } else { end };
            if now >= end {
                // The sample is an error.
                return;
            }
            self.cx.within(until - now, self.cx.changed(self.connection.rx)).await;
        };
        let position = (delay + u64::from(offset)).min(most.into());
        self.host.compensated(position as u32);
        // The node hears the bits as it sends them.
        self.secondary = (!hears_itself).then_some(position * quantum);
    }

    /// The level of the bus. One that floats, or that nobody knows, reads as
    /// dominant and is a finding.
    fn sample(&self) -> bool {
        let Connection { rx, by, .. } = self.connection;
        let level = self.cx.level(rx);
        if let Some(finding) = Finding::unclear_input(level, rx, self.cx.now(), by) {
            self.cx.report(finding);
        }
        level == Level::High
    }

    // ---- between frames ----

    /// Wait until the node may take part.
    async fn integrate(&mut self) {
        self.drive(RECESSIVE);
        let recovers = self.counters.is_bus_off();
        let most = self.host.recoveries();
        let mut times = if recovers { self.counters.receive } else { most - 1 };
        let mut recessive = 0;
        while times < most {
            recessive =
                if self.bit(RECESSIVE, true).await == RECESSIVE { recessive + 1 } else { 0 };
            if recessive == IDLE_BITS {
                recessive = 0;
                times += 1;
                if recovers {
                    self.count(|counters| counters.receive = times);
                }
            }
        }
        if recovers {
            self.count(|counters| *counters = Counters::default());
            self.host.event(Event::Recovered);
        }
    }

    /// Wait on the idle bus for a frame to start: with one to send, or with
    /// that of another node. Returns the first, and the sample of SOF.
    async fn idle(&mut self) -> (Option<Frame>, bool) {
        let mut was_forced = false;
        loop {
            // The bits go on while nothing happens.
            let bit = u64::from(self.timing.quanta());
            let started = (self.quantum() + 1).saturating_sub(self.next).div_ceil(bit);
            self.next += started * bit;
            if let Some(frame) = self.host.frame() {
                return (Some(frame), self.bit(DOMINANT, true).await);
            }
            let is_forced = self.host.mode().forced.is_some();
            let is_let_go = was_forced && !is_forced;
            was_forced |= is_forced;
            let next = self.time_of(self.next);
            let which = {
                let edge = pin!(self.cx.changed(self.connection.rx));
                let request = pin!(self.host.changed());
                let bit = pin!(async {
                    match is_let_go {
                        true => self.cx.until(next).await,
                        false => pending().await,
                    }
                });
                let any: [Pin<&mut (dyn Future<Output = ()> + Send)>; 3] = [edge, request, bit];
                first(any).await.0
            };
            if which == 1 {
                continue;
            }
            if which == 2 {
                self.drive(RECESSIVE);
                was_forced = false;
            }
            if self.host.mode().hears_itself() || self.cx.level(self.connection.rx) == Level::High {
                continue;
            }
            self.next = self.quantum();
            if self.bit(RECESSIVE, true).await == DOMINANT {
                return (None, DOMINANT);
            }
        }
    }

    /// Signal what `next` says, and wait for the bus to be free again.
    async fn after(&mut self, mut next: Next) -> Bus {
        loop {
            while next != Next::Interframe {
                let is_unsaid = next == Next::Overload && !self.host.signals_overload();
                if next == Next::Exception || is_unsaid {
                    return Bus::Off;
                }
                next = self.flag(next).await;
                if self.counters.is_bus_off() {
                    return Bus::Off;
                }
            }
            for bit in 1..=INTERMISSION {
                if self.bit(RECESSIVE, false).await == RECESSIVE {
                    continue;
                }
                if bit < INTERMISSION {
                    next = Next::Overload;
                    break;
                }
                // A SOF, after which a node with a frame to send goes on with
                // its identifier (section 3.2.5).
                return Bus::Started(self.host.frame());
            }
            if next == Next::Interframe {
                break;
            }
        }
        let is_suspended = self.transmits && self.counters.is_passive();
        let suspended = if is_suspended { SUSPEND_TRANSMISSION } else { 0 };
        let paused = if self.transmitted { self.host.pause() } else { 0 };
        for _ in 0..suspended.max(paused) {
            if self.bit(RECESSIVE, true).await == DOMINANT {
                return Bus::Started(None);
            }
        }
        Bus::Idle
    }

    // ---- errors ----

    /// Change the counters, and tell the host if they did.
    fn count(&mut self, change: impl FnOnce(&mut Counters)) {
        let before = self.counters;
        change(&mut self.counters);
        if self.counters != before {
            self.host.counted(self.counters);
        }
    }

    /// Count `errors` more in the counter of what the node is, if it counts
    /// them.
    fn add(&mut self, errors: u8) {
        if !self.host.signals_errors() {
            return;
        }
        let transmits = self.transmits;
        self.count(|counters| match transmits {
            true => counters.transmit = counters.transmit.saturating_add(errors.into()),
            false => counters.receive = counters.receive.saturating_add(errors),
        });
    }

    /// Take note of an error, which costs a transmitter `transmitter` errors,
    /// and a receiver `receiver`.
    fn fail(&mut self, kind: ErrorKind, transmitter: u8, receiver: u8) -> Next {
        // "CAN FD ERROR FRAMES [...] are transmitted with the NOMINAL BIT RATE"
        // (CAN FD section 8).
        self.rate_restore();
        let passive = self.counters.is_passive();
        self.host.event(Event::Error { kind, transmits: self.transmits });
        self.add(if self.transmits { transmitter } else { receiver });
        if self.host.signals_errors() {
            Next::Error { passive, if_dominant: false }
        } else {
            Next::Exception
        }
    }

    /// Take note of an error within a frame (section 8, rules 1 and 3).
    fn error(&mut self, kind: ErrorKind) -> Next {
        self.fail(kind, 8, 1)
    }

    /// Send the flag and the delimiter of an error frame or overload frame
    /// (sections 3.2.3 and 3.2.4), and return what follows.
    async fn flag(&mut self, what: Next) -> Next {
        let silent = self.host.mode().silent;
        let (passive, mut if_dominant) = match what {
            Next::Error { passive, if_dominant } => (passive || silent, if_dominant),
            _ => (silent, false),
        };
        if self.counters.is_bus_off() {
            return Next::Interframe;
        }
        if passive {
            // "The PASSIVE ERROR FLAG is complete when these 6 equal bits have
            // been detected."
            let (mut equal, mut last) = (0, RECESSIVE);
            while equal < FLAG {
                let bit = self.bit(RECESSIVE, false).await;
                equal = if bit == last { equal + 1 } else { 1 };
                last = bit;
                if bit == DOMINANT && std::mem::take(&mut if_dominant) {
                    self.add(8);
                }
            }
        } else {
            for _ in 0..FLAG {
                if self.bit(DOMINANT, false).await == RECESSIVE {
                    // Section 8, rules 4 and 5.
                    return self.fail(ErrorKind::Bit { recessive: false }, 8, 8);
                }
            }
        }
        let mut dominant = 0;
        while self.bit(RECESSIVE, false).await == DOMINANT {
            dominant += 1;
            // Section 8, rule 2.
            if dominant == 1 && !self.transmits && what != Next::Overload {
                self.add(8);
            }
            // Rule 6.
            if dominant % 8 == 0 {
                self.add(8);
            }
            if self.counters.is_bus_off() {
                return Next::Interframe;
            }
        }
        for bit in 2..=DELIMITER {
            if self.bit(RECESSIVE, false).await == DOMINANT {
                // "If a CAN node samples a dominant bit at the eighth bit"
                // (section 3.2.4).
                return if bit == DELIMITER { Next::Overload } else { self.error(ErrorKind::Form) };
            }
        }
        Next::Interframe
    }

    // ---- frames ----

    /// Take part in a frame, `sending` it, or receiving it with `None`. `start`
    /// is the sample of its SOF.
    async fn message(&mut self, sending: Option<Frame>, start: bool) -> Next {
        let is_passive = self.counters.is_passive();
        let sending = sending.map(|frame| {
            assert!(self.flexible.is_some() || !frame.is_flexible(), "a node without CAN FD");
            if frame.is_flexible() && is_passive { frame.with_passive_sender() } else { frame }
        });
        let mut bits = vec![DOMINANT];
        let next = self.message_of(&mut bits, sending, start).await.unwrap_or_else(|next| next);
        if !self.transmits && matches!(next, Next::Error { .. } | Next::Exception) {
            self.host.damaged(self.known(&bits).fragment());
        }
        next
    }

    /// What the bits of a frame so far, without stuff bits, are to the node.
    fn known<'a>(&self, bits: &'a [bool]) -> Bits<'a> {
        Bits { bits, has_flexible: self.flexible.is_some() }
    }

    /// The same. `bits` has those of the frame so far, without stuff bits. An
    /// error or an exception is an `Err`.
    async fn message_of(
        &mut self,
        bits: &mut Vec<bool>,
        mut sending: Option<Frame>,
        start: bool,
    ) -> Result<Next, Next> {
        self.transmits = sending.is_some();
        self.transmitted = false;
        self.host.event(Event::Started { transmits: self.transmits });
        if start == RECESSIVE {
            return Err(self.error(ErrorKind::Bit { recessive: false }));
        }
        let mut outgoing = sending.map(|frame| frame.bits()).unwrap_or_default();
        // The bits with stuff bits, of which `equal` at the end are equal.
        let (mut stuffed, mut stuff_bits, mut equal) = (vec![DOMINANT], 0, 1);
        // The part with stuff bits: section 6.
        loop {
            let known = self.known(bits);
            let is_stuffed = equal == STUFFED_AFTER;
            let is_whole = bits.len() >= known.stuffed_length();
            // The CRC field of CAN FD starts with a stuff bit anyway.
            if is_whole && (known.is_flexible() || !is_stuffed) {
                break;
            }
            let last = stuffed[stuffed.len() - 1];
            let arbitrates = known.arbitrates();
            let bit = match (self.transmits, is_stuffed) {
                (false, _) => RECESSIVE,
                (true, true) => !last,
                (true, false) => outgoing[bits.len()],
            };
            // "HARD SYNCHRONIZATION is also performed at the recessive to
            // dominant edge from EDL to r0" (CAN FD section 8).
            let is_reserved = known.ends_with_fdf();
            if is_reserved && self.transmits {
                self.measures = self.flexible.and_then(|flexible| flexible.compensation);
            }
            let sample = self.bit(bit, is_reserved && !self.transmits).await;
            self.compared()?;
            if self.transmits && sample != bit {
                if !(arbitrates && bit == RECESSIVE) {
                    return Err(self.error(ErrorKind::Bit { recessive: bit }));
                }
                if is_stuffed {
                    // Section 8, exception 2 of rule 3.
                    return Err(self.fail(ErrorKind::Stuff, 0, 0));
                }
                (self.transmits, sending) = (false, None);
                outgoing.clear();
                self.host.event(Event::ArbitrationLost { position: (bits.len() - 1) as u8 });
            }
            if is_stuffed && sample == last {
                return Err(self.error(ErrorKind::Stuff));
            }
            equal = if sample == last { equal + 1 } else { 1 };
            stuffed.push(sample);
            if is_stuffed {
                stuff_bits += 1;
            } else {
                bits.push(sample);
                self.flexible_control(bits)?;
            }
        }
        let known = self.known(bits);
        let is_flexible = known.is_flexible();
        let mut is_intact = true;
        if let Some(flexible) = self.flexible
            && is_flexible
        {
            let bytes = known.fragment().bytes().len();
            let field = flexible::crc_field(flexible.crc, bytes, &stuffed, stuff_bits);
            is_intact = self.crc_field(&field, stuffed[stuffed.len() - 1]).await?;
        }
        // A receiver's, unless the CRC sequence is wrong.
        let received = sending.or_else(|| known.frame().filter(|_| is_intact));
        self.end_of_message(received, is_flexible).await
    }

    /// An error, if a bit was another at its secondary sample point.
    fn compared(&mut self) -> Result<(), Next> {
        match self.mismatch.take() {
            Some(recessive) => Err(self.error(ErrorKind::Bit { recessive })),
            None => Ok(()),
        }
    }

    /// Do what the last bit of `bits` asks for if it is res or BRS of a frame
    /// of CAN FD (CAN FD sections 3.2.1 and 8).
    fn flexible_control(&mut self, bits: &[bool]) -> Result<(), Next> {
        let Some(flexible) = self.flexible else { return Ok(()) };
        let known = self.known(bits);
        if known.last_res() == Some(RECESSIVE) {
            if !flexible.has_exceptions {
                return Err(self.error(ErrorKind::Form));
            }
            self.host.exception();
            return Err(Next::Exception);
        }
        if known.last_brs() == Some(RECESSIVE) {
            self.retime(flexible.data);
            self.is_fast = true;
            self.host.data_phase();
        }
        Ok(())
    }

    /// Send the CRC field of a frame of CAN FD, which is `field`, or compare
    /// what arrives with it. `last` is the bit before it.
    async fn crc_field(&mut self, field: &[bool], mut last: bool) -> Result<bool, Next> {
        let mut is_intact = true;
        for (index, &expected) in field.iter().enumerate() {
            let bit = if self.transmits { expected } else { RECESSIVE };
            let sample = self.bit(bit, false).await;
            self.compared()?;
            if self.transmits && sample != bit {
                return Err(self.error(ErrorKind::Bit { recessive: bit }));
            }
            if flexible::is_fixed(index) && sample == last {
                // A form error by CAN FD section 6.1, and by RM0456 rev 7
                // section 70.4.13. CAN FD section 5 has it as a stuff error.
                return Err(self.error(ErrorKind::Form));
            }
            is_intact &= sample == expected;
            last = sample;
        }
        Ok(is_intact)
    }

    /// Take part in a frame from the CRC delimiter on. `frame` is what was sent
    /// so far, or `None` in a receiver that found the CRC sequence wrong.
    ///
    /// In CAN FD the delays of the bus may have the acknowledgement start a bit
    /// late, and be two bits long (CAN FD section 3.2.1).
    async fn end_of_message(
        &mut self,
        frame: Option<Frame>,
        is_flexible: bool,
    ) -> Result<Next, Next> {
        let sent = ErrorKind::Bit { recessive: true };
        let form = if self.transmits { sent } else { ErrorKind::Form };
        let delimiter = self.bit(RECESSIVE, false).await;
        self.compared()?;
        if delimiter == DOMINANT {
            return Err(self.error(form));
        }
        self.rate_restore();
        let mode = self.host.mode();
        let acknowledges = match self.transmits {
            true => mode.acknowledges_itself,
            false => frame.is_some() && !mode.silent,
        };
        let mut is_dominant = self.bit(!acknowledges, false).await == DOMINANT;
        // Whether the ACK DELIMITER was the last bit.
        let mut is_delimited = false;
        if is_flexible && !is_dominant && !acknowledges {
            is_dominant = self.bit(RECESSIVE, false).await == DOMINANT;
            is_delimited = !is_dominant;
        }
        let acknowledged = is_dominant || self.transmits && mode.hears_itself();
        if !acknowledged && self.transmits {
            // Section 8, exception 1 of rule 3.
            if self.counters.is_passive() {
                return Err(match self.fail(ErrorKind::Acknowledgement, 0, 0) {
                    Next::Error { passive, .. } => Next::Error { passive, if_dominant: true },
                    next => next,
                });
            }
            return Err(self.error(ErrorKind::Acknowledgement));
        }
        if !acknowledged && acknowledges {
            return Err(self.error(ErrorKind::Bit { recessive: false }));
        }
        if !self.transmits && frame.is_some() {
            // Section 8, rule 8, which allows 119 to 127 after a count above
            // that.
            self.count(|counters| {
                counters.receive = counters.receive.saturating_sub(1).min(PASSIVE as u8 - 1);
            });
        }
        if !is_delimited {
            let mut delimiter = self.bit(RECESSIVE, false).await;
            if is_flexible && delimiter == DOMINANT {
                delimiter = self.bit(RECESSIVE, false).await;
            }
            if delimiter == DOMINANT {
                return Err(self.error(form));
            }
        }
        let Some(frame) = frame else {
            // "Transmission of an ERROR FLAG starts at the bit following the
            // ACK DELIMITER" (section 7.2).
            return Err(self.error(ErrorKind::Crc));
        };
        for bit in 1..=END_OF_FRAME {
            let is_last = bit == END_OF_FRAME;
            if self.bit(RECESSIVE, false).await == DOMINANT {
                // The last bit is "don't care" to a receiver, which takes a
                // dominant one as overload (sections 3.2.4 and 5).
                let is_overload = is_last && !self.transmits;
                return if is_overload { Ok(Next::Overload) } else { Err(self.error(form)) };
            }
            if !self.transmits && bit == END_OF_FRAME - 1 {
                self.host.event(Event::Received(frame));
            }
        }
        if self.transmits {
            self.count(|counters| counters.transmit = counters.transmit.saturating_sub(1));
            self.transmitted = true;
            self.host.event(Event::Transmitted);
        }
        Ok(Next::Interframe)
    }
}
