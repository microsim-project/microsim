//! USB at full speed: what hosts, devices and the USB controllers of chips
//! share to take part in its transfers.
//!
//! Written from the USB 2.0 specification of 27 April 2000. Of its three
//! speeds, only full speed, 12 Mb/s, is modelled: low speed and high speed
//! are not. [`packet`] has the packets, from their fields to the J and K
//! states they are sent as, and [`transaction`] the transactions they make
//! up.
//!
//! # The bus
//!
//! The bus is two lines, D+ and D−. A [`Transceiver`] drives them push-pull
//! while it sends a packet, and lets go of them between packets. Then the
//! pull-up of the device, on D+ at full speed, and the pull-down of the
//! host on D− hold the bus in its idle state, J. The pulls are the board's
//! to add, as [`Pins`] says.
//!
//! A packet starts with the bus leaving idle for K, the first bit of SYNC,
//! and ends with two bit times of SE0 and one of J: the end of packet, EOP
//! (section 7.1.7.4.1). The transceiver sends each bit time on an edge of
//! a 12 MHz clock that starts with the packet.
//!
//! # Checks
//!
//! The receiving transceiver checks what was sent against the limits of
//! table 7-9 on its source: the jitter of each transition, the width of
//! the SE0 of the EOP and the data rate. A packet that misses one, or that
//! [`packet::decode`] or [`Packet::from_bytes`] finds an error in, is a
//! [`Protocol`](microsim_core::FindingKind::Protocol) finding. A packet
//! with an error is not returned, as its receiver would ignore it, but
//! one that only misses a limit is. A PID that full speed has no use for
//! faults.
//!
//! # Responses
//!
//! A transceiver keeps the end of the last packet it sent or received.
//! [`Transceiver::send_next`] sends the next packet two bit times after it,
//! the least that section 7.1.18.1 allows, and
//! [`Transceiver::receive_response`] waits for the other end's response
//! for 16 bit times, the least that section 7.1.19.1 allows. A response
//! that starts later than the other end may take, and a packet that starts
//! less than two bit times after the last, are findings too.
//!
//! # Reset
//!
//! A host resets a device by driving SE0 for at least 10 ms
//! ([`Transceiver::send_reset`]). A device's transceiver takes SE0 that
//! lasts 2.5 µs as a reset, and [`Transceiver::next_event`] returns
//! [`Event::Reset`] then, before the reset ends (section 7.1.7.5). A reset
//! shorter than 10 ms is a finding. To a host, such an SE0 is a
//! disconnect, which is not modelled, as it needs the resistances of the
//! pulls.
//!
//! # Suspend and resume
//!
//! The bus suspends when it has been idle for 3 ms, and
//! [`Transceiver::next_event`] returns [`Event::Suspend`] then (section
//! 7.1.7.6). A host's start-of-frame packet, once a millisecond, keeps it
//! awake. On a suspended bus, K for longer than a packet holds a state is
//! resume signalling, and returns [`Event::Resume`]. Anything else that
//! wakes the bus but a reset, such as a packet, is a finding, as a device
//! that has stopped its clock may miss it.
//!
//! A host resumes the bus with K for at least 20 ms and a low-speed EOP,
//! which a device checks. A device that wakes its host drives K for 1 to
//! 15 ms, after the bus has been idle for 5 ms, which the host checks, and
//! the host then takes over ([`Transceiver::send_resume`], section
//! 7.1.7.7).
//!
//! # Inside a chip
//!
//! A [`Transceiver`] and a [`Function`](transaction::Function) run as a task,
//! or inside a chip as part of an `async` peripheral, such as a USB
//! controller: see [`Context`]. The chip makes a [`Connection`] as it is built,
//! and the peripheral's function connects to the bus through it with
//! [`Transceiver::connect`] or
//! [`Function::connect`](transaction::Function::connect).
//!
//! The peripheral has to be in an oscillator of its own whose frequency is a
//! multiple of the bit rate, such as the 48 MHz of a USB controller's clock. It
//! sends each bit at an edge of that clock, and sees the bus change when it
//! does. On the clock of the CPU, it would do both at the CPU's next edge,
//! which is off by more than table 7-9 allows.
//!
//! Not modelled: rise and fall times and the crossover of D+ and D−, which
//! change at once, the brief SE0 of a slow transition (TFST), and hubs.

use std::iter;
use std::ops::Bound;
use std::pin::pin;

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Clock, TaskCx, Time, first};
use packet::{Packet, PacketError, Symbol};

use crate::Context;

/// The electrical characteristics of a transceiver's drivers on D+ and D-.
// TODO: the values from USB 2.0 section 7.1.1.1.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

pub mod packet;
pub mod transaction;

#[cfg(test)]
mod tests;

/// The bit rate of full speed, 12 Mb/s (section 7.1.11).
pub const BIT_RATE: u64 = 12_000_000;

const PS_PER_SECOND: i128 = 1_000_000_000_000;

/// TDJ1, the most a transition may be off a whole number of bit times
/// after the last, in picoseconds (table 7-9).
const NEXT_JITTER: i128 = 3500;

/// TDJ2, the most a transition may be off a whole number of bit times
/// after the last in the same direction, in picoseconds (table 7-9).
const PAIRED_JITTER: i128 = 4000;

/// TFDEOP, how far the SE0 of an EOP may be off a whole number of bit times
/// after the last transition, in picoseconds (table 7-9).
const EOP_SKEW: (i128, i128) = (-2000, 5000);

/// TFEOPT, the width of the SE0 of an EOP that a source sends (table 7-9).
const EOP_SE0: (Time, Time) = (Time::from_ns(160), Time::from_ns(175));

/// TFDRATE, the average bit rate of a full-speed device, in bits per
/// second (section 7.1.11, table 7-9).
const DATA_RATE: (u64, u64) = (11_970_000, 12_030_000);

/// TIPD, the least time from the end of one packet to the start of the
/// next, in bit times (section 7.1.18.1).
const INTER_PACKET: u64 = 2;

/// The bit times after the end of a packet in which a response must start,
/// or the transceiver that waits for it times out: no fewer than 16 and
/// fewer than 18 (section 7.1.19.1).
const TIMEOUT: u64 = 16;

/// TDETRST, how long SE0 lasts before a device takes it as a reset: the
/// least that table 7-14 allows (section 7.1.7.5).
const RESET_DETECT: Time = Time::from_ns(2500);

/// TDRST, the least time that a reset lasts (section 7.1.7.5, table 7-13).
const RESET: Time = Time::from_ms(10);

/// How long the bus is idle before a device suspends (section 7.1.7.6).
const SUSPEND: Time = Time::from_ms(3);

/// TDRSMDN, the least time that a host drives resume signalling for
/// (section 7.1.7.7, table 7-13).
const RESUME: Time = Time::from_ms(20);

/// TDRSMUP, the least and most time that a device drives resume signalling
/// for to wake its host (section 7.1.7.7, table 7-14).
const REMOTE_WAKEUP: (Time, Time) = (Time::from_ms(1), Time::from_ms(15));

/// TWTRSM, the least time that the bus is idle before a device may wake
/// its host (section 7.1.7.7, table 7-14).
const REMOTE_WAKEUP_IDLE: Time = Time::from_ms(5);

/// The bit rate of low speed, 1.5 Mb/s (section 7.1.11), whose EOP ends
/// resume signalling from a host.
const LOW_SPEED_BIT_RATE: u64 = 1_500_000;

/// TLEOPT, the width of the SE0 of a low-speed EOP that a source sends
/// (table 7-10).
const LOW_SPEED_EOP_SE0: (Time, Time) = (Time::from_ns(1250), Time::from_ns(1500));

/// The most bit times a packet holds one state for: six ones and a stuffed
/// zero (section 7.1.9). J for longer is idle.
const LONGEST_RUN: u64 = 7;

/// The nets of the bus.
///
/// For the bus to idle as J, something has to pull D+ up and D− down when
/// no transceiver drives them, as the 1.5 kΩ pull-up of a full-speed device
/// and the 15 kΩ pull-downs of the host do (section 7.1.5.1).
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub dp: NetId,
    pub dm: NetId,
}

/// The drivers that connect a transceiver to the bus, for
/// [`Transceiver::connect`].
///
/// A chip makes it as it is built, before its peripherals run.
#[derive(Clone, Copy, Debug)]
pub struct Connection {
    pins: Pins,
    by: &'static str,
    dp: DriverId,
    dm: DriverId,
    /// Drivers for resume signalling, which may overlap: a host takes
    /// over the resume signalling of a device while the device still
    /// drives it (section 7.1.7.7).
    dp_resume: DriverId,
    dm_resume: DriverId,
}

impl Connection {
    /// Add the drivers. `by` names the transceiver in findings, such as "a USB
    /// host".
    pub fn new(sim: &mut Builder, pins: Pins, by: &'static str) -> Connection {
        let mut driver = |net| sim.add_driver(net, ELECTRICAL);
        let (dp, dm) = (driver(pins.dp), driver(pins.dm));
        let (dp_resume, dm_resume) = (driver(pins.dp), driver(pins.dm));
        sim.push_pull(dp, by);
        sim.push_pull(dm, by);
        Connection { pins, by, dp, dm, dp_resume, dm_resume }
    }

    /// Let go of the bus, for when a [`Transceiver`] was dropped while it sent
    /// something, as by a device that detaches in the middle of a packet.
    pub fn release(&self, cx: &impl Context) {
        for driver in [self.dp, self.dm, self.dp_resume, self.dm_resume] {
            cx.drive(driver, Drive::HighZ);
        }
    }
}

/// Which end of the bus a transceiver is at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    Host,
    Device,
}

impl Role {
    /// The most half bit times that the other end may take to start its
    /// response after the end of a packet, and what a finding names it by
    /// (section 7.1.18.1, table 7-14).
    ///
    /// A device has 6.5 bit times, TRSPIPD1 for one with a detachable
    /// cable, as cables are not modelled. A host has 7.5.
    fn response_limit(self) -> (u64, &'static str) {
        match self {
            Role::Host => (13, "USB TRSPIPD1, the inter-packet delay of a device's response"),
            Role::Device => (15, "USB, the inter-packet delay of a host's response"),
        }
    }
}

/// The state of the bus (section 7.1.7.1, table 7-2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineState {
    /// D+ high and D− low: J, and idle when nothing drives the bus.
    J,
    /// D+ low and D− high.
    K,
    /// Both low: single-ended zero.
    Se0,
    /// Both high: single-ended one, which no full-speed driver sends.
    Se1,
}

impl LineState {
    /// What drives D+ and D− to the state.
    fn drives(self) -> (Drive, Drive) {
        match self {
            LineState::J => (Drive::High, Drive::Low),
            LineState::K => (Drive::Low, Drive::High),
            LineState::Se0 => (Drive::Low, Drive::Low),
            LineState::Se1 => (Drive::High, Drive::High),
        }
    }
}

impl From<Symbol> for LineState {
    fn from(symbol: Symbol) -> LineState {
        match symbol {
            Symbol::J => LineState::J,
            Symbol::K => LineState::K,
        }
    }
}

/// What a transceiver heard on the bus.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Event {
    /// A packet, or the error that made it be ignored.
    Packet(Result<Packet, PacketError>),
    /// SE0 that has lasted long enough to be a reset, which is still going
    /// on.
    Reset,
    /// The bus has been idle for 3 ms, so that a device suspends.
    Suspend,
    /// Signalling that ends a suspend, after [`Event::Suspend`].
    Resume,
}

/// What [`Transceiver::start_of_packet`] waited for.
enum Start {
    /// A packet that started then.
    Packet(Time),
    Reset,
    Suspend,
    Resume,
}

/// A transition of a packet being received: when, and how many bit times
/// of it came before.
#[derive(Clone, Copy, Debug)]
struct Transition {
    at: Time,
    bits: u64,
}

/// A connection to the bus that sends and receives packets. Its methods
/// are for use inside a task, or inside the peripheral that `C` is the context
/// of.
pub struct Transceiver<C = TaskCx> {
    cx: C,
    pins: Pins,
    connection: Connection,
    role: Role,
    /// When the last packet that this transceiver sent or received ended:
    /// when its EOP went from SE0 to J.
    last_end: Option<Time>,
    /// When the SE0 of the last reset that this transceiver heard started,
    /// until it has seen the reset end.
    reset: Option<Time>,
    /// Whether the bus has been idle for long enough to suspend, and has
    /// not resumed since.
    suspended: bool,
    /// When the K of resume signalling started, if a device's transceiver
    /// has yet to see it end.
    resume: Option<Time>,
}

impl Transceiver {
    /// Connect to the bus at the end that `role` says. `by` names the
    /// transceiver in findings, such as "a USB host".
    pub fn new(sim: &mut Builder, pins: Pins, role: Role, by: &'static str) -> Transceiver {
        let connection = Connection::new(sim, pins, by);
        Transceiver::connect(sim.cx(), connection, role)
    }
}

impl<C: Context> Transceiver<C> {
    /// Connect to the bus at the end that `role` says, from the task or
    /// peripheral that `cx` is the context of.
    pub fn connect(cx: C, connection: Connection, role: Role) -> Transceiver<C> {
        Transceiver {
            cx,
            pins: connection.pins,
            connection,
            role,
            last_end: None,
            reset: None,
            suspended: false,
            resume: None,
        }
    }

    /// Drive D+ and D− to `state`.
    fn drive(&self, state: LineState) {
        let (dp, dm) = state.drives();
        self.cx.drive(self.connection.dp, dp);
        self.cx.drive(self.connection.dm, dm);
    }

    fn release(&self) {
        self.cx.drive(self.connection.dp, Drive::HighZ);
        self.cx.drive(self.connection.dm, Drive::HighZ);
    }

    /// Drive D+ and D− to `state` with the drivers for resume signalling.
    fn drive_resume(&self, state: LineState) {
        let (dp, dm) = state.drives();
        self.cx.drive(self.connection.dp_resume, dp);
        self.cx.drive(self.connection.dm_resume, dm);
    }

    fn release_resume(&self) {
        self.cx.drive(self.connection.dp_resume, Drive::HighZ);
        self.cx.drive(self.connection.dm_resume, Drive::HighZ);
    }

    /// Whether `net` is high now. One that floats, or whose level nobody
    /// knows, reads as low and is a finding.
    fn is_high(&self, net: NetId) -> bool {
        let level = self.cx.level(net);
        let by = self.connection.by;
        if let Some(finding) = Finding::unclear_input(level, net, self.cx.now(), by) {
            self.cx.report(finding);
        }
        level == Level::High
    }

    /// When the level of `net` last changed.
    fn changed_at(&self, net: NetId) -> Time {
        let now = self.cx.now();
        self.cx.nets(|nets| nets.stretch_at(net, now).0)
    }

    /// The state of the bus now. A line that floats, or whose level nobody
    /// knows, reads as low and is a finding.
    pub fn line_state(&self) -> LineState {
        match (self.is_high(self.pins.dp), self.is_high(self.pins.dm)) {
            (true, false) => LineState::J,
            (false, true) => LineState::K,
            (false, false) => LineState::Se0,
            (true, true) => LineState::Se1,
        }
    }

    /// When the last packet that this transceiver sent or received ended:
    /// when its EOP went from SE0 to J.
    pub fn last_end(&self) -> Option<Time> {
        self.last_end
    }

    /// Send a packet as soon after the last one sent or received as the bus
    /// allows: two bit times after its end (section 7.1.18.1). Returns at
    /// the end of its EOP, with the bus let go.
    pub async fn send_next(&mut self, packet: &Packet) {
        if let Some(end) = self.last_end {
            self.cx.until(end + bit_span(INTER_PACKET)).await;
        }
        self.send(packet).await;
    }

    /// Send a packet. Returns at the end of its EOP, with the bus let go.
    pub async fn send(&mut self, packet: &Packet) {
        self.send_bytes(&packet.to_bytes()).await;
    }

    /// Send the bytes of a packet, from its PID to its CRC, whatever they
    /// are. Returns at the end of its EOP, with the bus let go.
    pub async fn send_bytes(&mut self, bytes: &[u8]) {
        self.send_symbols(&packet::encode(bytes)).await;
    }

    /// Send the symbols of a packet, from SYNC on, and an EOP. Returns at
    /// the end of the EOP, with the bus let go.
    pub async fn send_symbols(&mut self, symbols: &[Symbol]) {
        let eop = [LineState::Se0, LineState::Se0, LineState::J];
        let states: Vec<LineState> =
            symbols.iter().map(|&symbol| symbol.into()).chain(eop).collect();
        self.send_states(&states).await;
    }

    /// Drive SE0 for `span`, as a host resets the device on the bus
    /// (section 7.1.7.5). Returns at its end, with the bus let go and no
    /// longer suspended.
    pub async fn send_reset(&mut self, span: Time) {
        self.drive(LineState::Se0);
        self.cx.delay(span).await;
        self.release();
        self.last_end = None;
        self.suspended = false;
    }

    /// Drive resume signalling, K, for `span`, to end a suspend (section
    /// 7.1.7.7). Returns at its end, with the bus let go.
    ///
    /// A host then ends it with a low-speed EOP: two low-speed bit times of
    /// SE0 and one of J. A device lets go, as its host takes over, and then
    /// checks the host's resume signalling as if it had sent it. A device
    /// that drives it for less than 1 ms or more than 15 ms is a finding.
    pub async fn send_resume(&mut self, span: Time) {
        let cx = self.cx;
        self.send_resume_until(cx.delay(span)).await;
    }

    /// Drive resume signalling, K, until `done`, as
    /// [`Transceiver::send_resume`] does for a span: for a device whose
    /// firmware ends it.
    pub async fn send_resume_until(&mut self, done: impl Future<Output = ()>) {
        let start = self.cx.now();
        self.drive_resume(LineState::K);
        done.await;
        let span = self.cx.now() - start;
        if self.role == Role::Device && !(REMOTE_WAKEUP.0..=REMOTE_WAKEUP.1).contains(&span) {
            let by = "USB TDRSMUP, the duration of remote wakeup signalling";
            self.cx.report(Finding::protocol(self.pins.dp, start, by));
        }
        if self.role == Role::Host {
            let clock = Clock::starting(LOW_SPEED_BIT_RATE, self.cx.now());
            self.drive_resume(LineState::Se0);
            self.cx.until(clock.time_of_edge(2)).await;
            self.drive_resume(LineState::J);
            self.cx.until(clock.time_of_edge(3)).await;
        } else {
            self.resume = Some(start);
        }
        self.release_resume();
        self.suspended = false;
        self.last_end = None;
    }

    /// Drive the bus to each state for a bit time, from now, whatever they
    /// are. Returns after the last, with the bus let go.
    pub async fn send_states(&mut self, states: &[LineState]) {
        let clock = Clock::starting(BIT_RATE, self.cx.now());
        let mut driven = None;
        for (bit, &state) in (0..).zip(states) {
            if driven == Some(state) {
                continue;
            }
            self.cx.until(clock.time_of_edge(bit)).await;
            if driven == Some(LineState::Se0) && state == LineState::J {
                self.last_end = Some(self.cx.now());
            }
            self.drive(state);
            driven = Some(state);
        }
        self.cx.until(clock.time_of_edge(states.len() as u64)).await;
        self.release();
    }

    /// Wait for the next packet, reset, suspend or resume.
    ///
    /// A packet with an error is a finding and is returned as the error. A
    /// PID that full speed has no use for faults.
    pub async fn next_event(&mut self) -> Event {
        match self.start_of_packet().await {
            Start::Packet(start) => Event::Packet(self.packet(start).await),
            Start::Reset => Event::Reset,
            Start::Suspend => Event::Suspend,
            Start::Resume => Event::Resume,
        }
    }

    /// Wait for the next packet and take it, passing over resets, suspends
    /// and resumes.
    ///
    /// A packet with an error is a finding and is returned as the error. A
    /// PID that full speed has no use for faults.
    pub async fn receive(&mut self) -> Result<Packet, PacketError> {
        let bytes = self.receive_bytes().await?;
        Packet::from_bytes(&bytes).map_err(|error| self.reject(error))
    }

    /// Wait for the next packet and take its bytes, from its PID to its
    /// CRC, without looking at them. Resets, suspends and resumes are
    /// passed over.
    ///
    /// A packet whose symbols have an error is a finding and is returned as
    /// the error.
    pub async fn receive_bytes(&mut self) -> Result<Vec<u8>, PacketError> {
        loop {
            if let Start::Packet(start) = self.start_of_packet().await {
                return self.rest_of_packet(start).await;
            }
        }
    }

    /// Wait for the response to the last packet that this transceiver sent
    /// or received, and take it.
    ///
    /// Returns `None` if it does not start within 16 bit times of the end of
    /// that packet (section 7.1.19.1), at that time. One that starts later
    /// than the other end may take is a finding. Otherwise as
    /// [`Transceiver::receive`].
    ///
    /// # Panics
    ///
    /// If the transceiver has sent or received no packet.
    pub async fn receive_response(&mut self) -> Option<Result<Packet, PacketError>> {
        let bytes = self.receive_response_bytes().await?;
        Some(bytes.and_then(|bytes| Packet::from_bytes(&bytes).map_err(|error| self.reject(error))))
    }

    /// Wait for the response as [`Transceiver::receive_response`] does, and
    /// take its bytes as [`Transceiver::receive_bytes`] does, for a receiver
    /// that also takes data whose CRC finds an error, as one of isochronous
    /// data may.
    ///
    /// # Panics
    ///
    /// If the transceiver has sent or received no packet.
    pub async fn receive_response_bytes(&mut self) -> Option<Result<Vec<u8>, PacketError>> {
        let end = self.last_end.expect("a response follows a packet");
        let deadline = end + bit_span(TIMEOUT);
        let now = self.cx.now();
        let wait = deadline.max(now) - now;
        let cx = self.cx;
        let Start::Packet(start) = cx.within(wait, self.start_of_packet()).await? else {
            return None;
        };
        let (half_bits, by) = self.role.response_limit();
        if start - end > Clock::new(2 * BIT_RATE).time_of_edge(half_bits) {
            self.cx.report(Finding::protocol(self.pins.dp, start, by));
        }
        Some(self.rest_of_packet(start).await)
    }

    /// Take the packet that started at `start`.
    async fn packet(&mut self, start: Time) -> Result<Packet, PacketError> {
        let bytes = self.rest_of_packet(start).await?;
        Packet::from_bytes(&bytes).map_err(|error| self.reject(error))
    }

    /// Take the rest of a packet that started at `start`.
    async fn rest_of_packet(&mut self, start: Time) -> Result<Vec<u8>, PacketError> {
        let mut symbols = Vec::new();
        let mut transitions = vec![Transition { at: start, bits: 0 }];
        let mut state = Symbol::K;
        let eop = loop {
            let (now, next) = self.next_state().await;
            if next == state.into() {
                continue;
            }
            let since = transitions.last().expect("never empty").at;
            symbols.extend(iter::repeat_n(state, bit_times(now - since) as usize));
            let transition = Transition { at: now, bits: symbols.len() as u64 };
            state = match next {
                LineState::J => Symbol::J,
                LineState::K => Symbol::K,
                LineState::Se0 => break transition,
                LineState::Se1 => return Err(self.reject(PacketError::Se1)),
            };
            transitions.push(transition);
        };
        let (end, after) = self.next_state().await;
        self.last_end = Some(end);
        self.check_timing(&transitions, eop, end - eop.at);
        match after {
            LineState::J => packet::decode(&symbols).map_err(|error| self.reject(error)),
            LineState::Se1 => Err(self.reject(PacketError::Se1)),
            _ => Err(self.reject(PacketError::Eop)),
        }
    }

    /// Wait for the bus to go from idle to K, and return when, or for a
    /// reset, suspend or resume.
    ///
    /// J is idle if it followed SE0, as at the end of a packet or when a
    /// device attaches, or if it lasted longer than a packet holds a state.
    /// A packet that starts less than two bit times after the end of the
    /// last is a finding.
    async fn start_of_packet(&mut self) -> Start {
        let mut was = self.line_state();
        let dm_since = self.changed_at(self.pins.dm);
        let mut since = self.changed_at(self.pins.dp).max(dm_since);
        if was != LineState::Se0
            && let Some(start) = self.reset.take()
        {
            self.check_reset(start, self.end_of_se0(start));
        }
        if was == LineState::J
            && let Some(start) = self.resume.take()
        {
            self.check_resume(start);
        }
        let mut idle = (was == LineState::J).then(|| (since, dm_since < since));
        loop {
            let deadline = match was {
                LineState::Se0 if self.reset.is_none() => Some(since + RESET_DETECT),
                LineState::J if !self.suspended => Some(since + SUSPEND),
                LineState::K if self.suspended => Some(since + bit_span(LONGEST_RUN + 1)),
                _ => None,
            };
            let change = match deadline {
                Some(deadline) => {
                    let now = self.cx.now();
                    let cx = self.cx;
                    cx.within(deadline.max(now) - now, self.next_state()).await
                }
                None => Some(self.next_state().await),
            };
            let Some((now, state)) = change else {
                return self.lasted(was, since);
            };
            // In a chip's peripheral the wait holds while its clock is stopped,
            // where the state goes on lasting.
            if deadline.is_some_and(|deadline| now > deadline) {
                return self.lasted(was, since);
            }
            if state == was {
                continue;
            }
            if was == LineState::Se0
                && let Some(start) = self.reset.take()
            {
                self.check_reset(start, now);
            }
            if self.suspended && was != LineState::J {
                let by = "USB, signalling on a suspended bus that is neither resume nor reset";
                self.cx.report(Finding::protocol(self.pins.dp, now, by));
                self.suspended = false;
                return Start::Resume;
            }
            if state == LineState::J
                && let Some(start) = self.resume.take()
            {
                self.check_resume(start);
            }
            match state {
                LineState::J => idle = Some((now, was == LineState::Se0)),
                LineState::K if !self.suspended => {
                    if let Some((since, after_se0)) = idle
                        && (after_se0 || bit_times(now - since) > LONGEST_RUN)
                    {
                        if after_se0 && now - since < bit_span(INTER_PACKET) {
                            let by = "USB TIPD, the inter-packet delay";
                            self.cx.report(Finding::protocol(self.pins.dp, now, by));
                        }
                        return Start::Packet(now);
                    }
                    idle = None;
                }
                _ => idle = None,
            }
            was = state;
            since = now;
        }
    }

    /// What the bus going on in `state` since `since` for as long as
    /// [`Transceiver::start_of_packet`] waits means.
    fn lasted(&mut self, state: LineState, since: Time) -> Start {
        match state {
            LineState::Se0 => {
                if self.role == Role::Host {
                    self.cx.unmodelled("a USB disconnect");
                }
                self.reset = Some(since);
                self.resume = None;
                self.suspended = false;
                Start::Reset
            }
            LineState::J => {
                self.suspended = true;
                Start::Suspend
            }
            LineState::K => {
                self.suspended = false;
                match self.role {
                    Role::Host => {
                        if since - self.last_change_before(since) < REMOTE_WAKEUP_IDLE {
                            let by = "USB TWTRSM, the idle time before remote wakeup";
                            self.cx.report(Finding::protocol(self.pins.dp, since, by));
                        }
                    }
                    Role::Device => self.resume = Some(since),
                }
                Start::Resume
            }
            LineState::Se1 => unreachable!("no wait for SE1 to last"),
        }
    }

    /// When the bus left the SE0 that started at `since`: when D+ or D−
    /// first went to anything but low after it.
    fn end_of_se0(&self, since: Time) -> Time {
        let left = |net| {
            self.cx.nets(|nets| {
                let after = (Bound::Excluded(since), Bound::Unbounded);
                nets.changes_in(net, after).find(|change| change.to != Level::Low).map(|c| c.time)
            })
        };
        let (dp, dm) = (left(self.pins.dp), left(self.pins.dm));
        dp.into_iter().chain(dm).min().expect("the bus has left SE0")
    }

    /// Check that a reset from `since` to `end` lasted as long as section
    /// 7.1.7.5 asks.
    fn check_reset(&self, since: Time, end: Time) {
        if end - since < RESET {
            let by = "USB TDRST, the duration of a reset";
            self.cx.report(Finding::protocol(self.pins.dp, end, by));
        }
    }

    /// Check the resume signalling that started at `start` and has ended,
    /// as a device sees it: K for at least 20 ms, then a low-speed EOP
    /// (section 7.1.7.7).
    fn check_resume(&self, start: Time) {
        let report = |at: Time, by| self.cx.report(Finding::protocol(self.pins.dp, at, by));
        let k_end = self.next_change(start).expect("the resume has ended");
        if k_end - start < RESUME {
            report(k_end, "USB TDRSMDN, the duration of resume signalling from the host");
        }
        let eop = self.state_at(k_end) == LineState::Se0
            && self.next_change(k_end).is_some_and(|end| {
                if !(LOW_SPEED_EOP_SE0.0..=LOW_SPEED_EOP_SE0.1).contains(&(end - k_end)) {
                    let by = "USB TLEOPT, the SE0 of the low-speed EOP that ends resume signalling";
                    report(end, by);
                }
                self.state_at(end) == LineState::J
            });
        if !eop {
            report(k_end, "USB, resume signalling that does not end with a low-speed EOP");
        }
    }

    /// The first time after `after` that D+ or D− changed, if one has.
    fn next_change(&self, after: Time) -> Option<Time> {
        let next = |net| {
            self.cx.nets(|nets| {
                let after = (Bound::Excluded(after), Bound::Unbounded);
                nets.changes_in(net, after).next().map(|change| change.time)
            })
        };
        next(self.pins.dp).into_iter().chain(next(self.pins.dm)).min()
    }

    /// The last time before `before` that D+ or D− changed, or zero.
    fn last_change_before(&self, before: Time) -> Time {
        let last = |net| {
            self.cx
                .nets(|nets| nets.changes_in(net, ..before).next_back().map(|change| change.time))
        };
        last(self.pins.dp).into_iter().chain(last(self.pins.dm)).max().unwrap_or(Time::ZERO)
    }

    /// The state of the bus at `at`, from the history of its lines.
    fn state_at(&self, at: Time) -> LineState {
        let high = |net| self.cx.nets(|nets| nets.level_at(net, at)) == Level::High;
        match (high(self.pins.dp), high(self.pins.dm)) {
            (true, false) => LineState::J,
            (false, true) => LineState::K,
            (false, false) => LineState::Se0,
            (true, true) => LineState::Se1,
        }
    }

    /// Wait for D+ or D− to change, and return when and the state after.
    async fn next_state(&mut self) -> (Time, LineState) {
        let dp = pin!(self.cx.changed(self.pins.dp));
        let dm = pin!(self.cx.changed(self.pins.dm));
        first([dp, dm]).await;
        (self.cx.now(), self.line_state())
    }

    /// Check the transitions of a packet and its EOP against the limits on
    /// a source, as table 7-9 has them.
    fn check_timing(&self, transitions: &[Transition], eop: Transition, se0: Time) {
        let report = |at: Time, by| self.cx.report(Finding::protocol(self.pins.dp, at, by));
        for pair in transitions.windows(2) {
            if deviation(pair[0], pair[1]).abs() > NEXT_JITTER {
                report(pair[1].at, "USB TDJ1, source jitter to the next transition");
            }
        }
        for three in transitions.windows(3) {
            if deviation(three[0], three[2]).abs() > PAIRED_JITTER {
                report(three[2].at, "USB TDJ2, source jitter for paired transitions");
            }
        }
        let last = *transitions.last().expect("never empty");
        if !(EOP_SKEW.0..=EOP_SKEW.1).contains(&deviation(last, eop)) {
            report(eop.at, "USB TFDEOP, source jitter from a transition to the SE0 of an EOP");
        }
        if !(EOP_SE0.0..=EOP_SE0.1).contains(&se0) {
            report(eop.at + se0, "USB TFEOPT, the SE0 of an EOP");
        }
        let span = u128::from((eop.at - transitions[0].at).as_ps());
        let bits = u128::from(eop.bits) * PS_PER_SECOND as u128;
        let (slowest, fastest) = (u128::from(DATA_RATE.0), u128::from(DATA_RATE.1));
        if bits < span * slowest || bits > span * fastest {
            report(eop.at, "USB TFDRATE, the full-speed data rate");
        }
    }

    /// Report what is wrong with a packet, or fault if it is not modelled,
    /// and return it.
    fn reject(&self, error: PacketError) -> PacketError {
        match error {
            PacketError::Unmodelled(what) => self.cx.unmodelled(what),
            _ => self.cx.report(Finding::protocol(self.pins.dp, self.cx.now(), error.describe())),
        }
        error
    }
}

/// The span of `bits` bit times.
fn bit_span(bits: u64) -> Time {
    Clock::new(BIT_RATE).time_of_edge(bits)
}

/// The whole number of bit times nearest to `span`.
fn bit_times(span: Time) -> u64 {
    let ps = u128::from(span.as_ps());
    let bits = (ps * u128::from(BIT_RATE) + PS_PER_SECOND as u128 / 2) / PS_PER_SECOND as u128;
    u64::try_from(bits).expect("a span of the simulation's time")
}

/// How far, in picoseconds, the time from one transition to another is off
/// the bit times between them: positive if late.
fn deviation(from: Transition, to: Transition) -> i128 {
    let span = i128::from((to.at - from.at).as_ps());
    let bits = i128::from(to.bits - from.bits);
    (span * BIT_RATE as i128 - bits * PS_PER_SECOND) / BIT_RATE as i128
}
