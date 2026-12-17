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
//! Not modelled: rise and fall times and the crossover of D+ and D−, which
//! change at once, the brief SE0 of a slow transition (TFST), and hubs.

use std::iter;

use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Clock, Sim, TaskCx, Time, first};
use microsim_core::{Fault, Finding};

use crate::{In, Out};
use packet::{Packet, PacketError, Symbol};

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
}

/// What [`Transceiver::start_of_packet`] waited for.
enum Start {
    /// A packet that started then.
    Packet(Time),
    Reset,
}

/// A transition of a packet being received: when, and how many bit times
/// of it came before.
#[derive(Clone, Copy, Debug)]
struct Transition {
    at: Time,
    bits: u64,
}

/// A connection to the bus that sends and receives packets. Its methods
/// are for use inside a task.
pub struct Transceiver {
    cx: TaskCx,
    pins: Pins,
    role: Role,
    /// When the last packet that this transceiver sent or received ended:
    /// when its EOP went from SE0 to J.
    last_end: Option<Time>,
    /// When the SE0 of the last reset that this transceiver heard started,
    /// until it has seen the reset end.
    reset: Option<Time>,
    dp: In,
    dm: In,
    dp_out: Out,
    dm_out: Out,
}

impl Transceiver {
    /// Connect to the bus at the end that `role` says. `by` names the
    /// transceiver in findings, such as "a USB host".
    pub fn new(sim: &mut Sim, pins: Pins, role: Role, by: &'static str) -> Transceiver {
        Transceiver {
            cx: sim.cx(),
            pins,
            role,
            last_end: None,
            reset: None,
            dp: In::new(sim, pins.dp).named(by),
            dm: In::new(sim, pins.dm).named(by),
            dp_out: Out::new(sim, pins.dp).push_pull(sim, by),
            dm_out: Out::new(sim, pins.dm).push_pull(sim, by),
        }
    }

    /// The state of the bus now. A line that floats, or whose level nobody
    /// knows, reads as low and is a finding.
    pub fn line_state(&self) -> LineState {
        match (self.dp.is_high(), self.dm.is_high()) {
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
    /// (section 7.1.7.5). Returns at its end, with the bus let go.
    pub async fn send_reset(&mut self, span: Time) {
        self.dp_out.set(false);
        self.dm_out.set(false);
        self.cx.delay(span).await;
        self.dp_out.release();
        self.dm_out.release();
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
            let (dp, dm) = match state {
                LineState::J => (true, false),
                LineState::K => (false, true),
                LineState::Se0 => (false, false),
                LineState::Se1 => (true, true),
            };
            self.dp_out.set(dp);
            self.dm_out.set(dm);
            driven = Some(state);
        }
        self.cx.until(clock.time_of_edge(states.len() as u64)).await;
        self.dp_out.release();
        self.dm_out.release();
    }

    /// Wait for the next packet or reset.
    ///
    /// A packet with an error is a finding and is returned as the error. A
    /// PID that full speed has no use for faults.
    pub async fn next_event(&mut self) -> Event {
        match self.start_of_packet().await {
            Start::Packet(start) => Event::Packet(self.packet(start).await),
            Start::Reset => Event::Reset,
        }
    }

    /// Wait for the next packet and take it, passing over resets.
    ///
    /// A packet with an error is a finding and is returned as the error. A
    /// PID that full speed has no use for faults.
    pub async fn receive(&mut self) -> Result<Packet, PacketError> {
        let bytes = self.receive_bytes().await?;
        Packet::from_bytes(&bytes).map_err(|error| self.reject(error))
    }

    /// Wait for the next packet and take its bytes, from its PID to its
    /// CRC, without looking at them. Resets are passed over.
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
        Some(self.packet(start).await)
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

    /// Wait for the bus to go from idle to K, and return when, or for SE0
    /// to last long enough to be a reset.
    ///
    /// J is idle if it followed SE0, as at the end of a packet or when a
    /// device attaches, or if it lasted longer than a packet holds a state.
    /// A packet that starts less than two bit times after the end of the
    /// last is a finding.
    async fn start_of_packet(&mut self) -> Start {
        let mut was = self.line_state();
        let last_change = self.dp.changed_at().max(self.dm.changed_at());
        if was != LineState::Se0
            && let Some(since) = self.reset.take()
        {
            self.check_reset(since, self.end_of_se0(since));
        }
        let mut idle = (was == LineState::J).then(|| {
            let (dp, dm) = (self.dp.changed_at(), self.dm.changed_at());
            (dp.max(dm), dm < dp)
        });
        let mut se0 = (was == LineState::Se0).then_some(last_change);
        loop {
            let (now, state) = match se0 {
                Some(since) if self.reset.is_none() => {
                    let now = self.cx.now();
                    let wait = (since + RESET_DETECT).max(now) - now;
                    let cx = self.cx;
                    match cx.within(wait, self.next_state()).await {
                        Some(change) => change,
                        None => {
                            if self.role == Role::Host {
                                self.cx.fault(Fault::Unmodelled { what: "a USB disconnect" });
                            }
                            self.reset = Some(since);
                            return Start::Reset;
                        }
                    }
                }
                _ => self.next_state().await,
            };
            if was == LineState::Se0
                && state != LineState::Se0
                && let Some(since) = self.reset.take()
            {
                self.check_reset(since, now);
            }
            se0 = None;
            match state {
                LineState::J => idle = Some((now, was == LineState::Se0)),
                LineState::K => {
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
                LineState::Se0 => {
                    idle = None;
                    se0 = Some(now);
                }
                LineState::Se1 => idle = None,
            }
            was = state;
        }
    }

    /// When the bus left the SE0 that started at `since`: when D+ or D−
    /// first went to anything but low after it.
    fn end_of_se0(&self, since: Time) -> Time {
        let left = |net| {
            self.cx.nets(|nets| {
                nets.history(net)
                    .iter()
                    .find(|&&(at, level)| at > since && level != Level::Low)
                    .map(|&(at, _)| at)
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

    /// Wait for D+ or D− to change, and return when and the state after.
    async fn next_state(&mut self) -> (Time, LineState) {
        first([self.dp.changed(), self.dm.changed()]).await;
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
            PacketError::Unmodelled(what) => self.cx.fault(Fault::Unmodelled { what }),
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
