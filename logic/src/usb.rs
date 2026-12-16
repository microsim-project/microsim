//! USB at full speed: what hosts, devices and the USB controllers of chips
//! share to take part in its transfers.
//!
//! Written from the USB 2.0 specification of 27 April 2000. Of its three
//! speeds, only full speed, 12 Mb/s, is modelled: low speed and high speed
//! are not. [`packet`] has the packets, from their fields to the J and K
//! states they are sent as.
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
//! Not modelled: rise and fall times and the crossover of D+ and D−, which
//! change at once, the brief SE0 of a slow transition (TFST), and hubs.

use std::iter;

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Clock, Sim, TaskCx, Time, first};
use microsim_core::{Fault, Finding};

use crate::{In, Out};
use packet::{Packet, PacketError, Symbol};

pub mod packet;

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
    dp: In,
    dm: In,
    dp_out: Out,
    dm_out: Out,
}

impl Transceiver {
    /// Connect to the bus. `by` names the transceiver in findings, such as
    /// "a USB host".
    pub fn new(sim: &mut Sim, pins: Pins, by: &'static str) -> Transceiver {
        Transceiver {
            cx: sim.cx(),
            pins,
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

    /// Wait for the next packet and take it.
    ///
    /// A packet with an error is a finding and is returned as the error. A
    /// PID that full speed has no use for faults.
    pub async fn receive(&mut self) -> Result<Packet, PacketError> {
        let bytes = self.receive_bytes().await?;
        Packet::from_bytes(&bytes).map_err(|error| self.reject(error))
    }

    /// Wait for the next packet and take its bytes, from its PID to its
    /// CRC, without looking at them.
    ///
    /// A packet whose symbols have an error is a finding and is returned as
    /// the error.
    pub async fn receive_bytes(&mut self) -> Result<Vec<u8>, PacketError> {
        let start = self.start_of_packet().await;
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
        self.check_timing(&transitions, eop, end - eop.at);
        match after {
            LineState::J => packet::decode(&symbols).map_err(|error| self.reject(error)),
            LineState::Se1 => Err(self.reject(PacketError::Se1)),
            _ => Err(self.reject(PacketError::Eop)),
        }
    }

    /// Wait for the bus to go from idle to K, and return when.
    ///
    /// J is idle if it followed SE0, as at the end of a packet or when a
    /// device attaches, or if it lasted longer than a packet holds a state.
    async fn start_of_packet(&mut self) -> Time {
        let mut was = self.line_state();
        let mut idle = (was == LineState::J).then(|| {
            let (dp, dm) = (self.dp.changed_at(), self.dm.changed_at());
            (dp.max(dm), dm < dp)
        });
        loop {
            let (now, state) = self.next_state().await;
            match state {
                LineState::J => idle = Some((now, was == LineState::Se0)),
                LineState::K => {
                    if let Some((since, after_se0)) = idle
                        && (after_se0 || bit_times(now - since) > LONGEST_RUN)
                    {
                        return now;
                    }
                    idle = None;
                }
                _ => idle = None,
            }
            was = state;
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
