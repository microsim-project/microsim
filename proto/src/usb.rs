//! USB at full and low speed: what hosts, devices and the USB controllers of
//! chips share to take part in its transfers.
//!
//! Written from the USB 2.0 specification of 27 April 2000. Of its three
//! speeds, full speed, 12 Mb/s, and low speed, 1.5 Mb/s, are modelled, and high
//! speed is not. A [`Connection`] says which the bus has. [`packet`] has the
//! packets, from their fields to the J and K states they are sent as, and
//! [`transaction`] the transactions they make up.
//!
//! # The bus
//!
//! The bus is two lines, D+ and D−. A [`Transceiver`] drives them push-pull
//! while it sends a packet, and lets go of them between packets. Then the
//! pull-up of the device, on D+ at full speed and on D− at low speed, and the
//! pull-downs of the host hold the bus in its idle state, J. The pulls are the
//! board's to add, as [`Pins`] says.
//!
//! A line that the host pulls down and the device up is read by its voltage. So
//! the pulls need their resistances then, and the board a source of its supply.
//! Without those, leave the host's pull-down of that line out.
//!
//! A packet starts with the bus leaving idle for K, the first bit of SYNC,
//! and ends with two bit times of SE0 and one of J: the end of packet, EOP
//! (section 7.1.7.4.1). The transceiver sends each bit time on an edge of
//! a clock of the bit rate that starts with the packet.
//!
//! # Checks
//!
//! The receiving transceiver checks what was sent against the limits of
//! tables 7-9 and 7-10 on its source: the jitter of each transition, the width
//! of the SE0 of the EOP and the data rate. A packet that misses one, or that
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
//! [`Transceiver::response_receive`] waits for the other end's response
//! for 16 bit times, the least that section 7.1.19.1 allows. A response
//! that starts later than the other end may take, and a packet that starts
//! less than two bit times after the last, are findings too.
//!
//! # Reset
//!
//! A host resets a device by driving SE0 for at least 10 ms
//! ([`Transceiver::reset_send`]). A device's transceiver takes SE0 that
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
//! awake, and at low speed a keep-alive, an EOP on its own
//! ([`Transceiver::keep_alive_send`]). On a suspended bus, K for longer than a
//! packet holds a state is resume signalling, and returns [`Event::Resume`].
//! Anything else that wakes the bus but a reset, such as a packet, is a
//! finding, as a device that has stopped its clock may miss it.
//!
//! A host resumes the bus with K for at least 20 ms and a low-speed EOP,
//! which a device checks. A device that wakes its host drives K for 1 to
//! 15 ms, after the bus has been idle for 5 ms, which the host checks, and
//! the host then takes over ([`Transceiver::resume_send`], section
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
//! which is off by more than table 7-9 allows at full speed.
//!
//! Not modelled: rise and fall times and the crossover of D+ and D−, which
//! change at once, the brief SE0 of a slow transition (TFST, TLST), and hubs,
//! with the PRE packets that reach low-speed devices behind them.

use std::iter;
use std::ops::{Bound, RangeBounds};
use std::pin::pin;

use microsim_core::Finding;
use microsim_core::sim::net::{
    Drive, DriverId, Electrical, InputId, Level, NetId, Nets, Threshold, Thresholds,
};
use microsim_core::sim::{Builder, Clock, TaskCx, Time, first};
use packet::{Packet, PacketError, Symbol};

use crate::Context;

/// The electrical characteristics of a transceiver's drivers on D+ and D-.
// TODO: the values from USB 2.0 section 7.1.1.1.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// What a receiver takes for low and high, VIL and VIH (section 7.1.4.1).
const THRESHOLDS: Thresholds =
    Thresholds { low: Threshold::volts(0.8), high: Threshold::volts(2.0) };

pub mod packet;
pub mod transaction;

#[cfg(test)]
mod tests;

/// The bit rate of full speed, 12 Mb/s (section 7.1.11).
pub const BIT_RATE: u64 = 12_000_000;

/// The speed of the device on a bus, and of everything on it (section 7.1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Speed {
    /// 1.5 Mb/s, of a device that pulls D− up. J and K are the opposite of
    /// those of full speed (section 7.1.7.1).
    Low,
    /// 12 Mb/s, of a device that pulls D+ up.
    #[default]
    Full,
}

impl Speed {
    /// The bits per second (section 7.1.11).
    pub const fn bit_rate(self) -> u64 {
        match self {
            Speed::Low => LOW_SPEED_BIT_RATE,
            Speed::Full => BIT_RATE,
        }
    }

    /// The span of `count` bit times.
    pub fn bits(self, count: u64) -> Time {
        Clock::new(self.bit_rate()).time_of_edge(count)
    }

    /// The whole number of bit times nearest to `span`.
    fn bits_in(self, span: Time) -> u64 {
        let ps = u128::from(span.as_ps());
        let second = PS_PER_SECOND as u128;
        let bits = (ps * u128::from(self.bit_rate()) + second / 2) / second;
        u64::try_from(bits).expect("a span of the simulation's time")
    }

    /// How far, in picoseconds, the time from one transition to another is off
    /// the bit times between them: positive if late.
    fn deviation(self, from: Transition, to: Transition) -> i128 {
        let span = i128::from((to.at - from.at).as_ps());
        let bits = i128::from(to.bits - from.bits);
        let rate = i128::from(self.bit_rate());
        (span * rate - bits * PS_PER_SECOND) / rate
    }

    /// The limits on what the end that `source` says sends.
    fn limits(self, source: Role) -> &'static Limits {
        match (self, source) {
            (Speed::Full, _) => &FULL_SPEED,
            (Speed::Low, Role::Device) => &LOW_SPEED_DEVICE,
            (Speed::Low, Role::Host) => &LOW_SPEED_HOST,
        }
    }
}

const PS_PER_SECOND: i128 = 1_000_000_000_000;

/// A limit on a source, and what a finding names it by.
struct Limit<T> {
    range: (T, T),
    by: &'static str,
}

/// The limits on the timing of a source (tables 7-9 and 7-10). Jitter is in
/// picoseconds.
struct Limits {
    /// How far a transition may be off a whole number of bit times after the
    /// last.
    next: Limit<i128>,
    /// How far a transition may be off a whole number of bit times after the
    /// last in the same direction.
    paired: Limit<i128>,
    /// How far the SE0 of an EOP may be off a whole number of bit times after
    /// the last transition. The specification gives none for a host at low
    /// speed.
    eop: Option<Limit<i128>>,
    /// The width of the SE0 of an EOP.
    se0: Limit<Time>,
    /// The average bit rate, in bits per second (section 7.1.11).
    rate: Limit<u64>,
}

/// Table 7-9.
static FULL_SPEED: Limits = Limits {
    next: Limit { range: (-3500, 3500), by: "USB TDJ1, source jitter to the next transition" },
    paired: Limit { range: (-4000, 4000), by: "USB TDJ2, source jitter for paired transitions" },
    eop: Some(Limit {
        range: (-2000, 5000),
        by: "USB TFDEOP, source jitter from a transition to the SE0 of an EOP",
    }),
    se0: Limit {
        range: (Time::from_ns(160), Time::from_ns(175)),
        by: "USB TFEOPT, the SE0 of an EOP",
    },
    rate: Limit { range: (11_970_000, 12_030_000), by: "USB TFDRATE, the full-speed data rate" },
};

const LOW_SPEED_SE0: Limit<Time> =
    Limit { range: LOW_SPEED_EOP_SE0, by: "USB TLEOPT, the SE0 of a low-speed EOP" };

const LOW_SPEED_RATE: Limit<u64> =
    Limit { range: (1_477_500, 1_522_500), by: "USB TLDRATE, the low-speed data rate" };

/// Table 7-10, a source whose port faces upstream.
static LOW_SPEED_DEVICE: Limits = Limits {
    next: Limit {
        range: (-95_000, 95_000),
        by: "USB TUDJ1, a low-speed device's jitter to the next transition",
    },
    paired: Limit {
        range: (-150_000, 150_000),
        by: "USB TUDJ2, a low-speed device's jitter for paired transitions",
    },
    eop: Some(Limit {
        range: (-40_000, 100_000),
        by: "USB TLDEOP, a low-speed device's jitter from a transition to the SE0 of an EOP",
    }),
    se0: LOW_SPEED_SE0,
    rate: LOW_SPEED_RATE,
};

/// Table 7-10, a source whose port faces downstream.
static LOW_SPEED_HOST: Limits = Limits {
    next: Limit {
        range: (-25_000, 25_000),
        by: "USB TDDJ1, a host's low-speed jitter to the next transition",
    },
    paired: Limit {
        range: (-14_000, 14_000),
        by: "USB TDDJ2, a host's low-speed jitter for paired transitions",
    },
    eop: None,
    se0: LOW_SPEED_SE0,
    rate: LOW_SPEED_RATE,
};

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

/// The bit rate of low speed, 1.5 Mb/s (section 7.1.11). An EOP of low speed
/// ends resume signalling from a host at full speed too.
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
/// and the 15 kΩ pull-downs of the host do (section 7.1.5.1). A low-speed
/// device pulls D− up instead.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub dp: NetId,
    pub dm: NetId,
}

/// D+ or D−, as a receiver sees it.
#[derive(Clone, Copy, Debug)]
struct Line {
    net: NetId,
    /// What reads the voltage where the level of the net does not say enough:
    /// where a host pulls a line down that a device pulls up.
    input: InputId,
}

impl Line {
    /// The level at `time`.
    fn level_at(self, nets: &Nets, time: Time) -> Level {
        match nets.level_at(self.net, time) {
            Level::Unknown => nets.reading_at(self.input, time),
            level => level,
        }
    }

    /// The level just before `time`.
    fn level_before(self, nets: &Nets, time: Time) -> Level {
        match nets.level_before(self.net, time) {
            Level::Unknown => nets.reading_before(self.input, time),
            level => level,
        }
    }

    /// When the level first changed in `range`, to one that `is_sought`.
    fn first_in(
        self,
        nets: &Nets,
        range: impl RangeBounds<Time> + Clone,
        is_sought: impl Fn(Level) -> bool,
    ) -> Option<Time> {
        let is_sought = |time: &Time| is_sought(self.level_at(nets, *time));
        let changes = self.changes_in(nets, range).into_iter();
        changes.filter_map(|mut times| times.find(is_sought)).min()
    }

    /// When the level last changed in `range`.
    fn last_in(self, nets: &Nets, range: impl RangeBounds<Time> + Clone) -> Option<Time> {
        let changes = self.changes_in(nets, range);
        changes.into_iter().filter_map(|mut times| times.next_back()).max()
    }

    /// When the level changed in `range`, oldest first: by a change of the
    /// net's level, and by one of its voltage alone, as behind a resistor.
    fn changes_in<'a>(
        self,
        nets: &'a Nets,
        range: impl RangeBounds<Time> + Clone,
    ) -> [impl DoubleEndedIterator<Item = Time> + 'a; 2] {
        let sources =
            [nets.changes_in(self.net, range.clone()), nets.reading_changes_in(self.input, range)];
        sources.map(|changes| {
            changes
                .map(|change| change.time)
                .filter(move |&time| self.level_at(nets, time) != self.level_before(nets, time))
        })
    }
}

/// The drivers and receivers that connect a transceiver to the bus, for
/// [`Transceiver::connect`].
///
/// A chip makes it as it is built, before its peripherals run.
#[derive(Clone, Copy, Debug)]
pub struct Connection {
    pins: Pins,
    /// D+ and D−.
    lines: [Line; 2],
    by: &'static str,
    dp: DriverId,
    dm: DriverId,
    /// Drivers for resume signalling, which may overlap: a host takes
    /// over the resume signalling of a device while the device still
    /// drives it (section 7.1.7.7).
    dp_resume: DriverId,
    dm_resume: DriverId,
    speed: Speed,
}

impl Connection {
    /// Add the drivers and receivers. `by` names the transceiver in findings,
    /// such as "a USB host".
    pub fn new(sim: &mut Builder, pins: Pins, by: &'static str) -> Connection {
        let mut driver = |net| sim.driver_add(net, ELECTRICAL);
        let (dp, dm) = (driver(pins.dp), driver(pins.dm));
        let (dp_resume, dm_resume) = (driver(pins.dp), driver(pins.dm));
        sim.push_pull(dp, by);
        sim.push_pull(dm, by);
        let rails = sim.rails(sim.component()).expect("a driver was added, which needs rails");
        let now = sim.now();
        let lines = [pins.dp, pins.dm].map(|net| {
            let thresholds = THRESHOLDS.always().to_vec();
            Line { net, input: sim.nets_mut().input_add(net, rails, thresholds, now) }
        });
        Connection { pins, lines, by, dp, dm, dp_resume, dm_resume, speed: Speed::Full }
    }

    /// The same connection to a bus at `speed`, which is full speed otherwise.
    pub fn with_speed(self, speed: Speed) -> Connection {
        Connection { speed, ..self }
    }

    /// The levels of D+ and D− at `time`, as a receiver sees them. A line that
    /// is pulled both ways is at the level that its voltage is, if the
    /// component's rails have a source.
    pub fn levels(&self, nets: &Nets, time: Time) -> [Level; 2] {
        self.lines.map(|line| line.level_at(nets, time))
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
    fn other(self) -> Role {
        match self {
            Role::Host => Role::Device,
            Role::Device => Role::Host,
        }
    }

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

/// The state of the bus (section 7.1.7.1, table 7-2). J and K are as at full
/// speed here, and the opposite at low speed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineState {
    /// D+ high and D− low: J, and idle when nothing drives the bus.
    J,
    /// D+ low and D− high.
    K,
    /// Both low: single-ended zero.
    Se0,
    /// Both high: single-ended one, which no driver sends.
    Se1,
}

impl LineState {
    /// What drives D+ and D− to the state at `speed`.
    fn drives(self, speed: Speed) -> (Drive, Drive) {
        match (self, speed) {
            (LineState::J, Speed::Full) | (LineState::K, Speed::Low) => (Drive::High, Drive::Low),
            (LineState::K, Speed::Full) | (LineState::J, Speed::Low) => (Drive::Low, Drive::High),
            (LineState::Se0, _) => (Drive::Low, Drive::Low),
            (LineState::Se1, _) => (Drive::High, Drive::High),
        }
    }

    /// The state at `speed` with D+ and D− high or not.
    fn of(speed: Speed, dp: bool, dm: bool) -> LineState {
        match (dp, dm, speed) {
            (true, false, Speed::Full) | (false, true, Speed::Low) => LineState::J,
            (false, true, Speed::Full) | (true, false, Speed::Low) => LineState::K,
            (false, false, _) => LineState::Se0,
            (true, true, _) => LineState::Se1,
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
        let (dp, dm) = state.drives(self.connection.speed);
        self.cx.drive(self.connection.dp, dp);
        self.cx.drive(self.connection.dm, dm);
    }

    fn release(&self) {
        self.cx.drive(self.connection.dp, Drive::HighZ);
        self.cx.drive(self.connection.dm, Drive::HighZ);
    }

    /// Drive D+ and D− to `state` with the drivers for resume signalling.
    fn drive_resume(&self, state: LineState) {
        let (dp, dm) = state.drives(self.connection.speed);
        self.cx.drive(self.connection.dp_resume, dp);
        self.cx.drive(self.connection.dm_resume, dm);
    }

    fn resume_release(&self) {
        self.cx.drive(self.connection.dp_resume, Drive::HighZ);
        self.cx.drive(self.connection.dm_resume, Drive::HighZ);
    }

    /// Whether `line` is high now. One that floats, or whose level nobody
    /// knows, reads as low and is a finding.
    fn is_high(&self, line: Line) -> bool {
        let now = self.cx.now();
        let level = self.cx.nets(|nets| line.level_at(nets, now));
        let by = self.connection.by;
        if let Some(finding) = Finding::unclear_input(level, line.net, now, by) {
            self.cx.report(finding);
        }
        level == Level::High
    }

    /// When the level of `line` last changed, or zero.
    fn changed_at(&self, line: Line) -> Time {
        let now = self.cx.now();
        self.cx.nets(|nets| line.last_in(nets, ..=now)).unwrap_or(Time::ZERO)
    }

    /// The state of the bus now. A line that floats, or whose level nobody
    /// knows, reads as low and is a finding.
    pub fn line_state(&self) -> LineState {
        let [dp, dm] = self.connection.lines.map(|line| self.is_high(line));
        LineState::of(self.connection.speed, dp, dm)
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
            self.cx.until(end + self.connection.speed.bits(INTER_PACKET)).await;
        }
        self.send(packet).await;
    }

    /// Send a packet. Returns at the end of its EOP, with the bus let go.
    pub async fn send(&mut self, packet: &Packet) {
        self.bytes_send(&packet.to_bytes()).await;
    }

    /// Send the bytes of a packet, from its PID to its CRC, whatever they
    /// are. Returns at the end of its EOP, with the bus let go.
    pub async fn bytes_send(&mut self, bytes: &[u8]) {
        self.symbols_send(&packet::encode(bytes)).await;
    }

    /// Send the symbols of a packet, from SYNC on, and an EOP. Returns at
    /// the end of the EOP, with the bus let go.
    pub async fn symbols_send(&mut self, symbols: &[Symbol]) {
        let eop = [LineState::Se0, LineState::Se0, LineState::J];
        let states: Vec<LineState> =
            symbols.iter().map(|&symbol| symbol.into()).chain(eop).collect();
        self.states_send(&states).await;
    }

    /// Send a low-speed keep-alive, an EOP on its own, which a host has at the
    /// start of each frame at low speed instead of a start-of-frame packet
    /// (sections 7.1.7.6 and 11.8.4.1). Otherwise as
    /// [`Transceiver::send_next`].
    pub async fn keep_alive_send(&mut self) {
        if let Some(end) = self.last_end {
            self.cx.until(end + self.connection.speed.bits(INTER_PACKET)).await;
        }
        self.symbols_send(&[]).await;
    }

    /// Drive SE0 for `span`, as a host resets the device on the bus
    /// (section 7.1.7.5). Returns at its end, with the bus let go and no
    /// longer suspended.
    pub async fn reset_send(&mut self, span: Time) {
        let cx = self.cx;
        self.reset_send_until(cx.delay(span)).await;
    }

    /// Drive SE0 until `done`, as [`Transceiver::reset_send`] does for a span:
    /// for a host whose firmware ends the reset.
    pub async fn reset_send_until(&mut self, done: impl Future<Output = ()>) {
        self.drive(LineState::Se0);
        done.await;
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
    pub async fn resume_send(&mut self, span: Time) {
        let cx = self.cx;
        self.resume_send_until(cx.delay(span)).await;
    }

    /// Drive resume signalling, K, until `done`, as
    /// [`Transceiver::resume_send`] does for a span: for a device whose
    /// firmware ends it.
    pub async fn resume_send_until(&mut self, done: impl Future<Output = ()>) {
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
        self.resume_release();
        self.suspended = false;
        self.last_end = None;
    }

    /// Drive the bus to each state for a bit time, from now, whatever they
    /// are. Returns after the last, with the bus let go.
    pub async fn states_send(&mut self, states: &[LineState]) {
        let clock = Clock::starting(self.connection.speed.bit_rate(), self.cx.now());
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
        let bytes = self.bytes_receive().await?;
        Packet::from_bytes(&bytes).map_err(|error| self.reject(error))
    }

    /// Wait for the next packet and take its bytes, from its PID to its
    /// CRC, without looking at them. Resets, suspends and resumes are
    /// passed over.
    ///
    /// A packet whose symbols have an error is a finding and is returned as
    /// the error.
    pub async fn bytes_receive(&mut self) -> Result<Vec<u8>, PacketError> {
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
    pub async fn response_receive(&mut self) -> Option<Result<Packet, PacketError>> {
        let bytes = self.response_bytes_receive().await?;
        Some(bytes.and_then(|bytes| Packet::from_bytes(&bytes).map_err(|error| self.reject(error))))
    }

    /// Wait for the response as [`Transceiver::response_receive`] does, and
    /// take its bytes as [`Transceiver::bytes_receive`] does, for a receiver
    /// that also takes data whose CRC finds an error, as one of isochronous
    /// data may.
    ///
    /// # Panics
    ///
    /// If the transceiver has sent or received no packet.
    pub async fn response_bytes_receive(&mut self) -> Option<Result<Vec<u8>, PacketError>> {
        let end = self.last_end.expect("a response follows a packet");
        let deadline = end + self.connection.speed.bits(TIMEOUT);
        let now = self.cx.now();
        let wait = deadline.max(now) - now;
        let cx = self.cx;
        let Start::Packet(start) = cx.within(wait, self.start_of_packet()).await? else {
            return None;
        };
        let (half_bits, by) = self.role.response_limit();
        if start - end > Clock::new(2 * self.connection.speed.bit_rate()).time_of_edge(half_bits) {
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
            symbols
                .extend(iter::repeat_n(state, self.connection.speed.bits_in(now - since) as usize));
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
        self.timing_check(&transitions, eop, end - eop.at);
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
        let [dp_since, dm_since] = self.connection.lines.map(|line| self.changed_at(line));
        let mut since = dp_since.max(dm_since);
        if was != LineState::Se0
            && let Some(start) = self.reset.take()
        {
            self.reset_check(start, self.end_of_se0(start));
        }
        if was == LineState::J
            && let Some(start) = self.resume.take()
        {
            self.check_resume(start);
        }
        // Only one line changes from SE0 to J.
        let mut idle = (was == LineState::J).then(|| (since, dp_since != dm_since));
        loop {
            let deadline = match was {
                LineState::Se0 if self.reset.is_none() => Some(since + RESET_DETECT),
                LineState::J if !self.suspended => Some(since + SUSPEND),
                LineState::K if self.suspended => {
                    Some(since + self.connection.speed.bits(LONGEST_RUN + 1))
                }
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
                self.reset_check(start, now);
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
                        && (after_se0 || self.connection.speed.bits_in(now - since) > LONGEST_RUN)
                    {
                        if after_se0 && now - since < self.connection.speed.bits(INTER_PACKET) {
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
        let left = |line: Line| {
            self.cx.nets(|nets| {
                let after = (Bound::Excluded(since), Bound::Unbounded);
                line.first_in(nets, after, |level| level != Level::Low)
            })
        };
        let left = self.connection.lines.into_iter().filter_map(left).min();
        left.expect("the bus has left SE0")
    }

    /// Check that a reset from `since` to `end` lasted as long as section
    /// 7.1.7.5 asks.
    fn reset_check(&self, since: Time, end: Time) {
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
        let next = |line: Line| {
            let after = (Bound::Excluded(after), Bound::Unbounded);
            self.cx.nets(|nets| line.first_in(nets, after, |_| true))
        };
        self.connection.lines.into_iter().filter_map(next).min()
    }

    /// The last time before `before` that D+ or D− changed, or zero.
    fn last_change_before(&self, before: Time) -> Time {
        let last = |line: Line| self.cx.nets(|nets| line.last_in(nets, ..before));
        self.connection.lines.into_iter().filter_map(last).max().unwrap_or(Time::ZERO)
    }

    /// The state of the bus at `at`, from the history of its lines.
    fn state_at(&self, at: Time) -> LineState {
        let levels = self.cx.nets(|nets| self.connection.levels(nets, at));
        let [dp, dm] = levels.map(|level| level == Level::High);
        LineState::of(self.connection.speed, dp, dm)
    }

    /// Wait for D+ or D− to change, and return when and the state after.
    async fn next_state(&mut self) -> (Time, LineState) {
        let dp = pin!(self.cx.changed(self.pins.dp));
        let dm = pin!(self.cx.changed(self.pins.dm));
        first([dp, dm]).await;
        (self.cx.now(), self.line_state())
    }

    /// Check the transitions of a packet and its EOP against the limits on
    /// a source at the other end, as tables 7-9 and 7-10 have them.
    fn timing_check(&self, transitions: &[Transition], eop: Transition, se0: Time) {
        let report = |at: Time, by| self.cx.report(Finding::protocol(self.pins.dp, at, by));
        let speed = self.connection.speed;
        let limits = speed.limits(self.role.other());
        let within = |limit: &Limit<i128>, from, to| {
            (limit.range.0..=limit.range.1).contains(&speed.deviation(from, to))
        };
        for pair in transitions.windows(2) {
            if !within(&limits.next, pair[0], pair[1]) {
                report(pair[1].at, limits.next.by);
            }
        }
        for three in transitions.windows(3) {
            if !within(&limits.paired, three[0], three[2]) {
                report(three[2].at, limits.paired.by);
            }
        }
        let last = *transitions.last().expect("never empty");
        if let Some(limit) = &limits.eop
            && !within(limit, last, eop)
        {
            report(eop.at, limit.by);
        }
        if !(limits.se0.range.0..=limits.se0.range.1).contains(&se0) {
            report(eop.at + se0, limits.se0.by);
        }
        let span = u128::from((eop.at - transitions[0].at).as_ps());
        let bits = u128::from(eop.bits) * PS_PER_SECOND as u128;
        let (slowest, fastest) = limits.rate.range;
        if bits < span * u128::from(slowest) || bits > span * u128::from(fastest) {
            report(eop.at, limits.rate.by);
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
