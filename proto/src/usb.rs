//! USB at low, full and high speed: what hosts, devices and the USB controllers
//! of chips share to take part in its transfers.
//!
//! Written from the USB 2.0 specification of 27 April 2000. It has three
//! speeds: low speed, 1.5 Mb/s, full speed, 12 Mb/s, and high speed, 480 Mb/s.
//! A [`Connection`] says which of the first two the bus has, and whether its
//! end can go on to the third. [`packet`] has the packets, from their fields to
//! the J and K states they are sent as, and [`transaction`] the transactions
//! they make up.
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
//! [`Protocol`](microsim_core::FindingKind::Protocol) finding. At high speed it
//! checks the data rate and that each transition is within the eye pattern of
//! template 1 (section 7.1.2.2). A packet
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
//! # High speed
//!
//! A [`Connection`] that [`Connection::with_high_speed`] has made capable of it
//! starts at full speed. During a reset the two ends find out whether both are
//! capable (section 7.1.7.5): the device, in [`Transceiver::chirp`], drives K
//! with a current into D−, and the host answers with Ks and Js in turn. A
//! device that gets no answer stays at full speed, as on a host that is not
//! capable.
//!
//! From then on both ends hold each line to ground with 45 Ω, and the bus is
//! idle with both low. A packet is a current of 17.78 mA into D+ for J or D−
//! for K, which makes 400 mV. Receivers go by the squelch levels, 100 mV and
//! 150 mV. The model drives 800 mV through the 45 Ω of its own end, which is
//! the same.
//!
//! After 3 ms of idle bus both ends go back to full speed: a suspend shows as J
//! then, and a reset as SE0. A bus that was suspended at high speed resumes at
//! high speed. A host sees that the device has gone as the voltage doubles in
//! the long end of a start-of-frame packet: [`Transceiver::is_disconnected`].
//!
//! The levels are voltages, so both components need a supply with a source.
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
//! with the PRE packets that reach low-speed devices behind them, and split
//! transactions.

use std::future::{self, poll_fn};
use std::iter;
use std::ops::{Bound, RangeBounds};
use std::pin::{Pin, pin};
use std::task::Poll;

use microsim_core::Finding;
use microsim_core::sim::net::{
    Drive, DriverId, Electrical, InputId, Level, NetId, Nets, Threshold, Thresholds,
};
use microsim_core::sim::{Builder, Clock, TaskCx, Time, first};
use microsim_core::units::Voltage;
use packet::{HandshakePid, Packet, PacketError, Symbol, TokenPid};

use crate::Context;

/// The electrical characteristics of a transceiver's drivers on D+ and D-.
// TODO: the values from USB 2.0 section 7.1.1.1.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// What a receiver takes for low and high, VIL and VIH (section 7.1.4.1).
const THRESHOLDS: Thresholds =
    Thresholds { low: Threshold::volts(0.8), high: Threshold::volts(2.0) };

/// The drivers of a transceiver at high speed: 45 Ω to ground, and the same
/// from the voltage that it makes with its current of 17.78 mA (section 7.1.1).
const HIGH_SPEED: Electrical = Electrical { low: 45.0, high: 45.0, ..ELECTRICAL };
const HIGH_SPEED_DRIVE: Drive = Drive::Voltage(Voltage::from_mv(800));

/// The current that a device chirps with, which has only the 45 Ω of the host
/// as its load: 17.78 mA from a supply of 3.3 V, which makes 800 mV.
const CHIRP: Electrical = Electrical { high: 140.625, ..ELECTRICAL };
const CHIRP_DRIVE: Drive = Drive::Voltage(Voltage::from_mv(3300));

/// VHSSQ, below which a receiver at high speed sees no signal and above which
/// it does (section 7.1.7.2).
const SQUELCH: Thresholds = Thresholds { low: Threshold::volts(0.1), high: Threshold::volts(0.15) };

/// VHSDSC, the middle of 525 mV to 625 mV, above which a host takes its device
/// for gone (section 7.1.7.3).
const DISCONNECT: f64 = 0.575;

pub mod packet;
pub mod transaction;

#[cfg(test)]
mod tests;

/// The bit rate of full speed, 12 Mb/s (section 7.1.11).
pub const BIT_RATE: u64 = 12_000_000;

/// The bit rate of high speed, 480 Mb/s (section 7.1.11).
pub const HIGH_SPEED_BIT_RATE: u64 = 480_000_000;

/// The speed of the device on a bus, and of everything on it (section 7.1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Speed {
    /// 1.5 Mb/s, of a device that pulls D− up. J and K are the opposite of
    /// those of full speed (section 7.1.7.1).
    Low,
    /// 12 Mb/s, of a device that pulls D+ up.
    #[default]
    Full,
    /// 480 Mb/s, which a device that pulls D+ up and a host agree on during a
    /// reset (section 7.1.7.5).
    High,
}

impl Speed {
    /// The bits per second (section 7.1.11).
    pub const fn bit_rate(self) -> u64 {
        match self {
            Speed::Low => LOW_SPEED_BIT_RATE,
            Speed::Full => BIT_RATE,
            Speed::High => HIGH_SPEED_BIT_RATE,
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
            (Speed::High, _) => unreachable!("high speed has an eye pattern instead"),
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

const RESUME_BY: &str = "USB TDRSMDN, the duration of resume signalling from the host";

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

/// THSIPDOD, the least time between packets of different ends at high speed,
/// and THSIPDSD, that between two of the host, in bit times (section 7.1.18.2).
const HIGH_SPEED_TURNAROUND: u64 = 8;
const HIGH_SPEED_INTER_PACKET: u64 = 88;

/// The bit times after the end of a packet in which a response at high speed
/// must start: no fewer than 736 and no more than 816 (section 7.1.19.2).
const HIGH_SPEED_TIMEOUT: u64 = 736;

/// How far a transition may be off its time at high speed, in picoseconds:
/// 7.5% of a bit time, by template 1 of section 7.1.2.2.
const HIGH_SPEED_JITTER: i128 = 156;

/// THSDRAT, the data rate of high speed, which is within 500 ppm (section
/// 7.1.11).
const HIGH_SPEED_RATE: Limit<u64> =
    Limit { range: (479_760_000, 480_240_000), by: "USB THSDRAT, the high-speed data rate" };

/// TUCH, the least time of a device's chirp, and TUCHEND, when it has to be
/// over after the start of the reset (section 7.1.7.5, table 7-14). The model's
/// device chirps for [`DEVICE_CHIRP`].
const LEAST_DEVICE_CHIRP: Time = Time::from_ms(1);
const DEVICE_CHIRP_END: Time = Time::from_ms(7);
const DEVICE_CHIRP: Time = Time::from_ms(2);

/// TFILT, how long a chirp lasts before the other end takes it for one (section
/// 7.1.7.5).
const CHIRP_FILTER: Time = Time::from_ns(2500);

/// TWTDCH, the most time from the end of a device's chirp to the host's first.
const HOST_CHIRP_START: Time = Time::from_us(100);

/// TDCHBIT, how long each chirp of a host lasts. The model's host takes the
/// middle.
const HOST_CHIRP_BIT: (Time, Time) = (Time::from_us(40), Time::from_us(60));
const HOST_CHIRP: Time = Time::from_us(50);

/// TDCHSE0: a host ends its chirps 100 µs to 500 µs before the reset. The
/// model's host ends the chirp that it is at, and leaves this at the least.
const HOST_CHIRP_TAIL: Time = Time::from_us(200);

/// The Ks and Js that a device has to hear: K-J-K-J-K-J.
const HOST_CHIRPS: usize = 6;

/// TWTFS, how long a device waits for them after its own: 1.0 ms to 2.5 ms.
const CHIRP_WAIT: Time = Time::from_ms(2);

/// TWTRSTHS, when a device that has gone back to full speed looks whether the
/// bus is suspended or reset: 100 µs to 875 µs later (section 7.1.7.6).
const DEVICE_REVERTED: Time = Time::from_us(500);

/// How long after going back to full speed a host looks for its device (section
/// 7.1.7.6.1).
const HOST_REVERTED: Time = Time::from_ms(1);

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

/// What a [`Connection`] needs for high speed.
#[derive(Clone, Copy, Debug)]
struct HighSpeed {
    /// D+ and D−, as a receiver with squelch sees them.
    lines: [Line; 2],
    /// The terminations of D+ and D−, which are its drivers too.
    data: [DriverId; 2],
    /// What a device chirps with, on D−.
    chirp: DriverId,
    /// The pull-up of a device.
    pull_up: Option<DriverId>,
    gnd: NetId,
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
    high_speed: Option<HighSpeed>,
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
        Connection {
            pins,
            lines,
            by,
            dp,
            dm,
            dp_resume,
            dm_resume,
            speed: Speed::Full,
            high_speed: None,
        }
    }

    /// The same connection to a bus at `speed`, which is full speed otherwise.
    ///
    /// # Panics
    ///
    /// For high speed, which [`Connection::with_high_speed`] is for.
    pub fn with_speed(self, speed: Speed) -> Connection {
        assert!(speed != Speed::High, "a bus gets to high speed from full speed");
        Connection { speed, ..self }
    }

    /// The same connection for an end that is capable of high speed. A device
    /// gives the driver of its `pull_up` on D+, which the [`Transceiver`]
    /// disconnects at high speed, and connects again. Until then it is the
    /// device's own. A port that can be either end gives it too, as a
    /// [`Role::Host`] leaves it alone.
    pub fn with_high_speed(self, sim: &mut Builder, pull_up: Option<DriverId>) -> Connection {
        let Pins { dp, dm } = self.pins;
        let rails = sim.rails(sim.component()).expect("a driver was added, which needs rails");
        let now = sim.now();
        let lines = [dp, dm].map(|net| {
            let thresholds = SQUELCH.always().to_vec();
            Line { net, input: sim.nets_mut().input_add(net, rails, thresholds, now) }
        });
        let data = [dp, dm].map(|net| sim.driver_add(net, HIGH_SPEED));
        let chirp = sim.driver_add(dm, CHIRP);
        let high_speed = HighSpeed { lines, data, chirp, pull_up, gnd: rails.gnd };
        Connection { high_speed: Some(high_speed), ..self }
    }

    /// The same connection for an end that is not capable of high speed, as one
    /// whose firmware has it stay at full speed.
    pub fn without_high_speed(self) -> Connection {
        Connection { high_speed: None, ..self }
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
        if let Some(HighSpeed { data: [dp, dm], chirp, .. }) = self.high_speed {
            for driver in [dp, dm, chirp] {
                cx.drive(driver, Drive::HighZ);
            }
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
    /// cable, as cables are not modelled. A host has 7.5. At high speed both
    /// have 192 (section 7.1.18.2).
    fn response_limit(self, speed: Speed) -> (u64, &'static str) {
        match self {
            _ if speed == Speed::High => {
                (384, "USB THSRSPIPD1, the inter-packet delay of a high-speed response")
            }
            Role::Host => (13, "USB TRSPIPD1, the inter-packet delay of a device's response"),
            Role::Device => (15, "USB, the inter-packet delay of a host's response"),
        }
    }
}

/// The state of the bus (section 7.1.7.1, table 7-2). J and K are as at full
/// speed here, and the opposite at low speed. At high speed they are the same
/// with other levels (section 7.1.7.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineState {
    /// D+ high and D− low: J, and idle when nothing drives the bus.
    J,
    /// D+ low and D− high.
    K,
    /// Both low: single-ended zero, and idle at high speed.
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
            (LineState::J, Speed::High) => (HIGH_SPEED_DRIVE, Drive::Low),
            (LineState::K, Speed::High) => (Drive::Low, HIGH_SPEED_DRIVE),
            (LineState::Se0, _) => (Drive::Low, Drive::Low),
            (LineState::Se1, Speed::High) => (HIGH_SPEED_DRIVE, HIGH_SPEED_DRIVE),
            (LineState::Se1, _) => (Drive::High, Drive::High),
        }
    }

    /// The state at `speed` with D+ and D− high or not.
    fn of(speed: Speed, dp: bool, dm: bool) -> LineState {
        match (dp, dm, speed) {
            (true, false, Speed::Full | Speed::High) | (false, true, Speed::Low) => LineState::J,
            (false, true, Speed::Full | Speed::High) | (true, false, Speed::Low) => LineState::K,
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

/// A test mode of a port at high speed (section 7.1.20).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TestMode {
    /// Test_J: the bus stays at J.
    J,
    /// Test_K: the bus stays at K.
    K,
    /// Test_SE0_NAK: the port listens. A device answers every IN with NAK.
    Se0Nak,
    /// Test_Packet: the port sends one packet again and again.
    Packet,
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
    /// What the bus is at now.
    speed: Speed,
    /// When the last packet that this transceiver sent or received ended:
    /// when its EOP went from SE0 to J.
    last_end: Option<Time>,
    /// Whether this transceiver sent that packet.
    is_last_sent: bool,
    /// When the SE0 of the last reset that this transceiver heard started,
    /// until it has seen the reset end.
    reset: Option<Time>,
    /// Whether the bus has been idle for long enough to suspend, and has
    /// not resumed since.
    suspended: bool,
    /// When the K of resume signalling started, if a device's transceiver
    /// has yet to see it end.
    resume: Option<Time>,
    /// Since when the bus was idle at high speed, if this end has gone back to
    /// full speed for that and has yet to look what it means.
    reverted: Option<Time>,
    /// The bus is suspended, and was at high speed before, where it was idle
    /// since then.
    was_high_speed: Option<Time>,
    /// The voltage in the last start-of-frame packet was that of a bus without
    /// a device.
    is_disconnected: bool,
    /// A port in a test mode stays at high speed on a bus that is idle.
    is_testing: bool,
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
            speed: connection.speed,
            last_end: None,
            is_last_sent: false,
            reset: None,
            suspended: false,
            resume: None,
            reverted: None,
            was_high_speed: None,
            is_disconnected: false,
            is_testing: false,
        }
    }

    /// The speed of the bus now. It is high speed from the end of a reset in
    /// which both ends were capable of it, until the bus is suspended or reset.
    pub fn speed(&self) -> Speed {
        self.speed
    }

    /// Whether the last start-of-frame packet that a host sent at high speed
    /// found no device on the bus (section 7.1.7.3).
    pub fn is_disconnected(&self) -> bool {
        self.is_disconnected
    }

    /// What it has for high speed.
    fn high_speed(&self) -> HighSpeed {
        self.connection.high_speed.expect("a bus is at high speed only with what that needs")
    }

    /// Drive D+ and D− to `state` at high speed, where SE0 is the terminations.
    fn high_speed_drive(&self, state: LineState) {
        let (dp, dm) = state.drives(Speed::High);
        let [data_dp, data_dm] = self.high_speed().data;
        self.cx.drive(data_dp, dp);
        self.cx.drive(data_dm, dm);
    }

    /// Go to high speed, whose idle state is the same as SE0.
    fn high_speed_enter(&mut self) {
        self.high_speed_drive(LineState::Se0);
        self.pull_up_drive(Drive::HighZ);
        self.speed = Speed::High;
        (self.suspended, self.was_high_speed) = (false, None);
        (self.reset, self.resume, self.reverted, self.last_end) = (None, None, None, None);
        self.is_disconnected = false;
    }

    /// Go back to full speed, with the pull-up of a device. A host does so once
    /// its device is gone.
    pub fn high_speed_leave(&mut self) {
        let Some(high_speed) = self.connection.high_speed else { return };
        for driver in high_speed.data {
            self.cx.drive(driver, Drive::HighZ);
        }
        self.pull_up_drive(Drive::PullUp);
        self.speed = self.connection.speed;
        (self.last_end, self.is_disconnected) = (None, false);
    }

    /// Drive the pull-up of a device.
    fn pull_up_drive(&self, drive: Drive) {
        let pull_up = self.connection.high_speed.and_then(|high_speed| high_speed.pull_up);
        if let Some(pull_up) = pull_up.filter(|_| self.role == Role::Device) {
            self.cx.drive(pull_up, drive);
        }
    }

    /// D+ and D− as it reads them at the speed of the bus.
    fn lines(&self) -> [Line; 2] {
        match self.speed {
            Speed::High => self.high_speed().lines,
            Speed::Low | Speed::Full => self.connection.lines,
        }
    }

    /// The bit times from the end of the last packet to the start of the next
    /// that this transceiver sends, at the least (section 7.1.18).
    fn gap(&self) -> u64 {
        match self.speed {
            Speed::High if self.is_last_sent => HIGH_SPEED_INTER_PACKET,
            Speed::High => HIGH_SPEED_TURNAROUND,
            Speed::Low | Speed::Full => INTER_PACKET,
        }
    }

    /// When the bus allows this transceiver to send its next packet, which is
    /// zero if it has sent or received none yet.
    pub fn next_start(&self) -> Time {
        self.last_end.map_or(Time::ZERO, |end| end + self.speed.bits(self.gap()))
    }

    /// Drive D+ and D− to `state`.
    fn drive(&self, state: LineState) {
        if self.speed == Speed::High {
            return self.high_speed_drive(state);
        }
        let (dp, dm) = state.drives(self.speed);
        self.cx.drive(self.connection.dp, dp);
        self.cx.drive(self.connection.dm, dm);
    }

    fn release(&self) {
        if self.speed == Speed::High {
            return self.high_speed_drive(LineState::Se0);
        }
        self.cx.drive(self.connection.dp, Drive::HighZ);
        self.cx.drive(self.connection.dm, Drive::HighZ);
    }

    /// Drive D+ and D− to `state` with the drivers for resume signalling.
    fn drive_resume(&self, state: LineState) {
        let (dp, dm) = state.drives(self.speed);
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
        let [dp, dm] = self.lines().map(|line| self.is_high(line));
        LineState::of(self.speed, dp, dm)
    }

    /// When the last packet that this transceiver sent or received ended:
    /// when its EOP went from SE0 to J.
    pub fn last_end(&self) -> Option<Time> {
        self.last_end
    }

    /// Send a packet as soon after the last one sent or received as the bus
    /// allows: two bit times after its end (section 7.1.18.1), and at high
    /// speed 8, or 88 after one that it sent itself (section 7.1.18.2). Returns
    /// at the end of its EOP, with the bus let go.
    pub async fn send_next(&mut self, packet: &Packet) {
        self.cx.until(self.next_start()).await;
        self.send(packet).await;
    }

    /// Send a packet. Returns at the end of its EOP, with the bus let go.
    pub async fn send(&mut self, packet: &Packet) {
        self.bytes_send(&packet.to_bytes()).await;
    }

    /// Send the bytes of a packet, from its PID to its CRC, whatever they
    /// are. Returns at the end of its EOP, with the bus let go.
    pub async fn bytes_send(&mut self, bytes: &[u8]) {
        match self.speed {
            Speed::High => self.symbols_send(&packet::high_speed::encode(bytes)).await,
            Speed::Low | Speed::Full => self.symbols_send(&packet::encode(bytes)).await,
        }
    }

    /// Send the symbols of a packet, from SYNC on, and an EOP. At high speed
    /// the symbols have the EOP in them. Returns at the end of the EOP, with
    /// the bus let go.
    pub async fn symbols_send(&mut self, symbols: &[Symbol]) {
        let eop: &[LineState] = match self.speed {
            Speed::High => &[],
            Speed::Low | Speed::Full => &[LineState::Se0, LineState::Se0, LineState::J],
        };
        let states: Vec<LineState> =
            symbols.iter().map(|&symbol| symbol.into()).chain(eop.iter().copied()).collect();
        self.states_send(&states).await;
    }

    /// Send a low-speed keep-alive, an EOP on its own, which a host has at the
    /// start of each frame at low speed instead of a start-of-frame packet
    /// (sections 7.1.7.6 and 11.8.4.1). Otherwise as
    /// [`Transceiver::send_next`].
    pub async fn keep_alive_send(&mut self) {
        self.cx.until(self.next_start()).await;
        self.symbols_send(&[]).await;
    }

    /// Drive SE0 for `span`, as a host resets the device on the bus
    /// (section 7.1.7.5). Returns at its end, with the bus let go and no
    /// longer suspended.
    ///
    /// A host that is capable of high speed listens for the chirp of a device
    /// that is too, and answers it. The bus is at high speed then.
    pub async fn reset_send(&mut self, span: Time) {
        let cx = self.cx;
        let tail = (HOST_CHIRP + HOST_CHIRP_TAIL).min(span);
        self.reset_run(cx.delay(span - tail), tail).await;
    }

    /// Drive SE0 until `done`, as [`Transceiver::reset_send`] does for a span:
    /// for a host whose firmware ends the reset. With a high-speed device it
    /// takes up to 250 µs more, for the end of the chirps.
    pub async fn reset_send_until(&mut self, done: impl Future<Output = ()>) {
        self.reset_run(done, Time::ZERO).await;
    }

    /// Reset the device until `tail` after `done`.
    async fn reset_run(&mut self, done: impl Future<Output = ()>, tail: Time) {
        let start = self.cx.now();
        let is_capable =
            self.connection.high_speed.is_some() && self.connection.speed != Speed::Low;
        let mut done = pin!(done);
        let mut is_high_speed = false;
        // Not by the push-pull drivers, as a device may chirp against it.
        if is_capable {
            self.speed = Speed::Full;
            self.high_speed_drive(LineState::Se0);
            is_high_speed = either(done.as_mut(), self.device_chirp_hear(start)).await.is_some();
        } else {
            self.drive_resume(LineState::Se0);
            done.as_mut().await;
        }
        if is_high_speed {
            let chirps = async {
                for state in [LineState::K, LineState::J].into_iter().cycle() {
                    self.high_speed_drive(state);
                    self.cx.delay(HOST_CHIRP).await;
                }
            };
            either(done.as_mut(), chirps).await;
            let ended = self.cx.now();
            // The chirp that it is at lasts on.
            let last = self.lines().iter().map(|&line| self.changed_at(line)).max();
            self.cx.until(last.unwrap_or(ended) + HOST_CHIRP).await;
            self.high_speed_drive(LineState::Se0);
            let end = (ended + tail).max(self.cx.now() + HOST_CHIRP_TAIL);
            self.cx.until(end).await;
            return self.high_speed_enter();
        }
        self.cx.delay(tail).await;
        if is_capable {
            self.high_speed_leave();
        }
        self.resume_release();
        self.last_end = None;
        (self.suspended, self.was_high_speed, self.reverted) = (false, None, None);
    }

    /// The state of the lines as a receiver of chirps sees it.
    fn chirp_state(&self) -> LineState {
        let [dp, dm] = self.high_speed().lines.map(|line| self.is_high(line));
        LineState::of(Speed::High, dp, dm)
    }

    /// Wait for the end of a device's chirp, in a reset that started at
    /// `start`.
    async fn device_chirp_hear(&self, start: Time) {
        let mut since = None;
        loop {
            let (now, state) = self.next_chirp().await;
            if state == LineState::K {
                since.get_or_insert(now);
                continue;
            }
            let Some(span) = since.take().map(|since| now - since) else { continue };
            if span < CHIRP_FILTER {
                continue;
            }
            let report = |by| self.cx.report(Finding::protocol(self.pins.dm, now, by));
            if span < LEAST_DEVICE_CHIRP {
                report("USB TUCH, the duration of a device's chirp");
            }
            if now - start > DEVICE_CHIRP_END {
                report("USB TUCHEND, the time by which a device's chirp has to end");
            }
            return;
        }
    }

    /// Wait for D+ or D− to change, and return when and the state after, as a
    /// receiver of chirps sees it.
    async fn next_chirp(&self) -> (Time, LineState) {
        let dp = pin!(self.cx.changed(self.pins.dp));
        let dm = pin!(self.cx.changed(self.pins.dm));
        first([dp, dm]).await;
        (self.cx.now(), self.chirp_state())
    }

    /// Ask the host for high speed during a reset, as a device does after
    /// [`Event::Reset`] (section 7.1.7.5). Returns the speed that the bus is at
    /// from then on.
    ///
    /// It is high speed if the host has answered, and this returns at the end
    /// of the host's chirps. Otherwise it returns 2 ms after the device's, with
    /// the reset going on. A device that is not capable of high speed does
    /// nothing.
    pub async fn chirp(&mut self) -> Speed {
        let Some(high_speed) = self.connection.high_speed else { return self.speed };
        self.cx.drive(high_speed.chirp, CHIRP_DRIVE);
        self.cx.delay(DEVICE_CHIRP).await;
        self.cx.drive(high_speed.chirp, Drive::HighZ);
        let cx = self.cx;
        if cx.within(CHIRP_WAIT, self.host_chirps_hear(cx.now())).await.is_none() {
            return self.speed;
        }
        self.high_speed_enter();
        // The host goes on for the rest of the reset. Each of its chirps ends
        // with the next.
        while cx.within(HOST_CHIRP_BIT.1, self.next_chirp()).await.is_some() {}
        self.speed
    }

    /// Wait for enough chirps of the host, after the device's, which ended at
    /// `end`.
    async fn host_chirps_hear(&self, end: Time) {
        let mut count = 0;
        let mut since = end;
        let mut was = LineState::Se0;
        let report = |at, by| self.cx.report(Finding::protocol(self.pins.dp, at, by));
        loop {
            let wanted = if count % 2 == 0 { LineState::K } else { LineState::J };
            let wait = self.cx.within(CHIRP_FILTER, self.next_chirp());
            // One counts once it has lasted for long enough.
            if was == wanted && wait.await.is_none() {
                count += 1;
                if count == HOST_CHIRPS {
                    return;
                }
                let _ = self.next_chirp().await;
            } else if was != wanted {
                let _ = self.next_chirp().await;
            }
            let (now, state) = (self.cx.now(), self.chirp_state());
            if state == was {
                continue;
            }
            if was == LineState::Se0 && state == LineState::K && count == 0 {
                if now - end > HOST_CHIRP_START {
                    report(now, "USB TWTDCH, the time from a device's chirp to the host's");
                }
            } else if !(HOST_CHIRP_BIT.0..=HOST_CHIRP_BIT.1).contains(&(now - since)) {
                report(now, "USB TDCHBIT, the duration of a host's chirp");
            }
            (was, since) = (state, now);
        }
    }

    /// Drive resume signalling, K, for `span`, to end a suspend (section
    /// 7.1.7.7). Returns at its end, with the bus let go.
    ///
    /// A host then ends it with a low-speed EOP: two low-speed bit times of
    /// SE0 and one of J. A bus that was at high speed before goes to its idle
    /// state instead. A device lets go, as its host takes over, and then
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
        if self.role == Role::Host && self.was_high_speed.is_some() {
            // Without the J at the end.
            self.high_speed_enter();
        } else if self.role == Role::Host {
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
        let clock = Clock::starting(self.speed.bit_rate(), self.cx.now());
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
        let count = states.len() as u64;
        if self.speed == Speed::High {
            // "when it has sent 32 bits without a transition, the disconnection
            // envelope detector's output must be sampled once during
            // transmission of the next 8 bits" (section 7.1.7.3).
            let run = states.iter().rev().take_while(|&&state| Some(state) == driven).count();
            if self.role == Role::Host && run > 32 {
                self.cx.until(clock.time_of_edge(count - 4)).await;
                self.is_disconnected = self.is_load_gone();
            }
            self.cx.until(clock.time_of_edge(count)).await;
            self.last_end = Some(self.cx.now());
        }
        self.is_last_sent = true;
        self.cx.until(clock.time_of_edge(count)).await;
        self.release();
    }

    /// Be in a test mode at high speed until the future is dropped, as it never
    /// returns (section 7.1.20). A device leaves its mode only when its power
    /// is cycled.
    ///
    /// # Panics
    ///
    /// If the bus is not at high speed.
    pub async fn test_run(&mut self, mode: TestMode) {
        assert_eq!(self.speed, Speed::High, "only a port at high speed has test modes");
        self.is_testing = true;
        match mode {
            TestMode::J => self.high_speed_drive(LineState::J),
            TestMode::K => self.high_speed_drive(LineState::K),
            TestMode::Se0Nak => loop {
                let event = self.next_event().await;
                let is_in =
                    matches!(event, Event::Packet(Ok(Packet::Token { pid: TokenPid::In, .. })));
                if is_in && self.role == Role::Device {
                    self.send_next(&Packet::Handshake(HandshakePid::Nak)).await;
                }
            },
            TestMode::Packet => loop {
                self.send_next(&Packet::test()).await;
            },
        }
        future::pending::<()>().await;
    }

    /// Whether a line is at more than the voltage of a bus with both ends.
    fn is_load_gone(&self) -> bool {
        let gnd = self.high_speed().gnd;
        let volts = |net| self.cx.nets(|nets| nets.voltage(net, gnd));
        [self.pins.dp, self.pins.dm].into_iter().filter_map(volts).any(|volts| volts > DISCONNECT)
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
        Packet::from_bytes_at(self.speed, &bytes).map_err(|error| self.reject(error))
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
    /// that packet (section 7.1.19.1), or 736 at high speed (section 7.1.19.2),
    /// at that time. One that starts later
    /// than the other end may take is a finding. Otherwise as
    /// [`Transceiver::receive`].
    ///
    /// # Panics
    ///
    /// If the transceiver has sent or received no packet.
    pub async fn response_receive(&mut self) -> Option<Result<Packet, PacketError>> {
        let bytes = self.response_bytes_receive().await?;
        Some(bytes.and_then(|bytes| {
            Packet::from_bytes_at(self.speed, &bytes).map_err(|error| self.reject(error))
        }))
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
        let timeout = if self.speed == Speed::High { HIGH_SPEED_TIMEOUT } else { TIMEOUT };
        let deadline = end + self.speed.bits(timeout);
        let now = self.cx.now();
        let wait = deadline.max(now) - now;
        let cx = self.cx;
        let Start::Packet(start) = cx.within(wait, self.start_of_packet()).await? else {
            return None;
        };
        let (half_bits, by) = self.role.response_limit(self.speed);
        if start - end > Clock::new(2 * self.speed.bit_rate()).time_of_edge(half_bits) {
            self.cx.report(Finding::protocol(self.pins.dp, start, by));
        }
        Some(self.rest_of_packet(start).await)
    }

    /// Take the packet that started at `start`.
    async fn packet(&mut self, start: Time) -> Result<Packet, PacketError> {
        let bytes = self.rest_of_packet(start).await?;
        Packet::from_bytes_at(self.speed, &bytes).map_err(|error| self.reject(error))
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
            symbols.extend(iter::repeat_n(state, self.speed.bits_in(now - since) as usize));
            let transition = Transition { at: now, bits: symbols.len() as u64 };
            state = match next {
                LineState::J => Symbol::J,
                LineState::K => Symbol::K,
                LineState::Se0 => break transition,
                LineState::Se1 => return Err(self.reject(PacketError::Se1)),
            };
            transitions.push(transition);
        };
        self.is_last_sent = false;
        if self.speed == Speed::High {
            self.last_end = Some(eop.at);
            self.high_speed_timing_check(&transitions, eop);
            return packet::high_speed::decode(&symbols).map_err(|error| self.reject(error));
        }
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
        if self.speed == Speed::High {
            return self.high_speed_start().await;
        }
        if let Some(since) = self.reverted {
            return self.reverted_look(since).await;
        }
        let mut was = self.line_state();
        let [dp_since, dm_since] = self.lines().map(|line| self.changed_at(line));
        let mut since = dp_since.max(dm_since);
        if was != LineState::Se0
            && let Some(start) = self.reset.take()
        {
            self.reset_check(start, self.end_of_se0(start));
        }
        if was == LineState::J {
            self.resume_end();
        }
        if was == LineState::Se0 && self.is_high_speed_resumed(since) {
            return self.high_speed_start().await;
        }
        // Only one line changes from SE0 to J.
        let mut idle = (was == LineState::J).then(|| (since, dp_since != dm_since));
        loop {
            let deadline = match was {
                LineState::Se0 if self.reset.is_none() => Some(since + RESET_DETECT),
                LineState::J if !self.suspended => Some(since + SUSPEND),
                LineState::K if self.suspended => Some(since + self.speed.bits(LONGEST_RUN + 1)),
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
                return self.woken_wrongly(now);
            }
            if state == LineState::J {
                self.resume_end();
            }
            if state == LineState::Se0 && self.is_high_speed_resumed(now) {
                return self.high_speed_start().await;
            }
            match state {
                LineState::J => idle = Some((now, was == LineState::Se0)),
                LineState::K if !self.suspended => {
                    if let Some((since, after_se0)) = idle
                        && (after_se0 || self.speed.bits_in(now - since) > LONGEST_RUN)
                    {
                        if after_se0 {
                            self.inter_packet_check(now, now - since);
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

    /// End a resume with J, if there was one, and check how long it lasted.
    fn resume_end(&mut self) {
        if let Some(start) = self.resume.take() {
            self.check_resume(start);
        }
    }

    /// Take the bus out of suspend at `now`, for a signal that is neither
    /// resume nor reset, which is a finding.
    fn woken_wrongly(&mut self, now: Time) -> Start {
        let by = "USB, signalling on a suspended bus that is neither resume nor reset";
        self.cx.report(Finding::protocol(self.pins.dp, now, by));
        self.suspended = false;
        Start::Resume
    }

    /// Check the `gap` between the last packet and the one that starts `now`.
    fn inter_packet_check(&self, now: Time, gap: Time) {
        if gap < self.speed.bits(INTER_PACKET) {
            let by = "USB TIPD, the inter-packet delay";
            self.cx.report(Finding::protocol(self.pins.dp, now, by));
        }
    }

    /// Whether the SE0 from `now` on ends the resume of a bus that was at high
    /// speed before its suspend, as a device sees it. The bus is at high speed
    /// again then (section 7.1.7.7).
    fn is_high_speed_resumed(&mut self, now: Time) -> bool {
        if self.was_high_speed.is_none() {
            return false;
        }
        let Some(start) = self.resume else { return false };
        if now - start < RESUME {
            self.cx.report(Finding::protocol(self.pins.dp, now, RESUME_BY));
        }
        self.high_speed_enter();
        true
    }

    /// Wait for the bus to go from idle to K at high speed, as
    /// [`Transceiver::start_of_packet`] does, or for it to be suspended or
    /// reset, which look the same until both ends are at full speed.
    async fn high_speed_start(&mut self) -> Start {
        let mut was = self.line_state();
        let mut since = self.lines().into_iter().map(|line| self.changed_at(line)).max();
        loop {
            let began = since.unwrap_or(Time::ZERO);
            let deadline = began + SUSPEND;
            let change = match was {
                LineState::Se0 if !self.is_testing => {
                    let now = self.cx.now();
                    let cx = self.cx;
                    cx.within(deadline.max(now) - now, self.next_state()).await
                }
                _ => Some(self.next_state().await),
            };
            let Some((now, state)) = change.filter(|&(now, _)| {
                // In a chip's peripheral the wait holds while its clock is
                // stopped.
                was != LineState::Se0 || self.is_testing || now <= deadline
            }) else {
                self.high_speed_leave();
                self.reverted = Some(began);
                return self.reverted_look(began).await;
            };
            if state == was {
                continue;
            }
            if (was, state) == (LineState::Se0, LineState::K) {
                let (least, by) = match self.role {
                    Role::Device if !self.is_last_sent => (
                        HIGH_SPEED_INTER_PACKET,
                        "USB THSIPDSD, the inter-packet delay between packets of the host",
                    ),
                    _ => (HIGH_SPEED_TURNAROUND, "USB THSIPDOD, the inter-packet delay"),
                };
                if self.last_end.is_some_and(|end| now - end < self.speed.bits(least)) {
                    self.cx.report(Finding::protocol(self.pins.dp, now, by));
                }
                return Start::Packet(now);
            }
            (was, since) = (state, Some(now));
        }
    }

    /// Look at a bus that was idle at high speed since `since`, now that this
    /// end is at full speed again: J is a suspend and SE0 a reset (section
    /// 7.1.7.6). To a host, which waits for longer, SE0 is a disconnect.
    async fn reverted_look(&mut self, since: Time) -> Start {
        let wait = if self.role == Role::Host { HOST_REVERTED } else { DEVICE_REVERTED };
        self.cx.until(since + SUSPEND + wait).await;
        self.reverted = None;
        match self.line_state() {
            LineState::Se0 => self.lasted(LineState::Se0, since),
            _ => {
                self.was_high_speed = Some(since);
                self.lasted(LineState::J, since)
            }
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
                (self.suspended, self.was_high_speed) = (false, None);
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
                        let idle_since =
                            self.was_high_speed.unwrap_or_else(|| self.last_change_before(since));
                        if since - idle_since < REMOTE_WAKEUP_IDLE {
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
        let left = self.lines().into_iter().filter_map(left).min();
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
            report(k_end, RESUME_BY);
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
        self.lines().into_iter().filter_map(next).min()
    }

    /// The last time before `before` that D+ or D− changed, or zero.
    fn last_change_before(&self, before: Time) -> Time {
        let last = |line: Line| self.cx.nets(|nets| line.last_in(nets, ..before));
        self.lines().into_iter().filter_map(last).max().unwrap_or(Time::ZERO)
    }

    /// The state of the bus at `at`, from the history of its lines.
    fn state_at(&self, at: Time) -> LineState {
        let levels = self.cx.nets(|nets| self.connection.levels(nets, at));
        let [dp, dm] = levels.map(|level| level == Level::High);
        LineState::of(self.speed, dp, dm)
    }

    /// Wait for D+ or D− to change, and return when and the state after.
    async fn next_state(&mut self) -> (Time, LineState) {
        let dp = pin!(self.cx.changed(self.pins.dp));
        let dm = pin!(self.cx.changed(self.pins.dm));
        first([dp, dm]).await;
        (self.cx.now(), self.line_state())
    }

    /// Check the transitions of a packet at high speed, and where it ended.
    fn high_speed_timing_check(&self, transitions: &[Transition], end: Transition) {
        let report = |at: Time, by| self.cx.report(Finding::protocol(self.pins.dp, at, by));
        let ends = transitions.iter().skip(1).chain([&end]);
        for (&from, &to) in transitions.iter().zip(ends) {
            if Speed::High.deviation(from, to).abs() > HIGH_SPEED_JITTER {
                report(to.at, "USB template 1, the eye pattern of a high-speed source");
            }
        }
        rate_check(&HIGH_SPEED_RATE, transitions[0], end, report);
    }

    /// Check the transitions of a packet and its EOP against the limits on
    /// a source at the other end, as tables 7-9 and 7-10 have them.
    fn timing_check(&self, transitions: &[Transition], eop: Transition, se0: Time) {
        let report = |at: Time, by| self.cx.report(Finding::protocol(self.pins.dp, at, by));
        let speed = self.speed;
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
        rate_check(&limits.rate, transitions[0], eop, report);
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

/// Check the average bit rate from `start` to `end`.
fn rate_check(
    limit: &Limit<u64>,
    start: Transition,
    end: Transition,
    report: impl Fn(Time, &'static str),
) {
    let span = u128::from((end.at - start.at).as_ps());
    let bits = u128::from(end.bits) * PS_PER_SECOND as u128;
    let (slowest, fastest) = limit.range;
    if bits < span * u128::from(slowest) || bits > span * u128::from(fastest) {
        report(end.at, limit.by);
    }
}

/// Run `future` until `done`, and return what it returned, if it did before.
async fn either<T>(
    mut done: Pin<&mut impl Future<Output = ()>>,
    future: impl Future<Output = T>,
) -> Option<T> {
    let mut future = pin!(future);
    poll_fn(|context| match future.as_mut().poll(context) {
        Poll::Ready(output) => Poll::Ready(Some(output)),
        Poll::Pending => done.as_mut().poll(context).map(|()| None),
    })
    .await
}
