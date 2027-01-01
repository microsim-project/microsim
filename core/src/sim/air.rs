//! The air that the radios of a simulation share.
//!
//! It is a medium, as a net is, and not a protocol. It knows who sends which
//! bits when, at which frequency, power and modulation, and how much of a
//! signal is lost on the way to another radio. What a receiver makes of that is
//! its own affair: how weak a signal it takes, how much interference it bears,
//! and what the bits mean.
//!
//! A radio has no name here but that of its [component](ComponentId): each
//! has one antenna, which sends one signal at a time.
//!
//! # Sending
//!
//! A sender starts a [`Carrier`], adds bits to it, and ends it. It may leave
//! gaps between the bits, in which the carrier is on the air and says nothing.
//!
//! It adds bits once they have been sent, at most eight at once. So nobody can
//! see a bit before its end, nor know how long a transmission is going to be,
//! and a receiver that has heard nothing for eight bits knows that there is a
//! gap. As with a net, a change is seen by nothing that runs in the same round.
//!
//! # Receiving
//!
//! A receiver waits with [`TaskCx::air_changed`](super::TaskCx::air_changed), or
//! in a chip with [`Cx::air_changed`](crate::peripheral::task::Cx::air_changed),
//! and looks at the [`Transmission`]s. How strong one is where the receiver is
//! says [`Air::received`].
//!
//! Signals take no time to arrive.
//!
//! ```
//! # use microsim_core::sim::{Sim, Time, air::{Carrier, Modulation}};
//! # use microsim_core::units::Frequency;
//! let mut sim = Sim::new();
//! sim.component_build("TX", None).spawn(|cx| async move {
//!     cx.air_start(Carrier {
//!         frequency: Frequency::from_mhz(2_402),
//!         power: 4,
//!         modulation: Modulation::Gfsk { deviation: Frequency::from_khz(250) },
//!         rate: Frequency::from_mhz(1),
//!     });
//!     let from = cx.now();
//!     cx.delay(Time::from_us(8)).await;
//!     cx.air_send(0xAA, 8, from);
//!     cx.air_end();
//! });
//! sim.run_until(Time::from_us(10))?;
//! let sent = &sim.air().transmissions()[0];
//! assert_eq!(sent.runs[0].bytes(), [0xAA]);
//! # Ok::<(), microsim_core::Fault>(())
//! ```

use crate::finding::ComponentId;
use crate::map::HashMap;
use crate::sim::Time;
use crate::units::Frequency;

/// How much of a signal is lost between two radios of which a test says
/// nothing, in dB: what it loses over 3 m at 2.4 GHz in free space.
pub const LOSS: i32 = 50;

/// How bits are put on a carrier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Modulation {
    /// Gaussian frequency-shift keying: a 1 is sent this much above the
    /// carrier's frequency, and a 0 this much below it.
    Gfsk { deviation: Frequency },
}

/// What a radio sends its bits on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Carrier {
    /// The centre of its channel.
    pub frequency: Frequency,
    /// Its power at the sender's antenna, in dBm.
    pub power: i32,
    pub modulation: Modulation,
    /// The bits in a second, nominally. The sender's clock may be off.
    pub rate: Frequency,
}

/// A change of the air that [`Effect::Air`](super::Effect::Air) asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AirChange {
    /// A carrier goes on the air.
    Start(Carrier),
    /// The lowest `count` bits of `bits` have been sent, the lowest first,
    /// from `from` until now. There are 1 to 8.
    Bits { bits: u8, count: u32, from: Time },
    /// The carrier goes off the air. Harmless if there is none.
    End,
}

/// Bits that were sent with no gap between them, all equally long.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Run {
    /// The start of the first.
    pub start: Time,
    /// The end of the last so far.
    pub end: Time,
    bytes: Vec<u8>,
    count: usize,
}

impl Run {
    /// How many bits there are so far.
    pub fn count(&self) -> usize {
        self.count
    }

    /// The bit at `index`, in the order in which they were sent.
    ///
    /// # Panics
    ///
    /// If there are not that many bits.
    pub fn bit(&self, index: usize) -> bool {
        assert!(index < self.count, "bit {index} of a run of {}", self.count);
        self.bytes[index / 8] >> (index % 8) & 1 == 1
    }

    /// The bits, eight to a byte, the first at bit 0. What is left of the last
    /// byte is 0.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// When the bit at `index` begins, which for the number of bits is when the
    /// last ends.
    pub fn time_of(&self, index: usize) -> Time {
        let span = u128::from((self.end - self.start).as_ps());
        let ps = span * index as u128 / self.count.max(1) as u128;
        self.start + Time::from_ps(ps as u64)
    }

    fn push(&mut self, bits: u8, count: u32, end: Time) {
        for place in 0..count {
            if self.count.is_multiple_of(8) {
                self.bytes.push(0);
            }
            let bit = bits >> place & 1;
            *self.bytes.last_mut().expect("there is a byte") |= bit << (self.count % 8);
            self.count += 1;
        }
        self.end = end;
    }
}

/// What a radio sent, or is sending, on one carrier.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct Transmission {
    pub from: ComponentId,
    pub carrier: Carrier,
    pub start: Time,
    /// When the carrier went off the air, if it has.
    pub end: Option<Time>,
    /// What was sent on it. Between two runs there is a gap.
    pub runs: Vec<Run>,
}

impl Transmission {
    /// Whether its carrier was on the air at any time from `from` to before
    /// `to`.
    pub fn overlaps(&self, from: Time, to: Time) -> bool {
        self.start < to && self.end.is_none_or(|end| from < end)
    }
}

/// Everything that was sent, and how much of it is lost on the way.
#[derive(Debug, Default)]
pub struct Air {
    /// In the order in which they started.
    transmissions: Vec<Transmission>,
    /// The ones that have not ended, by who sends them.
    on_air: HashMap<ComponentId, usize>,
    /// Between two radios, the one with the lower id first.
    losses: HashMap<(ComponentId, ComponentId), i32>,
    /// The longest time that one that has ended was on the air.
    longest: Time,
}

impl Air {
    /// Everything that was sent so far, in the order in which it started. One
    /// keeps its place, and only its end and its runs change.
    pub fn transmissions(&self) -> &[Transmission] {
        &self.transmissions
    }

    /// What `from` is sending now, as its place among the transmissions.
    pub fn sending(&self, from: ComponentId) -> Option<usize> {
        self.on_air.get(&from).copied()
    }

    /// What was on the air at any time from `from` to before `to`, each with
    /// its place among the transmissions, in order.
    pub fn during(&self, from: Time, to: Time) -> impl Iterator<Item = (usize, &Transmission)> {
        // One that started before this had ended by `from`, or is still on the
        // air.
        let earliest = Time::from_ps(from.as_ps().saturating_sub(self.longest.as_ps()));
        let ended = self.transmissions.partition_point(|sent| sent.start < earliest);
        let first = self.on_air.values().copied().fold(ended, usize::min);
        let places = self.transmissions.iter().enumerate().skip(first);
        places.filter(move |(_, sent)| sent.overlaps(from, to))
    }

    /// How much of a signal is lost between `one` and `other`, in dB.
    pub fn loss(&self, one: ComponentId, other: ComponentId) -> i32 {
        self.losses.get(&pair(one, other)).copied().unwrap_or(LOSS)
    }

    /// The power of `sent` at the antenna of `to`, in dBm.
    pub fn received(&self, sent: &Transmission, to: ComponentId) -> i32 {
        sent.carrier.power - self.loss(sent.from, to)
    }

    pub(super) fn loss_set(&mut self, one: ComponentId, other: ComponentId, loss: i32) {
        assert_ne!(one, other, "a radio loses nothing to itself");
        self.losses.insert(pair(one, other), loss);
    }

    /// Have what `from` sends change at `time`.
    pub(super) fn change(&mut self, from: ComponentId, change: AirChange, time: Time) {
        match change {
            AirChange::Start(carrier) => {
                let sent = Transmission { from, carrier, start: time, end: None, runs: Vec::new() };
                let before = self.on_air.insert(from, self.transmissions.len());
                assert!(before.is_none(), "a radio sends on one carrier at a time");
                self.transmissions.push(sent);
            }
            AirChange::Bits { bits, count, from: start } => {
                let place = self.on_air.get(&from).expect("bits need a carrier");
                let sent = &mut self.transmissions[*place];
                let end = sent.runs.last().map_or(sent.start, |run| run.end);
                assert!(end <= start && start < time, "bits are sent one after the other");
                assert!((1..=8).contains(&count), "1 to 8 bits are added at once");
                if end != start || sent.runs.is_empty() {
                    sent.runs.push(Run { start, end: start, bytes: Vec::new(), count: 0 });
                }
                sent.runs.last_mut().expect("there is a run").push(bits, count, time);
            }
            AirChange::End => {
                if let Some(place) = self.on_air.remove(&from) {
                    let sent = &mut self.transmissions[place];
                    sent.end = Some(time);
                    self.longest = self.longest.max(time - sent.start);
                }
            }
        }
    }
}

fn pair(one: ComponentId, other: ComponentId) -> (ComponentId, ComponentId) {
    (one.min(other), one.max(other))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{Sim, Task, TaskCx};

    const CARRIER: Carrier = Carrier {
        frequency: Frequency::from_mhz(2_402),
        power: 4,
        modulation: Modulation::Gfsk { deviation: Frequency::from_khz(250) },
        rate: Frequency::from_mhz(1),
    };

    const fn us(us: u64) -> Time {
        Time::from_us(us)
    }

    /// Sends `bytes` at 1 Mbit/s from `at` on.
    async fn send(cx: TaskCx, at: Time, bytes: &[u8]) {
        cx.until(at).await;
        cx.air_start(CARRIER);
        for &byte in bytes {
            let from = cx.now();
            cx.delay(us(8)).await;
            cx.air_send(byte, 8, from);
        }
        cx.air_end();
    }

    /// Has the radio `name` send `bytes` at `at`.
    fn sender(sim: &mut Sim, name: &str, at: Time, bytes: &'static [u8]) -> ComponentId {
        let mut builder = sim.component_build(name, None);
        builder.spawn(move |cx| async move { send(cx, at, bytes).await });
        builder.component()
    }

    /// Notes at which times the air changed, and how many bits were on it.
    fn watcher(sim: &mut Sim) -> Task<Vec<(Time, usize)>> {
        sim.component_build("RX", None).spawn(|cx| async move {
            let mut seen = Vec::new();
            loop {
                cx.air_changed().await;
                let (bits, ended) = cx.air(|air| {
                    let sent = &air.transmissions()[0];
                    (sent.runs.iter().map(Run::count).sum(), sent.end.is_some())
                });
                seen.push((cx.now(), bits));
                if ended {
                    return seen;
                }
            }
        })
    }

    #[test]
    fn a_receiver_sees_bits_once_they_have_been_sent() {
        let mut sim = Sim::new();
        sender(&mut sim, "TX", us(10), &[0x12, 0x34]);
        let seen = watcher(&mut sim);
        sim.run_until(us(100)).unwrap();
        let seen = sim.result_take(&seen).unwrap();
        assert_eq!(seen, [(us(10), 0), (us(18), 8), (us(26), 16)]);
    }

    #[test]
    fn nothing_that_runs_in_the_same_round_sees_a_change() {
        let mut sim = Sim::new();
        let look = |sim: &mut Sim| {
            sim.component_build("RX", None).spawn(|cx| async move {
                cx.until(us(10)).await;
                cx.air(|air| air.transmissions().len())
            })
        };
        // One is run before the sender and one after it.
        let before = look(&mut sim);
        sender(&mut sim, "TX", us(10), &[0]);
        let after = look(&mut sim);
        sim.run_until(us(100)).unwrap();
        assert_eq!([before, after].map(|task| sim.result_take(&task)), [Some(0), Some(0)]);
    }

    #[test]
    fn bits_with_no_gap_between_them_are_one_run() {
        let mut sim = Sim::new();
        sim.component_build("TX", None).spawn(|cx| async move {
            cx.air_start(CARRIER);
            for (bits, count, gap) in [(0b101, 3, 0), (0b1111_0000, 7, 2), (1, 1, 0)] {
                let from = cx.now();
                cx.delay(us(count)).await;
                cx.air_send(bits, count as u32, from);
                cx.delay(us(gap)).await;
            }
        });
        sim.run_until(us(100)).unwrap();
        let [sent] = sim.air().transmissions() else { panic!("one was sent") };
        let [first, second] = &sent.runs[..] else { panic!("there is a gap") };
        assert_eq!((first.start, first.end, first.count()), (us(0), us(10), 10));
        // The bits above the count are not sent.
        assert_eq!(first.bytes(), [0b1000_0101, 0b11]);
        assert_eq!([0, 1, 2].map(|bit| first.bit(bit)), [true, false, true]);
        assert_eq!([0, 3, 10].map(|bit| first.time_of(bit)), [us(0), us(3), us(10)]);
        assert_eq!((second.start, second.end, second.count()), (us(12), us(13), 1));
        assert_eq!(sent.end, None);
    }

    #[test]
    fn a_signal_loses_50_db_unless_a_test_says_otherwise() {
        let mut sim = Sim::new();
        let [a, b, c] = ["A", "B", "C"].map(|name| sender(&mut sim, name, us(1), &[0]));
        sim.air_loss_set(c, a, 90);
        sim.run_until(us(100)).unwrap();
        let air = sim.air();
        let of_a = &air.transmissions()[0];
        assert_eq!((air.received(of_a, b), air.received(of_a, c)), (-46, -86));
        assert_eq!((air.loss(a, c), air.loss(b, c)), (90, 50));
    }

    #[test]
    fn what_overlaps_a_span_is_found_however_long_ago_it_started() {
        let mut sim = Sim::new();
        sender(&mut sim, "LONG", us(0), &[0; 100]);
        for at in [100, 200, 300] {
            sender(&mut sim, "SHORT", us(at), &[0]);
        }
        let places = |sim: &Sim, from, to| {
            sim.air().during(us(from), us(to)).map(|(place, _)| place).collect::<Vec<_>>()
        };
        sim.run_until(us(400)).unwrap();
        assert_eq!(places(&sim, 200, 201), [0, 2]);
        sim.run_until(us(900)).unwrap();
        assert_eq!(places(&sim, 200, 201), [0, 2]);
        // The end of one is no longer on the air.
        assert_eq!(places(&sim, 208, 301), [0, 3]);
        assert_eq!(places(&sim, 800, 900), []);
    }
}
