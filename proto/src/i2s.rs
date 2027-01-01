//! I²S and its relatives, for digital audio: a receiver and a transmitter
//! that follow the clocks of a controller.
//!
//! The bus has a bit clock, SCK, a frame sync, WS, and a data line, SD. A frame
//! has a slot for each channel, and a slot has the bits of a sample. What the
//! formats differ in is how WS marks a frame, and where in its slot a sample
//! is. [`Format`] describes that, with a constructor for each of the common
//! ones:
//!
//! | Format                 | WS                                 | Sample      |
//! |------------------------|------------------------------------|-------------|
//! | [`Format::i2s`]        | low for the left, one bit early    | starts slot |
//! | [`Format::left`]       | high for the left                  | starts slot |
//! | [`Format::right`]      | high for the left                  | ends slot   |
//! | [`Format::tdm`]        | high for a bit, one bit early      | starts slot |
//!
//! [`Receiver`] and [`Transmitter`] are what a part's task awaits. Each finds
//! the slots from WS alone, as parts do, so that a frame may be longer or
//! shorter than its slots need.
//!
//! # Timing
//!
//! Both read WS at the edge of SCK that samples, and a transmitter also as it
//! changes before that edge, so that the first bit of a frame that is not one
//! bit early gets out in time. SD follows the other edge of SCK by the part's
//! output delay. Of what a part asks of its inputs, [`Requirements`] has what
//! is checked. What misses it is a finding, and the part carries on as if it
//! had been met.

use microsim_core::Finding;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electricals, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};

/// The nets of the bus.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// The bit clock, also called BCLK.
    pub sck: NetId,
    /// The frame sync, also called LRCLK or FS.
    pub ws: NetId,
    /// The data.
    pub sd: NetId,
}

/// How a frame looks on the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    /// The bits of a frame. Only a controller goes by it.
    pub bits: u32,
    /// The slots of a frame, for both sides together.
    pub slots: u32,
    /// The bits of a slot.
    pub slot_bits: u32,
    /// The bits of a sample, up to 32.
    pub data_bits: u32,
    /// The bits of a slot before the sample.
    pub first_bit: u32,
    /// Whether the least significant bit comes first.
    pub lsb_first: bool,
    /// The edge of SCK at which the lines are read. They change at the other.
    pub sampling: Edge,
    pub sync: Sync,
}

/// How WS marks a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sync {
    /// Whether WS is high while it is active. A frame starts as it gets active.
    pub active_high: bool,
    /// How many bits WS is active for. Only a controller goes by it.
    pub length: u32,
    /// Whether WS gets active with the last bit of the frame before.
    pub early: bool,
    /// Whether WS also tells the sides apart. The second half of the slots then
    /// starts as it gets inactive.
    pub sides: bool,
}

/// An edge of SCK.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edge {
    Rising,
    Falling,
}

impl Format {
    /// I²S, with two slots of `slot_bits`.
    pub const fn i2s(slot_bits: u32, data_bits: u32) -> Format {
        let sync = Sync { active_high: false, length: slot_bits, early: true, sides: true };
        Format::new(2, slot_bits, data_bits, sync)
    }

    /// Left-justified, also called MSB-justified, with two slots of
    /// `slot_bits`.
    pub const fn left(slot_bits: u32, data_bits: u32) -> Format {
        let sync = Sync { active_high: true, length: slot_bits, early: false, sides: true };
        Format::new(2, slot_bits, data_bits, sync)
    }

    /// Right-justified, also called LSB-justified, with two slots of
    /// `slot_bits`.
    pub const fn right(slot_bits: u32, data_bits: u32) -> Format {
        let left = Format::left(slot_bits, data_bits);
        Format { first_bit: slot_bits - data_bits, ..left }
    }

    /// TDM, with `slots` of `slot_bits` after a pulse of WS of one bit.
    pub const fn tdm(slots: u32, slot_bits: u32, data_bits: u32) -> Format {
        let sync = Sync { active_high: true, length: 1, early: true, sides: false };
        Format::new(slots, slot_bits, data_bits, sync)
    }

    const fn new(slots: u32, slot_bits: u32, data_bits: u32, sync: Sync) -> Format {
        Format {
            bits: slots * slot_bits,
            slots,
            slot_bits,
            data_bits,
            first_bit: 0,
            lsb_first: false,
            sampling: Edge::Rising,
            sync,
        }
    }

    /// # Panics
    ///
    /// If a sample does not fit its slot or 32 bits, or the sides have not as
    /// many slots each.
    fn check(&self) {
        assert!((1..=32).contains(&self.data_bits), "a sample has 1 to 32 bits");
        assert!(self.first_bit + self.data_bits <= self.slot_bits, "a sample fits its slot");
        assert!(self.slots > 0, "a frame has slots");
        assert!(!self.sync.sides || self.slots.is_multiple_of(2), "the sides have as many slots");
    }

    /// What is at `place`: the slot, and which bit of its sample in the order
    /// they are sent, or `None` for a bit without a sample.
    fn at(&self, place: Place) -> Option<(u32, u32)> {
        let side = if self.sync.sides { self.slots / 2 } else { self.slots };
        let slot = place.bit / self.slot_bits;
        let bit = (place.bit % self.slot_bits).checked_sub(self.first_bit)?;
        let slot_of_frame = if place.second { side + slot } else { slot };
        (slot < side && bit < self.data_bits).then_some((slot_of_frame, bit))
    }

    /// Where in a sample the bit is that is sent after `bit` others.
    fn weight(&self, bit: u32) -> u32 {
        if self.lsb_first { bit } else { self.data_bits - 1 - bit }
    }
}

/// What a part asks of its inputs. A time of zero is not checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// The shortest high time of SCK.
    pub high: Time,
    /// The shortest low time of SCK.
    pub low: Time,
    /// WS and SD before the edge of SCK that samples.
    pub setup: Time,
    /// WS and SD after the edge of SCK that samples.
    pub hold: Time,
}

/// What the findings of a part name its pins and requirements, such as "BCLK"
/// and "DIN after BCLK↑".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Labels {
    pub sck: &'static str,
    pub ws: &'static str,
    pub sd: &'static str,
    pub high: &'static str,
    pub low: &'static str,
    pub ws_setup: &'static str,
    pub ws_hold: &'static str,
    pub sd_setup: &'static str,
    pub sd_hold: &'static str,
}

/// Where in a frame a bit is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Place {
    /// Whether it is in the half that starts as WS gets inactive.
    second: bool,
    /// The bits since the start of its half, or of the frame.
    bit: u32,
}

/// What follows the frames by WS.
#[derive(Clone, Copy, Debug)]
struct Track {
    sync: Sync,
    /// Whether WS was active at the last edge that samples.
    was_active: Option<bool>,
    /// The bit at the last edge that samples. `None` before the first frame.
    place: Option<Place>,
    /// What the last edge that samples said of the next bit, if WS is early.
    jump: Option<Place>,
}

impl Track {
    /// The start that a WS that is `active` now marks, if it does.
    fn start(&self, active: bool) -> Option<Place> {
        match self.was_active? {
            false if active => Some(Place { second: false, bit: 0 }),
            true if !active && self.sync.sides => Some(Place { second: true, bit: 0 }),
            _ => None,
        }
    }

    /// The bit after the last one sampled, with WS `active` now.
    fn next(&self, active: bool) -> Option<Place> {
        let jump = if self.sync.early { self.jump } else { self.start(active) };
        jump.or(self.place.map(|place| Place { bit: place.bit.saturating_add(1), ..place }))
    }

    /// Take the edge that samples, and return the bit it is in.
    fn sample(&mut self, active: bool) -> Option<Place> {
        self.place = self.next(active);
        self.jump = self.start(active);
        self.was_active = Some(active);
        self.place
    }
}

/// The clocks as a part hears them.
#[derive(Clone)]
struct Clocks {
    cx: TaskCx,
    sck: In,
    ws: In,
    sd: In,
    format: Format,
    requirements: Requirements,
    labels: &'static Labels,
    track: Track,
    /// SCK at its last edge.
    sck_was: Option<bool>,
    /// Whether WS was active when it could last be read.
    is_active: bool,
    /// The last edge that samples, until the hold time after it is over or was
    /// missed, for WS and for SD.
    sampled_at: [Option<Time>; 2],
}

/// What woke a part.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Event {
    /// An edge of SCK that samples.
    Sample,
    /// An edge of SCK at which the lines change, or a change of a line after
    /// it.
    Shift,
}

impl Clocks {
    fn new(
        sim: &Builder,
        pins: Pins,
        format: Format,
        requirements: Requirements,
        labels: &'static Labels,
    ) -> Clocks {
        format.check();
        Clocks {
            cx: sim.cx(),
            sck: In::new(sim, pins.sck).named(labels.sck),
            ws: In::new(sim, pins.ws).named(labels.ws),
            sd: In::new(sim, pins.sd).named(labels.sd),
            format,
            requirements,
            labels,
            track: Track { sync: format.sync, was_active: None, place: None, jump: None },
            sck_was: None,
            is_active: false,
            sampled_at: [None; 2],
        }
    }

    /// Whether SCK has the level after an edge that samples.
    fn is_sampling(&self, high: bool) -> bool {
        high == (self.format.sampling == Edge::Rising)
    }

    /// Whether SCK is between an edge at which the lines change and the next.
    fn is_shifting(&self) -> bool {
        self.sck.bit().is_some_and(|high| !self.is_sampling(high))
    }

    /// Whether WS is active, without a finding if nobody can tell.
    fn ws_peek(&self) -> bool {
        self.ws.bit().map_or(self.is_active, |high| high == self.format.sync.active_high)
    }

    /// Wait for something to happen on SCK or WS. `listens` is whether the part
    /// reads SD.
    async fn event(&mut self, listens: bool) -> Event {
        // The first edge is one from the level before it.
        self.sck_was = self.sck_was.or_else(|| self.sck.bit());
        loop {
            first([self.sck.changed(), self.ws.changed(), self.sd.changed()]).await;
            self.hold_check(listens);
            let high = self.sck.bit();
            if high == self.sck_was {
                if self.is_shifting() {
                    return Event::Shift;
                }
                continue;
            }
            // SCK that was at no plain level had no edge.
            let was = std::mem::replace(&mut self.sck_was, high);
            let (Some(was), Some(high)) = (was, self.sck.sample()) else { continue };
            self.pulse_check(was);
            if !self.is_sampling(high) {
                return Event::Shift;
            }
            self.sampled_at = [Some(self.cx.now()); 2];
            self.setup_check(self.ws, self.labels.ws_setup);
            if let Some(high) = self.ws.sample() {
                self.is_active = high == self.format.sync.active_high;
            }
            self.track.sample(self.is_active);
            return Event::Sample;
        }
    }

    /// Report the high or low time of SCK that just ended, if it was too short.
    fn pulse_check(&self, was: bool) {
        let (minimum, by) = match was {
            true => (self.requirements.high, self.labels.high),
            false => (self.requirements.low, self.labels.low),
        };
        let now = self.cx.now();
        if self.sck.previous().is_some_and(|(began, _)| now - began < minimum) {
            self.cx.report(Finding::pulse_duration(self.sck.net(), now, by));
        }
    }

    fn setup_check(&self, input: In, by: &'static str) {
        let now = self.cx.now();
        if now - input.changed_at() < self.requirements.setup {
            self.cx.report(Finding::setup_time(input.net(), now, by));
        }
    }

    /// Report a change of WS, or of SD if the part `listens`, that came too
    /// soon after the edge that sampled it.
    fn hold_check(&mut self, listens: bool) {
        let now = self.cx.now();
        let inputs =
            [(self.ws, self.labels.ws_hold, true), (self.sd, self.labels.sd_hold, listens)];
        for (sampled_at, (input, by, reads)) in self.sampled_at.iter_mut().zip(inputs) {
            let Some(at) = *sampled_at else { continue };
            if now - at >= self.requirements.hold {
                *sampled_at = None;
            } else if reads && input.changed_at() == now {
                self.cx.report(Finding::hold_time(input.net(), now, by));
                *sampled_at = None;
            }
        }
    }
}

/// A sample that arrived.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Slot {
    /// The slot of the frame, from 0. With two sides, the first half are those
    /// of the left.
    pub index: u32,
    /// The sample, in the low bits. Those that did not arrive are 0.
    pub value: u32,
    /// How many bits arrived. They are fewer than a sample has if the next side
    /// or frame started in the middle of it.
    pub bits: u32,
}

/// A part that receives. Its methods are for use inside the part's task.
#[derive(Clone)]
pub struct Receiver {
    clocks: Clocks,
    /// The slots to read, bit 0 for the first.
    slots: u32,
    /// The sample on its way.
    partial: Option<Slot>,
}

impl Receiver {
    /// Connect a part that reads every slot.
    ///
    /// # Panics
    ///
    /// If a sample of `format` does not fit its slot or 32 bits, or the sides
    /// have not as many slots each.
    pub fn new(
        sim: &Builder,
        pins: Pins,
        format: Format,
        requirements: Requirements,
        labels: &'static Labels,
    ) -> Receiver {
        let clocks = Clocks::new(sim, pins, format, requirements, labels);
        Receiver { clocks, slots: u32::MAX, partial: None }
    }

    /// Read only the slots whose bits are set in `slots`, bit 0 for the first.
    ///
    /// SD may float in the others, as nobody reads it then.
    pub fn with_slots(self, slots: u32) -> Receiver {
        Receiver { slots, ..self }
    }

    /// Wait for the next sample. Returns at the edge of SCK that samples its
    /// last bit, or for one that is cut short, the first bit after it.
    ///
    /// A slot that ends before the first bit of its sample gives none.
    pub async fn slot(&mut self) -> Slot {
        loop {
            if self.clocks.event(self.partial.is_some()).await != Event::Sample {
                continue;
            }
            let format = self.clocks.format;
            let at = self.clocks.track.place.and_then(|place| format.at(place));
            let at =
                at.filter(|&(slot, _)| self.slots.checked_shr(slot).is_some_and(|s| s & 1 != 0));
            let cut = match at {
                // The sample goes on.
                Some((index, bit)) if bit > 0 => self.partial.take_if(|slot| slot.index != index),
                _ => self.partial.take(),
            };
            if let Some((index, bit)) = at
                && (bit == 0 || self.partial.is_some())
            {
                self.clocks.setup_check(self.clocks.sd, self.clocks.labels.sd_setup);
                let one = u32::from(self.clocks.sd.is_high()) << format.weight(bit);
                let slot = self.partial.get_or_insert(Slot { index, value: 0, bits: 0 });
                slot.value |= one;
                slot.bits = bit + 1;
            }
            let whole = |slot: &mut Slot| slot.bits == format.data_bits;
            if let Some(slot) = cut.or_else(|| self.partial.take_if(whole)) {
                return slot;
            }
        }
    }
}

/// A part that transmits. Its methods are for use inside the part's task.
#[derive(Clone)]
pub struct Transmitter {
    clocks: Clocks,
    out: Out,
    /// What SD gets in the bits without a sample.
    idle: Drive,
}

impl Transmitter {
    /// Connect a part whose SD follows SCK by `output_valid`.
    ///
    /// SD is released in the bits without a sample, and until the first frame
    /// starts.
    ///
    /// # Panics
    ///
    /// If a sample of `format` does not fit its slot or 32 bits, or the sides
    /// have not as many slots each.
    pub fn new(
        sim: &mut Builder,
        pins: Pins,
        format: Format,
        output_valid: Time,
        requirements: Requirements,
        labels: &'static Labels,
        electricals: impl Into<Electricals>,
    ) -> Transmitter {
        let clocks = Clocks::new(sim, pins, format, requirements, labels);
        let out = Out::delayed(sim, pins.sd, output_valid, electricals);
        Transmitter { clocks, out, idle: Drive::HighZ }
    }

    /// Drive SD low in the bits without a sample, instead of releasing it.
    pub fn with_zeros(self) -> Transmitter {
        Transmitter { idle: Drive::Low, ..self }
    }

    /// Send a frame, when it starts. `samples` has one for each slot, in its
    /// low bits, or `None` to leave the slot without one.
    ///
    /// Returns at the edge of SCK that samples the last bit of the last
    /// sample, or as the next frame starts, if that is before it.
    pub async fn frame(&mut self, samples: &[Option<u32>]) {
        let format = self.clocks.format;
        let last = samples.iter().rposition(Option::is_some);
        let sample = |slot: u32| samples.get(slot as usize).copied().flatten();
        let (mut has_begun, mut has_sampled) = (false, false);
        loop {
            if self.clocks.is_shifting() {
                let place = self.clocks.track.next(self.clocks.ws_peek());
                if place == Some(Place { second: false, bit: 0 }) {
                    if has_sampled {
                        return;
                    }
                    has_begun = true;
                }
                let bit = place.filter(|_| has_begun).and_then(|place| format.at(place));
                let value = bit.and_then(|(slot, bit)| Some((sample(slot)?, bit)));
                match (value, place) {
                    (Some((value, bit)), _) => {
                        self.out.set(value >> format.weight(bit) & 1 != 0);
                    }
                    (None, Some(_)) => self.out.drive(self.idle),
                    (None, None) => self.out.release(),
                }
            }
            if self.clocks.event(false).await == Event::Sample && has_begun {
                has_sampled = true;
                let place = self.clocks.track.place.and_then(|place| format.at(place));
                let end = |last: usize| (last as u32, format.data_bits - 1);
                if place.is_some() && place == last.map(end) {
                    return;
                }
            }
        }
    }
}

pub mod testing;

#[cfg(test)]
mod tests;
