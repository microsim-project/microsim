//! The target side of an I²C bus: what a part does to take part in its
//! transfers.
//!
//! Written from NXP's I²C-bus specification, UM10204 rev 7, section 3.1.
//! The bus is two open-drain lines, SCL and SDA, each held high by a
//! pull-up. A controller starts a transfer with a START condition, SDA
//! falling while SCL is high, and ends it with a STOP condition, SDA rising
//! while SCL is high. In between, SDA changes only while SCL is low, and
//! each byte is eight bits, the most significant first, each taken on a
//! rising edge of SCL, and a ninth clock for the receiver to acknowledge
//! it by pulling SDA low. A START without a STOP before it is a repeated
//! START.
//!
//! [`Target`] follows the bus and checks its timing. A part's task awaits
//! its methods: [`Target::start`] for a transfer to begin, then
//! [`Target::receive`], [`Target::respond`] and [`Target::send`] for its
//! bytes. A part that acts at the rising edge of an acknowledge clock
//! splits that clock with [`Target::acknowledge`] or
//! [`Target::acknowledgement`], then [`Target::end_ninth_clock`]. A START
//! or STOP that comes in the middle of one ends it with [`Interrupted`].
//!
//! # Timing
//!
//! SDA follows the falling edge of SCL by the part's output delay. Of what
//! a part asks of the bus, [`Requirements`] has what is checked: the
//! times between edges of SCL and SDA within a transfer, and the time the
//! bus is free between a STOP and the next START. What misses it is a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) or
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) finding, and the
//! target carries on as if it had been met.
//!
//! Not checked: rise and fall times, spike suppression, and the hold time
//! of data after SCL falls. A target does not stretch the clock, which
//! section 3.1.9 leaves optional. Not modelled: 10-bit addresses, the
//! general call and the other reserved addresses, which are a part's to
//! answer or not.

use microsim_core::Finding;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Electricals, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};

/// The nets of the bus.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub scl: NetId,
    pub sda: NetId,
}

/// A START or STOP condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Condition {
    Start,
    Stop,
}

/// A byte that a START or STOP ended before its ninth clock was over.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interrupted {
    pub by: Condition,
    /// How many of the byte's clocks were over before it, from 0 to 8. A
    /// START or STOP comes while SCL is high, so the clock it comes in is
    /// not over. One that comes in the byte's first clock comes between
    /// bytes.
    pub bits: u8,
}

/// The output delay of a part, and what it asks of the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tVD;DAT and tVD;ACK, from SCL falling to SDA valid, when the part
    /// drives it.
    pub output_valid: Time,
    pub requirements: Requirements,
}

impl Timing {
    /// The limits of Standard-mode, up to 100 kHz, from UM10204 rev 7
    /// table 11.
    pub const STANDARD_MODE: Timing = Timing {
        output_valid: Time::from_ns(3450),
        requirements: Requirements {
            clock_period: Time::from_us(10),
            clock_high: Time::from_ns(4000),
            clock_low: Time::from_ns(4700),
            start_hold: Time::from_ns(4000),
            start_setup: Time::from_ns(4700),
            data_setup: Time::from_ns(250),
            stop_setup: Time::from_ns(4000),
            bus_free: Time::from_ns(4700),
        },
    };

    /// The limits of Fast-mode, up to 400 kHz, from UM10204 rev 7 table
    /// 11.
    pub const FAST_MODE: Timing = Timing {
        output_valid: Time::from_ns(900),
        requirements: Requirements {
            clock_period: Time::from_ns(2500),
            clock_high: Time::from_ns(600),
            clock_low: Time::from_ns(1300),
            start_hold: Time::from_ns(600),
            start_setup: Time::from_ns(600),
            data_setup: Time::from_ns(100),
            stop_setup: Time::from_ns(600),
            bus_free: Time::from_ns(1300),
        },
    };

    /// The limits of Fast-mode Plus, up to 1 MHz, from UM10204 rev 7
    /// table 11.
    pub const FAST_MODE_PLUS: Timing = Timing {
        output_valid: Time::from_ns(450),
        requirements: Requirements {
            clock_period: Time::from_us(1),
            clock_high: Time::from_ns(260),
            clock_low: Time::from_ns(500),
            start_hold: Time::from_ns(260),
            start_setup: Time::from_ns(260),
            data_setup: Time::from_ns(50),
            stop_setup: Time::from_ns(260),
            bus_free: Time::from_ns(500),
        },
    };
}

/// What is checked on the bus, by the names of UM10204 rev 7 table 11.
/// Datasheets write some with a colon, as tHD:STA.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// The period of SCL, from one rising edge to the next: 1 / fSCL at
    /// its highest.
    pub clock_period: Time,
    /// tHIGH, SCL high.
    pub clock_high: Time,
    /// tLOW, SCL low.
    pub clock_low: Time,
    /// tHD;STA, from a START to SCL falling.
    pub start_hold: Time,
    /// tSU;STA, from SCL rising to a repeated START.
    pub start_setup: Time,
    /// tSU;DAT, from SDA changing to SCL rising, when the part takes a bit.
    pub data_setup: Time,
    /// tSU;STO, from SCL rising to a STOP.
    pub stop_setup: Time,
    /// tBUF, from a STOP to the next START.
    pub bus_free: Time,
}

/// What the findings of a target name its inputs and requirements, such
/// as "24XX256 SCL" and "24XX256 tHIGH, SCL high".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Labels {
    pub scl: &'static str,
    pub sda: &'static str,
    pub clock_period: &'static str,
    pub clock_high: &'static str,
    pub clock_low: &'static str,
    pub start_hold: &'static str,
    pub start_setup: &'static str,
    pub data_setup: &'static str,
    pub stop_setup: &'static str,
    pub bus_free: &'static str,
}

/// What happened on the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Event {
    Rose,
    Fell,
    Condition(Condition),
}

/// A part's connection to the bus. Its methods are for use inside the
/// part's task.
#[derive(Clone)]
pub struct Target {
    cx: TaskCx,
    scl: In,
    sda: In,
    out: Out,
    required: Requirements,
    labels: &'static Labels,
    /// The levels of SCL and SDA when they were last looked at, or `None`
    /// before then.
    was: Option<(Level, Level)>,
    /// A START that ended a byte, not yet waited for with
    /// [`Target::start`].
    started: bool,
    /// When the transfer in progress began: its first START.
    transfer_at: Option<Time>,
    /// The START that SCL has not yet fallen after.
    start_at: Option<Time>,
    stop_at: Option<Time>,
    /// The last rising edge of SCL in this transfer.
    rose_at: Option<Time>,
    /// The rising edges of SCL in the byte in progress.
    rises: u8,
}

impl Target {
    /// Connect a part to the bus. It drives nothing until it acknowledges
    /// or sends.
    pub fn new(
        sim: &mut Builder,
        pins: Pins,
        timing: Timing,
        labels: &'static Labels,
        electricals: impl Into<Electricals>,
    ) -> Target {
        Target {
            cx: sim.cx(),
            scl: In::new(sim, pins.scl).named(labels.scl),
            sda: In::new(sim, pins.sda).named(labels.sda),
            out: Out::delayed(sim, pins.sda, timing.output_valid, electricals),
            required: timing.requirements,
            labels,
            was: None,
            started: false,
            transfer_at: None,
            start_at: None,
            stop_at: None,
            rose_at: None,
            rises: 0,
        }
    }

    /// Wait for a START, or return at once if one ended the last byte.
    pub async fn start(&mut self) {
        while self.condition().await != Condition::Start {}
    }

    /// Wait for a START or STOP, or return at once if a START ended the
    /// last byte.
    pub async fn condition(&mut self) -> Condition {
        if std::mem::take(&mut self.started) {
            return Condition::Start;
        }
        loop {
            if let Event::Condition(condition) = self.next().await {
                return condition;
            }
        }
    }

    /// Take a byte from the controller. Returns at the rising edge of its
    /// eighth bit, so that the part can decide whether to acknowledge it
    /// with [`Target::respond`].
    pub async fn receive(&mut self) -> Result<u8, Interrupted> {
        self.rises = 0;
        let mut byte = 0;
        for _ in 0..8 {
            byte = byte << 1 | u8::from(self.bit_in().await?);
        }
        Ok(byte)
    }

    /// Acknowledge the byte just received, by pulling SDA low through its
    /// ninth clock, or not. Returns when SCL falls at the end of it.
    pub async fn respond(&mut self, acknowledge: bool) -> Result<(), Interrupted> {
        self.acknowledge(acknowledge).await?;
        self.end_ninth_clock().await
    }

    /// Acknowledge the byte just received, or not, as [`Target::respond`]
    /// does, but return at the rising edge of the ninth clock.
    ///
    /// A part that acts as the controller takes the acknowledge does so
    /// then. [`Target::end_ninth_clock`] finishes the clock.
    pub async fn acknowledge(&mut self, acknowledge: bool) -> Result<(), Interrupted> {
        let result = self.acknowledge_until_rise(acknowledge).await;
        if result.is_err() {
            self.out.release();
        }
        result
    }

    /// Wait for SCL to fall at the end of the ninth clock, and let go of
    /// SDA.
    pub async fn end_ninth_clock(&mut self) -> Result<(), Interrupted> {
        let result = self.fell().await;
        self.out.release();
        result
    }

    /// Send a byte to the controller, from just after SCL fell. Returns
    /// whether the controller acknowledged it, when SCL falls at the end
    /// of its ninth clock.
    pub async fn send(&mut self, byte: u8) -> Result<bool, Interrupted> {
        self.transmit(byte, 0).await?;
        self.acknowledged().await
    }

    /// Send the eight bits of a byte to the controller, from just after
    /// SCL fell, and drive the bits set in `unknown` to a level nobody
    /// knows. Returns when SCL falls after the last bit, the least
    /// significant, with SDA let go. [`Target::acknowledged`] takes the
    /// ninth clock.
    pub async fn transmit(&mut self, byte: u8, unknown: u8) -> Result<(), Interrupted> {
        self.rises = 0;
        let result = self.send_bits(byte, unknown).await;
        self.out.release();
        result
    }

    /// Whether the controller acknowledged the byte just transmitted.
    /// Returns when SCL falls at the end of the ninth clock.
    pub async fn acknowledged(&mut self) -> Result<bool, Interrupted> {
        let acknowledged = self.acknowledgement().await?;
        self.fell().await?;
        Ok(acknowledged)
    }

    /// Whether the controller acknowledges the byte just transmitted, as
    /// [`Target::acknowledged`] says, but returned at the rising edge of
    /// the ninth clock. [`Target::end_ninth_clock`] finishes the clock.
    pub async fn acknowledgement(&mut self) -> Result<bool, Interrupted> {
        Ok(!self.bit_in().await?)
    }

    async fn acknowledge_until_rise(&mut self, acknowledge: bool) -> Result<(), Interrupted> {
        self.fell().await?;
        if acknowledge {
            self.out.drive(Drive::Low);
        }
        self.rose().await
    }

    async fn send_bits(&mut self, byte: u8, unknown: u8) -> Result<(), Interrupted> {
        for bit in (0..8).rev() {
            // Open drain: a 1 is the pull-up's.
            self.out.drive(match (unknown >> bit & 1, byte >> bit & 1) {
                (1, _) => Drive::Unknown,
                (_, 1) => Drive::HighZ,
                _ => Drive::Low,
            });
            self.rose().await?;
            self.fell().await?;
        }
        Ok(())
    }

    /// Take the bit on SDA at the next rising edge of SCL.
    async fn bit_in(&mut self) -> Result<bool, Interrupted> {
        self.rose().await?;
        let now = self.cx.now();
        if now - self.sda.changed_at() < self.required.data_setup {
            self.cx.report(Finding::setup_time(self.sda.net(), now, self.labels.data_setup));
        }
        Ok(self.sda.is_high())
    }

    async fn rose(&mut self) -> Result<(), Interrupted> {
        while self.clock().await? != Event::Rose {}
        Ok(())
    }

    async fn fell(&mut self) -> Result<(), Interrupted> {
        while self.clock().await? != Event::Fell {}
        Ok(())
    }

    /// The next edge of SCL, or the condition that interrupted the byte.
    async fn clock(&mut self) -> Result<Event, Interrupted> {
        match self.next().await {
            Event::Condition(by) => {
                self.started = by == Condition::Start;
                Err(Interrupted { by, bits: self.rises.saturating_sub(1) })
            }
            Event::Rose => {
                self.rises += 1;
                Ok(Event::Rose)
            }
            Event::Fell => Ok(Event::Fell),
        }
    }

    /// Wait for the next edge of SCL, or START or STOP.
    async fn next(&mut self) -> Event {
        loop {
            let (scl_was, sda_was) = match self.was {
                Some(was) => was,
                None => {
                    let was = (self.scl.level(), self.sda.level());
                    self.was = Some(was);
                    was
                }
            };
            first([self.scl.changed(), self.sda.changed()]).await;
            let (scl, sda) = (self.scl.level(), self.sda.level());
            self.was = Some((scl, sda));
            // SDA changing with SCL is no condition.
            if scl != scl_was {
                let Some(high) = self.scl.sample() else { continue };
                if scl_was.bit().is_none() {
                    continue;
                }
                return if high {
                    self.check_rise();
                    Event::Rose
                } else {
                    self.check_fall();
                    Event::Fell
                };
            }
            match (scl.bit(), sda_was.bit(), sda.bit()) {
                (Some(true), Some(true), Some(false)) => {
                    self.check_start();
                    return Event::Condition(Condition::Start);
                }
                (Some(true), Some(false), Some(true)) => {
                    self.check_stop();
                    return Event::Condition(Condition::Stop);
                }
                _ => {}
            }
        }
    }

    fn check_rise(&mut self) {
        let now = self.cx.now();
        if self.transfer_at.is_none() {
            return;
        }
        self.check_pulse(Level::Low, self.required.clock_low, self.labels.clock_low);
        if let Some(rose_at) = self.rose_at.replace(now)
            && now - rose_at < self.required.clock_period
        {
            self.report_pulse(self.labels.clock_period);
        }
    }

    fn check_fall(&mut self) {
        let now = self.cx.now();
        if self.transfer_at.is_none() {
            return;
        }
        self.check_pulse(Level::High, self.required.clock_high, self.labels.clock_high);
        if let Some(start_at) = self.start_at.take()
            && now - start_at < self.required.start_hold
        {
            self.cx.report(Finding::setup_time(self.scl.net(), now, self.labels.start_hold));
        }
    }

    /// Report the level of SCL that just ended, if it began within this
    /// transfer and was shorter than `minimum`.
    fn check_pulse(&self, level: Level, minimum: Time, by: &'static str) {
        let (Some((began, was)), Some(since)) = (self.scl.previous(), self.transfer_at) else {
            return;
        };
        if was == level && began >= since && self.cx.now() - began < minimum {
            self.report_pulse(by);
        }
    }

    fn report_pulse(&self, by: &'static str) {
        self.cx.report(Finding::pulse_duration(self.scl.net(), self.cx.now(), by));
    }

    fn check_start(&mut self) {
        let now = self.cx.now();
        if self.transfer_at.is_some() {
            if now - self.scl.changed_at() < self.required.start_setup {
                self.cx.report(Finding::setup_time(self.sda.net(), now, self.labels.start_setup));
            }
        } else if let Some(stop_at) = self.stop_at
            && now - stop_at < self.required.bus_free
        {
            self.cx.report(Finding::setup_time(self.sda.net(), now, self.labels.bus_free));
        }
        self.transfer_at.get_or_insert(now);
        self.start_at = Some(now);
        self.rose_at = None;
    }

    fn check_stop(&mut self) {
        let now = self.cx.now();
        if self.transfer_at.is_some() && now - self.scl.changed_at() < self.required.stop_setup {
            self.cx.report(Finding::setup_time(self.sda.net(), now, self.labels.stop_setup));
        }
        self.transfer_at = None;
        self.start_at = None;
        self.stop_at = Some(now);
        self.rose_at = None;
    }
}

pub mod registers;

pub mod testing;

#[cfg(test)]
mod tests;
