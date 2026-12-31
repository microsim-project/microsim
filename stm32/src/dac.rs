//! The digital-to-analogue converters.
//!
//! [`u5`] is the STM32U5's. What is the same in others, the waves that a
//! channel adds to its data and the way of its output from one voltage to the
//! next, is here.

use microsim_core::sim::Time;

#[cfg(feature = "stm32u5")]
pub mod u5;

/// The most that a channel converts.
pub const MOST: u16 = 0xFFF;

/// The LFSR as it starts: RM0456 rev 7 section 35.4.10.
const LFSR: u16 = 0xAAA;

/// The waves of a channel, which each trigger moves on.
#[derive(Clone, Debug, Default)]
pub struct Wave {
    /// The noise's register, once it moved on.
    lfsr: Option<u16>,
    /// The triangle wave's counter, and whether it counts down.
    triangle: (u16, bool),
}

impl Wave {
    /// The amplitude of a triangle wave, and the mask of the noise, by MAMPx.
    pub fn amplitude(mamp: u32) -> u16 {
        MOST >> (11 - mamp.min(11))
    }

    /// The noise under `mask`, and its next step.
    pub fn noise(&mut self, mask: u16) -> u16 {
        let lfsr = self.lfsr.unwrap_or(LFSR);
        // RM0456 rev 7 figure 312.
        let taps = (lfsr ^ lfsr >> 1 ^ lfsr >> 4 ^ lfsr >> 6) & 1;
        let input = taps ^ u16::from(lfsr == 0);
        self.lfsr = Some(lfsr >> 1 | input << 11);
        lfsr & mask
    }

    /// The triangle wave of `amplitude`, and its next step.
    pub fn triangle(&mut self, amplitude: u16) -> u16 {
        let (count, falls) = self.triangle;
        let next = if falls { count - 1 } else { count + 1 };
        self.triangle = (next, if falls { next != 0 } else { next == amplitude });
        count
    }
}

/// The output of a channel, in microvolts: on its way since `start`.
#[derive(Clone, Copy, Debug)]
pub struct Motion {
    from: i64,
    start: Time,
    pub to: i64,
    pub end: Time,
}

impl Motion {
    pub fn resting(volts: i64, at: Time) -> Self {
        Motion::between(volts, at, at)
    }

    /// At `volts` from `end` on, after nobody knows what since `start`.
    pub fn between(volts: i64, start: Time, end: Time) -> Self {
        Motion { from: volts, start, to: volts, end }
    }

    /// From where it is at `now` on to `to`, for which a step of `range` takes
    /// `settling`, and a smaller one a part of that.
    pub fn onwards(self, to: i64, range: f64, settling: Time, now: Time) -> Self {
        let from = self.position(now);
        let part = (to - from).unsigned_abs() as f64 / range;
        let end = now + Time::from_ps((settling.as_ps() as f64 * part).ceil() as u64);
        Motion { from, start: now, to, end }
    }

    /// What the model has the output at, at `now`: it takes the step at its
    /// end.
    pub fn output(&self, now: Time) -> i64 {
        if now < self.end { self.from } else { self.to }
    }

    /// How far it is at `time`.
    fn position(&self, time: Time) -> i64 {
        if time >= self.end {
            return self.to;
        }
        let part = (time - self.start).as_ps() as f64 / (self.end - self.start).as_ps() as f64;
        self.from + ((self.to - self.from) as f64 * part) as i64
    }
}
