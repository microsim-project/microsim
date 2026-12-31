//! The calibrated internal RC oscillator, which OSCCAL trims.
//!
//! OSCCAL resets to the chip's calibration byte, at which the oscillator runs
//! at the parameter fRC. The datasheets give the frequency at other values as a
//! typical curve only, "Calibrated 8 MHz RC Oscillator Frequency vs. OSCCAL
//! Value", which the chip's description has as points. The model has each chip
//! follow the shape of the curve: from one value to another its frequency
//! changes by the same factor as the curve's. A chip on a board has steps that
//! are less even.
//!
//! The oscillator also times the writes of the EEPROM and the flash, which
//! take as long as their parameters say at the calibration byte.

use microsim_core::sim::{Rate, Time};

use crate::clock_switch::Fused;
use crate::fuses::Source;

/// The oscillator as OSCCAL finds it after a reset.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RcOscillator {
    /// Its frequency at the calibration byte.
    rate: Rate,
    /// The typical frequency in hertz by OSCCAL, by rising values. Empty if the
    /// chip's description has none.
    curve: &'static [(u8, u64)],
    /// The bits that OSCCAL has.
    pub bits: u8,
    /// Whether the fuses select it, or what comes from it, as the system clock.
    pub is_system_clock: bool,
}

impl RcOscillator {
    pub fn new(fused: &Fused, bits: u8) -> RcOscillator {
        let is_system_clock = matches!(
            fused.clocks.sources[usize::from(fused.cksel)],
            Source::Rc | Source::Rc9600k | Source::Rc4800k | Source::Rc4m | Source::Pll
        );
        RcOscillator { rate: fused.rc, curve: fused.clocks.rc_by_osccal, bits, is_system_clock }
    }

    /// Its frequency at the calibration byte.
    pub fn rate(&self) -> Rate {
        self.rate
    }

    /// Its frequency with OSCCAL at `osccal`, on a chip with the calibration
    /// byte `calibration`, if the description has the curve.
    pub fn trimmed(&self, calibration: u8, osccal: u8) -> Option<Rate> {
        let typical = |value| typical_hz(self.curve, value).map(u128::from);
        let (from, to) = (typical(calibration)?, typical(osccal)?);
        let hz = (u128::from(self.rate.hz) * to + from / 2) / from;
        Some(Rate { hz: hz as u64, ..self.rate })
    }
}

/// The frequency that `curve` has at `osccal`, on the line between two points.
fn typical_hz(curve: &[(u8, u64)], osccal: u8) -> Option<u64> {
    let next = curve.iter().position(|&(value, _)| osccal <= value)?;
    let (above, high) = curve[next];
    if above == osccal {
        return Some(high);
    }
    let (below, low) = curve[next.checked_sub(1)?];
    let (part, whole) = (u64::from(osccal - below), u64::from(above - below));
    Some((low * (whole - part) + high * part + whole / 2) / whole)
}

/// How far OSCCAL has the RC oscillator off its frequency at the calibration
/// byte, for what it times.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Trim {
    /// The frequency at the calibration byte.
    pub calibrated_hz: u64,
    pub hz: u64,
    pub nominal_hz: u64,
}

impl Default for Trim {
    /// OSCCAL holds the calibration byte.
    fn default() -> Trim {
        Trim { calibrated_hz: 1, hz: 1, nominal_hz: 1 }
    }
}

impl Trim {
    /// Whether the oscillator is too fast to time a write. DS40002061B section
    /// 9.12.1: "If the EEPROM or Flash are written, do not calibrate to more
    /// than 8.8MHz. Otherwise, the EEPROM or Flash write may fail." That is 10
    /// % above the nominal frequency, which DS40002307A section 6.4.1 has for
    /// the ATtiny13A's 9.6 MHz.
    pub fn is_too_fast(&self) -> bool {
        u128::from(self.hz) * 10 > u128::from(self.nominal_hz) * 11
    }

    /// How long the oscillator takes for what takes `time` at the calibration
    /// byte.
    fn stretched(&self, time: Time) -> Time {
        scaled(time, self.calibrated_hz, self.hz)
    }

    /// The time at the calibration byte that `time` counts for.
    fn counted(&self, time: Time) -> Time {
        scaled(time, self.hz, self.calibrated_hz)
    }
}

fn scaled(time: Time, multiply: u64, divide: u64) -> Time {
    let (ps, divide) = (u128::from(time.as_ps()) * u128::from(multiply), u128::from(divide));
    Time::from_ps(((ps + divide / 2) / divide) as u64)
}

/// A write of the EEPROM or the flash under way, which the RC oscillator times.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Programming {
    /// Until when its progress is counted.
    at: Time,
    /// The time that is left then, at the calibration byte.
    left: Time,
    /// The oscillator since then.
    trim: Trim,
}

impl Programming {
    /// One that starts at `now` and takes `time` at the calibration byte.
    pub fn new(now: Time, time: Time, trim: Trim) -> Programming {
        Programming { at: now, left: time, trim }
    }

    /// When it is over, if the oscillator stays as it is.
    pub fn end(&self) -> Time {
        self.at + self.trim.stretched(self.left)
    }

    /// The oscillator is as `trim` says from `now` on.
    pub fn follow(&mut self, now: Time, trim: Trim) {
        if trim != self.trim {
            let done = self.trim.counted(now - self.at);
            self.left = if done < self.left { self.left - done } else { Time::ZERO };
            (self.at, self.trim) = (now, trim);
        }
    }
}

#[cfg(test)]
mod tests;
