//! A clock that the board drives into a pin, which a peripheral counts: the
//! UARTs' UCLK and UCLKI of the MSP430FR2433's I2C master, and the rises at
//! Timer_A's TACLK and INCLK.
//!
//! The clock is the one that the pin reads from its net, as the board's
//! [`Drive::Clock`](microsim_core::sim::net::Drive::Clock) gives it, with its
//! frequency and its rising edges. Nothing happens at each of those. Such a
//! clock has a duty cycle of 50 %, within the 50 % ± 10 % that SLASE59F tables
//! 5-13 and 5-14 ask for. A pin that carries no clock, or one that is not a
//! whole number of hertz, faults, and so does a change of the clock while the
//! peripheral counts it. A clock faster than the chip allows is a finding, as
//! is one whose levels are not sure to reach the pin's thresholds.
//!
//! Timer_A counts [`Rises`] instead, whatever the pin reads. Its pulses and
//! clocks are checked against the same limit.

use std::iter::successors;

use microsim_core::chip::SpeedGrade;
use microsim_core::chip::oscillator::external_clock;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Level, Nets, Rails, Square, Wave};
use microsim_core::units::Frequency;
use microsim_core::{Finding, PeripheralFault};

use crate::bcs::Tick;
use crate::port::Pin;

/// The fastest clock that a peripheral may count at a pin.
#[derive(Clone, Debug, PartialEq)]
pub enum Limit {
    /// A frequency that the datasheet gives, such as SLASE59F's fTA.
    Fixed(Frequency),
    /// fSYSTEM, which the speed grade of the supply on `rails` gives at its
    /// voltage, as SLAS735J has it for fTA and fUSCI.
    Supply { speed: SpeedGrade, rails: Rails },
}

impl Limit {
    /// Whether a clock of `hz` is faster than this allows on `nets`. A supply
    /// whose voltage nobody knows is a finding of its own.
    fn exceeded(&self, clock: Frequency, nets: &Nets) -> bool {
        match self {
            Limit::Fixed(fastest) => clock > *fastest,
            Limit::Supply { speed, rails } => {
                let Some(volts) = nets.voltage(rails.vcc, rails.gnd) else { return false };
                speed.lowest_voltage(clock).is_none_or(|needs| needs.as_volts() > volts)
            }
        }
    }

    /// Whether a high or low pulse of `duration` is shorter than this allows
    /// on `nets`: than the shorter half of the fastest clock, at the duty
    /// cycle of 40 % that the 50 % ± 10 % of the datasheets allows.
    fn too_short(&self, duration: Time, nets: &Nets) -> bool {
        // The clock whose 40 % of a period is `duration`.
        let hz = 400_000_000_000 / duration.as_ps().max(1);
        self.exceeded(Frequency::from_hz(hz), nets)
    }
}

/// What faults a peripheral that counts a pin that carries no clock.
pub const NO_CLOCK: PeripheralFault =
    PeripheralFault::Unmodelled { what: "counting a pin that carries no clock" };

/// The clock that `pin` carries now, which a peripheral that `by` names
/// starts to count at `time`, and a finding if it is faster than `limit`
/// allows or the pin is not sure to see it.
pub fn clock(
    nets: &Nets,
    pin: Pin,
    limit: &Limit,
    (time, by): (Time, &'static str),
) -> Result<(Tick, Option<Finding<()>>), PeripheralFault> {
    let external = external_clock(nets, pin.input).ok_or(NO_CLOCK)?;
    let Some(hz) = external.clock.hz() else {
        return Err(PeripheralFault::Unmodelled {
            what: "counting a clock at a pin that is not a whole number of hertz",
        });
    };
    let finding = match limit.exceeded(Frequency::from_hz(hz), nets) {
        true => Some(Finding::clock_frequency(pin.net, time, by)),
        false => external.check_levels(pin.net, time, by),
    };
    Ok((Tick::new(hz, external.clock.from()), finding))
}

/// The clock that `pin` carries now, if it carries one.
pub fn carried(nets: &Nets, pin: Pin) -> Option<Tick> {
    let clock = external_clock(nets, pin.input)?.clock;
    Some(Tick::new(clock.hz()?, clock.from()))
}

const PS: Time = Time::from_ps(1);

/// The rising edges at a pin, whatever it reads: a clock, whose edges follow
/// from its frequency, or levels that change at any time, such as the
/// pulses of a flow meter. A rise is a change to high from any other level.
#[derive(Clone, Copy, Debug)]
pub struct Rises(pub Pin);

/// One wave that a pin reads, from after `after` until `end`, the start of
/// the next, or [`Time::MAX`] for the last, and whether it starts with a rise
/// at `after`.
struct Part {
    after: Time,
    end: Time,
    wave: Wave,
    rise: bool,
}

impl Rises {
    /// The waves that the pin reads after `from`, oldest first: the first
    /// is the one it reads at `from`, and the others start with a change.
    fn parts(self, nets: &Nets, from: Time) -> impl Iterator<Item = Part> + use<'_> {
        let input = self.0.input;
        let (range, wave) = nets.reading_wave_at(input, from);
        let first = Part { after: from, end: range.end, wave, rise: false };
        successors(Some(first), move |part| {
            let start = part.end;
            (start != Time::MAX).then(|| {
                let (range, wave) = nets.reading_wave_at(input, start);
                let rise = wave.at(start) == Level::High
                    && nets.reading_before(input, start) != Level::High;
                Part { after: start, end: range.end, wave, rise }
            })
        })
    }

    /// How many there are after `from` and up to `to`.
    pub fn between(self, nets: &Nets, from: Time, to: Time) -> u64 {
        let parts = self.parts(nets, from).take_while(|part| part.after <= to);
        let rises = parts.map(|part| {
            let within = part.wave.edges_to(Level::High);
            let within = within.map_or(0, |edges| edges.between(part.after, to.min(part.end - PS)));
            u64::from(part.rise) + within
        });
        rises.sum()
    }

    /// The time of the `n`th after `from`, counting from 1, if the pin has
    /// read it by now or reads a clock now that brings it.
    pub fn nth_after(self, nets: &Nets, from: Time, n: u64) -> Option<Time> {
        let mut left = n;
        for part in self.parts(nets, from) {
            if part.rise {
                left -= 1;
                if left == 0 {
                    return Some(part.after);
                }
            }
            let Some(edges) = part.wave.edges_to(Level::High) else { continue };
            let within = match part.end {
                Time::MAX => u64::MAX,
                end => edges.between(part.after, end - PS),
            };
            if left <= within {
                return edges.nth_after(part.after, left);
            }
            left -= within;
        }
        None
    }

    /// The findings on what the pin reads at `time`, as a peripheral that
    /// `by` names starts to count it there: a clock faster than `limit`
    /// allows, and a level the pin is not sure to read.
    pub fn check_at(
        self,
        nets: &Nets,
        limit: &Limit,
        (time, by): (Time, &'static str),
    ) -> Option<Finding<()>> {
        let part = self.parts(nets, time).next().expect("the pin reads a wave at any time");
        self.check_wave(nets, &part, limit, by)
    }

    /// The findings on each wave that the pin starts to read after `from` and
    /// up to `to`, as a peripheral that `by` names counts it: those of
    /// [`Rises::check_at`], and a pulse shorter than `limit` allows that ends
    /// as the wave starts.
    pub fn check(
        self,
        nets: &Nets,
        limit: &Limit,
        (from, to): (Time, Time),
        by: &'static str,
    ) -> Vec<Finding<()>> {
        let parts = self.parts(nets, from).skip(1).take_while(|part| part.after <= to);
        let findings = parts.flat_map(|part| {
            let (began, _) = nets.reading_stretch_at(self.0.input, part.after - PS);
            let short = limit.too_short(part.after - began, nets);
            let pulse = short.then(|| Finding::pulse_duration(self.0.net, part.after, by));
            pulse.into_iter().chain(self.check_wave(nets, &part, limit, by))
        });
        findings.collect()
    }

    fn check_wave(
        self,
        nets: &Nets,
        part: &Part,
        limit: &Limit,
        by: &'static str,
    ) -> Option<Finding<()>> {
        let (net, time) = (self.0.net, part.after);
        match part.wave {
            Wave::Steady(level) => Finding::unclear_input(level, net, time, by),
            Wave::Clock { clock, .. } if limit.exceeded(frequency(clock), nets) => {
                Some(Finding::clock_frequency(net, time, by))
            }
            Wave::Clock { high, low, .. } => {
                let unclear = [(high, Level::High), (low, Level::Low)].into_iter();
                let mut unclear = unclear.filter(|(read, driven)| read != driven);
                unclear.next().and_then(|(read, _)| Finding::unclear_input(read, net, time, by))
            }
        }
    }
}

/// The frequency of `clock`, to the hertz above.
fn frequency(clock: Square) -> Frequency {
    let hz = clock.frequency().as_hz().div_ceil(u64::from(clock.divider()));
    Frequency::from_hz(hz)
}

#[cfg(test)]
mod tests;
