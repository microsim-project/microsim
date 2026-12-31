//! A clock that the board drives into a pin, which a peripheral counts:
//! UCLKI of the MSP430FR2433's I2C master, and the rises at Timer_A's TACLK
//! and INCLK and at the UARTs' UCLK.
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
//! Timer_A and the UARTs count [`Rises`] instead, whatever the pin reads, as
//! [`Counted`] has them with the clocks of the clock module. Their pulses and
//! clocks are checked against the same limit. A UART's half periods, at which
//! it samples in low-frequency mode, are from a rise to the next fall and from
//! there to the next rise.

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
        false => external.levels_check(pin.net, time, by),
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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rises(pub Pin);

/// The edges at a pin to `level`, high or low: changes to it from any other
/// level.
#[derive(Clone, Copy, Debug)]
struct To {
    pin: Pin,
    level: Level,
}

/// One wave that a pin reads, from after `after` until `end`, the start of
/// the next, or [`Time::MAX`] for the last, and whether it starts with an
/// edge at `after`.
struct Part {
    after: Time,
    end: Time,
    wave: Wave,
    edge: bool,
}

impl To {
    /// The waves that the pin reads after `from`, oldest first: the first
    /// is the one it reads at `from`, and the others start with a change.
    fn parts(self, nets: &Nets, from: Time) -> impl Iterator<Item = Part> + use<'_> {
        let input = self.pin.input;
        let (range, wave) = nets.reading_wave_at(input, from);
        let first = Part { after: from, end: range.end, wave, edge: false };
        successors(Some(first), move |part| {
            let start = part.end;
            (start != Time::MAX).then(|| {
                let (range, wave) = nets.reading_wave_at(input, start);
                let edge =
                    wave.at(start) == self.level && nets.reading_before(input, start) != self.level;
                Part { after: start, end: range.end, wave, edge }
            })
        })
    }

    /// How many there are after `from` and up to `to`.
    fn between(self, nets: &Nets, from: Time, to: Time) -> u64 {
        let parts = self.parts(nets, from).take_while(|part| part.after <= to);
        let edges = parts.map(|part| {
            let within = part.wave.edges_to(self.level);
            let within = within.map_or(0, |edges| edges.between(part.after, to.min(part.end - PS)));
            u64::from(part.edge) + within
        });
        edges.sum()
    }

    /// The time of the `n`th after `from`, counting from 1, if the pin has
    /// read it by now or reads a clock now that brings it.
    fn nth_after(self, nets: &Nets, from: Time, n: u64) -> Option<Time> {
        let mut left = n;
        for part in self.parts(nets, from) {
            if part.edge {
                left -= 1;
                if left == 0 {
                    return Some(part.after);
                }
            }
            let Some(edges) = part.wave.edges_to(self.level) else { continue };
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
}

impl Rises {
    fn to(self) -> To {
        To { pin: self.0, level: Level::High }
    }

    fn parts(self, nets: &Nets, from: Time) -> impl Iterator<Item = Part> + use<'_> {
        self.to().parts(nets, from)
    }

    /// How many there are after `from` and up to `to`.
    pub fn between(self, nets: &Nets, from: Time, to: Time) -> u64 {
        self.to().between(nets, from, to)
    }

    /// The time of the `n`th after `from`, counting from 1, if the pin has
    /// read it by now or reads a clock now that brings it.
    pub fn nth_after(self, nets: &Nets, from: Time, n: u64) -> Option<Time> {
        self.to().nth_after(nets, from, n)
    }

    /// The time of the first fall after `from`, a change to low from any other
    /// level, if the pin has read it by now or reads a clock now that brings
    /// it.
    pub fn fall_after(self, nets: &Nets, from: Time) -> Option<Time> {
        To { pin: self.0, level: Level::Low }.nth_after(nets, from, 1)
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
        self.wave_check(nets, &part, limit, by)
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
            pulse.into_iter().chain(self.wave_check(nets, &part, limit, by))
        });
        findings.collect()
    }

    fn wave_check(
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

/// A clock that a peripheral counts the rising edges of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Counted {
    /// A clock that the clock module gives, such as SMCLK.
    Line(Tick),
    /// What a pin reads, such as TACLK or UCLK.
    Pin(Rises),
}

impl Counted {
    /// How many edges there are after `from` and up to `to`.
    pub fn edges_between(self, nets: &Nets, from: Time, to: Time) -> u64 {
        match self {
            Counted::Line(tick) => tick.edges_between(from, to),
            Counted::Pin(rises) => rises.between(nets, from, to),
        }
    }

    /// The time of the `n`th edge after `from`, counting from 1, if it is
    /// known by now.
    pub fn nth_after(self, nets: &Nets, from: Time, n: u64) -> Option<Time> {
        match self {
            Counted::Line(tick) => Some(tick.nth_after(from, n)),
            Counted::Pin(rises) => rises.nth_after(nets, from, n),
        }
    }

    /// The first edge at or after `time`, if it is known by now.
    pub fn at_or_after(self, nets: &Nets, time: Time) -> Option<Time> {
        match self {
            Counted::Line(tick) => Some(tick.at_or_after(time)),
            Counted::Pin(rises) => {
                rises.nth_after(nets, Time::from_ps(time.as_ps().saturating_sub(1)), 1)
            }
        }
    }

    /// The time `halves` half periods after `from`, an edge, if it is known
    /// by now: for a pin, the rise `halves / 2` after it, and for an odd
    /// count the fall after that. A half period is from a rise to the next
    /// fall, and from that fall to the next rise.
    pub fn halves_after(self, nets: &Nets, from: Time, halves: u64) -> Option<Time> {
        let rises = match self {
            Counted::Line(tick) => return Some(tick.halves_after(from, halves)),
            Counted::Pin(rises) => rises,
        };
        let rise = match halves / 2 {
            0 => from,
            n => rises.nth_after(nets, from, n)?,
        };
        match halves % 2 {
            0 => Some(rise),
            _ => rises.fall_after(nets, rise),
        }
    }

    /// The clock that a peripheral's clock domain follows: the line, or the
    /// clock that the pin reads now. A pin that reads levels leaves the
    /// domain on the chip's clock.
    pub fn tick(self, nets: &Nets) -> Option<Tick> {
        match self {
            Counted::Line(tick) => Some(tick),
            Counted::Pin(Rises(pin)) => carried(nets, pin),
        }
    }

    /// The line, if it is one.
    pub fn line(self) -> Option<Tick> {
        match self {
            Counted::Line(tick) => Some(tick),
            Counted::Pin(_) => None,
        }
    }

    /// The pin, if it is one.
    pub fn pin(self) -> Option<Rises> {
        match self {
            Counted::Line(_) => None,
            Counted::Pin(rises) => Some(rises),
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
