//! A clock that the board drives into a pin, which a peripheral counts:
//! Timer_A's TACLK and INCLK, the UARTs' UCLK, and UCLKI of the MSP430FR2433's
//! I2C master.
//!
//! The clock is the one that the pin reads from its net, as the board's
//! [`Drive::Clock`](microsim_core::sim::net::Drive::Clock) gives it, with its
//! frequency and its rising edges. Nothing happens at each of those. Such a
//! clock has a duty cycle of 50 %, within the 50 % ± 10 % that SLASE59F tables
//! 5-13 and 5-14 ask for. A pin that carries no clock, or one that is not a
//! whole number of hertz, faults, and so does a change of the clock while the
//! peripheral counts it. A clock faster than the chip allows is a finding, as
//! is one whose levels are not sure to reach the pin's thresholds.

use microsim_core::chip::SpeedGrade;
use microsim_core::chip::oscillator::external_clock;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Nets, Rails};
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
    fn exceeded(&self, hz: u64, nets: &Nets) -> bool {
        let clock = Frequency::from_hz(hz);
        match self {
            Limit::Fixed(fastest) => clock > *fastest,
            Limit::Supply { speed, rails } => {
                let Some(volts) = nets.voltage(rails.vcc, rails.gnd) else { return false };
                speed.lowest_voltage(clock).is_none_or(|needs| needs.as_volts() > volts)
            }
        }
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
    let finding = match limit.exceeded(hz, nets) {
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
