//! How fast a chip may be clocked at a supply voltage.

use super::power::Supplied;
use crate::finding::{Finding, FindingKind, interned};
use crate::sim::net::{InputId, Level, NetId};
use crate::sim::{Builder, DeviceCx};
use crate::units::{Frequency, Voltage};

/// The highest clock frequency that a chip's supply allows, by its voltage.
///
/// It is given as points, as a datasheet's figure "Maximum Frequency vs. VCC"
/// has them: linear between two points, and from the last on constant. Below
/// the first nothing is given.
///
/// ```
/// # use microsim_core::chip::SpeedGrade;
/// # use microsim_core::units::{Frequency, Voltage};
/// let volts = Voltage::from_mv;
/// let mhz = Frequency::from_mhz;
/// let speed = SpeedGrade::new(vec![(volts(2_700), mhz(8)), (volts(4_500), mhz(16))]).unwrap();
/// assert_eq!(speed.lowest_voltage(mhz(12)), Some(volts(3_600)));
/// assert_eq!(speed.lowest_voltage(mhz(20)), None);
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SpeedGrade {
    /// At least one, both rising.
    points: Vec<(Voltage, Frequency)>,
}

impl SpeedGrade {
    /// The speed grade with `points`: at least one, each at a higher voltage
    /// and frequency than the one before it.
    pub fn new(points: Vec<(Voltage, Frequency)>) -> Result<SpeedGrade, String> {
        if points.is_empty() {
            return Err("no frequency is given at any voltage".into());
        }
        for pair in points.windows(2) {
            let ((below, slow), (above, fast)) = (pair[0], pair[1]);
            if below >= above || slow >= fast {
                return Err(format!("{fast} at {above} is not above {slow} at {below}"));
            }
        }
        Ok(SpeedGrade { points })
    }

    /// The points it is given as, by rising voltage.
    pub fn points(&self) -> &[(Voltage, Frequency)] {
        &self.points
    }

    /// The highest frequency that any voltage allows.
    pub fn fastest(&self) -> Frequency {
        self.points[self.points.len() - 1].1
    }

    /// The lowest voltage at which the clock may have the frequency `clock`,
    /// to the microvolt above, or `None` if it may at none.
    pub fn lowest_voltage(&self, clock: Frequency) -> Option<Voltage> {
        let next = self.points.iter().position(|&(_, fastest)| clock <= fastest)?;
        let (above, fast) = self.points[next];
        let Some(before) = next.checked_sub(1) else { return Some(above) };
        let (below, slow) = self.points[before];
        let rise = i128::from(above.as_uv() - below.as_uv());
        let of = |from: Frequency, to: Frequency| i128::from(to.as_hz() - from.as_hz());
        let (part, whole) = (of(slow, clock), of(slow, fast));
        let more = (rise * part + whole - 1) / whole;
        let more = i64::try_from(more).expect("no more than between the two points");
        Some(Voltage::from_uv(below.as_uv() + more))
    }
}

/// More than any supply has, for a clock that no voltage allows.
const NEVER: Voltage = Voltage::from_uv(i64::MAX);

/// Less than any supply has, for a clock that is stopped.
const ALWAYS: Voltage = Voltage::from_uv(i64::MIN);

/// The voltage above which the check finds the clock slow enough. That moves
/// as a clock starts, so that the check looks again then.
fn threshold(speed: &SpeedGrade, clock: Frequency) -> Voltage {
    if clock.as_hz() == 0 {
        return ALWAYS;
    }
    speed.lowest_voltage(clock).unwrap_or(NEVER)
}

/// Watches that a supply allows the frequency of the chip's clock.
pub(super) struct SpeedCheck {
    speed: SpeedGrade,
    supply: Supplied,
    gnd: NetId,
    /// The frequency of the chip's clock, or zero while nothing runs from it.
    clock: Frequency,
    /// High while the supply is at the lowest voltage for `clock` or above.
    enough: InputId,
    /// How often the supply's net had changed at the last check, if there was
    /// one. A comparator's reading that changes counts as a change.
    seen: Option<u64>,
    /// The clock is too fast for the supply, and that has been reported.
    reported: bool,
}

impl SpeedCheck {
    /// Watch `supply` above `gnd`, if it has a speed grade.
    pub(super) fn new(sim: &mut Builder, supply: &Supplied, gnd: NetId) -> Option<SpeedCheck> {
        let speed = supply.speed.clone()?;
        let (clock, now) = (Frequency::from_hz(0), sim.now());
        let volts = threshold(&speed, clock).as_volts();
        let enough = sim.nets_mut().add_movable_crossing(supply.net, gnd, volts, now);
        let supply = supply.clone();
        Some(SpeedCheck { speed, supply, gnd, clock, enough, seen: None, reported: false })
    }

    /// The chip's clock has the frequency `clock` from now on.
    pub(super) fn set_clock(&mut self, clock: Frequency, cx: &mut DeviceCx) {
        if clock == self.clock {
            return;
        }
        self.clock = clock;
        cx.move_crossing(self.enough, threshold(&self.speed, clock));
    }

    /// Report a clock that has become too fast for the supply. A supply that
    /// is below its operating range, or has no known voltage, is a finding of
    /// its own.
    pub(super) fn check(&mut self, cx: &mut DeviceCx) {
        let changes = cx.nets.changes(self.supply.net);
        if self.seen.replace(changes) == Some(changes) {
            return;
        }
        let too_fast = cx.nets.reading(self.enough) == Level::Low && self.in_range(cx);
        if too_fast && !self.reported {
            let Supplied { name, net, .. } = &self.supply;
            let clock = self.clock;
            let by = interned(match self.speed.lowest_voltage(clock) {
                Some(volts) => format!("the clock ({clock}, which needs {name} at {volts})"),
                None => {
                    let fastest = self.speed.fastest();
                    format!("the clock ({clock}, where {name} allows {fastest} at most)")
                }
            });
            let kind = FindingKind::SpeedGrade;
            cx.report(Finding { kind, net: Some(*net), time: cx.time, by, component: () });
        }
        self.reported = too_fast;
    }

    /// Whether the supply has its minimum voltage, if it has one.
    fn in_range(&self, cx: &DeviceCx) -> bool {
        let minimum = self.supply.range.and_then(|range| range.minimum);
        minimum.is_none_or(|minimum| {
            cx.nets.crossing(self.supply.net, self.gnd, minimum.as_volts()) == Level::High
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn speed(points: &[(i64, u64)]) -> Result<SpeedGrade, String> {
        let point = |&(mv, khz): &_| (Voltage::from_mv(mv), Frequency::from_khz(khz));
        SpeedGrade::new(points.iter().map(point).collect())
    }

    #[test]
    fn a_frequency_between_two_points_needs_a_voltage_between_theirs() {
        let speed = speed(&[(1800, 4_000), (2700, 10_000), (4500, 20_000)]).unwrap();
        let needs = |hz| speed.lowest_voltage(Frequency::from_hz(hz)).map(Voltage::as_uv);
        assert_eq!(needs(7_000_000), Some(2_250_000));
        assert_eq!(needs(10_000_000), Some(2_700_000));
        assert_eq!(needs(16_000_000), Some(3_780_000));
        assert_eq!(needs(20_000_000), Some(4_500_000));
        assert_eq!(needs(4_000_001), Some(1_800_001), "not a microvolt too few");
    }

    #[test]
    fn a_frequency_up_to_the_first_point_needs_the_first_voltage() {
        let speed = speed(&[(1800, 4_000), (2700, 10_000)]).unwrap();
        for hz in [0, 32_768, 4_000_000] {
            let needs = speed.lowest_voltage(Frequency::from_hz(hz));
            assert_eq!(needs, Some(Voltage::from_mv(1800)), "{hz} Hz");
        }
    }

    #[test]
    fn no_voltage_allows_a_frequency_above_the_last_point() {
        let speed = speed(&[(4500, 16_000)]).unwrap();
        assert_eq!(speed.fastest(), Frequency::from_mhz(16));
        assert_eq!(speed.lowest_voltage(Frequency::from_hz(16_000_001)), None);
    }

    #[test]
    fn a_speed_grade_keeps_its_points() {
        let speed = speed(&[(1800, 4_000), (2700, 10_000)]).unwrap();
        let points = [
            (Voltage::from_mv(1800), Frequency::from_mhz(4)),
            (Voltage::from_mv(2700), Frequency::from_mhz(10)),
        ];
        assert_eq!(speed.points(), points);
    }

    #[test]
    fn points_that_do_not_rise_are_refused() {
        assert_eq!(speed(&[]).unwrap_err(), "no frequency is given at any voltage");
        for (points, why) in [
            ([(2700, 8_000), (2700, 16_000)], "16 MHz at 2.7 V is not above 8 MHz at 2.7 V"),
            ([(2700, 8_000), (4500, 8_000)], "8 MHz at 4.5 V is not above 8 MHz at 2.7 V"),
            ([(4500, 16_000), (2700, 20_000)], "20 MHz at 2.7 V is not above 16 MHz at 4.5 V"),
        ] {
            assert_eq!(speed(&points).unwrap_err(), why);
        }
    }
}
