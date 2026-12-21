//! How fast a chip may be clocked at a supply voltage.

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
