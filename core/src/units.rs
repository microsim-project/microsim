//! Frequencies and voltages, as datasheets give them: exact, in whole
//! hertz and microvolts.
//!
//! They are integers, as [`Time`](crate::sim::Time) is, so that a value a
//! description gives as a decimal is that value, comparisons with a
//! datasheet's limits are exact, and a run is the same on every platform.

use std::fmt;
use std::str::FromStr;

/// A frequency, in hertz.
///
/// It shows in the unit that suits it, exactly, and parses from a number
/// and a unit, as it shows:
///
/// ```
/// # use microsim_core::units::Frequency;
/// let crystal = Frequency::from_hz(32_768);
/// assert_eq!(crystal.to_string(), "32.768 kHz");
/// assert_eq!("32.768kHz".parse(), Ok(crystal));
/// assert_eq!("8 MHz".parse(), Ok(Frequency::from_mhz(8)));
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Frequency(u64);

impl Frequency {
    pub const fn from_hz(hz: u64) -> Frequency {
        Frequency(hz)
    }
    pub const fn from_khz(khz: u64) -> Frequency {
        Frequency::checked(khz.checked_mul(1_000))
    }
    pub const fn from_mhz(mhz: u64) -> Frequency {
        Frequency::checked(mhz.checked_mul(1_000_000))
    }
    pub const fn as_hz(self) -> u64 {
        self.0
    }

    /// Panics on `None`: a frequency out of range is a bug in the caller.
    const fn checked(hz: Option<u64>) -> Frequency {
        match hz {
            Some(hz) => Frequency(hz),
            None => panic!("frequency overflowed"),
        }
    }
}

/// The units a frequency shows and parses in, with the hertz in each and
/// the decimal places of a hertz.
const FREQUENCY_UNITS: [(&str, u64, usize); 4] =
    [("Hz", 1, 0), ("kHz", 1_000, 3), ("MHz", 1_000_000, 6), ("GHz", 1_000_000_000, 9)];

/// In the largest unit of which it is at least one, or in hertz if it is
/// zero, exactly, with no trailing zeros.
impl fmt::Display for Frequency {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        show(f, false, self.0, &FREQUENCY_UNITS)
    }
}

/// A number and a unit, such as `8MHz` or `32.768 kHz`: Hz, kHz, MHz or
/// GHz. A space between them is allowed.
impl FromStr for Frequency {
    type Err = ParseUnitError;

    fn from_str(text: &str) -> Result<Frequency, ParseUnitError> {
        match parse(text, "frequency", &FREQUENCY_UNITS)? {
            (false, hz) => Ok(Frequency(hz)),
            (true, 0) => Ok(Frequency(0)),
            (true, _) => Err(ParseUnitError::Negative(text.into())),
        }
    }
}

/// A voltage, in microvolts. It may be negative, as a datasheet's limits
/// below ground are.
///
/// It shows in the unit that suits it, exactly, and parses from a number
/// and a unit, as it shows:
///
/// ```
/// # use microsim_core::units::Voltage;
/// let supply = Voltage::from_mv(3_300);
/// assert_eq!(supply.to_string(), "3.3 V");
/// assert_eq!("3.3V".parse(), Ok(supply));
/// assert_eq!("-300 mV".parse(), Ok(Voltage::from_mv(-300)));
/// assert_eq!(supply.as_volts(), 3.3);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Voltage(i64);

impl Voltage {
    pub const fn from_uv(uv: i64) -> Voltage {
        Voltage(uv)
    }
    pub const fn from_mv(mv: i64) -> Voltage {
        Voltage::checked(mv.checked_mul(1_000))
    }
    pub const fn from_volts(volts: i64) -> Voltage {
        Voltage::checked(volts.checked_mul(1_000_000))
    }
    pub const fn as_uv(self) -> i64 {
        self.0
    }

    /// In volts, for arithmetic on the board's nets, which is in floating
    /// point. Exact for every voltage a datasheet gives.
    #[expect(clippy::cast_precision_loss, reason = "exact below 2^53 µV, 9 GV")]
    pub const fn as_volts(self) -> f64 {
        self.0 as f64 / 1e6
    }

    /// Panics on `None`: a voltage out of range is a bug in the caller.
    const fn checked(uv: Option<i64>) -> Voltage {
        match uv {
            Some(uv) => Voltage(uv),
            None => panic!("voltage overflowed"),
        }
    }
}

/// The units a voltage shows and parses in, with the microvolts in each
/// and the decimal places of a microvolt.
const VOLTAGE_UNITS: [(&str, u64, usize); 3] =
    [("µV", 1, 0), ("mV", 1_000, 3), ("V", 1_000_000, 6)];

/// In the largest unit of which it is at least one, or in volts if it is
/// zero, exactly, with no trailing zeros.
impl fmt::Display for Voltage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        show(f, self.0 < 0, self.0.unsigned_abs(), &VOLTAGE_UNITS)
    }
}

/// A number and a unit, such as `3.3V`, `-0.3 V` or `500mV`: uV or µV, mV
/// or V. A space between them is allowed.
impl FromStr for Voltage {
    type Err = ParseUnitError;

    fn from_str(text: &str) -> Result<Voltage, ParseUnitError> {
        let (negative, uv) = parse(text, "voltage", &VOLTAGE_UNITS)?;
        let uv = i64::try_from(uv).map_err(|_| ParseUnitError::TooLarge(text.into()))?;
        Ok(Voltage(if negative { -uv } else { uv }))
    }
}

/// Show `amount` of the smallest unit of `units`, in the largest of which
/// it is at least one, or in the base unit, the first without decimal
/// places that is at least 1 Hz or 1 V, if it is zero.
fn show(
    f: &mut fmt::Formatter<'_>,
    negative: bool,
    amount: u64,
    units: &[(&str, u64, usize)],
) -> fmt::Result {
    let (unit, per_unit, places) = match amount {
        0 => *units.iter().find(|&&(name, ..)| name == "Hz" || name == "V").unwrap_or(&units[0]),
        _ => *units.iter().rev().find(|&&(_, per_unit, _)| amount >= per_unit).unwrap_or(&units[0]),
    };
    let sign = if negative { "-" } else { "" };
    let fraction = format!("{:0places$}", amount % per_unit);
    let fraction = if places == 0 { "" } else { fraction.trim_end_matches('0') };
    match fraction.is_empty() {
        true => write!(f, "{sign}{} {unit}", amount / per_unit),
        false => write!(f, "{sign}{}.{fraction} {unit}", amount / per_unit),
    }
}

/// Why text is not a frequency or a voltage.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ParseUnitError {
    /// It does not start with a number.
    NoNumber { text: String, what: &'static str },
    /// It has a number and no unit.
    NoUnit { text: String, units: String },
    /// Its unit is not one of the quantity's.
    Unit { unit: String, what: &'static str, units: String },
    /// It has a part of the smallest unit: of a hertz, or of a microvolt.
    TooFine(String),
    /// It does not fit.
    TooLarge(String),
    /// It is a frequency below zero.
    Negative(String),
}

impl fmt::Display for ParseUnitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ParseUnitError::NoNumber { text, what } => {
                write!(f, "{text:?} is not a {what}: it needs a number first")
            }
            ParseUnitError::NoUnit { text, units } => write!(f, "{text:?} needs a unit: {units}"),
            ParseUnitError::Unit { unit, what, units } => {
                write!(f, "{unit:?} is not a unit of {what}: use {units}")
            }
            ParseUnitError::TooFine(text) => write!(f, "{text:?} is finer than can be told apart"),
            ParseUnitError::TooLarge(text) => write!(f, "{text:?} is too large"),
            ParseUnitError::Negative(text) => write!(f, "{text:?} is below zero"),
        }
    }
}

impl std::error::Error for ParseUnitError {}

/// Read a number and a unit of `units`, as whether it is negative and an
/// amount of the smallest unit. `what` names the quantity. "u" stands for
/// "µ".
fn parse(
    text: &str,
    what: &'static str,
    units: &[(&str, u64, usize)],
) -> Result<(bool, u64), ParseUnitError> {
    let names = || {
        let names: Vec<String> = units.iter().map(|&(name, ..)| name.replace('µ', "u")).collect();
        names.join(", ")
    };
    let (negative, rest) = match text.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, text),
    };
    let end = rest.find(|c: char| !c.is_ascii_digit() && c != '.').unwrap_or(rest.len());
    let (number, unit) = rest.split_at(end);
    let (whole, fraction) = number.split_once('.').unwrap_or((number, ""));
    if whole.is_empty() || fraction.contains('.') {
        return Err(ParseUnitError::NoNumber { text: text.into(), what });
    }
    let unit = unit.strip_prefix(' ').unwrap_or(unit);
    if unit.is_empty() {
        return Err(ParseUnitError::NoUnit { text: text.into(), units: names() });
    }
    let spelled = unit.replacen('u', "µ", usize::from(unit.starts_with('u')));
    let Some(&(_, per_unit, places)) = units.iter().find(|&&(name, ..)| name == spelled) else {
        return Err(ParseUnitError::Unit { unit: unit.into(), what, units: names() });
    };
    let fraction = fraction.trim_end_matches('0');
    if fraction.len() > places {
        return Err(ParseUnitError::TooFine(text.into()));
    }
    let too_large = || ParseUnitError::TooLarge(text.into());
    let whole: u64 = whole.parse().map_err(|_| too_large())?;
    let fraction: u64 = match fraction {
        "" => 0,
        digits => {
            digits.parse::<u64>().expect("digits") * 10u64.pow((places - digits.len()) as u32)
        }
    };
    let amount = whole.checked_mul(per_unit).and_then(|amount| amount.checked_add(fraction));
    Ok((negative, amount.ok_or_else(too_large)?))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_frequency_shows_exactly_in_the_largest_unit_it_has_one_of() {
        let shown = |hz| Frequency::from_hz(hz).to_string();
        assert_eq!(shown(0), "0 Hz");
        assert_eq!(shown(50), "50 Hz");
        assert_eq!(shown(32_768), "32.768 kHz");
        assert_eq!(shown(8_000_000), "8 MHz");
        assert_eq!(shown(11_059_200), "11.0592 MHz");
        assert_eq!(shown(2_400_000_000), "2.4 GHz");
    }

    #[test]
    fn a_frequency_parses_from_a_number_and_a_unit() {
        assert_eq!("32768Hz".parse(), Ok(Frequency::from_hz(32_768)));
        assert_eq!("32.768kHz".parse(), Ok(Frequency::from_hz(32_768)));
        assert_eq!("16 MHz".parse(), Ok(Frequency::from_mhz(16)));
        assert_eq!("1GHz".parse(), Ok(Frequency::from_mhz(1_000)));
        assert_eq!(Frequency::from_khz(455), Frequency::from_hz(455_000));
    }

    #[test]
    fn a_voltage_shows_exactly_in_the_largest_unit_it_has_one_of() {
        let shown = |uv| Voltage::from_uv(uv).to_string();
        assert_eq!(shown(0), "0 V");
        assert_eq!(shown(3_300_000), "3.3 V");
        assert_eq!(shown(-300_000), "-300 mV");
        assert_eq!(shown(-5_500_000), "-5.5 V");
        assert_eq!(shown(1_250), "1.25 mV");
        assert_eq!(shown(7), "7 µV");
    }

    #[test]
    fn a_voltage_parses_from_a_number_and_a_unit_with_its_sign() {
        assert_eq!("3.3V".parse(), Ok(Voltage::from_mv(3_300)));
        assert_eq!("-0.3 V".parse(), Ok(Voltage::from_mv(-300)));
        assert_eq!("500mV".parse(), Ok(Voltage::from_mv(500)));
        assert_eq!("20uV".parse(), Ok(Voltage::from_uv(20)));
        assert_eq!("20 µV".parse(), Ok(Voltage::from_uv(20)));
        assert_eq!(Voltage::from_volts(5), Voltage::from_mv(5_000));
    }

    #[test]
    fn a_frequency_and_a_voltage_parse_back_from_how_they_show() {
        for hz in [0, 1, 999, 1_000, 32_768, 11_059_200, 48_000_000, u64::MAX] {
            let frequency = Frequency::from_hz(hz);
            assert_eq!(frequency.to_string().parse(), Ok(frequency));
        }
        for uv in [0, 1, -1, 999, -300_000, 3_300_000, i64::MAX, -i64::MAX] {
            let voltage = Voltage::from_uv(uv);
            assert_eq!(voltage.to_string().parse(), Ok(voltage));
        }
    }

    /// 3.3 V and 1.8 V have no exact binary fraction, but as microvolts
    /// they convert to the nearest one, the same that the literal is.
    #[test]
    fn a_voltage_in_volts_is_the_decimal_it_was_given_as() {
        assert_eq!(Voltage::from_mv(3_300).as_volts().to_bits(), 3.3_f64.to_bits());
        assert_eq!(Voltage::from_mv(1_800).as_volts().to_bits(), 1.8_f64.to_bits());
        assert_eq!(Voltage::from_mv(-300).as_volts().to_bits(), (-0.3_f64).to_bits());
    }

    #[test]
    fn text_that_is_not_a_frequency_or_a_voltage_says_what_is_wrong() {
        let frequency = |text: &str| text.parse::<Frequency>().unwrap_err().to_string();
        let voltage = |text: &str| text.parse::<Voltage>().unwrap_err().to_string();
        assert_eq!(frequency("MHz"), "\"MHz\" is not a frequency: it needs a number first");
        assert_eq!(frequency("8"), "\"8\" needs a unit: Hz, kHz, MHz, GHz");
        assert_eq!(frequency("8ms"), "\"ms\" is not a unit of frequency: use Hz, kHz, MHz, GHz");
        assert_eq!(frequency("0.5Hz"), "\"0.5Hz\" is finer than can be told apart");
        assert_eq!(frequency("-8MHz"), "\"-8MHz\" is below zero");
        assert_eq!(frequency("99999999999999GHz"), "\"99999999999999GHz\" is too large");
        assert_eq!(voltage("3.3"), "\"3.3\" needs a unit: uV, mV, V");
        assert_eq!(voltage("3.3.3V"), "\"3.3.3V\" is not a voltage: it needs a number first");
        assert_eq!(voltage("1.0000001V"), "\"1.0000001V\" is finer than can be told apart");
        assert_eq!(voltage("5A"), "\"A\" is not a unit of voltage: use uV, mV, V");
    }

    #[test]
    #[should_panic(expected = "frequency overflowed")]
    fn a_frequency_out_of_range_is_an_error_not_a_wraparound() {
        let _ = Frequency::from_mhz(u64::MAX);
    }
}
