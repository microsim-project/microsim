//! Frequencies, voltages, currents, resistances, capacitances and ratios, as
//! datasheets give them: exact, in whole hertz, microvolts, nanoamperes,
//! microohms, attofarads and parts per million.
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

/// A number of volts, to the nearest microvolt.
///
/// ```
/// # use microsim_core::units::Voltage;
/// assert_eq!(Voltage::from(3.3), Voltage::from_mv(3_300));
/// ```
///
/// # Panics
///
/// If the number is not finite or too large for a [`Voltage`].
impl From<f64> for Voltage {
    #[expect(clippy::cast_possible_truncation, reason = "checked to be in range")]
    #[expect(clippy::cast_precision_loss, reason = "a bound of the range")]
    fn from(volts: f64) -> Voltage {
        let uv = (volts * 1e6).round();
        assert!(uv.abs() < i64::MAX as f64, "{volts} V is no voltage");
        Voltage(uv as i64)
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

/// A current, in nanoamperes, whichever way it flows.
///
/// It shows in the unit that suits it, exactly, and parses from a number
/// and a unit, as it shows:
///
/// ```
/// # use microsim_core::units::Current;
/// let sunk = Current::from_ma(20);
/// assert_eq!(sunk.to_string(), "20 mA");
/// assert_eq!("20mA".parse(), Ok(sunk));
/// assert_eq!("400 uA".parse(), Ok(Current::from_ua(400)));
/// assert_eq!(sunk.as_amps(), 0.02);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Current(u64);

impl Current {
    pub const ZERO: Current = Current(0);

    pub const fn from_na(na: u64) -> Current {
        Current(na)
    }
    pub const fn from_ua(ua: u64) -> Current {
        Current::checked(ua.checked_mul(1_000))
    }
    pub const fn from_ma(ma: u64) -> Current {
        Current::checked(ma.checked_mul(1_000_000))
    }
    pub const fn as_na(self) -> u64 {
        self.0
    }

    /// In amperes, for arithmetic on the board's nets, which is in floating
    /// point.
    #[expect(clippy::cast_precision_loss, reason = "exact below 2^53 nA, 9 MA")]
    pub const fn as_amps(self) -> f64 {
        self.0 as f64 / 1e9
    }

    /// Panics on `None`: a current out of range is a bug in the caller.
    const fn checked(na: Option<u64>) -> Current {
        match na {
            Some(na) => Current(na),
            None => panic!("current overflowed"),
        }
    }
}

/// The units a current shows and parses in, with the nanoamperes in each and
/// the decimal places of a nanoampere.
const CURRENT_UNITS: [(&str, u64, usize); 4] =
    [("nA", 1, 0), ("µA", 1_000, 3), ("mA", 1_000_000, 6), ("A", 1_000_000_000, 9)];

/// In the largest unit of which it is at least one, or in amperes if it is
/// zero, exactly, with no trailing zeros.
impl fmt::Display for Current {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        show(f, false, self.0, &CURRENT_UNITS)
    }
}

/// A number and a unit, such as `20mA` or `1.6 mA`: nA, uA or µA, mA or A. A
/// space between them is allowed.
impl FromStr for Current {
    type Err = ParseUnitError;

    fn from_str(text: &str) -> Result<Current, ParseUnitError> {
        match parse(text, "current", &CURRENT_UNITS)? {
            (false, na) => Ok(Current(na)),
            (true, 0) => Ok(Current(0)),
            (true, _) => Err(ParseUnitError::Negative(text.into())),
        }
    }
}

/// A resistance, in microohms.
///
/// It shows in the unit that suits it, exactly, and parses from a number
/// and a unit, as it shows:
///
/// ```
/// # use microsim_core::units::Resistance;
/// let pull_up = Resistance::from_ohms(4_700);
/// assert_eq!(pull_up.to_string(), "4.7 kΩ");
/// assert_eq!("4.7kΩ".parse(), Ok(pull_up));
/// assert_eq!("4.7 kohm".parse(), Ok(pull_up));
/// assert_eq!(pull_up.as_ohms(), 4_700.0);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Resistance(u64);

impl Resistance {
    pub const ZERO: Resistance = Resistance(0);

    pub const fn from_uohms(uohms: u64) -> Resistance {
        Resistance(uohms)
    }
    pub const fn from_mohms(mohms: u64) -> Resistance {
        Resistance::checked(mohms.checked_mul(1_000))
    }
    pub const fn from_ohms(ohms: u64) -> Resistance {
        Resistance::checked(ohms.checked_mul(1_000_000))
    }
    pub const fn as_uohms(self) -> u64 {
        self.0
    }

    /// In ohms, for arithmetic on the board's nets, which is in floating
    /// point.
    #[expect(clippy::cast_precision_loss, reason = "exact below 2^53 µΩ, 9 GΩ")]
    pub const fn as_ohms(self) -> f64 {
        self.0 as f64 / 1e6
    }

    /// Panics on `None`: a resistance out of range is a bug in the caller.
    const fn checked(uohms: Option<u64>) -> Resistance {
        match uohms {
            Some(uohms) => Resistance(uohms),
            None => panic!("resistance overflowed"),
        }
    }
}

/// The units a resistance shows and parses in, with the microohms in each
/// and the decimal places of a microohm.
const RESISTANCE_UNITS: [(&str, u64, usize); 6] = [
    ("µΩ", 1, 0),
    ("mΩ", 1_000, 3),
    ("Ω", 1_000_000, 6),
    ("kΩ", 1_000_000_000, 9),
    ("MΩ", 1_000_000_000_000, 12),
    ("GΩ", 1_000_000_000_000_000, 15),
];

/// In the largest unit of which it is at least one, or in ohms if it is
/// zero, exactly, with no trailing zeros.
impl fmt::Display for Resistance {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        show(f, false, self.0, &RESISTANCE_UNITS)
    }
}

/// A number and a unit, such as `10kΩ` or `4.7 kohm`: uΩ or µΩ, mΩ, Ω, kΩ,
/// MΩ or GΩ. "ohm" stands for "Ω", and so does the ohm sign, U+2126. A
/// space between them is allowed.
///
/// So are the forms that schematics use, where R, K, M or G stands for the unit
/// and for the decimal point too: `330R`, `10K`, `4k7` or `R47`. A small m does
/// not, as it may be meant as milli or as mega, and neither does a number alone
/// count as ohms, as `103` is the marking of a resistor of 10 kΩ.
impl FromStr for Resistance {
    type Err = ParseUnitError;

    fn from_str(text: &str) -> Result<Resistance, ParseUnitError> {
        let spelled = text.replace("ohm", "Ω").replace('\u{2126}', "Ω");
        let spelled = schematic(&spelled).unwrap_or(spelled);
        match parse(&spelled, "resistance", &RESISTANCE_UNITS)? {
            (false, uohms) => Ok(Resistance(uohms)),
            (true, 0) => Ok(Resistance(0)),
            (true, _) => Err(ParseUnitError::Negative(text.into())),
        }
    }
}

/// A resistance as a schematic writes it, such as `4k7`, as a number and a
/// unit, `4.7kΩ`. None if it is not one.
fn schematic(text: &str) -> Option<String> {
    let (number, fraction) = text.split_once(['R', 'k', 'K', 'M', 'G'])?;
    let unit = match text[number.len()..].chars().next()? {
        'R' => "Ω",
        'k' | 'K' => "kΩ",
        'M' => "MΩ",
        _ => "GΩ",
    };
    let digits = |text: &str| !text.is_empty() && text.bytes().all(|byte| byte.is_ascii_digit());
    match (number, fraction) {
        (_, "") => Some(format!("{number}{unit}")),
        ("", _) if digits(fraction) => Some(format!("0.{fraction}{unit}")),
        _ if digits(number) && digits(fraction) => Some(format!("{number}.{fraction}{unit}")),
        _ => None,
    }
}

/// A capacitance, in attofarads, as a crystal's motional capacitance is a
/// few thousand of them.
///
/// It shows in the unit that suits it, exactly, and parses from a number
/// and a unit, as it shows:
///
/// ```
/// # use microsim_core::units::Capacitance;
/// let load = Capacitance::from_pf(22);
/// assert_eq!(load.to_string(), "22 pF");
/// assert_eq!("22pF".parse(), Ok(load));
/// assert_eq!("0.1 uF".parse(), Ok(Capacitance::from_nf(100)));
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Capacitance(u64);

impl Capacitance {
    pub const fn from_af(af: u64) -> Capacitance {
        Capacitance(af)
    }
    pub const fn from_pf(pf: u64) -> Capacitance {
        Capacitance::checked(pf.checked_mul(1_000_000))
    }
    pub const fn from_nf(nf: u64) -> Capacitance {
        Capacitance::checked(nf.checked_mul(1_000_000_000))
    }
    pub const fn from_uf(uf: u64) -> Capacitance {
        Capacitance::checked(uf.checked_mul(1_000_000_000_000))
    }
    pub const fn as_af(self) -> u64 {
        self.0
    }

    /// Panics on `None`: a capacitance out of range is a bug in the caller.
    const fn checked(af: Option<u64>) -> Capacitance {
        match af {
            Some(af) => Capacitance(af),
            None => panic!("capacitance overflowed"),
        }
    }
}

/// The units a capacitance shows and parses in, with the attofarads in each
/// and the decimal places of an attofarad.
const CAPACITANCE_UNITS: [(&str, u64, usize); 7] = [
    ("aF", 1, 0),
    ("fF", 1_000, 3),
    ("pF", 1_000_000, 6),
    ("nF", 1_000_000_000, 9),
    ("µF", 1_000_000_000_000, 12),
    ("mF", 1_000_000_000_000_000, 15),
    ("F", 1_000_000_000_000_000_000, 18),
];

/// In the largest unit of which it is at least one, or in farads if it is
/// zero, exactly, with no trailing zeros.
impl fmt::Display for Capacitance {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        show(f, false, self.0, &CAPACITANCE_UNITS)
    }
}

/// A number and a unit, such as `22pF` or `4.7 uF`: aF, fF, pF, nF, uF or
/// µF, mF or F. A space between them is allowed.
impl FromStr for Capacitance {
    type Err = ParseUnitError;

    fn from_str(text: &str) -> Result<Capacitance, ParseUnitError> {
        match parse(text, "capacitance", &CAPACITANCE_UNITS)? {
            (false, af) => Ok(Capacitance(af)),
            (true, 0) => Ok(Capacitance(0)),
            (true, _) => Err(ParseUnitError::Negative(text.into())),
        }
    }
}

/// A ratio, such as a duty cycle, in parts per million.
///
/// It shows and parses as a percentage:
///
/// ```
/// # use microsim_core::units::Ratio;
/// let duty = Ratio::from_percent(30);
/// assert_eq!(duty.to_string(), "30 %");
/// assert_eq!("30%".parse(), Ok(duty));
/// assert_eq!("12.5 %".parse(), Ok(Ratio::from_ppm(125_000)));
/// assert_eq!(duty.as_fraction(), 0.3);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Ratio(u64);

impl Ratio {
    pub const fn from_ppm(ppm: u64) -> Ratio {
        Ratio(ppm)
    }
    pub const fn from_percent(percent: u64) -> Ratio {
        match percent.checked_mul(10_000) {
            Some(ppm) => Ratio(ppm),
            None => panic!("ratio overflowed"),
        }
    }
    pub const fn as_ppm(self) -> u64 {
        self.0
    }

    /// As a fraction of one, for arithmetic in floating point.
    #[expect(clippy::cast_precision_loss, reason = "exact below 2^53 ppm")]
    pub const fn as_fraction(self) -> f64 {
        self.0 as f64 / 1e6
    }
}

/// The unit a ratio shows and parses in, with the parts per million in it
/// and the decimal places of one.
const RATIO_UNITS: [(&str, u64, usize); 1] = [("%", 10_000, 4)];

/// As a percentage, exactly, with no trailing zeros.
impl fmt::Display for Ratio {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        show(f, false, self.0, &RATIO_UNITS)
    }
}

/// A number and a percent sign, such as `30%` or `12.5 %`. A space between
/// them is allowed.
impl FromStr for Ratio {
    type Err = ParseUnitError;

    fn from_str(text: &str) -> Result<Ratio, ParseUnitError> {
        match parse(text, "ratio", &RATIO_UNITS)? {
            (false, ppm) => Ok(Ratio(ppm)),
            (true, 0) => Ok(Ratio(0)),
            (true, _) => Err(ParseUnitError::Negative(text.into())),
        }
    }
}

/// The units without a prefix, in which zero shows.
const BASE_UNITS: [&str; 6] = ["Hz", "V", "A", "Ω", "F", "%"];

/// Show `amount` of the smallest unit of `units`, in the largest of which
/// it is at least one, or in the one without a prefix if it is zero.
fn show(
    f: &mut fmt::Formatter<'_>,
    negative: bool,
    amount: u64,
    units: &[(&str, u64, usize)],
) -> fmt::Result {
    let (unit, per_unit, places) = match amount {
        0 => *units.iter().find(|&&(name, ..)| BASE_UNITS.contains(&name)).unwrap_or(&units[0]),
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

/// Why text is not a quantity, such as a frequency or a voltage.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ParseUnitError {
    /// It does not start with a number.
    NoNumber { text: String, what: &'static str },
    /// It has a number and no unit.
    NoUnit { text: String, units: String },
    /// Its unit is not one of the quantity's.
    Unit { unit: String, what: &'static str, units: String },
    /// It has a part of the smallest unit, such as of a hertz or a microvolt.
    TooFine(String),
    /// It does not fit.
    TooLarge(String),
    /// It is below zero, and only a voltage may be.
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
    fn a_current_shows_and_parses_in_the_largest_unit_it_has_one_of() {
        for (na, text) in [
            (0, "0 A"),
            (50, "50 nA"),
            (1_500, "1.5 µA"),
            (1_600_000, "1.6 mA"),
            (2_500_000_000, "2.5 A"),
        ] {
            assert_eq!(Current::from_na(na).to_string(), text);
            assert_eq!(text.parse(), Ok(Current::from_na(na)));
        }
        assert_eq!("20uA".parse(), Ok(Current::from_ua(20)));
        assert_eq!(Current::from_ma(20).as_amps(), 0.02);
        assert_eq!(Current::from_ua(3).as_na(), 3_000);
        assert_eq!("-1mA".parse::<Current>(), Err(ParseUnitError::Negative("-1mA".into())));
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
    fn a_resistance_shows_and_parses_in_the_units_of_resistors() {
        let shown = |uohms| Resistance::from_uohms(uohms).to_string();
        assert_eq!(shown(0), "0 Ω");
        assert_eq!(Resistance::from_mohms(50).to_string(), "50 mΩ");
        assert_eq!(Resistance::from_ohms(10_000).to_string(), "10 kΩ");
        assert_eq!(Resistance::from_ohms(2_200_000).to_string(), "2.2 MΩ");
        assert_eq!("10kohm".parse(), Ok(Resistance::from_ohms(10_000)));
        assert_eq!("330 \u{2126}".parse(), Ok(Resistance::from_ohms(330)));
        assert_eq!("50mΩ".parse(), Ok(Resistance::from_mohms(50)));
        assert_eq!("-1Ω".parse::<Resistance>(), Err(ParseUnitError::Negative("-1Ω".into())));
        for uohms in [0, 1, 999, 4_700_000_000, u64::MAX] {
            assert_eq!(shown(uohms).parse(), Ok(Resistance::from_uohms(uohms)));
        }
    }

    #[test]
    fn a_resistance_parses_as_schematics_write_it() {
        let ohms = |text: &str| text.parse().map(Resistance::as_ohms);
        assert_eq!(ohms("330R"), Ok(330.0));
        assert_eq!(ohms("10K"), Ok(10_000.0));
        assert_eq!(ohms("10 k"), Ok(10_000.0));
        assert_eq!(ohms("4k7"), Ok(4_700.0));
        assert_eq!(ohms("4.7k"), Ok(4_700.0));
        assert_eq!(ohms("2M2"), Ok(2_200_000.0));
        assert_eq!(ohms("1G"), Ok(1e9));
        assert_eq!(ohms("R47"), Ok(0.47));
        assert_eq!(ohms("0R"), Ok(0.0));
    }

    /// What may mean something else is refused: a small m is milli or mega, and
    /// 103 is what is printed on a resistor of 10 kΩ.
    #[test]
    fn a_resistance_that_a_schematic_writes_unclearly_is_refused() {
        let error = |text: &str| text.parse::<Resistance>().unwrap_err().to_string();
        assert_eq!(error("5m"), "\"m\" is not a unit of resistance: use uΩ, mΩ, Ω, kΩ, MΩ, GΩ");
        assert_eq!(error("103"), "\"103\" needs a unit: uΩ, mΩ, Ω, kΩ, MΩ, GΩ");
        assert_eq!(error("R4x"), "\"R4x\" is not a resistance: it needs a number first");
        for text in ["", "R", "K", "4k7k", "1.5k5", "10K 1%", "10Kx", "BR1"] {
            assert!(text.parse::<Resistance>().is_err(), "{text}");
        }
    }

    #[test]
    fn a_capacitance_shows_and_parses_in_the_units_of_capacitors() {
        let shown = |af| Capacitance::from_af(af).to_string();
        assert_eq!(shown(0), "0 F");
        assert_eq!(shown(3_400), "3.4 fF");
        assert_eq!(Capacitance::from_nf(100).to_string(), "100 nF");
        assert_eq!(Capacitance::from_uf(470).to_string(), "470 µF");
        assert_eq!("12.5pF".parse(), Ok(Capacitance::from_af(12_500_000)));
        assert_eq!("4.7 uF".parse(), Ok(Capacitance::from_nf(4_700)));
        assert_eq!("-1pF".parse::<Capacitance>(), Err(ParseUnitError::Negative("-1pF".into())));
        for af in [0, 1, 999, 22_000_000, u64::MAX] {
            assert_eq!(shown(af).parse(), Ok(Capacitance::from_af(af)));
        }
    }

    #[test]
    fn a_ratio_shows_and_parses_as_a_percentage() {
        let shown = |ppm| Ratio::from_ppm(ppm).to_string();
        assert_eq!(shown(0), "0 %");
        assert_eq!(shown(1), "0.0001 %");
        assert_eq!(shown(300_000), "30 %");
        assert_eq!(shown(1_250_000), "125 %");
        assert_eq!("50%".parse(), Ok(Ratio::from_percent(50)));
        assert_eq!("0.5 %".parse(), Ok(Ratio::from_ppm(5_000)));
        assert_eq!("-1%".parse::<Ratio>(), Err(ParseUnitError::Negative("-1%".into())));
        assert_eq!(
            "0.3".parse::<Ratio>(),
            Err(ParseUnitError::NoUnit { text: "0.3".into(), units: "%".into() })
        );
        assert_eq!("0.00001%".parse::<Ratio>(), Err(ParseUnitError::TooFine("0.00001%".into())));
        for ppm in [0, 1, 999, 700_000, u64::MAX] {
            assert_eq!(shown(ppm).parse(), Ok(Ratio::from_ppm(ppm)));
        }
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
    fn a_number_of_volts_is_a_voltage_to_the_nearest_microvolt() {
        assert_eq!(Voltage::from(3.3), Voltage::from_mv(3_300));
        assert_eq!(Voltage::from(-0.3), Voltage::from_mv(-300));
        assert_eq!(Voltage::from(1.0 / 3.0), Voltage::from_uv(333_333));
        assert_eq!(Voltage::from(2e-6 / 3.0), Voltage::from_uv(1));
    }

    #[test]
    #[should_panic(expected = "NaN V is no voltage")]
    fn a_number_that_is_not_finite_is_no_voltage() {
        let _ = Voltage::from(f64::NAN);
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
