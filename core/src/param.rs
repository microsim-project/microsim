//! Choosing a value for a parameter of a datasheet, between its limits.
//!
//! A datasheet gives most parameters as [`Limits`]: a minimum, a typical
//! value and a maximum, or some of them. A chip on a board is anywhere
//! between, and firmware that works only at the typical value works by luck.
//! A [`Param`] says which value a simulated chip has. [`Param::Random`] is
//! the default of a simulation: a value between the limits that follows
//! from the simulation's seed, so that a run can be repeated, and a test can
//! run over many seeds.
//!
//! A random value is not the next of a stream. It follows from the seed,
//! the component's reference designator and the parameter's symbol alone:
//! see [`draw`]. Adding a component, or building them in another order,
//! changes no other component's values.
//!
//! The choice is made at three levels, of which the most specific wins: for
//! one parameter of a part, for every parameter of a part, both in its
//! [`Params`], and for the simulation, with [`Sim::set_params`]. A
//! parameter can also be given a value of its own, as any [`Parameter`].
//!
//! What tells one chip from another, such as its serial number, is a parameter
//! too, as an [`Identifier`]. It is always random unless a test sets it.
//!
//! A chip's parameters are in its description. Those of a part around it are
//! in a [`Table`] next to its model, and [`Parameters`] are what a test chose
//! for them.

use std::collections::BTreeMap;
use std::fmt;

use crate::ComponentId;
use crate::sim::{Sim, Time};
use crate::units::{Frequency, ParseUnitError, Ratio, Resistance, Voltage};

mod identifier;
mod table;

pub use identifier::{Identifier, ParseIdentifierError};
pub use table::{Parameters, Row, Table, Values};

/// Which of a datasheet's values a parameter takes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Param {
    /// The datasheet's minimum.
    Minimum,
    /// The datasheet's typical value.
    Typical,
    /// The datasheet's maximum.
    Maximum,
    /// A value between the minimum and the maximum, each as likely as the
    /// next. A datasheet gives limits and no distribution, so none is
    /// assumed. It follows from the simulation's seed.
    #[default]
    Random,
    /// The minimum or the maximum, each as likely as the other: the one that
    /// [`Param::Random`] would be nearer to with the same seed.
    ///
    /// What fails usually fails at the limits, which random values seldom come
    /// close to. Over many seeds a chip gets every combination of them, such as
    /// a slow start with a fast clock.
    Corner,
}

impl Param {
    /// As a datasheet's column is called: `"minimum"`, `"typical"` or
    /// `"maximum"`, and `"random"` or `"corner"`.
    pub fn name(self) -> &'static str {
        match self {
            Param::Minimum => "minimum",
            Param::Typical => "typical",
            Param::Maximum => "maximum",
            Param::Random => "random",
            Param::Corner => "corner",
        }
    }
}

/// What a parameter is set to: one of the datasheet's values, or a value of
/// its own, such as one measured on hardware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Setting<T> {
    Preset(Param),
    Explicit(T),
}

/// The values a datasheet gives for a parameter: at least one of them, and
/// none above the next.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits<T> {
    pub minimum: Option<T>,
    pub typical: Option<T>,
    pub maximum: Option<T>,
}

/// What a parameter is measured in: a count of a smallest unit.
pub trait Quantity: Copy + Ord + fmt::Display {
    /// How many of its smallest unit it is.
    fn amount(self) -> i128;

    /// The quantity of `amount` of its smallest unit, which is between two
    /// quantities and so fits.
    fn of(amount: i128) -> Self;
}

impl Quantity for Time {
    fn amount(self) -> i128 {
        self.as_ps().into()
    }

    fn of(amount: i128) -> Time {
        Time::from_ps(amount.try_into().expect("between two times"))
    }
}

impl Quantity for Frequency {
    fn amount(self) -> i128 {
        self.as_hz().into()
    }

    fn of(amount: i128) -> Frequency {
        Frequency::from_hz(amount.try_into().expect("between two frequencies"))
    }
}

impl Quantity for Voltage {
    fn amount(self) -> i128 {
        self.as_uv().into()
    }

    fn of(amount: i128) -> Voltage {
        Voltage::from_uv(amount.try_into().expect("between two voltages"))
    }
}

impl Quantity for Resistance {
    fn amount(self) -> i128 {
        self.as_uohms().into()
    }

    fn of(amount: i128) -> Resistance {
        Resistance::from_uohms(amount.try_into().expect("between two resistances"))
    }
}

impl Quantity for Ratio {
    fn amount(self) -> i128 {
        self.as_ppm().into()
    }

    fn of(amount: i128) -> Ratio {
        Ratio::from_ppm(amount.try_into().expect("between two ratios"))
    }
}

impl<T: Quantity> Limits<T> {
    /// The value that `param` names, which the datasheet has to give:
    /// asking for the minimum of a parameter without one is an error.
    /// [`Param::Random`] and [`Param::Corner`] are as for
    /// [`Limits::nearest`]. For a parameter that is set by itself.
    pub fn exactly(&self, param: Param, draw: u64) -> Result<T, NotGiven> {
        let value = match param {
            Param::Minimum => self.minimum,
            Param::Typical => self.typical,
            Param::Maximum => self.maximum,
            Param::Random | Param::Corner => return self.nearest(param, draw),
        };
        value.ok_or_else(|| self.not_given(param))
    }

    /// The value that `param` names, or the nearest that the datasheet
    /// gives. For a choice made for every parameter of a part, or of a
    /// simulation, where not every parameter has every value.
    ///
    /// - A missing minimum or maximum is the typical value, or else the other
    ///   bound.
    /// - A missing typical value is the only bound there is. Between two bounds
    ///   it is the middle, as nothing says where else it would be.
    /// - A random value is between the minimum and the maximum, each as likely
    ///   as the next, chosen by `draw`: see [`draw`]. A missing bound is
    ///   replaced as above, so a parameter with one value has that value.
    /// - A corner is the minimum for the lower half of the draws, and the
    ///   maximum for the upper half, with a missing bound replaced as above.
    ///
    /// The error is for limits without any value.
    pub fn nearest(&self, param: Param, draw: u64) -> Result<T, NotGiven> {
        let low = self.minimum.or(self.typical).or(self.maximum);
        let high = self.maximum.or(self.typical).or(self.minimum);
        let (Some(low), Some(high)) = (low, high) else {
            return Err(self.not_given(param));
        };
        let span = high.amount() - low.amount();
        Ok(match param {
            Param::Minimum => low,
            Param::Maximum => high,
            Param::Corner => {
                if draw >> 63 == 0 {
                    low
                } else {
                    high
                }
            }
            Param::Typical => self.typical.unwrap_or_else(|| T::of(low.amount() + span / 2)),
            // Every value from low to high: draw is one of 2^64, scaled to
            // one of span + 1.
            Param::Random => T::of(low.amount() + ((i128::from(draw) * (span + 1)) >> 64)),
        })
    }

    /// Whether `value` is within the limits: not below the minimum and not
    /// above the maximum, where the datasheet gives them.
    pub fn hold(&self, value: T) -> bool {
        self.minimum.is_none_or(|minimum| minimum <= value)
            && self.maximum.is_none_or(|maximum| value <= maximum)
    }

    fn not_given(&self, asked: Param) -> NotGiven {
        let given = [
            (Param::Minimum, self.minimum),
            (Param::Typical, self.typical),
            (Param::Maximum, self.maximum),
        ];
        let given = given.iter().filter(|(_, value)| value.is_some()).map(|&(param, _)| param);
        NotGiven { asked, given: given.collect() }
    }
}

/// A datasheet does not give the value that was asked for.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NotGiven {
    pub asked: Param,
    /// The values it does give.
    pub given: Vec<Param>,
}

impl fmt::Display for NotGiven {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = |param: &Param| param.name();
        match &self.given[..] {
            [] => write!(f, "the datasheet gives no value"),
            [only] => {
                write!(f, "the datasheet gives no {}, only a {}", self.asked.name(), name(only))
            }
            [first, second, ..] => write!(
                f,
                "the datasheet gives no {}, only a {} and a {}",
                self.asked.name(),
                name(first),
                name(second)
            ),
        }
    }
}

impl std::error::Error for NotGiven {}

/// The number that chooses the random value of the parameter `symbol` of
/// the component `reference`, in a simulation with `seed`.
///
/// It is the same for the same three on every platform and in every
/// version, and as good as unrelated for any other three. It is the 64-bit
/// FNV-1a hash of the seed's bytes, the lowest first, the reference, a
/// byte 0xFF, which is in no text, and the symbol, mixed with the finaliser
/// of SplitMix64, as FNV alone changes its high bits little for inputs that
/// differ at the end.
pub fn draw(seed: u64, reference: &str, symbol: &str) -> u64 {
    let bytes = seed.to_le_bytes().into_iter();
    let bytes = bytes.chain(reference.bytes()).chain([0xFF]).chain(symbol.bytes());
    let mut hash: u64 = 0xCBF2_9CE4_8422_2325;
    for byte in bytes {
        hash = (hash ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01B3);
    }
    hash = (hash ^ (hash >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    hash = (hash ^ (hash >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    hash ^ (hash >> 31)
}

/// What a test gives for a parameter: a [`Param`], a quantity or text.
///
/// A [`Param`] is one of the datasheet's values. A value of its own is a
/// [`Time`], a [`Frequency`], a [`Voltage`], a [`Resistance`], a [`Ratio`] or
/// an [`Identifier`], or text such as `"4 ms"`.
///
/// Each method gives it as a setting of one quantity. Which one is called
/// follows from the parameter's description, so text is read in the
/// parameter's units, and a time for a voltage is an error.
pub trait Parameter: fmt::Debug {
    fn time(&self) -> Result<Setting<Time>, NotA>;
    fn frequency(&self) -> Result<Setting<Frequency>, NotA>;
    fn voltage(&self) -> Result<Setting<Voltage>, NotA>;
    fn resistance(&self) -> Result<Setting<Resistance>, NotA>;
    fn ratio(&self) -> Result<Setting<Ratio>, NotA>;
    fn identifier(&self) -> Result<Setting<Identifier>, NotA>;
}

/// A value is not of the quantity that a parameter is.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NotA {
    pub message: String,
}

impl fmt::Display for NotA {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for NotA {}

fn not_a<T>(value: impl fmt::Display, is: &str, wanted: &str) -> Result<T, NotA> {
    let article = |noun: &str| if noun.starts_with('i') { "an" } else { "a" };
    let (one, other) = (article(is), article(wanted));
    Err(NotA { message: format!("{value} is {one} {is}, not {other} {wanted}") })
}

impl Parameter for Param {
    fn time(&self) -> Result<Setting<Time>, NotA> {
        Ok(Setting::Preset(*self))
    }

    fn frequency(&self) -> Result<Setting<Frequency>, NotA> {
        Ok(Setting::Preset(*self))
    }

    fn voltage(&self) -> Result<Setting<Voltage>, NotA> {
        Ok(Setting::Preset(*self))
    }

    fn resistance(&self) -> Result<Setting<Resistance>, NotA> {
        Ok(Setting::Preset(*self))
    }

    fn ratio(&self) -> Result<Setting<Ratio>, NotA> {
        Ok(Setting::Preset(*self))
    }

    fn identifier(&self) -> Result<Setting<Identifier>, NotA> {
        Ok(Setting::Preset(*self))
    }
}

impl Parameter for Time {
    fn time(&self) -> Result<Setting<Time>, NotA> {
        Ok(Setting::Explicit(*self))
    }

    fn frequency(&self) -> Result<Setting<Frequency>, NotA> {
        not_a(self, "time", "frequency")
    }

    fn voltage(&self) -> Result<Setting<Voltage>, NotA> {
        not_a(self, "time", "voltage")
    }

    fn resistance(&self) -> Result<Setting<Resistance>, NotA> {
        not_a(self, "time", "resistance")
    }

    fn ratio(&self) -> Result<Setting<Ratio>, NotA> {
        not_a(self, "time", "ratio")
    }

    fn identifier(&self) -> Result<Setting<Identifier>, NotA> {
        not_a(self, "time", "identifier")
    }
}

impl Parameter for Frequency {
    fn time(&self) -> Result<Setting<Time>, NotA> {
        not_a(self, "frequency", "time")
    }

    fn frequency(&self) -> Result<Setting<Frequency>, NotA> {
        Ok(Setting::Explicit(*self))
    }

    fn voltage(&self) -> Result<Setting<Voltage>, NotA> {
        not_a(self, "frequency", "voltage")
    }

    fn resistance(&self) -> Result<Setting<Resistance>, NotA> {
        not_a(self, "frequency", "resistance")
    }

    fn ratio(&self) -> Result<Setting<Ratio>, NotA> {
        not_a(self, "frequency", "ratio")
    }

    fn identifier(&self) -> Result<Setting<Identifier>, NotA> {
        not_a(self, "frequency", "identifier")
    }
}

impl Parameter for Voltage {
    fn time(&self) -> Result<Setting<Time>, NotA> {
        not_a(self, "voltage", "time")
    }

    fn frequency(&self) -> Result<Setting<Frequency>, NotA> {
        not_a(self, "voltage", "frequency")
    }

    fn voltage(&self) -> Result<Setting<Voltage>, NotA> {
        Ok(Setting::Explicit(*self))
    }

    fn resistance(&self) -> Result<Setting<Resistance>, NotA> {
        not_a(self, "voltage", "resistance")
    }

    fn ratio(&self) -> Result<Setting<Ratio>, NotA> {
        not_a(self, "voltage", "ratio")
    }

    fn identifier(&self) -> Result<Setting<Identifier>, NotA> {
        not_a(self, "voltage", "identifier")
    }
}

impl Parameter for Resistance {
    fn time(&self) -> Result<Setting<Time>, NotA> {
        not_a(self, "resistance", "time")
    }

    fn frequency(&self) -> Result<Setting<Frequency>, NotA> {
        not_a(self, "resistance", "frequency")
    }

    fn voltage(&self) -> Result<Setting<Voltage>, NotA> {
        not_a(self, "resistance", "voltage")
    }

    fn resistance(&self) -> Result<Setting<Resistance>, NotA> {
        Ok(Setting::Explicit(*self))
    }

    fn ratio(&self) -> Result<Setting<Ratio>, NotA> {
        not_a(self, "resistance", "ratio")
    }

    fn identifier(&self) -> Result<Setting<Identifier>, NotA> {
        not_a(self, "resistance", "identifier")
    }
}

impl Parameter for Ratio {
    fn time(&self) -> Result<Setting<Time>, NotA> {
        not_a(self, "ratio", "time")
    }

    fn frequency(&self) -> Result<Setting<Frequency>, NotA> {
        not_a(self, "ratio", "frequency")
    }

    fn voltage(&self) -> Result<Setting<Voltage>, NotA> {
        not_a(self, "ratio", "voltage")
    }

    fn resistance(&self) -> Result<Setting<Resistance>, NotA> {
        not_a(self, "ratio", "resistance")
    }

    fn ratio(&self) -> Result<Setting<Ratio>, NotA> {
        Ok(Setting::Explicit(*self))
    }

    fn identifier(&self) -> Result<Setting<Identifier>, NotA> {
        not_a(self, "ratio", "identifier")
    }
}

impl Parameter for Identifier {
    fn time(&self) -> Result<Setting<Time>, NotA> {
        not_a(self, "identifier", "time")
    }

    fn frequency(&self) -> Result<Setting<Frequency>, NotA> {
        not_a(self, "identifier", "frequency")
    }

    fn voltage(&self) -> Result<Setting<Voltage>, NotA> {
        not_a(self, "identifier", "voltage")
    }

    fn resistance(&self) -> Result<Setting<Resistance>, NotA> {
        not_a(self, "identifier", "resistance")
    }

    fn ratio(&self) -> Result<Setting<Ratio>, NotA> {
        not_a(self, "identifier", "ratio")
    }

    fn identifier(&self) -> Result<Setting<Identifier>, NotA> {
        Ok(Setting::Explicit(*self))
    }
}

/// Text is a number and a unit of the parameter's quantity, such as
/// `"4 ms"` for a time, or the digits of an [`Identifier`].
impl Parameter for str {
    fn time(&self) -> Result<Setting<Time>, NotA> {
        let time = self.parse().map_err(|error: crate::sim::ParseTimeError| error.to_string());
        time.map(Setting::Explicit).map_err(|message| NotA { message })
    }

    fn frequency(&self) -> Result<Setting<Frequency>, NotA> {
        let frequency = self.parse().map_err(|error: ParseUnitError| error.to_string());
        frequency.map(Setting::Explicit).map_err(|message| NotA { message })
    }

    fn voltage(&self) -> Result<Setting<Voltage>, NotA> {
        let voltage = self.parse().map_err(|error: ParseUnitError| error.to_string());
        voltage.map(Setting::Explicit).map_err(|message| NotA { message })
    }

    fn resistance(&self) -> Result<Setting<Resistance>, NotA> {
        let resistance = self.parse().map_err(|error: ParseUnitError| error.to_string());
        resistance.map(Setting::Explicit).map_err(|message| NotA { message })
    }

    fn ratio(&self) -> Result<Setting<Ratio>, NotA> {
        let ratio = self.parse().map_err(|error: ParseUnitError| error.to_string());
        ratio.map(Setting::Explicit).map_err(|message| NotA { message })
    }

    fn identifier(&self) -> Result<Setting<Identifier>, NotA> {
        let identifier = self.parse().map_err(|error: ParseIdentifierError| error.to_string());
        identifier.map(Setting::Explicit).map_err(|message| NotA { message })
    }
}

impl<P: Parameter + ?Sized> Parameter for &P {
    fn time(&self) -> Result<Setting<Time>, NotA> {
        (**self).time()
    }

    fn frequency(&self) -> Result<Setting<Frequency>, NotA> {
        (**self).frequency()
    }

    fn voltage(&self) -> Result<Setting<Voltage>, NotA> {
        (**self).voltage()
    }

    fn resistance(&self) -> Result<Setting<Resistance>, NotA> {
        (**self).resistance()
    }

    fn ratio(&self) -> Result<Setting<Ratio>, NotA> {
        (**self).ratio()
    }

    fn identifier(&self) -> Result<Setting<Identifier>, NotA> {
        (**self).identifier()
    }
}

/// The parameters of one part, as a test sets them: a choice for all of
/// them, and a setting for each that has one of its own.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Params {
    all: Option<Param>,
    each: BTreeMap<String, Chosen>,
}

/// A parameter's own setting. A value of its own is kept as the amount of
/// its smallest unit, as its symbol says which quantity it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Chosen {
    Preset(Param),
    Explicit(i128),
    Identifier(Identifier),
}

impl Params {
    /// Choose for every parameter of the part that has no setting of its
    /// own, in place of the simulation's choice.
    pub fn all(&mut self, param: Param) {
        self.all = Some(param);
    }

    /// Set the parameter `symbol`, whose datasheet gives `limits`.
    ///
    /// One of the datasheet's values has to be given by it. A value of its
    /// own has to be within the limits, unless `force` says to take it
    /// anyway, as for a chip that is out of its specification.
    pub fn set<T: Quantity>(
        &mut self,
        symbol: &str,
        limits: &Limits<T>,
        setting: Setting<T>,
        force: bool,
    ) -> Result<(), SetError> {
        let chosen = match setting {
            Setting::Preset(param) => {
                limits.exactly(param, 0).map_err(SetError::NotGiven)?;
                Chosen::Preset(param)
            }
            Setting::Explicit(value) if force || limits.hold(value) => {
                Chosen::Explicit(value.amount())
            }
            Setting::Explicit(value) => {
                let limits = match (limits.minimum, limits.maximum) {
                    (Some(minimum), Some(maximum)) => format!("{minimum} to {maximum}"),
                    (Some(minimum), None) => format!("at least {minimum}"),
                    (None, Some(maximum)) => format!("at most {maximum}"),
                    (None, None) => unreachable!("limits without a bound hold every value"),
                };
                return Err(SetError::Outside { value: value.to_string(), limits });
            }
        };
        self.each.insert(symbol.to_owned(), chosen);
        Ok(())
    }

    /// Set the parameter `symbol`, an identifier of `bytes` bytes. It has no
    /// minimum, typical value or maximum to be set to.
    pub fn set_identifier(
        &mut self,
        symbol: &str,
        bytes: u8,
        setting: Setting<Identifier>,
    ) -> Result<(), SetError> {
        let chosen = match setting {
            Setting::Preset(Param::Random) => Chosen::Preset(Param::Random),
            Setting::Preset(param) => return Err(SetError::Identifier(param)),
            Setting::Explicit(value) if value.bytes() == bytes => Chosen::Identifier(value),
            Setting::Explicit(value) => {
                let (value, given) = (value.to_string(), value.bytes());
                return Err(SetError::Bytes { value, given, bytes });
            }
        };
        self.each.insert(symbol.to_owned(), chosen);
        Ok(())
    }

    /// The parameter `symbol`, an identifier of `bytes` bytes, of `component`
    /// in `sim`. Unless it is set, it follows from the simulation's seed, the
    /// component's reference and the symbol, whatever is chosen for the other
    /// parameters.
    pub fn identifier(
        &self,
        symbol: &str,
        bytes: u8,
        sim: &Sim,
        component: ComponentId,
    ) -> Identifier {
        if let Some(&Chosen::Identifier(value)) = self.each.get(symbol) {
            return value;
        }
        let reference = &sim.component(component).reference;
        let draw = |symbol: &str| u128::from(draw(sim.seed(), reference, symbol));
        let high = if bytes > 8 { draw(&format!("{symbol}, high")) } else { 0 };
        Identifier::low(bytes, high << 64 | draw(symbol))
    }

    /// Whether the parameter `symbol` has a setting of its own.
    pub fn is_set(&self, symbol: &str) -> bool {
        self.each.contains_key(symbol)
    }

    /// The value of its own that the parameter `symbol` is set to, if it is set
    /// to one, rather than to one of the datasheet's.
    pub fn explicit<T: Quantity>(&self, symbol: &str) -> Option<T> {
        match self.each.get(symbol)? {
            &Chosen::Explicit(amount) => Some(T::of(amount)),
            Chosen::Preset(_) | Chosen::Identifier(_) => None,
        }
    }

    /// The value of the parameter `symbol`, whose datasheet gives `limits`,
    /// for `component` in `sim`: as it is set by itself, or else as the
    /// part's choice for all its parameters says, or else the simulation's.
    /// A random value follows from the simulation's seed, the component's
    /// reference and the symbol.
    ///
    /// The error is for limits without any value, as a choice for all
    /// takes the nearest value there is.
    pub fn value<T: Quantity>(
        &self,
        symbol: &str,
        limits: &Limits<T>,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<T, NotGiven> {
        let draw = draw(sim.seed(), &sim.component(component).reference, symbol);
        match self.each.get(symbol) {
            Some(&Chosen::Explicit(amount)) => Ok(T::of(amount)),
            Some(&Chosen::Preset(param)) => limits.exactly(param, draw),
            Some(Chosen::Identifier(_)) => unreachable!("{symbol} was set as an identifier"),
            None => limits.nearest(self.all.unwrap_or(sim.params()), draw),
        }
    }
}

/// Why a parameter cannot be set as asked.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SetError {
    /// The datasheet does not give the value asked for.
    NotGiven(NotGiven),
    /// The value is not within the datasheet's limits.
    Outside { value: String, limits: String },
    /// An identifier was set to one of a datasheet's values, which it has none
    /// of.
    Identifier(Param),
    /// The identifier `value` has `given` bytes, and the parameter `bytes`.
    Bytes { value: String, given: u8, bytes: u8 },
    /// The value is not of the parameter's quantity, or is text that is none.
    NotA(NotA),
    /// A resistance of zero, which the models of parts do not take.
    ZeroResistance,
}

impl fmt::Display for SetError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SetError::NotGiven(error) => error.fmt(f),
            SetError::Outside { value, limits } => {
                write!(f, "{value} is outside the datasheet's limits, {limits}")
            }
            SetError::Identifier(param) => write!(
                f,
                "an identifier has no {}, only a random value or one of its own",
                param.name()
            ),
            SetError::Bytes { value, given, bytes } => {
                write!(f, "{value} has {given} bytes, not {bytes}")
            }
            SetError::NotA(error) => error.fmt(f),
            SetError::ZeroResistance => f.write_str("a resistance of zero is not modelled"),
        }
    }
}

impl std::error::Error for SetError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            SetError::NotGiven(error) => Some(error),
            SetError::NotA(error) => Some(error),
            _ => None,
        }
    }
}

impl From<NotA> for SetError {
    fn from(error: NotA) -> Self {
        SetError::NotA(error)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn us(us: u64) -> Option<Time> {
        Some(Time::from_us(us))
    }

    /// tRSTTEMPO of the STM32C031, which has no minimum.
    const TEMPO: Limits<Time> = Limits { minimum: None, typical: us(270), maximum: us(500) };

    const ALL: Limits<Time> = Limits { minimum: us(100), typical: us(270), maximum: us(500) };

    #[test]
    fn a_parameter_set_by_itself_takes_the_value_it_names() {
        assert_eq!(ALL.exactly(Param::Minimum, 0), Ok(Time::from_us(100)));
        assert_eq!(ALL.exactly(Param::Typical, 0), Ok(Time::from_us(270)));
        assert_eq!(ALL.exactly(Param::Maximum, 0), Ok(Time::from_us(500)));
    }

    #[test]
    fn a_parameter_set_by_itself_to_a_value_the_datasheet_lacks_is_an_error() {
        let error = TEMPO.exactly(Param::Minimum, 0).unwrap_err();
        assert_eq!(
            error.to_string(),
            "the datasheet gives no minimum, only a typical and a maximum"
        );
        let only_maximum = Limits { minimum: None, typical: None, maximum: us(1700) };
        let error = only_maximum.exactly(Param::Typical, 0).unwrap_err();
        assert_eq!(error.to_string(), "the datasheet gives no typical, only a maximum");
        assert_eq!(only_maximum.exactly(Param::Maximum, 0), Ok(Time::from_us(1700)));
    }

    #[test]
    fn a_missing_bound_is_the_typical_value_or_else_the_other_bound() {
        assert_eq!(TEMPO.nearest(Param::Minimum, 0), Ok(Time::from_us(270)));
        let no_maximum = Limits { minimum: us(100), typical: us(270), maximum: None };
        assert_eq!(no_maximum.nearest(Param::Maximum, 0), Ok(Time::from_us(270)));
        let only_maximum = Limits { minimum: None, typical: None, maximum: us(1700) };
        assert_eq!(only_maximum.nearest(Param::Minimum, 0), Ok(Time::from_us(1700)));
        let only_minimum = Limits { minimum: us(20), typical: None, maximum: None };
        assert_eq!(only_minimum.nearest(Param::Maximum, 0), Ok(Time::from_us(20)));
    }

    #[test]
    fn a_missing_typical_value_is_the_only_bound_or_the_middle_of_two() {
        let only_maximum = Limits { minimum: None, typical: None, maximum: us(1700) };
        assert_eq!(only_maximum.nearest(Param::Typical, 0), Ok(Time::from_us(1700)));
        let bounds = Limits { minimum: us(100), typical: None, maximum: us(500) };
        assert_eq!(bounds.nearest(Param::Typical, 0), Ok(Time::from_us(300)));
        assert_eq!(ALL.nearest(Param::Typical, 0), Ok(Time::from_us(270)));
    }

    #[test]
    fn a_missing_typical_ratio_is_the_middle_of_its_bounds() {
        let percent = |percent| Some(Ratio::from_percent(percent));
        let bounds = Limits { minimum: percent(40), typical: None, maximum: percent(60) };
        assert_eq!(bounds.nearest(Param::Typical, 0), Ok(Ratio::from_percent(50)));
    }

    #[test]
    fn a_random_value_is_anywhere_from_the_minimum_to_the_maximum() {
        assert_eq!(ALL.nearest(Param::Random, 0), Ok(Time::from_us(100)));
        assert_eq!(ALL.nearest(Param::Random, u64::MAX), Ok(Time::from_us(500)));
        assert_eq!(ALL.nearest(Param::Random, 1 << 63), Ok(Time::from_ps(300_000_000)));
        assert_eq!(ALL.exactly(Param::Random, 1 << 63), ALL.nearest(Param::Random, 1 << 63));
        let (mut lowest, mut highest) = (Time::MAX, Time::ZERO);
        for seed in 0..1000 {
            let value = ALL.nearest(Param::Random, draw(seed, "U1", "tRSTTEMPO")).unwrap();
            (lowest, highest) = (lowest.min(value), highest.max(value));
        }
        assert!(lowest >= Time::from_us(100) && lowest < Time::from_us(104), "{lowest}");
        assert!(highest <= Time::from_us(500) && highest > Time::from_us(496), "{highest}");
    }

    #[test]
    fn a_corner_is_the_minimum_or_the_maximum_whichever_is_nearer_to_the_random_value() {
        let (low, high) = (Time::from_us(100), Time::from_us(500));
        assert_eq!(ALL.nearest(Param::Corner, 0), Ok(low));
        assert_eq!(ALL.nearest(Param::Corner, (1 << 63) - 1), Ok(low));
        assert_eq!(ALL.nearest(Param::Corner, 1 << 63), Ok(high));
        assert_eq!(ALL.nearest(Param::Corner, u64::MAX), Ok(high));
        assert_eq!(ALL.exactly(Param::Corner, 0), Ok(low));
        for seed in 0..100 {
            let draw = draw(seed, "U1", "tRSTTEMPO");
            let random = ALL.nearest(Param::Random, draw).unwrap();
            let nearer = if random < Time::from_us(300) { low } else { high };
            assert_eq!(ALL.nearest(Param::Corner, draw), Ok(nearer), "seed {seed}");
        }
    }

    #[test]
    fn seeds_give_a_chip_every_combination_of_corners() {
        let corner = |seed, symbol| ALL.nearest(Param::Corner, draw(seed, "U1", symbol)).unwrap();
        let chips: std::collections::BTreeSet<_> =
            (0..100).map(|seed| (corner(seed, "tRSTTEMPO"), corner(seed, "tSU(LSI)"))).collect();
        assert_eq!(chips.len(), 4);
    }

    #[test]
    fn a_corner_without_a_bound_is_the_typical_value() {
        assert_eq!(TEMPO.nearest(Param::Corner, 0), Ok(Time::from_us(270)));
        assert_eq!(TEMPO.nearest(Param::Corner, u64::MAX), Ok(Time::from_us(500)));
    }

    #[test]
    fn a_random_value_without_a_bound_starts_or_ends_at_the_typical_value() {
        assert_eq!(TEMPO.nearest(Param::Random, 0), Ok(Time::from_us(270)));
        assert_eq!(TEMPO.nearest(Param::Random, u64::MAX), Ok(Time::from_us(500)));
        let only_maximum = Limits { minimum: None, typical: None, maximum: us(1700) };
        for draw in [0, 12345, u64::MAX] {
            assert_eq!(only_maximum.nearest(Param::Random, draw), Ok(Time::from_us(1700)));
        }
    }

    #[test]
    fn a_random_voltage_may_be_below_zero() {
        let mv = |mv| Some(Voltage::from_mv(mv));
        let limits = Limits { minimum: mv(-300), typical: None, maximum: mv(100) };
        assert_eq!(limits.nearest(Param::Random, 0), Ok(Voltage::from_mv(-300)));
        assert_eq!(limits.nearest(Param::Random, 1 << 62), Ok(Voltage::from_uv(-200_000)));
        assert_eq!(limits.nearest(Param::Random, u64::MAX), Ok(Voltage::from_mv(100)));
        assert_eq!(limits.nearest(Param::Typical, 0), Ok(Voltage::from_mv(-100)));
    }

    #[test]
    fn limits_without_a_value_give_none() {
        let none: Limits<Frequency> = Limits { minimum: None, typical: None, maximum: None };
        for param in [Param::Minimum, Param::Typical, Param::Maximum, Param::Random, Param::Corner]
        {
            let error = none.nearest(param, 0).unwrap_err();
            assert_eq!(error.to_string(), "the datasheet gives no value");
            assert_eq!(none.exactly(param, 0), Err(error));
        }
    }

    #[test]
    fn a_value_is_within_the_limits_the_datasheet_gives() {
        assert!(TEMPO.hold(Time::from_us(500)) && !TEMPO.hold(Time::from_us(501)));
        assert!(TEMPO.hold(Time::ZERO), "tRSTTEMPO has no minimum");
        assert!(ALL.hold(Time::from_us(100)) && !ALL.hold(Time::from_us(99)));
    }

    /// The values are fixed, so that a seed means the same run on every
    /// platform and in every version.
    #[test]
    fn a_draw_follows_from_the_seed_the_reference_and_the_symbol_alone() {
        assert_eq!(draw(0, "U1", "tRSTTEMPO"), PINNED[0]);
        assert_eq!(draw(1, "U1", "tRSTTEMPO"), PINNED[1]);
        assert_eq!(draw(0, "U2", "tRSTTEMPO"), PINNED[2]);
        assert_eq!(draw(0, "U1", "tTEMP"), PINNED[3]);
        assert_ne!(draw(0, "U1", "2x"), draw(0, "U12", "x"), "the two are kept apart");
    }

    /// Worked out apart from this code, by a script that follows the
    /// description of [`draw`].
    const PINNED: [u64; 4] =
        [0x5ED1E5EE73E06AB1, 0x4558ECDD9979EED9, 0x687AB30156824D4C, 0x243096FAFDD8C50A];

    #[test]
    fn draws_of_seeds_in_a_row_are_spread_evenly() {
        let mut tenths = [0_u32; 10];
        for seed in 0..10_000 {
            let tenth = (u128::from(draw(seed, "U1", "tRSTTEMPO")) * 10) >> 64;
            tenths[tenth as usize] += 1;
        }
        assert!(tenths.iter().all(|&count| (900..1100).contains(&count)), "{tenths:?}");
    }

    #[test]
    fn a_parameter_is_a_preset_a_quantity_or_text() {
        assert_eq!(Param::Maximum.time(), Ok(Setting::Preset(Param::Maximum)));
        assert_eq!(Param::Random.voltage(), Ok(Setting::Preset(Param::Random)));
        assert_eq!(Time::from_ms(4).time(), Ok(Setting::Explicit(Time::from_ms(4))));
        assert_eq!("4 ms".time(), Ok(Setting::Explicit(Time::from_ms(4))));
        assert_eq!("8MHz".frequency(), Ok(Setting::Explicit(Frequency::from_mhz(8))));
        assert_eq!("3.3 V".voltage(), Ok(Setting::Explicit(Voltage::from_mv(3_300))));
        let ohms = |ohms| Ok(Setting::Explicit(Resistance::from_ohms(ohms)));
        assert_eq!("4k7".resistance(), ohms(4_700));
        assert_eq!(Resistance::from_ohms(330).resistance(), ohms(330));
        let duty = Ok(Setting::Explicit(Ratio::from_percent(30)));
        assert_eq!("30 %".ratio(), duty);
        assert_eq!(Ratio::from_percent(30).ratio(), duty);
        assert_eq!(Param::Minimum.ratio(), Ok(Setting::Preset(Param::Minimum)));
        let by_reference: &dyn Parameter = &"4 ms";
        assert_eq!(by_reference.time(), Ok(Setting::Explicit(Time::from_ms(4))));
    }

    #[test]
    fn a_value_of_another_quantity_than_the_parameters_is_refused() {
        let message = |error: NotA| error.message;
        assert_eq!(
            Time::from_ms(4).voltage().map_err(message),
            not("4 ms is a time, not a voltage")
        );
        assert_eq!(
            Frequency::from_mhz(8).time().map_err(message),
            not("8 MHz is a frequency, not a time")
        );
        assert_eq!(
            Voltage::from_volts(5).frequency().map_err(message),
            not("5 V is a voltage, not a frequency")
        );
        assert_eq!(
            "4 ms".frequency().map_err(message),
            not("\"ms\" is not a unit of frequency: use Hz, kHz, MHz, GHz")
        );
        assert!("8 MHz".time().is_err());
        assert_eq!(
            Resistance::from_ohms(330).time().map_err(message),
            not("330 Ω is a resistance, not a time")
        );
        assert_eq!(
            Time::from_ms(4).resistance().map_err(message),
            not("4 ms is a time, not a resistance")
        );
        assert_eq!(
            Ratio::from_percent(30).voltage().map_err(message),
            not("30 % is a ratio, not a voltage")
        );
        assert_eq!(
            "30 %".time().map_err(message),
            not("\"%\" is not a unit of time: use ps, ns, us, ms or s")
        );
    }

    fn not<T>(message: &str) -> Result<T, String> {
        Err(message.to_owned())
    }

    /// A simulation with `seed` and the component U1.
    fn sim(seed: u64) -> (Sim, ComponentId) {
        let mut sim = Sim::with_seed(seed);
        let u1 = sim.add_component("U1", None);
        (sim, u1)
    }

    #[test]
    fn a_simulation_chooses_at_random_unless_told_otherwise() {
        let (mut sim, u1) = sim(7);
        assert_eq!((sim.seed(), sim.params()), (7, Param::Random));
        let params = Params::default();
        let random = ALL.nearest(Param::Random, draw(7, "U1", "tRSTTEMPO"));
        assert_eq!(params.value("tRSTTEMPO", &ALL, &sim, u1), random);
        sim.set_params(Param::Maximum);
        assert_eq!(params.value("tRSTTEMPO", &ALL, &sim, u1), Ok(Time::from_us(500)));
        assert_eq!(Sim::new().seed(), 0);
    }

    #[test]
    fn a_parts_choice_wins_over_the_simulations() {
        let (mut sim, u1) = sim(7);
        sim.set_params(Param::Maximum);
        let mut params = Params::default();
        params.all(Param::Minimum);
        assert_eq!(params.value("tRSTTEMPO", &ALL, &sim, u1), Ok(Time::from_us(100)));
        // tRSTTEMPO of the STM32C031 has no minimum, so it is typical.
        assert_eq!(params.value("tRSTTEMPO", &TEMPO, &sim, u1), Ok(Time::from_us(270)));
    }

    #[test]
    fn a_parameters_own_setting_wins_over_the_parts_choice() {
        let (sim, u1) = sim(7);
        let mut params = Params::default();
        params.all(Param::Minimum);
        params.set("tRSTTEMPO", &ALL, Setting::Preset(Param::Maximum), false).unwrap();
        params.set("tTEMP", &ALL, Setting::Explicit(Time::from_us(312)), false).unwrap();
        assert!(params.is_set("tTEMP") && !params.is_set("tOTHER"));
        assert_eq!(params.value("tRSTTEMPO", &ALL, &sim, u1), Ok(Time::from_us(500)));
        assert_eq!(params.value("tTEMP", &ALL, &sim, u1), Ok(Time::from_us(312)));
        assert_eq!(params.value("tOTHER", &ALL, &sim, u1), Ok(Time::from_us(100)));
    }

    #[test]
    fn a_parameter_is_not_set_to_a_value_its_datasheet_lacks() {
        let mut params = Params::default();
        let error = params.set("tRSTTEMPO", &TEMPO, Setting::Preset(Param::Minimum), false);
        assert_eq!(
            error.unwrap_err().to_string(),
            "the datasheet gives no minimum, only a typical and a maximum"
        );
        assert_eq!(params, Params::default());
    }

    #[test]
    fn a_value_outside_the_limits_is_refused_unless_it_is_forced() {
        let mut params = Params::default();
        let ms = Setting::Explicit(Time::from_ms(4));
        let error = params.set("tRSTTEMPO", &ALL, ms, false).unwrap_err();
        assert_eq!(error.to_string(), "4 ms is outside the datasheet's limits, 100 µs to 500 µs");
        let error = params.set("tRSTTEMPO", &TEMPO, ms, false).unwrap_err();
        assert_eq!(error.to_string(), "4 ms is outside the datasheet's limits, at most 500 µs");
        let only_minimum = Limits { minimum: us(20), typical: None, maximum: None };
        let short = Setting::Explicit(Time::from_us(15));
        let error = params.set("tOP", &only_minimum, short, false).unwrap_err();
        assert_eq!(error.to_string(), "15 µs is outside the datasheet's limits, at least 20 µs");
        params.set("tRSTTEMPO", &ALL, ms, true).unwrap();
        let (sim, u1) = sim(0);
        assert_eq!(params.value("tRSTTEMPO", &ALL, &sim, u1), Ok(Time::from_ms(4)));
    }

    #[test]
    fn a_frequency_of_its_own_is_kept_as_it_is_given() {
        let (sim, u1) = sim(0);
        let mhz = |mhz| Some(Frequency::from_mhz(mhz));
        let limits = Limits { minimum: mhz(1), typical: mhz(8), maximum: mhz(16) };
        let mut params = Params::default();
        let setting = Setting::Explicit(Frequency::from_khz(12_345));
        params.set("fHSI", &limits, setting, false).unwrap();
        assert_eq!(params.value("fHSI", &limits, &sim, u1), Ok(Frequency::from_khz(12_345)));
        assert_eq!(params.explicit("fHSI"), Some(Frequency::from_khz(12_345)));
    }

    #[test]
    fn only_a_value_of_its_own_is_explicit() {
        let mut params = Params::default();
        params.set("tTEMP", &ALL, Setting::Explicit(Time::from_us(312)), false).unwrap();
        params.set("tRSTTEMPO", &ALL, Setting::Preset(Param::Maximum), false).unwrap();
        assert_eq!(params.explicit("tTEMP"), Some(Time::from_us(312)));
        assert_eq!(params.explicit::<Time>("tRSTTEMPO"), None);
        assert_eq!(params.explicit::<Time>("tOTHER"), None);
    }

    #[test]
    fn a_drawn_identifier_has_as_many_bytes_as_its_parameter() {
        let (sim, u1) = sim(7);
        let params = Params::default();
        for bytes in [1, 8, 12, 16] {
            let identifier = params.identifier("UID", bytes, &sim, u1);
            assert_eq!(identifier.bytes(), bytes);
            assert_eq!(identifier, params.identifier("UID", bytes, &sim, u1));
        }
        let long = params.identifier("UID", 16, &sim, u1).value();
        assert_ne!(long >> 64, 0, "the high bytes are drawn too");
        let short = params.identifier("UID", 8, &sim, u1).value();
        assert_eq!(long as u64, short as u64, "the low bytes are the same draw");
    }

    #[test]
    fn an_identifier_set_of_its_own_wins_over_the_draw() {
        let (sim, u1) = sim(7);
        let mut params = Params::default();
        let serial = Identifier::new(6, 0x0A1B_2C3D);
        params.set_identifier("UID", 6, Setting::Explicit(serial)).unwrap();
        assert_eq!(params.identifier("UID", 6, &sim, u1), serial);
    }

    #[test]
    fn the_same_seed_gives_the_same_values_in_whatever_order_parts_are_built() {
        let params = Params::default();
        let mut first = Sim::with_seed(42);
        let (u1, u2) = (first.add_component("U1", None), first.add_component("U2", None));
        let mut second = Sim::with_seed(42);
        let (other_u2, other_u1) =
            (second.add_component("U2", None), second.add_component("U1", None));
        let value = |sim: &Sim, component| params.value("tRSTTEMPO", &ALL, sim, component);
        assert_eq!(value(&first, u1), value(&second, other_u1));
        assert_eq!(value(&first, u2), value(&second, other_u2));
        assert_ne!(value(&first, u1), value(&first, u2));
        let (other_seed, other_seed_u1) = sim(43);
        assert_ne!(value(&first, u1), value(&other_seed, other_seed_u1));
    }

    #[test]
    fn a_setting_that_is_refused_gives_the_error_it_wraps_as_its_source() {
        let error = SetError::NotA(NotA { message: "no time".into() });
        let source = std::error::Error::source(&error).unwrap();
        assert_eq!(source.to_string(), "no time");
        assert!(std::error::Error::source(&SetError::ZeroResistance).is_none());
    }
}
