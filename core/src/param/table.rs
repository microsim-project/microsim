//! The parameters of a part whose model is written in Rust: a table of them,
//! and what a test chose for them.

use std::borrow::Cow;

use super::{Identifier, Limits, NotA, Param, Parameter, Params, Quantity, Setting};
use crate::sim::{Builder, Time};
use crate::units::{Frequency, Ratio, Resistance, Voltage};

/// A parameter's values, in the unit of its quantity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Values {
    Time(Limits<Time>),
    Frequency(Limits<Frequency>),
    Voltage(Limits<Voltage>),
    Resistance(Limits<Resistance>),
    Ratio(Limits<Ratio>),
    /// An [`Identifier`] of this many bytes, which has no limits.
    Identifier(u8),
}

impl Values {
    /// Its quantity: `"time"`, `"frequency"`, `"voltage"`, `"resistance"` or
    /// `"ratio"`, or else `"identifier"`.
    pub fn quantity(&self) -> &'static str {
        match self {
            Values::Time(_) => "time",
            Values::Frequency(_) => "frequency",
            Values::Voltage(_) => "voltage",
            Values::Resistance(_) => "resistance",
            Values::Ratio(_) => "ratio",
            Values::Identifier(_) => "identifier",
        }
    }

    /// Set the parameter `symbol`, which has these values, in `params` to
    /// `value`, which has to be of its quantity, and within its limits unless
    /// `force`. See [`Params::set`].
    pub fn set(
        &self,
        params: &mut Params,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<(), String> {
        let result = match self {
            Values::Time(limits) => set_as(params, symbol, limits, value.time(), force),
            Values::Frequency(limits) => set_as(params, symbol, limits, value.frequency(), force),
            Values::Voltage(limits) => set_as(params, symbol, limits, value.voltage(), force),
            Values::Resistance(limits) => {
                let resistance = value.resistance();
                if let Ok(Setting::Explicit(Resistance::ZERO)) = resistance {
                    return Err(format!(
                        "parameter {symbol}: a resistance of zero is not modelled"
                    ));
                }
                set_as(params, symbol, limits, resistance, force)
            }
            Values::Ratio(limits) => set_as(params, symbol, limits, value.ratio(), force),
            Values::Identifier(bytes) => match value.identifier() {
                Ok(setting) => {
                    let set = params.set_identifier(symbol, *bytes, setting);
                    set.map_err(|error| error.to_string())
                }
                Err(error) => Err(error.to_string()),
            },
        };
        result.map_err(|why| format!("parameter {symbol}: {why}"))
    }
}

/// Set the parameter `symbol` with `limits` in `params` to `setting`, if it
/// is one.
fn set_as<T: Quantity>(
    params: &mut Params,
    symbol: &str,
    limits: &Limits<T>,
    setting: Result<Setting<T>, NotA>,
    force: bool,
) -> Result<(), String> {
    let setting = setting.map_err(|error| error.to_string())?;
    params.set(symbol, limits, setting, force).map_err(|error| error.to_string())
}

/// One parameter of a [`Table`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Row {
    /// The datasheet's symbol in ASCII, such as `"tWC"`. A symbol that the
    /// datasheet has for several paths is followed by the path, from and to:
    /// `"tpd(RCLK-Q)"`.
    pub symbol: &'static str,
    pub values: Values,
}

impl Row {
    /// A time of which the datasheet has only the typical value.
    pub const fn typical(symbol: &'static str, typical: Time) -> Row {
        let limits = Limits { minimum: None, typical: Some(typical), maximum: None };
        Row { symbol, values: Values::Time(limits) }
    }

    /// A time with a typical value and a maximum, as most delays have.
    pub const fn delay(symbol: &'static str, typical: Time, maximum: Time) -> Row {
        let limits = Limits { minimum: None, typical: Some(typical), maximum: Some(maximum) };
        Row { symbol, values: Values::Time(limits) }
    }

    /// A time with a minimum and a maximum, but no typical value.
    pub const fn between(symbol: &'static str, minimum: Time, maximum: Time) -> Row {
        let limits = Limits { minimum: Some(minimum), typical: None, maximum: Some(maximum) };
        Row { symbol, values: Values::Time(limits) }
    }

    /// A time with a minimum, a typical value and a maximum.
    pub const fn within(symbol: &'static str, minimum: Time, typical: Time, maximum: Time) -> Row {
        let limits =
            Limits { minimum: Some(minimum), typical: Some(typical), maximum: Some(maximum) };
        Row { symbol, values: Values::Time(limits) }
    }

    /// A time of which the datasheet has only the minimum, such as how long an
    /// output holds its level.
    pub const fn at_least(symbol: &'static str, minimum: Time) -> Row {
        let limits = Limits { minimum: Some(minimum), typical: None, maximum: None };
        Row { symbol, values: Values::Time(limits) }
    }

    /// A time of which the datasheet has only the maximum.
    pub const fn at_most(symbol: &'static str, maximum: Time) -> Row {
        let limits = Limits { minimum: None, typical: None, maximum: Some(maximum) };
        Row { symbol, values: Values::Time(limits) }
    }

    /// An [`Identifier`] of `bytes` bytes.
    pub const fn identifier(symbol: &'static str, bytes: u8) -> Row {
        Row { symbol, values: Values::Identifier(bytes) }
    }
}

/// The parameters of a part under one set of its datasheet's conditions,
/// such as a supply voltage and a range of temperatures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Table {
    /// In the order of the datasheet.
    pub rows: &'static [Row],
}

impl Table {
    /// The parameter `symbol`, if the part has it.
    pub fn row(&self, symbol: &str) -> Option<&'static Row> {
        self.rows.iter().find(|row| row.symbol == symbol)
    }
}

impl From<Table> for Cow<'static, [Row]> {
    fn from(table: Table) -> Self {
        table.rows.into()
    }
}

/// The parameters of one part on a board: the rows of its [`Table`], and what a
/// test chose for them.
///
/// ```
/// use microsim_core::param::{Param, Parameters, Row, Table};
/// use microsim_core::sim::{Sim, Time};
///
/// const TABLE: Table =
///     Table { rows: &[Row::delay("tpd", Time::from_ns(9), Time::from_ns(23))] };
///
/// let mut sim = Sim::new();
/// let u1 = sim.add_component("U1", None);
/// let slowest = Parameters::new(TABLE).params(Param::Maximum);
/// assert_eq!(slowest.time("tpd", &sim.build(u1)), Time::from_ns(23));
/// let measured = Parameters::new(TABLE).param("tpd", "11 ns")?;
/// assert_eq!(measured.time("tpd", &sim.build(u1)), Time::from_ns(11));
/// # Ok::<(), String>(())
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Parameters {
    rows: Cow<'static, [Row]>,
    pub(crate) chosen: Params,
}

impl Parameters {
    /// The parameters of `rows`, as the simulation chooses them. The rows are
    /// those of a [`Table`], or made for one part, such as a resistor of the
    /// value that a netlist gives it.
    pub fn new(rows: impl Into<Cow<'static, [Row]>>) -> Parameters {
        Parameters { rows: rows.into(), chosen: Params::default() }
    }

    /// The part's parameters and their limits.
    pub fn rows(&self) -> &[Row] {
        &self.rows
    }

    /// The parameter `symbol`, if the part has it.
    fn row(&self, symbol: &str) -> Option<&Row> {
        self.rows.iter().find(|row| row.symbol == symbol)
    }

    /// Set the parameter `symbol` to one of the datasheet's values, as a
    /// [`Param`], or to a value of its own, such as `"30 ns"`, which has to be
    /// within the datasheet's limits.
    pub fn param(self, symbol: &str, value: impl Parameter) -> Result<Self, String> {
        self.set(symbol, &value, false)
    }

    /// Set the parameter `symbol` as [`Parameters::param`] does, but to a
    /// value outside the datasheet's limits too, as of a part out of its
    /// specification.
    pub fn param_force(self, symbol: &str, value: impl Parameter) -> Result<Self, String> {
        self.set(symbol, &value, true)
    }

    /// Choose which of its datasheet's values each parameter takes that is
    /// not set by itself, in place of the simulation's choice.
    pub fn params(mut self, param: Param) -> Self {
        self.chosen.all(param);
        self
    }

    fn set(mut self, symbol: &str, value: &dyn Parameter, force: bool) -> Result<Self, String> {
        let Some(&row) = self.row(symbol) else {
            let known: Vec<_> = self.rows.iter().map(|row| row.symbol).collect();
            return Err(format!("no parameter {symbol}, only {}", known.join(", ")));
        };
        row.values.set(&mut self.chosen, symbol, value, force)?;
        Ok(self)
    }

    /// The time `symbol` of the component that `sim` builds: see
    /// [`Params::value`]. It panics if the table has no time of that symbol,
    /// as the part's model asks for the parameters of its own table.
    pub fn time(&self, symbol: &str, sim: &Builder) -> Time {
        match self.row(symbol).map(|row| row.values) {
            Some(Values::Time(limits)) => self.value(symbol, &limits, sim),
            _ => panic!("the table has no time {symbol}"),
        }
    }

    /// The resistance `symbol` of the component that `sim` builds, as
    /// [`Parameters::time`] gives a time.
    pub fn resistance(&self, symbol: &str, sim: &Builder) -> Resistance {
        match self.row(symbol).map(|row| row.values) {
            Some(Values::Resistance(limits)) => self.value(symbol, &limits, sim),
            _ => panic!("the table has no resistance {symbol}"),
        }
    }

    /// The identifier `symbol` of the component that `sim` builds, as
    /// [`Parameters::time`] gives a time. See [`Params::identifier`].
    pub fn identifier(&self, symbol: &str, sim: &Builder) -> Identifier {
        match self.row(symbol).map(|row| row.values) {
            Some(Values::Identifier(bytes)) => {
                self.chosen.identifier(symbol, bytes, sim, sim.component())
            }
            _ => panic!("the table has no identifier {symbol}"),
        }
    }

    fn value<T: Quantity>(&self, symbol: &str, limits: &Limits<T>, sim: &Builder) -> T {
        let value = self.chosen.value(symbol, limits, sim, sim.component());
        value.unwrap_or_else(|error| panic!("parameter {symbol}: {error}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::Sim;

    const fn ns(ns: u64) -> Time {
        Time::from_ns(ns)
    }

    const TABLE: Table =
        Table { rows: &[Row::delay("tpd", ns(9), ns(23)), Row::delay("ten", ns(15), ns(37))] };

    /// The parameters tpd and ten of the component U1 on a simulation with
    /// `seed`.
    fn built(parameters: &Parameters, seed: u64) -> (Time, Time) {
        let mut sim = Sim::with_seed(seed);
        let u1 = sim.add_component("U1", None);
        let sim = sim.build(u1);
        (parameters.time("tpd", &sim), parameters.time("ten", &sim))
    }

    #[test]
    fn a_parts_parameters_follow_from_the_seed_unless_they_are_chosen() {
        let parameters = Parameters::new(TABLE);
        assert_eq!(built(&parameters, 1), built(&parameters, 1));
        assert_ne!(built(&parameters, 1), built(&parameters, 2));
        for seed in 0..100 {
            let (tpd, ten) = built(&parameters, seed);
            assert!((ns(9)..=ns(23)).contains(&tpd) && (ns(15)..=ns(37)).contains(&ten));
        }
        assert_eq!(built(&parameters.params(Param::Maximum), 1), (ns(23), ns(37)));
    }

    #[test]
    fn a_builder_has_what_was_chosen_for_a_part_or_else_what_the_seed_gives() {
        let limits = Limits { minimum: Some(ns(9)), typical: None, maximum: Some(ns(23)) };
        let mut sim = Sim::new();
        let u1 = sim.add_component("U1", None);
        let given = sim.build(u1).param("tpd", &limits);
        assert_eq!(given, Parameters::new(TABLE).time("tpd", &sim.build(u1)));
        let slowest = Parameters::new(TABLE).params(Param::Maximum);
        assert_eq!(sim.build(u1).choosing(&slowest).param("tpd", &limits), ns(23));
        let measured = Parameters::new(TABLE).param("tpd", "10 ns").unwrap();
        assert_eq!(sim.build(u1).choosing(&measured).param("tpd", &limits), ns(10));
    }

    #[test]
    fn a_time_with_only_a_maximum_is_that_unless_it_is_set() {
        const TABLE: Table =
            Table { rows: &[Row::at_most("tpd", ns(35)), Row::at_most("ten", ns(30))] };
        let parameters = Parameters::new(TABLE);
        for seed in 0..10 {
            assert_eq!(built(&parameters, seed), (ns(35), ns(30)));
        }
        let parameters = parameters.param("tpd", "14 ns").unwrap();
        assert_eq!(built(&parameters, 0), (ns(14), ns(30)));
    }

    #[test]
    fn a_parameter_of_a_part_is_set_by_its_symbol() {
        let parameters = Parameters::new(TABLE).params(Param::Typical);
        let parameters = parameters.param("ten", "20 ns").unwrap();
        assert_eq!(built(&parameters, 0), (ns(9), ns(20)));
    }

    #[test]
    fn a_symbol_that_a_part_does_not_have_is_an_error_that_names_those_it_has() {
        let error = Parameters::new(TABLE).param("tPD", "20 ns").unwrap_err();
        assert_eq!(error, "no parameter tPD, only tpd, ten");
    }

    #[test]
    fn a_value_outside_a_parts_limits_has_to_be_forced() {
        let error = Parameters::new(TABLE).param("tpd", "24 ns").unwrap_err();
        assert_eq!(error, "parameter tpd: 24 ns is outside the datasheet's limits, at most 23 ns");
        let parameters = Parameters::new(TABLE).params(Param::Typical);
        let parameters = parameters.param_force("tpd", ns(24)).unwrap();
        assert_eq!(built(&parameters, 0), (ns(24), ns(15)));
    }

    #[test]
    fn a_value_of_another_quantity_than_a_parts_parameter_is_an_error() {
        let error = Parameters::new(TABLE).param("tpd", Frequency::from_hz(1)).unwrap_err();
        assert_eq!(error, "parameter tpd: 1 Hz is a frequency, not a time");
    }

    #[test]
    fn a_resistance_is_a_parameter_as_a_time_is() {
        let ohms = Resistance::from_ohms;
        let limits = Limits {
            minimum: Some(ohms(9_500)),
            typical: Some(ohms(10_000)),
            maximum: Some(ohms(10_500)),
        };
        let parameters =
            Parameters::new(vec![Row { symbol: "R", values: Values::Resistance(limits) }]);
        let mut sim = Sim::new();
        let r1 = sim.add_component("R1", None);
        let sim = sim.build(r1);
        assert!(limits.hold(parameters.resistance("R", &sim)));
        let set = |value| parameters.clone().param("R", value);
        assert_eq!(set("9k8").unwrap().resistance("R", &sim), ohms(9_800));
        assert_eq!(
            set("9k").unwrap_err(),
            "parameter R: 9 kΩ is outside the datasheet's limits, 9.5 kΩ to 10.5 kΩ"
        );
        assert_eq!(
            parameters.param_force("R", "0R").unwrap_err(),
            "parameter R: a resistance of zero is not modelled"
        );
    }

    #[test]
    fn a_ratio_is_set_within_its_limits() {
        let percent = Ratio::from_percent;
        let limits = Limits {
            minimum: Some(percent(30)),
            typical: Some(percent(50)),
            maximum: Some(percent(70)),
        };
        let parameters = Parameters::new(vec![Row { symbol: "D", values: Values::Ratio(limits) }]);
        assert_eq!(Values::Ratio(limits).quantity(), "ratio");
        assert!(parameters.clone().param("D", "70 %").is_ok());
        assert_eq!(
            parameters.clone().param("D", "80 %").unwrap_err(),
            "parameter D: 80 % is outside the datasheet's limits, 30 % to 70 %"
        );
        assert_eq!(
            parameters.param("D", "1 V").unwrap_err(),
            "parameter D: \"V\" is not a unit of ratio: use %"
        );
    }

    /// The identifier of `bytes` bytes of the component `reference` on a
    /// simulation with `seed`.
    fn identifier(parameters: &Parameters, seed: u64, reference: &str) -> Identifier {
        let mut sim = Sim::with_seed(seed);
        let part = sim.add_component(reference, None);
        parameters.identifier("serial", &sim.build(part))
    }

    #[test]
    fn an_identifier_follows_from_the_seed_and_the_reference_whatever_the_part_is_set_to() {
        for bytes in [6, 12] {
            let parameters = Parameters::new(vec![Row::identifier("serial", bytes)]);
            let first = identifier(&parameters, 1, "U1");
            assert_eq!(first.bytes(), bytes);
            assert!(first.value() >> (8 * bytes - 16) != 0, "its highest bytes are drawn too");
            assert_ne!(identifier(&parameters, 1, "U2"), first);
            assert_ne!(identifier(&parameters, 2, "U1"), first);
            for param in [Param::Minimum, Param::Typical, Param::Maximum, Param::Corner] {
                assert_eq!(identifier(&parameters.clone().params(param), 1, "U1"), first);
            }
            let random = parameters.param("serial", Param::Random).unwrap();
            assert_eq!(identifier(&random, 1, "U1"), first);
        }
    }

    #[test]
    fn an_identifier_is_set_to_a_value_of_its_size_and_to_no_other() {
        let parameters = Parameters::new(vec![Row::identifier("serial", 2)]);
        let value = Identifier::new(2, 0x0A1B);
        for set in
            [parameters.clone().param("serial", "0A1B"), parameters.clone().param("serial", value)]
        {
            assert_eq!(identifier(&set.unwrap(), 1, "U1"), value);
        }
        let refused =
            |value: &dyn Parameter| parameters.clone().param("serial", value).unwrap_err();
        assert_eq!(refused(&"0A1B2C"), "parameter serial: 0A1B2C has 3 bytes, not 2");
        assert_eq!(
            refused(&Param::Maximum),
            "parameter serial: an identifier has no maximum, only a random value or one of its own"
        );
        assert_eq!(
            refused(&Time::from_ms(1)),
            "parameter serial: 1 ms is a time, not an identifier"
        );
        assert_eq!(
            Parameters::new(TABLE).param("tpd", value).unwrap_err(),
            "parameter tpd: 0A1B is an identifier, not a time"
        );
    }

    #[test]
    fn a_table_finds_a_row_by_its_symbol() {
        assert_eq!(TABLE.row("ten"), Some(&TABLE.rows[1]));
        assert_eq!(TABLE.row("tdis"), None);
        assert_eq!(Parameters::new(TABLE).rows(), TABLE.rows);
    }

    #[test]
    fn values_name_their_quantity() {
        fn none<T>() -> Limits<T> {
            Limits { minimum: None, typical: None, maximum: None }
        }
        let quantities = [
            Values::Time(none()).quantity(),
            Values::Frequency(none()).quantity(),
            Values::Voltage(none()).quantity(),
            Values::Resistance(none()).quantity(),
            Values::Ratio(none()).quantity(),
            Values::Identifier(4).quantity(),
        ];
        assert_eq!(
            quantities,
            ["time", "frequency", "voltage", "resistance", "ratio", "identifier"]
        );
    }

    #[test]
    #[should_panic(expected = "the table has no time tdis")]
    fn a_model_that_asks_for_a_parameter_its_table_lacks_panics() {
        let mut sim = Sim::new();
        let u1 = sim.add_component("U1", None);
        Parameters::new(TABLE).time("tdis", &sim.build(u1));
    }
}
