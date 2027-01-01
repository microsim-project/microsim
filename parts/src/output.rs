//! What the outputs of a part drive through, from VOL and VOH in its
//! datasheet.
//!
//! An output that drives connects its pin to a rail through a resistance: the
//! straight line through the voltage that the datasheet gives at a current. A
//! 74HC595 that sinks 6 mA at 0.33 V has 55 Ω at most.
//!
//! A datasheet gives the limit, and at times a typical value.
//! [`Param`](microsim_core::param::Param) chooses between the two, as for a
//! delay. Where there is only the limit it is that: an output is at worst
//! weaker than that of the part.
//!
//! A test can set the resistances that were measured, as the parameters `ROL`
//! and `ROH`, and `RPU` for a pull-up. They hold for every output of the part,
//! at every supply.

use microsim_core::param::{Limits, Row, Values};
use microsim_core::sim::Builder;
use microsim_core::sim::net::{Electrical, Electricals};
use microsim_core::units::{Current, Resistance, Voltage};

/// The parameter for the resistance of an output that drives low.
const LOW: &str = "ROL";
/// The same of one that drives high.
const HIGH: &str = "ROH";
/// The same of a pull-up.
const PULL_UP: &str = "RPU";

/// What a kind of a part's outputs drives through.
#[derive(Clone, Copy, Debug)]
pub struct Output {
    /// VOL and VOH, from the lowest supply on. Each applies up to the supply of
    /// the next, and the lowest below its own too.
    pub voltages: &'static [Voltages],
    /// The absolute maximum rating of the current that a pin sinks, if the
    /// datasheet gives one.
    pub max_sink: Option<Current>,
    /// The same of the current that it sources.
    pub max_source: Option<Current>,
    /// The resistance of its pull-up, if it has one.
    pub pull_up: Option<Limits<Resistance>>,
}

/// VOL and VOH at one supply.
#[derive(Clone, Copy, Debug)]
pub struct Voltages {
    /// The supply that they are given at.
    pub vcc: Voltage,
    /// VOL, of an output that drives low.
    pub low: Loaded,
    /// VOH, of one that drives high. It is missing if the output never does, or
    /// not through a resistance to VCC, as that of a 74LS part, which then goes
    /// through that of [`Electrical::PLACEHOLDER`].
    pub high: Option<Loaded>,
}

/// The voltage of an output that carries a current.
#[derive(Clone, Copy, Debug)]
pub struct Loaded {
    /// Typically, if the datasheet says.
    typical: Option<Point>,
    /// At worst: the maximum of VOL, or the minimum of VOH.
    limit: Point,
}

/// A voltage and the current that goes with it.
#[derive(Clone, Copy, Debug)]
struct Point {
    volts: Voltage,
    current: Current,
}

const fn point(mv: i64, ua: u64) -> Point {
    Point { volts: Voltage::from_mv(mv), current: Current::from_ua(ua) }
}

impl Loaded {
    /// A limit in millivolts, at a current in microamperes.
    pub const fn limit(mv: i64, ua: u64) -> Loaded {
        Loaded { typical: None, limit: point(mv, ua) }
    }

    /// A typical voltage and its limit in millivolts, at a current in
    /// microamperes.
    pub const fn volts(typical_mv: i64, limit_mv: i64, ua: u64) -> Loaded {
        Loaded { typical: Some(point(typical_mv, ua)), limit: point(limit_mv, ua) }
    }

    /// A typical current and the least in microamperes, at a voltage in
    /// millivolts.
    pub const fn currents(mv: i64, typical_ua: u64, least_ua: u64) -> Loaded {
        Loaded { typical: Some(point(mv, typical_ua)), limit: point(mv, least_ua) }
    }

    /// The resistance to a rail at `rail`: at most that at the limit.
    fn resistance(self, rail: Voltage) -> Limits<Resistance> {
        // Millivolts over milliamperes, in microohms: exact but for a part of a
        // microohm.
        let ohms = |point: Point| {
            let drop = u128::from(rail.as_uv().abs_diff(point.volts.as_uv()));
            let uohms = drop * 1_000_000_000 / u128::from(point.current.as_na());
            Resistance::from_uohms(uohms.try_into().expect("the resistance of an output"))
        };
        Limits { minimum: None, typical: self.typical.map(ohms), maximum: Some(ohms(self.limit)) }
    }
}

impl Voltages {
    /// VOL and VOH at a supply in millivolts.
    pub const fn new(vcc_mv: i64, low: Loaded, high: Loaded) -> Voltages {
        Voltages { vcc: Voltage::from_mv(vcc_mv), low, high: Some(high) }
    }

    /// VOL at a supply in millivolts, without a VOH.
    pub const fn low(vcc_mv: i64, low: Loaded) -> Voltages {
        Voltages { vcc: Voltage::from_mv(vcc_mv), low, high: None }
    }

    fn low_ohms(&self) -> Limits<Resistance> {
        self.low.resistance(Voltage::from_uv(0))
    }

    fn high_ohms(&self) -> Option<Limits<Resistance>> {
        self.high.map(|high| high.resistance(self.vcc))
    }
}

impl Output {
    /// An output of a part whose datasheet gives no maximum current for a pin,
    /// without a pull-up.
    pub const fn new(voltages: &'static [Voltages]) -> Output {
        Output { voltages, max_sink: None, max_source: None, pull_up: None }
    }

    /// It with a maximum current in milliamperes, whichever way it flows.
    #[must_use]
    pub const fn at_most(self, ma: u64) -> Output {
        let most = Some(Current::from_ma(ma));
        Output { max_sink: most, max_source: most, ..self }
    }

    /// What an output of the component that `sim` builds drives through, by its
    /// supply.
    pub fn of(&self, sim: &Builder) -> Electricals {
        let ohms = |symbol, limits: Limits<Resistance>| sim.param(symbol, &limits).as_ohms();
        let most = |given: Option<Current>| given.map_or(f64::INFINITY, Current::as_amps);
        let placeholder = Electrical::PLACEHOLDER;
        Electricals::by_supply(self.voltages.iter().map(|voltages| {
            let electrical = Electrical {
                low: ohms(LOW, voltages.low_ohms()),
                high: voltages.high_ohms().map_or(placeholder.high, |high| ohms(HIGH, high)),
                pull_down: placeholder.pull_down,
                pull_up: self.pull_up.map_or(placeholder.pull_up, |given| ohms(PULL_UP, given)),
                max_sink: most(self.max_sink),
                max_source: most(self.max_source),
            };
            (voltages.vcc.as_volts(), electrical)
        }))
    }
}

/// The parameters of a part with `outputs`: the resistances that it has, each
/// from the least to the most of any output at any supply.
///
/// One that is typical for only some of them has no typical value here, so that
/// a test can choose it only where each has one.
pub(crate) fn parameters(outputs: &[&Output]) -> Vec<Row> {
    let voltages = || outputs.iter().flat_map(|output| output.voltages);
    let row = |symbol, all: Vec<Limits<Resistance>>| {
        let given = |value: fn(&Limits<Resistance>) -> Option<Resistance>| {
            all.iter().map(value).collect::<Option<Vec<_>>>()
        };
        let limits = Limits {
            minimum: given(|limits| limits.minimum).and_then(|all| all.into_iter().min()),
            typical: given(|limits| limits.typical).and_then(|all| all.into_iter().max()),
            maximum: given(|limits| limits.maximum).and_then(|all| all.into_iter().max()),
        };
        (!all.is_empty()).then_some(Row { symbol, values: Values::Resistance(limits) })
    };
    let rows = [
        row(LOW, voltages().map(Voltages::low_ohms).collect()),
        row(HIGH, voltages().filter_map(Voltages::high_ohms).collect()),
        row(PULL_UP, outputs.iter().filter_map(|output| output.pull_up).collect()),
    ];
    rows.into_iter().flatten().collect()
}

/// What `symbol` stands for, if it is one of the [`parameters`] of a part with
/// `outputs`.
pub(crate) fn meaning(outputs: &[&Output], symbol: &str) -> Option<&'static str> {
    let row = parameters(outputs).into_iter().find(|row| row.symbol == symbol)?;
    match row.symbol {
        LOW => Some("Resistance of an output that drives low"),
        HIGH => Some("Resistance of an output that drives high"),
        _ => Some("Pull-up of an output"),
    }
}

#[cfg(test)]
mod tests;
