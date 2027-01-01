//! The SSM3J372R: a P-channel MOSFET that switches a load to a supply.
//!
//! Written from Toshiba's SSM3J372R datasheet, revision 8.0 of 2026-10-23.
//!
//! The source is on a supply. While the gate is far enough below it, the drain
//! is connected to the source through RDS(ON), and while the gate is near it,
//! the drain is left alone:
//!
//! | Gate below the source | The drain                                   |
//! |-----------------------|---------------------------------------------|
//! | 1.8 V to 12 V         | on, through the RDS(ON) for the voltage     |
//! | 0.5 V to 1.8 V        | at a level nobody knows                     |
//! | -6 V to 0.5 V         | off                                         |
//! | anything else         | stops the run: it is beyond the maximum     |
//!
//! Vth, at which 1 mA flows, is between 0.5 V and 1.2 V, and 1.8 V is the least
//! for which section 6.1 gives an RDS(ON). A gate that nobody drives leaves the
//! drain at a level nobody knows too.
//!
//! The datasheet gives ton and toff for one circuit, with 10 Ω at the gate and
//! a load of 2 A. Here they are always these. A transistor with another load
//! takes longer to turn off, as its load has to discharge the drain.
//!
//! # Not modelled
//!
//! - The diode from the drain to the source. A drain that something else holds
//!   above the source stays there while the transistor is off.
//! - Current into the drain that would hold up the source: the source has to be
//!   a supply.
//! - The leakage and the capacitances, among them that of the gate, which an
//!   output with a high resistance would take long to charge.

use microsim_core::ComponentFault;
use microsim_core::param::{Limits, Parameters, Row, Table, Values};
use microsim_core::part::Document;
use microsim_core::pin::Out;
use microsim_core::sim::net::{Drive, Electrical, InputId, Level, NetId, Rails};
use microsim_core::sim::{Builder, TaskCx, Time};
use microsim_core::units::{Resistance, Voltage};

use crate::description::{Column, Description};

/// The nets of its pins, which are 1, 2 and 3 of the package SOT-23F (section
/// 3).
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub gate: NetId,
    pub source: NetId,
    pub drain: NetId,
}

/// The first voltage of the gate below the source that is too much, and the
/// last above it that is not: VGSS of section 4 is -12 V and 6 V.
const TOO_FAR_BELOW: Voltage = Voltage::from_uv(12_000_001);
const ABOVE_MOST: Voltage = Voltage::from_mv(-6_000);

/// The least Vth of section 6.1. With the gate less below the source than this,
/// it is off.
const OFF: Voltage = Voltage::from_mv(500);

/// How far below the source the gate is for each RDS(ON) of section 6.1, and
/// its symbol among the [`PARAMETERS`].
const ON: [(Voltage, &str); 4] = [
    (Voltage::from_mv(1_800), "RDS(ON)(-1.8V)"),
    (Voltage::from_mv(2_500), "RDS(ON)(-2.5V)"),
    (Voltage::from_mv(4_500), "RDS(ON)(-4.5V)"),
    (Voltage::from_mv(10_000), "RDS(ON)(-10V)"),
];

/// A typical resistance and its maximum in microohms.
const fn resistance(symbol: &'static str, typical: u64, maximum: u64) -> Row {
    let limits = Limits {
        minimum: None,
        typical: Some(Resistance::from_uohms(typical)),
        maximum: Some(Resistance::from_uohms(maximum)),
    };
    Row { symbol, values: Values::Resistance(limits) }
}

/// RDS(ON) of section 6.1, and the switching times of section 6.2, of which
/// there are only typical values.
pub const PARAMETERS: Table = Table {
    rows: &[
        resistance(ON[0].1, 76_500, 144_000),
        resistance(ON[1].1, 57_500, 72_000),
        resistance(ON[2].1, 42_500, 50_000),
        resistance(ON[3].1, 36_000, 42_000),
        Row::typical("ton", Time::from_ns(15)),
        Row::typical("toff", Time::from_ns(75)),
    ],
};

/// Toshiba's SSM3J372R. Its pins are those of section 3.
pub static SSM3J372R: Description = Description {
    names: &[("SSM3J372R", "SOT-23F")],
    pins: &["GATE", "SOURCE", "DRAIN"],
    supply: None,
    outputs: &[],
    contents: None,
    documents: &[Document::new(
        "SSM3J372R",
        "8.0",
        "SSM3J372R silicon P-channel MOSFET, datasheet",
        "https://toshiba.semicon-storage.com/info/docget.jsp?did=59199&prodName=SSM3J372R",
    )],
    symbols: &[
        (
            "RDS(ON)(-1.8V)",
            "Resistance from drain to source with the gate at -1.8 V from the source",
        ),
        (
            "RDS(ON)(-2.5V)",
            "Resistance from drain to source with the gate at -2.5 V from the source",
        ),
        (
            "RDS(ON)(-4.5V)",
            "Resistance from drain to source with the gate at -4.5 V from the source",
        ),
        ("RDS(ON)(-10V)", "Resistance from drain to source with the gate at -10 V from the source"),
        ("ton", "Time to switch on"),
        ("toff", "Time to switch off"),
    ],
    columns: &[Column {
        from: Voltage::from_uv(0),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, _| {
            let pins = Pins { gate: pin("GATE"), source: pin("SOURCE"), drain: pin("DRAIN") };
            add(sim, pins, parameters);
            None
        },
    }],
};

/// Put an SSM3J372R on the board, with `parameters`, which are of
/// [`PARAMETERS`].
pub fn add(sim: &mut Builder, pins: Pins, parameters: &Parameters) {
    let Pins { gate, source, drain } = pins;
    // The drain is only ever connected to the source, so its other rail is a
    // net of its own that nothing uses.
    let unused = sim.net_add("SSM3J372R without a ground");
    let component = sim.component();
    sim.rails_set(component, Rails { vcc: source, gnd: unused });
    let now = sim.now();
    let mut reaches = |below: Voltage| sim.nets_mut().crossing_add(source, gate, below, now);
    let gate = Gate {
        beyond_below: reaches(TOO_FAR_BELOW),
        within_above: reaches(ABOVE_MOST),
        off: reaches(OFF),
        on: ON.map(|(below, _)| reaches(below)),
    };
    let (ton, toff) = (parameters.time("ton", sim), parameters.time("toff", sim));
    let drains = ON.map(|(_, symbol)| {
        let high = parameters.resistance(symbol, sim).as_ohms();
        // The drain current of section 4.
        let electrical = Electrical { high, max_source: 6.0, ..Electrical::PLACEHOLDER };
        Out::delayed(sim, drain, ton, electrical)
    });
    sim.spawn(move |cx| {
        let mut drains = drains.clone();
        async move {
            loop {
                let state = gate.state(cx);
                for (index, drain) in drains.iter_mut().enumerate() {
                    match state {
                        State::On(through) if index == through => {
                            drain.drive_after(Drive::High, ton);
                        }
                        State::Unknown if index == 0 => drain.drive_after(Drive::Unknown, ton),
                        State::Off => drain.drive_after(Drive::HighZ, toff),
                        _ => drain.drive_after(Drive::HighZ, ton),
                    }
                }
                cx.changed(source).await;
            }
        }
    });
}

/// Comparators of how far the gate is below the source.
#[derive(Clone, Copy)]
struct Gate {
    /// High while it is further below than it may be.
    beyond_below: InputId,
    /// Low while it is further above than it may be.
    within_above: InputId,
    off: InputId,
    on: [InputId; 4],
}

/// What the gate has the transistor do.
#[derive(Clone, Copy)]
enum State {
    /// On, through the resistance at this place of [`ON`].
    On(usize),
    Off,
    Unknown,
}

impl Gate {
    fn state(&self, cx: TaskCx) -> State {
        let [beyond_below, within_above, off] = [self.beyond_below, self.within_above, self.off]
            .map(|input| cx.nets(|nets| nets.reading(input)));
        if beyond_below == Level::High || within_above == Level::Low {
            let what = "a voltage between gate and source beyond its maximum rating";
            cx.fault(ComponentFault::Unmodelled { what });
        }
        let reached = |input: &InputId| cx.nets(|nets| nets.reading(*input)) == Level::High;
        match self.on.iter().rposition(reached) {
            Some(through) => State::On(through),
            None if off == Level::Low => State::Off,
            None => State::Unknown,
        }
    }
}

#[cfg(test)]
mod tests;
