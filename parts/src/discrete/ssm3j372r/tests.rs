//! Tests of the SSM3J372R. They cite Toshiba's datasheet, revision 8.0 of
//! 2026-10-23.

use microsim_core::chip::Wiring;
use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Element, Level, NetId, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{PARAMETERS, Pins, SSM3J372R, add};
use crate::blueprint::blueprint;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// A transistor with its source at 12 V and its gate held `below` it, that has
/// a load from its drain to ground.
struct Bench {
    sim: Sim,
    gate: SourceId,
    drain: NetId,
    ground: NetId,
}

impl Bench {
    fn new(below: f64, load: Resistance, param: Param) -> Bench {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VDD", "GND", 12.0);
        let [gate, drain] = ["GATE", "DRAIN"].map(|name| sim.net_add(name));
        let source = sim.source_add(rails.vcc, gate, below);
        let ends = [drain, rails.gnd];
        sim.component_build("R1", None).element_add(Element::Resistor { ends, resistance: load });
        let pins = Pins { gate, source: rails.vcc, drain };
        let parameters = Parameters::new(PARAMETERS).params(param);
        add(&mut sim.component_build("Q1", None), pins, &parameters);
        Bench { sim, gate: source, drain, ground: rails.gnd }
    }

    /// With a load of 1 kΩ, as is typical.
    fn typical(below: f64) -> Bench {
        Bench::new(below, Resistance::from_ohms(1_000), Param::Typical)
    }

    fn run(&mut self, span: Time) {
        self.sim.run_until(self.sim.now() + span).unwrap();
    }

    fn level(&self) -> Level {
        self.sim.nets().level(self.drain)
    }
}

/// Section 6.1: Vth is from -0.5 V to -1.2 V, and -1.8 V is the least VGS with
/// an RDS(ON).
#[test]
fn the_gate_turns_it_on_from_1_8_v_below_the_source_and_off_within_0_5_v() {
    for (below, level) in [
        (12.0, Level::High),
        (5.0, Level::High),
        (1.8, Level::High),
        (1.7, Level::Unknown),
        (0.5, Level::Unknown),
        (0.4, Level::Low),
        (0.0, Level::Low),
        (-6.0, Level::Low),
    ] {
        let mut bench = Bench::typical(below);
        bench.run(ns(100));
        assert_eq!(bench.level(), level, "{below} V");
    }
}

/// Section 6.1, with a load of 6 Ω.
#[test]
fn its_resistance_is_that_for_the_voltage_at_its_gate() {
    for (below, typical, maximum) in [
        (1.8, 0.0765, 0.144),
        (2.4, 0.0765, 0.144),
        (2.5, 0.0575, 0.072),
        (4.5, 0.0425, 0.050),
        (10.0, 0.036, 0.042),
    ] {
        for (param, ohms) in [(Param::Typical, typical), (Param::Maximum, maximum)] {
            let mut bench = Bench::new(below, Resistance::from_ohms(6), param);
            bench.run(ns(100));
            let volts = bench.sim.voltage(bench.drain, bench.ground).unwrap();
            assert!((volts - 12.0 * 6.0 / (6.0 + ohms)).abs() < 1e-6, "{below} V: {volts}");
        }
    }
}

/// Section 6.2: ton is typically 15 ns, and toff 75 ns.
#[test]
fn it_turns_on_after_15_ns_and_off_after_75_ns() {
    let mut bench = Bench::typical(0.0);
    bench.run(ns(1_000));
    bench.sim.source_set(bench.gate, 4.5);
    bench.run(ns(1_000));
    bench.sim.source_set(bench.gate, 0.0);
    bench.run(ns(1_000));
    let history = bench.sim.nets().history(bench.drain);
    let last = &history[history.len() - 2..];
    assert_eq!(last, [(ns(1_015), Level::High), (ns(2_075), Level::Low)]);
}

/// Section 4: ID is at most 6.0 A.
#[test]
fn more_than_6_a_is_a_finding() {
    for (milliohms, findings) in [(2_100, vec![]), (1_900, vec![FindingKind::Overcurrent])] {
        let load = Resistance::from_uohms(milliohms * 1_000);
        let mut bench = Bench::new(10.0, load, Param::Typical);
        bench.sim.allow(FindingKind::Overcurrent);
        bench.run(ns(100));
        let found: Vec<_> = bench.sim.findings().iter().map(|finding| finding.kind).collect();
        assert_eq!(found, findings, "{milliohms} mΩ");
    }
}

/// Section 4: VGSS is -12 V and 6 V.
#[test]
fn a_gate_beyond_its_maximum_rating_stops_the_run() {
    for below in [12.1, -6.1] {
        let mut bench = Bench::typical(below);
        let fault = bench.sim.run_until(ns(100)).unwrap_err();
        let Fault::Component { fault: ComponentFault::Unmodelled { what }, .. } = fault else {
            panic!("{fault}");
        };
        assert_eq!(what, "a voltage between gate and source beyond its maximum rating");
    }
}

#[test]
fn a_gate_that_nothing_drives_leaves_the_drain_at_a_level_nobody_knows() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VDD", "GND", 5.0);
    let [gate, drain] = ["GATE", "DRAIN"].map(|name| sim.net_add(name));
    let pins = Pins { gate, source: rails.vcc, drain };
    add(&mut sim.component_build("Q1", None), pins, &Parameters::new(PARAMETERS));
    sim.run_until(ns(100)).unwrap();
    assert_eq!(sim.nets().level(drain), Level::Unknown);
}

/// Section 3: 1 is the gate, 2 the source and 3 the drain.
#[test]
fn its_pins_are_those_of_its_package() {
    let pin = |name| SSM3J372R.numbers(name).collect::<Vec<_>>();
    assert_eq!(["GATE", "SOURCE", "DRAIN"].map(pin), [[1], [2], [3]]);
}

/// How the SSM3J372R is wired with its gate on GND, its source on VDD and its
/// drain on a net of its own.
fn wired(sim: &mut Sim, volts: f64) -> Wiring {
    let rails = sim.supply_add("VDD", "GND", volts);
    let pads = [("GATE", rails.gnd), ("SOURCE", rails.vcc), ("DRAIN", sim.net_add("DRAIN"))];
    Wiring { pads: pads.map(|(pin, net)| (pin.to_owned(), net)).into(), ..Wiring::default() }
}

/// A transistor is not powered, so a source at 0 V is no finding. It is off
/// then, as Vth is 0.5 V at least (section 6.1).
#[test]
fn a_source_without_power_is_no_finding() {
    for (volts, level) in [(5.0, Level::High), (0.0, Level::Floating)] {
        let mut sim = Sim::new();
        let wiring = wired(&mut sim, volts);
        let drain = wiring.pads["DRAIN"];
        blueprint(&SSM3J372R, "SSM3J372R").build("Q1", wiring, &[], &mut sim).unwrap();
        sim.run_until(ns(100)).unwrap();
        assert_eq!(sim.nets().level(drain), level, "{volts} V");
        assert!(sim.findings().is_empty());
    }
}

#[test]
fn a_supply_pin_is_refused() {
    let mut sim = Sim::new();
    let mut wiring = wired(&mut sim, 5.0);
    wiring.supplies.insert("2".to_owned(), wiring.pads["SOURCE"]);
    let built = blueprint(&SSM3J372R, "SSM3J372R").build("Q1", wiring, &[], &mut sim);
    assert_eq!(built.unwrap_err().to_string(), "cannot build Q1: it has no supply pin 2");
}
