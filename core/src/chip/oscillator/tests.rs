//! Crystal circuits as boards have them, and boards that get them wrong.

use super::*;
use crate::finding::FindingKind;
use crate::sim::Sim;
use crate::sim::net::{Drive, Electrical, Rails, Threshold, Thresholds};
use crate::units::Frequency;

const PF_15: Capacitance = Capacitance::from_pf(15);
const OHMS_1K: Resistance = Resistance::from_ohms(1_000);
const MOHM_1: Resistance = Resistance::from_ohms(1_000_000);

/// The ABM8-272-T3, by RP2040 datasheet table 258.
const CRYSTAL: Crystal = Crystal {
    load: Some(Capacitance::from_pf(10)),
    series_resistance: Some(Resistance::from_ohms(50)),
    shunt: Some(Capacitance::from_pf(3)),
    ..Crystal::new(Frequency::from_mhz(12))
};

/// A board with a supply, and the nets of an oscillator.
struct Bench {
    sim: Sim,
    rails: Rails,
    pins: Pins,
    /// A net that is on neither pin.
    other: NetId,
}

impl Bench {
    fn new() -> Bench {
        let mut sim = Sim::new();
        let rails = sim.add_supply("VCC", "GND", 3.3);
        let [input, output, other] = ["XIN", "XOUT", "OTHER"].map(|name| sim.add_net(name));
        Bench { sim, rails, pins: Pins { input, output, ground: rails.gnd }, other }
    }

    fn place(&mut self, reference: &str, element: Element) -> ComponentId {
        let mut component = self.sim.build_component(reference, None).on(self.rails);
        component.add_element(element);
        component.component()
    }

    fn crystal(&mut self, reference: &str, ends: [NetId; 2]) -> ComponentId {
        self.place(reference, Element::Crystal { ends, crystal: CRYSTAL })
    }

    fn capacitor(&mut self, reference: &str, ends: [NetId; 2]) -> ComponentId {
        self.place(reference, Element::Capacitor { ends, capacitance: PF_15 })
    }

    fn resistor(&mut self, reference: &str, ends: [NetId; 2], ohms: Resistance) -> ComponentId {
        self.place(reference, Element::Resistor { ends, resistance: ohms })
    }

    fn circuit(&self) -> Result<Option<CrystalCircuit>, Unrecognised> {
        crystal_circuit(self.sim.nets(), self.pins)
    }

    /// The part that does not belong and why, by its reference.
    fn refusal(&self) -> (&str, Why) {
        let Unrecognised { component, why } = self.circuit().expect_err("it is recognised");
        (&self.sim.component(component).reference, why)
    }
}

#[test]
fn a_crystal_between_the_pins_is_found_either_way_round() {
    for swap in [false, true] {
        let mut bench = Bench::new();
        let Pins { input, output, .. } = bench.pins;
        let y1 = bench.crystal("Y1", if swap { [output, input] } else { [input, output] });
        let alone = CrystalCircuit {
            crystal: CRYSTAL,
            component: y1,
            input_capacitance: None,
            output_capacitance: None,
            series_resistance: None,
            feedback_resistance: None,
        };
        assert_eq!(bench.circuit(), Ok(Some(alone)));
    }
}

/// DS6120 rev 15 figure 18: CL1 and CL2 go from the resonator's ends to
/// ground, and RF is across it.
#[test]
fn the_load_capacitors_and_the_feedback_resistor_are_part_of_the_circuit() {
    let mut bench = Bench::new();
    let Pins { input, output, ground } = bench.pins;
    bench.capacitor("C1", [input, ground]);
    bench.capacitor("C2", [ground, output]);
    bench.capacitor("C3", [output, ground]);
    bench.resistor("R1", [output, input], MOHM_1);
    bench.crystal("Y1", [input, output]);
    let circuit = bench.circuit().unwrap().unwrap();
    assert_eq!(circuit.input_capacitance, Some(PF_15));
    assert_eq!(circuit.output_capacitance, Some(Capacitance::from_pf(30)), "C2 beside C3");
    assert_eq!(circuit.feedback_resistance, Some(MOHM_1));
    assert_eq!(circuit.series_resistance, None);
}

/// RP2040 datasheet section 2.16.1.1 has a "damping resistor" with the
/// crystal. The capacitor is on the crystal's side of it.
#[test]
fn a_resistor_in_series_with_the_output_is_part_of_the_circuit() {
    for feedback_at_the_crystal in [false, true] {
        let mut bench = Bench::new();
        let (Pins { input, output, ground }, far) = (bench.pins, bench.other);
        bench.crystal("Y1", [input, far]);
        bench.resistor("R1", [output, far], OHMS_1K);
        bench.capacitor("C1", [input, ground]);
        bench.capacitor("C2", [far, ground]);
        bench.resistor("R2", [input, if feedback_at_the_crystal { far } else { output }], MOHM_1);
        let circuit = bench.circuit().unwrap().unwrap();
        assert_eq!(circuit.series_resistance, Some(OHMS_1K));
        assert_eq!(circuit.feedback_resistance, Some(MOHM_1));
        assert_eq!(circuit.output_capacitance, Some(PF_15));
    }
}

#[test]
fn pins_without_a_crystal_have_no_circuit() {
    let mut bench = Bench::new();
    assert_eq!(bench.circuit(), Ok(None));
    bench.capacitor("C1", [bench.pins.input, bench.pins.ground]);
    bench.crystal("Y1", [bench.other, bench.pins.ground]);
    assert_eq!(bench.circuit(), Ok(None), "Y1 is on neither pin");
}

#[test]
fn a_crystal_that_does_not_join_the_pins_is_refused() {
    let Bench { pins, rails, other, .. } = Bench::new();
    let Pins { input, output, ground } = pins;
    for ends in [
        [input, other],
        [other, output],
        [input, ground],
        [input, rails.vcc],
        [output, ground],
        [input, input],
    ] {
        let mut bench = Bench::new();
        bench.crystal("Y1", ends);
        assert_eq!(bench.refusal(), ("Y1", Why::CrystalElsewhere), "{ends:?}");
    }
}

/// A pull-down on the output is no resistor in series with a crystal to
/// ground, and a feedback resistor is none with one that is shorted.
#[test]
fn a_resistor_on_the_output_does_not_make_a_misplaced_crystal_right() {
    let Bench { pins: Pins { input, output, ground }, rails, .. } = Bench::new();
    for far in [ground, rails.vcc, input] {
        let mut bench = Bench::new();
        bench.crystal("Y1", [input, far]);
        bench.resistor("R1", [output, far], OHMS_1K);
        assert_eq!(bench.refusal(), ("Y1", Why::CrystalElsewhere), "{far:?}");
    }
}

#[test]
fn a_second_crystal_is_refused() {
    let Bench { pins: Pins { input, output, ground }, .. } = Bench::new();
    for ends in [[input, output], [input, ground], [output, ground]] {
        let mut bench = Bench::new();
        bench.crystal("Y1", [input, output]);
        bench.crystal("Y2", ends);
        assert_eq!(bench.refusal(), ("Y2", Why::SecondCrystal), "{ends:?}");
    }
}

#[test]
fn a_part_that_does_not_belong_is_named() {
    let Bench { pins: Pins { input, output, ground }, rails, other, .. } = Bench::new();
    let refused = |place: &dyn Fn(&mut Bench) -> ComponentId| {
        let mut bench = Bench::new();
        bench.crystal("Y1", [input, output]);
        place(&mut bench);
        assert_eq!(bench.refusal(), ("X1", Why::Element));
    };
    refused(&|bench| bench.capacitor("X1", [input, output]));
    refused(&|bench| bench.capacitor("X1", [input, rails.vcc]));
    refused(&|bench| bench.capacitor("X1", [output, other]));
    refused(&|bench| bench.resistor("X1", [input, other], OHMS_1K));
    refused(&|bench| bench.resistor("X1", [output, ground], OHMS_1K));
    refused(&|bench| {
        bench.resistor("R1", [input, output], MOHM_1);
        bench.resistor("X1", [input, output], MOHM_1)
    });
}

/// With a resistor in series, a capacitor belongs at the crystal, not at the
/// output.
#[test]
fn a_capacitor_on_the_wrong_side_of_the_series_resistor_is_named() {
    let mut bench = Bench::new();
    let (Pins { input, output, ground }, far) = (bench.pins, bench.other);
    bench.crystal("Y1", [input, far]);
    bench.resistor("R1", [output, far], OHMS_1K);
    bench.capacitor("C2", [output, ground]);
    assert_eq!(bench.refusal(), ("C2", Why::Element));
}

#[test]
fn a_part_that_drives_a_net_of_the_circuit_is_named_and_one_that_listens_is_not() {
    for drive in [Drive::Low, Drive::PullUp, Drive::Unknown, Drive::HighZ] {
        let mut bench = Bench::new();
        bench.crystal("Y1", [bench.pins.input, bench.pins.output]);
        let mut u2 = bench.sim.build_component("U2", None).on(bench.rails);
        let driver = u2.add_driver(bench.pins.input, Electrical::PLACEHOLDER);
        u2.drive(driver, drive);
        match drive {
            Drive::HighZ => assert!(matches!(bench.circuit(), Ok(Some(_)))),
            _ => assert_eq!(bench.refusal(), ("U2", Why::Driven), "{drive:?}"),
        }
    }
}

/// Each end of the crystal needs a capacitor of its own. A series resistor puts
/// the one at the output on a net of the board's, and the finding is on the
/// pin.
#[test]
fn an_end_of_the_crystal_without_a_capacitor_is_a_finding_on_its_pin() {
    for (at_input, at_output) in [(true, true), (true, false), (false, true), (false, false)] {
        for series in [false, true] {
            let mut bench = Bench::new();
            let Pins { input, output, ground } = bench.pins;
            let far = if series { bench.other } else { output };
            bench.crystal("Y1", [input, far]);
            if series {
                bench.resistor("R1", [far, output], OHMS_1K);
            }
            for (placed, end) in [(at_input, input), (at_output, far)] {
                if placed {
                    bench.capacitor("C", [end, ground]);
                }
            }
            let circuit = bench.circuit().unwrap().unwrap();
            let missing = circuit.missing_capacitors(bench.pins, Time::ZERO, "XOSC");
            let expected = [(at_input, input), (at_output, output)]
                .into_iter()
                .filter(|(placed, _)| !placed)
                .map(|(_, pin)| Finding::load_capacitor(pin, Time::ZERO, "XOSC"));
            assert!(missing.eq(expected), "{at_input} {at_output} {series}");
        }
    }
}

#[test]
fn a_crystal_added_with_its_capacitors_is_a_whole_circuit() {
    let mut bench = Bench::new();
    let mut y1 = bench.sim.build_component("Y1", None);
    add_crystal(&mut y1, bench.pins, CRYSTAL, PF_15);
    let circuit = bench.circuit().unwrap().unwrap();
    assert_eq!(circuit.crystal, CRYSTAL);
    assert_eq!(circuit.input_capacitance, Some(PF_15));
    assert_eq!(circuit.output_capacitance, Some(PF_15));
}

/// A pin that reads low below 1 V and high from 2.3 V, with a clock on it that
/// swings to the supply of X1.
#[test]
fn a_clock_is_found_by_the_pin_that_reads_it() {
    let square = Square::new(Frequency::from_mhz(8), Time::ZERO);
    for (volts, clear) in [(3.3, true), (1.8, false)] {
        let mut bench = Bench::new();
        let net = bench.pins.input;
        let thresholds = Thresholds { low: Threshold::volts(1.0), high: Threshold::volts(2.3) }
            .always()
            .to_vec();
        let input = bench.sim.nets_mut().add_input(net, bench.rails, thresholds, Time::ZERO);
        assert_eq!(external_clock(bench.sim.nets(), input), None);

        let vcc = bench.sim.add_net("VX");
        let rails = Rails { vcc, gnd: bench.rails.gnd };
        bench.sim.add_source(vcc, rails.gnd, volts);
        let mut x1 = bench.sim.build_component("X1", None).on(rails);
        let driver = x1.add_driver(net, Electrical::PLACEHOLDER);
        bench.sim.drive(driver, Drive::High);
        assert_eq!(external_clock(bench.sim.nets(), input), None, "a level is no clock");

        bench.sim.drive(driver, Drive::Clock(square));
        let found = external_clock(bench.sim.nets(), input).unwrap();
        assert_eq!(found.clock, square);
        let finding = found.check_levels(net, Time::ZERO, "XTAL1").map(|finding| finding.kind);
        assert_eq!(finding, (!clear).then_some(FindingKind::UnknownInput), "{volts} V");
    }
}

#[test]
fn each_reason_a_part_does_not_belong_says_what_the_part_is() {
    let shown = [Why::CrystalElsewhere, Why::SecondCrystal, Why::Element, Why::Driven]
        .map(|why| (why.to_string(), why.what()));
    assert_eq!(
        shown.clone().map(|(text, _)| text),
        [
            "a crystal that does not join the oscillator's pins",
            "a second crystal on the oscillator's pins",
            "a part that a crystal's circuit does not have there",
            "a driver on a net of a crystal's circuit",
        ]
    );
    assert!(shown.iter().all(|(text, what)| text == what));
}
