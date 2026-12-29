use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Sim, Stop, Time};

use super::gate;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// A net with a stimulus driver of the bench's on it.
fn source(bench: &mut Builder, name: &str) -> (NetId, DriverId) {
    let net = bench.net_add(name);
    (net, bench.driver_add(net, Electrical::PLACEHOLDER))
}

/// An inverter from `input` to a new net `name`, with a delay.
fn inverter(chip: &mut Builder, input: NetId, name: &str, delay: Time) -> NetId {
    let output = chip.net_add(name);
    let (input, output_pin) =
        (In::new(chip, input), Out::delayed(chip, output, delay, Electrical::PLACEHOLDER));
    gate(chip, [input], output_pin, |[a]| !a);
    output
}

/// A gate's output follows its inputs after the gate's delay.
///
/// Until its input is driven, the output is unknown.
#[test]
fn a_gate_follows_its_inputs_after_its_delay() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let (a, stimulus) = source(&mut sim.component_build("bench", None).on(rails), "A");
    let y = inverter(&mut sim.build(u1), a, "Y", ns(10));
    sim.driver_schedule(stimulus, Drive::Low, ns(50));
    sim.driver_schedule(stimulus, Drive::High, ns(200));
    assert_eq!(sim.run_until(ns(500)), Ok(Stop::Deadline));
    assert_eq!(
        sim.nets().history(y),
        [
            (Time::ZERO, Level::Floating),
            (ns(10), Level::Unknown), // its input floats until 50 ns
            (ns(60), Level::High),
            (ns(210), Level::Low),
        ]
    );
}

/// An unknown level passes through a chain of gates, and the change that
/// follows ripples through.
///
/// Until its input is known, a chain of gates drives a level nobody knows from
/// end to end. Then the change ripples through, with the delays added up.
#[test]
fn an_unknown_level_passes_through_a_chain_of_gates() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let (a, stimulus) = source(&mut sim.component_build("bench", None).on(rails), "A");
    let mut chip = sim.build(u1);
    let b = inverter(&mut chip, a, "B", ns(5));
    let c = inverter(&mut chip, b, "C", ns(7));
    let d = inverter(&mut chip, c, "D", ns(3));
    sim.driver_schedule(stimulus, Drive::High, ns(100));
    assert_eq!(sim.run_until(ns(500)), Ok(Stop::Deadline));
    assert_eq!(
        sim.nets().history(d),
        [
            // Each gate's input floats at first, even where another gate
            // will drive it, so the last gate is unknown after its own
            // delay.
            (Time::ZERO, Level::Floating),
            (ns(3), Level::Unknown),
            (ns(115), Level::Low),
        ]
    );
    assert!(sim.findings().is_empty());
}
