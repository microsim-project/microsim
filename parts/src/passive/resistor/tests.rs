//! A resistor follows Ohm's law, which no datasheet of its own gives.

use microsim_core::sim::net::{Drive, NetId, Rails, Resistances};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{ComponentFault, Fault};

use super::add;

/// A simulation with rails 5 V apart, and a net.
fn bench() -> (Sim, Rails, NetId) {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    sim.add_source(rails.vcc, rails.gnd, 5.0);
    let net = sim.add_net("NET");
    (sim, rails, net)
}

/// Put a resistor of `ohms` between `ends`, as R1 on `rails`.
fn resistor(sim: &mut Sim, rails: Rails, ends: [NetId; 2], ohms: f64) {
    add(&mut sim.build_component("R1", Some("resistor")).on(rails), ends, ohms);
}

/// Drive `net` low through `ohms`, from a part of its own on `rails`.
fn low_through(sim: &mut Sim, rails: Rails, net: NetId, ohms: f64) {
    let mut part = sim.build_component("U1", None).on(rails);
    let driver = part.add_driver(net, Resistances { low: ohms, ..Resistances::PLACEHOLDER });
    part.drive(driver, Drive::Low);
}

/// Whether `volts` is `expected` but for rounding.
fn near(volts: Option<f64>, expected: f64) -> bool {
    volts.is_some_and(|volts| (volts - expected).abs() < 1e-12)
}

/// A resistor to VCC holds its other end at VCC's voltage, and an output
/// that drives that end low against it forms a divider with it.
#[test]
fn a_resistor_to_vcc_pulls_its_other_end_up_through_its_resistance() {
    let (mut sim, rails, net) = bench();
    resistor(&mut sim, rails, [rails.vcc, net], 10_000.0);
    assert_eq!(sim.voltage(net, rails.gnd), Some(5.0));
    low_through(&mut sim, rails, net, 2_500.0);
    assert!(near(sim.voltage(net, rails.gnd), 5.0 * 2_500.0 / 12_500.0));
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
}

#[test]
fn a_resistor_to_gnd_pulls_its_other_end_down_through_its_resistance() {
    let (mut sim, rails, net) = bench();
    resistor(&mut sim, rails, [net, rails.gnd], 10_000.0);
    assert_eq!(sim.voltage(net, rails.gnd), Some(0.0));
    let mut part = sim.build_component("U1", None).on(rails);
    let driver = part.add_driver(net, Resistances { high: 40_000.0, ..Resistances::PLACEHOLDER });
    part.drive(driver, Drive::High);
    assert!(near(sim.voltage(net, rails.gnd), 5.0 * 10_000.0 / 50_000.0));
}

/// A resistor across the rails, or with both ends on one net, connects
/// nothing that was not connected, and pulls nothing.
#[test]
fn a_resistor_across_the_rails_or_on_one_net_changes_no_voltage() {
    let (mut sim, rails, net) = bench();
    resistor(&mut sim, rails, [rails.vcc, rails.gnd], 1_000.0);
    resistor(&mut sim, rails, [rails.gnd, rails.vcc], 1_000.0);
    resistor(&mut sim, rails, [net, net], 1_000.0);
    assert_eq!(sim.voltage(rails.vcc, rails.gnd), Some(5.0));
    assert_eq!(sim.voltage(net, rails.gnd), None, "nothing drives NET");
    assert_eq!(sim.nets().driver_count(net), 0);
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
}

/// The voltages of a network of resistors between nets that are not rails
/// take solving it, which is not modelled, so the run stops.
#[test]
fn a_resistor_between_two_nets_that_are_not_its_rails_stops_the_run() {
    let (mut sim, rails, net) = bench();
    let other = sim.add_net("OTHER");
    resistor(&mut sim, rails, [net, other], 1_000.0);
    let Err(Fault::Component { component, fault }) = sim.run_until(Time::from_us(1)) else {
        panic!("the run goes on");
    };
    assert_eq!(component.reference, "R1");
    let what = "a resistor between two nets that are neither of its rails";
    assert_eq!(fault, ComponentFault::Unmodelled { what });
}

/// Without rails, nothing says which end of a resistor is a rail.
#[test]
fn a_resistor_on_a_component_without_rails_stops_the_run() {
    let (mut sim, rails, net) = bench();
    add(&mut sim.build_component("R1", Some("resistor")), [rails.vcc, net], 1_000.0);
    let what = "a resistor on a component without rails";
    assert!(matches!(
        sim.run_until(Time::from_us(1)),
        Err(Fault::Component { fault: ComponentFault::Unmodelled { what: got }, .. }) if got == what
    ));
}

#[test]
#[should_panic(expected = "a resistor of 0 Ω")]
fn a_resistor_without_resistance_is_refused() {
    let (mut sim, rails, net) = bench();
    resistor(&mut sim, rails, [rails.vcc, net], 0.0);
}
