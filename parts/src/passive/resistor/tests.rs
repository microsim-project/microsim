//! A resistor follows Ohm's law, which no datasheet of its own gives.

use microsim_core::sim::net::{Drive, Electrical, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault};
use microsim_logic::In;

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
fn resistor(sim: &mut Sim, rails: Rails, ends: [NetId; 2], ohms: u64) {
    let mut r1 = sim.build_component("R1", Some("resistor")).on(rails);
    add(&mut r1, ends, Resistance::from_ohms(ohms));
}

/// Drive `net` low through `ohms`, from a part of its own on `rails`.
fn low_through(sim: &mut Sim, rails: Rails, net: NetId, ohms: f64) {
    let mut part = sim.build_component("U1", None).on(rails);
    let driver = part.add_driver(net, Electrical { low: ohms, ..Electrical::PLACEHOLDER });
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
    resistor(&mut sim, rails, [rails.vcc, net], 10_000);
    assert_eq!(sim.voltage(net, rails.gnd), Some(5.0));
    low_through(&mut sim, rails, net, 2_500.0);
    assert!(near(sim.voltage(net, rails.gnd), 5.0 * 2_500.0 / 12_500.0));
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
}

#[test]
fn a_resistor_to_gnd_pulls_its_other_end_down_through_its_resistance() {
    let (mut sim, rails, net) = bench();
    resistor(&mut sim, rails, [net, rails.gnd], 10_000);
    assert_eq!(sim.voltage(net, rails.gnd), Some(0.0));
    let mut part = sim.build_component("U1", None).on(rails);
    let driver = part.add_driver(net, Electrical { high: 40_000.0, ..Electrical::PLACEHOLDER });
    part.drive(driver, Drive::High);
    assert!(near(sim.voltage(net, rails.gnd), 5.0 * 10_000.0 / 50_000.0));
}

/// A resistor across the rails, or with both ends on one net, connects
/// nothing that was not connected, and pulls nothing.
#[test]
fn a_resistor_across_the_rails_or_on_one_net_changes_no_voltage() {
    let (mut sim, rails, net) = bench();
    resistor(&mut sim, rails, [rails.vcc, rails.gnd], 1_000);
    resistor(&mut sim, rails, [rails.gnd, rails.vcc], 1_000);
    resistor(&mut sim, rails, [net, net], 1_000);
    assert_eq!(sim.voltage(rails.vcc, rails.gnd), Some(5.0));
    assert_eq!(sim.voltage(net, rails.gnd), None, "nothing drives NET");
    assert_eq!(sim.nets().driver_count(net), 0);
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
}

/// Have U2 read `net`, and give the fault that stops the run.
fn fault_of_reading(mut sim: Sim, net: NetId) -> Fault {
    let mut u2 = sim.build_component("U2", None);
    let input = In::new(&u2, net);
    u2.spawn(move |_| async move {
        input.sample();
    });
    sim.run_until(Time::from_us(1)).expect_err("the run goes on")
}

/// The voltages of a network of resistors between nets that are not rails
/// take solving it, which is not modelled, so reading one stops the run.
#[test]
fn reading_a_net_with_a_resistor_to_another_that_is_no_rail_stops_the_run() {
    let (mut sim, rails, net) = bench();
    let other = sim.add_net("OTHER");
    resistor(&mut sim, rails, [net, other], 1_000);
    assert_eq!(sim.run_until(Time::from_ns(1)), Ok(Stop::Deadline), "nobody reads it");
    assert_unsolved(&fault_of_reading(sim, net));
}

/// Without rails, nothing says which end of a resistor is a rail.
#[test]
fn reading_a_net_with_a_resistor_without_rails_stops_the_run() {
    let (mut sim, rails, net) = bench();
    let mut r1 = sim.build_component("R1", Some("resistor"));
    add(&mut r1, [rails.vcc, net], Resistance::from_ohms(1_000));
    assert_unsolved(&fault_of_reading(sim, net));
}

/// `fault` is that NET depends on R1.
fn assert_unsolved(fault: &Fault) {
    let Fault::Component { fault: ComponentFault::Unsolved { net, parts, .. }, .. } = fault else {
        panic!("{fault}");
    };
    assert_eq!((&net[..], &parts[0].reference[..], parts.len()), ("NET", "R1", 1));
}

#[test]
#[should_panic(expected = "a resistor of 0 Ω")]
fn a_resistor_without_resistance_is_refused() {
    let (mut sim, rails, net) = bench();
    resistor(&mut sim, rails, [rails.vcc, net], 0);
}
