//! A resistor follows Ohm's law, which no datasheet of its own gives.

use microsim_core::Fault;
use microsim_core::param::{Limits, Values};
use microsim_core::pin::In;
use microsim_core::sim::net::{Drive, Electrical, NetId, Rails, Threshold, Thresholds};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Resistance;

use super::{Resistor, add};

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

/// Whether an input of U2 on `rails`, with the thresholds of CMOS, reads `net`
/// as high, or the fault that stops the run.
fn reads_high(sim: &mut Sim, rails: Rails, net: NetId) -> Result<bool, Fault> {
    let mut u2 = sim.build_component("U2", None).on(rails);
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) };
    let input = In::new(&u2, net).thresholds(cmos);
    let read = u2.spawn(move |_| async move { input.is_high() });
    sim.run_until(sim.now() + Time::from_us(1))?;
    Ok(sim.take_result(&read).expect("it reads at once"))
}

/// An input behind a series resistor draws no current, so it is at the voltage
/// of the output.
#[test]
fn an_input_behind_a_series_resistor_reads_the_output_before_it() {
    let (mut sim, rails, net) = bench();
    let far = sim.add_net("FAR");
    resistor(&mut sim, rails, [net, far], 330);
    for (drive, volts) in [(Drive::High, 5.0), (Drive::Low, 0.0)] {
        let mut u1 = sim.build_component("U1", None).on(rails);
        let driver = u1.add_driver(net, Electrical::PLACEHOLDER);
        u1.drive(driver, drive);
        assert_eq!(sim.voltage(far, rails.gnd), Some(volts));
        assert_eq!(reads_high(&mut sim, rails, far), Ok(drive == Drive::High));
        sim.drive(driver, Drive::HighZ);
    }
}

/// A 5 V output reaches a 3.3 V input through 10 kΩ, with 20 kΩ from there to
/// GND: 5 V × 20 / (20 + 10 + 0.025) is 3.33 V.
#[test]
fn two_resistors_divide_a_signal_down() {
    let (mut sim, rails, net) = bench();
    let lower = Rails { vcc: sim.add_net("3V3"), gnd: rails.gnd };
    sim.add_source(lower.vcc, lower.gnd, 3.3);
    let divided = sim.add_net("DIVIDED");
    resistor(&mut sim, rails, [net, divided], 10_000);
    resistor(&mut sim, rails, [divided, rails.gnd], 20_000);
    let mut u1 = sim.build_component("U1", None).on(rails);
    let driver = u1.add_driver(net, Electrical { high: 25.0, ..Electrical::PLACEHOLDER });
    u1.drive(driver, Drive::High);
    assert!(near(sim.voltage(divided, rails.gnd), 5.0 * 20_000.0 / 30_025.0));
    assert_eq!(reads_high(&mut sim, lower, divided), Ok(true));
}

/// Without rails, nothing says which end of a resistor is a supply, but the
/// nets do.
#[test]
fn a_resistor_without_rails_pulls_to_a_supply_it_is_on() {
    let (mut sim, rails, net) = bench();
    let mut r1 = sim.build_component("R1", Some("resistor"));
    add(&mut r1, [rails.vcc, net], Resistance::from_ohms(1_000));
    assert_eq!(sim.voltage(net, rails.gnd), Some(5.0));
    assert_eq!(reads_high(&mut sim, rails, net), Ok(true));
}

#[test]
#[should_panic(expected = "a resistor of 0 Ω")]
fn a_resistor_without_resistance_is_refused() {
    let (mut sim, rails, net) = bench();
    resistor(&mut sim, rails, [rails.vcc, net], 0);
}

/// The values of the parameter R of `resistor`, in ohms.
fn limits(resistor: Resistor) -> [Option<f64>; 3] {
    let Values::Resistance(Limits { minimum, typical, maximum }) = resistor.parameter().values
    else {
        panic!("R is a resistance");
    };
    [minimum, typical, maximum].map(|value| value.map(Resistance::as_ohms))
}

#[test]
fn a_resistor_is_exact_unless_it_has_a_tolerance() {
    let resistor = Resistor::new(Resistance::from_ohms(10_000));
    assert_eq!(limits(resistor), [None, Some(10_000.0), None]);
    assert_eq!(limits(resistor.tolerance(5.0)), [Some(9_500.0), Some(10_000.0), Some(10_500.0)]);
    assert_eq!(limits(resistor.tolerance(0.1)), [Some(9_990.0), Some(10_000.0), Some(10_010.0)]);
}

#[test]
#[should_panic(expected = "a tolerance of 100 %")]
fn a_tolerance_that_allows_no_resistance_panics() {
    let _ = Resistor::new(Resistance::from_ohms(1)).tolerance(100.0);
}
