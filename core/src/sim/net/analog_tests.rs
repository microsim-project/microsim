//! Drivers that drive a voltage: [`Drive::Voltage`].

use super::*;
use crate::units::{Capacitance, Resistance};

const BENCH: ComponentId = ComponentId(0);
const NS: fn(u64) -> Time = Time::from_ns;

/// An analog output of 1 kΩ that may carry 1 mA.
const OUTPUT: Electrical = Electrical {
    low: 1000.0,
    high: 1000.0,
    pull_down: 1000.0,
    pull_up: 1000.0,
    max_sink: 0.001,
    max_source: 0.001,
};

/// CMOS thresholds, as parts of the supply.
const CMOS: [(f64, Thresholds); 1] =
    Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) }.always();

fn millivolts(mv: i64) -> Drive {
    Drive::Voltage(Voltage::from_mv(mv))
}

/// Rails at 5 V, and a net with an analog output on them.
fn output() -> (Nets, Rails, NetId, DriverId) {
    let mut nets = Nets::new();
    let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
    nets.add_source(rails.vcc, rails.gnd, 5.0);
    let net = nets.add("AOUT");
    let driver = nets.add_driver_on(net, BENCH, rails, OUTPUT);
    (nets, rails, net, driver)
}

#[track_caller]
fn assert_volts(nets: &Nets, net: NetId, against: NetId, expected: f64) {
    let volts = nets.voltage(net, against).expect("it has a voltage");
    assert!((volts - expected).abs() < 1e-9, "{volts} V, not {expected} V");
}

#[test]
fn an_analog_output_puts_its_voltage_on_its_net_until_it_lets_go() {
    let (mut nets, rails, net, driver) = output();
    nets.drive(driver, millivolts(1500), NS(1));
    assert_eq!(nets.voltage(net, rails.gnd), Some(1.5));
    nets.drive(driver, millivolts(2500), NS(2));
    assert_eq!(nets.voltage(net, rails.gnd), Some(2.5));
    assert_eq!(nets.voltage(net, rails.vcc), Some(-2.5));
    nets.drive(driver, Drive::HighZ, NS(3));
    assert_eq!((nets.voltage(net, rails.gnd), nets.level(net)), (None, Level::Floating));
}

/// Its voltage has no level by itself, and a change of it is a change of what
/// an input reads.
#[test]
fn an_input_reads_an_analog_output_by_its_thresholds() {
    let (mut nets, rails, net, driver) = output();
    let input = nets.add_input(net, rails, CMOS.to_vec(), Time::ZERO);
    let crossing = nets.add_crossing(net, rails.gnd, 1.0, Time::ZERO);
    let steps = [(1, 0, Level::Low), (2, 2500, Level::Unknown), (3, 4000, Level::High)];
    for (time, mv, reads) in steps {
        let before = nets.changes(net);
        nets.drive(driver, millivolts(mv), NS(time));
        assert_eq!(nets.level(net), Level::Unknown);
        assert_eq!(nets.reading(input), reads, "{mv} mV");
        assert!(nets.changes(net) > before, "{mv} mV");
    }
    let at = [NS(1), NS(2), NS(3)].map(|time| nets.reading_at(crossing, time));
    assert_eq!(at, [Level::Low, Level::High, Level::High]);
}

/// 1 kΩ to 3 V and 2 kΩ to GND: 2 V.
#[test]
fn a_load_pulls_an_analog_output_down_through_its_resistance() {
    let (mut nets, rails, net, driver) = output();
    let load = nets.add_driver_on(
        net,
        BENCH,
        rails,
        Electrical { pull_down: 2000.0, ..Electrical::PLACEHOLDER },
    );
    nets.drive_together([(driver, millivolts(3000), NS(1)), (load, Drive::PullDown, NS(1))]);
    assert_volts(&nets, net, rails.gnd, 2.0);
}

/// 1 kΩ to 3 V, and 1 kΩ on to another net and from there to GND: 2 V and 1 V.
#[test]
fn resistors_divide_the_voltage_of_an_analog_output() {
    let (mut nets, rails, net, driver) = output();
    let middle = nets.add("MIDDLE");
    let input = nets.add_crossing(middle, rails.gnd, 0.9, Time::ZERO);
    for (component, ends) in [(1, [net, middle]), (2, [middle, rails.gnd])] {
        let element = Element::Resistor { ends, resistance: Resistance::from_ohms(1000) };
        nets.add_element(ComponentId(component), element, Time::ZERO);
    }
    nets.drive(driver, millivolts(3000), NS(1));
    assert_volts(&nets, net, rails.gnd, 2.0);
    assert_volts(&nets, middle, rails.gnd, 1.0);
    assert_eq!((nets.level(middle), nets.reading(input)), (Level::Unknown, Level::High));
}

/// How a capacitor charges is not modelled.
#[test]
fn an_analog_output_on_a_capacitor_has_no_known_voltage() {
    let (mut nets, rails, net, driver) = output();
    nets.drive(driver, millivolts(3000), NS(1));
    let element =
        Element::Capacitor { ends: [net, rails.gnd], capacitance: Capacitance::from_pf(100) };
    nets.add_element(ComponentId(1), element, NS(2));
    assert_eq!((nets.voltage(net, rails.gnd), nets.level(net)), (None, Level::Unknown));
    assert_eq!(nets.unsolved(net), [ComponentId(1)]);
}

/// The level is unknown before and after, and [`Nets::changes`] does not count
/// it.
#[test]
fn a_driver_that_starts_on_an_unsolved_net_is_a_change_of_its_wave() {
    let (mut nets, rails, net, driver) = output();
    let element =
        Element::Capacitor { ends: [net, rails.gnd], capacitance: Capacitance::from_pf(10) };
    nets.add_element(ComponentId(1), element, Time::ZERO);
    let (waves, changes) = (nets.wave_changes(net), nets.changes(net));
    for (ns, drive, more) in
        [(1, Drive::Low, 1), (2, Drive::High, 1), (3, Drive::HighZ, 2), (4, Drive::HighZ, 2)]
    {
        nets.drive(driver, drive, NS(ns));
        assert_eq!(nets.level(net), Level::Unknown);
        assert_eq!((nets.wave_changes(net), nets.changes(net)), (waves + more, changes));
    }
}

/// Two of 1 kΩ, at 1 V and at 2 V.
#[test]
fn two_analog_outputs_meet_between_their_voltages() {
    let (mut nets, rails, net, driver) = output();
    let other = nets.add_driver_on(net, BENCH, rails, OUTPUT);
    nets.drive_together([(driver, millivolts(1000), NS(1)), (other, millivolts(2000), NS(1))]);
    assert_volts(&nets, net, rails.gnd, 1.5);
}

/// 2 V over 1 kΩ and 25 Ω is 1.95 mA, whichever way it flows.
#[test]
fn an_analog_output_that_carries_too_much_current_is_reported() {
    for (mv, against) in [(2000, Drive::Low), (3000, Drive::High)] {
        let (mut nets, rails, net, driver) = output();
        let other = nets.add_driver_on(net, BENCH, rails, Electrical::PLACEHOLDER);
        nets.drive(driver, millivolts(mv), NS(1));
        nets.settle();
        assert_eq!(nets.take_overcurrent(), None, "without a load no current flows");
        nets.drive(other, against, NS(2));
        nets.settle();
        let over = nets.take_overcurrent().expect("it is over its limit");
        assert_eq!((over.net, over.time), (net, NS(2)));
        assert!((over.amps - 2.0 / 1025.0).abs() < 1e-9, "{} A", over.amps);
        assert_eq!(nets.take_overcurrent(), None);
    }
}

/// It is no short circuit, as nobody can say that the levels oppose.
#[test]
fn an_analog_output_contends_with_another_driver() {
    let (mut nets, rails, net, driver) = output();
    nets.push_pull(driver, "AOUT");
    let other = nets.add_driver_on(net, BENCH, rails, Electrical::PLACEHOLDER);
    nets.drive_together([(driver, millivolts(1000), NS(1)), (other, Drive::Low, NS(1))]);
    nets.settle();
    let contention = Contention { net, time: NS(1), by: "AOUT", component: BENCH };
    assert_eq!(nets.take_contention(), Some(contention));
    assert_eq!(nets.take_short(), None);
}

/// As a regulator's output does.
#[test]
fn an_analog_output_can_supply_other_drivers() {
    let (mut nets, rails, net, driver) = output();
    let out = nets.add("OUT");
    let supplied = Rails { vcc: net, gnd: rails.gnd };
    let other = nets.add_driver_on(out, BENCH, supplied, Electrical::PLACEHOLDER);
    nets.drive_together([(driver, millivolts(1800), NS(1)), (other, Drive::High, NS(1))]);
    assert_volts(&nets, out, rails.gnd, 1.8);
}

#[test]
fn an_analog_output_on_its_own_gnd_is_a_short_but_at_0_v() {
    let mut nets = Nets::new();
    let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
    nets.add_source(rails.vcc, rails.gnd, 5.0);
    let driver = nets.add_driver_on(rails.gnd, BENCH, rails, OUTPUT);
    nets.drive(driver, millivolts(0), NS(1));
    nets.settle();
    assert_eq!(nets.take_short(), None);
    nets.drive(driver, millivolts(1000), NS(2));
    nets.settle();
    assert_eq!(nets.take_short(), Some((rails.gnd, NS(2))));
    assert_eq!(nets.forcing(rails.gnd), [BENCH]);
}
