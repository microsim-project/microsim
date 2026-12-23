//! Kirchhoff's and Ohm's laws say what a network of resistors does, which no
//! datasheet gives.

use super::super::{DriverId, Electrical, InputId, Rails, Threshold, Thresholds, When};
use super::*;
use crate::finding::ComponentId;
use crate::units::{Capacitance, Resistance, Voltage};

/// The component of every driver.
const BENCH: ComponentId = ComponentId(0);
/// The component of every resistor. It is on no rails, so that none is taken
/// for a pull.
const R: ComponentId = ComponentId(1);
const C: ComponentId = ComponentId(2);

struct Bench {
    nets: Nets,
    rails: Rails,
}

impl Bench {
    /// Rails 5 V apart.
    fn new() -> Bench {
        let mut bench = Bench::without_source();
        bench.nets.add_source(bench.rails.vcc, bench.rails.gnd, 5.0);
        bench
    }

    /// Rails that nothing holds apart.
    fn without_source() -> Bench {
        let mut nets = Nets::new();
        let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
        nets.set_rails(BENCH, rails);
        Bench { nets, rails }
    }

    fn nets<const N: usize>(&mut self) -> [NetId; N] {
        std::array::from_fn(|index| self.nets.add(format!("N{index}")))
    }

    fn resistor(&mut self, ends: [NetId; 2], ohms: u64) {
        self.resistor_at(ends, ohms, Time::ZERO);
    }

    fn resistor_at(&mut self, ends: [NetId; 2], ohms: u64, time: Time) {
        let resistance = Resistance::from_ohms(ohms);
        self.nets.add_element(R, Element::Resistor { ends, resistance }, time);
    }

    fn capacitor(&mut self, ends: [NetId; 2]) {
        let capacitance = Capacitance::from_nf(100);
        self.nets.add_element(C, Element::Capacitor { ends, capacitance }, Time::ZERO);
    }

    /// A driver of `net` that drives `drive`.
    fn drive(&mut self, net: NetId, drive: Drive) -> DriverId {
        let driver = self.nets.add_driver(net, BENCH, Electrical::PLACEHOLDER);
        self.nets.drive(driver, drive, Time::ZERO);
        driver
    }

    fn volts(&self, net: NetId) -> Option<f64> {
        self.nets.voltage(net, self.rails.gnd)
    }

    /// An input on `net` with the thresholds of CMOS.
    fn input(&mut self, net: NetId) -> InputId {
        let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) };
        self.nets.add_input(net, self.rails, cmos.always().to_vec(), Time::ZERO)
    }
}

#[track_caller]
fn assert_near(volts: Option<f64>, expected: f64) {
    let volts = volts.expect("a voltage");
    assert!((volts - expected).abs() < 1e-9, "{volts} V, not {expected} V");
}

/// No current flows into a net that only listens, however many resistors it is
/// behind, so it is exactly where the output is.
#[test]
fn a_net_behind_resistors_follows_the_output_before_them() {
    let mut b = Bench::new();
    let [near, middle, far] = b.nets();
    b.resistor([near, middle], 330);
    b.resistor([middle, far], 1_000);
    b.nets.watch(far);
    let input = b.input(far);
    assert_eq!((b.nets.level(far), b.nets.reading(input)), (Level::Floating, Level::Floating));
    let driver = b.drive(near, Drive::HighZ);
    for (ns, drive, level, volts) in [
        (10, Drive::High, Level::High, Some(5.0)),
        (20, Drive::Low, Level::Low, Some(0.0)),
        (30, Drive::PullUp, Level::High, Some(5.0)),
        (40, Drive::HighZ, Level::Floating, None),
    ] {
        while b.nets.take_change().is_some() {}
        let at = Time::from_ns(ns);
        b.nets.drive(driver, drive, at);
        for net in [near, middle, far] {
            assert_eq!((b.nets.level(net), b.volts(net)), (level, volts), "{drive:?}");
            assert_eq!(b.nets.stretch_at(net, at), (at, level));
        }
        assert_eq!(b.nets.reading_at(input, at), level);
        assert_eq!(b.nets.take_change(), Some(far), "{drive:?} wakes who waits for the net");
    }
}

/// 5 V over 25 Ω, 1 kΩ and 25 Ω.
#[test]
fn outputs_that_oppose_each_other_through_a_resistor_divide_and_are_no_short() {
    let mut b = Bench::new();
    let [high, low] = b.nets();
    b.resistor([high, low], 1_000);
    for (net, drive) in [(high, Drive::High), (low, Drive::Low)] {
        let driver = b.drive(net, drive);
        b.nets.push_pull(driver, "an output");
    }
    b.nets.settle();
    assert_near(b.volts(high), 5.0 - 5.0 * 25.0 / 1_050.0);
    assert_near(b.volts(low), 5.0 * 25.0 / 1_050.0);
    assert_eq!((b.nets.level(high), b.nets.level(low)), (Level::High, Level::Low));
    assert_eq!((b.nets.take_short(), b.nets.take_contention()), (None, None));
    assert_eq!(b.nets.take_overcurrent(), None);
}

/// 5 V over 25 Ω, 50 Ω and 25 Ω is 50 mA, through an output that may carry
/// 40 mA and one that may carry 60 mA. The change was at the other end.
#[test]
fn an_output_that_carries_too_much_through_a_resistor_is_found() {
    let mut b = Bench::new();
    let [weak, strong] = b.nets();
    b.resistor([weak, strong], 50);
    let limited = |max_current| Electrical {
        max_sink: max_current,
        max_source: max_current,
        ..Electrical::PLACEHOLDER
    };
    let output = b.nets.add_driver(weak, BENCH, limited(0.040));
    b.nets.drive(output, Drive::High, Time::ZERO);
    let other = b.nets.add_driver(strong, BENCH, limited(0.060));
    b.nets.settle();
    assert_eq!(b.nets.take_overcurrent(), None);
    b.nets.drive(other, Drive::Low, Time::from_ns(10));
    b.nets.settle();
    let over = b.nets.take_overcurrent().expect("too much current");
    assert_eq!((over.net, over.time), (weak, Time::from_ns(10)));
    assert!((over.amps - 0.050).abs() < 1e-12, "{} A", over.amps);
    assert_eq!(b.nets.take_overcurrent(), None);
}

/// The output of an R-2R ladder of 4 bits is at the code's sixteenths of the
/// supply. Each 2R of 20 kΩ has the 25 Ω of its output in it.
#[test]
fn an_r_2r_ladder_converts_its_code() {
    let mut b = Bench::new();
    let bits: [NetId; 4] = b.nets();
    let rungs: [NetId; 4] = b.nets();
    let gnd = b.rails.gnd;
    b.resistor([rungs[0], gnd], 20_000);
    for bit in 0..4 {
        b.resistor([bits[bit], rungs[bit]], 19_975);
        if bit > 0 {
            b.resistor([rungs[bit - 1], rungs[bit]], 10_000);
        }
    }
    let drivers = bits.map(|net| b.drive(net, Drive::Low));
    for code in 0..16_u64 {
        for (bit, &driver) in drivers.iter().enumerate() {
            let drive = if code >> bit & 1 != 0 { Drive::High } else { Drive::Low };
            b.nets.drive(driver, drive, Time::from_ns(code));
        }
        assert_near(b.volts(rungs[3]), 5.0 * code as f64 / 16.0);
    }
}

/// A pull-up of 10 kΩ and an output of 25 Ω behind 1 kΩ. Which way the level
/// goes depends on the resistances and the thresholds, so only the voltage
/// says, as with pulls that oppose each other.
#[test]
fn a_net_pulled_both_ways_is_unknown_and_reads_by_its_voltage() {
    let mut b = Bench::new();
    let [output, bus] = b.nets();
    let vcc = b.rails.vcc;
    b.resistor([output, bus], 1_000);
    b.resistor([bus, vcc], 10_000);
    let input = b.input(bus);
    assert_eq!((b.nets.level(bus), b.nets.reading(input)), (Level::High, Level::High));
    b.drive(output, Drive::Low);
    assert_eq!((b.nets.level(output), b.nets.level(bus)), (Level::Low, Level::Unknown));
    assert_near(b.volts(bus), 5.0 * 1_025.0 / 11_025.0);
    assert_eq!(b.nets.reading(input), Level::Low);
}

/// A net that a driver forces keeps its level, and hides what is behind it.
#[test]
fn a_forced_net_passes_on_only_its_own_level() {
    let mut b = Bench::new();
    let [behind, forced, open] = b.nets();
    b.resistor([behind, forced], 1_000);
    b.resistor([forced, open], 1_000);
    b.drive(behind, Drive::High);
    b.drive(forced, Drive::Low);
    let levels = [behind, forced, open].map(|net| b.nets.level(net));
    assert_eq!(levels, [Level::High, Level::Low, Level::Low]);
}

/// A resistor to a supply that is not its component's rail pulls to it.
#[test]
fn a_resistor_to_any_supply_pulls_to_that_supply() {
    let mut b = Bench::new();
    let [net, supply] = b.nets();
    b.resistor([net, supply], 10_000);
    assert_eq!(b.volts(net), None, "nothing holds the supply yet");
    b.nets.add_source(supply, b.rails.gnd, 3.3);
    assert_eq!((b.nets.level(net), b.volts(net)), (Level::High, Some(3.3)));
    b.drive(net, Drive::Low);
    assert_near(b.volts(net), 3.3 * 25.0 / 10_025.0);
}

/// A net that becomes a supply is no longer part of the group, and parts it.
#[test]
fn a_net_that_becomes_a_supply_parts_what_it_connected() {
    let mut b = Bench::new();
    let [left, middle, right] = b.nets();
    b.resistor([left, middle], 1_000);
    b.resistor([middle, right], 1_000);
    b.capacitor([right, middle]);
    assert_eq!(b.nets.unsolved(left), [C]);
    b.nets.add_source(middle, b.rails.gnd, 2.0);
    assert_eq!((b.nets.level(left), b.volts(left)), (Level::High, Some(2.0)));
    assert_eq!(b.nets.unsolved(left), []);
    assert_eq!(b.nets.unsolved(middle), []);
    assert_eq!((b.nets.level(right), b.nets.unsolved(right)), (Level::Unknown, vec![C]));
}

/// A supply that a switch turns on and off is held, as others have it as their
/// rail, but its level changes.
#[test]
fn a_net_behind_a_resistor_follows_a_switched_supply() {
    let mut b = Bench::new();
    let [switched, net] = b.nets();
    let rails = Rails { vcc: switched, gnd: b.rails.gnd };
    b.nets.set_rails(C, rails);
    let [unused] = b.nets();
    b.nets.add_driver(unused, C, Electrical::PLACEHOLDER);
    b.resistor([switched, net], 1_000);
    let input = b.input(net);
    let switch = b.drive(switched, Drive::High);
    assert_eq!((b.nets.level(net), b.volts(net)), (Level::High, Some(5.0)));
    b.nets.drive(switch, Drive::Low, Time::from_ns(10));
    assert_eq!((b.nets.level(net), b.volts(net)), (Level::Low, Some(0.0)));
    assert_eq!(b.nets.reading(input), Level::Low);
}

/// Nobody knows the voltage of any net that a resistor connects to one driven
/// to an unknown level.
#[test]
fn a_driver_to_an_unknown_level_leaves_the_whole_group_unknown() {
    let mut b = Bench::new();
    let [near, far] = b.nets();
    b.resistor([near, far], 1_000);
    let inputs = [near, far].map(|net| b.input(net));
    b.drive(near, Drive::Unknown);
    assert_eq!((b.nets.level(far), b.volts(far)), (Level::Unknown, None));
    b.drive(far, Drive::Low);
    assert_eq!((b.nets.level(far), b.volts(far)), (Level::Low, None));
    assert_eq!(inputs.map(|input| b.nets.reading(input)), [Level::Unknown; 2]);
    assert_eq!(b.nets.crossing(far, b.rails.gnd, 1.0), Level::Unknown);
}

/// A capacitor on one net decides the voltage of all, and the run stops where
/// any is read: see [`Nets::unsolved`].
#[test]
fn an_unsolved_element_leaves_the_whole_group_unsolved() {
    let mut b = Bench::new();
    let [near, far] = b.nets();
    let gnd = b.rails.gnd;
    b.drive(near, Drive::High);
    b.capacitor([far, gnd]);
    assert_eq!((b.nets.level(near), b.nets.unsolved(near)), (Level::High, vec![]));
    b.resistor_at([near, far], 1_000, Time::from_ns(5));
    for net in [near, far] {
        assert_eq!((b.nets.level(net), b.volts(net)), (Level::Unknown, None));
        assert_eq!(b.nets.unsolved(net), [C]);
    }
    assert_eq!(b.nets.level_at(near, Time::from_ns(4)), Level::High);
}

/// Without a source between the rails nothing says how far a pull moves a net
/// that is forced, as for a net by itself. Between two forced ones nothing says
/// anything.
#[test]
fn without_a_source_only_what_forces_the_nets_counts() {
    let mut b = Bench::without_source();
    let [near, far] = b.nets();
    b.resistor([near, far], 1_000);
    let input = b.input(far);
    b.drive(near, Drive::Low);
    let pull = b.drive(far, Drive::PullUp);
    assert_eq!(b.volts(far), Some(0.0));
    b.nets.drive(pull, Drive::High, Time::ZERO);
    assert_eq!((b.volts(near), b.volts(far)), (None, None));
    assert_eq!(b.nets.reading(input), Level::Unknown);
}

#[test]
fn a_net_is_shared_with_another_driver_or_an_element() {
    let mut b = Bench::new();
    let [near, far] = b.nets();
    b.drive(near, Drive::HighZ);
    assert!(!b.nets.is_shared(near));
    b.resistor([near, far], 1_000);
    assert!(b.nets.is_shared(near));
    let [other] = b.nets();
    b.drive(other, Drive::HighZ);
    b.drive(other, Drive::HighZ);
    assert!(b.nets.is_shared(other));
}

/// 1 mΩ next to 10 MΩ: rounding does not add up.
#[test]
fn resistances_far_apart_are_solved_as_exactly() {
    let mut b = Bench::new();
    let [top, middle, bottom] = b.nets();
    let Rails { vcc, gnd } = b.rails;
    b.resistor([vcc, top], 10_000_000);
    let resistance = Resistance::from_uohms(1_000);
    b.nets.add_element(R, Element::Resistor { ends: [top, middle], resistance }, Time::ZERO);
    b.nets.add_element(R, Element::Resistor { ends: [middle, bottom], resistance }, Time::ZERO);
    b.resistor([bottom, gnd], 10_000_000);
    let amps = 5.0 / (20_000_000.0 + 0.002);
    let volts = b.nets.voltage(top, bottom).unwrap();
    assert!((volts - amps * 0.002).abs() < 1e-15, "{volts} V");
    assert_near(b.volts(middle), 2.5);
}

/// A pseudo-random sequence that is the same each time.
struct Random(u64);

impl Random {
    fn below(&mut self, limit: usize) -> usize {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        (self.0 >> 33) as usize % limit
    }
}

/// Random networks obey Kirchhoff's current law at every net, whatever drives
/// them, and changing a driver gives what working everything out again does.
#[test]
fn the_currents_into_every_net_add_up_to_zero() {
    let mut random = Random(12345);
    let drives = [Drive::HighZ, Drive::Low, Drive::High, Drive::PullDown, Drive::PullUp];
    let mut solved = 0;
    for _ in 0..60 {
        let mut b = Bench::new();
        let leaves: [NetId; 7] = b.nets();
        let [third] = b.nets();
        b.nets.add_source(third, b.rails.gnd, 3.3);
        let all: Vec<NetId> = leaves.into_iter().chain([third, b.rails.vcc]).collect();
        let mut resistors = Vec::new();
        for _ in 0..random.below(12) {
            let (from, to) = (leaves[random.below(7)], all[random.below(all.len())]);
            if from != to {
                let ohms = 10_u64.pow(random.below(6) as u32 + 1) * (random.below(9) as u64 + 1);
                b.resistor([from, to], ohms);
                resistors.push((from, to, ohms as f64));
            }
        }
        let drivers = leaves.map(|net| b.drive(net, Drive::HighZ));
        for step in 0..40 {
            let at = random.below(7);
            b.nets.drive(drivers[at], drives[random.below(5)], Time::from_ns(step));
            let fresh = Potentials::of(&b.nets);
            for (&net, &driver) in leaves.iter().zip(&drivers) {
                let volts = b.volts(net);
                assert_eq!(volts, fresh.between(net, b.rails.gnd, When::At(Time::ZERO)));
                let Some(volts) = volts else {
                    assert_eq!(b.nets.level(net), Level::Floating);
                    continue;
                };
                let mut amps = 0.0;
                for &(from, to, ohms) in &resistors {
                    if from == net || to == net {
                        let other = if from == net { to } else { from };
                        amps += (b.volts(other).unwrap() - volts) / ohms;
                    }
                }
                let drive = b.nets.drive_of(driver);
                if let Some(ohms) = Electrical::PLACEHOLDER.resistance(drive) {
                    let high = matches!(drive, Drive::High | Drive::PullUp);
                    amps += (if high { 5.0 } else { 0.0 } - volts) / ohms;
                }
                assert!(amps.abs() < 1e-12, "{amps} A into a net at {volts} V");
                solved += 1;
            }
        }
    }
    assert!(solved > 5_000, "only {solved} nets had a voltage");
}

/// Outputs that oppose each other on a net give it no level, and pull those
/// behind it both ways.
#[test]
fn a_net_in_conflict_keeps_its_level_and_leaves_those_behind_it_unknown() {
    let mut b = Bench::new();
    let [fought, behind] = b.nets();
    b.resistor([fought, behind], 1_000);
    b.drive(fought, Drive::High);
    b.drive(fought, Drive::Low);
    assert_eq!((b.nets.level(fought), b.nets.level(behind)), (Level::Conflict, Level::Unknown));
}

/// Pulls that oppose each other leave a net unknown, and the nets behind it
/// too, as either pull may win through the resistor.
#[test]
fn a_net_that_pulls_oppose_pulls_those_behind_it_both_ways() {
    let mut b = Bench::new();
    let [pulled, behind] = b.nets();
    b.resistor([pulled, behind], 1_000);
    b.drive(pulled, Drive::PullUp);
    b.drive(pulled, Drive::PullDown);
    assert_eq!((b.nets.level(pulled), b.nets.level(behind)), (Level::Unknown, Level::Unknown));
}

/// A resistor from its component's VCC is a pull of 10 kΩ, not part of the
/// network: 5 V over 10 kΩ, then 10 kΩ and 25 Ω to an output that is low.
#[test]
fn a_pull_resistor_on_a_net_of_a_group_is_counted_once() {
    let mut b = Bench::new();
    let [pulled, output] = b.nets();
    b.nets.set_rails(C, b.rails);
    let resistance = Resistance::from_ohms(10_000);
    let pull = Element::Resistor { ends: [b.rails.vcc, pulled], resistance };
    b.nets.add_element(C, pull, Time::ZERO);
    b.resistor([pulled, output], 10_000);
    b.drive(output, Drive::Low);
    assert_near(b.volts(pulled), 5.0 * 10_025.0 / 20_025.0);
}

/// Rails of a second circuit, 3 V apart, whose output drives `net` low.
fn second_circuit(b: &mut Bench, net: NetId) -> Rails {
    let [vcc, gnd] = b.nets();
    let rails = Rails { vcc, gnd };
    b.nets.add_source(vcc, gnd, 3.0);
    let driver = b.nets.add_driver_on(net, C, rails, Electrical::PLACEHOLDER);
    b.nets.drive(driver, Drive::Low, Time::ZERO);
    rails
}

/// A net that outputs of two circuits drive joins them only by itself: behind a
/// resistor to another net, a current may flow, and how far apart the circuits
/// are is not worked out.
#[test]
fn a_net_with_a_resistor_joins_no_circuits() {
    let mut b = Bench::new();
    let [net, far] = b.nets();
    b.drive(net, Drive::High);
    let other = second_circuit(&mut b, net);
    assert_eq!(b.volts(other.gnd), Some(5.0));
    b.resistor([net, far], 1_000);
    b.drive(far, Drive::Low);
    assert_eq!(b.volts(other.gnd), None);
}

/// Nor does one with a capacitor, whose voltage nobody knows.
#[test]
fn a_net_with_a_capacitor_joins_no_circuits() {
    let mut b = Bench::new();
    let [net] = b.nets();
    b.drive(net, Drive::High);
    let other = second_circuit(&mut b, net);
    b.capacitor([net, b.rails.gnd]);
    assert_eq!(b.volts(other.gnd), None);
}

/// An output low in one circuit puts its GND at the voltage that an analog
/// output of another drives.
#[test]
fn an_analog_output_joins_two_circuits_at_its_voltage() {
    let mut b = Bench::new();
    let [net] = b.nets();
    b.drive(net, Drive::Voltage(Voltage::from_volts(2)));
    let other = second_circuit(&mut b, net);
    assert_eq!(b.volts(other.gnd), Some(2.0));
}
