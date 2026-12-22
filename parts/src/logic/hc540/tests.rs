//! Tests cite Texas Instruments' SNx4HC540 datasheet, SCLS007 rev F.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};

use super::{Pins, Timing, add};
use microsim_logic::testing::{check_function_table, output_delay, settled};

/// A 74HC540 with `timing`, with OE1, OE2 and the A of buffer `channel`, and
/// its Y, on the nets a bench gives, and the other pins on nets of their own.
fn buffer(timing: Timing, channel: usize) -> impl Fn(&mut Builder, [NetId; 3], [NetId; 1]) {
    move |sim, [oe1, oe2, a], [y]| {
        let mut pins = Pins {
            oe: [oe1, oe2],
            a: [1, 2, 3, 4, 5, 6, 7, 8].map(|index| sim.add_net(format!("A{index}"))),
            y: [1, 2, 3, 4, 5, 6, 7, 8].map(|index| sim.add_net(format!("Y{index}"))),
        };
        pins.a[channel] = a;
        pins.y[channel] = y;
        add(sim, pins, timing);
    }
}

/// Each Y shows the complement of its A while OE1 and OE2 are both low, and is
/// off the bus while either is high.
///
/// Table 7-1, function table for each buffer. Section 7.1: "If either
/// output-enable (OE1 or OE2) input is high, all eight outputs are in the
/// high-impedance state."
#[test]
fn each_buffer_follows_the_function_table() {
    #[rustfmt::skip]
    let rows = [
        // OE1 OE2 A  Y
        "L L L  H",
        "L L H  L",
        "H X X  Z",
        "X H X  Z",
    ];
    for channel in 0..8 {
        check_function_table(buffer(Timing::TYPICAL_4V5, channel), &rows);
    }
}

/// An A or OE that is not a plain 0 or 1 leaves Y unknown, or unknown whether Y
/// drives at all, unless the other OE is high.
///
/// While the buffer is enabled, an A that is not a plain 0 or 1 drives Y to a
/// level nobody knows. While an OE is not a plain 0 or 1 and the other is low,
/// nobody knows whether Y drives at all. The datasheet does not describe such
/// inputs. Section 9.1: inputs "must not ever be left floating". Section 7.1:
/// either OE high is enough to disable the outputs.
#[test]
fn unclear_inputs_drive_an_unknown_level() {
    use Drive::{High, HighZ, Low, Unknown};
    let buffer = buffer(Timing::TYPICAL_4V5, 0);
    assert_eq!(settled(&buffer, [Low, Low, Unknown]), [Level::Unknown]);
    assert_eq!(settled(&buffer, [Low, Low, HighZ]), [Level::Unknown]);
    assert_eq!(settled(&buffer, [HighZ, Low, High]), [Level::Unknown]);
    assert_eq!(settled(&buffer, [Low, Unknown, High]), [Level::Unknown]);
    assert_eq!(settled(&buffer, [High, Unknown, High]), [Level::Floating]);
    assert_eq!(settled(&buffer, [HighZ, High, Unknown]), [Level::Floating]);
}

/// Y follows A after tpd, and either OE after ten and tdis.
///
/// Section 5.5, at a load of 50 pF and VCC = 4.5 V: tpd from A to Y 10 ns
/// typical, 20 ns at most at 25 °C and 25 ns for the SN74HC540. ten from OE to
/// Y 15 ns, 30 ns and 38 ns. tdis from OE to Y 18 ns, 30 ns and 38 ns. Figure
/// 6-1, notes E to G: each is the same to and from either level.
#[test]
fn outputs_follow_after_their_delays() {
    let cases = [
        (Timing::TYPICAL_4V5, 10, 15, 18),
        (Timing::MAX_25C_4V5, 20, 30, 30),
        (Timing::MAX_SN74_4V5, 25, 38, 38),
    ];
    for (timing, tpd, ten, tdis) in cases {
        let buffer = buffer(timing, 7);
        let ns = Time::from_ns;
        for a in [false, true] {
            assert_eq!(output_delay(&buffer, [false, false, a], [false, false, !a], 0), ns(tpd));
            for oe in 0..2 {
                let mut disabled = [false, false, a];
                disabled[oe] = true;
                assert_eq!(output_delay(&buffer, disabled, [false, false, a], 0), ns(ten));
                assert_eq!(output_delay(&buffer, [false, false, a], disabled, 0), ns(tdis));
            }
        }
    }
}

/// Another driver on a bus that an output drives is a contention, even if it
/// agrees.
///
/// Section 7.1: the outputs are 3-state, so while enabled they drive both high
/// and low. That includes outputs whose OE floats while the other OE is low.
#[test]
fn driving_a_bus_with_another_driver_is_a_contention() {
    use Drive::{High, HighZ, Low};
    for (oe, a, bus) in [([Low, Low], High, Low), ([Low, HighZ], Low, Low)] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let [oe1, oe2, a_net, y] = ["OE1", "OE2", "A1", "BUS"].map(|name| sim.add_net(name));
        let chip = sim.add_component("U1", Some("74HC540"));
        sim.set_rails(chip, rails);
        buffer(Timing::TYPICAL_4V5, 0)(&mut sim.build(chip), [oe1, oe2, a_net], [y]);
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, rails);
        for (net, drive) in [(oe1, oe[0]), (oe2, oe[1]), (a_net, a)] {
            let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
            sim.drive(driver, drive);
        }
        let other = sim.build(bench).add_driver(y, Electrical::PLACEHOLDER);
        sim.schedule_drive(other, bus, Time::from_us(1));
        let found = Fault::Component {
            component: u1(),
            fault: ComponentFault::Finding {
                kind: FindingKind::Contention,
                net: Some("BUS".into()),
                time: Time::from_us(1),
                by: "Y1",
            },
        };
        assert_eq!(sim.run_until(Time::from_us(2)), Err(found));
    }
    // With OE2 high, the outputs keep off the bus, whatever OE1 does.
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let [oe1, oe2, a_net, y] = ["OE1", "OE2", "A1", "BUS"].map(|name| sim.add_net(name));
    let chip = sim.add_component("U1", Some("74HC540"));
    sim.set_rails(chip, rails);
    buffer(Timing::TYPICAL_4V5, 0)(&mut sim.build(chip), [oe1, oe2, a_net], [y]);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    for (net, drive) in [(oe1, HighZ), (oe2, High), (a_net, Low)] {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
    }
    let other = sim.build(bench).add_driver(y, Electrical::PLACEHOLDER);
    sim.schedule_drive(other, Low, Time::from_us(1));
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
}

/// The SN74HC540's DW, N, NS and PW packages put OE1 on pin 1, A1 to A8 on 2 to
/// 9, Y8 to Y1 on 11 to 18 and OE2 on 19, with GND on 10 and VCC on 20.
///
/// Section 4, the J, DW, N, NS and PW packages, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74HC540, pinout};

    let wiring = SN74HC540.wiring(package_nets(SN74HC540.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.oe.map(pin_number), [1, 19]);
    assert_eq!(pins.a.map(pin_number), [2, 3, 4, 5, 6, 7, 8, 9]);
    assert_eq!(pins.y.map(pin_number), [18, 17, 16, 15, 14, 13, 12, 11]);
    check_pinout(SN74HC540.package(), pins.oe.into_iter().chain(pins.a).chain(pins.y));
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74HC540".into()) }
}

/// Section 5.5: each delay at 2 V and at 4.5 V, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};
    use microsim_core::sim::{Sim, Time};

    use super::{SN74_2V, SN74_4V5, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param| Timing::of(&Parameters::new(table).params(param), &sim);
    assert_eq!(of(SN74_4V5, Param::Typical), Timing::TYPICAL_4V5);
    assert_eq!(of(SN74_4V5, Param::Maximum), Timing::MAX_SN74_4V5);

    let maximum = Timing {
        propagation: Time::from_ns(125),
        enable: Time::from_ns(188),
        disable: Time::from_ns(188),
    };
    assert_eq!(of(SN74_2V, Param::Maximum), maximum);
    let typical = Timing {
        propagation: Time::from_ns(35),
        enable: Time::from_ns(75),
        disable: Time::from_ns(40),
    };
    assert_eq!(of(SN74_2V, Param::Typical), typical);
}
