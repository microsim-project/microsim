//! Tests cite Texas Instruments' SNx4HC244 datasheet, SCLS130 rev I.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};

use super::{Bank, Timing, add};
use microsim_logic::testing::{check_function_table, output_delay, settled};

/// A 74HC244 with `timing`, with one buffer's OE and A, and its Y, on the
/// nets a bench gives, and the other pins on nets of their own.
fn buffer(
    timing: Timing,
    bank: usize,
    channel: usize,
) -> impl Fn(&mut Builder, [NetId; 2], [NetId; 1]) {
    move |sim, [oe, a], [y]| {
        let banks = [1, 2].map(|number| Bank {
            oe: sim.add_net(format!("{number}OE")),
            a: [1, 2, 3, 4].map(|index| sim.add_net(format!("{number}A{index}"))),
            y: [1, 2, 3, 4].map(|index| sim.add_net(format!("{number}Y{index}"))),
        });
        let mut banks = banks;
        banks[bank].oe = oe;
        banks[bank].a[channel] = a;
        banks[bank].y[channel] = y;
        add(sim, banks, timing);
    }
}

/// Each buffer's Y shows A while its bank's OE is low, and is off the bus while
/// OE is high.
///
/// Table 7-1: Y shows A while OE is low, and is in the high-impedance state
/// while OE is high. Section 7.1: each OE controls the four buffers of its
/// bank.
#[test]
fn each_buffer_follows_the_function_table() {
    #[rustfmt::skip]
    let rows = [
        // OE A  Y
        "L L  L",
        "L H  H",
        "H X  Z",
    ];
    for bank in 0..2 {
        for channel in 0..4 {
            check_function_table(buffer(Timing::TYPICAL_4V5, bank, channel), &rows);
        }
    }
}

/// An A or OE that is not a plain 0 or 1 leaves Y unknown, or unknown whether Y
/// drives at all.
///
/// While the buffer is enabled, an A that is not a plain 0 or 1 drives Y to a
/// level nobody knows. While OE is not a plain 0 or 1, nobody knows whether Y
/// drives at all. The datasheet does not describe such inputs. Section 7.3.1
/// says not to leave inputs floating.
#[test]
fn unclear_inputs_drive_an_unknown_level() {
    let buffer = buffer(Timing::TYPICAL_4V5, 0, 0);
    assert_eq!(settled(&buffer, [Drive::Low, Drive::Unknown]), [Level::Unknown]);
    assert_eq!(settled(&buffer, [Drive::Low, Drive::HighZ]), [Level::Unknown]);
    assert_eq!(settled(&buffer, [Drive::High, Drive::Unknown]), [Level::Floating]);
    assert_eq!(settled(&buffer, [Drive::HighZ, Drive::High]), [Level::Unknown]);
    assert_eq!(settled(&buffer, [Drive::Unknown, Drive::High]), [Level::Unknown]);
}

/// Y follows A after tpd, and OE after ten and tdis, 13 ns and 15 ns typical at
/// 4.5 V.
///
/// Section 5.9: at VCC = 4.5 V and 50 pF, tpd from A to Y, 13 ns typical, and
/// ten and tdis from OE to Y, 15 ns. Section 5.10: at most 29 ns, 38 ns and 38
/// ns over −40 °C to 85 °C.
#[test]
fn outputs_follow_after_their_delays() {
    for (timing, tpd, ten, tdis) in
        [(Timing::TYPICAL_4V5, 13, 15, 15), (Timing::MAX_SN74_4V5, 29, 38, 38)]
    {
        let buffer = buffer(timing, 1, 3);
        let ns = Time::from_ns;
        assert_eq!(output_delay(&buffer, [false, false], [false, true], 0), ns(tpd));
        assert_eq!(output_delay(&buffer, [true, true], [false, true], 0), ns(ten));
        assert_eq!(output_delay(&buffer, [false, true], [true, true], 0), ns(tdis));
    }
}

/// Another driver on a bus that an output drives is a contention, even if it
/// agrees.
///
/// Section 7.1: the outputs are 3-state, so while enabled they drive both high
/// and low. That includes a bank whose OE floats. Section 7.1 ties both OE pins
/// to VCC through a pull-up to keep the outputs in the high-impedance state
/// during power up or power down.
#[test]
fn driving_a_bus_with_another_driver_is_a_contention() {
    for (oe, a, bus) in
        [(Drive::Low, Drive::High, Drive::High), (Drive::HighZ, Drive::Low, Drive::Low)]
    {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let [oe_net, a_net, y] = ["1OE", "1A1", "BUS"].map(|name| sim.add_net(name));
        let chip = sim.add_component("U1", Some("74HC244"));
        sim.set_rails(chip, rails);
        buffer(Timing::TYPICAL_4V5, 0, 0)(&mut sim.build(chip), [oe_net, a_net], [y]);
        let bench = sim.add_component("bench", None);
        sim.set_rails(bench, rails);
        for (net, drive) in [(oe_net, oe), (a_net, a)] {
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
                by: "1Y1",
            },
        };
        assert_eq!(sim.run_until(Time::from_us(2)), Err(found));
    }
    // With OE high, the bank keeps off the bus.
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let [oe_net, a_net, y] = ["1OE", "1A1", "BUS"].map(|name| sim.add_net(name));
    let chip = sim.add_component("U1", Some("74HC244"));
    sim.set_rails(chip, rails);
    buffer(Timing::TYPICAL_4V5, 0, 0)(&mut sim.build(chip), [oe_net, a_net], [y]);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let oe = sim.build(bench).add_driver(oe_net, Electrical::PLACEHOLDER);
    sim.drive(oe, Drive::High);
    let other = sim.build(bench).add_driver(y, Electrical::PLACEHOLDER);
    sim.schedule_drive(other, Drive::Low, Time::from_us(1));
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74HC244".into()) }
}

/// Section 4: 1OE on pin 1 and 2OE on 19, 1A1 to 1A4 on 2, 4, 6 and 8, 1Y1 to 1Y4
/// on 18, 16, 14 and 12, 2A1 to 2A4 on 11, 13, 15 and 17, and 2Y1 to 2Y4 on 9, 7,
/// 5 and 3, with GND on 10 and VCC on 20.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74HC244, pinout};

    let wiring = SN74HC244.wiring(package_nets(SN74HC244.package().pins));
    let banks = pinout(&|pin| wiring.pins[pin]);
    let numbers = banks.map(|b| (pin_number(b.oe), b.a.map(pin_number), b.y.map(pin_number)));
    assert_eq!(
        numbers,
        [(1, [2, 4, 6, 8], [18, 16, 14, 12]), (19, [11, 13, 15, 17], [9, 7, 5, 3])]
    );
    let nets = banks.iter().flat_map(|b| [b.oe].into_iter().chain(b.a).chain(b.y));
    check_pinout(SN74HC244.package(), nets);
}

/// Sections 5.9 and 5.10: each delay at 2 V and at 4.5 V, typical and at most.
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
        propagation: Time::from_ns(145),
        enable: Time::from_ns(190),
        disable: Time::from_ns(190),
    };
    assert_eq!(of(SN74_2V, Param::Maximum), maximum);
    let typical = Timing {
        propagation: Time::from_ns(40),
        enable: Time::from_ns(75),
        disable: Time::from_ns(75),
    };
    assert_eq!(of(SN74_2V, Param::Typical), typical);
}
