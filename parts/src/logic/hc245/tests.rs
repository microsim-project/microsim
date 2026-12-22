//! Tests cite Texas Instruments' SNx4HC245 datasheet, SCLS131 rev F.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};

use super::{Pins, Timing, add};

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long a bench waits for the chip to settle: longer than any delay.
const SETTLE: Time = Time::from_us(1);

/// The drivers a bench holds on a chip's control inputs and on both sides
/// of one channel, standing in for the chips on the two buses.
struct Bench {
    sim: Sim,
    pins: Pins,
    oe: DriverId,
    dir: DriverId,
    a: DriverId,
    b: DriverId,
}

/// A 74HC245 with `timing`, with OE, DIR and both sides of `channel` driven
/// from a bench, to start with as given. Nothing else drives the other
/// channels.
fn bench(timing: Timing, channel: usize, [oe, dir, a, b]: [Drive; 4]) -> Bench {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let mut net = |name: String| sim.add_net(name);
    let pins = Pins {
        dir: net("DIR".into()),
        oe: net("OE".into()),
        a: std::array::from_fn(|index| net(format!("A{}", index + 1))),
        b: std::array::from_fn(|index| net(format!("B{}", index + 1))),
    };
    let u1 = sim.add_component("U1", Some("74HC245"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut driver = |net: NetId, drive| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    let controls = (driver(pins.oe, oe), driver(pins.dir, dir));
    let sides = (driver(pins.a[channel], a), driver(pins.b[channel], b));
    Bench { sim, pins, oe: controls.0, dir: controls.1, a: sides.0, b: sides.1 }
}

impl Bench {
    /// The levels of A and B of `channel` once settled.
    fn settled(mut self, channel: usize) -> (Level, Level) {
        assert_eq!(self.sim.run_until(SETTLE), Ok(Stop::Deadline));
        let level = |net| self.sim.nets().level_at(net, SETTLE);
        (level(self.pins.a[channel]), level(self.pins.b[channel]))
    }
}

use Drive::{High as H, HighZ as Z, Low as L};

/// Each channel passes data the way DIR says while OE is low, and isolates the
/// buses while it is high.
///
/// Table 8-1: with OE low, DIR high passes A to B and DIR low passes B to A.
/// With OE high, the buses are isolated: neither side drives.
#[test]
fn each_channel_follows_the_function_table() {
    for channel in 0..8 {
        for level in [L, H] {
            let bus = |drive| if drive == H { Level::High } else { Level::Low };
            let typical = Timing::TYPICAL_4V5;
            assert_eq!(
                bench(typical, channel, [L, H, level, Z]).settled(channel),
                (bus(level), bus(level))
            );
            assert_eq!(
                bench(typical, channel, [L, L, Z, level]).settled(channel),
                (bus(level), bus(level))
            );
            assert_eq!(
                bench(typical, channel, [H, H, level, Z]).settled(channel),
                (bus(level), Level::Floating)
            );
            assert_eq!(
                bench(typical, channel, [H, L, Z, level]).settled(channel),
                (Level::Floating, bus(level))
            );
        }
    }
}

/// An OE or DIR that is not a plain 0 or 1 leaves a side that may be driving
/// unknown.
///
/// While OE or DIR is not a plain 0 or 1, a side that may be driving is driven
/// to a level nobody knows. A high OE, or a DIR that points away from a side,
/// rules that side out whatever the other input does. The datasheet does not
/// describe such inputs.
#[test]
fn unclear_controls_leave_a_side_that_may_drive_unknown() {
    let typical = Timing::TYPICAL_4V5;
    assert_eq!(bench(typical, 0, [Z, H, L, Z]).settled(0), (Level::Low, Level::Unknown));
    assert_eq!(bench(typical, 0, [L, Z, Z, Z]).settled(0), (Level::Unknown, Level::Unknown));
    assert_eq!(bench(typical, 0, [H, Z, Z, Z]).settled(0), (Level::Floating, Level::Floating));
}

/// When the bench changes at `SETTLE`, from the levels of `from` to those
/// of `to`, how long until the chip changes the level of `side`: its first
/// change after `SETTLE`.
fn delay(timing: Timing, from: [Drive; 4], to: [Drive; 4], side: usize) -> Time {
    let mut bench = bench(timing, 0, from);
    let drivers = [bench.oe, bench.dir, bench.a, bench.b];
    for (driver, drive) in drivers.into_iter().zip(to) {
        bench.sim.schedule_drive(driver, drive, SETTLE);
    }
    assert_eq!(bench.sim.run_until(SETTLE * 2), Ok(Stop::Deadline));
    let net = [bench.pins.a[0], bench.pins.b[0]][side];
    let history = bench.sim.nets().history(net);
    let (changed, _) = *history.iter().find(|&&(time, _)| time > SETTLE).expect("changed");
    changed - SETTLE
}

/// Each side follows the other after tpd, and OE after ten and tdis, 15, 23 and
/// 25 ns typical.
///
/// Section 6.6: at VCC = 4.5 V and 50 pF, tpd from A or B to B or A, 15 ns
/// typical, ten from OE, 23 ns, and tdis from OE, 25 ns. For the SN74HC245, at
/// most 26 ns, 58 ns and 50 ns over the recommended operating free-air
/// temperature range.
#[test]
fn sides_follow_after_their_delays() {
    for (timing, tpd, ten, tdis) in
        [(Timing::TYPICAL_4V5, 15, 23, 25), (Timing::MAX_SN74_4V5, 26, 58, 50)]
    {
        let (tpd, ten, tdis) = (ns(tpd), ns(ten), ns(tdis));
        assert_eq!(delay(timing, [L, H, L, Z], [L, H, H, Z], 1), tpd);
        assert_eq!(delay(timing, [L, L, Z, L], [L, L, Z, H], 0), tpd);
        assert_eq!(delay(timing, [H, H, H, Z], [L, H, H, Z], 1), ten);
        assert_eq!(delay(timing, [L, H, H, Z], [H, H, H, Z], 1), tdis);
    }
}

/// A change of DIR turns the side it points away from off after tdis, and the
/// other on after ten.
///
/// The datasheet gives no timing for DIR. The model borrows tdis and ten of
/// section 6.6.
#[test]
fn a_change_of_dir_takes_the_disable_and_enable_times() {
    let typical = Timing::TYPICAL_4V5;
    // From A to B to B to A, as the bench lets go of A: the B side lets go
    // of its bus after tdis, and the A side drives its bus after ten.
    assert_eq!(delay(typical, [L, H, H, Z], [L, L, Z, Z], 1), ns(25));
    assert_eq!(delay(typical, [L, H, H, Z], [L, L, Z, Z], 0), ns(23));
}

fn contention(net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    let fault =
        ComponentFault::Finding { kind: FindingKind::Contention, net: Some(net.into()), time, by };
    Err(Fault::Component { component: u1(), fault })
}

/// Another driver on a bus that a side drives is a contention, even if it
/// agrees.
///
/// Section 9.2.1 warns of bus contention, as the outputs have "balanced output
/// drive". The other driver may come from a DIR that points the wrong way.
#[test]
fn both_sides_driving_a_bus_is_a_contention() {
    // A to B, while the bench drives B too.
    let mut b_driven = bench(Timing::TYPICAL_4V5, 2, [L, H, H, Z]);
    b_driven.sim.schedule_drive(b_driven.b, H, SETTLE);
    assert_eq!(b_driven.sim.run_until(SETTLE * 2), contention("B3", SETTLE, "B3"));
    // DIR turns to B to A while the bench still drives A: the A side meets
    // it once enabled, after ten.
    let mut turned = bench(Timing::TYPICAL_4V5, 0, [L, H, H, Z]);
    turned.sim.schedule_drive(turned.dir, L, SETTLE);
    let found = contention("A1", SETTLE + ns(23), "A1");
    assert_eq!(turned.sim.run_until(SETTLE * 2), found);
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74HC245".into()) }
}

/// Section 5: DIR on pin 1, A1 to A8 on 2 to 9, B8 to B1 on 11 to 18 and OE on
/// 19, with GND on 10 and VCC on 20.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74HC245, pinout};

    let wiring = SN74HC245.wiring(package_nets(SN74HC245.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!([pins.dir, pins.oe].map(pin_number), [1, 19]);
    assert_eq!(pins.a.map(pin_number), [2, 3, 4, 5, 6, 7, 8, 9]);
    assert_eq!(pins.b.map(pin_number), [18, 17, 16, 15, 14, 13, 12, 11]);
    check_pinout(SN74HC245.package(), [pins.dir, pins.oe].into_iter().chain(pins.a).chain(pins.b));
}

/// Section 6.6: each delay at 2 V and at 4.5 V, typical and at most.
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
        propagation: Time::from_ns(130),
        enable: Time::from_ns(290),
        disable: Time::from_ns(250),
    };
    assert_eq!(of(SN74_2V, Param::Maximum), maximum);
    let typical = Timing {
        propagation: Time::from_ns(40),
        enable: Time::from_ns(125),
        disable: Time::from_ns(74),
    };
    assert_eq!(of(SN74_2V, Param::Typical), typical);
}
