//! Tests cite Texas Instruments' SN74LS245 datasheet, SDLS146B.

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

/// A 74LS245 with `timing`, with OE, DIR and both sides of `channel` driven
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
    let u1 = sim.add_component("U1", Some("74LS245"));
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
/// Section 9.4 and table 1: with OE low, DIR high passes A to B and DIR low
/// passes B to A. With OE high, the buses are isolated: neither side drives.
#[test]
fn each_channel_follows_the_function_table() {
    for channel in 0..8 {
        for level in [L, H] {
            let bus = |drive| if drive == H { Level::High } else { Level::Low };
            let typical = Timing::TYPICAL_5V;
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
    let typical = Timing::TYPICAL_5V;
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

/// Each side follows the other after tPLH and tPHL, and OE after the enable and
/// disable times for the level it goes to or leaves.
///
/// Section 7.6, at VCC = 5 V and 25 °C: tPLH and tPHL are 8 ns typical and 12
/// ns at most. tPZH is 25 ns typical and tPZL 27 ns, both 40 ns at most. tPHZ
/// and tPLZ are 15 ns typical, and 28 ns and 25 ns at most.
#[test]
fn sides_follow_after_their_delays() {
    for (timing, [tplh, tphl, tpzh, tpzl, tphz, tplz]) in
        [(Timing::TYPICAL_5V, [8, 8, 25, 27, 15, 15]), (Timing::MAX_5V, [12, 12, 40, 40, 28, 25])]
    {
        assert_eq!(delay(timing, [L, H, L, Z], [L, H, H, Z], 1), ns(tplh));
        assert_eq!(delay(timing, [L, L, Z, H], [L, L, Z, L], 0), ns(tphl));
        assert_eq!(delay(timing, [H, H, H, Z], [L, H, H, Z], 1), ns(tpzh));
        assert_eq!(delay(timing, [H, H, L, Z], [L, H, L, Z], 1), ns(tpzl));
        assert_eq!(delay(timing, [L, H, H, Z], [H, H, H, Z], 1), ns(tphz));
        assert_eq!(delay(timing, [L, H, L, Z], [H, H, L, Z], 1), ns(tplz));
    }
}

/// A change of DIR turns the side it points away from off after its disable
/// time, and the other on after its enable time.
///
/// The datasheet gives no timing for DIR. The model borrows the disable and
/// enable times of section 7.6.
#[test]
fn a_change_of_dir_takes_the_disable_and_enable_times() {
    let typical = Timing::TYPICAL_5V;
    // From A to B to B to A, as the bench lets go of A: the B side lets go
    // of its high after tPHZ, and the A side drives its bus, unknown as B
    // now floats, after the shorter of tPZH and tPZL.
    assert_eq!(delay(typical, [L, H, H, Z], [L, L, Z, Z], 1), ns(15));
    assert_eq!(delay(typical, [L, H, H, Z], [L, L, Z, Z], 0), ns(25));
}

fn contention(net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    let fault =
        ComponentFault::Finding { kind: FindingKind::Contention, net: Some(net.into()), time, by };
    Err(Fault::Component { component: u1(), fault })
}

/// Another driver on a bus that a side drives is a contention, even if it
/// agrees.
///
/// Section 9.3.1: the 3-state outputs "can drive bus lines directly", high and
/// low. The other driver may come from a DIR that points the wrong way.
#[test]
fn both_sides_driving_a_bus_is_a_contention() {
    // A to B, while the bench drives B too.
    let mut b_driven = bench(Timing::TYPICAL_5V, 2, [L, H, H, Z]);
    b_driven.sim.schedule_drive(b_driven.b, H, SETTLE);
    assert_eq!(b_driven.sim.run_until(SETTLE * 2), contention("B3", SETTLE, "B3"));
    // DIR turns to B to A while the bench still drives A: the A side meets
    // it once enabled, after tPZH, as B floats once the B side lets go.
    let mut turned = bench(Timing::TYPICAL_5V, 0, [L, H, H, Z]);
    turned.sim.schedule_drive(turned.dir, L, SETTLE);
    let found = contention("A1", SETTLE + ns(25), "A1");
    assert_eq!(turned.sim.run_until(SETTLE * 2), found);
}

/// The SN74LS245's DB, DW, N and NS packages put DIR on pin 1, A1 to A8 on 2 to
/// 9, B8 to B1 on 11 to 18 and OE on 19, with GND on 10 and VCC on 20.
///
/// SDLS146B section 6, the pin configuration of the J, W, DB, DW, N and NS
/// packages.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74LS245, pinout};

    let wiring = SN74LS245.wiring(package_nets(SN74LS245.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!([pins.dir, pins.oe].map(pin_number), [1, 19]);
    assert_eq!(pins.a.map(pin_number), [2, 3, 4, 5, 6, 7, 8, 9]);
    assert_eq!(pins.b.map(pin_number), [18, 17, 16, 15, 14, 13, 12, 11]);
    check_pinout(SN74LS245.package(), [pins.dir, pins.oe].into_iter().chain(pins.a).chain(pins.b));
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74LS245".into()) }
}

/// Section 7.6: each delay, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};
    use microsim_core::sim::Sim;

    use super::{TABLE, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param| Timing::of(&Parameters::new(table).params(param), &sim);
    assert_eq!(of(TABLE, Param::Typical), Timing::TYPICAL_5V);
    assert_eq!(of(TABLE, Param::Maximum), Timing::MAX_5V);
}
