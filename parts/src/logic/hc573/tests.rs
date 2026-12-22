//! Tests cite Texas Instruments' SNx4HC573A datasheet, SCLS147 rev G.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};
use std::future::Future;

use super::{Pins, Timing, add};
use microsim_logic::testing::settled;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level: well over every minimum and delay
/// in sections 6.6 and 6.7.
const HALF: Time = ns(100);

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    oe: DriverId,
    le: DriverId,
    d: [DriverId; 8],
}

/// A 74HC573 with `timing`, its inputs driven from a bench: OE and LE low
/// from the start, and every D as `d` gives, bit 0 on 1D.
fn bench(sim: &mut Sim, timing: Timing, d: u8, rails: Rails) -> (Controls, Pins) {
    let mut net = |name: String| sim.add_net(name);
    let pins = Pins {
        oe: net("OE".into()),
        le: net("LE".into()),
        d: std::array::from_fn(|index| net(format!("{}D", index + 1))),
        q: std::array::from_fn(|index| net(format!("{}Q", index + 1))),
    };
    let u1 = sim.add_component("U1", Some("74HC573"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controls = Controls {
        bench,
        oe: sim.build(bench).add_driver(pins.oe, Electrical::PLACEHOLDER),
        le: sim.build(bench).add_driver(pins.le, Electrical::PLACEHOLDER),
        d: pins.d.map(|net| sim.build(bench).add_driver(net, Electrical::PLACEHOLDER)),
    };
    sim.drive(controls.oe, Drive::Low);
    sim.drive(controls.le, Drive::Low);
    for (bit, driver) in controls.d.into_iter().enumerate() {
        sim.drive(driver, level(d >> bit & 1 != 0));
    }
    (controls, pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Drive every D to `byte`, bit 0 on 1D.
fn set_d(cx: TaskCx, controls: Controls, byte: u8) {
    for (bit, driver) in controls.d.into_iter().enumerate() {
        cx.drive(driver, level(byte >> bit & 1 != 0));
    }
}

/// Latch `byte`: set D, pulse LE high, and hold D a while after.
async fn latch(cx: TaskCx, controls: Controls, byte: u8) {
    set_d(cx, controls, byte);
    cx.delay(HALF).await;
    cx.drive(controls.le, Drive::High);
    cx.delay(HALF).await;
    cx.drive(controls.le, Drive::Low);
    cx.delay(HALF).await;
}

/// What Q shows, bit 0 from 1Q, or `None` while any is not a plain 0 or 1.
fn shown(cx: TaskCx, pins: Pins) -> Option<u8> {
    pins.q
        .iter()
        .enumerate()
        .try_fold(0, |byte, (bit, &net)| Some(byte | u8::from(cx.level(net).bit()?) << bit))
}

/// One latch of a 74HC573, with OE, LE and its D, and its Q, on the nets
/// a bench gives, and the other pins on nets of their own.
fn one_latch(timing: Timing, latch: usize) -> impl Fn(&mut Builder, [NetId; 3], [NetId; 1]) {
    move |sim, [oe, le, d], [q]| {
        let mut pins = Pins {
            oe,
            le,
            d: std::array::from_fn(|index| sim.add_net(format!("{}D", index + 1))),
            q: std::array::from_fn(|index| sim.add_net(format!("{}Q", index + 1))),
        };
        pins.d[latch] = d;
        pins.q[latch] = q;
        add(sim, pins, timing);
    }
}

/// While LE is high, Q follows D, and while OE is high, Q is in the
/// high-impedance state.
///
/// Table 8-1: with OE low and LE high, Q takes D. With OE high, Q is Hi-Z,
/// whatever LE and D do.
#[test]
fn each_latch_is_transparent_while_le_is_high() {
    use Drive::{High as H, Low as L};
    for latch in 0..8 {
        let chip = one_latch(Timing::TYPICAL_4V5, latch);
        assert_eq!(settled(&chip, [L, H, H]), [Level::High]);
        assert_eq!(settled(&chip, [L, H, L]), [Level::Low]);
        for le in [L, H] {
            for d in [L, H] {
                assert_eq!(settled(&chip, [H, le, d]), [Level::Floating]);
            }
        }
    }
}

/// While LE is low, Q holds what D was when LE fell, whatever D does.
///
/// Table 8-1: with OE low and LE low, Q is Q0.
#[test]
fn a_latch_holds_d_from_when_le_fell() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, 0, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        latch(cx, controls, 0xa5).await;
        set_d(cx, controls, 0x3c);
        cx.delay(HALF).await;
        let held = shown(cx, pins);
        latch(cx, controls, 0x3c).await;
        (held, shown(cx, pins))
    });
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), (Some(0xa5), Some(0x3c)));
}

/// The latches take new data while the outputs are off, and show it once OE is
/// low again.
///
/// Section 8.1: "OE does not affect the internal operations of the latches. Old
/// data can be retained or new data can be entered while the outputs are in the
/// high-impedance state."
#[test]
fn the_latches_take_data_while_the_outputs_are_off() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, 0, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        cx.drive(controls.oe, Drive::High);
        latch(cx, controls, 0x81).await;
        let off = cx.level(pins.q[0]);
        cx.drive(controls.oe, Drive::Low);
        cx.delay(HALF).await;
        (off, shown(cx, pins))
    });
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), (Level::Floating, Some(0x81)));
}

/// Until LE has been high, enabled outputs are driven to a level nobody knows.
///
/// The datasheet does not say what the latches hold after power-up.
#[test]
fn nobody_knows_what_the_latches_hold_until_le_is_high() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, 0xff, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.le, Drive::High);
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    let loaded = HALF + ns(27);
    for net in pins.q {
        assert_eq!(sim.nets().history(net), [(Time::ZERO, Level::Unknown), (loaded, Level::High)]);
    }
}

/// While LE floats, nobody knows what the latches hold.
///
/// Nobody knows whether they follow D. The datasheet does not describe a
/// floating input.
#[test]
fn a_floating_le_loses_the_latches() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, 0, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        latch(cx, controls, 0x0f).await;
        let held = shown(cx, pins);
        cx.drive(controls.le, Drive::HighZ);
        cx.delay(HALF).await;
        (held, cx.level(pins.q[0]))
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), (Some(0x0f), Level::Unknown));
}

/// A D driven to a level nobody knows is latched as a bit nobody knows.
#[test]
fn an_unknown_d_is_latched_as_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, 0, rails);
    sim.drive(controls.d[3], Drive::Unknown);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.le, Drive::High);
        cx.delay(HALF).await;
        cx.drive(controls.le, Drive::Low);
        cx.delay(HALF).await;
        [2, 3].map(|bit| cx.level(pins.q[bit]))
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), [Level::Low, Level::Unknown]);
}

/// Q follows D, LE and OE after the propagation, enable and disable delays.
///
/// Section 6.7: at VCC = 4.5 V and 50 pF, tpd from D to Q, 26 ns typical, from
/// LE to Q, 27 ns, ten from OE, 24 ns, and tdis from OE, 23 ns. For the
/// SN74HC573A, at most 44 ns, 44 ns, 38 ns and 38 ns.
#[test]
fn outputs_follow_after_their_delays() {
    for (timing, d_to_q, le_to_q, ten, tdis) in
        [(Timing::TYPICAL_4V5, 26, 27, 24, 23), (Timing::MAX_SN74_4V5, 44, 44, 38, 38)]
    {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, 0, rails);
        let task = sim.build(controls.bench).spawn(move |cx| async move {
            // LE rises with D high: Q follows LE. D falls while LE is high:
            // Q follows D. Then OE turns Q off and on again.
            latch(cx, controls, 0).await;
            set_d(cx, controls, 1);
            cx.delay(HALF).await;
            let le_rose = cx.now();
            cx.drive(controls.le, Drive::High);
            cx.delay(HALF).await;
            let d_fell = cx.now();
            set_d(cx, controls, 0);
            cx.delay(HALF).await;
            let off = cx.now();
            cx.drive(controls.oe, Drive::High);
            cx.delay(HALF).await;
            let on = cx.now();
            cx.drive(controls.oe, Drive::Low);
            [le_rose, d_fell, off, on]
        });
        assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
        let [le_rose, d_fell, off, on] = sim.take_result(&task).unwrap();
        let history = sim.nets().history(pins.q[0]);
        assert_eq!(
            history[history.len() - 4..],
            [
                (le_rose + ns(le_to_q), Level::High),
                (d_fell + ns(d_to_q), Level::Low),
                (off + ns(tdis), Level::Floating),
                (on + ns(ten), Level::Low)
            ]
        );
    }
}

/// Another driver on a bus that an output drives is a contention, also while OE
/// floats.
///
/// Section 8.1: when enabled, the outputs are in "a normal logic state (high or
/// low logic levels)". It asks for a pull-up on OE "To ensure the
/// high-impedance state during power up or power down", so an output whose OE
/// floats may drive.
#[test]
fn driving_a_bus_with_another_driver_is_a_contention() {
    for oe in [Drive::Low, Drive::HighZ] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, 0, rails);
        sim.drive(controls.oe, oe);
        let other = sim.build(controls.bench).add_driver(pins.q[4], Electrical::PLACEHOLDER);
        sim.schedule_drive(other, Drive::Low, Time::from_us(1));
        let found = Fault::Component {
            component: u1(),
            fault: ComponentFault::Finding {
                kind: FindingKind::Contention,
                net: Some("5Q".into()),
                time: Time::from_us(1),
                by: "5Q",
            },
        };
        assert_eq!(sim.run_until(Time::from_us(2)), Err(found));
    }
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74HC573".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// A D that floats when LE falls is a finding.
///
/// On hardware, the latch holds noise. The datasheet does not describe a
/// floating input.
#[test]
fn latching_a_floating_d_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_4V5, 0, rails);
    sim.drive(controls.d[6], Drive::HighZ);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.le, Drive::High);
        cx.delay(HALF).await;
        cx.drive(controls.le, Drive::Low);
    });
    let at = HALF * 2;
    assert_eq!(sim.run_until(Time::from_us(1)), found(FindingKind::FloatingInput, "7D", at, "7D"));
}

// ---- timing requirements: section 6.6, at 4.5 V ----

/// The edge every timing test latches at.
const EDGE: Time = ns(300);

/// Run a script against a bench with `timing`, every D low, until 2 us.
fn run_bench<F>(
    timing: Timing,
    script: impl FnOnce(TaskCx, Controls) -> F + Send + 'static,
) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, timing, 0, rails);
    sim.build(controls.bench).spawn(move |cx| script(cx, controls));
    sim.run_until(Time::from_us(2))
}

/// LE high from `rise` to `EDGE`, and 2D rising at `d`.
fn le_and_d(timing: Timing, rise: Time, d: Time) -> Result<Stop, Fault> {
    run_bench(timing, move |cx, c| async move {
        let mut events =
            [(rise, c.le, Drive::High), (EDGE, c.le, Drive::Low), (d, c.d[1], Drive::High)];
        events.sort_by_key(|&(at, _, _)| at);
        for (at, driver, drive) in events {
            cx.delay(at - cx.now()).await;
            cx.drive(driver, drive);
        }
    })
}

/// An LE pulse shorter than 16 ns, or 20 ns for the SN74HC573A, is a finding.
///
/// Section 6.6: tw, LE high, at 4.5 V: 16 ns at 25 °C, and 20 ns for the
/// SN74HC573A.
#[test]
fn le_pulses_must_last() {
    let (kind, by) = (FindingKind::PulseDuration, "LE high");
    for (timing, width) in [(Timing::TYPICAL_4V5, 16), (Timing::MAX_SN74_4V5, 20)] {
        assert_eq!(le_and_d(timing, EDGE - ns(width), HALF), OK);
        assert_eq!(le_and_d(timing, EDGE - ns(width - 1), HALF), found(kind, "LE", EDGE, by));
    }
}

/// D that changes less than 10 ns before LE falls (13 ns for the SN74HC573A) or
/// 5 ns after is a finding.
///
/// Section 6.6, at 4.5 V: tsu, data before LE↓, 10 ns at 25 °C, and 13 ns for
/// the SN74HC573A. th, data after LE↓, 5 ns for both.
#[test]
fn d_must_be_steady_around_le_falling() {
    let (setup, hold) = (FindingKind::SetupTime, FindingKind::HoldTime);
    for (timing, tsu) in [(Timing::TYPICAL_4V5, 10), (Timing::MAX_SN74_4V5, 13)] {
        let d = |at| le_and_d(timing, HALF, at);
        assert_eq!(d(EDGE - ns(tsu)), OK);
        let by = "2D before LE↓";
        assert_eq!(d(EDGE - ns(tsu - 1)), found(setup, "2D", EDGE, by));
        assert_eq!(d(EDGE), found(setup, "2D", EDGE, by));
        let by = "2D after LE↓";
        assert_eq!(d(EDGE + ns(4)), found(hold, "2D", EDGE + ns(4), by));
        assert_eq!(d(EDGE + ns(5)), OK);
    }
}

/// Section 6.6, the SN74HC573A at 2 V: LE high for 100 ns, and D steady from
/// 63 ns before LE↓ to 24 ns after it.
#[test]
fn at_2_v_the_sn74hc573a_asks_for_more() {
    let timing = Timing { requirements: super::Requirements::SN74_2V, ..Timing::MAX_SN74_4V5 };
    let edge = |rise, d| le_and_d(timing, rise, d);
    assert_eq!(edge(EDGE - ns(100), EDGE - ns(63)), OK);
    let (setup, hold) = (FindingKind::SetupTime, FindingKind::HoldTime);
    let short = found(FindingKind::PulseDuration, "LE", EDGE, "LE high");
    assert_eq!(edge(EDGE - ns(99), EDGE - ns(63)), short);
    let late = found(setup, "2D", EDGE, "2D before LE↓");
    assert_eq!(edge(EDGE - ns(100), EDGE - ns(62)), late);
    let early = found(hold, "2D", EDGE + ns(23), "2D after LE↓");
    assert_eq!(edge(EDGE - ns(100), EDGE + ns(23)), early);
    assert_eq!(edge(EDGE - ns(100), EDGE + ns(24)), OK);
}

/// Section 5: OE on pin 1, 1D to 8D on 2 to 9, LE on 11 and 8Q to 1Q on 12 to
/// 19, with GND on 10 and VCC on 20.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74HC573A, pinout};

    let wiring = SN74HC573A.wiring(package_nets(SN74HC573A.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!([pins.oe, pins.le].map(pin_number), [1, 11]);
    assert_eq!(pins.d.map(pin_number), [2, 3, 4, 5, 6, 7, 8, 9]);
    assert_eq!(pins.q.map(pin_number), [19, 18, 17, 16, 15, 14, 13, 12]);
    check_pinout(SN74HC573A.package(), [pins.oe, pins.le].into_iter().chain(pins.d).chain(pins.q));
}

/// Section 6.7: each delay at 2 V and at 4.5 V, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};

    use super::{Requirements, SN74_2V, SN74_4V5, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param, requirements| {
        Timing::of(&Parameters::new(table).params(param), requirements, &sim)
    };
    let requirements = Requirements::SN74_4V5;
    let typical = of(SN74_4V5, Param::Typical, requirements);
    assert_eq!(typical, Timing { requirements, ..Timing::TYPICAL_4V5 });
    assert_eq!(of(SN74_4V5, Param::Maximum, requirements), Timing::MAX_SN74_4V5);

    let requirements = Requirements::SN74_2V;
    let typical =
        Timing { d_to_q: ns(77), le_to_q: ns(87), enable: ns(68), disable: ns(47), requirements };
    assert_eq!(of(SN74_2V, Param::Typical, requirements), typical);
    let maximum = Timing {
        d_to_q: ns(220),
        le_to_q: ns(220),
        enable: ns(190),
        disable: ns(190),
        requirements,
    };
    assert_eq!(of(SN74_2V, Param::Maximum, requirements), maximum);
}
