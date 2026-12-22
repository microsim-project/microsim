//! Tests cite Texas Instruments' CDx4HC374 datasheet, SCHS183 rev E, for the
//! CD74HCT574.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{Pins, Timing, add};
use microsim_logic::testing::settled;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level: well over every minimum and delay in
/// sections 5.5 and 5.6.
const HALF: Time = ns(100);

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    oe: DriverId,
    cp: DriverId,
    d: [DriverId; 8],
}

/// A 74HCT574 with `timing`, its inputs driven from a bench: OE and CP low from
/// the start, and every D as `d` gives, bit 0 on D0.
fn bench(sim: &mut Sim, timing: Timing, d: u8, rails: Rails) -> (Controls, Pins) {
    let mut net = |name: String| sim.add_net(name);
    let pins = Pins {
        oe: net("OE".into()),
        cp: net("CP".into()),
        d: std::array::from_fn(|index| net(format!("D{index}"))),
        q: std::array::from_fn(|index| net(format!("Q{index}"))),
    };
    let u1 = sim.add_component("U1", Some("74HCT574"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controls = Controls {
        bench,
        oe: sim.build(bench).add_driver(pins.oe, Electrical::PLACEHOLDER),
        cp: sim.build(bench).add_driver(pins.cp, Electrical::PLACEHOLDER),
        d: pins.d.map(|net| sim.build(bench).add_driver(net, Electrical::PLACEHOLDER)),
    };
    sim.drive(controls.oe, Drive::Low);
    sim.drive(controls.cp, Drive::Low);
    for (bit, driver) in controls.d.into_iter().enumerate() {
        sim.drive(driver, level(d >> bit & 1 != 0));
    }
    (controls, pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// Drive every D to `byte`, bit 0 on D0.
fn set_d(cx: TaskCx, controls: Controls, byte: u8) {
    for (bit, driver) in controls.d.into_iter().enumerate() {
        cx.drive(driver, level(byte >> bit & 1 != 0));
    }
}

/// Clock in `byte`: set D, pulse CP high, and hold D a while after.
async fn clock(cx: TaskCx, controls: Controls, byte: u8) {
    set_d(cx, controls, byte);
    cx.delay(HALF).await;
    cx.drive(controls.cp, Drive::High);
    cx.delay(HALF).await;
    cx.drive(controls.cp, Drive::Low);
    cx.delay(HALF).await;
}

/// What Q shows, bit 0 from Q0, or `None` while any is not a plain 0 or 1.
fn shown(cx: TaskCx, pins: Pins) -> Option<u8> {
    pins.q
        .iter()
        .enumerate()
        .try_fold(0, |byte, (bit, &net)| Some(byte | u8::from(cx.level(net).bit()?) << bit))
}

/// One flip-flop of a 74HCT574, with OE and its D, and its Q, on the nets a
/// bench gives. CP rises once, after `HALF`, and the other D are low.
fn one_flip_flop(timing: Timing, bit: usize) -> impl Fn(&mut Builder, [NetId; 2], [NetId; 1]) {
    move |sim, [oe, d], [q]| {
        let cp = sim.add_net("CP");
        let mut pins = Pins {
            oe,
            cp,
            d: std::array::from_fn(|index| sim.add_net(format!("D{index}"))),
            q: std::array::from_fn(|index| sim.add_net(format!("Q{index}"))),
        };
        // The board ties the other D to its supply, and a clock of its own
        // drives CP.
        let rails = sim.rails(sim.component()).unwrap();
        let mut supply = sim.build_component("supply", None).on(rails);
        for (index, &net) in pins.d.iter().enumerate() {
            if index != bit {
                let driver = supply.add_driver(net, Electrical::PLACEHOLDER);
                supply.drive(driver, Drive::Low);
            }
        }
        pins.d[bit] = d;
        pins.q[bit] = q;
        add(sim, pins, timing);
        let mut clock = sim.build_component("clock", None).on(rails);
        let driver = clock.add_driver(cp, Electrical::PLACEHOLDER);
        clock.drive(driver, Drive::Low);
        clock.schedule_drive(driver, Drive::High, HALF);
    }
}

/// On a rising edge of CP, each flip-flop takes its D, and while OE is high, Q
/// is in the high-impedance state.
///
/// Table 7-1: with OE low, on CP↑, Q takes D. With OE high, Q is Z, whatever CP
/// and D do.
#[test]
fn each_flip_flop_takes_d_on_a_rising_edge() {
    use Drive::{High as H, Low as L};
    for bit in 0..8 {
        let chip = one_flip_flop(Timing::TYPICAL_5V, bit);
        assert_eq!(settled(&chip, [L, H]), [Level::High]);
        assert_eq!(settled(&chip, [L, L]), [Level::Low]);
        for d in [L, H] {
            assert_eq!(settled(&chip, [H, d]), [Level::Floating]);
        }
    }
}

/// Between rising edges, Q holds what D was at the last one, whatever D and a
/// falling CP do.
///
/// Table 7-1: with OE low and CP low, Q is Q0.
#[test]
fn the_register_holds_between_rising_edges() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        clock(cx, controls, 0xa5).await;
        set_d(cx, controls, 0x3c);
        cx.delay(HALF).await;
        let held = shown(cx, pins);
        clock(cx, controls, 0x3c).await;
        (held, shown(cx, pins))
    });
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), (Some(0xa5), Some(0x3c)));
}

/// The flip-flops take new data while the outputs are off, and show it once OE
/// is low again.
///
/// Section 7.1: "The output enable (OE) controls the 3-state outputs and is
/// independent of the register operation."
#[test]
fn the_register_takes_data_while_the_outputs_are_off() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        cx.drive(controls.oe, Drive::High);
        clock(cx, controls, 0x81).await;
        let off = cx.level(pins.q[0]);
        cx.drive(controls.oe, Drive::Low);
        cx.delay(HALF).await;
        (off, shown(cx, pins))
    });
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), (Level::Floating, Some(0x81)));
}

/// Until CP has risen, enabled outputs are driven to a level nobody knows.
///
/// The datasheet does not say what the flip-flops hold after power-up.
#[test]
fn nobody_knows_what_the_register_holds_until_cp_rises() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0xff, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.cp, Drive::High);
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    let loaded = HALF + ns(15);
    for net in pins.q {
        assert_eq!(sim.nets().history(net), [(Time::ZERO, Level::Unknown), (loaded, Level::High)]);
    }
}

/// While CP floats, nobody knows what the register holds, until CP rises from
/// low again.
///
/// Nobody knows whether CP rose. Section 9.1: inputs "must not ever be left
/// floating".
#[test]
fn a_floating_cp_loses_the_register() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        clock(cx, controls, 0x0f).await;
        let held = shown(cx, pins);
        cx.drive(controls.cp, Drive::HighZ);
        cx.delay(HALF).await;
        let floating = cx.level(pins.q[0]);
        cx.drive(controls.cp, Drive::Low);
        cx.delay(HALF).await;
        let low = cx.level(pins.q[0]);
        clock(cx, controls, 0x0f).await;
        (held, floating, low, shown(cx, pins))
    });
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
    let result = sim.take_result(&task).unwrap();
    assert_eq!(result, (Some(0x0f), Level::Unknown, Level::Unknown, Some(0x0f)));
}

/// A D driven to a level nobody knows is clocked in as a bit nobody knows.
#[test]
fn an_unknown_d_is_clocked_in_as_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.drive(controls.d[3], Drive::Unknown);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.cp, Drive::High);
        cx.delay(HALF).await;
        [2, 3].map(|bit| cx.level(pins.q[bit]))
    });
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), [Level::Low, Level::Unknown]);
}

/// Q follows CP and OE after the propagation, enable and disable delays.
///
/// Section 5.6, HCT types: at VCC = 5 V and 15 pF, tPLH and tPHL from CP to Q
/// 15 ns typical, tPZL and tPZH 12 ns, tPLZ and tPHZ 11 ns. At VCC = 4.5 V and
/// 50 pF, at most 33 ns, 30 ns and 28 ns at 25 °C, 41 ns, 38 ns and 35 ns over
/// −40 °C to 85 °C, and 50 ns, 45 ns and 42 ns over −55 °C to 125 °C.
#[test]
fn outputs_follow_after_their_delays() {
    let cases = [
        (Timing::TYPICAL_5V, 15, 12, 11),
        (Timing::MAX_25C_4V5, 33, 30, 28),
        (Timing::MAX_85C_4V5, 41, 38, 35),
        (Timing::MAX_125C_4V5, 50, 45, 42),
    ];
    for (timing, tpd, ten, tdis) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, 0, rails);
        let task = sim.build(controls.bench).spawn(move |cx| async move {
            // Clock in 0, then 1, then 0: Q rises and falls after CP. Then OE
            // turns Q off and on again.
            clock(cx, controls, 0).await;
            set_d(cx, controls, 1);
            cx.delay(HALF).await;
            let rose = cx.now();
            cx.drive(controls.cp, Drive::High);
            cx.delay(HALF).await;
            cx.drive(controls.cp, Drive::Low);
            set_d(cx, controls, 0);
            cx.delay(HALF).await;
            let fell = cx.now();
            cx.drive(controls.cp, Drive::High);
            cx.delay(HALF).await;
            let off = cx.now();
            cx.drive(controls.oe, Drive::High);
            cx.delay(HALF).await;
            let on = cx.now();
            cx.drive(controls.oe, Drive::Low);
            [rose, fell, off, on]
        });
        assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
        let [rose, fell, off, on] = sim.take_result(&task).unwrap();
        let history = sim.nets().history(pins.q[0]);
        assert_eq!(
            history[history.len() - 4..],
            [
                (rose + ns(tpd), Level::High),
                (fell + ns(tpd), Level::Low),
                (off + ns(tdis), Level::Floating),
                (on + ns(ten), Level::Low)
            ]
        );
    }
}

/// Another driver on a bus that an output drives is a contention, also while OE
/// floats.
///
/// Section 5.4: an enabled output drives both high and low, with its VOH and
/// VOL.
#[test]
fn driving_a_bus_with_another_driver_is_a_contention() {
    for oe in [Drive::Low, Drive::HighZ] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
        sim.drive(controls.oe, oe);
        let other = sim.build(controls.bench).add_driver(pins.q[4], Electrical::PLACEHOLDER);
        sim.schedule_drive(other, Drive::Low, Time::from_us(1));
        let found = Fault::Component {
            component: u1(),
            fault: ComponentFault::Finding {
                kind: FindingKind::Contention,
                net: Some("Q4".into()),
                time: Time::from_us(1),
                by: "Q4",
            },
        };
        assert_eq!(sim.run_until(Time::from_us(2)), Err(found));
    }
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74HCT574".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// A D that floats when CP rises is a finding.
///
/// Section 9.1: inputs "must not ever be left floating".
#[test]
fn clocking_in_a_floating_d_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.drive(controls.d[6], Drive::HighZ);
    sim.schedule_drive(controls.cp, Drive::High, HALF);
    assert_eq!(
        sim.run_until(Time::from_us(1)),
        found(FindingKind::FloatingInput, "D6", HALF, "D6")
    );
}

// ---- timing requirements: section 5.5, HCT types, at 4.5 V ----

/// The edge every timing test clocks at.
const EDGE: Time = ns(300);

/// An input the bench drives at a time: when, which, and to what.
type Event = (Time, fn(Controls) -> DriverId, Drive);

/// Drive the inputs of a bench with `timing` at the times given, until 2 us.
fn events(timing: Timing, events: Vec<Event>) -> Result<Stop, Fault> {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, timing, 0, rails);
    for (at, driver, drive) in events {
        sim.schedule_drive(driver(controls), drive, at);
    }
    sim.run_until(Time::from_us(2))
}

fn cp(controls: Controls) -> DriverId {
    controls.cp
}

fn d1(controls: Controls) -> DriverId {
    controls.d[1]
}

/// A CP pulse, high or low, shorter than 16 ns at 25 °C, 20 ns to 85 °C or 24
/// ns to 125 °C, is a finding.
///
/// Section 5.5, HCT types, at 4.5 V: tW, clock pulse width, 16 ns, 20 ns and 24
/// ns.
#[test]
fn clock_pulses_must_last() {
    use Drive::{High, Low};
    let kind = FindingKind::PulseDuration;
    let cases = [(Timing::MAX_25C_4V5, 16), (Timing::MAX_85C_4V5, 20), (Timing::MAX_125C_4V5, 24)];
    for (timing, width) in cases {
        let high = |width| events(timing, vec![(EDGE, cp, High), (EDGE + ns(width), cp, Low)]);
        assert_eq!(high(width), OK);
        let at = EDGE + ns(width - 1);
        assert_eq!(high(width - 1), found(kind, "CP", at, "CP high"));
        // A low pulse between two rising edges far enough apart for the clock
        // frequency.
        let low = |width| {
            let fall = EDGE + ns(100);
            events(timing, vec![(EDGE, cp, High), (fall, cp, Low), (fall + ns(width), cp, High)])
        };
        assert_eq!(low(width), OK);
        let at = EDGE + ns(100 + width - 1);
        assert_eq!(low(width - 1), found(kind, "CP", at, "CP low"));
    }
}

/// At 25 °C, rising edges of CP closer than for 30 MHz are a finding, though
/// each pulse lasts 16 ns.
///
/// Section 5.5, HCT types, at 4.5 V and 25 °C: fMAX 30 MHz, tW 16 ns. Two
/// pulses of 16 ns make 31.25 MHz.
#[test]
fn the_clock_must_not_be_too_fast() {
    use Drive::{High, Low};
    let clock = |low| {
        let fall = EDGE + ns(16);
        events(
            Timing::MAX_25C_4V5,
            vec![(EDGE, cp, High), (fall, cp, Low), (fall + ns(low), cp, High)],
        )
    };
    assert_eq!(clock(18), OK);
    let by = "CP frequency";
    assert_eq!(clock(17), found(FindingKind::ClockFrequency, "CP", EDGE + ns(33), by));
}

/// D that changes less than 12 ns before CP rises (15 ns to 85 °C, 18 ns to 125
/// °C) or 5 ns after is a finding.
///
/// Section 5.5, HCT types, at 4.5 V: tSU, data to clock, 12 ns, 15 ns and 18
/// ns. tH, data to clock, 5 ns at each temperature.
#[test]
fn d_must_be_steady_around_cp_rising() {
    let (setup, hold) = (FindingKind::SetupTime, FindingKind::HoldTime);
    let cases = [(Timing::MAX_25C_4V5, 12), (Timing::MAX_85C_4V5, 15), (Timing::MAX_125C_4V5, 18)];
    for (timing, tsu) in cases {
        let d = |at| events(timing, vec![(EDGE, cp, Drive::High), (at, d1, Drive::High)]);
        assert_eq!(d(EDGE - ns(tsu)), OK);
        let by = "D1 before CP↑";
        assert_eq!(d(EDGE - ns(tsu - 1)), found(setup, "D1", EDGE, by));
        let by = "D1 after CP↑";
        assert_eq!(d(EDGE + ns(4)), found(hold, "D1", EDGE + ns(4), by));
        assert_eq!(d(EDGE + ns(5)), OK);
    }
}

/// The CD74HCT574's DW, N and PW packages put OE on pin 1, D0 to D7 on 2 to 9,
/// CP on 11 and Q7 to Q0 on 12 to 19, with GND on 10 and VCC on 20.
///
/// Section 4, the HC(T) 574's J, DW, N or PW package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{CD74HCT574, pinout};

    let wiring = CD74HCT574.wiring(package_nets(CD74HCT574.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!([pins.oe, pins.cp].map(pin_number), [1, 11]);
    assert_eq!(pins.d.map(pin_number), [2, 3, 4, 5, 6, 7, 8, 9]);
    assert_eq!(pins.q.map(pin_number), [19, 18, 17, 16, 15, 14, 13, 12]);
    check_pinout(CD74HCT574.package(), [pins.oe, pins.cp].into_iter().chain(pins.d).chain(pins.q));
}

/// Section 5.6: each delay, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};

    use super::{CD74_4V5, Requirements, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param, requirements| {
        Timing::of(&Parameters::new(table).params(param), requirements, &sim)
    };
    let requirements = Requirements::AT_85C_4V5;
    let typical = of(CD74_4V5, Param::Typical, requirements);
    assert_eq!(typical, Timing { requirements, ..Timing::TYPICAL_5V });
    assert_eq!(of(CD74_4V5, Param::Maximum, requirements), Timing::MAX_85C_4V5);
}
