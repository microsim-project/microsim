//! Tests cite Texas Instruments' SN74LS273 datasheet, SDLS090, by page, as it
//! has no section numbers.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};
use std::future::Future;

use super::{Pins, Timing, add};
use microsim_logic::testing::contenders;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level: well over every minimum and delay on
/// pages 4 and 5.
const HALF: Time = ns(100);

/// The drivers a bench holds on a chip's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    clr: DriverId,
    clk: DriverId,
    d: [DriverId; 8],
}

/// A 74LS273 with `timing`, its inputs driven from a bench: CLR high and CLK
/// low from the start, and every D as `d` gives, bit 0 on 1D.
fn bench(sim: &mut Sim, timing: Timing, d: u8, rails: Rails) -> (Controls, Pins) {
    let mut net = |name: String| sim.add_net(name);
    let pins = Pins {
        clr: net("CLR".into()),
        clk: net("CLK".into()),
        d: std::array::from_fn(|index| net(format!("{}D", index + 1))),
        q: std::array::from_fn(|index| net(format!("{}Q", index + 1))),
    };
    let u1 = sim.add_component("U1", Some("74LS273"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controls = Controls {
        bench,
        clr: sim.build(bench).add_driver(pins.clr, Electrical::PLACEHOLDER),
        clk: sim.build(bench).add_driver(pins.clk, Electrical::PLACEHOLDER),
        d: pins.d.map(|net| sim.build(bench).add_driver(net, Electrical::PLACEHOLDER)),
    };
    sim.drive(controls.clr, Drive::High);
    sim.drive(controls.clk, Drive::Low);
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

/// Clock `byte` in: set D, raise CLK after `HALF`, and lower it after another.
async fn clock_in(cx: TaskCx, controls: Controls, byte: u8) {
    set_d(cx, controls, byte);
    cx.delay(HALF).await;
    cx.drive(controls.clk, Drive::High);
    cx.delay(HALF).await;
    cx.drive(controls.clk, Drive::Low);
}

/// What Q shows, bit 0 from 1Q, or `None` while any is not a plain 0 or 1.
fn shown(sim: &Sim, pins: Pins, at: Time) -> Option<u8> {
    pins.q.iter().enumerate().try_fold(0, |byte, (bit, &net)| {
        Some(byte | u8::from(sim.nets().level_at(net, at).bit()?) << bit)
    })
}

/// When Q of `bit` last changed, and to what.
fn last_change(sim: &Sim, pins: Pins, bit: usize) -> (Time, Level) {
    *sim.nets().history(pins.q[bit]).last().expect("never empty")
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74LS273".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// Until the flip-flops are clocked or cleared, every Q is driven to a level
/// nobody knows.
///
/// The datasheet does not say what the flip-flops hold after power-up.
#[test]
fn nobody_knows_what_the_flip_flops_hold_until_clocked_or_cleared() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (_, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0x5a, rails);
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for net in pins.q {
        assert_eq!(sim.nets().level_at(net, Time::from_us(1)), Level::Unknown);
    }
}

/// On a rising edge of CLK while CLR is high, each Q takes its D, after the
/// delays from CLK.
///
/// Page 1, function table: with CLEAR high, on CLOCK ↑ Q takes D. Page 5,
/// switching characteristics of the SN74LS273 at VCC = 5 V and 25 °C, from
/// clock: tPLH 17 ns typical and 27 ns at most, tPHL 18 ns and 27 ns.
#[test]
fn the_rising_clock_edge_takes_d() {
    for (timing, [rise, fall]) in [(Timing::TYPICAL_5V, [17, 18]), (Timing::MAX_5V, [27, 27])] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, 0, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            clock_in(cx, controls, 0xa5).await;
            clock_in(cx, controls, 0x5a).await;
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        // The first edge, at 100 ns, takes 0xa5. The second, at 300 ns, takes
        // 0x5a.
        assert_eq!(shown(&sim, pins, ns(299)), Some(0xa5));
        assert_eq!(shown(&sim, pins, Time::from_us(1)), Some(0x5a));
        assert_eq!(last_change(&sim, pins, 0), (ns(300 + fall), Level::Low));
        assert_eq!(last_change(&sim, pins, 1), (ns(300 + rise), Level::High));
    }
}

/// While CLK is high or low, D has no effect on Q.
///
/// Page 1, function table: with CLEAR high and CLOCK low, Q is Q0. Description:
/// "When the clock input is at either the high or low level, the D input signal
/// has no effect at the output."
#[test]
fn d_has_no_effect_between_rising_edges() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        clock_in(cx, controls, 0x0f).await;
        // CLK is low: change D, then raise CLK, change D while it is high, and
        // lower it.
        cx.delay(HALF).await;
        set_d(cx, controls, 0xf0);
        cx.delay(HALF).await;
        cx.drive(controls.clk, Drive::High);
        cx.delay(HALF).await;
        set_d(cx, controls, 0x33);
        cx.delay(HALF).await;
        cx.drive(controls.clk, Drive::Low);
        cx.delay(HALF).await;
        set_d(cx, controls, 0x44);
    });
    assert_eq!(sim.run_until(Time::from_us(2)), OK);
    // 0x0f at 100 ns. 0xf0 at 400 ns. Nothing after.
    assert_eq!(shown(&sim, pins, ns(399)), Some(0x0f));
    assert_eq!(shown(&sim, pins, Time::from_us(2)), Some(0xf0));
}

/// CLR low clears every flip-flop at once, whatever CLK and D do, after the
/// delay from clear.
///
/// Page 1, function table: with CLEAR low, Q is low, CLOCK and D don't care.
/// Page 5, switching characteristics of the SN74LS273 at VCC = 5 V and 25 °C,
/// from clear: tPHL 18 ns typical and 27 ns at most.
#[test]
fn clear_acts_at_once() {
    for (timing, delay) in [(Timing::TYPICAL_5V, 18), (Timing::MAX_5V, 27)] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, 0, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            clock_in(cx, controls, 0xff).await;
            cx.delay(HALF).await;
            cx.drive(controls.clr, Drive::Low);
            // A clock edge while CLR is low does nothing.
            cx.delay(HALF).await;
            cx.drive(controls.clk, Drive::High);
            cx.delay(HALF).await;
            cx.drive(controls.clk, Drive::Low);
            cx.delay(HALF).await;
            cx.drive(controls.clr, Drive::High);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        // CLR falls at 300 ns.
        assert_eq!(shown(&sim, pins, ns(299)), Some(0xff));
        for bit in 0..8 {
            assert_eq!(last_change(&sim, pins, bit), (ns(300 + delay), Level::Low));
        }
    }
}

/// Power-up with CLR low clears the flip-flops.
///
/// Page 1, function table: with CLEAR low, Q is low.
#[test]
fn power_up_with_clr_low_clears() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0xff, rails);
    sim.drive(controls.clr, Drive::Low);
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    assert_eq!(shown(&sim, pins, Time::from_us(1)), Some(0));
}

/// A D driven to a level nobody knows is clocked in as a bit nobody knows.
#[test]
fn an_unknown_d_is_clocked_in_as_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.drive(controls.d[2], Drive::Unknown);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.clk, Drive::High);
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for (bit, net) in pins.q.into_iter().enumerate() {
        let expected = if bit == 2 { Level::Unknown } else { Level::Low };
        assert_eq!(sim.nets().level_at(net, Time::from_us(1)), expected);
    }
}

/// A D that floats at a clock edge is a finding.
///
/// Page 4 gives D a level only below 0.8 V or above 2 V. A TTL input left open
/// tends to read high, but the datasheet does not say so.
#[test]
fn clocking_in_a_floating_d_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.drive(controls.d[6], Drive::HighZ);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.clk, Drive::High);
    });
    let result = sim.run_until(Time::from_us(1));
    assert_eq!(result, found(FindingKind::FloatingInput, "7D", HALF, "7D"));
}

/// While CLR floats, nobody knows what the flip-flops hold, and a clock edge
/// then is a finding.
///
/// Nobody knows whether CLR clears them. The datasheet does not describe a
/// floating input.
#[test]
fn a_floating_clr_loses_the_flip_flops() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, 0, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        clock_in(cx, controls, 0x81).await;
        cx.delay(HALF).await;
        cx.drive(controls.clr, Drive::HighZ);
        cx.delay(HALF).await;
        assert_eq!(cx.level(pins.q[0]), Level::Unknown);
        cx.drive(controls.clk, Drive::High);
    });
    let result = sim.run_until(Time::from_us(1));
    assert_eq!(result, found(FindingKind::FloatingInput, "CLR", ns(400), "CLR"));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 2, schematics of inputs and outputs: each output of the 'LS273 is a
/// totem pole, which drives high and low.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip = |sim: &mut Builder, [clr, clk]: [NetId; 2], q: [NetId; 8]| {
        let d = std::array::from_fn(|index| sim.add_net(format!("{}D", index + 1)));
        add(sim, Pins { clr, clk, d, q }, Timing::TYPICAL_5V);
    };
    let contenders = contenders(chip, [Drive::Low, Drive::Low]);
    assert_eq!(contenders, std::array::from_fn(|q| format!("{}Q", q + 1)));
}

// ---- timing requirements: page 4 ----

/// The edge every timing test clocks at.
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

/// The bench's inputs that timing tests drive.
#[derive(Clone, Copy)]
enum Pin {
    Clr,
    Clk,
    D2,
}

impl Pin {
    fn driver(self, controls: Controls) -> DriverId {
        match self {
            Pin::Clr => controls.clr,
            Pin::Clk => controls.clk,
            Pin::D2 => controls.d[1],
        }
    }
}

/// Drive the bench's inputs at the times given, in order of time.
fn events(timing: Timing, events: Vec<(Time, Pin, Drive)>) -> Result<Stop, Fault> {
    run_bench(timing, move |cx, controls| async move {
        let mut events = events;
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            cx.drive(pin.driver(controls), drive);
        }
    })
}

/// A CLK pulse, high or low, or a CLR pulse, shorter than 20 ns is a finding.
///
/// Page 4, recommended operating conditions of the SN74LS273: tw, width of
/// clock or clear pulse, 20 ns at least.
#[test]
fn clock_and_clear_pulses_must_last() {
    use Drive::{High, Low};
    let kind = FindingKind::PulseDuration;
    for timing in [Timing::TYPICAL_5V, Timing::MAX_5V] {
        // CLK high.
        let high =
            |width| events(timing, vec![(EDGE, Pin::Clk, High), (EDGE + ns(width), Pin::Clk, Low)]);
        assert_eq!(high(20), OK);
        assert_eq!(high(19), found(kind, "CLK", EDGE + ns(19), "CLK high"));
        // CLK low, between two rising edges.
        let low = |width| {
            let fall = EDGE + ns(50);
            let script = vec![
                (EDGE, Pin::Clk, High),
                (fall, Pin::Clk, Low),
                (fall + ns(width), Pin::Clk, High),
            ];
            events(timing, script)
        };
        assert_eq!(low(20), OK);
        assert_eq!(low(19), found(kind, "CLK", EDGE + ns(69), "CLK low"));
        // CLR low.
        let clear =
            |width| events(timing, vec![(EDGE, Pin::Clr, Low), (EDGE + ns(width), Pin::Clr, High)]);
        assert_eq!(clear(20), OK);
        assert_eq!(clear(19), found(kind, "CLR", EDGE + ns(19), "CLR low"));
    }
}

/// D that changes less than 20 ns before CLK rises, or less than 5 ns after, is
/// a finding.
///
/// Page 4, recommended operating conditions of the SN74LS273: tsu, data input,
/// 20 ns before the rising edge of the clock. th, data hold time, 5 ns after
/// it.
#[test]
fn d_must_be_steady_around_the_clock_edge() {
    let (setup, hold) = (FindingKind::SetupTime, FindingKind::HoldTime);
    for timing in [Timing::TYPICAL_5V, Timing::MAX_5V] {
        let d =
            |at| events(timing, vec![(EDGE, Pin::Clk, Drive::High), (at, Pin::D2, Drive::High)]);
        assert_eq!(d(EDGE - ns(20)), OK);
        let by = "2D before CLK↑";
        assert_eq!(d(EDGE - ns(19)), found(setup, "2D", EDGE, by));
        assert_eq!(d(EDGE), found(setup, "2D", EDGE, by));
        let by = "2D after CLK↑";
        assert_eq!(d(EDGE + ns(4)), found(hold, "2D", EDGE + ns(4), by));
        assert_eq!(d(EDGE + ns(5)), OK);
    }
}

/// CLR that returns high less than 25 ns before CLK rises is a finding.
///
/// Page 4, recommended operating conditions of the SN74LS273: tsu, clear
/// inactive state, 25 ns before the rising edge of the clock.
#[test]
fn clr_must_be_inactive_before_the_clock_edge() {
    use Drive::{High, Low};
    let kind = FindingKind::SetupTime;
    for timing in [Timing::TYPICAL_5V, Timing::MAX_5V] {
        let clear = |release| {
            events(
                timing,
                vec![(HALF, Pin::Clr, Low), (release, Pin::Clr, High), (EDGE, Pin::Clk, High)],
            )
        };
        assert_eq!(clear(EDGE - ns(25)), OK);
        let by = "CLR inactive before CLK↑";
        assert_eq!(clear(EDGE - ns(24)), found(kind, "CLR", EDGE, by));
    }
}

/// The SN74LS273's DW and N packages put CLR on pin 1, 1D to 8D on 3, 4, 7, 8,
/// 13, 14, 17 and 18, 1Q to 8Q on 2, 5, 6, 9, 12, 15, 16 and 19, and CLK on 11,
/// with GND on 10 and VCC on 20.
///
/// SDLS090 page 1, the SN74LS273's DW or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74LS273, pinout};

    let wiring = SN74LS273.wiring(package_nets(SN74LS273.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!([pins.clr, pins.clk].map(pin_number), [1, 11]);
    assert_eq!(pins.d.map(pin_number), [3, 4, 7, 8, 13, 14, 17, 18]);
    assert_eq!(pins.q.map(pin_number), [2, 5, 6, 9, 12, 15, 16, 19]);
    check_pinout(SN74LS273.package(), [pins.clr, pins.clk].into_iter().chain(pins.d).chain(pins.q));
}

/// Page 5: each delay, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};

    use super::{Requirements, TABLE, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param, requirements| {
        Timing::of(&Parameters::new(table).params(param), requirements, &sim)
    };
    let requirements = Requirements::SN74LS273;
    let typical = of(TABLE, Param::Typical, requirements);
    assert_eq!(typical, Timing { requirements, ..Timing::TYPICAL_5V });
    assert_eq!(of(TABLE, Param::Maximum, requirements), Timing::MAX_5V);
}
