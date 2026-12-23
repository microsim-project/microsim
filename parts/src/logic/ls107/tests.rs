//! Tests cite Texas Instruments' SN74LS107A datasheet, SDLS036, by page, as it
//! has no section numbers.

use std::future::Future;

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use microsim_core::sim::{Builder, Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{Pins, Timing, add};
use crate::logic::jk::clocked;
use crate::testing::contenders;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level: well over every minimum and delay on
/// page 5.
const HALF: Time = ns(100);

/// The bench's inputs, by flip-flop: 0 for flip-flop 1, 1 for flip-flop 2.
#[derive(Clone, Copy)]
enum Pin {
    J(usize),
    K(usize),
    Clk(usize),
    Clr(usize),
}

/// The drivers a bench holds on a chip's inputs, by flip-flop.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    j: [DriverId; 2],
    k: [DriverId; 2],
    clk: [DriverId; 2],
    clr: [DriverId; 2],
}

impl Controls {
    fn driver(self, pin: Pin) -> DriverId {
        match pin {
            Pin::J(index) => self.j[index],
            Pin::K(index) => self.k[index],
            Pin::Clk(index) => self.clk[index],
            Pin::Clr(index) => self.clr[index],
        }
    }
}

/// A 74LS107 with `timing`, its inputs driven from a bench: CLR high, CLK low
/// and J and K low from the start.
fn bench(sim: &mut Sim, timing: Timing, rails: Rails) -> (Controls, [Pins; 2]) {
    let pins = [1, 2].map(|n| {
        let mut net = |name: &str| sim.add_net(format!("{n}{name}"));
        Pins {
            j: net("J"),
            k: net("K"),
            clk: net("CLK"),
            clr: net("CLR"),
            q: net("Q"),
            q_bar: net("Q̄"),
        }
    });
    let u1 = sim.add_component("U1", Some("74LS107"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let mut driver = |net, drive| {
        let driver = sim.build(bench).add_driver(net, Electrical::PLACEHOLDER);
        sim.drive(driver, drive);
        driver
    };
    let controls = Controls {
        bench,
        j: pins.map(|pins| driver(pins.j, Drive::Low)),
        k: pins.map(|pins| driver(pins.k, Drive::Low)),
        clk: pins.map(|pins| driver(pins.clk, Drive::Low)),
        clr: pins.map(|pins| driver(pins.clr, Drive::High)),
    };
    (controls, pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// One clock pulse on flip-flop `index`: CLK rises after `HALF`, and falls
/// after another.
async fn pulse(cx: TaskCx, controls: Controls, index: usize) {
    cx.delay(HALF).await;
    cx.drive(controls.clk[index], Drive::High);
    cx.delay(HALF).await;
    cx.drive(controls.clk[index], Drive::Low);
}

/// Clear flip-flop `index`: CLR low for `HALF`, then high again.
async fn clear(cx: TaskCx, controls: Controls, index: usize) {
    cx.drive(controls.clr[index], Drive::Low);
    cx.delay(HALF).await;
    cx.drive(controls.clr[index], Drive::High);
}

/// What Q and Q̄ of `pins` show at `at`.
fn outputs(sim: &Sim, pins: Pins, at: Time) -> [Level; 2] {
    [pins.q, pins.q_bar].map(|net| sim.nets().level_at(net, at))
}

/// When `net` last changed, and to what.
fn last_change(sim: &Sim, net: NetId) -> (Time, Level) {
    *sim.nets().history(net).last().expect("never empty")
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74LS107".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// Until a flip-flop is cleared or clocked, Q and Q̄ are driven to levels nobody
/// knows.
///
/// The datasheet does not say what a flip-flop holds after power-up.
#[test]
fn nobody_knows_q_until_cleared_or_clocked() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (_, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    for pins in pins {
        assert_eq!(outputs(&sim, pins, Time::from_us(1)), [Level::Unknown; 2]);
    }
}

/// On a falling edge of CLK, J and K low hold, J high sets, K high resets and
/// both high toggle, after the delay from CLK. A rising edge changes nothing.
///
/// Page 1, 'LS107A function table: CLK ↓ with J and K L L gives Q0, H L gives
/// H, L H gives L, and H H gives "TOGGLE". CLK H gives Q0. Q̄ is the complement.
/// Page 5, switching characteristics at VCC = 5 V and 25 °C, from CLK to Q or
/// Q̄: tPLH and tPHL 15 ns typical and 20 ns at most.
#[test]
fn the_falling_edge_follows_the_function_table() {
    use Level::{High, Low};
    // J, K, and Q after the edge.
    let steps = [
        (true, false, High),
        (false, false, High),
        (false, true, Low),
        (false, false, Low),
        (true, true, High),
        (true, true, Low),
    ];
    for (timing, delay) in [(Timing::TYPICAL_5V, 15), (Timing::MAX_5V, 20)] {
        for index in 0..2 {
            let mut sim = Sim::new();
            let rails = sim.add_rails("VCC", "GND");
            let (controls, pins) = bench(&mut sim, timing, rails);
            sim.build(controls.bench).spawn(move |cx| async move {
                clear(cx, controls, index).await;
                for (j, k, _) in steps {
                    // J and K change half-way through CLK's low, not at its
                    // edge.
                    cx.delay(ns(50)).await;
                    cx.drive(controls.j[index], level(j));
                    cx.drive(controls.k[index], level(k));
                    cx.delay(ns(50)).await;
                    cx.drive(controls.clk[index], Drive::High);
                    cx.delay(HALF).await;
                    cx.drive(controls.clk[index], Drive::Low);
                }
            });
            assert_eq!(sim.run_until(Time::from_us(2)), OK);
            let pins = pins[index];
            // The clear ends at 100 ns, and step n's falling edge is at 300 +
            // 200 n ns.
            for (n, (_, _, q)) in steps.into_iter().enumerate() {
                let edge = ns(300 + 200 * n as u64);
                let q_bar = if q == High { Low } else { High };
                assert_eq!(outputs(&sim, pins, edge + ns(delay)), [q, q_bar], "step {n}");
                // Until the next falling edge, rising edge included, nothing
                // changes.
                assert_eq!(outputs(&sim, pins, edge + ns(199)), [q, q_bar], "step {n}");
            }
            // Step 0 sets Q, step 2 resets it.
            let history = sim.nets().history(pins.q);
            assert!(history.contains(&(ns(300 + delay), High)));
            assert!(history.contains(&(ns(700 + delay), Low)));
            let history = sim.nets().history(pins.q_bar);
            assert!(history.contains(&(ns(300 + delay), Low)));
            assert!(history.contains(&(ns(700 + delay), High)));
        }
    }
}

/// CLR low clears a flip-flop at once, whatever CLK, J and K do, after the
/// delay from CLR.
///
/// Page 1: "When the clear is low, it overrides the clock and data inputs
/// forcing the Q output low and the Q̄ output high." Page 5, from CLR to Q or Q̄:
/// tPLH and tPHL 15 ns typical and 20 ns at most.
#[test]
fn clear_acts_at_once() {
    for (timing, delay) in [(Timing::TYPICAL_5V, 15), (Timing::MAX_5V, 20)] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        sim.build(controls.bench).spawn(move |cx| async move {
            // Set Q at 200 ns.
            cx.drive(controls.j[0], Drive::High);
            pulse(cx, controls, 0).await;
            cx.delay(HALF).await;
            cx.drive(controls.clr[0], Drive::Low);
            // A clock edge while CLR is low does nothing.
            pulse(cx, controls, 0).await;
            cx.delay(HALF).await;
            cx.drive(controls.clr[0], Drive::High);
        });
        assert_eq!(sim.run_until(Time::from_us(1)), OK);
        // CLR falls at 300 ns.
        assert_eq!(last_change(&sim, pins[0].q), (ns(300 + delay), Level::Low));
        assert_eq!(last_change(&sim, pins[0].q_bar), (ns(300 + delay), Level::High));
    }
}

/// The two flip-flops are independent: clocking or clearing one leaves the
/// other as it is.
///
/// Page 1: "These monolithic dual flip-flops are designed so that when the
/// clear is high, the data at the J and K inputs meeting the setup time
/// requirements are transferred to the outputs on the negative-going edge of
/// the clock pulse", each with its own pins.
#[test]
fn the_flip_flops_are_independent() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        clear(cx, controls, 0).await;
        cx.drive(controls.j[0], Drive::High);
        cx.drive(controls.j[1], Drive::High);
        pulse(cx, controls, 0).await;
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    let at = Time::from_us(1);
    assert_eq!(outputs(&sim, pins[0], at), [Level::High, Level::Low]);
    assert_eq!(outputs(&sim, pins[1], at), [Level::Unknown; 2]);
}

/// Where J, K or Q is not known, the next Q is known only if every level they
/// could have gives the same.
///
/// Page 1, 'LS107A function table.
#[test]
fn an_unknown_input_is_clocked_in_where_it_matters() {
    // J unknown, K low: from Q high, hold or set alike.
    assert_eq!(clocked(None, Some(false), Some(true)), Some(true));
    // J unknown, K low: from Q low, hold or set.
    assert_eq!(clocked(None, Some(false), Some(false)), None);
    // K unknown, J low: from Q low, hold or reset alike.
    assert_eq!(clocked(Some(false), None, Some(false)), Some(false));
    // J high, K low: a set, whatever Q was.
    assert_eq!(clocked(Some(true), Some(false), None), Some(true));
    // J and K high: a toggle of a Q nobody knows.
    assert_eq!(clocked(Some(true), Some(true), None), None);
}

/// A J driven to a level nobody knows is clocked in as a bit nobody knows.
///
/// Page 1, 'LS107A function table: from Q low, J high sets and J low holds.
#[test]
fn an_unknown_j_makes_q_unknown() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        clear(cx, controls, 0).await;
        cx.drive(controls.j[0], Drive::Unknown);
        pulse(cx, controls, 0).await;
    });
    assert_eq!(sim.run_until(Time::from_us(1)), OK);
    assert_eq!(outputs(&sim, pins[0], Time::from_us(1)), [Level::Unknown; 2]);
}

/// A J or K that floats when a falling edge samples it is a finding.
///
/// Page 5 gives an input a level only below 0.8 V or above 2 V. A TTL input
/// left open tends to read high, but the datasheet does not say so.
#[test]
fn a_floating_j_or_k_at_a_clock_edge_is_a_finding() {
    let cases = [(Pin::J(0), 0, "1J", "1J"), (Pin::K(1), 1, "2K", "2K")];
    for (pin, index, net, by) in cases {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, _) = bench(&mut sim, Timing::TYPICAL_5V, rails);
        sim.drive(controls.driver(pin), Drive::HighZ);
        sim.build(controls.bench).spawn(move |cx| pulse(cx, controls, index));
        // CLK falls at 200 ns.
        assert_eq!(
            sim.run_until(Time::from_us(1)),
            found(FindingKind::FloatingInput, net, ns(200), by)
        );
    }
}

/// While CLR floats, nobody knows Q, and a falling edge then is a finding.
///
/// Nobody knows whether CLR clears the flip-flop. The datasheet does not
/// describe a floating input.
#[test]
fn a_floating_clr_loses_q() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        clear(cx, controls, 0).await;
        cx.drive(controls.clr[0], Drive::HighZ);
        cx.delay(HALF).await;
        assert_eq!(cx.level(pins[0].q), Level::Unknown);
        assert_eq!(cx.level(pins[0].q_bar), Level::Unknown);
        pulse(cx, controls, 0).await;
    });
    let result = sim.run_until(Time::from_us(1));
    assert_eq!(result, found(FindingKind::FloatingInput, "1CLR", ns(400), "1CLR"));
}

/// Another driver on an output is a contention, as the outputs drive both
/// levels.
///
/// Page 3, schematics of inputs and outputs: each output of the 'LS107A is a
/// totem pole, which drives high and low.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let chip =
        |sim: &mut Builder, [clr1, clr2]: [NetId; 2], [q1, q_bar1, q2, q_bar2]: [NetId; 4]| {
            let mut net = |name: &str| sim.add_net(name);
            let flip_flops =
                [(1, clr1, q1, q_bar1), (2, clr2, q2, q_bar2)].map(|(n, clr, q, q_bar)| Pins {
                    j: net(&format!("{n}J")),
                    k: net(&format!("{n}K")),
                    clk: net(&format!("{n}CLK")),
                    clr,
                    q,
                    q_bar,
                });
            add(sim, flip_flops, Timing::TYPICAL_5V);
        };
    // CLR low, so that every output is driven.
    let contenders = contenders(chip, [Drive::Low; 2]);
    assert_eq!(contenders, ["1Q", "1Q̄", "2Q", "2Q̄"]);
}

// ---- timing requirements: page 5 ----

/// The falling edge every timing test clocks at.
const EDGE: Time = ns(300);

/// Drive the bench's inputs at the times given, in order of time, against a
/// bench with typical timing, until 2 us. CLK rises at `HALF` so that it can
/// fall at `EDGE`.
fn events(events: Vec<(Time, Pin, Drive)>) -> Result<Stop, Fault> {
    run_bench(move |cx, controls| async move {
        let mut events = events;
        events.push((HALF, Pin::Clk(0), Drive::High));
        events.sort_by_key(|&(at, _, _)| at);
        for (at, pin, drive) in events {
            cx.delay(at - cx.now()).await;
            cx.drive(controls.driver(pin), drive);
        }
    })
}

/// Run a script against a bench with typical timing until 2 us.
fn run_bench<F>(script: impl FnOnce(TaskCx, Controls) -> F + Send + 'static) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.build(controls.bench).spawn(move |cx| script(cx, controls));
    sim.run_until(Time::from_us(2))
}

/// A CLK high pulse shorter than 20 ns, or a CLR low pulse shorter than 25 ns,
/// is a finding. A CLK low pulse has no minimum.
///
/// Page 5, recommended operating conditions of the SN74LS107A: tw, CLK high 20
/// ns, CLR low 25 ns. No minimum is given for CLK low.
#[test]
fn clock_and_clear_pulses_must_last() {
    use Drive::{High, Low};
    let kind = FindingKind::PulseDuration;
    // CLK, high from 100 ns, falls at `EDGE`, then rises for a pulse of
    // `width`.
    let high = |width: u64| {
        events(vec![
            (EDGE, Pin::Clk(0), Low),
            (EDGE + ns(100), Pin::Clk(0), High),
            (EDGE + ns(100 + width), Pin::Clk(0), Low),
        ])
    };
    assert_eq!(high(20), OK);
    assert_eq!(high(19), found(kind, "1CLK", EDGE + ns(119), "1CLK high"));
    let low = events(vec![(EDGE, Pin::Clk(0), Low), (EDGE + ns(1), Pin::Clk(0), High)]);
    assert_eq!(low, OK);
    let clear =
        |width| events(vec![(EDGE, Pin::Clr(0), Low), (EDGE + ns(width), Pin::Clr(0), High)]);
    assert_eq!(clear(25), OK);
    assert_eq!(clear(24), found(kind, "1CLR", EDGE + ns(24), "1CLR low"));
}

/// J and K must be steady 20 ns before a falling edge of CLK, and may change at
/// once after it.
///
/// Page 5: tsu, data high or low, 20 ns. th, data after CLK↓, 0 ns.
#[test]
fn j_and_k_must_be_steady_before_the_falling_edge() {
    use Drive::{High, Low};
    let setup = FindingKind::SetupTime;
    let change = |pin, at| events(vec![(EDGE, Pin::Clk(0), Low), (at, pin, High)]);
    assert_eq!(change(Pin::J(0), EDGE - ns(20)), OK);
    let by = "1J before 1CLK↓";
    assert_eq!(change(Pin::J(0), EDGE - ns(19)), found(setup, "1J", EDGE, by));
    assert_eq!(change(Pin::J(0), EDGE + Time::from_ps(1)), OK);
    assert_eq!(change(Pin::K(0), EDGE - ns(20)), OK);
    let by = "1K before 1CLK↓";
    assert_eq!(change(Pin::K(0), EDGE - ns(19)), found(setup, "1K", EDGE, by));
    assert_eq!(change(Pin::K(0), EDGE + Time::from_ps(1)), OK);
}

/// CLR that returns high less than 25 ns before CLK falls is a finding.
///
/// Page 5: tsu, CLR inactive, 25 ns.
#[test]
fn clr_must_be_inactive_before_the_falling_edge() {
    use Drive::{High, Low};
    let clear = |release| {
        events(vec![
            (ns(50), Pin::Clr(0), Low),
            (release, Pin::Clr(0), High),
            (EDGE, Pin::Clk(0), Low),
        ])
    };
    assert_eq!(clear(EDGE - ns(25)), OK);
    let by = "1CLR inactive before 1CLK↓";
    assert_eq!(clear(EDGE - ns(24)), found(FindingKind::SetupTime, "1CLR", EDGE, by));
}

/// Falling edges of CLK closer together than 30 MHz allows are a finding, even
/// with every pulse long enough.
///
/// Page 5, recommended operating conditions of the SN74LS107A: fclock 0 to 30
/// MHz, a period of 33.3 ns. tw, CLK high, 20 ns, and no minimum for CLK low.
/// Edge times are rounded down, so cycles at 30 MHz take 33333 or 33334 ps.
#[test]
fn the_clock_must_not_be_faster_than_30_mhz() {
    use Drive::{High, Low};
    let ps = Time::from_ps;
    let period = |period: Time| {
        events(vec![
            (EDGE, Pin::Clk(0), Low),
            (EDGE + ps(1_000), Pin::Clk(0), High),
            (EDGE + period, Pin::Clk(0), Low),
        ])
    };
    assert_eq!(period(ps(33_333)), OK);
    let by = "1CLK frequency";
    assert_eq!(
        period(ps(33_332)),
        found(FindingKind::ClockFrequency, "1CLK", EDGE + ps(33_332), by)
    );
}

/// Only falling edges that clock the flip-flop count towards its clock
/// frequency: not those while CLR is low.
///
/// Page 1: "When the clear is low, it overrides the clock and data inputs".
#[test]
fn edges_while_clear_is_low_do_not_count_towards_the_frequency() {
    use Drive::{High, Low};
    // CLK, high from 100 ns, falls at 200 ns while CLR is low, and again 26 ns
    // later, after CLR has been high for 25 ns.
    let result = events(vec![
        (ns(150), Pin::Clr(0), Low),
        (ns(200), Pin::Clk(0), Low),
        (ns(201), Pin::Clr(0), High),
        (ns(205), Pin::Clk(0), High),
        (ns(226), Pin::Clk(0), Low),
    ]);
    assert_eq!(result, OK);
}

/// The SN74LS107A's D and N packages put 1J, 1Q̄, 1Q and 1K on pins 1 to 4, 2Q
/// and 2Q̄ on 5 and 6, 2J, 2CLK, 2CLR and 2K on 8 to 11, and 1CLK and 1CLR on 12
/// and 13, with GND on 7 and VCC on 14.
///
/// SDLS036 page 1, the SN74LS107A's D or N package, top view.
#[test]
fn the_pinout_follows_the_datasheet() {
    use super::{SN74LS107A, pinout};
    use crate::testing::{check_pinout, package_nets, pin_number};

    let wiring = SN74LS107A.wiring(package_nets(SN74LS107A.package().pins));
    let flip_flops = pinout(&|pin| wiring.pins[pin]);
    let numbers = flip_flops.map(|f| [f.j, f.k, f.clk, f.clr, f.q, f.q_bar].map(pin_number));
    assert_eq!(numbers, [[1, 4, 12, 13, 3, 2], [8, 11, 9, 10, 5, 6]]);
    check_pinout(
        SN74LS107A.package(),
        flip_flops.iter().flat_map(|f| [f.j, f.k, f.clk, f.clr, f.q, f.q_bar]),
    );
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
    let requirements = Requirements::SN74LS107A;
    let typical = of(TABLE, Param::Typical, requirements);
    assert_eq!(typical, Timing { requirements, ..Timing::TYPICAL_5V });
    assert_eq!(of(TABLE, Param::Maximum, requirements), Timing::MAX_5V);
}
