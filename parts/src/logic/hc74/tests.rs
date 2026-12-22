//! Tests cite Texas Instruments' SNx4HC74 datasheet, SCLS094 rev F.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails};
use std::future::Future;

use microsim_core::sim::{Sim, Stop, TaskCx, Time};
use microsim_core::{Component, ComponentFault, ComponentId, Fault, FindingKind};

use super::{Pins, Timing, add};
use microsim_logic::testing::contender;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// How long the bench holds each level of a clock: well over every
/// minimum pulse duration and set-up time in section 6.7.
const HALF: Time = ns(100);

/// The drivers a bench, standing in for a microcontroller, holds on one
/// flip-flop's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    d: DriverId,
    clk: DriverId,
    pre: DriverId,
    clr: DriverId,
}

/// A 74HC74 with `timing`, the inputs of both flip-flops driven from a
/// bench: CLK low and PRE and CLR high from the start. D floats.
fn bench(sim: &mut Sim, timing: Timing, rails: Rails) -> ([Controls; 2], [Pins; 2]) {
    let pins = [1, 2].map(|n| Pins {
        d: sim.add_net(format!("{n}D")),
        clk: sim.add_net(format!("{n}CLK")),
        pre: sim.add_net(format!("{n}PRE")),
        clr: sim.add_net(format!("{n}CLR")),
        q: sim.add_net(format!("{n}Q")),
        q_bar: sim.add_net(format!("{n}Q_BAR")),
    });
    let u1 = sim.add_component("U1", Some("74HC74"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controls = pins.map(|pins| Controls {
        bench,
        d: sim.build(bench).add_driver(pins.d, Electrical::PLACEHOLDER),
        clk: sim.build(bench).add_driver(pins.clk, Electrical::PLACEHOLDER),
        pre: sim.build(bench).add_driver(pins.pre, Electrical::PLACEHOLDER),
        clr: sim.build(bench).add_driver(pins.clr, Electrical::PLACEHOLDER),
    });
    for controls in controls {
        sim.drive(controls.clk, Drive::Low);
        sim.drive(controls.pre, Drive::High);
        sim.drive(controls.clr, Drive::High);
    }
    (controls, pins)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// One clock pulse: rises now, falls after `HALF`, returns after another.
async fn pulse(cx: TaskCx, clock: DriverId) {
    cx.drive(clock, Drive::High);
    cx.delay(HALF).await;
    cx.drive(clock, Drive::Low);
    cx.delay(HALF).await;
}

/// Clock `bit` in, with D settled for `HALF` before the edge.
async fn clock_in(cx: TaskCx, controls: Controls, bit: bool) {
    cx.drive(controls.d, level(bit));
    cx.delay(HALF).await;
    pulse(cx, controls.clk).await;
}

/// Run a script against a bench with typical timing until 5 us, and give
/// back what Q and Q̄ of each flip-flop did.
fn run_script<F>(
    timing: Timing,
    script: impl FnOnce(TaskCx, [Controls; 2]) -> F,
) -> (Sim, [Pins; 2])
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, timing, rails);
    sim.build(controls[0].bench).spawn(move |cx| script(cx, controls));
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    (sim, pins)
}

fn history(sim: &Sim, net: NetId) -> Vec<(Time, Level)> {
    sim.nets().history(net).to_vec()
}

/// Q and Q̄ are driven from power-up, to levels nobody knows, until the
/// flip-flop is clocked, preset or cleared.
///
/// The datasheet does not say what a flip-flop holds after power-up. The
/// toggle circuit of section 9.1 has a power-on reset "to ensure that the
/// output always starts in the LOW state".
#[test]
fn nobody_knows_what_a_flip_flop_holds_after_power_up() {
    let (sim, pins) = run_script(Timing::TYPICAL_4V5, |cx, _| async move {
        cx.delay(HALF).await;
    });
    for pins in pins {
        for net in [pins.q, pins.q_bar] {
            assert_eq!(history(&sim, net), [(Time::ZERO, Level::Unknown)]);
        }
    }
}

/// On a rising clock edge with PRE and CLR high, Q takes D and Q̄ its
/// complement.
///
/// Table 8-1: on CLK↑ with PRE and CLR high, Q takes D and Q̄ its complement.
/// CLK low holds them, and the table lists no other edge. Section 6.9: tpd, CLK
/// to Q or Q̄, 20 ns typical at 4.5 V and 25 °C.
#[test]
fn the_rising_clock_edge_takes_d() {
    let (sim, pins) = run_script(Timing::TYPICAL_4V5, |cx, [one, _]| async move {
        clock_in(cx, one, true).await;
        clock_in(cx, one, false).await;
        // D changes while CLK is low: nothing happens until the edge. It
        // changes again while CLK is high: nothing happens at all.
        cx.drive(one.d, Drive::High);
        cx.delay(HALF).await;
        cx.drive(one.clk, Drive::High);
        cx.delay(ns(50)).await;
        cx.drive(one.d, Drive::Low);
        cx.delay(ns(50)).await;
        cx.drive(one.clk, Drive::Low);
        cx.delay(HALF).await;
    });
    let (first, second, third) = (HALF, HALF * 4, HALF * 7);
    assert_eq!(
        history(&sim, pins[0].q),
        [
            (Time::ZERO, Level::Unknown),
            (first + ns(20), Level::High),
            (second + ns(20), Level::Low),
            (third + ns(20), Level::High)
        ]
    );
    assert_eq!(
        history(&sim, pins[0].q_bar),
        [
            (Time::ZERO, Level::Unknown),
            (first + ns(20), Level::Low),
            (second + ns(20), Level::High),
            (third + ns(20), Level::Low)
        ]
    );
}

/// With the slowest timing, Q follows CLK, PRE and CLR after the maximum
/// delays.
///
/// Section 6.9: tpd, CLK to Q or Q̄, at most 44 ns at 4.5 V over −40 °C to 85
/// °C, and PRE or CLR to Q or Q̄, at most 58 ns.
#[test]
fn the_slowest_sn74hc74_takes_the_maximum_delays() {
    let (sim, pins) = run_script(Timing::MAX_SN74_4V5, |cx, [one, _]| async move {
        clock_in(cx, one, true).await;
        cx.drive(one.clr, Drive::Low);
        cx.delay(HALF).await;
        cx.drive(one.clr, Drive::High);
    });
    assert_eq!(
        history(&sim, pins[0].q),
        [
            (Time::ZERO, Level::Unknown),
            (HALF + ns(44), Level::High),
            (HALF * 3 + ns(58), Level::Low)
        ]
    );
}

/// PRE low sets Q and CLR low clears it at once, whatever CLK and D do.
///
/// Table 8-1: PRE low sets Q and CLR low clears it, CLK and D don't care.
/// Section 6.9: tpd, PRE or CLR to Q or Q̄, 20 ns typical at 4.5 V and 25 °C.
#[test]
fn preset_and_clear_act_at_once() {
    let (sim, pins) = run_script(Timing::TYPICAL_4V5, |cx, [one, _]| async move {
        cx.drive(one.d, Drive::Low);
        cx.delay(HALF).await;
        cx.drive(one.pre, Drive::Low);
        cx.delay(HALF).await;
        // The clock does nothing while PRE is low.
        pulse(cx, one.clk).await;
        cx.drive(one.pre, Drive::High);
        cx.delay(HALF).await;
        cx.drive(one.d, Drive::High);
        cx.drive(one.clr, Drive::Low);
        cx.delay(HALF).await;
        pulse(cx, one.clk).await;
        cx.drive(one.clr, Drive::High);
    });
    let (preset, clear) = (HALF, HALF * 5);
    assert_eq!(
        history(&sim, pins[0].q),
        [
            (Time::ZERO, Level::Unknown),
            (preset + ns(20), Level::High),
            (clear + ns(20), Level::Low)
        ]
    );
    assert_eq!(
        history(&sim, pins[0].q_bar),
        [
            (Time::ZERO, Level::Unknown),
            (preset + ns(20), Level::Low),
            (clear + ns(20), Level::High)
        ]
    );
}

/// With PRE and CLR both low, Q and Q̄ are both high until one returns high.
///
/// Table 8-1: with PRE and CLR both low, Q and Q̄ are both high. Note 1: that
/// "does not persist when PRE or CLR returns to its inactive (high) level", and
/// the row of the one still low then applies.
#[test]
fn preset_and_clear_together_drive_both_outputs_high() {
    let (sim, pins) = run_script(Timing::TYPICAL_4V5, |cx, [one, _]| async move {
        cx.delay(HALF).await;
        cx.drive(one.pre, Drive::Low);
        cx.drive(one.clr, Drive::Low);
        cx.delay(HALF).await;
        cx.drive(one.pre, Drive::High);
        cx.delay(HALF).await;
        cx.drive(one.clr, Drive::High);
    });
    let (both, cleared) = (HALF, HALF * 2);
    assert_eq!(
        history(&sim, pins[0].q),
        [
            (Time::ZERO, Level::Unknown),
            (both + ns(20), Level::High),
            (cleared + ns(20), Level::Low),
        ]
    );
    assert_eq!(
        history(&sim, pins[0].q_bar),
        [(Time::ZERO, Level::Unknown), (both + ns(20), Level::High)]
    );
}

/// When PRE and CLR return high together, nobody knows what the flip-flop
/// holds.
///
/// Note 1 of table 8-1: the state with PRE and CLR both low does not persist,
/// and the datasheet does not say what the flip-flop holds when both return
/// high at once.
#[test]
fn preset_and_clear_released_together_leave_the_state_unknown() {
    let (sim, pins) = run_script(Timing::TYPICAL_4V5, |cx, [one, _]| async move {
        clock_in(cx, one, true).await;
        cx.drive(one.pre, Drive::Low);
        cx.drive(one.clr, Drive::Low);
        cx.delay(HALF).await;
        cx.drive(one.pre, Drive::High);
        cx.drive(one.clr, Drive::High);
    });
    let (clocked, both, released) = (HALF, HALF * 3, HALF * 4);
    assert_eq!(
        history(&sim, pins[0].q),
        [
            (Time::ZERO, Level::Unknown),
            (clocked + ns(20), Level::High),
            (released + ns(20), Level::Unknown),
        ]
    );
    assert_eq!(
        history(&sim, pins[0].q_bar),
        [
            (Time::ZERO, Level::Unknown),
            (clocked + ns(20), Level::Low),
            (both + ns(20), Level::High),
            (released + ns(20), Level::Unknown),
        ]
    );
}

/// The chip is two flip-flops, each with its own pins.
///
/// Section 8.1: "two independent D-type positive-edge-triggered flip-flops".
/// Section 5 gives each its own pins.
#[test]
fn the_two_flip_flops_are_independent() {
    let (sim, pins) = run_script(Timing::TYPICAL_4V5, |cx, [one, two]| async move {
        cx.drive(two.clr, Drive::Low);
        clock_in(cx, one, true).await;
        clock_in(cx, two, true).await;
    });
    assert_eq!(
        history(&sim, pins[0].q),
        [(Time::ZERO, Level::Unknown), (HALF + ns(20), Level::High)]
    );
    assert_eq!(history(&sim, pins[1].q), [(Time::ZERO, Level::Unknown), (ns(20), Level::Low)]);
}

/// With D tied to Q̄, each clock pulse toggles Q, which divides the clock by two
/// once the flip-flop is cleared.
///
/// Section 9.1: "each clock pulse will cause the value at the output (Q) to
/// toggle". Before the clear, nobody knows what it holds, and so what it
/// toggles to.
#[test]
fn with_d_tied_to_q_bar_it_divides_the_clock_by_two() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let q_bar = sim.add_net("Q_BAR");
    let net = |sim: &mut Sim, name: &str| sim.add_net(name);
    let pins = Pins {
        d: q_bar,
        clk: net(&mut sim, "CLK"),
        pre: net(&mut sim, "PRE"),
        clr: net(&mut sim, "CLR"),
        q: net(&mut sim, "Q"),
        q_bar,
    };
    let unused = Pins {
        d: net(&mut sim, "2D"),
        clk: net(&mut sim, "2CLK"),
        pre: net(&mut sim, "2PRE"),
        clr: net(&mut sim, "2CLR"),
        q: net(&mut sim, "2Q"),
        q_bar: net(&mut sim, "2Q_BAR"),
    };
    let u1 = sim.add_component("U1", Some("74HC74"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), [pins, unused], Timing::TYPICAL_4V5);
    let mut bench = sim.build_component("bench", None).on(rails);
    let (clk, clr) = (
        bench.add_driver(pins.clk, Electrical::PLACEHOLDER),
        bench.add_driver(pins.clr, Electrical::PLACEHOLDER),
    );
    let pre = bench.add_driver(pins.pre, Electrical::PLACEHOLDER);
    bench.drive(pre, Drive::High);
    bench.drive(clr, Drive::High);
    bench.drive(clk, Drive::Low);
    bench.spawn(move |cx| async move {
        cx.delay(HALF).await;
        pulse(cx, clk).await;
        cx.drive(clr, Drive::Low);
        cx.delay(HALF).await;
        cx.drive(clr, Drive::High);
        cx.delay(HALF).await;
        for _ in 0..3 {
            pulse(cx, clk).await;
        }
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    let edge = |n: u64| HALF * (5 + 2 * n);
    assert_eq!(
        history(&sim, pins.q),
        [
            (Time::ZERO, Level::Unknown),
            (HALF * 3 + ns(20), Level::Low),
            (edge(0) + ns(20), Level::High),
            (edge(1) + ns(20), Level::Low),
            (edge(2) + ns(20), Level::High),
        ]
    );
}

/// A D driven to a level nobody knows is clocked in as a bit nobody knows.
///
/// Such a level comes, for example, from another flip-flop's Q before it is
/// loaded.
#[test]
fn an_unknown_d_is_clocked_in_as_unknown() {
    let (sim, pins) = run_script(Timing::TYPICAL_4V5, |cx, [one, _]| async move {
        cx.drive(one.clr, Drive::Low);
        cx.delay(HALF).await;
        cx.drive(one.clr, Drive::High);
        cx.drive(one.d, Drive::Unknown);
        cx.delay(HALF).await;
        pulse(cx, one.clk).await;
    });
    assert_eq!(
        history(&sim, pins[0].q),
        [(Time::ZERO, Level::Unknown), (ns(20), Level::Low), (HALF * 2 + ns(20), Level::Unknown)]
    );
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("74HC74".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// Run a script against a bench with typical timing and both Ds held low,
/// until 5 us.
fn run_bench<F>(script: impl FnOnce(TaskCx, Controls) -> F) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    run_bench_with(Timing::TYPICAL_4V5, script)
}

/// Run a script against a bench with `timing` and both Ds held low, until
/// 5 us.
fn run_bench_with<F>(
    timing: Timing,
    script: impl FnOnce(TaskCx, Controls) -> F,
) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, timing, rails);
    for controls in controls {
        sim.drive(controls.d, Drive::Low);
    }
    sim.build(controls[0].bench).spawn(move |cx| script(cx, controls[0]));
    sim.run_until(Time::from_us(5))
}

/// A clock edge while D floats is a finding.
///
/// On hardware, a floating CMOS input reads as whatever it drifts to. The
/// datasheet does not describe it.
#[test]
fn clocking_in_a_floating_d_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.build(controls[0].bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        pulse(cx, controls[1].clk).await;
    });
    assert_eq!(
        sim.run_until(Time::from_us(5)),
        found(FindingKind::FloatingInput, "2D", HALF, "2D")
    );
}

/// A clock edge while PRE floats is a finding, as nobody knows what the
/// flip-flop holds.
///
/// On hardware, it may be preset or not. The datasheet does not describe a
/// floating input.
#[test]
fn a_floating_preset_is_a_finding_at_a_clock_edge() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
    sim.drive(controls[0].d, Drive::Low);
    sim.drive(controls[0].clr, Drive::Low);
    sim.build(controls[0].bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls[0].clr, Drive::High);
        cx.drive(controls[0].pre, Drive::HighZ);
        cx.delay(HALF).await;
        pulse(cx, controls[0].clk).await;
    });
    assert_eq!(
        sim.run_until(Time::from_us(5)),
        found(FindingKind::FloatingInput, "1PRE", HALF * 2, "1PRE")
    );
    assert_eq!(
        history(&sim, pins[0].q),
        [(Time::ZERO, Level::Low), (HALF + ns(20), Level::Unknown)]
    );
}

// ---- timing requirements: section 6.7, the 25 °C column at 4.5 V ----

/// D that changes less than 20 ns before CLK rises is a finding.
///
/// Section 6.7: tsu, data before CLK↑, 20 ns at 4.5 V and 25 °C. th, data after
/// CLK↑, is 0 ns, so a change at the edge itself misses the set-up time.
#[test]
fn d_must_settle_before_the_clock() {
    let d_then_clk = |gap| {
        run_bench(move |cx, one| async move {
            cx.delay(HALF).await;
            cx.drive(one.d, Drive::High);
            cx.delay(gap).await;
            cx.drive(one.clk, Drive::High);
        })
    };
    let by = "1D before 1CLK↑";
    assert_eq!(d_then_clk(ns(20)), OK);
    assert_eq!(d_then_clk(ns(19)), found(FindingKind::SetupTime, "1D", HALF + ns(19), by));
    assert_eq!(d_then_clk(ns(0)), found(FindingKind::SetupTime, "1D", HALF, by));
}

/// A CLK pulse, high or low, shorter than 16 ns is a finding.
///
/// Section 6.7: tw, CLK high or low, 16 ns at 4.5 V and 25 °C.
#[test]
fn clock_pulses_must_last() {
    // CLK rises at HALF, stays high for `high`, then low for `low`, then
    // rises again.
    let clk = |high, low| {
        run_bench(move |cx, one| async move {
            cx.delay(HALF).await;
            cx.drive(one.clk, Drive::High);
            cx.delay(high).await;
            cx.drive(one.clk, Drive::Low);
            cx.delay(low).await;
            cx.drive(one.clk, Drive::High);
        })
    };
    assert_eq!(clk(ns(16), ns(16)), OK);
    let (kind, at) = (FindingKind::PulseDuration, HALF + ns(15));
    assert_eq!(clk(ns(15), HALF), found(kind, "1CLK", at, "1CLK high"));
    let at = HALF * 2 + ns(15);
    assert_eq!(clk(HALF, ns(15)), found(kind, "1CLK", at, "1CLK low"));
}

/// Which of PRE and CLR a test pulses.
#[derive(Clone, Copy)]
enum Input {
    Pre,
    Clr,
}

impl Input {
    fn driver(self, controls: Controls) -> DriverId {
        match self {
            Input::Pre => controls.pre,
            Input::Clr => controls.clr,
        }
    }
}

/// A PRE or CLR pulse shorter than 20 ns, or one that ends less than 5 ns
/// before CLK rises, is a finding.
///
/// Section 6.7: tw, PRE or CLR low, 20 ns, and tsu, PRE or CLR inactive before
/// CLK↑, 5 ns, at 4.5 V and 25 °C.
#[test]
fn preset_and_clear_have_a_minimum_pulse_and_set_up_time() {
    // The input goes low at HALF for `low`, and CLK rises `gap` after it
    // returns high.
    let low_then_clk = |input: Input, low, gap| {
        run_bench(move |cx, one| async move {
            cx.delay(HALF).await;
            cx.drive(input.driver(one), Drive::Low);
            cx.delay(low).await;
            cx.drive(input.driver(one), Drive::High);
            cx.delay(gap).await;
            cx.drive(one.clk, Drive::High);
        })
    };
    for (input, net) in [(Input::Pre, "1PRE"), (Input::Clr, "1CLR")] {
        assert_eq!(low_then_clk(input, ns(20), ns(5)), OK);
        let by = if net == "1PRE" { "1PRE low" } else { "1CLR low" };
        let at = HALF + ns(19);
        assert_eq!(
            low_then_clk(input, ns(19), HALF),
            found(FindingKind::PulseDuration, net, at, by)
        );
        let by = match input {
            Input::Pre => "1PRE inactive before 1CLK↑",
            Input::Clr => "1CLR inactive before 1CLK↑",
        };
        let at = HALF * 2 + ns(4);
        assert_eq!(low_then_clk(input, HALF, ns(4)), found(FindingKind::SetupTime, net, at, by));
    }
}

/// Over −40 °C to 85 °C at 4.5 V, the SN74HC74 asks for longer pulses and
/// set-up times.
///
/// Section 6.7, the −40 °C to 85 °C column: tw, CLK high or low, 20 ns. tw, PRE
/// or CLR low, 25 ns. tsu, data before CLK↑, 25 ns. tsu, PRE or CLR inactive
/// before CLK↑, 6 ns.
#[test]
fn over_its_temperature_range_the_sn74hc74_asks_for_more() {
    // PRE is low from HALF until `pre_high`, D rises at `d_high` and CLK
    // rises at `CLK` for `clk_high`.
    const CLK: Time = ns(300);
    let run = |pre_high: Time, d_high: Time, clk_high: Time| {
        run_bench_with(Timing::MAX_SN74_4V5, move |cx, one| async move {
            let mut events = [
                (HALF, one.pre, Drive::Low),
                (pre_high, one.pre, Drive::High),
                (d_high, one.d, Drive::High),
                (CLK, one.clk, Drive::High),
                (CLK + clk_high, one.clk, Drive::Low),
            ];
            events.sort_by_key(|&(at, _, _)| at);
            for (at, driver, drive) in events {
                cx.delay(at - cx.now()).await;
                cx.drive(driver, drive);
            }
        })
    };
    let (setup, pulse) = (FindingKind::SetupTime, FindingKind::PulseDuration);
    assert_eq!(run(HALF + ns(25), CLK - ns(25), ns(20)), OK);
    let by = "1PRE low";
    assert_eq!(run(HALF + ns(24), CLK - ns(25), ns(20)), found(pulse, "1PRE", HALF + ns(24), by));
    let by = "1D before 1CLK↑";
    assert_eq!(run(HALF + ns(25), CLK - ns(24), ns(20)), found(setup, "1D", CLK, by));
    let by = "1CLK high";
    assert_eq!(run(HALF + ns(25), CLK - ns(25), ns(19)), found(pulse, "1CLK", CLK + ns(19), by));
    assert_eq!(run(CLK - ns(6), HALF, ns(20)), OK);
    let by = "1PRE inactive before 1CLK↑";
    assert_eq!(run(CLK - ns(5), HALF, ns(20)), found(setup, "1PRE", CLK, by));
}

/// Section 6.7, the SN74HC74 at 2 V: CLK high for 100 ns, PRE low for 125 ns, D
/// 125 ns before CLK↑ and PRE inactive 30 ns before it.
#[test]
fn at_2_v_the_sn74hc74_asks_for_more() {
    const CLK: Time = ns(500);
    // PRE is low for `pre_low`, until `inactive` before CLK rises for
    // `clk_high`. D rises `d_before` CLK.
    let run = |pre_low: u64, inactive: u64, d_before: u64, clk_high: u64| {
        let requirements = super::Requirements::SN74_2V;
        let timing = Timing { requirements, ..Timing::MAX_SN74_4V5 };
        run_bench_with(timing, move |cx, one| async move {
            let pre_high = CLK - ns(inactive);
            let mut events = [
                (pre_high - ns(pre_low), one.pre, Drive::Low),
                (pre_high, one.pre, Drive::High),
                (CLK - ns(d_before), one.d, Drive::High),
                (CLK, one.clk, Drive::High),
                (CLK + ns(clk_high), one.clk, Drive::Low),
            ];
            events.sort_by_key(|&(at, _, _)| at);
            for (at, driver, drive) in events {
                cx.delay(at - cx.now()).await;
                cx.drive(driver, drive);
            }
        })
    };
    let (setup, pulse) = (FindingKind::SetupTime, FindingKind::PulseDuration);
    assert_eq!(run(125, 30, 125, 100), OK);
    assert_eq!(run(124, 30, 125, 100), found(pulse, "1PRE", CLK - ns(30), "1PRE low"));
    let by = "1PRE inactive before 1CLK↑";
    assert_eq!(run(125, 29, 125, 100), found(setup, "1PRE", CLK, by));
    assert_eq!(run(125, 30, 124, 100), found(setup, "1D", CLK, "1D before 1CLK↑"));
    assert_eq!(run(125, 30, 125, 99), found(pulse, "1CLK", CLK + ns(99), "1CLK high"));
}

/// Another driver on an output is a contention.
///
/// Section 8.3.1: the outputs are "Balanced CMOS Push-Pull Outputs".
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let outputs = [|p: &Pins| p.q, |p: &Pins| p.q_bar];
    let mut contenders = Vec::new();
    for flip_flop in 0..2 {
        for output in outputs {
            let mut sim = Sim::new();
            let rails = sim.add_rails("VCC", "GND");
            let (controls, pins) = bench(&mut sim, Timing::TYPICAL_4V5, rails);
            contenders.push(contender(sim, controls[0].bench, output(&pins[flip_flop])));
        }
    }
    assert_eq!(contenders, ["1Q", "1Q̄", "2Q", "2Q̄"]);
}

/// The SN74HC74's D, DB, N, NS and PW packages put 1CLR, 1D, 1CLK, 1PRE, 1Q and
/// 1Q̄ on pins 1 to 6, and 2Q̄, 2Q, 2PRE, 2CLK, 2D and 2CLR on 8 to 13, with GND
/// on 7 and VCC on 14.
///
/// Section 5, figure 5-1 and the pin functions table, whose descriptions tell
/// the inverted outputs from the others.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{SN74HC74, pinout};

    let wiring = SN74HC74.wiring(package_nets(SN74HC74.package().pins));
    let flip_flops = pinout(&|pin| wiring.pins[pin]);
    let pins = |pins: Pins| [pins.clr, pins.d, pins.clk, pins.pre, pins.q, pins.q_bar];
    assert_eq!(
        flip_flops.map(|flip_flop| pins(flip_flop).map(pin_number)),
        [[1, 2, 3, 4, 5, 6], [13, 12, 11, 10, 9, 8]]
    );
    check_pinout(SN74HC74.package(), flip_flops.into_iter().flat_map(pins));
}

/// Section 6.9: each delay at 2 V and at 4.5 V, typical and at most.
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
    let typical = Timing { preset_clear_to_q: ns(70), clock_to_q: ns(70), requirements };
    assert_eq!(of(SN74_2V, Param::Typical, requirements), typical);
    let maximum = Timing { preset_clear_to_q: ns(290), clock_to_q: ns(220), requirements };
    assert_eq!(of(SN74_2V, Param::Maximum, requirements), maximum);
}
