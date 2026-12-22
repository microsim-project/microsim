//! Tests cite Texas Instruments' CD4017B datasheet, SCHS027 rev C, by its
//! page numbers.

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
/// minimum on page 3-51 at 5 V, and over every delay on page 3-54.
const HALF: Time = ns(1000);

/// The drivers a bench holds on a counter's inputs.
#[derive(Clone, Copy)]
struct Controls {
    /// The bench's component, which holds these drivers.
    bench: ComponentId,
    clock: DriverId,
    inhibit: DriverId,
    reset: DriverId,
}

fn pins(sim: &mut Sim, prefix: &str) -> Pins {
    let mut net = |name: &str| sim.add_net(format!("{prefix}{name}"));
    Pins {
        clock: net("CLOCK"),
        clock_inhibit: net("CLOCK_INHIBIT"),
        reset: net("RESET"),
        outputs: ["0", "1", "2", "3", "4", "5", "6", "7", "8", "9"].map(&mut net),
        carry_out: net("CARRY_OUT"),
    }
}

/// A CD4017B with `timing`, its inputs driven from a bench: CLOCK, CLOCK
/// INHIBIT and RESET low from the start.
fn bench(sim: &mut Sim, timing: Timing, rails: Rails) -> (Controls, Pins) {
    let pins = pins(sim, "");
    let u1 = sim.add_component("U1", Some("CD4017B"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), pins, timing);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, rails);
    let controls = Controls {
        bench,
        clock: sim.build(bench).add_driver(pins.clock, Electrical::PLACEHOLDER),
        inhibit: sim.build(bench).add_driver(pins.clock_inhibit, Electrical::PLACEHOLDER),
        reset: sim.build(bench).add_driver(pins.reset, Electrical::PLACEHOLDER),
    };
    for driver in [controls.clock, controls.inhibit, controls.reset] {
        sim.drive(driver, Drive::Low);
    }
    (controls, pins)
}

/// One pulse: rises now, falls after `HALF`, returns after another.
async fn pulse(cx: TaskCx, driver: DriverId) {
    cx.drive(driver, Drive::High);
    cx.delay(HALF).await;
    cx.drive(driver, Drive::Low);
    cx.delay(HALF).await;
}

/// Which decoded output is high, and whether CARRY OUT is: `None` if not
/// exactly one is high, or any is not a plain 0 or 1.
fn state(cx: TaskCx, pins: Pins) -> Option<(usize, bool)> {
    let levels = pins.outputs.map(|net| cx.level(net));
    let carry = cx.level(pins.carry_out);
    if levels.iter().chain([&carry]).any(|level| level.bit().is_none()) {
        return None;
    }
    let high: Vec<usize> = (0..10).filter(|&index| levels[index] == Level::High).collect();
    match high[..] {
        [count] => Some((count, carry == Level::High)),
        _ => None,
    }
}

fn history(sim: &Sim, net: NetId) -> Vec<(Time, Level)> {
    sim.nets().history(net).to_vec()
}

/// Every output is driven from power-up, to a level nobody knows, until RESET
/// clears the counter.
///
/// The datasheet does not say what the counter holds after power-up. Page 3-54:
/// tPHL and tPLH from RESET, 265 ns typical at 5 V.
#[test]
fn nobody_knows_the_count_until_reset() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        pulse(cx, controls.reset).await;
    });
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    let reset = HALF + ns(265);
    assert_eq!(
        history(&sim, pins.outputs[0]),
        [(Time::ZERO, Level::Unknown), (reset, Level::High)]
    );
    assert_eq!(history(&sim, pins.outputs[9]), [(Time::ZERO, Level::Unknown), (reset, Level::Low)]);
    assert_eq!(history(&sim, pins.carry_out), [(Time::ZERO, Level::Unknown), (reset, Level::High)]);
}

/// The counter advances one count on each rising CLOCK, from 0 to 9 and back to
/// 0.
///
/// Page 3-51: the counter advances one count on each rising CLOCK while CLOCK
/// INHIBIT is low. The decoded output of the count is high and the others low.
/// Figure 2: CARRY OUT is high for counts 0 to 4 and low for 5 to 9.
#[test]
fn the_counter_counts_to_nine_and_wraps() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        pulse(cx, controls.reset).await;
        let mut seen = Vec::new();
        for _ in 0..12 {
            seen.push(state(cx, pins));
            pulse(cx, controls.clock).await;
        }
        seen
    });
    assert_eq!(sim.run_until(Time::from_us(40)), Ok(Stop::Deadline));
    let expected: Vec<_> = (0..12).map(|count| Some((count % 10, count % 10 < 5))).collect();
    assert_eq!(sim.take_result(&task).unwrap(), expected);
}

/// The decoded outputs and CARRY OUT follow CLOCK and RESET after the
/// propagation delays.
///
/// Page 3-54: tPHL and tPLH from CLOCK at 5 V, to a decoded output 325 ns
/// typical and 650 ns at most, to CARRY OUT 300 ns and 600 ns. From RESET, 265
/// ns and 530 ns.
#[test]
fn outputs_follow_after_their_propagation_delays() {
    for (timing, decode, carry, reset) in [
        (Timing::TYPICAL_5V, ns(325), ns(300), ns(265)),
        (Timing::MAX_5V, ns(650), ns(600), ns(530)),
    ] {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, timing, rails);
        let task = sim.build(controls.bench).spawn(move |cx| async move {
            pulse(cx, controls.reset).await;
            for _ in 0..4 {
                pulse(cx, controls.clock).await;
            }
            let fifth = cx.now();
            pulse(cx, controls.clock).await;
            let cleared = cx.now();
            pulse(cx, controls.reset).await;
            (fifth, cleared)
        });
        assert_eq!(sim.run_until(Time::from_us(40)), Ok(Stop::Deadline));
        let (fifth, cleared) = sim.take_result(&task).unwrap();
        let last = |net| *sim.nets().history(net).last().unwrap();
        assert_eq!(last(pins.outputs[4]).0, fifth + decode);
        assert_eq!(sim.nets().level_at(pins.outputs[5], fifth + decode), Level::High);
        assert_eq!(sim.nets().level_at(pins.carry_out, fifth + carry), Level::Low);
        assert_eq!(sim.nets().level_at(pins.carry_out, fifth + carry - ns(1)), Level::High);
        assert_eq!(last(pins.outputs[5]), (cleared + reset, Level::Low));
        assert_eq!(last(pins.carry_out), (cleared + reset, Level::High));
    }
}

/// While CLOCK INHIBIT is high, CLOCK does not advance the count.
///
/// Page 3-51: counter advancement via the clock line is inhibited while CLOCK
/// INHIBIT is high.
#[test]
fn clock_inhibit_high_holds_the_count() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        pulse(cx, controls.reset).await;
        pulse(cx, controls.clock).await;
        cx.drive(controls.inhibit, Drive::High);
        cx.delay(HALF).await;
        for _ in 0..3 {
            pulse(cx, controls.clock).await;
        }
        // CLOCK INHIBIT falls while CLOCK is low: no edge of the two.
        cx.drive(controls.inhibit, Drive::Low);
        cx.delay(HALF).await;
        state(cx, pins)
    });
    assert_eq!(sim.run_until(Time::from_us(40)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), Some((1, true)));
}

/// With CLOCK held high, a falling CLOCK INHIBIT advances the count.
///
/// The footnote on page 3-51: with pin 13 (CLOCK INHIBIT) as the clock input
/// and pin 14 (CLOCK) tied high, the count advances on the negative transition
/// of the clock.
#[test]
fn a_falling_clock_inhibit_counts_while_clock_is_high() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        pulse(cx, controls.reset).await;
        cx.drive(controls.inhibit, Drive::High);
        cx.delay(HALF).await;
        cx.drive(controls.clock, Drive::High);
        cx.delay(HALF).await;
        for _ in 0..3 {
            cx.drive(controls.inhibit, Drive::Low);
            cx.delay(HALF).await;
            cx.drive(controls.inhibit, Drive::High);
            cx.delay(HALF).await;
        }
        state(cx, pins)
    });
    assert_eq!(sim.run_until(Time::from_us(40)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), Some((3, true)));
}

/// A high RESET clears the count to zero without waiting for a clock, and holds
/// it there while the clock runs.
///
/// Page 3-51: a high RESET clears the counter to its zero count.
#[test]
fn reset_clears_the_count_at_once_and_holds_it() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    let task = sim.build(controls.bench).spawn(move |cx| async move {
        pulse(cx, controls.reset).await;
        for _ in 0..7 {
            pulse(cx, controls.clock).await;
        }
        let counted = state(cx, pins);
        cx.drive(controls.reset, Drive::High);
        cx.delay(HALF).await;
        let cleared = state(cx, pins);
        for _ in 0..3 {
            pulse(cx, controls.clock).await;
        }
        (counted, cleared, state(cx, pins))
    });
    assert_eq!(sim.run_until(Time::from_us(40)), Ok(Stop::Deadline));
    let zero = Some((0, true));
    assert_eq!(sim.take_result(&task).unwrap(), (Some((7, false)), zero, zero));
}

/// CARRY OUT clocks the next counter in a chain once every ten clocks.
///
/// Page 3-51: CARRY OUT completes one cycle every 10 clock input cycles and
/// ripple-clocks the succeeding device in a chain.
#[test]
fn carry_out_clocks_the_next_counter() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (first, second) = (pins(&mut sim, "1"), pins(&mut sim, "2"));
    let second = Pins { clock: first.carry_out, clock_inhibit: first.clock_inhibit, ..second };
    let second = Pins { reset: first.reset, ..second };
    let u1 = sim.add_component("U1", Some("CD4017B"));
    sim.set_rails(u1, rails);
    add(&mut sim.build(u1), first, Timing::TYPICAL_5V);
    let u2 = sim.add_component("U2", Some("CD4017B"));
    sim.set_rails(u2, rails);
    add(&mut sim.build(u2), second, Timing::TYPICAL_5V);
    let mut bench = sim.build_component("bench", None).on(rails);
    let controls = Controls {
        bench: bench.component(),
        clock: bench.add_driver(first.clock, Electrical::PLACEHOLDER),
        inhibit: bench.add_driver(first.clock_inhibit, Electrical::PLACEHOLDER),
        reset: bench.add_driver(first.reset, Electrical::PLACEHOLDER),
    };
    for driver in [controls.clock, controls.inhibit, controls.reset] {
        bench.drive(driver, Drive::Low);
    }
    let task = bench.spawn(move |cx| async move {
        pulse(cx, controls.reset).await;
        for _ in 0..27 {
            pulse(cx, controls.clock).await;
        }
        (state(cx, second), state(cx, first))
    });
    assert_eq!(sim.run_until(Time::from_us(100)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task).unwrap(), (Some((2, true)), Some((7, false))));
}

/// U1, the chip under test, as faults name it.
fn u1() -> Component {
    Component { reference: "U1".into(), value: Some("CD4017B".into()) }
}

fn found(kind: FindingKind, net: &str, time: Time, by: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: u1(),
        fault: ComponentFault::Finding { kind, net: Some(net.into()), time, by },
    })
}

const OK: Result<Stop, Fault> = Ok(Stop::Deadline);

/// A rising CLOCK while CLOCK INHIBIT floats is a finding.
///
/// On hardware the counter may advance or not. The datasheet does not describe
/// a floating input.
#[test]
fn a_floating_clock_inhibit_is_a_finding_at_a_clock_edge() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.drive(controls.inhibit, Drive::HighZ);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        pulse(cx, controls.clock).await;
    });
    let by = "CD4017B CLOCK INHIBIT";
    let fault = found(FindingKind::FloatingInput, "CLOCK_INHIBIT", HALF, by);
    assert_eq!(sim.run_until(Time::from_us(5)), fault);
}

/// A rising CLOCK while RESET floats is a finding, and while RESET floats
/// nobody knows the count.
///
/// The datasheet does not describe a floating input.
#[test]
fn a_floating_reset_loses_the_count() {
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
    sim.build(controls.bench).spawn(move |cx| async move {
        pulse(cx, controls.reset).await;
        cx.drive(controls.reset, Drive::HighZ);
        cx.delay(HALF).await;
        pulse(cx, controls.clock).await;
    });
    let fault = found(FindingKind::FloatingInput, "RESET", HALF * 3, "CD4017B RESET");
    assert_eq!(sim.run_until(Time::from_us(10)), fault);
    assert_eq!(sim.nets().level_at(pins.outputs[0], HALF * 2 + ns(265)), Level::Unknown);
}

// ---- timing requirements: page 3-51, at 5 V, 10 V and 15 V ----

/// The timing at each supply.
const SUPPLIES: [Timing; 3] = [Timing::TYPICAL_5V, Timing::TYPICAL_10V, Timing::TYPICAL_15V];

/// Run a script against a bench with `timing`, after a reset that ends at
/// `HALF`, until 20 us.
fn run_bench<F>(
    timing: Timing,
    script: impl FnOnce(TaskCx, Controls) -> F + Send + 'static,
) -> Result<Stop, Fault>
where
    F: Future<Output = ()> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.add_rails("VCC", "GND");
    let (controls, _) = bench(&mut sim, timing, rails);
    sim.drive(controls.reset, Drive::High);
    sim.build(controls.bench).spawn(move |cx| async move {
        cx.delay(HALF).await;
        cx.drive(controls.reset, Drive::Low);
        cx.delay(HALF).await;
        script(cx, controls).await;
    });
    sim.run_until(Time::from_us(20))
}

/// The bench's first edge in a timing test, after the reset.
const START: Time = ns(2000);

/// A CLOCK pulse, high or low, shorter than the minimum is a finding.
///
/// Page 3-51, recommended operating conditions: tW, clock pulse width, at least
/// 200 ns at 5 V, 90 ns at 10 V and 60 ns at 15 V.
#[test]
fn clock_pulses_must_last() {
    let clock = |timing, high: Time, low: Time| {
        run_bench(timing, move |cx, c| async move {
            cx.drive(c.clock, Drive::High);
            cx.delay(high).await;
            cx.drive(c.clock, Drive::Low);
            cx.delay(low).await;
            cx.drive(c.clock, Drive::High);
        })
    };
    let kind = FindingKind::PulseDuration;
    for (timing, limit) in SUPPLIES.into_iter().zip([200, 90, 60].map(ns)) {
        assert_eq!(clock(timing, limit, HALF), OK);
        assert_eq!(clock(timing, HALF, limit), OK);
        let short = limit - ns(1);
        let at = START + short;
        assert_eq!(clock(timing, short, HALF), found(kind, "CLOCK", at, "CD4017B CLOCK high"));
        let at = START + HALF + short;
        assert_eq!(clock(timing, HALF, short), found(kind, "CLOCK", at, "CD4017B CLOCK low"));
    }
}

/// CLOCK that rises again sooner than the maximum frequency has it is a
/// finding, though each pulse lasts long enough.
///
/// Page 3-51, recommended operating conditions: fCL, clock input frequency, at
/// most 5 MHz at 10 V and 5.5 MHz at 15 V, which is every 181.8 ns. At 5 V, two
/// minimum pulses make its 2.5 MHz.
#[test]
fn the_clock_must_not_be_too_fast() {
    let clock = |timing, period: Time| {
        run_bench(timing, move |cx, c| async move {
            cx.drive(c.clock, Drive::High);
            cx.delay(ns(90)).await;
            cx.drive(c.clock, Drive::Low);
            cx.delay(period - ns(90)).await;
            cx.drive(c.clock, Drive::High);
        })
    };
    let (kind, by) = (FindingKind::ClockFrequency, "CD4017B CLOCK frequency");
    for (timing, period) in [(Timing::TYPICAL_10V, ns(200)), (Timing::TYPICAL_15V, ns(182))] {
        assert_eq!(clock(timing, period), OK);
        let short = period - ns(1);
        assert_eq!(clock(timing, short), found(kind, "CLOCK", START + short, by));
    }
}

/// A RESET pulse shorter than the minimum is a finding.
///
/// Page 3-51, recommended operating conditions: tRW, reset pulse width, at
/// least 260 ns at 5 V, 110 ns at 10 V and 60 ns at 15 V.
#[test]
fn reset_pulses_must_last() {
    let reset = |timing, high: Time| {
        run_bench(timing, move |cx, c| async move {
            cx.drive(c.reset, Drive::High);
            cx.delay(high).await;
            cx.drive(c.reset, Drive::Low);
        })
    };
    let (kind, by) = (FindingKind::PulseDuration, "CD4017B RESET high");
    for (timing, limit) in SUPPLIES.into_iter().zip([260, 110, 60].map(ns)) {
        assert_eq!(reset(timing, limit), OK);
        let short = limit - ns(1);
        assert_eq!(reset(timing, short), found(kind, "RESET", START + short, by));
    }
}

/// CLOCK INHIBIT that changes too soon before CLOCK rises is a finding,
/// whichever way it changes.
///
/// Page 3-51, recommended operating conditions: ts, clock inhibit set-up time,
/// at least 230 ns at 5 V, 100 ns at 10 V and 70 ns at 15 V. The datasheet
/// gives one limit for both directions.
#[test]
fn clock_inhibit_must_settle_before_the_clock() {
    // CLOCK INHIBIT starts at the other level, changes to `high` at START +
    // HALF, and CLOCK rises `gap` later.
    let inhibit = |timing, high: bool, gap: Time| {
        run_bench(timing, move |cx, c| async move {
            let level = |high| if high { Drive::High } else { Drive::Low };
            cx.drive(c.inhibit, level(!high));
            cx.delay(HALF).await;
            cx.drive(c.inhibit, level(high));
            cx.delay(gap).await;
            cx.drive(c.clock, Drive::High);
        })
    };
    let (kind, by) = (FindingKind::SetupTime, "CD4017B CLOCK INHIBIT before CLOCK↑");
    for (timing, limit) in SUPPLIES.into_iter().zip([230, 100, 70].map(ns)) {
        let short = limit - ns(1);
        for high in [true, false] {
            assert_eq!(inhibit(timing, high, limit), OK);
            let at = START + HALF + short;
            assert_eq!(inhibit(timing, high, short), found(kind, "CLOCK_INHIBIT", at, by));
        }
    }
}

/// RESET that falls too soon before CLOCK rises is a finding.
///
/// Page 3-51, recommended operating conditions: trem, reset removal time, at
/// least 400 ns at 5 V, 280 ns at 10 V and 150 ns at 15 V.
#[test]
fn reset_must_be_removed_before_the_clock() {
    let removal = |timing, gap: Time| {
        run_bench(timing, move |cx, c| async move {
            cx.drive(c.reset, Drive::High);
            cx.delay(HALF).await;
            cx.drive(c.reset, Drive::Low);
            cx.delay(gap).await;
            cx.drive(c.clock, Drive::High);
        })
    };
    let (kind, by) = (FindingKind::SetupTime, "CD4017B RESET removal before CLOCK↑");
    for (timing, limit) in SUPPLIES.into_iter().zip([400, 280, 150].map(ns)) {
        assert_eq!(removal(timing, limit), OK);
        let short = limit - ns(1);
        assert_eq!(removal(timing, short), found(kind, "RESET", START + HALF + short, by));
    }
}

/// Another driver on a decoded output or CARRY OUT is a contention.
///
/// Page 3-53: the outputs have both a low-level (sink) and a high-level
/// (source) current, so they drive both ways.
#[test]
fn another_driver_on_an_output_is_a_contention() {
    let contenders: [_; 11] = std::array::from_fn(|output| {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let (controls, pins) = bench(&mut sim, Timing::TYPICAL_5V, rails);
        let net = if output < 10 { pins.outputs[output] } else { pins.carry_out };
        contender(sim, controls.bench, net)
    });
    let names: [_; 11] = std::array::from_fn(|output| match output {
        10 => "CD4017B CARRY OUT".to_string(),
        decoded => format!("CD4017B {decoded}"),
    });
    assert_eq!(contenders, names);
}

/// Page 3-51, the CD4017B's terminal diagram: 0 to 9 on pins 3, 2, 4, 7, 10, 1,
/// 5, 6, 9 and 11, CARRY OUT on 12, CLOCK INHIBIT on 13, CLOCK on 14 and RESET
/// on 15, with VSS on 8 and VDD on 16.
#[test]
fn the_pinout_follows_the_datasheet() {
    use microsim_logic::testing::{check_pinout, package_nets, pin_number};

    use super::{CD4017B, pinout};

    let wiring = CD4017B.wiring(package_nets(CD4017B.package().pins));
    let pins = pinout(&|pin| wiring.pins[pin]);
    assert_eq!(pins.outputs.map(pin_number), [3, 2, 4, 7, 10, 1, 5, 6, 9, 11]);
    let others = [pins.carry_out, pins.clock_inhibit, pins.clock, pins.reset];
    assert_eq!(others.map(pin_number), [12, 13, 14, 15]);
    check_pinout(CD4017B.package(), others.into_iter().chain(pins.outputs));
}

/// Page 3-54: each delay at 5 V, 10 V and 15 V, typical and at most.
#[test]
fn each_delay_has_a_parameter() {
    use microsim_core::param::{Param, Parameters, Table};

    use super::{AT_5V, AT_10V, AT_15V, Requirements, Timing};

    let mut sim = Sim::new();
    let u1 = sim.add_component("U1", None);
    let sim = sim.build(u1);
    let of = |table: Table, param, requirements| {
        Timing::of(&Parameters::new(table).params(param), requirements, &sim)
    };
    assert_eq!(of(AT_5V, Param::Typical, Requirements::AT_5V), Timing::TYPICAL_5V);
    assert_eq!(of(AT_5V, Param::Maximum, Requirements::AT_5V), Timing::MAX_5V);
    assert_eq!(of(AT_10V, Param::Typical, Requirements::AT_10V), Timing::TYPICAL_10V);
    assert_eq!(of(AT_10V, Param::Maximum, Requirements::AT_10V), Timing::MAX_10V);
    assert_eq!(of(AT_15V, Param::Typical, Requirements::AT_15V), Timing::TYPICAL_15V);
    assert_eq!(of(AT_15V, Param::Maximum, Requirements::AT_15V), Timing::MAX_15V);
}
