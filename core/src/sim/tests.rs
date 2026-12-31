use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll, Wake};

use super::*;
use crate::peripheral::PeripheralId;
use crate::sim::net::{Electrical, Element, Level, Square, Threshold, Thresholds, Wave};
use crate::units::{Frequency, Resistance, Voltage};

/// The bench, as faults name it.
fn the_bench() -> Component {
    Component { reference: "bench".into(), value: None }
}

/// `finding`, made by the bench: the first component of each test.
fn of_bench(finding: Finding<()>) -> Finding {
    finding.of(ComponentId(0))
}

/// A device made from a closure that is called on every poll.
struct Probe<F>(F);

impl<F: FnMut(&mut DeviceCx) + Send + 'static> Device for Probe<F> {
    fn poll(&mut self, cx: &mut DeviceCx) {
        (self.0)(cx);
    }
}

/// A log that devices and tasks write to: they are `Send`.
type Log<T> = Arc<Mutex<Vec<T>>>;

#[test]
fn a_supply_holds_its_voltage_between_its_rails() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    assert_eq!(sim.voltage(rails.vcc, rails.gnd), Some(3.3));
    assert_eq!((sim.nets().name(rails.vcc), sim.nets().name(rails.gnd)), ("VCC", "GND"));
}

/// An input that was registered before the source reads the voltage it gives.
#[test]
fn a_source_added_after_a_comparator_changes_what_it_reads() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let crossing = sim.crossing_add(rails.vcc, rails.gnd, 1.8);
    assert_eq!(sim.nets().reading(crossing), Level::Floating);
    sim.source_add(rails.vcc, rails.gnd, 3.3);
    assert_eq!(sim.nets().reading(crossing), Level::High);
}

/// Another comparator at the same voltage stays where it is.
#[test]
fn a_comparator_that_is_moved_reads_against_its_new_voltage() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let mut add = || sim.nets_mut().crossing_add_movable(rails.vcc, rails.gnd, 1.8, Time::ZERO);
    let (moved, other) = (add(), add());
    let fixed = sim.crossing_add(rails.vcc, rails.gnd, 1.8);
    let polls = Log::default();
    let log = polls.clone();
    let mut bench = sim.component_build("bench", None);
    bench.add(Probe(move |cx: &mut DeviceCx| {
        cx.watch(rails.vcc);
        log.lock().unwrap().push((cx.time, cx.nets.reading(moved)));
        match cx.time.as_ps() / 1_000_000 {
            0 => cx.wake_at(Time::from_us(5)),
            5 => cx.crossing_move(moved, Voltage::from_mv(3_301)),
            _ => {}
        }
    }));
    sim.run_until(Time::from_us(10)).unwrap();
    let at_5 = Time::from_us(5);
    assert_eq!(
        *polls.lock().unwrap(),
        [(Time::ZERO, Level::High), (at_5, Level::High), (at_5, Level::Low)],
        "polled again as its reading changed"
    );
    let read = [moved, other, fixed].map(|crossing| sim.nets().reading(crossing));
    assert_eq!(read, [Level::Low, Level::High, Level::High]);
}

/// As a comparator whose inputs a multiplexer selects: it follows the nets it
/// is aimed at, and no longer those before.
#[test]
fn a_comparator_that_is_aimed_elsewhere_reads_its_new_nets() {
    let us = Time::from_us;
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let [a, b, reference] = ["A", "B", "REF"].map(|name| sim.net_add(name));
    let [of_a, of_b, of_reference] =
        [(a, 1.0), (b, 2.0), (reference, 1.5)].map(|(net, v)| sim.source_add(net, rails.gnd, v));
    let nets = sim.nets_mut();
    let crossing = nets.crossing_add_movable(a, rails.gnd, 0.5, Time::ZERO);
    assert_eq!(nets.reading(crossing), Level::High);
    nets.crossing_aim(crossing, a, reference, 0.0, us(1));
    assert_eq!((nets.input_net(crossing), nets.reading(crossing)), (a, Level::Low));
    let changes = nets.changes(b);
    nets.crossing_aim(crossing, b, reference, 0.0, us(2));
    assert_eq!((nets.input_net(crossing), nets.reading(crossing)), (b, Level::High));
    assert_eq!(nets.changes(b), changes + 1);
    nets.source_set(of_a, 0.0, us(3));
    nets.source_set(of_reference, 2.5, us(4));
    assert_eq!(nets.reading(crossing), Level::Low);
    nets.source_set(of_b, 3.0, us(5));
    let expected = [(0, true), (1, false), (2, true), (4, false), (5, true)]
        .map(|(at, high)| (us(at), if high { Level::High } else { Level::Low }));
    assert_eq!(nets.readings(crossing), expected);
}

#[test]
#[should_panic(expected = "only a comparator that was registered as movable")]
fn a_comparator_that_others_may_share_cannot_be_moved() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let crossing = sim.crossing_add(rails.vcc, rails.gnd, 1.8);
    sim.nets_mut().crossing_move(crossing, 2.0, Time::ZERO);
}

#[test]
fn a_device_is_polled_at_the_times_it_asks_for() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("OUT");
    let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    // Toggles every 5 us, three times, starting at 5 us.
    let mut toggles = 0;
    sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
        if cx.time > Time::ZERO {
            toggles += 1;
            cx.drive(driver, if toggles % 2 == 1 { Drive::High } else { Drive::Low });
        }
        if toggles < 3 {
            cx.wake_at(cx.time + Time::from_us(5));
            cx.wake_at(cx.time + Time::from_us(50)); // the earlier one counts
        }
    }));

    assert_eq!(sim.run_until(Time::from_us(12)), Ok(Stop::Deadline));
    assert_eq!(sim.now(), Time::from_us(12));
    assert_eq!(sim.nets().level(net), Level::Low);
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    assert_eq!(
        sim.nets().history(net),
        [
            (Time::ZERO, Level::Floating),
            (Time::from_us(5), Level::High),
            (Time::from_us(10), Level::Low),
            (Time::from_us(15), Level::High),
        ]
    );
}

/// Two devices hand a net over in one round, polled in either order:
/// one lets go as the other takes over. The net never changes, so the
/// device watching it is not woken.
#[test]
fn a_handover_in_one_round_does_not_wake_a_watcher() {
    for order in [[0, 1], [1, 0]] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let bench = sim.component_add("bench", None);
        sim.rails_set(bench, rails);
        let net = sim.net_add("BUS");
        let drivers = [
            sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
            sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
        ];
        sim.drive(drivers[0], Drive::Low);
        for me in order {
            let driver = drivers[me];
            sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
                if cx.time == Time::ZERO {
                    cx.wake_at(Time::from_us(10));
                } else {
                    cx.drive(driver, if me == 0 { Drive::HighZ } else { Drive::Low });
                }
            }));
        }
        let polls: Log<Time> = Log::default();
        let log = polls.clone();
        let watcher =
            sim.build(bench).add(Probe(move |cx: &mut DeviceCx| log.lock().unwrap().push(cx.time)));
        sim.watch(net, watcher.device());
        sim.run_until(Time::from_us(20)).unwrap();
        assert_eq!(*polls.lock().unwrap(), [Time::ZERO], "order {order:?}");
        assert_eq!(sim.nets().history(net), [(Time::ZERO, Level::Low)]);
    }
}

#[test]
fn a_short_circuit_stops_the_run_naming_the_components_of_its_drivers() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (u1, bench) = (sim.component_add("U1", Some("74HC74")), sim.component_add("bench", None));
    sim.rails_set(u1, rails);
    sim.rails_set(bench, rails);
    let net = sim.net_add("PA5");
    let (low, high) = (
        sim.build(u1).driver_add(net, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
    );
    sim.drive(low, Drive::Low);
    sim.driver_schedule(high, Drive::High, Time::from_us(3));
    let components =
        vec![Component { reference: "U1".into(), value: Some("74HC74".into()) }, the_bench()];
    assert_eq!(
        sim.run_until(Time::from_us(10)),
        Err(Fault::ShortCircuit { net: "PA5".into(), time: Time::from_us(3), components })
    );
}

/// A component's drivers connect their nets to the nets of the rails it
/// was given before its model was built.
#[test]
fn a_components_drivers_are_on_the_rails_it_was_given() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("3V3", "GND");
    assert_eq!((sim.nets().name(rails.vcc), sim.nets().name(rails.gnd)), ("3V3", "GND"));
    sim.source_add(rails.vcc, rails.gnd, 3.3);
    let u1 = sim.component_add("U1", None);
    assert_eq!(sim.rails(u1), None);
    sim.rails_set(u1, rails);
    assert_eq!(sim.rails(u1), Some(rails));
    let net = sim.net_add("PA5");
    let driver = sim.build(u1).driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(driver, Drive::High);
    assert_eq!(sim.voltage(net, rails.gnd), Some(3.3));
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
}

/// A component can be put on its rails where its model is built.
#[test]
fn a_component_is_put_on_rails_as_it_is_built() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_build("bench", None).on(rails);
    let component = bench.component();
    assert_eq!(sim.rails(component), Some(rails));
}

/// A task that waits for a net to cross a voltage wakes when it does, not
/// when the net's level changes without crossing it. A pull-up loaded
/// through 40 kΩ to GND leaves the net at 4 V, low but above 2 V, and
/// another 2.5 kΩ takes it to below 1 V.
#[test]
fn a_task_waits_for_a_net_to_cross_a_voltage() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    sim.source_add(rails.vcc, rails.gnd, 5.0);
    let mut bench = sim.component_build("bench", None).on(rails);
    let net = bench.net_add("NET");
    let pull_up =
        bench.driver_add(net, Electrical { pull_up: 10_000.0, ..Electrical::PLACEHOLDER });
    bench.drive(pull_up, Drive::PullUp);
    let weak = bench.driver_add(net, Electrical { low: 40_000.0, ..Electrical::PLACEHOLDER });
    let strong = bench.driver_add(net, Electrical { low: 2_500.0, ..Electrical::PLACEHOLDER });
    let crossing = bench.crossing_add(net, rails.gnd, 2.0);
    let task = bench.spawn(move |cx| async move {
        let level = cx.crossed(crossing).await;
        (level, cx.now(), cx.level(net))
    });
    sim.driver_schedule(weak, Drive::Low, Time::from_us(10));
    sim.driver_schedule(strong, Drive::Low, Time::from_us(20));
    assert_eq!(sim.run_until(Time::from_us(30)), Ok(Stop::Deadline));
    assert_eq!(sim.result_take(&task), Some((Level::Low, Time::from_us(20), Level::Low)));
    assert_eq!(sim.nets().history(net)[1], (Time::from_us(10), Level::Low));
}

/// A source changed during a run holds its new voltage from then on, and
/// a comparator reads it from then.
#[test]
fn a_source_changed_during_a_run_holds_its_new_voltage_from_then_on() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let supply = sim.source_add(rails.vcc, rails.gnd, 5.0);
    let crossing = sim.crossing_add(rails.vcc, rails.gnd, 4.3);
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    sim.source_set(supply, 4.0);
    assert_eq!(sim.voltage(rails.vcc, rails.gnd), Some(4.0));
    let readings = [(Time::ZERO, Level::High), (Time::from_us(10), Level::Low)];
    assert_eq!(sim.nets().readings(crossing), readings);
}

/// A task reads a net with thresholds against the rails of its own
/// component, and one whose component has none cannot tell low from high.
#[test]
fn a_task_reads_a_net_against_its_components_rails() {
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) };
    let mut sim = Sim::new();
    let (board, logic) = (sim.rails_add("5V", "GND"), sim.rails_add("3V3", "GND"));
    sim.source_add(board.vcc, board.gnd, 5.0);
    sim.source_add(logic.vcc, logic.gnd, 3.3);
    sim.source_add(logic.gnd, board.gnd, 0.0);
    let net = sim.net_add("NET");
    let output = sim.component_build("U1", None).on(logic).driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(output, Drive::High);
    let floating = sim.net_add("FLOATING");
    let read = |cx: TaskCx| async move { [cx.read(net, cmos), cx.read(floating, cmos)] };
    let tasks = [
        sim.component_build("U2", None).on(logic).spawn(read),
        sim.component_build("U3", None).on(board).spawn(read),
        sim.component_build("U4", None).spawn(read),
    ];
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    let [same, other, none] = tasks.map(|task| sim.result_take(&task).unwrap());
    assert_eq!(same, [Level::High, Level::Floating]);
    assert_eq!(other, [Level::Unknown, Level::Floating], "3.3 V is below 0.7 of 5 V");
    assert_eq!(none, [Level::Unknown, Level::Floating]);
}

/// Nothing has rails unless it is given them, as on a board. A component
/// whose supply pins are left open cannot drive anything.
#[test]
fn a_component_without_rails_that_drives_a_net_stops_the_run() {
    let mut sim = Sim::new();
    let u1 = sim.component_add("U1", Some("74HC74"));
    let net = sim.net_add("PA5");
    let driver = sim.build(u1).driver_add(net, Electrical::PLACEHOLDER);
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline), "not driving: no fault");
    sim.driver_schedule(driver, Drive::High, Time::from_us(3));
    let component = Component { reference: "U1".into(), value: Some("74HC74".into()) };
    let fault = ComponentFault::NoRails { net: "PA5".into(), time: Time::from_us(3) };
    assert_eq!(sim.run_until(Time::from_us(10)), Err(Fault::Component { component, fault }));
}

/// Opposing drivers within one round, resolved by the end of it, are no
/// short: the order the effects are applied in is not the circuit.
#[test]
fn a_conflict_that_a_round_resolves_is_no_short() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("BUS");
    let drivers = [
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
    ];
    sim.drive(drivers[0], Drive::Low);
    sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
        // Take over driving high while the other lets go.
        cx.drive(drivers[1], Drive::High);
        cx.drive(drivers[0], Drive::HighZ);
    }));
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(net), Level::High);
}

/// A stimulus on the edge of a device's change is applied first, so for
/// a round the two drive against each other. The device's round resolves
/// that at the same instant: it lasts no time, so it is no short. A short
/// that lasts is reported at the instant it started.
#[test]
fn a_short_is_one_only_if_it_outlasts_its_instant() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("CLK");
    let (clock, probe) = (
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
    );
    sim.build(bench).add(Probe(move |cx: &mut DeviceCx| match cx.time.as_ps() / 1_000_000 {
        0 => {
            cx.drive(clock, Drive::High);
            cx.wake_at(Time::from_us(2));
        }
        2 => {
            cx.drive(clock, Drive::Low);
            cx.wake_at(Time::from_us(3));
        }
        _ => cx.drive(clock, Drive::High),
    }));
    sim.driver_schedule(probe, Drive::Low, Time::from_us(2));
    assert_eq!(
        sim.run_until(Time::from_us(10)),
        Err(Fault::ShortCircuit {
            net: "CLK".into(),
            time: Time::from_us(3),
            components: vec![the_bench()],
        })
    );
}

/// An instant ends only when nothing is left to do at it, events on the
/// queue for it included: a device that asks to be polled again at the
/// same instant can still resolve a short.
#[test]
fn a_short_that_a_wake_at_the_same_instant_resolves_is_no_short() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("CLK");
    let (clock, probe) = (
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
    );
    let mut polls = 0;
    sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
        polls += 1;
        match polls {
            1 => {
                cx.drive(clock, Drive::High);
                cx.wake_at(Time::from_us(2));
            }
            2 => cx.wake_at(cx.time),
            _ => cx.drive(clock, Drive::Low),
        }
    }));
    sim.driver_schedule(probe, Drive::Low, Time::from_us(2));
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(net), Level::Low);
}

/// Like a short, a contention that the rounds of its instant resolve is
/// none, and one that lasts is found at the instant it started.
#[test]
fn a_contention_is_one_only_if_it_outlasts_its_instant() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("BUS");
    let (output, other) = (
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
    );
    sim.build(bench).push_pull(output, "a buffer");
    sim.build(bench).add(Probe(move |cx: &mut DeviceCx| match cx.time.as_ps() / 1_000_000 {
        0 => {
            cx.drive(output, Drive::Low);
            cx.wake_at(Time::from_us(2));
        }
        2 => {
            cx.drive(output, Drive::HighZ);
            cx.wake_at(Time::from_us(3));
        }
        _ => cx.drive(output, Drive::Low),
    }));
    sim.driver_schedule(other, Drive::Low, Time::from_us(2));
    sim.allow(FindingKind::Contention);
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    let found = of_bench(Finding::contention(net, Time::from_us(3), "a buffer"));
    assert_eq!(sim.findings(), [found]);
}

/// An output into a load that draws more than its maximum current is a
/// finding, which stops the run unless it is allowed: 25 Ω into 100 Ω from
/// 5 V carries 40 mA, over a rating of 25 mA.
#[test]
fn an_overcurrent_is_a_finding() {
    for allowed in [false, true] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        sim.source_add(rails.vcc, rails.gnd, 5.0);
        let mut bench = sim.component_build("bench", None).on(rails);
        let net = bench.net_add("PIN");
        let rated = Electrical {
            high: 25.0,
            max_sink: 0.025,
            max_source: 0.025,
            ..Electrical::PLACEHOLDER
        };
        let output = bench.driver_add(net, rated);
        bench.push_pull(output, "Y");
        let load =
            bench.driver_add(net, Electrical { pull_down: 100.0, ..Electrical::PLACEHOLDER });
        bench.drive(load, Drive::PullDown);
        sim.driver_schedule(output, Drive::High, Time::from_us(3));
        if allowed {
            sim.allow(FindingKind::Overcurrent);
        }
        let finding = Finding::overcurrent(net, Time::from_us(3), "Y");
        let fault = ComponentFault::Finding {
            kind: FindingKind::Overcurrent,
            net: Some("PIN".into()),
            time: finding.time,
            by: "Y",
        };
        let expected = if allowed {
            Ok(Stop::Deadline)
        } else {
            Err(Fault::Component { component: the_bench(), fault })
        };
        assert_eq!(sim.run_until(Time::from_us(10)), expected);
        assert_eq!(sim.findings(), [of_bench(finding)]);
    }
}

/// A contention names the component of the push-pull output, not that
/// of the other driver, and each driver belongs to the component whose
/// builder made it.
#[test]
fn a_contention_names_the_component_of_the_push_pull_output() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (u1, bench) = (sim.component_add("U1", None), sim.component_add("bench", None));
    sim.rails_set(u1, rails);
    sim.rails_set(bench, rails);
    let net = sim.net_add("BUS");
    let output = sim.build(u1).driver_add(net, Electrical::PLACEHOLDER);
    sim.build(u1).push_pull(output, "Q");
    let other = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    assert_eq!((sim.nets().component_of(output), sim.nets().component_of(other)), (u1, bench));
    sim.drive(output, Drive::High);
    sim.driver_schedule(other, Drive::High, Time::from_us(3));
    sim.allow(FindingKind::Contention);
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(sim.findings(), [Finding::contention(net, Time::from_us(3), "Q").of(u1)]);
}

/// A push-pull output and another driver driving one net at once is a
/// contention, even when they agree: as soon as they do not, it is a
/// short.
#[test]
fn a_push_pull_output_driving_with_another_is_a_contention() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("BUS");
    let (output, other) = (
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
    );
    sim.build(bench).push_pull(output, "a buffer");
    sim.drive(output, Drive::High);
    sim.driver_schedule(other, Drive::High, Time::from_us(3));
    let finding = Finding::contention(net, Time::from_us(3), "a buffer");
    assert_eq!(
        sim.run_until(Time::from_us(10)),
        Err(Fault::Component {
            component: the_bench(),
            fault: ComponentFault::Finding {
                kind: FindingKind::Contention,
                net: Some("BUS".into()),
                time: finding.time,
                by: "a buffer",
            },
        })
    );
    assert_eq!(sim.findings(), [of_bench(finding)]);
}

/// Driving to a level nobody knows is driving: it is a contention too,
/// as is another driver that does.
#[test]
fn a_contention_includes_unknown_levels() {
    for (mine, theirs) in [(Drive::Unknown, Drive::Low), (Drive::High, Drive::Unknown)] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let bench = sim.component_add("bench", None);
        sim.rails_set(bench, rails);
        let net = sim.net_add("BUS");
        let (output, other) = (
            sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
            sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
        );
        sim.build(bench).push_pull(output, "a buffer");
        sim.drive(output, mine);
        sim.driver_schedule(other, theirs, Time::from_us(3));
        sim.allow(FindingKind::Contention);
        assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
        let finding = Finding::contention(net, Time::from_us(3), "a buffer");
        assert_eq!(sim.findings(), [of_bench(finding)]);
    }
}

/// Pulls, and outputs that let go, are not driving. Nor is a contention
/// that a round resolves, such as one output taking over as the other
/// lets go. Open-drain outputs, which are not push-pull, may drive low
/// together.
#[test]
fn pulls_handovers_and_open_drain_outputs_are_no_contention() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let bus = sim.net_add("BUS");
    let (output, other) = (
        sim.build(bench).driver_add(bus, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(bus, Electrical::PLACEHOLDER),
    );
    let pull = sim.build(bench).driver_add(bus, Electrical::PLACEHOLDER);
    sim.build(bench).push_pull(output, "a buffer");
    sim.drive(output, Drive::Low);
    sim.drive(pull, Drive::PullUp);
    sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
        if cx.time == Time::ZERO {
            cx.wake_at(Time::from_us(2));
        } else {
            cx.drive(other, Drive::High);
            cx.drive(output, Drive::HighZ);
        }
    }));
    let sda = sim.net_add("SDA");
    let open_drain = [
        sim.build(bench).driver_add(sda, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(sda, Electrical::PLACEHOLDER),
    ];
    for driver in open_drain {
        sim.drive(driver, Drive::Low);
    }
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    assert_eq!(sim.findings(), []);
}

/// A contention is found once, when it starts, and again only after it
/// has ended.
#[test]
fn a_contention_is_found_when_it_starts() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("BUS");
    let (output, other) = (
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(net, Electrical::PLACEHOLDER),
    );
    sim.build(bench).push_pull(output, "a buffer");
    sim.allow(FindingKind::Contention);
    sim.drive(output, Drive::Low);
    for (us, drive) in [(1, Drive::Low), (2, Drive::Unknown), (3, Drive::HighZ), (4, Drive::Low)] {
        sim.driver_schedule(other, drive, Time::from_us(us));
    }
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    let found = |us| of_bench(Finding::contention(net, Time::from_us(us), "a buffer"));
    assert_eq!(sim.findings(), [found(1), found(4)]);
}

/// A device of the bench's that reports reading a floating input at
/// 2 us.
fn reads_floating_input(sim: &mut Sim) -> NetId {
    let net = sim.net_add("BUTTON");
    sim.component_build("bench", None).add(Probe(move |cx: &mut DeviceCx| {
        if cx.time == Time::ZERO {
            cx.wake_at(Time::from_us(2));
        } else {
            cx.report(Finding::floating_input(net, cx.time, "a probe"));
        }
    }));
    net
}

#[test]
fn a_finding_stops_the_run_unless_its_kind_is_allowed() {
    let mut sim = Sim::new();
    reads_floating_input(&mut sim);
    let fault = sim.run_until(Time::from_us(10)).unwrap_err();
    assert_eq!(
        fault,
        Fault::Component {
            component: the_bench(),
            fault: ComponentFault::Finding {
                kind: FindingKind::FloatingInput,
                net: Some("BUTTON".into()),
                time: Time::from_us(2),
                by: "a probe",
            },
        }
    );
    assert_eq!(
        fault.to_string(),
        "bench: a probe read a floating input on BUTTON at 2 µs \
         (allow FloatingInput findings if intended)"
    );

    let mut sim = Sim::new();
    let net = reads_floating_input(&mut sim);
    sim.allow(FindingKind::FloatingInput);
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    let finding = Finding::floating_input(net, Time::from_us(2), "a probe");
    assert_eq!(sim.findings(), [of_bench(finding)]);
}

/// A finding reported twice in a row, as by a peripheral that starts
/// over and looks again, is recorded once.
#[test]
fn the_same_finding_twice_in_a_row_is_recorded_once() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("BUTTON");
    let finding = Finding::floating_input(net, Time::ZERO, "a probe");
    sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
        cx.report(finding);
        cx.report(finding);
    }));
    sim.allow(FindingKind::FloatingInput);
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(sim.findings(), [of_bench(finding)]);
}

/// A component's value can be given once its model knows it, as a chip's
/// name is.
#[test]
fn a_component_is_given_its_value_once_known() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    sim.value_set(u1, "ATmega328P".into());
    assert_eq!(sim.component(u1).to_string(), "U1 (ATmega328P)");
}

/// A builder reads the simulation it builds into.
#[test]
fn a_builder_sees_its_simulation() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("CLK");
    assert_eq!(sim.build(bench).nets().find("CLK"), Some(net));
}

/// Between runs, nets can be driven directly.
#[test]
fn nets_can_be_driven_between_runs() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("EN");
    let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.run_until(Time::from_us(1)).unwrap();
    let now = sim.now();
    sim.nets_mut().drive(driver, Drive::High, now);
    assert_eq!(sim.nets().level(net), Level::High);
}

/// A finding reported again at one instant is recorded once even with
/// another found in between, which only the order things ran in decides.
#[test]
fn the_same_finding_twice_at_one_instant_is_recorded_once() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("BUTTON");
    let other = sim.net_add("ENABLE");
    let finding = Finding::floating_input(net, Time::ZERO, "a probe");
    let between = Finding::floating_input(other, Time::ZERO, "a probe");
    let later = Finding::floating_input(net, Time::from_us(1), "a probe");
    sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
        if cx.time == Time::ZERO {
            cx.report(finding);
            cx.report(between);
            cx.report(finding);
            cx.wake_at(Time::from_us(1));
        } else {
            cx.report(later);
        }
    }));
    sim.allow(FindingKind::FloatingInput);
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(sim.findings(), [finding, between, later].map(of_bench));
}

#[test]
fn a_finding_allowed_on_one_net_still_stops_the_run_on_another() {
    let mut sim = Sim::new();
    let net = reads_floating_input(&mut sim);
    sim.allow_on(FindingKind::FloatingInput, net);
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    let finding = Finding::floating_input(net, Time::from_us(2), "a probe");
    assert_eq!(sim.findings(), [of_bench(finding)]);

    let mut sim = Sim::new();
    reads_floating_input(&mut sim);
    let other = sim.net_add("OTHER");
    sim.allow_on(FindingKind::FloatingInput, other);
    assert!(matches!(
        sim.run_until(Time::from_us(10)),
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::FloatingInput, .. },
            ..
        })
    ));
}

#[test]
fn a_task_that_faults_stops_the_run_with_its_fault() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    sim.build(bench).spawn(|cx| async move {
        cx.delay(Time::from_us(2)).await;
        cx.fault(ComponentFault::Unmodelled { what: "the part's self-test" });
    });
    let fault = sim.run_until(Time::from_us(10)).unwrap_err();
    let fault_in_bench = |fault| Fault::Component { component: the_bench(), fault };
    assert_eq!(fault, fault_in_bench(ComponentFault::Unmodelled { what: "the part's self-test" }));
    assert_eq!(sim.now(), Time::from_us(2));
}

/// What a builder makes names its component in its findings: its tasks,
/// the handles it gives, its push-pull outputs and its devices. What
/// does not build, such as adding a net, goes through to the simulation.
#[test]
fn findings_name_the_component_whose_builder_made_them() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let u1 = sim.component_add("U1", Some("74HC74"));
    sim.rails_set(u1, rails);
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let mut b = sim.build(u1);
    let d = b.net_add("D");
    let bus = b.net_add("BUS");
    b.spawn(move |cx| async move {
        cx.delay(Time::from_us(1)).await;
        cx.report(Finding::floating_input(d, cx.now(), "D"));
    });
    let output = b.driver_add(bus, Electrical::PLACEHOLDER);
    b.push_pull(output, "Q");
    let handle = b.cx();
    let probe = b.add(Probe(move |cx: &mut DeviceCx| {
        if cx.time < Time::from_us(4) {
            cx.wake_at(Time::from_us(4));
        } else {
            cx.report(Finding::busy(cx.time, "a probe"));
        }
    }));
    let mut b = sim.build(bench);
    let other = b.driver_add(bus, Electrical::PLACEHOLDER);
    b.spawn(move |cx| async move {
        cx.delay(Time::from_us(3)).await;
        handle.report(Finding::hold_time(d, cx.now(), "D after CLK"));
    });
    sim.drive(output, Drive::High);
    sim.driver_schedule(other, Drive::High, Time::from_us(2));
    for kind in [
        FindingKind::FloatingInput,
        FindingKind::Contention,
        FindingKind::HoldTime,
        FindingKind::Busy,
    ] {
        sim.allow(kind);
    }
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    let named: Vec<_> =
        sim.findings().iter().map(|finding| (finding.by, finding.component)).collect();
    assert_eq!(named, [("D", u1), ("Q", u1), ("D after CLK", u1), ("a probe", u1)]);
    assert_eq!(sim.nets().name(d), "D");
    assert_eq!(sim.component_of(probe.device()), u1);
}

/// A fault that a task of a builder stops the run with names the
/// builder's component.
#[test]
fn a_fault_names_the_component_whose_builder_made_its_task() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let ic3 = sim.component_add("IC3", Some("PCF8574"));
    sim.rails_set(ic3, rails);
    sim.build(ic3).spawn(|cx| async move {
        cx.delay(Time::from_us(2)).await;
        cx.fault(ComponentFault::Unmodelled { what: "a 10-bit address" });
    });
    assert_eq!(
        sim.run_until(Time::from_us(10)),
        Err(Fault::Component {
            component: Component { reference: "IC3".into(), value: Some("PCF8574".into()) },
            fault: ComponentFault::Unmodelled { what: "a 10-bit address" },
        })
    );
}

/// A finding that stops the run gives the name of its component.
#[test]
fn a_finding_that_stops_the_run_names_its_component() {
    let mut sim = Sim::new();
    let d = sim.net_add("D");
    sim.component_build("U1", None).spawn(move |cx| async move {
        cx.delay(Time::from_us(2)).await;
        cx.report(Finding::floating_input(d, cx.now(), "D"));
    });
    assert_eq!(
        sim.run_until(Time::from_us(10)),
        Err(Fault::Component {
            component: Component { reference: "U1".into(), value: None },
            fault: ComponentFault::Finding {
                kind: FindingKind::FloatingInput,
                net: Some("D".into()),
                time: Time::from_us(2),
                by: "D",
            },
        })
    );
}

/// Two devices that each drive their own net high at 10 us, and note
/// what they see on the other's net whenever they are polled after
/// the start. Returns (time, device, level seen), sorted.
fn two_observers(order: [usize; 2]) -> Vec<(Time, usize, Level)> {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let nets = ["A", "B"].map(|name| sim.net_add(name));
    let drivers = nets.map(|net| sim.build(bench).driver_add(net, Electrical::PLACEHOLDER));
    let log: Log<(Time, usize, Level)> = Log::default();
    for me in order {
        let (theirs, log) = (nets[1 - me], log.clone());
        let mut driven = false;
        let id = sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
            if cx.time == Time::ZERO {
                cx.wake_at(Time::from_us(10));
                return;
            }
            log.lock().unwrap().push((cx.time, me, cx.nets.level(theirs)));
            if !driven {
                driven = true;
                cx.drive(drivers[me], Drive::High);
            }
        }));
        sim.watch(theirs, id.device());
    }
    sim.run_until(Time::from_us(20)).unwrap();
    let mut log = log.lock().unwrap().clone();
    log.sort_by_key(|&(time, me, level)| (time, level == Level::High, me));
    log
}

/// A CPU that does one thing each time it runs, then sleeps.
struct Sleeper {
    name: char,
    time: Time,
    log: Log<(char, Time)>,
}

impl Device for Sleeper {
    fn poll(&mut self, _: &mut DeviceCx) {}
}

impl Cpu for Sleeper {
    fn local_time(&self) -> Time {
        self.time
    }

    fn cycles(&self) -> u64 {
        // An instruction takes 1 µs, a cycle of a 1 MHz clock.
        self.time.as_ps() / Time::from_us(1).as_ps()
    }

    fn step(&mut self, _: Time) -> Result<Activity, ComponentFault> {
        self.execute(self.time)
    }

    fn execute(&mut self, _: Time) -> Result<Activity, ComponentFault> {
        self.log.lock().unwrap().push((self.name, self.time));
        self.time += Time::from_us(1);
        Ok(Activity::Blocked { wake: None })
    }

    fn resume(&mut self, _: &mut DeviceCx) -> Result<Activity, ComponentFault> {
        unreachable!("a sleeper does not wait for an access")
    }

    fn idle_until(&mut self, until: Time) {
        self.time = self.time.max(until);
    }
}

/// Something happening elsewhere gives a blocked CPU nothing to do, so
/// it is not run again. Polling it is what wakes it.
#[test]
fn a_blocked_cpu_runs_again_only_once_it_is_polled() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let log = Log::default();
    let sleeper = |name, sim: &mut Sim| {
        let net = sim.net_add(format!("WAKE_{name}"));
        let id = sim.build(bench).cpu_add(Sleeper { name, time: Time::ZERO, log: log.clone() });
        sim.watch(net, id.device());
        (id, sim.build(bench).driver_add(net, Electrical::PLACEHOLDER))
    };
    let (a, wake_a) = sleeper('A', &mut sim);
    let (b, _) = sleeper('B', &mut sim);
    sim.driver_schedule(wake_a, Drive::High, Time::from_us(10));

    assert_eq!(sim.advance_to(Time::from_us(20)), Ok(Stop::Deadline));
    assert_eq!(
        *log.lock().unwrap(),
        [('A', Time::ZERO), ('B', Time::ZERO), ('A', Time::from_us(10))]
    );
    // Both slept until the end of the run.
    assert_eq!(sim.get(a).time, Time::from_us(20));
    assert_eq!(sim.get(b).time, Time::from_us(20));
}

/// A run that ends because nothing is left to do ends at one time for every
/// CPU, so that none of them runs in the past when the next one starts.
#[test]
fn a_halted_run_leaves_every_cpu_at_the_time_it_ended() {
    let mut sim = Sim::new();
    let bench = sim.component_add("bench", None);
    let log = Log::default();
    let sleeper = |name, time| Sleeper { name, time, log: log.clone() };
    let a = sim.build(bench).cpu_add(sleeper('A', Time::ZERO));
    let b = sim.build(bench).cpu_add(sleeper('B', Time::from_us(100)));

    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    let end = Time::from_us(101);
    assert_eq!((sim.now(), sim.get(a).time, sim.get(b).time), (end, end, end));
    log.lock().unwrap().clear();
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    assert_eq!(*log.lock().unwrap(), [('A', end), ('B', end)]);
}

/// An event after the last CPU stopped is part of the run, and the CPU sleeps
/// until it.
#[test]
fn a_cpu_sleeps_through_the_last_event_of_a_halted_run() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.driver_schedule(driver, Drive::High, Time::from_us(7));
    let sleeper = Sleeper { name: 'A', time: Time::ZERO, log: Log::default() };
    let a = sim.build(bench).cpu_add(sleeper);

    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    assert_eq!((sim.now(), sim.get(a).time), (Time::from_us(7), Time::from_us(7)));
}

/// Stepping a CPU runs one instruction. One that leaves it blocked lets it
/// sleep until the next event.
#[test]
fn a_cpu_that_a_step_leaves_blocked_sleeps_until_the_next_event() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.driver_schedule(driver, Drive::High, Time::from_us(7));
    let log = Log::default();
    let a = sim.build(bench).cpu_add(Sleeper { name: 'A', time: Time::ZERO, log: log.clone() });

    assert_eq!(sim.step(a.device()), Ok(()));
    assert_eq!(*log.lock().unwrap(), [('A', Time::ZERO)]);
    assert_eq!(sim.get(a).time, Time::from_us(7));
    assert_eq!(sim.nets().level(net), Level::High);
}

/// A CPU that runs on, one instruction of 1 µs at a time, and notes when
/// each starts.
struct Ticker {
    time: Time,
    log: Log<Time>,
}

impl Device for Ticker {
    fn poll(&mut self, _: &mut DeviceCx) {}
}

impl Cpu for Ticker {
    fn local_time(&self) -> Time {
        self.time
    }

    fn cycles(&self) -> u64 {
        // An instruction takes 1 µs, a cycle of a 1 MHz clock.
        self.time.as_ps() / Time::from_us(1).as_ps()
    }

    fn step(&mut self, _: Time) -> Result<Activity, ComponentFault> {
        unreachable!("the tests only run a ticker")
    }

    fn execute(&mut self, _: Time) -> Result<Activity, ComponentFault> {
        self.log.lock().unwrap().push(self.time);
        self.time += Time::from_us(1);
        Ok(Activity::Running)
    }

    fn resume(&mut self, _: &mut DeviceCx) -> Result<Activity, ComponentFault> {
        unreachable!("a ticker does not wait for an access")
    }

    fn idle_until(&mut self, until: Time) {
        self.time = self.time.max(until);
    }
}

/// A task that ends the run ends it before a CPU runs another instruction.
#[test]
fn a_task_ends_the_run_before_a_cpu_runs_on() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let log = Log::default();
    sim.build(bench).cpu_add(Ticker { time: Time::ZERO, log: log.clone() });
    sim.build(bench).spawn(|cx| async move {
        cx.delay(Time::from_us(3)).await;
        cx.stop();
    });

    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Requested));
    assert_eq!(*log.lock().unwrap(), [0, 1, 2].map(Time::from_us));
    assert_eq!(sim.now(), Time::from_us(3));
}

/// A CPU can be had whatever its type, through an `Id<dyn Cpu>`.
#[test]
fn a_cpu_can_be_had_whatever_its_type() {
    let mut sim = Sim::new();
    let bench = sim.component_add("bench", None);
    let id = sim.build(bench).cpu_add(Ticker { time: Time::ZERO, log: Log::default() });
    assert_eq!(sim.run_until(Time::from_us(4)), Ok(Stop::Deadline));

    let cpu = sim.cpu(id.into());
    assert_eq!((cpu.local_time(), cpu.cycles()), (Time::from_us(4), 4));
}

/// A device that was not added as a CPU does not run as one, so it cannot
/// be had as one, even if its type is a CPU.
#[test]
#[should_panic(expected = "device was added as a CPU")]
fn a_device_not_added_as_a_cpu_cannot_be_had_as_one() {
    let mut sim = Sim::new();
    let bench = sim.component_add("bench", None);
    let id = sim.build(bench).add(Ticker { time: Time::ZERO, log: Log::default() });
    sim.cpu(id.into());
}

/// A CPU each of whose instructions reaches outside it, at the given
/// times. It logs the level of `IN` that each access sees, and drives `output`
/// high in the last.
struct Accessor {
    name: char,
    time: Time,
    accesses: Vec<Time>,
    input: NetId,
    output: Option<DriverId>,
    log: Log<(char, Time, Level)>,
}

impl Device for Accessor {
    fn poll(&mut self, _: &mut DeviceCx) {}
}

impl Cpu for Accessor {
    fn local_time(&self) -> Time {
        self.time
    }

    fn cycles(&self) -> u64 {
        unreachable!("the tests do not count an accessor's cycles")
    }

    fn step(&mut self, _: Time) -> Result<Activity, ComponentFault> {
        unreachable!("the tests only run an accessor")
    }

    fn execute(&mut self, _: Time) -> Result<Activity, ComponentFault> {
        Ok(match self.accesses.first() {
            Some(&at) => Activity::Waiting(at),
            None => Activity::Blocked { wake: None },
        })
    }

    fn resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, ComponentFault> {
        let at = self.accesses.remove(0);
        assert_eq!(cx.time, at, "an access is resumed at its time");
        self.log.lock().unwrap().push((self.name, at, cx.nets.level(self.input)));
        self.time = at;
        if let Some(output) = self.output.filter(|_| self.accesses.is_empty()) {
            cx.drive(output, Drive::High);
        }
        Ok(Activity::Running)
    }

    /// Blocked only once it has made its accesses: its time no longer
    /// matters.
    fn idle_until(&mut self, _: Time) {}
}

/// A CPU that waits for an access lets the CPUs behind it run first,
/// and the access sees everything due by its time.
#[test]
fn accesses_of_several_cpus_happen_in_time_order() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let input = sim.net_add("IN");
    let driver = sim.build(bench).driver_add(input, Electrical::PLACEHOLDER);
    sim.driver_schedule(driver, Drive::Low, Time::ZERO);
    sim.driver_schedule(driver, Drive::High, Time::from_us(25));
    let log = Log::default();
    let us = |times: &[u64]| times.iter().map(|&us| Time::from_us(us)).collect();
    for (name, accesses) in [('A', us(&[30])), ('B', us(&[10, 20, 40]))] {
        sim.build(bench).cpu_add(Accessor {
            name,
            time: Time::ZERO,
            accesses,
            input,
            output: None,
            log: log.clone(),
        });
    }

    assert_eq!(sim.run_until(Time::from_us(50)), Ok(Stop::Halted));
    assert_eq!(
        *log.lock().unwrap(),
        [
            ('B', Time::from_us(10), Level::Low),
            ('B', Time::from_us(20), Level::Low),
            ('A', Time::from_us(30), Level::High),
            ('B', Time::from_us(40), Level::High),
        ]
    );
}

/// An instruction that waits for an access when another CPU reaches the
/// deadline still makes it, past the deadline, so that no run ends in the
/// middle of an instruction.
#[test]
fn an_instruction_waiting_for_an_access_at_the_deadline_finishes() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let input = sim.net_add("IN");
    sim.build(bench).cpu_add(Ticker { time: Time::ZERO, log: Log::default() });
    let log = Log::default();
    sim.build(bench).cpu_add(Accessor {
        name: 'A',
        time: Time::ZERO,
        accesses: vec![Time::from_us(12)],
        input,
        output: None,
        log: log.clone(),
    });

    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(*log.lock().unwrap(), [('A', Time::from_us(12), Level::Floating)]);
}

/// A finishes its instruction past the end of a run, where it drives FIRST at
/// 12 µs. B is behind it then, and in the next run drives the net that
/// `connect` gives, FIRST or SECOND, at 11 µs, before a change that has been
/// made already.
fn late_drive(connect: impl FnOnce(&mut Sim, [NetId; 2]) -> NetId) -> Result<Stop, Fault> {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let nets = ["FIRST", "SECOND"].map(|name| sim.net_add(name));
    let us = |times: &[u64]| times.iter().map(|&us| Time::from_us(us)).collect();
    let second = connect(&mut sim, nets);
    for (name, net, accesses) in [('A', nets[0], us(&[12])), ('B', second, us(&[10, 11]))] {
        let mut builder = sim.build(bench);
        let output = Some(builder.driver_add(net, Electrical::PLACEHOLDER));
        let log = Log::default();
        builder.cpu_add(Accessor { name, time: Time::ZERO, accesses, input: net, output, log });
    }
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    sim.run_until(Time::from_us(20))
}

fn out_of_order(net: &str) -> Result<Stop, Fault> {
    let (time, last) = (Time::from_us(11), Time::from_us(12));
    Err(Fault::OutOfOrder { net: net.into(), time, last })
}

#[test]
fn a_drive_before_the_last_change_of_its_net_stops_the_run() {
    let link = |sim: &mut Sim, ends: [NetId; 2]| {
        let resistance = Resistance::from_ohms(1_000);
        let link = sim.component_add("R1", None);
        sim.build(link).element_add(Element::Resistor { ends, resistance });
        ends[1]
    };
    assert_eq!(late_drive(|_, [first, _]| first), out_of_order("FIRST"), "both drive one net");
    assert_eq!(late_drive(link), out_of_order("SECOND"), "a resistor joins the two");
    assert_eq!(late_drive(|_, [_, second]| second), Ok(Stop::Halted), "nothing joins them");
}

/// FIRST is read against a supply that SECOND is, which is off at first.
#[test]
fn a_drive_of_a_supply_before_the_last_change_of_what_is_read_against_it_stops_the_run() {
    let supply = |sim: &mut Sim, [first, second]: [NetId; 2]| {
        sim.crossing_add(first, second, 1.0);
        let gnd = sim.nets().find("GND").expect("a net");
        let pull = sim.build(ComponentId(0)).driver_add(second, Electrical::PLACEHOLDER);
        sim.driver_schedule(pull, Drive::PullDown, Time::ZERO);
        let switched = sim.component_add("U1", None);
        sim.rails_set(switched, Rails { vcc: second, gnd });
        let out = sim.net_add("OUT");
        sim.build(switched).driver_add(out, Electrical::PLACEHOLDER);
        second
    };
    assert_eq!(late_drive(supply), out_of_order("FIRST"));
}

#[test]
fn devices_polled_at_the_same_instant_do_not_see_each_others_changes() {
    let at = Time::from_us(10);
    // Whichever runs first, both see the other's net floating. Each is
    // then polled again for the other's change, at the same instant,
    // and sees it high.
    let expected = [
        (at, 0, Level::Floating),
        (at, 1, Level::Floating),
        (at, 0, Level::High),
        (at, 1, Level::High),
    ];
    assert_eq!(two_observers([0, 1]), expected);
    assert_eq!(two_observers([1, 0]), expected);
}

#[test]
fn changes_ripple_through_a_chain_of_devices_within_one_instant() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let nets = ["A", "B", "C", "D"].map(|name| sim.net_add(name));
    let source = sim.build(bench).driver_add(nets[0], Electrical::PLACEHOLDER);
    // Added back to front, so that no order of evaluation could do this
    // in a single pass. Each asks to watch its input when first polled.
    for stage in (0..3).rev() {
        let (input, output) =
            (nets[stage], sim.build(bench).driver_add(nets[stage + 1], Electrical::PLACEHOLDER));
        sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
            cx.watch(input);
            cx.drive(
                output,
                if cx.nets.level(input) == Level::High { Drive::High } else { Drive::Low },
            );
        }));
    }
    sim.driver_schedule(source, Drive::High, Time::from_ns(700));
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(
        sim.nets().history(nets[3]),
        [(Time::ZERO, Level::Low), (Time::from_ns(700), Level::High)],
        "low from the start, when every stage copied its floating input as low"
    );
}

#[test]
fn a_loop_with_no_delay_in_it_is_a_fault() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("RING");
    let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    // An inverter with its output wired to its input, switched on at
    // 3 us.
    let id = sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
        if cx.time == Time::ZERO {
            cx.wake_at(Time::from_us(3));
        } else {
            cx.drive(
                driver,
                if cx.nets.level(net) == Level::High { Drive::Low } else { Drive::High },
            );
        }
    }));
    sim.watch(net, id.device());
    assert_eq!(
        sim.run_until(Time::from_ms(1)),
        Err(Fault::Oscillation { time: Time::from_us(3), components: vec![the_bench()] })
    );
}

/// The limit on rounds is per instant: settling over more instants than
/// one instant may have rounds is no oscillation.
#[test]
fn rounds_are_counted_per_instant() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("CLK");
    let mut builder = sim.build(bench);
    let out = builder.driver_add(net, Electrical::PLACEHOLDER);
    builder.spawn(move |cx| async move {
        loop {
            cx.drive(out, Drive::High);
            cx.delay(Time::from_ns(1)).await;
            cx.drive(out, Drive::Low);
            cx.delay(Time::from_ns(1)).await;
        }
    });
    // 20,000 instants, against a limit of 10,000 rounds.
    assert_eq!(sim.settle(Time::from_us(20)), Ok(()));
    assert_eq!(sim.nets().changes(net), 20_001);
}

#[test]
fn a_simulation_without_cpus_runs_its_events_up_to_the_deadline() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.driver_schedule(driver, Drive::High, Time::from_us(3));
    sim.driver_schedule(driver, Drive::Low, Time::from_us(8));
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    assert_eq!((sim.now(), sim.nets().level(net)), (Time::from_us(5), Level::High));
    assert_eq!(sim.run_until(Time::from_us(50)), Ok(Stop::Deadline));
    assert_eq!((sim.now(), sim.nets().level(net)), (Time::from_us(50), Level::Low));
}

/// A device that keeps its waker and notes when it is polled.
struct Keeper {
    waker: Arc<Mutex<Option<Waker>>>,
    polls: Log<Time>,
}

impl Device for Keeper {
    fn poll(&mut self, cx: &mut DeviceCx) {
        *self.waker.lock().unwrap() = Some(cx.waker().clone());
        self.polls.lock().unwrap().push(cx.time);
    }
}

/// A device that runs futures of its own, as a chip does, hands out
/// its waker. Waking it, from anywhere, has the simulation poll the
/// device at the instant it is at.
#[test]
fn a_device_whose_waker_is_woken_is_polled() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let (waker, polls) = (Arc::default(), Log::default());
    sim.build(bench).add(Keeper { waker: Arc::clone(&waker), polls: polls.clone() });
    assert_eq!(sim.run_until(Time::from_us(3)), Ok(Stop::Deadline));
    assert_eq!(*polls.lock().unwrap(), [Time::ZERO]);
    let waker: Waker = waker.lock().unwrap().take().expect("the device was polled");
    std::thread::spawn(move || waker.wake()).join().unwrap();
    assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
    assert_eq!(*polls.lock().unwrap(), [Time::ZERO, Time::from_us(3)]);
}

#[test]
fn a_task_waits_for_times_nets_and_signals() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let (input, output) = (sim.net_add("IN"), sim.net_add("OUT"));
    let (stimulus, driver) = (
        sim.build(bench).driver_add(input, Electrical::PLACEHOLDER),
        sim.build(bench).driver_add(output, Electrical::PLACEHOLDER),
    );
    let signal = sim.signal();
    let log: Log<(&str, Time)> = Log::default();

    let task = sim.build(bench).spawn({
        let log = log.clone();
        move |cx| async move {
            let note = |what| log.lock().unwrap().push((what, cx.now()));
            note("start");
            cx.delay(Time::from_ns(2500)).await;
            note("delay");
            cx.until(Time::from_us(10)).await;
            note("until");
            cx.delay(Time::from_us(5)).await;
            note("5 more");
            cx.drive(driver, Drive::High);
            assert_eq!(
                cx.level(output),
                Level::Floating,
                "a task does not see what it has just driven"
            );
            cx.changed(input).await;
            note("net");
            assert_eq!((cx.level(input), cx.level(output)), (Level::Low, Level::High));
            cx.until(Time::from_us(1)).await; // long past: no wait
            signal.wait().await;
            note("signal");
            42
        }
    });
    sim.driver_schedule(stimulus, Drive::Low, Time::from_us(20));

    // Raised before the task waits for it: not remembered.
    sim.raise(signal);
    assert_eq!(sim.run_until(Time::from_us(30)), Ok(Stop::Deadline));
    assert!(!sim.is_finished(&task));
    sim.raise(signal);
    assert_eq!(sim.run_until(Time::from_us(40)), Ok(Stop::Deadline));
    assert_eq!(sim.result_take(&task), Some(42));
    assert_eq!(
        *log.lock().unwrap(),
        [
            ("start", Time::ZERO),
            ("delay", Time::from_ns(2500)),
            ("until", Time::from_us(10)),
            ("5 more", Time::from_us(15)),
            ("net", Time::from_us(20)),
            ("signal", Time::from_us(30)),
        ]
    );
    assert_eq!(
        sim.nets().history(output),
        [(Time::ZERO, Level::Floating), (Time::from_us(15), Level::High)]
    );
}

/// The same as `two_observers`, written as tasks.
fn two_observing_tasks(order: [usize; 2]) -> Vec<(Time, usize, Level)> {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let nets = ["A", "B"].map(|name| sim.net_add(name));
    let drivers = nets.map(|net| sim.build(bench).driver_add(net, Electrical::PLACEHOLDER));
    let log: Log<(Time, usize, Level)> = Log::default();
    for me in order {
        let (theirs, log) = (nets[1 - me], log.clone());
        sim.build(bench).spawn(move |cx| async move {
            cx.until(Time::from_us(10)).await;
            log.lock().unwrap().push((cx.now(), me, cx.level(theirs)));
            let changed = cx.changed(theirs);
            cx.drive(drivers[me], Drive::High);
            changed.await;
            log.lock().unwrap().push((cx.now(), me, cx.level(theirs)));
        });
    }
    assert_eq!(sim.run_until(Time::from_us(20)), Ok(Stop::Deadline));
    let mut log = log.lock().unwrap().clone();
    log.sort_by_key(|&(time, me, level)| (time, level == Level::High, me));
    log
}

#[test]
fn tasks_that_run_at_the_same_instant_do_not_see_each_others_changes() {
    let at = Time::from_us(10);
    let expected = [
        (at, 0, Level::Floating),
        (at, 1, Level::Floating),
        (at, 0, Level::High),
        (at, 1, Level::High),
    ];
    assert_eq!(two_observing_tasks([0, 1]), expected);
    assert_eq!(two_observing_tasks([1, 0]), expected);
}

#[test]
fn a_wait_can_be_given_up_after_some_time() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let stimulus = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.driver_schedule(stimulus, Drive::High, Time::from_us(30));
    let task = sim.build(bench).spawn(move |cx| async move {
        let first = cx.within(Time::from_us(10), cx.changed(net)).await;
        let gave_up_at = cx.now();
        let second = cx.within(Time::from_us(50), async {
            cx.changed(net).await;
            cx.level(net)
        });
        (first, gave_up_at, second.await, cx.now())
    });
    sim.run_until(Time::from_ms(1)).unwrap();
    assert_eq!(
        sim.result_take(&task),
        Some((None, Time::from_us(10), Some(Level::High), Time::from_us(30)))
    );
}

#[test]
fn a_task_can_end_the_run() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let task = sim.build(bench).spawn(|cx| async move {
        cx.delay(Time::from_us(7)).await;
        cx.stop();
        cx.delay(Time::from_us(7)).await;
    });
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Requested));
    assert_eq!(sim.now(), Time::from_us(7));
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    assert!(sim.is_finished(&task));
}

#[test]
#[should_panic(expected = "only be looked at from inside a running task")]
fn the_simulation_cannot_be_looked_at_from_outside_a_task() {
    Sim::new().component_build("bench", None).cx().now();
}

#[test]
fn a_panic_in_a_task_takes_the_view_back() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    sim.build(bench).spawn(|_| async { panic!("the task failed") });
    let cx = sim.build(bench).cx();
    let run =
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| sim.run_until(Time::from_us(1))));
    assert!(run.is_err());
    // The view lent to the task is gone again, not left dangling.
    let look = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| cx.now()));
    assert!(look.is_err());
}

#[test]
fn joined_futures_run_side_by_side() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let task = sim.build(bench).spawn(|cx| async move {
        let slow = async {
            cx.delay(Time::from_us(9)).await;
            ("slow", cx.now())
        };
        let fast = async {
            cx.delay(Time::from_us(4)).await;
            ("fast", cx.now())
        };
        (join(slow, fast).await, cx.now())
    });
    sim.run_until(Time::from_ms(1)).unwrap();
    let at = Time::from_us;
    assert_eq!(sim.result_take(&task), Some(((("slow", at(9)), ("fast", at(4))), at(9))));
}

#[test]
fn the_first_wait_to_finish_wins() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let stimulus = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.driver_schedule(stimulus, Drive::High, Time::from_us(5));
    let task = sim.build(bench).spawn(move |cx| async move {
        let by_net = first([cx.changed(net), cx.delay(Time::from_us(9))]).await;
        let at = cx.now();
        let by_time = first([cx.changed(net), cx.delay(Time::from_us(9))]).await;
        (by_net.0, at, by_time.0, cx.now())
    });
    sim.run_until(Time::from_ms(1)).unwrap();
    assert_eq!(sim.result_take(&task), Some((0, Time::from_us(5), 1, Time::from_us(14))));
}

#[test]
fn stopping_is_not_carried_over_to_the_next_run() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let done = sim.state(false);
    let mut flag = done.clone();
    sim.build(bench).spawn(|cx| async move {
        cx.stop();
        cx.delay(Time::from_us(1)).await;
        flag.with(|done| *done = true);
    });
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Requested));
    assert!(!sim.with_state(&done, |done| *done));
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    assert!(sim.with_state(&done, |done| *done));
}

#[test]
fn a_simulation_with_tasks_moves_to_another_thread() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("OUT");
    let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    let signal = sim.signal();
    let task = sim.build(bench).spawn(move |cx| async move {
        signal.wait().await;
        cx.drive(driver, Drive::High);
        cx.now()
    });
    sim.run_until(Time::from_us(1)).unwrap();
    sim.raise(signal);
    let (mut sim, ran) = std::thread::spawn(move || {
        let ran = sim.run_until(Time::from_us(2));
        (sim, ran)
    })
    .join()
    .unwrap();
    assert_eq!(ran, Ok(Stop::Deadline));
    assert_eq!(sim.result_take(&task), Some(Time::from_us(1)));
    assert_eq!(sim.nets().level(net), Level::High);
}

#[test]
fn tasks_share_state_and_wake_each_other() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let (queue, more) = (sim.state(Vec::new()), sim.signal());
    let mut producer = queue.clone();
    sim.build(bench).spawn(move |cx| async move {
        for value in 1..=3 {
            cx.delay(Time::from_us(1)).await;
            producer.with(|queue| queue.push(value));
            more.raise();
        }
    });
    let mut consumer = queue.clone();
    let task = sim.build(bench).spawn(move |cx| async move {
        let mut seen = Vec::new();
        while seen.len() < 3 {
            match consumer.with(Vec::pop) {
                Some(value) => seen.push((value, cx.now())),
                None => more.wait().await,
            }
        }
        seen
    });
    sim.run_until(Time::from_us(10)).unwrap();
    let at = Time::from_us;
    assert_eq!(sim.result_take(&task), Some(vec![(1, at(1)), (2, at(2)), (3, at(3))]));
    assert_eq!(sim.with_state(&queue, |queue| queue.len()), 0);
}

/// `FuturesUnordered` polls only those of its futures whose own waker
/// was woken. So each wait has to wake the waker it was polled with:
/// polling the task as a whole would leave them all pending for ever.
#[test]
fn a_future_that_polls_only_what_was_woken_runs_to_its_end() {
    use futures_util::StreamExt;
    use futures_util::stream::FuturesUnordered;

    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let stimulus = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.driver_schedule(stimulus, Drive::High, Time::from_us(2));
    let signal = sim.signal();
    let task = sim.build(bench).spawn(move |cx| async move {
        let mut waits = FuturesUnordered::new();
        let wait = |name, wait: task::Wait| async move {
            wait.await;
            (name, cx.now())
        };
        waits.push(wait("3 us", cx.delay(Time::from_us(3))));
        waits.push(wait("net", cx.changed(net)));
        waits.push(wait("signal", signal.wait()));
        waits.push(wait("1 us", cx.delay(Time::from_us(1))));
        let mut order = Vec::new();
        while let Some(done) = waits.next().await {
            order.push(done);
        }
        order
    });
    sim.build(bench).spawn(move |cx| async move {
        cx.delay(Time::from_us(4)).await;
        signal.raise();
    });
    sim.run_until(Time::from_ms(1)).unwrap();
    let at = Time::from_us;
    assert_eq!(
        sim.result_take(&task),
        Some(vec![("1 us", at(1)), ("net", at(2)), ("3 us", at(3)), ("signal", at(4))])
    );
}

/// A task that runs at the instant of a stimulus sees its change already, so a
/// wait that it begins then is for the next one.
#[test]
fn a_wait_that_begins_as_a_stimulus_changes_the_net_is_woken_by_the_next_change() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let stimulus = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.driver_schedule(stimulus, Drive::High, Time::from_us(5));
    sim.driver_schedule(stimulus, Drive::Low, Time::from_us(9));
    let task = sim.build(bench).spawn(move |cx| async move {
        // From its first wait on, the net's changes are told.
        cx.within(Time::from_us(1), cx.changed(net)).await;
        cx.delay(Time::from_us(4)).await;
        let level = cx.level(net);
        cx.changed(net).await;
        (level, cx.now())
    });
    sim.run_until(Time::from_us(100)).unwrap();
    assert_eq!(sim.result_take(&task), Some((Level::High, Time::from_us(9))));
}

/// Counts its wakes.
#[derive(Default)]
struct Wakes(AtomicU32);

impl Wake for Wakes {
    fn wake(self: Arc<Self>) {
        self.0.fetch_add(1, Ordering::SeqCst);
    }
}

/// Asks, at its first poll, what a chip asks for its peripherals.
struct Asking(Vec<WatchRequest>);

/// A bench with a driver on a net.
fn with_net() -> (Sim, ComponentId, NetId, DriverId) {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    (sim, bench, net, driver)
}

impl Device for Asking {
    fn poll(&mut self, cx: &mut DeviceCx) {
        cx.watch.append(&mut self.0);
    }
}

/// The waits of a chip's peripherals are woken once, each by what it is for: an
/// edge of a clock is not a wave.
#[test]
fn a_peripherals_wait_for_a_net_is_woken_by_its_next_change() {
    let (mut sim, bench, net, driver) = with_net();
    let [changes, waves] = [Arc::new(Wakes::default()), Arc::new(Wakes::default())];
    let clock = Square::new(Frequency::from_mhz(1), Time::from_us(1));
    sim.driver_schedule(driver, Drive::Clock(clock), Time::from_us(1));
    sim.run_until(Time::from_us(2)).unwrap();
    let id = PeripheralId::from_index(3);
    sim.build(bench).add(Asking(vec![
        WatchRequest::Wait(id, 1, Watch::Changes(net), changes.clone().into()),
        WatchRequest::Wait(id, 2, Watch::Wave(net), waves.clone().into()),
    ]));
    let counts = || [&changes, &waves].map(|wakes| wakes.0.load(Ordering::SeqCst));
    sim.advance_to(Time::from_us(5)).unwrap();
    assert_eq!(counts(), [1, 0]);
    sim.driver_schedule(driver, Drive::Low, Time::from_us(6));
    sim.driver_schedule(driver, Drive::High, Time::from_us(7));
    sim.run_until(Time::from_us(8)).unwrap();
    assert_eq!(counts(), [1, 1]);
}

/// So is one that an access from outside leaves right after the net was changed
/// from outside: the access sees that change.
#[test]
fn a_wait_that_an_access_from_outside_leaves_is_for_a_later_change() {
    let (mut sim, bench, net, driver) = with_net();
    let wakes = Arc::new(Wakes::default());
    let chip = sim.build(bench).add(Asking(Vec::new()));
    sim.watch(net, chip.device());
    sim.run_until(Time::from_us(1)).unwrap();
    sim.drive(driver, Drive::High);
    let id = PeripheralId::from_index(0);
    let wait = WatchRequest::Wait(id, 1, Watch::Changes(net), wakes.clone().into());
    sim.round_of(chip, sim.now(), |_, cx| cx.watch.push(wait));
    sim.advance_to(Time::from_us(2)).unwrap();
    assert_eq!(wakes.0.load(Ordering::SeqCst), 0);
    sim.drive(driver, Drive::Low);
    sim.advance_to(Time::from_us(3)).unwrap();
    assert_eq!(wakes.0.load(Ordering::SeqCst), 1);
}

/// A wait that is cancelled is no longer woken, nor are those of a peripheral,
/// or a whole chip, that is reset. Those of others are, also with the same
/// number.
#[test]
fn a_cancelled_wait_of_a_peripheral_is_not_woken_and_the_others_are() {
    let ids = [0, 1].map(PeripheralId::from_index);
    for (cancel, woken) in [
        (None, [1, 1, 1, 1]),
        (Some(|on| WatchRequest::Cancel(PeripheralId::from_index(0), 1, on)), [0, 1, 1, 1]),
        (Some(|_| WatchRequest::CancelAll(Some(PeripheralId::from_index(0)))), [0, 0, 1, 1]),
        (Some(|_| WatchRequest::CancelAll(None)), [0, 0, 0, 1]),
    ] as [(Option<fn(Watch) -> WatchRequest>, _); 4]
    {
        for on in [Watch::Changes, Watch::Wave] {
            let (mut sim, bench, net, driver) = with_net();
            let on = on(net);
            let wakes: [Arc<Wakes>; 4] = Default::default();
            let wait = |id: PeripheralId, number, wakes: &Arc<Wakes>| {
                WatchRequest::Wait(id, number, on, wakes.clone().into())
            };
            let mut first = vec![
                wait(ids[0], 1, &wakes[0]),
                wait(ids[0], 2, &wakes[1]),
                wait(ids[1], 1, &wakes[2]),
            ];
            sim.build(bench).add(Asking(vec![wait(ids[0], 1, &wakes[3])]));
            first.extend(cancel.map(|cancel| cancel(on)));
            sim.build(bench).add(Asking(first));
            sim.driver_schedule(driver, Drive::High, Time::from_us(1));
            sim.run_until(Time::from_us(2)).unwrap();
            assert_eq!(wakes.each_ref().map(|wakes| wakes.0.load(Ordering::SeqCst)), woken);
        }
    }
}

/// A wait that loses, in `first` or to the time limit of `within`,
/// takes its timer and its place among a net's watchers with it. A
/// timer left behind would keep the simulation from seeing that
/// nothing is pending.
#[test]
fn a_wait_that_is_dropped_leaves_nothing_behind() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let stimulus = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.driver_schedule(stimulus, Drive::High, Time::from_us(5));
    let signal = sim.signal();
    let task = sim.build(bench).spawn(move |cx| async move {
        // The net wins: the timer goes.
        first([cx.changed(net), cx.delay(Time::from_ms(1))]).await;
        // The time limit wins: the waits for the net and the signal go.
        cx.within(Time::from_us(1), first([cx.changed(net), signal.wait()])).await;
        cx.now()
    });
    sim.run_until(Time::from_us(100)).unwrap();
    assert_eq!(sim.result_take(&task), Some(Time::from_us(6)));
    assert_eq!(sim.queue.next_time(), None);
    assert!(sim.net_waits.iter().all(Vec::is_empty));
    // Nobody waits for the signal, so raising it runs nothing.
    sim.raise(signal);
    assert!(!sim.has_work_now());
}

/// Giving up a wait takes back that wait and no other, even one for the
/// same time.
#[test]
fn giving_up_a_wait_leaves_others_for_the_same_time() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let net = sim.net_add("IN");
    let stimulus = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.driver_schedule(stimulus, Drive::High, Time::from_us(5));
    let sleeper = sim.build(bench).spawn(|cx| async move {
        cx.until(Time::from_us(10)).await;
        cx.now()
    });
    // The net wins at 5 µs, and the wait for 10 µs is given up.
    sim.build(bench).spawn(move |cx| async move {
        first([cx.changed(net), cx.until(Time::from_us(10))]).await;
    });
    sim.run_until(Time::from_us(20)).unwrap();
    assert_eq!(sim.result_take(&sleeper), Some(Time::from_us(10)));
}

/// The order of the wakes does not decide the order of the run.
#[test]
fn tasks_woken_for_the_same_instant_run_in_the_order_they_were_spawned() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let signals = [sim.signal(), sim.signal(), sim.signal()];
    let log: Log<usize> = Log::default();
    for (index, signal) in signals.into_iter().enumerate() {
        let log = log.clone();
        sim.build(bench).spawn(move |_| async move {
            signal.wait().await;
            log.lock().unwrap().push(index);
        });
    }
    sim.run_until(Time::from_us(1)).unwrap();
    for index in [2, 0, 1] {
        sim.raise(signals[index]);
    }
    sim.run_until(Time::from_us(2)).unwrap();
    assert_eq!(*log.lock().unwrap(), [0, 1, 2]);
}

/// A future of somebody else's keeps the waker and wakes it when it
/// likes, here from another thread. The task runs at the instant the
/// simulation is at when it next looks for work.
#[test]
fn a_waker_wakes_its_task_from_anywhere() {
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};
    use std::task::Waker;

    #[derive(Clone, Default)]
    struct Gate {
        open: Arc<AtomicBool>,
        waker: Arc<Mutex<Option<Waker>>>,
    }

    impl Future for Gate {
        type Output = ();

        fn poll(self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<()> {
            *self.waker.lock().unwrap() = Some(context.waker().clone());
            if self.open.load(Ordering::SeqCst) { Poll::Ready(()) } else { Poll::Pending }
        }
    }

    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let gate = Gate::default();
    let task = sim.build(bench).spawn({
        let gate = gate.clone();
        move |cx| async move {
            gate.await;
            cx.now()
        }
    });
    assert_eq!(sim.run_until(Time::from_us(3)), Ok(Stop::Deadline));
    assert!(!sim.is_finished(&task));
    std::thread::spawn(move || {
        gate.open.store(true, Ordering::SeqCst);
        gate.waker.lock().unwrap().take().expect("the task was polled").wake();
    })
    .join()
    .unwrap();
    sim.run_until(Time::from_us(5)).unwrap();
    assert_eq!(sim.result_take(&task), Some(Time::from_us(3)));
}

#[test]
#[should_panic(expected = "a handle can only be used in the simulation it came from")]
fn a_handle_from_another_simulation_is_refused() {
    let other = Sim::new().signal();
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    sim.build(bench).spawn(move |_| async move { other.raise() });
    let _ = sim.run_until(Time::from_us(1));
}

#[test]
#[should_panic(expected = "a handle can only be used in the simulation it came from")]
fn a_signal_from_another_simulation_cannot_be_raised_from_outside() {
    let other = Sim::new().signal();
    Sim::new().raise(other);
}

#[test]
#[should_panic(expected = "a handle can only be used in the simulation it came from")]
fn a_state_from_another_simulation_is_refused() {
    let other = Sim::new().state(0);
    Sim::new().with_state(&other, |_| ());
}

#[test]
#[should_panic(expected = "a state cannot be used while it is in use")]
fn a_state_cannot_be_used_inside_its_own_use() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let state = sim.state(0);
    let (mut outer, inner) = (state.clone(), state);
    sim.build(bench).spawn(move |_| async move { outer.with(|_| inner.get(|value| *value)) });
    let _ = sim.run_until(Time::from_us(1));
}

/// Checked at compile time.
#[expect(dead_code, reason = "the check is made by compiling it, not by calling it")]
fn the_simulation_and_its_handles_are_send() {
    fn send<T: Send>() {}
    send::<Sim>();
    send::<TaskCx>();
    send::<Signal>();
    send::<State<std::rc::Rc<()>>>();
    send::<Task<std::rc::Rc<()>>>();
}

/// A bench on 5 V with a driver of a net, and a clock of 100 MHz from 3 ns on:
/// an edge every 5 ns, with a rising one at 3 ns.
fn clocked_bench() -> (Sim, NetId, DriverId) {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let mut bench = sim.component_build("bench", None).on(rails);
    let net = bench.net_add("CLK");
    let driver = bench.driver_add(net, Electrical::PLACEHOLDER);
    let clock = Square::new(Frequency::from_mhz(100), Time::from_ns(3));
    sim.driver_schedule(driver, Drive::Clock(clock), Time::from_ns(3));
    (sim, net, driver)
}

#[test]
fn a_task_that_waits_for_a_change_wakes_at_every_edge_of_a_clock() {
    let (mut sim, net, driver) = clocked_bench();
    let seen = Log::default();
    let log = seen.clone();
    sim.build(ComponentId(0)).spawn(move |cx| async move {
        loop {
            cx.changed(net).await;
            log.lock().unwrap().push((cx.now().as_ps() / 1_000, cx.level(net)));
        }
    });
    sim.driver_schedule(driver, Drive::Low, Time::from_ns(26));
    sim.advance_to(Time::from_us(1)).unwrap();
    let edges = [(3, Level::High), (8, Level::Low), (13, Level::High), (18, Level::Low)];
    let stop = [(23, Level::High), (26, Level::Low)];
    assert_eq!(*seen.lock().unwrap(), [&edges[..], &stop].concat());
}

#[test]
fn a_device_that_watches_a_net_is_polled_at_every_edge_of_a_clock() {
    let (mut sim, net, driver) = clocked_bench();
    let polls = Log::default();
    let log = polls.clone();
    sim.build(ComponentId(0)).add(Probe(move |cx: &mut DeviceCx| {
        cx.watch(net);
        log.lock().unwrap().push((cx.time.as_ps() / 1_000, cx.nets.level(net)));
    }));
    sim.driver_schedule(driver, Drive::HighZ, Time::from_ns(14));
    sim.advance_to(Time::from_us(1)).unwrap();
    let edges = [(3, Level::High), (8, Level::Low), (13, Level::High)];
    let ends = [(0, Level::Floating), (14, Level::Floating)];
    assert_eq!(*polls.lock().unwrap(), [&ends[..1], &edges, &ends[1..]].concat());
}

/// A second of a clock of 100 MHz has 200 million edges. A device that no
/// longer watches the net sleeps through them, and through a later change.
#[test]
fn a_device_that_takes_its_watch_back_is_polled_no_more() {
    let (mut sim, net, driver) = clocked_bench();
    let polls = Log::default();
    let log = polls.clone();
    sim.build(ComponentId(0)).add(Probe(move |cx: &mut DeviceCx| {
        let ns = cx.time.as_ps() / 1_000;
        if ns < 13 {
            cx.watch(net);
        } else {
            cx.unwatch(net);
        }
        log.lock().unwrap().push((ns, cx.nets.level(net)));
    }));
    sim.driver_schedule(driver, Drive::HighZ, Time::from_ms(999));
    sim.advance_to(Time::from_secs(1)).unwrap();
    let edges = [(0, Level::Floating), (3, Level::High), (8, Level::Low), (13, Level::High)];
    assert_eq!(*polls.lock().unwrap(), edges);
}

#[test]
fn a_device_cannot_take_back_a_watch_set_up_from_outside() {
    let (mut sim, net, driver) = clocked_bench();
    let polls = Log::default();
    let log = polls.clone();
    let id = sim.build(ComponentId(0)).add(Probe(move |cx: &mut DeviceCx| {
        cx.watch(net);
        cx.unwatch(net);
        log.lock().unwrap().push((cx.time.as_ps() / 1_000, cx.nets.level(net)));
    }));
    sim.watch(net, id.device());
    sim.driver_schedule(driver, Drive::HighZ, Time::from_ns(9));
    sim.advance_to(Time::from_us(1)).unwrap();
    let ends = [(0, Level::Floating), (9, Level::Floating)];
    let edges = [(3, Level::High), (8, Level::Low)];
    assert_eq!(*polls.lock().unwrap(), [&ends[..1], &edges, &ends[1..]].concat());
}

/// A second of a clock of 100 MHz has 200 million edges.
#[test]
fn a_task_that_waits_for_the_wave_sleeps_through_the_edges_of_a_clock() {
    let (mut sim, net, driver) = clocked_bench();
    let seen = Log::default();
    let log = seen.clone();
    sim.build(ComponentId(0)).spawn(move |cx| async move {
        loop {
            cx.wave_changed(net).await;
            let steady = matches!(cx.nets(|nets| nets.wave(net)), Wave::Steady(_));
            log.lock().unwrap().push((cx.now(), steady));
        }
    });
    let second = Time::from_secs(1);
    sim.driver_schedule(driver, Drive::Low, second);
    sim.advance_to(second).unwrap();
    assert_eq!(*seen.lock().unwrap(), [(Time::from_ns(3), false), (second, true)]);
}

/// The wait is left behind in each round, and must not be woken by an edge
/// later on.
#[test]
fn a_wait_for_an_edge_that_is_given_up_leaves_nothing_behind() {
    let (mut sim, net, _) = clocked_bench();
    let task = sim.build(ComponentId(0)).spawn(move |cx| async move {
        cx.changed(net).await;
        let edge = cx.within(Time::from_ns(2), cx.changed(net)).await;
        (edge, cx.now())
    });
    sim.advance_to(Time::from_secs(1)).unwrap();
    assert_eq!(sim.result_take(&task), Some((None, Time::from_ns(5))));
    assert_eq!(sim.edges.len(), 0, "no edge is awaited");
}

#[test]
fn a_task_waits_for_a_clock_to_cross_a_voltage() {
    let (mut sim, net, _) = clocked_bench();
    let gnd = sim.nets().find("GND").unwrap();
    let crossing = sim.crossing_add(net, gnd, 2.5);
    let task = sim.build(ComponentId(0)).spawn(move |cx| async move {
        [cx.crossed(crossing).await, cx.crossed(crossing).await, cx.crossed(crossing).await]
    });
    sim.advance_to(Time::from_ns(14)).unwrap();
    assert_eq!(sim.result_take(&task), Some([Level::High, Level::Low, Level::High]));
}

#[test]
fn a_clock_against_another_output_stops_the_run() {
    let (mut sim, net, _) = clocked_bench();
    let rails = sim.rails(ComponentId(0)).unwrap();
    let mut other = sim.component_build("U2", None).on(rails);
    let driver = other.driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(driver, Drive::High);
    let fault = sim.advance_to(Time::from_us(1)).unwrap_err();
    let u2 = Component { reference: "U2".into(), value: None };
    let components = vec![the_bench(), u2];
    assert_eq!(
        fault,
        Fault::ShortCircuit { net: "CLK".into(), time: Time::from_ns(3), components }
    );
}

/// Reading what two clocks decide stops the run even where unknown inputs are
/// allowed, as that is not modelled.
#[test]
fn a_run_stops_over_a_net_that_two_clocks_decide_and_names_them() {
    let (mut sim, net, _) = clocked_bench();
    sim.allow(FindingKind::UnknownInput);
    let rails = sim.rails(ComponentId(0)).unwrap();
    let mut x2 = sim.component_build("X2", None).on(rails);
    let other = x2.net_add("CLK2");
    let driver = x2.driver_add(other, Electrical::PLACEHOLDER);
    x2.drive(driver, Drive::Clock(Square::new(Frequency::from_mhz(10), Time::ZERO)));
    let resistance = Resistance::from_ohms(100);
    sim.component_build("R1", None)
        .element_add(Element::Resistor { ends: [net, other], resistance });
    sim.build(ComponentId(0)).spawn(move |cx| async move {
        cx.delay(Time::from_ns(5)).await;
        cx.report(Finding::unknown_input(net, cx.now(), "a pin"));
    });
    let fault = sim.advance_to(Time::from_us(1)).unwrap_err();
    let Fault::Component { fault: ComponentFault::Unsolved { parts, .. }, .. } = fault else {
        panic!("{fault}");
    };
    let names: Vec<_> = parts.iter().map(|part| part.reference.as_str()).collect();
    assert_eq!(names, ["bench", "X2"]);
}

/// One task giving up its waits for a net leaves another's waits for it,
/// for a change and for a wave.
#[test]
fn a_wait_given_up_leaves_the_others_on_the_net() {
    let mut sim = Sim::new();
    let rails = sim.supply_add("VCC", "GND", 5.0);
    let mut bench = sim.component_build("bench", None).on(rails);
    let net = bench.net_add("A");
    let driver = bench.driver_add(net, Electrical::PLACEHOLDER);
    bench.spawn(move |cx| async move {
        cx.within(Time::from_ns(2), cx.changed(net)).await;
        cx.within(Time::from_ns(2), cx.wave_changed(net)).await;
    });
    let change = bench.spawn(move |cx| async move {
        cx.changed(net).await;
        cx.now()
    });
    let wave = bench.spawn(move |cx| async move {
        cx.wave_changed(net).await;
        cx.now()
    });
    sim.driver_schedule(driver, Drive::High, Time::from_ns(10));
    sim.advance_to(Time::from_ns(20)).unwrap();
    assert_eq!(sim.result_take(&change), Some(Time::from_ns(10)));
    assert_eq!(sim.result_take(&wave), Some(Time::from_ns(10)));
}
