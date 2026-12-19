use super::*;
use crate::finding::{ComponentId, FindingKind};
use crate::sim::net::Resistances;
use crate::sim::{Sim, Stop};
use crate::{Component, Fault};

fn the_bench() -> Component {
    Component { reference: "bench".into(), value: None }
}

/// The bench's builder, powered so that it can drive nets.
fn powered(sim: &mut Sim) -> crate::sim::Builder<'_> {
    let rails = sim.add_rails("VCC", "GND");
    sim.add_source(rails.vcc, rails.gnd, 5.0);
    sim.build_component("bench", None).on(rails)
}

/// Drive `driver` high, wait for `span`, and drive it low again: through
/// the trait, as code that also runs in a peripheral would.
async fn pulse(cx: impl AsyncCx, driver: DriverId, span: Time) -> (Time, Time) {
    let start = cx.now();
    cx.drive(driver, Drive::High);
    cx.delay(span).await;
    cx.drive(driver, Drive::Low);
    (start, cx.now())
}

#[test]
fn a_task_waits_and_drives_through_its_async_context() {
    let mut sim = Sim::new();
    let mut bench = powered(&mut sim);
    let net = bench.add_net("OUT");
    let driver = bench.add_driver(net, Resistances::PLACEHOLDER);
    let task = bench.spawn(move |cx| async move {
        AsyncCx::until(&cx, Time::from_us(2)).await;
        pulse(cx, driver, Time::from_us(3)).await
    });
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task), Some((Time::from_us(2), Time::from_us(5))));
    let history = sim.nets().history(net);
    assert_eq!(history[1..], [(Time::from_us(2), Level::High), (Time::from_us(5), Level::Low)]);
}

#[test]
fn a_task_waits_for_a_net_through_its_async_context() {
    let mut sim = Sim::new();
    let mut bench = powered(&mut sim);
    let net = bench.add_net("IN");
    let driver = bench.add_driver(net, Resistances::PLACEHOLDER);
    let task = bench.spawn(move |cx| async move {
        AsyncCx::changed(&cx, net).await;
        (AsyncCx::now(&cx), AsyncCx::level(&cx, net))
    });
    sim.schedule_drive(driver, Drive::High, Time::from_us(4));
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task), Some((Time::from_us(4), Level::High)));
}

/// A wait that is given up returns `None` at the end of its span, and one
/// that finishes first returns its output.
#[test]
fn a_task_gives_up_a_wait_through_its_async_context() {
    let mut sim = Sim::new();
    let mut bench = powered(&mut sim);
    let net = bench.add_net("IN");
    let driver = bench.add_driver(net, Resistances::PLACEHOLDER);
    let task = bench.spawn(move |cx| async move {
        let missed = AsyncCx::within(&cx, Time::from_us(2), AsyncCx::changed(&cx, net)).await;
        let given_up = AsyncCx::now(&cx);
        let seen = AsyncCx::within(&cx, Time::from_us(5), AsyncCx::changed(&cx, net)).await;
        (missed, given_up, seen, AsyncCx::now(&cx))
    });
    sim.schedule_drive(driver, Drive::High, Time::from_us(4));
    assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
    let result = Some((None, Time::from_us(2), Some(()), Time::from_us(4)));
    assert_eq!(sim.take_result(&task), result);
}

#[test]
fn a_task_reports_a_finding_through_its_async_context() {
    let mut sim = Sim::new();
    let mut bench = powered(&mut sim);
    let net = bench.add_net("IN");
    let finding = Finding::protocol(net, Time::ZERO, "a test");
    bench.spawn(move |cx| async move { AsyncCx::report(&cx, finding) });
    sim.allow(FindingKind::Protocol);
    assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
    assert_eq!(sim.findings(), [Finding::protocol(net, Time::ZERO, "a test").of(ComponentId(0))]);
}

#[test]
fn a_task_stops_the_run_on_what_is_not_modelled() {
    let mut sim = Sim::new();
    sim.build_component("bench", None).spawn(|cx| async move { cx.unmodelled("a test") });
    let fault = ComponentFault::Unmodelled { what: "a test" };
    let stopped = Err(Fault::Component { component: the_bench(), fault });
    assert_eq!(sim.run_until(Time::from_us(1)), stopped);
}

#[test]
fn a_task_stops_the_run_on_what_is_undefined() {
    let mut sim = Sim::new();
    sim.build_component("bench", None).spawn(|cx| async move { cx.undefined("a test") });
    let fault = ComponentFault::Undefined { what: "a test" };
    let stopped = Err(Fault::Component { component: the_bench(), fault });
    assert_eq!(sim.run_until(Time::from_us(1)), stopped);
}
