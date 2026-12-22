//! Tests cite NXP's I²C-bus specification, UM10204 rev 7.

use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Sim, Stop, Task, Time};
use microsim_core::{ComponentId, FindingKind};

use super::testing::{Controller, QUARTER};
use super::{Condition, Interrupted, Labels, Pins, Target, Timing};

const LABELS: Labels = Labels {
    scl: "target SCL",
    sda: "target SDA",
    clock_period: "target fSCL",
    clock_high: "target tHIGH",
    clock_low: "target tLOW",
    start_hold: "target tHD;STA",
    start_setup: "target tSU;STA",
    data_setup: "target tSU;DAT",
    stop_setup: "target tSU;STO",
    bus_free: "target tBUF",
};

/// A bus with pull-ups, an idle controller and a Fast-mode target, and the
/// bench the controller is in.
fn bus(sim: &mut Sim) -> (Controller, Target, ComponentId) {
    let pins = Pins { scl: sim.add_net("SCL"), sda: sim.add_net("SDA") };
    let (u1, bench) = (sim.add_component("U1", None), sim.add_component("bench", None));
    let rails = sim.add_rails("VCC", "GND");
    sim.set_rails(u1, rails);
    sim.set_rails(bench, rails);
    let target =
        Target::new(&mut sim.build(u1), pins, Timing::FAST_MODE, &LABELS, Electrical::PLACEHOLDER);
    (Controller::on(&mut sim.build(bench), pins), target, bench)
}

/// Run the simulation until both sides are done and return their results.
fn finish<C: 'static, T: 'static>(sim: &mut Sim, controller: &Task<C>, target: &Task<T>) -> (C, T) {
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    let controller = sim.take_result(controller).expect("the controller is done");
    (controller, sim.take_result(target).expect("the target is done"))
}

/// SDA falling while SCL is high is a START, and SDA rising while SCL is high
/// is a STOP.
///
/// Section 3.1.4: "A HIGH to LOW transition on the SDA line while SCL is HIGH
/// defines a START condition. A LOW to HIGH transition on the SDA line while
/// SCL is HIGH defines a STOP condition." Section 3.1.3: SDA may change "only"
/// while SCL is LOW, which is no condition.
#[test]
fn sda_falling_while_scl_is_high_starts_and_rising_stops() {
    let mut sim = Sim::new();
    let (controller, mut target, bench) = bus(&mut sim);
    let target = sim.build(bench).spawn(move |cx| async move {
        let mut seen = Vec::new();
        for _ in 0..2 {
            seen.push((target.condition().await, cx.now()));
        }
        seen
    });
    let controller = sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        let start = cx.now() - QUARTER * 2;
        controller.sda(true);
        controller.wait().await;
        controller.sda(false);
        controller.wait().await;
        controller.stop().await;
        (start, cx.now() - QUARTER)
    });
    let ((start, stop), seen) = finish(&mut sim, &controller, &target);
    assert_eq!(seen, [(Condition::Start, start), (Condition::Stop, stop)]);
}

/// A target that holds SCL low stretches the controller's clock: the
/// clock's high time counts from when SCL reads high.
///
/// Section 3.1.9: "Clock stretching pauses a transaction by holding the SCL
/// line LOW. The transaction cannot continue until the line is released
/// HIGH again."
#[test]
fn a_target_holding_scl_low_stretches_the_controllers_clock() {
    let mut sim = Sim::new();
    let (controller, _target, bench) = bus(&mut sim);
    let mut bench = sim.build(bench);
    let holder = bench.add_driver(controller.scl_net, Electrical::PLACEHOLDER);
    let released = Time::from_us(20);
    bench.spawn(move |cx| async move {
        cx.drive(holder, Drive::Low);
        cx.until(released).await;
        cx.drive(holder, Drive::HighZ);
    });
    let controller = bench.spawn(move |cx| async move {
        controller.clock(true).await;
        cx.now()
    });
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    // High for two quarters from the release, then low for one.
    assert_eq!(sim.take_result(&controller), Some(released + QUARTER * 3));
}

/// A byte comes MSB first, and the receiver acknowledges it in the ninth clock.
///
/// Sections 3.1.5 and 3.1.6: a byte is "eight bits long", sent with "the Most
/// Significant Bit (MSB) first", and the receiver acknowledges it by pulling
/// SDA LOW so that it "remains stable LOW during the HIGH period" of the ninth
/// clock.
#[test]
fn a_byte_comes_msb_first_and_is_acknowledged_on_the_ninth_clock() {
    let mut sim = Sim::new();
    let (controller, mut target, bench) = bus(&mut sim);
    let target = sim.build(bench).spawn(move |_| async move {
        target.start().await;
        let byte = target.receive().await;
        target.respond(true).await.unwrap();
        byte
    });
    let controller = sim.build(bench).spawn(move |_| async move {
        controller.start().await;
        controller.send(0b1010_0110).await
    });
    assert_eq!(finish(&mut sim, &controller, &target), (true, Ok(0b1010_0110)));
}

/// A target that does not acknowledge leaves SDA high in the ninth clock.
///
/// Section 3.1.6: "When SDA remains HIGH during this ninth clock pulse, this is
/// defined as the Not Acknowledge signal."
#[test]
fn a_target_that_does_not_acknowledge_leaves_sda_high() {
    let mut sim = Sim::new();
    let (controller, mut target, bench) = bus(&mut sim);
    let target = sim.build(bench).spawn(move |_| async move {
        target.start().await;
        target.receive().await.unwrap();
        target.respond(false).await
    });
    let controller = sim.build(bench).spawn(move |_| async move {
        controller.start().await;
        controller.send(0x00).await
    });
    assert_eq!(finish(&mut sim, &controller, &target), (false, Ok(())));
}

/// A target sends a byte MSB first and learns whether the controller
/// acknowledged it.
///
/// Sections 3.1.5 and 3.1.6: the transmitter sends the MSB first and "releases
/// the SDA line during the acknowledge clock pulse", in which the controller
/// acknowledges, or signals "the end of the transfer" by not acknowledging.
#[test]
fn a_target_sends_msb_first_and_learns_whether_the_controller_acknowledged() {
    let mut sim = Sim::new();
    let (controller, mut target, bench) = bus(&mut sim);
    let target = sim.build(bench).spawn(move |_| async move {
        target.start().await;
        target.receive().await.unwrap();
        target.respond(true).await.unwrap();
        [target.send(0x3C).await, target.send(0x81).await]
    });
    let controller = sim.build(bench).spawn(move |_| async move {
        controller.start().await;
        controller.send(0x55).await;
        let bytes = [controller.receive(true).await, controller.receive(false).await];
        controller.stop().await;
        bytes
    });
    assert_eq!(finish(&mut sim, &controller, &target), ([0x3C, 0x81], [Ok(true), Ok(false)]));
}

/// A part can act at the rising edge of an acknowledge clock and finish the
/// clock after.
///
/// The rising edge is when the receiver's acknowledge is taken, by the
/// definition of section 3.1.6. The acknowledge a part gives holds through the
/// clock's high period.
#[test]
fn an_acknowledge_clock_can_be_split_at_its_rising_edge() {
    let mut sim = Sim::new();
    let (controller, mut target, bench) = bus(&mut sim);
    let target = sim.build(bench).spawn(move |cx| async move {
        target.start().await;
        target.receive().await.unwrap();
        target.acknowledge(true).await.unwrap();
        let given = cx.now();
        target.end_ninth_clock().await.unwrap();
        target.transmit(0xA5, 0).await.unwrap();
        let taken = (target.acknowledgement().await, cx.now());
        target.end_ninth_clock().await.unwrap();
        (given, taken)
    });
    let controller = sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        // The ninth clock rises a quarter into it, 8 clocks of 4 quarters on.
        let ninth_rise = |byte_began: Time| byte_began + QUARTER * 33;
        let address = ninth_rise(cx.now());
        let acknowledged = controller.send(0x42).await;
        let data = ninth_rise(cx.now());
        let byte = controller.receive(true).await;
        controller.stop().await;
        (acknowledged, byte, address, data)
    });
    let ((acknowledged, byte, address, data), (given, taken)) =
        finish(&mut sim, &controller, &target);
    assert_eq!((acknowledged, byte), (true, 0xA5));
    assert_eq!((given, taken), (address, (Ok(true), data)));
}

/// A repeated START where the next byte would begin ends that byte before its
/// first clock.
///
/// Section 3.1.4: a repeated START is "functionally identical" to a START. It
/// begins a new transfer.
#[test]
fn a_repeated_start_ends_the_next_byte_before_its_first_clock() {
    let mut sim = Sim::new();
    let (controller, mut target, bench) = bus(&mut sim);
    let target = sim.build(bench).spawn(move |_| async move {
        target.start().await;
        target.receive().await.unwrap();
        target.respond(true).await.unwrap();
        let interrupted = target.receive().await;
        target.start().await;
        (interrupted, target.receive().await)
    });
    let controller = sim.build(bench).spawn(move |_| async move {
        controller.start().await;
        controller.send(0x10).await;
        controller.start().await;
        controller.send(0x11).await;
    });
    let ((), (interrupted, next)) = finish(&mut sim, &controller, &target);
    assert_eq!(interrupted, Err(Interrupted { by: Condition::Start, bits: 0 }));
    assert_eq!(next, Ok(0x11));
}

/// A STOP in a byte ends it with the clocks that were over before it.
///
/// Section 3.1.4: a STOP is SDA rising while SCL is HIGH, so the clock it comes
/// in is not over. One after three clocks of a byte leaves three.
#[test]
fn a_stop_in_a_byte_ends_it_with_the_clocks_that_were_over() {
    let mut sim = Sim::new();
    let (controller, mut target, bench) = bus(&mut sim);
    let target = sim.build(bench).spawn(move |_| async move {
        target.start().await;
        target.receive().await
    });
    let controller = sim.build(bench).spawn(move |_| async move {
        controller.start().await;
        for bit in [true, false, true] {
            controller.clock(bit).await;
        }
        controller.stop().await;
    });
    let ((), received) = finish(&mut sim, &controller, &target);
    assert_eq!(received, Err(Interrupted { by: Condition::Stop, bits: 3 }));
}

/// SCL high for less than tHIGH is a finding.
///
/// Table 11, Fast-mode: tHIGH, the HIGH period of SCL, is 0.6 µs at least.
#[test]
fn a_clock_high_too_briefly_is_a_finding() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::PulseDuration);
    let (controller, mut target, bench) = bus(&mut sim);
    sim.build(bench).spawn(move |_| async move {
        target.start().await;
        let _ = target.receive().await;
    });
    sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        controller.wait().await;
        controller.scl(true);
        cx.delay(Time::from_ns(599)).await;
        controller.scl(false);
    });
    sim.run_until(Time::from_us(100)).unwrap();
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect();
    assert_eq!(found, [(FindingKind::PulseDuration, "target tHIGH")]);
}

/// A repeated START sooner than tSU;STA after SCL rises is a finding.
///
/// Table 11, Fast-mode: tSU;STA, the set-up time for a repeated START, is 0.6
/// µs at least.
#[test]
fn a_repeated_start_too_soon_after_scl_rises_is_a_finding() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::SetupTime);
    let (controller, mut target, bench) = bus(&mut sim);
    sim.build(bench).spawn(move |_| async move {
        target.start().await;
        let _ = target.receive().await;
    });
    sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        controller.sda(true);
        controller.wait().await;
        controller.scl(true);
        cx.delay(Time::from_ns(599)).await;
        controller.sda(false);
    });
    sim.run_until(Time::from_us(100)).unwrap();
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect();
    assert_eq!(found, [(FindingKind::SetupTime, "target tSU;STA")]);
}

/// A STOP sooner than tSU;STO after SCL rises is a finding.
///
/// Table 11, Fast-mode: tSU;STO, the set-up time for a STOP, is 0.6 µs at
/// least.
#[test]
fn a_stop_too_soon_after_scl_rises_is_a_finding() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::SetupTime);
    let (controller, mut target, bench) = bus(&mut sim);
    sim.build(bench).spawn(move |_| async move {
        target.start().await;
        let _ = target.receive().await;
    });
    sim.build(bench).spawn(move |cx| async move {
        controller.start().await;
        controller.sda(false);
        controller.wait().await;
        controller.scl(true);
        cx.delay(Time::from_ns(599)).await;
        controller.sda(true);
    });
    sim.run_until(Time::from_us(100)).unwrap();
    let found: Vec<_> = sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect();
    assert_eq!(found, [(FindingKind::SetupTime, "target tSU;STO")]);
}
