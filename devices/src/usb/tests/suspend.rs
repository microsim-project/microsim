//! Tests of suspending and resuming the bus, against a function written on
//! the bus layer. They cite the USB 2.0 specification of 27 April 2000.

use microsim_core::ComponentId;
use microsim_core::sim::{Sim, State, Stop, Time};
use microsim_proto::usb::packet::{Packet, TokenPid};
use microsim_proto::usb::transaction::{Endpoint, Function, InReply, OutReply, Reset};
use microsim_proto::usb::{Event, Pins, Role, Transceiver};

use super::{ADDRESS, bench, finish, starts_of_packets};
use crate::usb::bit_span;

/// When the tests suspend the bus: in the frame that starts at 60.001 ms.
const SUSPEND_AT: Time = Time::from_us(60_500);

/// When the tests that resume the bus themselves start to.
const RESUME_AT: Time = Time::from_ms(70);

/// How long resume signalling from the host lasts: 20 ms of K and a
/// low-speed EOP of three low-speed bit times (section 7.1.7.7).
const RESUME: Time = Time::from_us(20_002);

/// When the runs end: long after the end of a resume.
const END: Time = Time::from_ms(110);

/// The last time at or before `before` that D+ or D− changed.
fn last_change(sim: &Sim, pins: Pins, before: Time) -> Time {
    let nets = sim.nets();
    let last = |net| {
        nets.history(net)
            .iter()
            .rev()
            .map(|&(at, _)| at)
            .find(|&at| at <= before)
            .unwrap_or_default()
    };
    last(pins.dp).max(last(pins.dm))
}

/// A listener on the bus, of the bench's, that keeps every event it hears
/// and when.
fn events(sim: &mut Sim, bench: ComponentId, pins: Pins) -> State<Vec<(Time, Event)>> {
    let mut bench = sim.build(bench);
    let mut transceiver = Transceiver::new(&mut bench, pins, Role::Device, "a USB listener");
    let events = bench.state(Vec::new());
    let mut record = events.clone();
    bench.spawn(move |cx| async move {
        loop {
            let event = transceiver.next_event().await;
            record.with(|events| events.push((cx.now(), event)));
        }
    });
    events
}

/// The frame numbers of the start-of-frame packets among `events`.
fn frame_numbers(events: &[(Time, Event)]) -> Vec<u16> {
    let number = |(_, event): &(Time, Event)| match event {
        Event::Packet(Ok(Packet::Sof { frame })) => Some(*frame),
        _ => None,
    };
    events.iter().filter_map(number).collect()
}

/// Run a host that resets the bus, suspends it at [`SUSPEND_AT`] and
/// resumes it at [`RESUME_AT`], with a listener. Returns when the resume
/// ended and what the listener heard.
fn suspend_and_resume() -> (Sim, Pins, Time, Vec<(Time, Event)>) {
    let (mut sim, pins, bench, task) = bench(|mut host, cx| async move {
        host.reset().await;
        cx.until(SUSPEND_AT).await;
        host.suspend().await;
        cx.until(RESUME_AT).await;
        host.resume().await;
        cx.now()
    });
    let events = events(&mut sim, bench, pins);
    let resumed = finish(&mut sim, &task, END);
    let events = sim.with_state(&events, std::mem::take);
    (sim, pins, resumed, events)
}

// USB 2.0 sections 7.1.7.6 and 7.1.7.6.1: the host starts global suspend
// by stopping its frames, and the function suspends after 3 ms of idle.
#[test]
fn a_host_that_suspends_the_bus_stops_its_frames() {
    let (mut sim, pins, bench, task) = bench(|mut host, cx| async move {
        host.reset().await;
        cx.until(SUSPEND_AT).await;
        host.suspend().await;
        cx.now()
    });
    let events = events(&mut sim, bench, pins);
    assert_eq!(finish(&mut sim, &task, RESUME_AT), SUSPEND_AT);
    assert!(starts_of_packets(&sim, pins).iter().all(|&start| start < SUSPEND_AT));
    let idle = last_change(&sim, pins, SUSPEND_AT);
    let suspended = sim.with_state(&events, |events| {
        events.iter().find(|(_, event)| *event == Event::Suspend).map(|&(at, _)| at)
    });
    assert_eq!(suspended, Some(idle + Time::from_ms(3)));
}

// USB 2.0 section 7.1.7.7: the host resumes the bus with 20 ms of K and a
// low-speed EOP, which the listener checks, and sends a SOF within 3 ms.
#[test]
fn a_host_resumes_the_bus_and_starts_its_frames_again() {
    let (sim, pins, resumed, events) = suspend_and_resume();
    assert_eq!(resumed, RESUME_AT + RESUME);
    let kinds: Vec<&Event> =
        events.iter().filter(|(at, _)| *at > SUSPEND_AT).map(|(_, event)| event).take(3).collect();
    assert!(matches!(
        kinds[..],
        [Event::Suspend, Event::Resume, Event::Packet(Ok(Packet::Sof { .. }))]
    ));
    let next = starts_of_packets(&sim, pins).into_iter().find(|&start| start > resumed);
    assert_eq!(next, Some(resumed + Time::from_ms(1)));
}

// The specification leaves the frame number over a suspend to the host
// controller. This host's goes on from where it stopped.
#[test]
fn frame_numbers_go_on_after_a_resume() {
    let (_, _, _, events) = suspend_and_resume();
    // Frames 0 to 9 start from 51.001 ms to 60.001 ms.
    assert_eq!(frame_numbers(&events)[8..13], [8, 9, 10, 11, 12]);
}

// USB 2.0 section 7.1.7.7: TRSMRCY is 10 ms.
#[test]
fn a_transaction_waits_for_10_ms_of_resume_recovery() {
    let (mut sim, pins, bench, task) = bench(|mut host, cx| async move {
        host.reset().await;
        cx.until(SUSPEND_AT).await;
        host.suspend().await;
        cx.until(RESUME_AT).await;
        host.resume().await;
        host.out(&mut Endpoint::new(ADDRESS, 1), &[5]).await
    });
    let function = super::function(&mut sim, bench, pins, 1, OutReply::Accept, InReply::Nak);
    assert_eq!(finish(&mut sim, &task, END), Ok(()));
    let [(at, ref taken)] = finish(&mut sim, &function, END)[..] else {
        panic!("not one token");
    };
    assert!(at > RESUME_AT + RESUME + Time::from_ms(10), "a token at {at}");
    assert_eq!(*taken, Some(vec![5]));
}

// USB 2.0 sections 7.1.7.7 and 11.5.1.10, tables 7-13 and 7-14: the host
// takes over a device's remote wakeup within 1 ms (TURSM) and drives it
// for 20 ms (TDRSMDN), which the device checks.
#[test]
fn a_host_takes_over_the_remote_wakeup_of_a_device_at_once() {
    let (mut sim, pins, bench, task) = bench(|mut host, cx| async move {
        host.reset().await;
        cx.until(SUSPEND_AT).await;
        host.suspend().await;
        host.resumed().await;
        let resumed = cx.now();
        (resumed, host.out(&mut Endpoint::new(ADDRESS, 1), &[5]).await)
    });
    let mut built = sim.build(bench);
    let mut function = Function::new(&mut built, pins, "a USB function");
    let device = built.spawn(move |cx| async move {
        assert_eq!(function.token().await, Err(Reset));
        function.set_address(ADDRESS);
        while function.transceiver().next_event().await != Event::Suspend {}
        // The bus has been idle for 3 ms: wake the host after 5 (TWTRSM).
        cx.delay(Time::from_ms(2)).await;
        let wakeup = cx.now();
        function.transceiver().send_resume(Time::from_ms(2)).await;
        let token = function.token().await;
        let at = cx.now();
        (wakeup, token, at, function.out(1, OutReply::Accept).await)
    });
    let (resumed, sent) = finish(&mut sim, &task, END);
    let (wakeup, token, at, taken) = finish(&mut sim, &device, END);
    // The host hears K that lasts longer than any in a packet, 8 bit times.
    assert_eq!(resumed, wakeup + bit_span(8) + RESUME);
    assert_eq!(sent, Ok(()));
    assert_eq!(token, Ok((TokenPid::Out, 1)));
    assert!(at > resumed + Time::from_ms(10), "a token at {at}");
    assert_eq!(taken, Some(vec![5]));
}

// USB 2.0 section 7.1.7.5: a reset wakes a suspended function, and the
// host's transactions then go on.
#[test]
fn a_reset_ends_a_suspend() {
    let (mut sim, pins, bench, task) = bench(|mut host, cx| async move {
        host.reset().await;
        cx.until(SUSPEND_AT).await;
        host.suspend().await;
        cx.until(RESUME_AT).await;
        host.reset().await;
        host.out(&mut Endpoint::new(0, 1), &[5]).await
    });
    let mut built = sim.build(bench);
    let mut function = Function::new(&mut built, pins, "a USB function");
    let device = built.spawn(move |_| async move {
        assert_eq!(function.token().await, Err(Reset));
        assert_eq!(function.token().await, Err(Reset));
        assert_eq!(function.token().await, Ok((TokenPid::Out, 1)));
        function.out(1, OutReply::Accept).await
    });
    assert_eq!(sim.run_until(Time::from_ms(140)), Ok(Stop::Deadline));
    assert_eq!(sim.take_result(&task), Some(Ok(())));
    assert_eq!(sim.take_result(&device), Some(Some(vec![5])));
}

// USB 2.0 section 7.1.7.6.1: there are no transactions on a suspended bus.
#[test]
#[should_panic(expected = "a USB host sends no transaction while the bus is suspended")]
fn a_transaction_on_a_suspended_bus_is_a_mistake_of_the_test() {
    let (mut sim, _, _, _) = bench(|mut host, _| async move {
        host.reset().await;
        host.suspend().await;
        host.r#in(&mut Endpoint::new(ADDRESS, 1)).await
    });
    let _ = sim.run_until(Time::from_ms(60));
}

// Only a suspended bus can be resumed.
#[test]
#[should_panic(expected = "a USB host resumes only a suspended bus")]
fn resuming_a_bus_that_is_not_suspended_is_a_mistake_of_the_test() {
    let (mut sim, _, _, _) = bench(|mut host, _| async move {
        host.reset().await;
        host.resume().await;
    });
    let _ = sim.run_until(Time::from_ms(60));
}
