//! Tests of the host on a bus at low speed. They cite the USB 2.0 specification
//! of 27 April 2000.

use microsim_proto::usb::Connection;

use super::*;
use crate::usb::descriptor::tests::{CONFIGURATION, DEVICE};
use crate::usb::descriptor::{Configuration, Device};
use crate::usb::request::tests::{Descriptors, device_at};

/// The span of `bits` low-speed bit times.
fn low(bits: u64) -> Time {
    Speed::Low.bits(bits)
}

// USB 2.0 sections 7.1.7.6 and 11.8.4.1: a keep-alive, a low-speed EOP, starts
// each frame, which keeps a device from suspending, and there are no
// start-of-frame packets.
#[test]
fn a_low_speed_host_starts_each_frame_with_a_keep_alive() {
    let (mut sim, pins, bench, _) =
        bench_at(Speed::Low, |mut host, _| async move { host.reset().await });
    let mut bench = sim.build(bench);
    let connection = Connection::new(&mut bench, pins, "a USB listener").with_speed(Speed::Low);
    let mut listener = Transceiver::connect(bench.cx(), connection, Role::Device);
    let heard = bench.spawn(move |_| async move {
        assert_eq!(listener.next_event().await, Event::Reset);
        listener.next_event().await
    });
    assert_eq!(sim.run_until(Time::from_ms(60)), Ok(Stop::Deadline));
    assert_eq!(sim.result_take(&heard), None, "neither a packet nor a suspend");
    let history = sim.nets().history(pins.dm).iter().filter(|&&(at, _)| at > RESET_END);
    let changes: Vec<_> = history.take(4).copied().collect();
    let expected = [1, 2].map(|frame| RESET_END + Time::from_ms(frame));
    let expected = expected.map(|at| [(at, Level::Low), (at + low(2), Level::High)]);
    assert_eq!(changes, expected.concat());
}

// USB 2.0 section 9.1.2, and section 5.5.3: endpoint 0 of a low-speed device
// has 8 bytes. The host is the same as at full speed but for the bus.
#[test]
fn a_low_speed_device_enumerates() {
    let (mut sim, pins, bench, task) = bench_at(Speed::Low, |mut host, cx| async move {
        let found = host.enumerate(ADDRESS).await.unwrap();
        host.suspend().await;
        cx.delay(Time::from_ms(5)).await;
        host.resume().await;
        let mut control = found.control;
        assert_eq!(host.device_descriptor(&mut control).await.as_ref(), Ok(&found.device));
        found
    });
    device_at(Speed::Low, &mut sim, bench, pins, Descriptors::new());
    let found = finish(&mut sim, &task, Time::from_ms(300));
    assert_eq!(Ok(found.device), Device::parse(&DEVICE));
    assert_eq!(found.configurations, [Configuration::parse(&CONFIGURATION).unwrap()]);
    assert_eq!(found.control.max_packet, 8);
}

// USB 2.0 section 5.5.3.
#[test]
fn endpoint_0_of_more_than_8_bytes_at_low_speed_is_a_finding() {
    let (mut sim, pins, bench, _) =
        bench_at(Speed::Low, |mut host, _| async move { host.enumerate(ADDRESS).await });
    let mut descriptors = Descriptors::new();
    descriptors.device[7] = 16;
    device_at(Speed::Low, &mut sim, bench, pins, descriptors);
    let Err(Fault::Component { fault: ComponentFault::Finding { by, .. }, .. }) =
        sim.run_until(Time::from_ms(200))
    else {
        panic!("no finding");
    };
    assert_eq!(by, "USB, a bMaxPacketSize0 other than 8 at low speed");
}

// USB 2.0 sections 11.3.1 and 11.3.3: a transaction that might not end 42
// full-speed bit times before the end of the frame waits for the next. An OUT
// of 8 bytes with its gaps takes at most 215 low-speed bit times, 143 µs.
#[test]
fn a_low_speed_transaction_that_might_not_fit_in_the_frame_waits_for_the_next() {
    for (before, waits) in [(150, false), (145, true)] {
        let (mut sim, _, _, task) = bench_at(Speed::Low, move |mut host, cx| async move {
            host.reset().await;
            cx.until(LATE_FRAME + Time::from_ms(1) - Time::from_us(before)).await;
            let mut endpoint = Endpoint::new(ADDRESS, 1);
            assert_eq!(host.out(&mut endpoint, &[0x55; 8]).await, Err(Failure::Timeout));
            cx.now()
        });
        let done = finish(&mut sim, &task, Time::from_ms(80));
        assert_eq!(done > LATE_FRAME + Time::from_ms(1), waits, "{before} us before the end");
    }
}

// USB 2.0 sections 5.5.3 and 5.7.3.
#[test]
#[should_panic(expected = "a low-speed data packet carries at most 8 bytes")]
fn a_low_speed_packet_of_9_bytes_is_a_mistake_of_the_test() {
    let (mut sim, _, _, _) = bench_at(Speed::Low, |mut host, _| async move {
        host.reset().await;
        host.out(&mut Endpoint::new(ADDRESS, 1), &[0; 9]).await
    });
    let _ = sim.run_until(Time::from_ms(70));
}

// USB 2.0 section 5.6.4.
#[test]
#[should_panic(expected = "low speed has no isochronous transfers")]
fn an_isochronous_transaction_at_low_speed_is_a_mistake_of_the_test() {
    let (mut sim, _, _, _) = bench_at(Speed::Low, |mut host, _| async move {
        host.reset().await;
        host.isochronous_in(&Endpoint::new(ADDRESS, 1)).await
    });
    let _ = sim.run_until(Time::from_ms(70));
}
