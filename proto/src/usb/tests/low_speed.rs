//! Tests of a bus at low speed.

use super::*;
use crate::usb::Speed;
use crate::usb::transaction::{Endpoint, Failure, Function, Host, InReply};

/// The bus with the device's pull-up on D− and the host's pull-down on D+ (USB
/// 2.0 section 7.1.5.1).
fn low_speed_bus(sim: &mut Sim, rails: Rails) -> (Pins, ComponentId) {
    // The other way round from full speed.
    let (Pins { dp, dm }, bench) = bus(sim, rails);
    (Pins { dp: dm, dm: dp }, bench)
}

/// The time of `bits` low-speed bit times.
fn low(bits: u64) -> Time {
    Clock::new(1_500_000).time_of_edge(bits)
}

fn connection(sim: &mut Sim, reference: &str, pins: Pins, rails: Rails) -> (TaskCx, Connection) {
    let component = sim.component_add(reference, None);
    sim.rails_set(component, rails);
    let mut builder = sim.build(component);
    let connection = Connection::new(&mut builder, pins, "a low-speed transceiver");
    (builder.cx(), connection.with_speed(Speed::Low))
}

fn low_speed(sim: &mut Sim, pins: Pins, role: Role, rails: Rails) -> Transceiver {
    let reference = if role == Role::Host { "U1" } else { "U2" };
    let (cx, connection) = connection(sim, reference, pins, rails);
    Transceiver::connect(cx, connection, role)
}

/// Section 7.1.7.1, table 7-2: at low speed J is D+ low and D− high, and K the
/// opposite. Section 7.1.11: the data rate is 1.5 Mb/s.
#[test]
fn a_low_speed_packet_starts_with_d_plus_going_high_for_two_thirds_of_a_microsecond() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = low_speed_bus(&mut sim, rails);
    let mut host = low_speed(&mut sim, pins, Role::Host, rails);
    let mut device = low_speed(&mut sim, pins, Role::Device, rails);
    let sent = Packet::Data { pid: DataPid::Data1, data: vec![0xFF, 0x00, 0xA5] };
    let packet = sent.clone();
    sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        host.send(&packet).await;
    });
    let device = sim.build(bench).spawn(move |_| async move { device.receive().await });
    assert_eq!(finish(&mut sim, &device), Ok(sent));
    let changes = |net| {
        let history = sim.nets().history(net);
        let changes = history.iter().filter(|&&(at, _)| at >= START);
        changes.take(2).copied().collect::<Vec<_>>()
    };
    let next = START + low(1);
    assert_eq!(changes(pins.dp), [(START, Level::High), (next, Level::Low)]);
    assert_eq!(changes(pins.dm), [(START, Level::Low), (next, Level::High)]);
}

/// What a low-speed transceiver at the `role` end finds first in `packet`, sent
/// at `hz` with each change moved by `shift`, in picoseconds.
fn found_in(
    role: Role,
    hz: u64,
    packet: &Packet,
    shift: impl Fn(u64) -> i64 + Send + Sync + 'static,
) -> Option<&'static str> {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = low_speed_bus(&mut sim, rails);
    // J and K are the opposite of what `transmit` drives.
    let swapped = Pins { dp: pins.dm, dm: pins.dp };
    transmit(&mut sim, bench, swapped, hz, states(&packet.to_bytes()), shift);
    let mut receiver = low_speed(&mut sim, pins, role, rails);
    let receiver = sim.build(bench).spawn(move |_| async move { receiver.receive().await });
    match sim.run_until(Time::from_ms(1)) {
        Ok(_) => {
            assert_eq!(sim.result_take(&receiver), Some(Ok(packet.clone())));
            None
        }
        Err(Fault::Component { fault: ComponentFault::Finding { by, .. }, .. }) => Some(by),
        Err(other) => panic!("no finding but {other:?}"),
    }
}

const LOW: u64 = 1_500_000;

/// Table 7-10: the jitter of a source to the next transition, 95 ns for a
/// device (TUDJ1) and 25 ns for a host (TDDJ1), and for paired transitions, 150
/// ns (TUDJ2) and 14 ns (TDDJ2).
#[test]
fn low_speed_jitter_is_limited_as_table_7_10_says() {
    let ack = Packet::Handshake(HandshakePid::Ack);
    let one = |late| move |bit| if bit == PID_START { late } else { 0 };
    let two = |first, second| {
        move |bit| match bit {
            0..3 => 0,
            3 => first,
            _ => second,
        }
    };
    assert_eq!(found_in(Role::Host, LOW, &ack, one(94_000)), None);
    let by = "USB TUDJ1, a low-speed device's jitter to the next transition";
    assert_eq!(found_in(Role::Host, LOW, &ack, one(96_000)), Some(by));
    assert_eq!(found_in(Role::Host, LOW, &ack, two(74_000, 148_000)), None);
    let by = "USB TUDJ2, a low-speed device's jitter for paired transitions";
    assert_eq!(found_in(Role::Host, LOW, &ack, two(76_000, 152_000)), Some(by));

    assert_eq!(found_in(Role::Device, LOW, &ack, one(13_000)), None);
    let by = "USB TDDJ1, a host's low-speed jitter to the next transition";
    assert_eq!(found_in(Role::Device, LOW, &ack, one(26_000)), Some(by));
    let by = "USB TDDJ2, a host's low-speed jitter for paired transitions";
    assert_eq!(found_in(Role::Device, LOW, &ack, one(15_000)), Some(by));
}

/// Table 7-10: the SE0 of an EOP starts from 40 ns early to 100 ns late in what
/// a device sends (TLDEOP), and lasts for 1.25 µs to 1.50 µs (TLEOPT).
#[test]
fn a_low_speed_eop_is_limited_as_table_7_10_says() {
    let ack = Packet::Handshake(HandshakePid::Ack);
    let end = states(&ack.to_bytes()).len() as u64;
    let shift = |se0: i64, j: i64| {
        move |bit: u64| match end - bit.min(end) {
            3 => se0,
            1 => j,
            _ => 0,
        }
    };
    assert_eq!(found_in(Role::Host, LOW, &ack, shift(-39_000, 0)), None);
    assert_eq!(found_in(Role::Host, LOW, &ack, shift(99_000, 99_000)), None);
    let by = "USB TLDEOP, a low-speed device's jitter from a transition to the SE0 of an EOP";
    for se0 in [-41_000, 101_000] {
        assert_eq!(found_in(Role::Host, LOW, &ack, shift(se0, se0)), Some(by));
    }
    let by = "USB TLEOPT, the SE0 of a low-speed EOP";
    for role in [Role::Host, Role::Device] {
        // Two bit times are 1333 ns.
        assert_eq!(found_in(role, LOW, &ack, shift(0, -82_000)), None);
        assert_eq!(found_in(role, LOW, &ack, shift(0, 165_000)), None);
        assert_eq!(found_in(role, LOW, &ack, shift(0, -85_000)), Some(by));
        assert_eq!(found_in(role, LOW, &ack, shift(0, 168_000)), Some(by));
    }
}

/// Section 7.1.11: a low-speed device sends at 1.50 Mb/s ±1.5%.
#[test]
fn a_low_speed_data_rate_is_within_1_5_percent() {
    // It ends with a run short enough for TLDEOP at these rates.
    let packet = Packet::Handshake(HandshakePid::Ack);
    for hz in [1_478_000, 1_522_000] {
        assert_eq!(found_in(Role::Host, hz, &packet, |_| 0), None);
    }
    for hz in [1_477_000, 1_523_000] {
        let by = "USB TLDRATE, the low-speed data rate";
        assert_eq!(found_in(Role::Host, hz, &packet, |_| 0), Some(by));
    }
}

/// Section 7.1.7.6: low-speed devices "will see at least one keep-alive in
/// every frame", "which keeps them from suspending". Section 11.8.4.1: it is "a
/// valid low-speed EOP". The transceiver returns no event for one.
#[test]
fn a_keep_alive_every_millisecond_keeps_a_low_speed_bus_from_suspending() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = low_speed_bus(&mut sim, rails);
    let (cx, connection) = connection(&mut sim, "U1", pins, rails);
    let mut host = Host::connect(cx, connection);
    sim.build(bench).spawn(move |cx| async move {
        for frame in 1..=4 {
            cx.until(Time::from_ms(frame)).await;
            host.sof(frame as u16).await;
        }
    });
    let mut device = low_speed(&mut sim, pins, Role::Device, rails);
    let device = sim.build(bench).spawn(move |cx| async move {
        let event = device.next_event().await;
        (cx.now(), event)
    });
    let idle_from = Time::from_ms(4) + low(2);
    let suspended = (idle_from + Time::from_ms(3), Event::Suspend);
    assert_eq!(finish_at(&mut sim, &device, RESUME_END), suspended);
    let history = sim.nets().history(pins.dm);
    let first: Vec<_> = history.iter().filter(|&&(at, _)| at >= Time::from_ms(1)).take(2).collect();
    let ends = Time::from_ms(1) + low(2);
    assert_eq!(first, [&(Time::from_ms(1), Level::Low), &(ends, Level::High)]);
}

/// Section 7.1.7.7: a device wakes its host with K, which the host takes over
/// for 20 ms and ends with a low-speed EOP. The device checks what the host
/// does.
#[test]
fn a_low_speed_device_wakes_its_host() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = low_speed_bus(&mut sim, rails);
    let (cx, connection) = connection(&mut sim, "U1", pins, rails);
    let mut host = Host::connect(cx, connection);
    let host = sim.build(bench).spawn(move |cx| async move {
        assert_eq!(host.transceiver().next_event().await, Event::Suspend);
        assert_eq!(host.transceiver().next_event().await, Event::Resume);
        host.resume().await;
        cx.delay(Time::from_us(100)).await;
        host.sof(0).await;
        host.transceiver().send_next(&setup()).await;
    });
    let mut device = low_speed(&mut sim, pins, Role::Device, rails);
    let device = sim.build(bench).spawn(move |cx| async move {
        assert_eq!(device.next_event().await, Event::Suspend);
        cx.until(Time::from_ms(6)).await;
        device.resume_send(Time::from_ms(5)).await;
        device.next_event().await
    });
    assert_eq!(finish_at(&mut sim, &device, RESUME_END), Event::Packet(Ok(setup())));
    assert_eq!(sim.result_take(&host), Some(()));
}

/// Sections 7.1.18.1 and 7.1.19.1: the delay before a response and the wait for
/// one are in bit times of low speed. An endpoint that does not answer times
/// out 16 bit times after the token.
#[test]
fn low_speed_transactions_go_between_a_host_and_a_function() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = low_speed_bus(&mut sim, rails);
    let (cx, connection_of_host) = connection(&mut sim, "U1", pins, rails);
    let mut host = Host::connect(cx, connection_of_host);
    let host = sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        host.reset().await;
        let mut endpoint = Endpoint::new(0, 1);
        let taken = host.r#in(&mut endpoint).await;
        let lost = host.r#in(&mut endpoint).await;
        let end = host.transceiver().last_end().expect("sent");
        (taken, lost, cx.now() - end)
    });
    let (cx, connection) = connection(&mut sim, "U2", pins, rails);
    let mut function = Function::connect(cx, connection);
    sim.build(bench).spawn(move |_| async move {
        assert!(function.token().await.is_err(), "a reset");
        assert_eq!(function.token().await, Ok((TokenPid::In, 1)));
        assert!(function.r#in(1, InReply::Data(vec![1, 2, 3])).await);
    });
    let (taken, lost, waited) = finish_at(&mut sim, &host, Time::from_ms(60));
    assert_eq!((taken, lost), (Ok(vec![1, 2, 3]), Err(Failure::Timeout)));
    assert_eq!(waited, low(16));
}
