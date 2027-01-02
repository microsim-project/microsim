//! Tests of the USB host against a function written on the bus layer, at
//! the pins. They cite the USB 2.0 specification of 27 April 2000.

use std::future::Future;

use microsim_core::sim::net::{Drive, Electrical, Level, Rails};
use microsim_core::sim::{Sim, Stop, Task, TaskCx, Time};
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};
use microsim_proto::usb::packet::{DataPid, HandshakePid, Packet, PacketError, TokenPid};
use microsim_proto::usb::transaction::{Endpoint, Failure, Function, InReply, OutReply, Reset};
use microsim_proto::usb::{Event, Pins, Role, Speed, Transceiver};

use super::{Exchange, Host, MAX_PACKET};

mod high_speed;
mod isochronous;
mod low_speed;
mod suspend;

/// When the test starts the host, with the bus long settled as idle.
pub(super) const START: Time = Time::from_us(1);

/// When the host's reset of 50 ms from [`START`] ends.
pub(super) const RESET_END: Time = Time::from_us(50_001);

/// The function's address.
pub(super) const ADDRESS: u8 = 3;

/// The bus with the pulls that hold it idle: the device's on D+ and the
/// host's on D−. The host's pull-down on D+ is left out, as a net cannot
/// yet resolve it against the stronger pull-up. The pulls are the bench's,
/// which it returns too.
pub(super) fn bus(sim: &mut Sim, rails: Rails) -> (Pins, ComponentId) {
    let pins = Pins { dp: sim.net_add("D+"), dm: sim.net_add("D-") };
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let mut builder = sim.build(bench);
    let pull_up = builder.driver_add(pins.dp, Electrical::PLACEHOLDER);
    builder.drive(pull_up, Drive::PullUp);
    let pull_down = builder.driver_add(pins.dm, Electrical::PLACEHOLDER);
    builder.drive(pull_down, Drive::PullDown);
    (pins, bench)
}

/// A host, U1, on a new bus, and a task of the bench's that runs `test`
/// with it from [`START`]. Returns the bench too.
pub(super) fn bench<T, F>(
    test: impl FnOnce(Host, TaskCx) -> F + Send + 'static,
) -> (Sim, Pins, ComponentId, Task<T>)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    bench_at(Speed::Full, test)
}

/// As [`bench`], on a bus at `speed`.
pub(super) fn bench_at<T, F>(
    speed: Speed,
    test: impl FnOnce(Host, TaskCx) -> F + Send + 'static,
) -> (Sim, Pins, ComponentId, Task<T>)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (mut pins, bench) = bus(&mut sim, rails);
    if speed == Speed::Low {
        // The device pulls D− up instead (section 7.1.5.1).
        pins = Pins { dp: pins.dm, dm: pins.dp };
    }
    let u1 = sim.component_add("U1", None);
    sim.rails_set(u1, rails);
    let host = Host::at_speed(&mut sim.build(u1), pins, speed, "a USB host");
    let task = sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        test(host, cx).await
    });
    (sim, pins, bench, task)
}

/// Run until `end`, and return what `task` returned.
pub(super) fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>, end: Time) -> T {
    assert_eq!(sim.run_until(end), Ok(Stop::Deadline));
    sim.result_take(task).expect("the task is done")
}

/// When each packet on the bus started: when the bus went from J, after at
/// least a microsecond of it, to K (section 7.1.10).
fn starts_of_packets(sim: &Sim, pins: Pins) -> Vec<Time> {
    let nets = sim.nets();
    nets.history(pins.dp)
        .windows(2)
        .filter_map(|pair| {
            let [(since, was), (at, now)] = *pair else { unreachable!("pairs") };
            let idle = was == Level::High && at - since >= Time::from_us(1);
            let k = now == Level::Low && nets.level_at(pins.dm, at) == Level::High;
            (idle && k).then_some(at)
        })
        .collect()
}

/// A listener on the bus, of the bench's, that collects the frame numbers
/// of the start-of-frame packets it hears, until it has `count`.
fn frame_numbers(sim: &mut Sim, bench: ComponentId, pins: Pins, count: usize) -> Task<Vec<u16>> {
    let mut bench = sim.build(bench);
    let mut transceiver = Transceiver::new(&mut bench, pins, Role::Device, "a USB listener");
    bench.spawn(move |_| async move {
        let mut numbers = Vec::new();
        while numbers.len() < count {
            if let Event::Packet(Ok(Packet::Sof { frame })) = transceiver.next_event().await {
                numbers.push(frame);
            }
        }
        numbers
    })
}

/// A function at [`ADDRESS`], of the bench's, that, once reset, takes
/// `count` tokens and answers each OUT with `out` and each IN with `in`.
/// Returns when each token ended, with what it took.
fn function(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    count: usize,
    out: OutReply,
    r#in: InReply,
) -> Task<Vec<(Time, Option<Vec<u8>>)>> {
    let mut bench = sim.build(bench);
    let mut function = Function::new(&mut bench, pins, "a USB function");
    bench.spawn(move |cx| async move {
        assert_eq!(function.token().await, Err(Reset));
        function.address_set(ADDRESS);
        let mut tokens = Vec::new();
        while tokens.len() < count {
            let Ok((pid, endpoint)) = function.token().await else {
                panic!("a second reset");
            };
            let at = cx.now();
            let taken = match pid {
                TokenPid::Setup => function.setup(endpoint).await,
                TokenPid::Out => function.out(endpoint, out).await,
                TokenPid::Ping => unreachable!("full speed has no PING"),
                TokenPid::In => {
                    function.r#in(endpoint, r#in.clone()).await;
                    None
                }
            };
            tokens.push((at, taken));
        }
        tokens
    })
}

// USB 2.0 section 10.2.3: SOFs start once the port is enabled, which a
// reset does.
#[test]
fn a_host_sends_nothing_until_it_resets_the_bus() {
    let (mut sim, pins, _, task) = bench(|_, cx| async move { cx.delay(Time::from_ms(5)).await });
    finish(&mut sim, &task, Time::from_ms(10));
    assert_eq!(starts_of_packets(&sim, pins), []);
}

// USB 2.0 sections 7.1.12 and 10.2.3: TFRAME is 1.000 ms ±500 ns.
#[test]
fn a_host_starts_a_frame_every_millisecond_from_the_end_of_a_reset() {
    let (mut sim, pins, _, task) = bench(|mut host, cx| async move {
        host.reset().await;
        cx.now()
    });
    let end = finish(&mut sim, &task, Time::from_us(56_500));
    assert_eq!(end, RESET_END);
    let frames: Vec<Time> = (1..=6).map(|frame| RESET_END + Time::from_ms(frame)).collect();
    assert_eq!(starts_of_packets(&sim, pins), frames);
}

// USB 2.0 section 8.3.3.
#[test]
fn frame_numbers_count_up_from_0_after_a_reset() {
    let (mut sim, pins, bench, _) = bench(|mut host, _| async move { host.reset().await });
    let numbers = frame_numbers(&mut sim, bench, pins, 5);
    assert_eq!(finish(&mut sim, &numbers, Time::from_ms(60)), [0, 1, 2, 3, 4]);
}

// USB 2.0 section 8.3.3.
#[test]
fn frame_numbers_roll_over_after_7ff() {
    let (mut sim, pins, bench, _) = bench(|mut host, _| async move { host.reset().await });
    let numbers = frame_numbers(&mut sim, bench, pins, 2050);
    let numbers = finish(&mut sim, &numbers, Time::from_ms(2110));
    assert_eq!(numbers[2046..], [0x7fe, 0x7ff, 0, 1]);
}

// USB 2.0 sections 7.1.7.6 and 10.2.3: SOFs go out whatever else goes on,
// and keep a function from suspending.
#[test]
fn a_function_does_not_suspend_while_the_host_sends_frames() {
    let (mut sim, pins, bench, _) = bench(|mut host, _| async move { host.reset().await });
    let mut bench = sim.build(bench);
    let mut transceiver = Transceiver::new(&mut bench, pins, Role::Device, "a USB listener");
    let suspended = bench.spawn(move |cx| async move {
        loop {
            if let Event::Suspend | Event::Resume = transceiver.next_event().await {
                return cx.now();
            }
        }
    });
    assert_eq!(sim.run_until(Time::from_ms(80)), Ok(Stop::Deadline));
    assert_eq!(sim.result_take(&suspended), None);
}

// USB 2.0 sections 7.1.7.5 and 9.2.6.2: TRSTRCY is 10 ms.
#[test]
fn a_transaction_waits_for_10_ms_of_reset_recovery() {
    let (mut sim, pins, bench, task) = bench(|mut host, _| async move {
        host.reset().await;
        let mut endpoint = Endpoint::new(ADDRESS, 1);
        host.out(&mut endpoint, &[1, 2, 3]).await
    });
    let function = function(&mut sim, bench, pins, 1, OutReply::Accept, InReply::Nak);
    assert_eq!(finish(&mut sim, &task, Time::from_ms(70)), Ok(()));
    let [(at, ref taken)] = finish(&mut sim, &function, Time::from_ms(70))[..] else {
        panic!("not one token");
    };
    assert!(at > RESET_END + Time::from_ms(10), "a token at {at}");
    assert_eq!(*taken, Some(vec![1, 2, 3]));
}

/// The start of the frame in which the tests near the end of a frame ask
/// for a transaction, long after reset recovery.
const LATE_FRAME: Time = Time::from_us(65_001);

/// Ask for an OUT of [`MAX_PACKET`] bytes `before` the end of
/// [`LATE_FRAME`]'s frame, and return when the function took its token and
/// when the OUT returned.
fn late_out(before: Time) -> (Sim, Pins, Time, Time) {
    let (mut sim, pins, bench, task) = bench(move |mut host, cx| async move {
        host.reset().await;
        cx.until(LATE_FRAME + Time::from_ms(1) - before).await;
        let mut endpoint = Endpoint::new(ADDRESS, 1);
        assert_eq!(host.out(&mut endpoint, &[0x55; MAX_PACKET]).await, Ok(()));
        cx.now()
    });
    let function = function(&mut sim, bench, pins, 1, OutReply::Accept, InReply::Nak);
    let done = finish(&mut sim, &task, Time::from_ms(80));
    let [(token, _)] = finish(&mut sim, &function, Time::from_ms(80))[..] else {
        panic!("not one token");
    };
    (sim, pins, token, done)
}

// USB 2.0 section 11.3.1: the host starts no packet in the last 42 bit
// times of a frame, and a function's packets end before bit time 41.
#[test]
fn a_transaction_that_fits_in_the_frame_ends_42_bit_times_before_its_end() {
    let (_, _, token, done) = late_out(Time::from_us(80));
    let end = LATE_FRAME + Time::from_ms(1);
    assert!(token < end, "the token ended at {token}");
    assert!(done <= end - Speed::Full.bits(42), "the transaction ended at {done}");
}

// USB 2.0 sections 11.3.1 and 11.3.3: a host that cannot predict that a
// transaction ends in time leaves it to the next frame, whose SOF is on
// time.
#[test]
fn a_transaction_that_might_not_fit_in_the_frame_waits_for_the_next() {
    let (sim, pins, token, _) = late_out(Time::from_us(60));
    let next = LATE_FRAME + Time::from_ms(1);
    assert!(token > next, "the token ended at {token}");
    assert!(starts_of_packets(&sim, pins).contains(&next));
}

// USB 2.0 sections 8.4.6 and 8.6: the host's transactions are those of the
// bus layer, with their handshakes and toggles.
#[test]
fn a_host_passes_on_handshakes_and_keeps_the_toggles() {
    let (mut sim, pins, bench, task) = bench(|mut host, _| async move {
        host.reset().await;
        let mut control = Endpoint::new(ADDRESS, 0);
        let mut endpoint = Endpoint::new(ADDRESS, 1);
        let setup = host.setup(&mut control, [0x80, 6, 0, 1, 0, 0, 18, 0]).await;
        let data = host.r#in(&mut control).await;
        let nak = host.out(&mut endpoint, &[1]).await;
        (setup, data, control.toggle, nak, endpoint.toggle)
    });
    function(&mut sim, bench, pins, 3, OutReply::Nak, InReply::Data(vec![0x12, 0x01]));
    let (setup, data, toggle, nak, out_toggle) = finish(&mut sim, &task, Time::from_ms(70));
    assert_eq!(setup, Ok(()));
    assert_eq!(data, Ok(vec![0x12, 0x01]));
    assert_eq!(toggle, DataPid::Data0);
    assert_eq!(nak, Err(Failure::Nak));
    assert_eq!(out_toggle, DataPid::Data0);
}

// USB 2.0 section 10.2.3: there are no frames, and so no transactions,
// before a reset enables the port.
#[test]
#[should_panic(expected = "a USB host sends no transaction until it resets the bus")]
fn a_transaction_before_the_first_reset_is_a_mistake_of_the_test() {
    let (mut sim, _, _, _) = bench(|mut host, _| async move {
        let mut endpoint = Endpoint::new(0, 0);
        host.r#in(&mut endpoint).await
    });
    let _ = sim.run_until(Time::from_ms(1));
}

/// An IN token to endpoint 1 of the function.
fn in_token() -> Vec<u8> {
    Packet::Token { pid: TokenPid::In, address: ADDRESS, endpoint: 1 }.to_bytes()
}

// USB 2.0 sections 8.4.6.2 and 8.4.6.3: transactions made of raw packets,
// whose handshakes the test sees.
#[test]
fn an_exchange_of_raw_packets_returns_each_response() {
    let (mut sim, pins, bench, task) = bench(|mut host, _| async move {
        host.reset().await;
        let out = Packet::Token { pid: TokenPid::Out, address: ADDRESS, endpoint: 1 };
        let data = Packet::Data { pid: DataPid::Data0, data: vec![1, 2] };
        let ack = Packet::Handshake(HandshakePid::Ack);
        host.exchange(&[
            Exchange::Send(out.to_bytes()),
            Exchange::Send(data.to_bytes()),
            Exchange::Receive,
            Exchange::Send(in_token()),
            Exchange::Receive,
            Exchange::Send(ack.to_bytes()),
        ])
        .await
    });
    function(&mut sim, bench, pins, 2, OutReply::Stall, InReply::Data(vec![7]));
    let responses = finish(&mut sim, &task, Time::from_ms(70));
    assert_eq!(
        responses,
        [
            Some(Ok(Packet::Handshake(HandshakePid::Stall))),
            Some(Ok(Packet::Data { pid: DataPid::Data0, data: vec![7] })),
        ]
    );
}

/// An IN token to endpoint 1 of the function whose CRC has an error.
fn corrupted_in_token() -> Vec<u8> {
    let mut token = in_token();
    token[2] ^= 0x80;
    token
}

// USB 2.0 section 8.7.1: a function ignores a token with an error.
#[test]
fn a_function_does_not_answer_a_raw_packet_with_an_error() {
    let (mut sim, pins, bench, task) = bench(|mut host, _| async move {
        host.reset().await;
        host.exchange(&[Exchange::Send(corrupted_in_token()), Exchange::Receive]).await
    });
    function(&mut sim, bench, pins, 1, OutReply::Accept, InReply::Data(vec![7]));
    sim.allow(FindingKind::Protocol);
    assert_eq!(finish(&mut sim, &task, Time::from_ms(70)), [None]);
}

// USB 2.0 section 8.3.5: the CRC of a token protects its address and
// endpoint.
#[test]
fn a_raw_packet_with_an_error_is_a_finding() {
    let (mut sim, pins, bench, _) = bench(|mut host, _| async move {
        host.reset().await;
        host.exchange(&[Exchange::Send(corrupted_in_token()), Exchange::Receive]).await
    });
    function(&mut sim, bench, pins, 1, OutReply::Accept, InReply::Data(vec![7]));
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
        sim.run_until(Time::from_ms(70))
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::Protocol, PacketError::Crc.describe()));
}

// USB 2.0 sections 11.3.1 and 11.3.3: an exchange waits for the next frame
// if it might not end 42 bit times before the end of this one, kept for
// the longest packet that it might receive.
#[test]
fn an_exchange_that_might_not_fit_in_the_frame_waits_for_the_next() {
    let (mut sim, pins, bench, _) = bench(|mut host, cx| async move {
        host.reset().await;
        cx.until(LATE_FRAME + Time::from_us(940)).await;
        host.exchange(&[Exchange::Send(in_token()), Exchange::Receive]).await
    });
    let function = function(&mut sim, bench, pins, 1, OutReply::Accept, InReply::Nak);
    let [(token, _)] = finish(&mut sim, &function, Time::from_ms(80))[..] else {
        panic!("not one token");
    };
    let next = LATE_FRAME + Time::from_ms(1);
    assert!(token > next, "the token ended at {token}");
}

// An exchange that cannot fit in a frame would wait for ever.
#[test]
#[should_panic(expected = "an exchange of raw USB packets fits in a frame")]
fn an_exchange_longer_than_a_frame_is_a_mistake_of_the_test() {
    let (mut sim, _, _, _) = bench(|mut host, _| async move {
        host.reset().await;
        host.exchange(&vec![Exchange::Receive; 20]).await
    });
    let _ = sim.run_until(Time::from_ms(60));
}
