//! Tests of a port against a CDC-ACM device on the bus layer.

use std::collections::{BTreeMap, VecDeque};

use microsim_core::sim::{Sim, State, Task, TaskCx, Time};
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};
use microsim_proto::usb::Pins;
use microsim_proto::usb::packet::{DataPid, TokenPid};
use microsim_proto::usb::transaction::{Direction, Endpoint, Function, InReply, OutReply, Reset};

use super::*;
use crate::usb::descriptor::Device;
use crate::usb::descriptor::tests::DEVICE;
use crate::usb::tests::{ADDRESS, bus, finish};
use crate::usb::{ControlError, Enumerated, Host, RequestError, Stage};

/// How the device answers: the replies of its IN endpoints in turn, and then
/// NAKs. It answers a request that `stalls` names with a STALL.
#[derive(Clone, Default)]
struct Script {
    data: VecDeque<InReply>,
    notifications: VecDeque<InReply>,
    /// The replies once the host has configured the device a second time.
    reopened: VecDeque<InReply>,
    stalls: Option<u8>,
}

/// What the device saw.
#[derive(Default)]
struct Seen {
    /// Each request on endpoint 0, and the data that came with it.
    requests: Vec<([u8; 8], Vec<u8>)>,
    /// The packets to endpoint 1.
    packets: Vec<Vec<u8>>,
    /// When endpoints 1 and 3 were polled.
    data_polls: Vec<Time>,
    notification_polls: Vec<Time>,
}

/// A device at [`ADDRESS`] with the endpoints of [`CONFIGURATION`]. Its line
/// coding is what the host last set.
fn device(sim: &mut Sim, bench: ComponentId, pins: Pins, mut script: Script) -> State<Seen> {
    let mut bench = sim.build(bench);
    let mut function = Function::new(&mut bench, pins, "a CDC-ACM device");
    let seen = bench.state(Seen::default());
    let mut record = seen.clone();
    bench.spawn(move |cx| async move {
        assert_eq!(function.token().await, Err(Reset));
        function.address_set(ADDRESS);
        let mut request = [0; 8];
        let mut coding = Vec::new();
        let mut configured = 0;
        loop {
            let (pid, endpoint) = function.token().await.expect("one reset");
            let now = cx.now();
            let stalls = script.stalls == Some(request[1]);
            match (pid, endpoint) {
                (TokenPid::Setup, 0) => {
                    if let Some(taken) = function.setup(0).await {
                        request = taken.try_into().expect("eight bytes");
                        record.with(|seen| seen.requests.push((request, Vec::new())));
                    }
                }
                (TokenPid::Out, 0) => {
                    let reply = if stalls { OutReply::Stall } else { OutReply::Accept };
                    if let Some(data) = function.out(0, reply).await
                        && request[1] == 0x20
                    {
                        coding.clone_from(&data);
                        record.with(|seen| seen.requests.last_mut().unwrap().1 = data);
                    }
                }
                (TokenPid::In, 0) => {
                    let data = if request[1] == 0x21 { coding.clone() } else { Vec::new() };
                    let reply = if stalls { InReply::Stall } else { InReply::Data(data) };
                    if function.r#in(0, reply).await && request == SET_CONFIGURATION {
                        for (endpoint, direction) in
                            [(1, Direction::Out), (1, Direction::In), (3, Direction::In)]
                        {
                            function.toggle_set(endpoint, direction, DataPid::Data0);
                        }
                        configured += 1;
                        if configured == 2 {
                            script.data = std::mem::take(&mut script.reopened);
                        }
                    }
                }
                (TokenPid::Out, 1) => {
                    if let Some(data) = function.out(1, OutReply::Accept).await {
                        record.with(|seen| seen.packets.push(data));
                    }
                }
                (TokenPid::In, 1) => {
                    record.with(|seen| seen.data_polls.push(now));
                    let reply = script.data.pop_front().unwrap_or(InReply::Nak);
                    function.r#in(1, reply).await;
                }
                (TokenPid::In, 3) => {
                    record.with(|seen| seen.notification_polls.push(now));
                    let reply = script.notifications.pop_front().unwrap_or(InReply::Nak);
                    function.r#in(3, reply).await;
                }
                other => panic!("a token {other:?}"),
            }
        }
    });
    seen
}

/// What enumeration returns for a device with `configuration`.
fn enumerated(configuration: Configuration) -> Enumerated {
    Enumerated {
        control: Endpoint { max_packet: 8, ..Endpoint::new(ADDRESS, 0) },
        device: Device::parse(&DEVICE).expect("well-formed"),
        qualifier: None,
        configurations: vec![configuration],
        language: None,
        strings: BTreeMap::new(),
    }
}

/// When the runs end: long after the reset, its recovery and the requests.
const END: Time = Time::from_ms(90);

/// A host and a port of it, a device that answers as `script` says, and a task
/// that runs `test` with the port once the host has reset the bus.
fn bench<T, F>(
    script: Script,
    test: impl FnOnce(AcmPort, Host, TaskCx) -> F + Send + 'static,
) -> (Sim, State<Seen>, Task<T>)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let mut u1 = sim.component_build("U1", None).on(rails);
    let mut host = Host::new(&mut u1, pins, "a USB host");
    let port = AcmPort::new(&mut u1, &host);
    let task = u1.spawn(|cx| async move {
        host.reset().await;
        test(port, host, cx).await
    });
    let seen = device(&mut sim, bench, pins, script);
    (sim, seen, task)
}

fn run<T, F>(
    script: Script,
    test: impl FnOnce(AcmPort, Host, TaskCx) -> F + Send + 'static,
) -> (T, Seen)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let (mut sim, seen, task) = bench(script, test);
    let result = finish(&mut sim, &task, END);
    (result, sim.with_state(&seen, std::mem::take))
}

/// What the run stops for with the port open on a device with `configuration`.
fn stopped_by(script: Script, configuration: Configuration) -> ComponentFault {
    let (mut sim, ..) = bench(script, |mut port, _, _| async move {
        port.open(&enumerated(configuration), LineCoding::new(9600)).await.expect("opened");
        port.receive().await
    });
    match sim.run_until(END) {
        Err(Fault::Component { fault, .. }) => fault,
        other => panic!("no fault but {other:?}"),
    }
}

/// The finding that the run stops with after `notification`.
fn found_by(notification: &[u8]) -> &'static str {
    let notifications = notification.chunks(8).map(|packet| InReply::Data(packet.to_vec()));
    let script = Script { notifications: notifications.collect(), ..Script::default() };
    match stopped_by(script, with(&[])) {
        ComponentFault::Finding { kind: FindingKind::Protocol, by, .. } => by,
        other => panic!("no finding but {other:?}"),
    }
}

fn packets(packets: &[&[u8]]) -> VecDeque<InReply> {
    packets.iter().map(|packet| InReply::Data(packet.to_vec())).collect()
}

const SET_CONFIGURATION: [u8; 8] = [0x00, 0x09, 1, 0, 0, 0, 0, 0];

// PSTN sections 6.3.10 and 6.3.12, tables 17 and 18.
#[test]
fn opening_a_port_sets_the_line_coding_and_activates_dtr_and_rts() {
    let (result, seen) = run(Script::default(), |mut port, _, _| async move {
        port.open(&enumerated(with(&[])), LineCoding::new(115_200)).await
    });
    assert_eq!(result, Ok(()));
    let expected = [
        (SET_CONFIGURATION, vec![]),
        ([0x21, 0x20, 0, 0, 0, 0, 7, 0], vec![0, 0xC2, 1, 0, 0, 0, 8]),
        ([0x21, 0x22, 0b11, 0, 0, 0, 0, 0], vec![]),
    ];
    assert_eq!(seen.requests, expected);
}

// PSTN section 5.3.2, table 4: D1 of bmCapabilities says whether the device
// supports the requests.
#[test]
fn a_device_without_the_line_requests_is_not_sent_them() {
    let (result, seen) = run(Script::default(), |mut port, _, _| async move {
        port.open(&enumerated(with(&[(CAPABILITIES, 0)])), LineCoding::new(9600)).await?;
        let result = port.control_lines_set(true, true).await;
        port.close().await?;
        Ok::<_, PortError>(result)
    });
    assert_eq!(result, Ok(Err(PortError::Unsupported)));
    assert_eq!(seen.requests, [(SET_CONFIGURATION, vec![])]);
}

// CDC table 4.
#[test]
fn a_device_without_a_port_does_not_open() {
    let (result, seen) = run(Script::default(), |mut port, _, _| async move {
        port.open(&enumerated(with(&[(SUBCLASS, 0x06)])), LineCoding::new(9600)).await
    });
    assert_eq!(result, Err(PortError::NoPort));
    assert_eq!(seen.requests, []);
}

// USB 2.0 section 9.2.7: a device STALLs a request that it does not support.
#[test]
fn a_port_whose_device_stalls_a_request_stays_closed() {
    let script = Script { stalls: Some(0x22), ..Script::default() };
    let (result, seen) = run(script, |mut port, _, cx| async move {
        let result = port.open(&enumerated(with(&[])), LineCoding::new(9600)).await;
        (result, cx.now())
    });
    let (result, closed) = result;
    let stall = RequestError::Control(ControlError::Stall(Stage::Status));
    assert_eq!(result, Err(PortError::Request(stall)));
    assert!(seen.data_polls.iter().all(|&at| at < closed), "no polls of a closed port");
}

// PSTN section 6.3.11, table 17.
#[test]
fn the_line_coding_reads_back() {
    let coding =
        LineCoding { rate: 300, stop_bits: StopBits::One, parity: Parity::Odd, data_bits: 5 };
    let (result, seen) = run(Script::default(), move |mut port, _, _| async move {
        port.open(&enumerated(with(&[])), LineCoding::new(9600)).await?;
        port.line_coding_set(coding).await?;
        port.line_coding().await
    });
    assert_eq!(result, Ok(coding));
    assert_eq!(seen.requests.last().unwrap().0, [0xA1, 0x21, 0, 0, 0, 0, 7, 0]);
}

// CDC section 3.4.2: "The data is always a byte stream." What arrives before it
// is asked for is kept.
#[test]
fn bytes_from_the_device_are_a_stream() {
    let script = Script { data: packets(&[b"Hi", b"", b", there!", b"\n"]), ..Script::default() };
    let (received, _) = run(script, |mut port, _, cx| async move {
        port.open(&enumerated(with(&[])), LineCoding::new(9600)).await.unwrap();
        cx.delay(Time::from_ms(5)).await;
        (port.bytes_receive(3).await, port.receive().await, port.bytes_receive(7).await)
    });
    assert_eq!(received, (b"Hi,".to_vec(), b' ', b"there!\n".to_vec()));
}

// USB 2.0 section 5.8.3: every packet but the last is as large as the endpoint
// takes, here 8 bytes. The polls of the other endpoints go on meanwhile.
#[test]
fn bytes_to_the_device_go_in_packets_of_the_endpoints_size() {
    let ((), seen) = run(Script::default(), |mut port, _, _| async move {
        port.open(&enumerated(with(&[])), LineCoding::new(9600)).await.unwrap();
        port.send(b"").await;
        port.send(b"0123456789").await;
        port.send(b"!").await;
    });
    assert_eq!(seen.packets, [b"01234567".to_vec(), b"89".to_vec(), b"!".to_vec()]);
}

// PSTN section 6.5.4: a SERIAL_STATE has 8 bytes and 2 of data, two packets of
// this endpoint.
#[test]
fn a_serial_state_that_takes_two_packets_is_put_together() {
    let header = [0xA1, 0x20, 0, 0, 0, 0, 2, 0];
    let notifications = packets(&[&header, &[0b11, 0], &header, &[0b100_0000, 0]]);
    let (states, _) =
        run(Script { notifications, ..Script::default() }, |mut port, _, _| async move {
            port.open(&enumerated(with(&[])), LineCoding::new(9600)).await.unwrap();
            [port.serial_state().await, port.serial_state().await]
        });
    let expected = [
        SerialState { carrier: true, ready: true, ..SerialState::default() },
        SerialState { overrun: true, ..SerialState::default() },
    ];
    assert_eq!(states, expected);
}

// USB 2.0 section 5.7.4: the host polls an interrupt endpoint no less often
// than its bInterval says, here every 2 frames.
#[test]
fn notifications_are_polled_every_binterval_frames() {
    let ((), seen) = run(Script::default(), |mut port, _, _| async move {
        port.open(&enumerated(with(&[])), LineCoding::new(9600)).await.unwrap();
    });
    let polls = seen.notification_polls;
    assert!(polls.len() > 5, "{} polls", polls.len());
    for pair in polls.windows(2) {
        let apart = pair[1] - pair[0];
        let (least, most) = (Time::from_us(1950), Time::from_us(2050));
        assert!((least..most).contains(&apart), "{apart} apart");
    }
}

// PSTN section 6.3.12: DTR says whether the DTE is present. A closed port
// leaves the bus alone, so that the host can suspend it.
#[test]
fn closing_a_port_deactivates_dtr_and_rts_and_ends_the_polls() {
    let script = Script { data: packets(&[b"last"]), ..Script::default() };
    let ((received, closed), seen) = run(script, |mut port, mut host, cx| async move {
        port.open(&enumerated(with(&[])), LineCoding::new(9600)).await.unwrap();
        cx.delay(Time::from_ms(3)).await;
        port.close().await.unwrap();
        let closed = cx.now();
        host.suspend().await;
        (port.bytes_receive(4).await, closed)
    });
    assert_eq!(received, b"last");
    assert_eq!(seen.requests.last().unwrap().0, [0x21, 0x22, 0, 0, 0, 0, 0, 0]);
    assert!(!seen.data_polls.is_empty() && !seen.notification_polls.is_empty());
    let polls = seen.data_polls.iter().chain(&seen.notification_polls);
    assert!(polls.into_iter().all(|&at| at < closed), "no polls of a closed port");
}

// USB 2.0 section 9.1.1.5: configuring the device again has its endpoints start
// at DATA0. An odd number of packets went each way before that.
#[test]
fn a_closed_port_opens_again() {
    let (data, reopened) = (packets(&[b"a"]), packets(&[b"b", b"c"]));
    let script = Script { data, reopened, ..Script::default() };
    let (received, seen) = run(script, |mut port, _, _| async move {
        let device = enumerated(with(&[]));
        port.open(&device, LineCoding::new(9600)).await?;
        port.send(b"x").await;
        let first = port.receive().await;
        port.open(&device, LineCoding::new(9600)).await?;
        port.send(b"y").await;
        Ok::<_, PortError>((first, port.bytes_receive(2).await))
    });
    assert_eq!(received, Ok((b'a', b"bc".to_vec())));
    assert_eq!(seen.packets, [b"x", b"y"]);
}

// CDC sections 3.5.2 and 3.4.1 allow isochronous data endpoints, and a bulk
// endpoint for notifications.
#[test]
fn a_port_with_other_types_of_endpoints_faults() {
    let isochronous = with(&[(OUT_TYPE, 1), (IN_TYPE, 1)]);
    let what = "a CDC-ACM port with isochronous data endpoints";
    let expected = ComponentFault::Unmodelled { what };
    assert_eq!(stopped_by(Script::default(), isochronous), expected);
    let what = "a CDC-ACM port whose notifications have no interrupt endpoint";
    let expected = ComponentFault::Unmodelled { what };
    assert_eq!(stopped_by(Script::default(), with(&[(NOTIFICATIONS_TYPE, 2)])), expected);
}

// USB 2.0 section 5.8.5: a STALL halts a bulk endpoint until the host clears
// it.
#[test]
fn a_device_that_halts_the_data_endpoint_faults() {
    let script = Script { data: [InReply::Stall].into(), ..Script::default() };
    let what = "a CDC-ACM device that halts an IN endpoint";
    assert_eq!(stopped_by(script, with(&[])), ComponentFault::Unmodelled { what });
}

// PSTN table 28: the other notifications of an ACM device.
#[test]
fn notifications_that_are_not_modelled_fault() {
    for (code, what) in [
        (0x00, "a NETWORK_CONNECTION notification of CDC-ACM"),
        (0x01, "a RESPONSE_AVAILABLE notification of CDC-ACM"),
    ] {
        let notifications = packets(&[&[0xA1, code, 0, 0, 0, 0, 0, 0]]);
        let script = Script { notifications, ..Script::default() };
        assert_eq!(stopped_by(script, with(&[])), ComponentFault::Unmodelled { what });
    }
}

// PSTN sections 6.4.2 and 6.5.4: other notifications "shall not be sent by such
// a device", and SERIAL_STATE has a wValue of zero, the interface in wIndex and
// two bytes of data.
#[test]
fn a_malformed_notification_is_a_finding() {
    for (notification, by) in [
        (&[0xA1, 0x20, 0][..], "USB CDC, a notification shorter than 8 bytes"),
        (
            &[0xA1, 0x09, 0, 0, 0, 0, 0, 0],
            "USB CDC, a notification that an ACM device does not send",
        ),
        (
            &[0xA1, 0x20, 0, 0, 1, 0, 2, 0, 0, 0],
            "USB CDC, a SERIAL_STATE with a wrong wValue or wIndex",
        ),
        (
            &[0xA1, 0x20, 0, 0, 0, 0, 2, 0, 0],
            "USB CDC, a SERIAL_STATE without exactly two bytes of data",
        ),
        (&[0xA1, 0x20, 0, 0, 0, 0, 2, 0, 0, 1], "USB CDC, a SERIAL_STATE with a reserved bit set"),
    ] {
        assert_eq!(found_by(notification), by);
    }
}
