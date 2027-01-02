//! Tests of transactions between a host and a function. They cite the USB
//! 2.0 specification of 27 April 2000.

use std::future::Future;

use microsim_core::sim::net::{Drive, Electrical, Level, Rails};
use microsim_core::sim::{Clock, Sim, Stop, TaskCx, Time};
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};

use super::{Direction, Endpoint, Failure, Function, Host, InReply, OutReply, Reset};
use crate::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};
use crate::usb::{BIT_RATE, Pins};

mod high_speed;

/// When the host starts, long after the bus has settled as idle.
const START: Time = Time::from_us(1);

/// When a bench stops: after two of the host's resets of 50 ms, and long
/// after the transactions that follow them.
const END: Time = Time::from_ms(120);

/// A GET_DESCRIPTOR request for the device descriptor (section 9.4.3).
const REQUEST: [u8; 8] = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00];

/// The function's address in most tests.
const ADDRESS: u8 = 3;

/// The bus with the pulls that hold it idle: the device's on D+ and the
/// host's on D−. The host's pull-down on D+ is left out, as a net cannot
/// yet resolve it against the stronger pull-up. The pulls are the bench's,
/// which it returns too.
fn bus(sim: &mut Sim, rails: Rails) -> (Pins, ComponentId) {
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

fn bit(bits: u64) -> Time {
    Clock::new(BIT_RATE).time_of_edge(bits)
}

/// A host that runs from [`START`] and a function at [`ADDRESS`], on one
/// bus, in a simulation that is ready to run. The host resets the function
/// first, which then takes its address, and starts a microsecond after the
/// reset.
struct Bench<H: 'static, F: 'static> {
    sim: Sim,
    pins: Pins,
    host: microsim_core::sim::Task<H>,
    function: microsim_core::sim::Task<F>,
}

fn bench<H, F, HF, FF>(
    host: impl FnOnce(Host, TaskCx) -> HF + Send + 'static,
    function: impl FnOnce(Function) -> FF + Send + 'static,
) -> Bench<H, F>
where
    H: Send + 'static,
    F: Send + 'static,
    HF: Future<Output = H> + Send + 'static,
    FF: Future<Output = F> + Send + 'static,
{
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let (u1, u2) = (sim.component_add("U1", None), sim.component_add("U2", None));
    sim.rails_set(u1, rails);
    sim.rails_set(u2, rails);
    let mut hosted = Host::new(&mut sim.build(u1), pins, "a USB host");
    let host = sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        hosted.reset().await;
        cx.delay(Time::from_us(1)).await;
        host(hosted, cx).await
    });
    let mut functioned = Function::new(&mut sim.build(u2), pins, "a USB function");
    let function = sim.build(bench).spawn(move |_| async move {
        assert_eq!(functioned.token().await, Err(Reset));
        functioned.address_set(ADDRESS);
        function(functioned).await
    });
    Bench { sim, pins, host, function }
}

impl<H, F> Bench<H, F> {
    /// Run, and return what the host returned and what the function did,
    /// if it finished.
    fn run(mut self) -> (H, Option<F>) {
        assert_eq!(self.sim.run_until(END), Ok(Stop::Deadline));
        let host = self.sim.result_take(&self.host).expect("the host is done");
        (host, self.sim.result_take(&self.function))
    }

    /// Run, and return the finding the run stops with.
    fn finding(mut self) -> (FindingKind, &'static str) {
        match self.sim.run_until(END) {
            Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) => {
                (kind, by)
            }
            other => panic!("no finding but {other:?}"),
        }
    }
}

/// How the function answers the token it takes.
enum Answer {
    Setup,
    Out(OutReply),
    In(InReply),
}

/// What the function's answer returned.
#[derive(Debug, PartialEq, Eq)]
enum Answered {
    /// What [`Function::setup`] or [`Function::out`] took.
    Taken(Option<Vec<u8>>),
    /// Whether the host acknowledged the data of [`Function::r#in`].
    Acknowledged(bool),
}

/// Run one transaction: the host's, and the function's answer to the first
/// token it takes. Returns what the host returned, the token, what the
/// answer returned and the function's toggles of endpoint 1 after, for
/// data out and data in.
fn one<H, HF>(
    host: impl FnOnce(Host) -> HF + Send + 'static,
    answer: Answer,
) -> (H, (TokenPid, u8), Answered, [DataPid; 2])
where
    H: Send + 'static,
    HF: Future<Output = H> + Send + 'static,
{
    let bench = bench(
        |hosted, _| host(hosted),
        |mut function| async move {
            let (pid, endpoint) = function.token().await.expect("no reset");
            let answered = match answer {
                Answer::Setup => Answered::Taken(function.setup(endpoint).await),
                Answer::Out(reply) => Answered::Taken(function.out(endpoint, reply).await),
                Answer::In(reply) => Answered::Acknowledged(function.r#in(endpoint, reply).await),
            };
            let toggles = [Direction::Out, Direction::In].map(|way| function.toggle(1, way));
            ((pid, endpoint), answered, toggles)
        },
    );
    let (host, function) = bench.run();
    let (token, answered, toggles) = function.expect("the function answered");
    (host, token, answered, toggles)
}

fn endpoint() -> Endpoint {
    Endpoint::new(ADDRESS, 1)
}

// USB 2.0 section 8.4.6.4, section 8.5.3 and section 8.6.1.
#[test]
fn a_setup_is_taken_and_acknowledged_and_sets_both_toggles_to_data1() {
    let (host, token, taken, toggles) = one(
        |mut host| async move {
            let mut endpoint = endpoint();
            let result = host.setup(&mut endpoint, REQUEST).await;
            (result, endpoint.toggle)
        },
        Answer::Setup,
    );
    assert_eq!(host, (Ok(()), DataPid::Data1));
    assert_eq!(token, (TokenPid::Setup, 1));
    assert_eq!(taken, Answered::Taken(Some(REQUEST.to_vec())));
    assert_eq!(toggles, [DataPid::Data1, DataPid::Data1]);
}

// USB 2.0 section 8.4.6.3 and section 8.6.2, figure 8-45.
#[test]
fn an_out_that_is_taken_is_acknowledged_and_flips_both_toggles() {
    let (host, _, taken, toggles) = one(
        |mut host| async move {
            let mut endpoint = endpoint();
            let result = host.out(&mut endpoint, &[1, 2, 3]).await;
            (result, endpoint.toggle)
        },
        Answer::Out(OutReply::Accept),
    );
    assert_eq!(host, (Ok(()), DataPid::Data1));
    assert_eq!(taken, Answered::Taken(Some(vec![1, 2, 3])));
    assert_eq!(toggles, [DataPid::Data1, DataPid::Data0]);
}

// USB 2.0 section 8.4.6.3, table 8-6, and section 8.6.3, figure 8-46.
#[test]
fn an_out_that_cannot_be_taken_is_nakked_and_leaves_the_toggles() {
    let (host, _, taken, toggles) = one(
        |mut host| async move {
            let mut endpoint = endpoint();
            let result = host.out(&mut endpoint, &[1, 2, 3]).await;
            (result, endpoint.toggle)
        },
        Answer::Out(OutReply::Nak),
    );
    assert_eq!(host, (Err(Failure::Nak), DataPid::Data0));
    assert_eq!(taken, Answered::Taken(None));
    assert_eq!(toggles, [DataPid::Data0, DataPid::Data0]);
}

// USB 2.0 section 8.4.6.3, table 8-6.
#[test]
fn an_out_to_a_halted_endpoint_is_stalled_whatever_its_toggle() {
    for toggle in [DataPid::Data0, DataPid::Data1] {
        let (host, _, taken, _) = one(
            move |mut host| async move {
                let mut endpoint = Endpoint { toggle, ..endpoint() };
                host.out(&mut endpoint, &[1]).await
            },
            Answer::Out(OutReply::Stall),
        );
        assert_eq!(host, Err(Failure::Stall));
        assert_eq!(taken, Answered::Taken(None));
    }
}

// USB 2.0 section 8.4.6.3, table 8-6, and section 8.6.4, figure 8-47.
#[test]
fn an_out_whose_toggle_is_not_the_endpoints_is_acknowledged_and_dropped() {
    // The function took this data and the host missed the ACK, so the host
    // sends it again with the old toggle.
    let (host, _, taken, toggles) = one(
        |mut host| async move {
            let mut endpoint = Endpoint { toggle: DataPid::Data1, ..endpoint() };
            let result = host.out(&mut endpoint, &[1, 2, 3]).await;
            (result, endpoint.toggle)
        },
        Answer::Out(OutReply::Accept),
    );
    assert_eq!(host, (Ok(()), DataPid::Data0));
    assert_eq!(taken, Answered::Taken(None));
    assert_eq!(toggles, [DataPid::Data0, DataPid::Data0]);
}

// USB 2.0 section 8.4.6.3, table 8-6.
#[test]
fn an_out_whose_toggle_is_not_the_endpoints_is_acknowledged_even_without_room() {
    let (host, _, taken, _) = one(
        |mut host| async move {
            let mut endpoint = Endpoint { toggle: DataPid::Data1, ..endpoint() };
            host.out(&mut endpoint, &[1]).await
        },
        Answer::Out(OutReply::Nak),
    );
    assert_eq!(host, Ok(()));
    assert_eq!(taken, Answered::Taken(None));
}

// USB 2.0 section 8.4.6.1, section 8.4.6.2 and section 8.6.2.
#[test]
fn an_in_with_data_is_acknowledged_and_flips_both_toggles() {
    let (host, token, acknowledged, toggles) = one(
        |mut host| async move {
            let mut endpoint = endpoint();
            let result = host.r#in(&mut endpoint).await;
            (result, endpoint.toggle)
        },
        Answer::In(InReply::Data(vec![4, 5])),
    );
    assert_eq!(host, (Ok(vec![4, 5]), DataPid::Data1));
    assert_eq!(token, (TokenPid::In, 1));
    assert_eq!(acknowledged, Answered::Acknowledged(true));
    assert_eq!(toggles, [DataPid::Data0, DataPid::Data1]);
}

// USB 2.0 section 8.4.6.1, table 8-4.
#[test]
fn an_in_without_data_is_nakked_and_to_a_halted_endpoint_stalled() {
    for (reply, failure) in [(InReply::Nak, Failure::Nak), (InReply::Stall, Failure::Stall)] {
        let (host, _, acknowledged, toggles) =
            one(|mut host| async move { host.r#in(&mut endpoint()).await }, Answer::In(reply));
        assert_eq!(host, Err(failure));
        assert_eq!(acknowledged, Answered::Acknowledged(false));
        assert_eq!(toggles, [DataPid::Data0, DataPid::Data0]);
    }
}

// USB 2.0 section 8.5.2, figure 8-33, and section 8.6.4.
#[test]
fn in_data_whose_toggle_is_not_the_endpoints_is_acknowledged_and_dropped() {
    // The host took this data and the function missed the ACK, so the
    // function sends it again with the old toggle.
    let (host, _, acknowledged, toggles) = one(
        |mut host| async move {
            let mut endpoint = Endpoint { toggle: DataPid::Data1, ..endpoint() };
            let result = host.r#in(&mut endpoint).await;
            (result, endpoint.toggle)
        },
        Answer::In(InReply::Data(vec![4])),
    );
    assert_eq!(host, (Err(Failure::Repeated), DataPid::Data1));
    assert_eq!(acknowledged, Answered::Acknowledged(true));
    assert_eq!(toggles, [DataPid::Data0, DataPid::Data1]);
}

// USB 2.0 section 8.5.2, figure 8-34, and section 8.6.3.
#[test]
fn in_data_that_the_host_does_not_acknowledge_leaves_the_toggle() {
    // A host of raw packets that takes the data and sends no ACK.
    let bench = bench(
        |mut host, _| async move {
            let token = Packet::Token { pid: TokenPid::In, address: ADDRESS, endpoint: 1 };
            host.transceiver().send(&token).await;
            host.transceiver().response_receive().await
        },
        |mut function| async move {
            let (_, endpoint) = function.token().await.expect("no reset");
            let acknowledged = function.r#in(endpoint, InReply::Data(vec![4])).await;
            (acknowledged, function.toggle(endpoint, Direction::In))
        },
    );
    let (data, function) = bench.run();
    assert_eq!(data, Some(Ok(Packet::Data { pid: DataPid::Data0, data: vec![4] })));
    assert_eq!(function, Some((false, DataPid::Data0)));
}

// USB 2.0 section 8.3.2.
#[test]
fn a_function_ignores_tokens_to_other_addresses() {
    let bench = bench(
        |mut host, _| async move {
            let other = host.r#in(&mut Endpoint::new(ADDRESS + 1, 1)).await;
            let ours = host.r#in(&mut endpoint()).await;
            (other, ours)
        },
        |mut function| async move {
            let (_, endpoint) = function.token().await.expect("no reset");
            function.r#in(endpoint, InReply::Data(vec![7])).await
        },
    );
    let (host, acknowledged) = bench.run();
    assert_eq!(host, (Err(Failure::Timeout), Ok(vec![7])));
    assert_eq!(acknowledged, Some(true));
}

// USB 2.0 section 7.1.19.1 and section 8.7.2.
#[test]
fn after_a_timeout_the_next_token_waits_18_bit_times() {
    let bench = bench(
        |mut host, _| async move {
            let first = host.out(&mut Endpoint::new(ADDRESS + 1, 1), &[1]).await;
            let end = host.transceiver().last_end().expect("sent");
            host.sof(1).await;
            (first, end)
        },
        |_| async {},
    );
    let pins = bench.pins;
    let mut sim = bench.sim;
    assert_eq!(sim.run_until(END), Ok(Stop::Deadline));
    let (first, end) = sim.result_take(&bench.host).expect("the host is done");
    assert_eq!(first, Err(Failure::Timeout));
    // The SOF's first K raises D−.
    let rise =
        sim.nets().history(pins.dm).iter().find(|&&(at, level)| at > end && level == Level::High);
    assert_eq!(rise.map(|&(at, _)| at - end), Some(bit(18)));
}

// USB 2.0 section 8.4.6.2: an IN transaction made of raw packets.
#[test]
fn a_host_sends_raw_packets_and_takes_the_responses() {
    let bench = bench(
        |mut host, _| async move {
            let token = Packet::Token { pid: TokenPid::In, address: ADDRESS, endpoint: 1 };
            host.bytes_send(&token.to_bytes()).await;
            let data = host.receive().await;
            host.bytes_send(&Packet::Handshake(HandshakePid::Ack).to_bytes()).await;
            data
        },
        |mut function| async move {
            let (_, endpoint) = function.token().await.expect("no reset");
            function.r#in(endpoint, InReply::Data(vec![4])).await
        },
    );
    let (data, acknowledged) = bench.run();
    assert_eq!(data, Some(Ok(Packet::Data { pid: DataPid::Data0, data: vec![4] })));
    assert_eq!(acknowledged, Some(true));
}

// USB 2.0 section 7.1.19.1 and section 8.7.2.
#[test]
fn after_a_raw_packet_without_a_response_the_next_waits_18_bit_times() {
    let bench = bench(
        |mut host, _| async move {
            let token = Packet::Token { pid: TokenPid::In, address: ADDRESS + 1, endpoint: 1 };
            host.bytes_send(&token.to_bytes()).await;
            let response = host.receive().await;
            let end = host.transceiver().last_end().expect("sent");
            host.bytes_send(&token.to_bytes()).await;
            (response, end)
        },
        |_| async {},
    );
    let pins = bench.pins;
    let mut sim = bench.sim;
    assert_eq!(sim.run_until(END), Ok(Stop::Deadline));
    let (response, end) = sim.result_take(&bench.host).expect("the host is done");
    assert_eq!(response, None);
    // The token's first K raises D−.
    let rise =
        sim.nets().history(pins.dm).iter().find(|&&(at, level)| at > end && level == Level::High);
    assert_eq!(rise.map(|&(at, _)| at - end), Some(bit(18)));
}

/// Run `host` against a function that takes one token, gives `answer` the bus
/// and then listens for a response. Returns what the host
/// returned, and what the function took and heard after.
fn isochronous<H, HF, FF>(
    host: impl FnOnce(Host) -> HF + Send + 'static,
    answer: impl FnOnce(Function) -> FF + Send + 'static,
) -> (H, Option<Vec<u8>>, bool)
where
    H: Send + 'static,
    HF: Future<Output = H> + Send + 'static,
    FF: Future<Output = (Function, Option<Vec<u8>>)> + Send + 'static,
{
    let bench = bench(
        |hosted, _| host(hosted),
        |mut function| async move {
            function.token().await.expect("no reset");
            let (mut function, taken) = answer(function).await;
            let heard = function.transceiver().response_receive().await.is_some();
            (taken, heard)
        },
    );
    let (host, function) = bench.run();
    let (taken, heard) = function.expect("the function is done");
    (host, taken, heard)
}

// USB 2.0 section 8.5.5, figure 8-39: a token and data, without a handshake.
// Section 5.6.3: up to 1023 bytes.
#[test]
fn an_isochronous_out_has_data_of_up_to_1023_bytes_and_no_handshake() {
    let data: Vec<u8> = (0..1023).map(|n| n as u8).collect();
    let expected = data.clone();
    let (sent, taken, _) = isochronous(
        |mut host| async move { host.isochronous_out(&endpoint(), &data).await },
        |mut function| async move {
            let taken = function.isochronous_out().await;
            (function, taken)
        },
    );
    assert_eq!(sent, Ok(()));
    assert_eq!(taken, Some(expected));
}

// USB 2.0 section 8.5.5, figure 8-39.
#[test]
fn an_isochronous_in_has_data_of_up_to_1023_bytes_and_no_handshake() {
    let data: Vec<u8> = (0..1023).map(|n| !n as u8).collect();
    let expected = data.clone();
    let (got, _, heard) = isochronous(
        |mut host| async move { host.isochronous_in(&endpoint()).await },
        |mut function| async move {
            function.isochronous_in(data).await;
            (function, None)
        },
    );
    assert_eq!(got, Ok(expected));
    assert!(!heard, "the host answered the data");
}

// USB 2.0 section 8.5.5, the note: a full-speed host or device sends only
// DATA0.
#[test]
fn isochronous_data_goes_as_data0_whatever_the_toggle() {
    let bench = bench(
        |mut host, _| async move {
            let mut endpoint = endpoint();
            endpoint.toggle = DataPid::Data1;
            host.isochronous_out(&endpoint, &[1]).await.unwrap();
            host.transceiver().send_next(&in_token()).await;
            host.transceiver().response_receive().await
        },
        |mut function| async move {
            function.toggle_set(1, Direction::In, DataPid::Data1);
            function.token().await.expect("no reset");
            let out = function.transceiver().response_receive().await;
            function.token().await.expect("no reset");
            function.isochronous_in(vec![2]).await;
            out
        },
    );
    let (r#in, out) = bench.run();
    assert_eq!(out, Some(Some(Ok(Packet::Data { pid: DataPid::Data0, data: vec![1] }))));
    assert_eq!(r#in, Some(Ok(Packet::Data { pid: DataPid::Data0, data: vec![2] })));
}

fn in_token() -> Packet {
    Packet::Token { pid: TokenPid::In, address: ADDRESS, endpoint: 1 }
}

// USB 2.0 section 8.5.5, the note: they accept either DATA0 or DATA1.
#[test]
fn isochronous_data_is_taken_as_data1_too() {
    let data1 = |data: Vec<u8>| Packet::Data { pid: DataPid::Data1, data };
    let bench = bench(
        move |mut host, _| async move {
            let out = Packet::Token { pid: TokenPid::Out, address: ADDRESS, endpoint: 1 };
            host.transceiver().send_next(&out).await;
            host.transceiver().send_next(&data1(vec![1])).await;
            host.isochronous_in(&endpoint()).await
        },
        move |mut function| async move {
            function.token().await.expect("no reset");
            let out = function.isochronous_out().await;
            function.token().await.expect("no reset");
            function.transceiver().send_next(&data1(vec![2])).await;
            out
        },
    );
    assert_eq!(bench.run(), (Ok(vec![2]), Some(Some(vec![1]))));
}

// USB 2.0 section 8.5.5.
#[test]
fn a_handshake_in_an_isochronous_transaction_is_a_finding() {
    let by = "USB, a response that the transaction does not allow";
    let out = bench(
        |mut host, _| async move { host.isochronous_out(&endpoint(), &[1]).await },
        |mut function| async move {
            function.token().await.expect("no reset");
            function.out(1, OutReply::Accept).await;
        },
    );
    assert_eq!(out.finding(), (FindingKind::Protocol, by));
    let r#in = bench(
        |mut host, _| async move { host.isochronous_in(&endpoint()).await },
        |mut function| async move {
            function.token().await.expect("no reset");
            function.r#in(1, InReply::Nak).await;
        },
    );
    assert_eq!(r#in.finding(), (FindingKind::Protocol, by));
}

// USB 2.0 section 8.4.6.4.
#[test]
fn a_nak_in_answer_to_a_setup_is_a_finding() {
    let bench = bench(
        |mut host, _| async move { host.setup(&mut endpoint(), REQUEST).await },
        |mut function| async move {
            function.token().await.expect("no reset");
            function.transceiver().response_receive().await;
            function.transceiver().send_next(&Packet::Handshake(HandshakePid::Nak)).await;
        },
    );
    assert_eq!(
        bench.finding(),
        (FindingKind::Protocol, "USB, a NAK or STALL in answer to a SETUP")
    );
}

// USB 2.0 section 8.4.6.1, table 8-4.
#[test]
fn an_ack_in_answer_to_an_in_is_a_finding() {
    let bench = bench(
        |mut host, _| async move { host.r#in(&mut endpoint()).await },
        |mut function| async move {
            function.token().await.expect("no reset");
            function.transceiver().send_next(&Packet::Handshake(HandshakePid::Ack)).await;
        },
    );
    let by = "USB, a response that the transaction does not allow";
    assert_eq!(bench.finding(), (FindingKind::Protocol, by));
}

// USB 2.0 section 8.5.3.
#[test]
fn setup_data_that_is_not_data0_is_a_finding() {
    let bench = bench(
        |mut host, _| async move {
            let token = Packet::Token { pid: TokenPid::Setup, address: ADDRESS, endpoint: 0 };
            host.transceiver().send(&token).await;
            let data = Packet::Data { pid: DataPid::Data1, data: REQUEST.to_vec() };
            host.transceiver().send_next(&data).await;
        },
        |mut function| async move {
            let (_, endpoint) = function.token().await.expect("no reset");
            function.setup(endpoint).await
        },
    );
    assert_eq!(bench.finding(), (FindingKind::Protocol, "USB, SETUP data that is not DATA0"));
}

// USB 2.0 section 9.3.
#[test]
fn setup_data_that_is_not_eight_bytes_is_a_finding() {
    let bench = bench(
        |mut host, _| async move {
            let token = Packet::Token { pid: TokenPid::Setup, address: ADDRESS, endpoint: 0 };
            host.transceiver().send(&token).await;
            let data = Packet::Data { pid: DataPid::Data0, data: REQUEST[..7].to_vec() };
            host.transceiver().send_next(&data).await;
        },
        |mut function| async move {
            let (_, endpoint) = function.token().await.expect("no reset");
            function.setup(endpoint).await
        },
    );
    let by = "USB, SETUP data that is not eight bytes";
    assert_eq!(bench.finding(), (FindingKind::Protocol, by));
}

// USB 2.0 section 8.4.5.
#[test]
fn a_nak_from_the_host_is_a_finding() {
    let bench = bench(
        |mut host, _| async move {
            let token = Packet::Token { pid: TokenPid::In, address: ADDRESS, endpoint: 1 };
            host.transceiver().send(&token).await;
            host.transceiver().response_receive().await;
            host.transceiver().send_next(&Packet::Handshake(HandshakePid::Nak)).await;
        },
        |mut function| async move {
            let (_, endpoint) = function.token().await.expect("no reset");
            function.r#in(endpoint, InReply::Data(vec![1])).await
        },
    );
    let by = "USB, a handshake from the host other than ACK";
    assert_eq!(bench.finding(), (FindingKind::Protocol, by));
}

// USB 2.0 section 9.1.1.3.
#[test]
fn a_function_answers_nothing_until_it_is_reset() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let (u1, u2) = (sim.component_add("U1", None), sim.component_add("U2", None));
    sim.rails_set(u1, rails);
    sim.rails_set(u2, rails);
    let mut host = Host::new(&mut sim.build(u1), pins, "a USB host");
    let host = sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        let before = host.r#in(&mut Endpoint::new(0, 1)).await;
        host.reset().await;
        let after = host.r#in(&mut Endpoint::new(0, 1)).await;
        (before, after)
    });
    let mut function = Function::new(&mut sim.build(u2), pins, "a USB function");
    let function = sim.build(bench).spawn(move |_| async move {
        let reset = function.token().await;
        let (_, endpoint) = function.token().await.expect("no reset");
        function.r#in(endpoint, InReply::Data(vec![5])).await;
        reset
    });
    assert_eq!(sim.run_until(END), Ok(Stop::Deadline));
    let host = sim.result_take(&host).expect("the host is done");
    assert_eq!(host, (Err(Failure::Timeout), Ok(vec![5])));
    assert_eq!(sim.result_take(&function), Some(Err(Reset)));
}

// USB 2.0 section 9.1.1.4.
#[test]
fn a_reset_takes_a_function_back_to_the_default_address() {
    let bench = bench(
        |mut host, _| async move { host.reset().await },
        |mut function| async move {
            let reset = function.token().await;
            (reset, function.address())
        },
    );
    let ((), function) = bench.run();
    assert_eq!(function, Some((Err(Reset), 0)));
}

// USB 2.0 section 7.1.7.5, table 7-13.
#[test]
fn a_host_resets_the_bus_for_50_ms() {
    let bench = bench(|_, _| async {}, |_| async {});
    let pins = bench.pins;
    let mut sim = bench.sim;
    assert_eq!(sim.run_until(END), Ok(Stop::Deadline));
    let history = sim.nets().history(pins.dp);
    let fell = history.iter().find(|&&(_, level)| level == Level::Low).expect("reset");
    let rose = history.iter().find(|&&(at, level)| at > fell.0 && level == Level::High);
    assert_eq!(fell.0, START);
    assert_eq!(rose.map(|&(at, _)| at - fell.0), Some(Time::from_ms(50)));
}

// USB 2.0 section 7.1.18.1: a reset waits the inter-packet delay after
// the last packet, as the function drives its EOP's J for a bit time after
// the end of its SE0.
#[test]
fn a_reset_right_after_a_transaction_waits_two_bit_times() {
    let bench = bench(
        |mut host, _| async move {
            let result = host.out(&mut endpoint(), &[1]).await;
            let end = host.transceiver().last_end().expect("a handshake");
            host.reset().await;
            (result, end)
        },
        |mut function| async move {
            let (_, endpoint) = function.token().await.expect("no reset");
            function.out(endpoint, OutReply::Accept).await;
            function.token().await
        },
    );
    let pins = bench.pins;
    let mut sim = bench.sim;
    assert_eq!(sim.run_until(END), Ok(Stop::Deadline));
    let (result, end) = sim.result_take(&bench.host).expect("the host is done");
    assert_eq!(result, Ok(()));
    assert_eq!(sim.result_take(&bench.function), Some(Err(Reset)));
    let history = sim.nets().history(pins.dp);
    let fell = history.iter().find(|&&(at, level)| at > end && level == Level::Low);
    assert_eq!(fell.map(|&(at, _)| at), Some(end + bit(2)));
}
