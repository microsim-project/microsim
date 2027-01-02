//! Tests of transactions at high speed.

use super::*;
use crate::usb::packet::HIGH_SPEED_MAX_DATA;
use crate::usb::{Connection, Speed};

/// A bench as [`bench`] makes, on a bus with both pull-downs of a host, whose
/// ends are capable of high speed or not.
fn capable<H, F, HF, FF>(
    [is_host, is_function]: [bool; 2],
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
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let pins = Pins { dp: sim.net_add("D+"), dm: sim.net_add("D-") };
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let pulls = Electrical { pull_up: 1_500.0, pull_down: 15_000.0, ..Electrical::PLACEHOLDER };
    let mut builder = sim.build(bench);
    let pull_up = builder.driver_add(pins.dp, pulls);
    builder.drive(pull_up, Drive::PullUp);
    for net in [pins.dp, pins.dm] {
        let pull_down = builder.driver_add(net, pulls);
        builder.drive(pull_down, Drive::PullDown);
    }
    let mut end = |name, by, is_capable: bool, pull_up| {
        let id = sim.component_add(name, None);
        sim.rails_set(id, rails);
        let mut builder = sim.build(id);
        let connection = Connection::new(&mut builder, pins, by);
        let connection = match is_capable {
            true => connection.with_high_speed(&mut builder, pull_up),
            false => connection,
        };
        (builder.cx(), connection)
    };
    let (host_cx, host_end) = end("U1", "a USB host", is_host, None);
    let (function_cx, function_end) = end("U2", "a USB function", is_function, Some(pull_up));
    let mut hosted = Host::connect(host_cx, host_end);
    let host = sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        hosted.reset().await;
        cx.delay(Time::from_us(1)).await;
        host(hosted, cx).await
    });
    let mut functioned = Function::connect(function_cx, function_end);
    let function = sim.build(bench).spawn(move |_| async move {
        assert_eq!(functioned.token().await, Err(Reset));
        functioned.address_set(ADDRESS);
        function(functioned).await
    });
    Bench { sim, pins, host, function }
}

/// A bench at high speed.
fn fast<H, F, HF, FF>(
    host: impl FnOnce(Host, TaskCx) -> HF + Send + 'static,
    function: impl FnOnce(Function) -> FF + Send + 'static,
) -> Bench<H, F>
where
    H: Send + 'static,
    F: Send + 'static,
    HF: Future<Output = H> + Send + 'static,
    FF: Future<Output = F> + Send + 'static,
{
    capable([true; 2], host, function)
}

fn high_bit(bits: u64) -> Time {
    Speed::High.bits(bits)
}

/// Answer tokens to endpoint 1 with each of `replies`, a PING as the OUT that
/// would follow. Returns the tokens and what was taken.
async fn answer(
    mut function: Function,
    replies: Vec<OutReply>,
) -> Vec<(TokenPid, Option<Vec<u8>>)> {
    let mut taken = Vec::new();
    for reply in replies {
        let (pid, endpoint) = function.token().await.expect("no reset");
        let data = match pid {
            TokenPid::Ping => {
                function.ping(reply).await;
                None
            }
            _ => function.out(endpoint, reply).await,
        };
        taken.push((pid, data));
    }
    taken
}

/// Run OUTs of one byte, its number, to `endpoint`, and give their results,
/// the toggle after them, and the tokens and data that a function that answers
/// with `replies` took.
#[expect(clippy::type_complexity, reason = "the tests take it apart at once")]
fn outs(
    endpoint: Endpoint,
    count: u8,
    replies: Vec<OutReply>,
) -> (Vec<Result<(), Failure>>, DataPid, Vec<(TokenPid, Option<Vec<u8>>)>) {
    let bench = fast(
        move |mut host, _| async move {
            let mut endpoint = endpoint;
            let mut results = Vec::new();
            for n in 0..count {
                results.push(host.out(&mut endpoint, &[n]).await);
            }
            (results, endpoint.toggle)
        },
        |function| answer(function, replies),
    );
    let ((results, toggle), taken) = bench.run();
    (results, toggle, taken.expect("the function had all its tokens"))
}

// Section 5.8.3: bulk endpoints at high speed have packets of 512 bytes.
// Section 7.1.7.5 for the reset, which both ends leave at high speed.
#[test]
fn bulk_data_of_512_bytes_goes_both_ways_after_a_reset_to_high_speed() {
    let data: Vec<u8> = (0..512).map(|n| (n % 251) as u8).collect();
    let sent = data.clone();
    let bench = fast(
        |mut host, _| async move {
            assert_eq!(host.transceiver().speed(), Speed::High);
            let mut out = Endpoint { max_packet: 512, ..endpoint() };
            let mut back = out;
            host.sof(1).await;
            host.out(&mut out, &sent).await.unwrap();
            let data = host.r#in(&mut back).await;
            (data, out.toggle, back.toggle)
        },
        |mut function| async move {
            let (_, endpoint) = function.token().await.expect("no reset");
            let data = function.out(endpoint, OutReply::Accept).await.expect("no error");
            let (_, endpoint) = function.token().await.expect("no reset");
            function.r#in(endpoint, InReply::Data(data)).await
        },
    );
    let (host, acknowledged) = bench.run();
    assert_eq!(host, (Ok(data), DataPid::Data1, DataPid::Data1));
    assert_eq!(acknowledged, Some(true));
}

// Section 7.1.7.5: a bus is at high speed only if both ends are capable of it.
#[test]
fn transactions_are_at_full_speed_if_one_end_is_not_capable_of_high_speed() {
    for ends in [[true, false], [false, true]] {
        let bench = capable(
            ends,
            |mut host, _| async move {
                let taken = host.out(&mut endpoint(), &[1, 2, 3]).await;
                (host.transceiver().speed(), taken)
            },
            |mut function| async move {
                let (_, endpoint) = function.token().await.expect("no reset");
                function.out(endpoint, OutReply::Accept).await
            },
        );
        assert_eq!(bench.run(), ((Speed::Full, Ok(())), Some(Some(vec![1, 2, 3]))));
    }
}

// Section 8.5.1: "If the endpoint instead responds to the OUT/DATA transaction
// with a NYET handshake, this means that the endpoint accepted the data but
// does not have room for another wMaxPacketSize data payload. The host
// controller must return to using a PING token until the endpoint indicates it
// has space."
#[test]
fn after_a_nyet_the_host_pings_until_the_endpoint_has_room() {
    use OutReply::{Accept, Last, Nak};
    let (results, toggle, taken) = outs(endpoint(), 4, vec![Last, Nak, Accept, Accept, Accept]);
    assert_eq!(results, [Ok(()), Err(Failure::Nak), Ok(()), Ok(())]);
    assert_eq!(toggle, DataPid::Data1);
    let expected = [
        (TokenPid::Out, Some(vec![0])),
        (TokenPid::Ping, None),
        (TokenPid::Ping, None),
        (TokenPid::Out, Some(vec![2])),
        (TokenPid::Out, Some(vec![3])),
    ];
    assert_eq!(taken, expected);
}

// Section 8.5.1.1: after a NAK "the host controller must return to using a PING
// token until the endpoint indicates it has space".
#[test]
fn after_a_nak_the_host_pings() {
    use OutReply::{Accept, Nak};
    let (results, toggle, taken) = outs(endpoint(), 2, vec![Nak, Accept, Accept]);
    assert_eq!(results, [Err(Failure::Nak), Ok(())]);
    assert_eq!(toggle, DataPid::Data1);
    let pids: Vec<TokenPid> = taken.iter().map(|&(pid, _)| pid).collect();
    assert_eq!(pids, [TokenPid::Out, TokenPid::Ping, TokenPid::Out]);
}

// Section 8.5.1.1: "If a timeout occurs after the data phase, the host must
// return to using a PING token. Note that a transition back to the PING state
// does not affect the data toggle state".
#[test]
fn after_a_timeout_the_host_pings_with_the_same_toggle() {
    let bench = fast(
        |mut host, _| async move {
            let mut endpoint = endpoint();
            let first = host.out(&mut endpoint, &[1]).await;
            (first, endpoint.toggle, host.out(&mut endpoint, &[1]).await)
        },
        |mut function| async move {
            // One that misses the first data.
            function.token().await.expect("no reset");
            answer(function, vec![OutReply::Accept; 2]).await
        },
    );
    let (host, taken) = bench.run();
    assert_eq!(host, (Err(Failure::Timeout), DataPid::Data0, Ok(())));
    assert_eq!(taken, Some(vec![(TokenPid::Ping, None), (TokenPid::Out, Some(vec![1]))]));
}

// Section 8.4.5: a STALL is an answer to a PING too.
#[test]
fn a_halted_endpoint_answers_a_ping_with_stall() {
    use OutReply::{Nak, Stall};
    let (results, _, taken) = outs(endpoint(), 2, vec![Nak, Stall]);
    assert_eq!(results, [Err(Failure::Nak), Err(Failure::Stall)]);
    assert_eq!(taken[1], (TokenPid::Ping, None));
}

// Section 8.5.1: the PING protocol is for "Bulk OUT and Control endpoints".
#[test]
fn an_interrupt_endpoint_has_no_ping() {
    use OutReply::{Accept, Nak};
    let interrupt = Endpoint { is_interrupt: true, ..endpoint() };
    let (results, _, taken) = outs(interrupt, 2, vec![Nak, Accept]);
    assert_eq!(results, [Err(Failure::Nak), Ok(())]);
    assert_eq!(taken, [(TokenPid::Out, None), (TokenPid::Out, Some(vec![1]))]);
}

// Section 8.5.1, figure 8-29: data with the wrong toggle is dropped, and the
// handshake says whether there is room.
#[test]
fn repeated_out_data_has_nyet_as_its_answer_if_there_is_no_room() {
    for (reply, needs_ping) in
        [(OutReply::Nak, true), (OutReply::Last, true), (OutReply::Accept, false)]
    {
        let bench = fast(
            |mut host, _| async move {
                let mut endpoint = Endpoint { toggle: DataPid::Data1, ..endpoint() };
                let result = host.out(&mut endpoint, &[1]).await;
                (result, endpoint.toggle, endpoint.needs_ping)
            },
            move |function| answer(function, vec![reply]),
        );
        let (host, taken) = bench.run();
        assert_eq!(host, (Ok(()), DataPid::Data0, needs_ping));
        assert_eq!(taken, Some(vec![(TokenPid::Out, None)]));
    }
}

/// Send `data` to an isochronous endpoint of three transactions of up to 1024
/// bytes, and return the packets that the function took.
fn isochronous_out(data: Vec<u8>) -> Vec<(DataPid, usize)> {
    let count = data.len().div_ceil(HIGH_SPEED_MAX_DATA).max(1);
    let bench = fast(
        move |mut host, _| async move {
            let endpoint = Endpoint { max_packet: 1024, transactions: 3, ..endpoint() };
            host.isochronous_out(&endpoint, &data).await
        },
        move |mut function| async move {
            let mut parts = Vec::new();
            for _ in 0..count {
                function.token().await.expect("no reset");
                let (pid, data) = function.isochronous_out_part().await.expect("no error");
                parts.push((pid, data.len()));
            }
            parts
        },
    );
    let (host, parts) = bench.run();
    assert_eq!(host, Ok(()));
    parts.expect("the function had all its tokens")
}

// Section 5.9.2, figure 5-12.
#[test]
fn the_pids_of_isochronous_out_data_say_which_is_the_last_of_how_many() {
    assert_eq!(isochronous_out(vec![1; 1024]), [(DataPid::Data0, 1024)]);
    let two = [(DataPid::MData, 1024), (DataPid::Data1, 1)];
    assert_eq!(isochronous_out(vec![2; 1025]), two);
    let three = [(DataPid::MData, 1024), (DataPid::MData, 1024), (DataPid::Data2, 1024)];
    assert_eq!(isochronous_out(vec![3; 3072]), three);
}

/// A bench whose function answers isochronous INs with parts of a microframe,
/// each of one byte and with how many follow it, for a host whose endpoint has
/// `transactions`.
fn isochronous_in(transactions: u8, parts: &'static [u8]) -> Bench<Result<Vec<u8>, Failure>, ()> {
    fast(
        move |mut host, _| async move {
            host.isochronous_in(&Endpoint { transactions, ..endpoint() }).await
        },
        move |mut function| async move {
            for &more in parts {
                function.token().await.expect("no reset");
                function.isochronous_in_part(vec![more], more).await;
            }
        },
    )
}

// Section 5.9.2, figure 5-11: "When the host receives a DATA0 data packet from
// the endpoint, it must not issue any further transactions to the endpoint for
// that microframe."
#[test]
fn the_first_pid_of_isochronous_in_data_says_how_many_transactions_there_are() {
    for parts in [&[0][..], &[1, 0], &[2, 1, 0]] {
        assert_eq!(isochronous_in(3, parts).run(), (Ok(parts.to_vec()), Some(())));
    }
}

// Section 5.9.2: "The host knows the maximum number of allowed transactions per
// microframe for the IN endpoint."
#[test]
fn isochronous_in_data_with_pids_out_of_sequence_is_a_finding() {
    let many = "USB, more isochronous transactions in a microframe than the endpoint has";
    assert_eq!(isochronous_in(1, &[1]).finding(), (FindingKind::Protocol, many));
    assert_eq!(isochronous_in(2, &[2]).finding(), (FindingKind::Protocol, many));
    let sequence = "USB, the sequence of isochronous data PIDs in a microframe";
    assert_eq!(isochronous_in(3, &[2, 0]).finding(), (FindingKind::Protocol, sequence));
}

// Section 7.1.19.2: a host "must not timeout the transaction if the
// inter-packet delay is less than 736 bit times, and it must timeout the
// transaction if no signaling is seen within 816 bit times".
#[test]
fn after_a_timeout_at_high_speed_the_next_token_waits_736_bit_times() {
    let bench = fast(
        |mut host, _| async move {
            let first = host.r#in(&mut Endpoint::new(ADDRESS + 1, 1)).await;
            let end = host.transceiver().last_end().expect("sent");
            host.sof(1).await;
            (first, end, host.transceiver().last_end().expect("sent"))
        },
        |_| async {},
    );
    let (first, end, next) = bench.run().0;
    assert_eq!(first, Err(Failure::Timeout));
    // A start-of-frame packet has 32 bits of SYNC, 24 of the packet and 40 of
    // its EOP.
    assert_eq!(next - end, high_bit(736 + 32 + 24 + 40));
}

// Section 7.1.7.7: a device that was at high speed is at it again at the end of
// a resume.
#[test]
fn transactions_go_on_after_a_suspend_at_high_speed() {
    let bench = fast(
        |mut host, cx| async move {
            let mut endpoint = endpoint();
            host.out(&mut endpoint, &[1]).await.unwrap();
            // The host suspends the bus by sending nothing.
            let suspended = host.transceiver().next_event();
            let suspended = cx.within(Time::from_ms(5), suspended).await;
            assert_eq!(suspended, Some(crate::usb::Event::Suspend));
            host.resume().await;
            host.out(&mut endpoint, &[2]).await
        },
        |function| answer(function, vec![OutReply::Accept; 2]),
    );
    let (host, taken) = bench.run();
    assert_eq!(host, Ok(()));
    assert_eq!(taken.unwrap()[1], (TokenPid::Out, Some(vec![2])));
}
