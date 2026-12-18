//! Tests of bulk and interrupt transfers against a function whose
//! endpoint 1 does as a script says. They cite the USB 2.0 specification
//! of 27 April 2000.

use std::collections::VecDeque;

use microsim_core::ComponentId;
use microsim_core::sim::{Sim, State, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_logic::usb::Pins;
use microsim_logic::usb::packet::{DataPid, TokenPid};
use microsim_logic::usb::transaction::{
    Direction, Endpoint, Failure, Function, InReply, OutReply, Reset,
};

use super::TransferError;
use crate::usb::Host;
use crate::usb::tests::{ADDRESS, bench, finish};

/// How endpoint 1 answers each token in turn: `None` leaves a token
/// unanswered. Once a list runs out, INs are NAKed and OUTs taken.
#[derive(Clone, Default)]
struct Script {
    ins: VecDeque<Option<InReply>>,
    outs: VecDeque<Option<OutReply>>,
}

/// What the function saw: each token to endpoint 1 and when it ended, the
/// data it took, and each request on endpoint 0.
#[derive(Default)]
struct Seen {
    tokens: Vec<(Time, TokenPid)>,
    taken: Vec<Vec<u8>>,
    requests: Vec<[u8; 8]>,
}

/// A function at [`ADDRESS`] whose endpoint 1 answers as `script` says,
/// and whose endpoint 0 takes requests without data, clearing the halt of
/// endpoint 1 on CLEAR_FEATURE(ENDPOINT_HALT).
fn function(sim: &mut Sim, bench: ComponentId, pins: Pins, mut script: Script) -> State<Seen> {
    let mut bench = sim.build(bench);
    let mut function = Function::new(&mut bench, pins, "a USB function");
    let seen = bench.state(Seen::default());
    let mut record = seen.clone();
    bench.spawn(move |cx| async move {
        assert_eq!(function.token().await, Err(Reset));
        function.set_address(ADDRESS);
        let mut request = [0; 8];
        loop {
            let Ok((pid, endpoint)) = function.token().await else {
                panic!("a second reset");
            };
            let now = cx.now();
            match (pid, endpoint) {
                (TokenPid::Setup, 0) => {
                    if let Some(taken) = function.setup(0).await {
                        request = taken.try_into().expect("eight bytes");
                        record.with(|seen| seen.requests.push(request));
                    }
                }
                (TokenPid::In, 0) => {
                    if function.r#in(0, InReply::Data(Vec::new())).await
                        && request[..4] == [0x02, 0x01, 0x00, 0x00]
                    {
                        let direction =
                            if request[4] & 0x80 != 0 { Direction::In } else { Direction::Out };
                        function.set_toggle(request[4] & 0x0f, direction, DataPid::Data0);
                    }
                }
                (TokenPid::Out, 0) => {
                    function.out(0, OutReply::Accept).await;
                }
                (pid, 1) => {
                    record.with(|seen| seen.tokens.push((now, pid)));
                    if pid == TokenPid::In {
                        if let Some(reply) = script.ins.pop_front().unwrap_or(Some(InReply::Nak)) {
                            function.r#in(1, reply).await;
                        }
                    } else if let Some(reply) =
                        script.outs.pop_front().unwrap_or(Some(OutReply::Accept))
                        && let Some(data) = function.out(1, reply).await
                    {
                        record.with(|seen| seen.taken.push(data));
                    }
                }
                other => panic!("a token {other:?}"),
            }
        }
    });
    seen
}

/// Endpoint 1 of the function, with a maximum packet size of 64.
fn endpoint() -> Endpoint {
    Endpoint::new(ADDRESS, 1)
}

/// When the runs of most tests end: long after the reset recovery.
const END: Time = Time::from_ms(80);

/// Run `test` with the host, once it has reset the bus, against `script`
/// until `end`. Returns what `test` returned and what the function saw.
fn run<T, F>(script: Script, end: Time, test: impl FnOnce(Host) -> F + Send + 'static) -> (T, Seen)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let (mut sim, pins, bench, task) = bench(move |mut host, _| async move {
        host.reset().await;
        test(host).await
    });
    let seen = function(&mut sim, bench, pins, script);
    let result = finish(&mut sim, &task, end);
    (result, sim.with_state(&seen, std::mem::take))
}

/// Data packets of `lengths` bytes, then a NAK for any further IN.
fn packets(lengths: &[u8]) -> Script {
    let data = lengths.iter().map(|&length| Some(InReply::Data((1..=length).collect())));
    Script { ins: data.collect(), ..Script::default() }
}

fn pids(seen: &Seen) -> Vec<TokenPid> {
    seen.tokens.iter().map(|&(_, pid)| pid).collect()
}

// USB 2.0 section 5.3.2: a short packet ends a transfer.
#[test]
fn a_bulk_in_transfer_ends_on_a_short_packet() {
    let (data, seen) = run(packets(&[64, 64, 10]), END, |mut host| async move {
        host.bulk_in(&mut endpoint(), 512).await.map(|data| data.len())
    });
    assert_eq!(data, Ok(138));
    assert_eq!(pids(&seen), [TokenPid::In; 3]);
}

// USB 2.0 section 5.3.2: a transfer ends once it has the data asked for.
#[test]
fn a_bulk_in_transfer_ends_once_it_has_the_length_asked_for() {
    let (data, seen) = run(packets(&[64, 64, 64]), END, |mut host| async move {
        host.bulk_in(&mut endpoint(), 128).await.map(|data| data.len())
    });
    assert_eq!(data, Ok(128));
    assert_eq!(pids(&seen), [TokenPid::In; 2]);
}

// A packet that brings the data past the length asked for overflows it.
#[test]
fn a_bulk_in_transfer_that_gets_more_than_its_length_overflows() {
    let (data, _) = run(packets(&[64, 64]), END, |mut host| async move {
        host.bulk_in(&mut endpoint(), 100).await.map_err(|error| match error {
            TransferError::Overflow(data) => data.len(),
            other => panic!("{other:?}"),
        })
    });
    assert_eq!(data, Err(128));
}

// USB 2.0 sections 4.4 and 5.8.4: a NAKed bulk transaction is retried as
// soon as there is bus time.
#[test]
fn a_nakked_bulk_transaction_is_retried_at_once() {
    let mut script = Script { ins: vec![Some(InReply::Nak); 5].into(), ..Script::default() };
    script.ins.push_back(Some(InReply::Data(vec![7])));
    let (data, seen) =
        run(script, END, |mut host| async move { host.bulk_in(&mut endpoint(), 64).await });
    assert_eq!(data, Ok(vec![7]));
    assert_eq!(seen.tokens.len(), 6);
    let span = seen.tokens[5].0 - seen.tokens[0].0;
    assert!(span < Time::from_us(30), "six INs over {span}");
}

// USB 2.0 sections 5.8.3 and 8.6: a bulk OUT transfer goes in packets of
// the maximum size, with the toggles alternating.
#[test]
fn a_bulk_out_transfer_goes_in_packets_of_the_maximum_size() {
    let data: Vec<u8> = (0..150).collect();
    let sent = data.clone();
    let ((result, toggle), seen) = run(Script::default(), END, |mut host| async move {
        let mut endpoint = endpoint();
        let result = host.bulk_out(&mut endpoint, &sent).await;
        (result, endpoint.toggle)
    });
    assert_eq!(result, Ok(()));
    assert_eq!(seen.taken, [data[..64].to_vec(), data[64..128].to_vec(), data[128..].to_vec()]);
    assert_eq!(toggle, DataPid::Data1);
}

// USB 2.0 section 5.8.3: a transfer of no data is one zero-length packet.
#[test]
fn a_bulk_out_transfer_of_no_data_is_one_zero_length_packet() {
    let (result, seen) =
        run(
            Script::default(),
            END,
            |mut host| async move { host.bulk_out(&mut endpoint(), &[]).await },
        );
    assert_eq!(result, Ok(()));
    assert_eq!(seen.taken, [Vec::<u8>::new()]);
}

// USB 2.0 section 5.8.5: a STALL ends a bulk transfer.
#[test]
fn a_stall_ends_a_bulk_transfer() {
    let script = Script { outs: vec![Some(OutReply::Stall)].into(), ..Script::default() };
    let (result, seen) =
        run(script, END, |mut host| async move { host.bulk_out(&mut endpoint(), &[1; 100]).await });
    assert_eq!(result, Err(TransferError::Stall));
    assert_eq!(pids(&seen), [TokenPid::Out]);
}

// USB 2.0 section 5.3.2.
#[test]
fn three_errors_on_a_packet_end_a_bulk_transfer() {
    let script = Script { ins: vec![None; 3].into(), ..Script::default() };
    let (result, seen) =
        run(script, END, |mut host| async move { host.bulk_in(&mut endpoint(), 64).await });
    assert_eq!(result, Err(TransferError::Errors(Failure::Timeout)));
    assert_eq!(pids(&seen), [TokenPid::In; 3]);
}

// USB 2.0 sections 5.8.5, 9.4.1 and 9.4.5: clearing the halt of an
// endpoint starts its toggle again at DATA0, on both sides.
#[test]
fn clearing_a_halt_starts_the_toggle_again_at_data0() {
    let outs = vec![Some(OutReply::Accept), Some(OutReply::Stall)];
    let script = Script { outs: outs.into(), ..Script::default() };
    let ((stalled, toggle, again), seen) = run(script, END, |mut host| async move {
        let mut endpoint = endpoint();
        let stalled = host.bulk_out(&mut endpoint, &[1; 100]).await;
        let mut control = Endpoint::new(ADDRESS, 0);
        host.clear_halt(&mut control, &mut endpoint, Direction::Out).await.expect("cleared");
        let toggle = endpoint.toggle;
        let again = host.bulk_out(&mut endpoint, &[2]).await;
        (stalled, toggle, again)
    });
    assert_eq!(stalled, Err(TransferError::Stall));
    assert_eq!(seen.requests, [[0x02, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00]]);
    assert_eq!((toggle, again), (DataPid::Data0, Ok(())));
    // The function took the DATA0 packet after the halt as new data.
    assert_eq!(seen.taken, [vec![1; 64], vec![2]]);
}

/// The start of the frame after the reset recovery, in which the
/// interrupt tests ask for a transfer.
const ASKED: Time = Time::from_us(61_001);

// USB 2.0 section 5.7.4: the host polls an interrupt endpoint once a
// period, starting in the frame after the transfer is asked for.
#[test]
fn an_interrupt_endpoint_is_polled_once_a_period() {
    let mut script = Script { ins: vec![Some(InReply::Nak); 3].into(), ..Script::default() };
    script.ins.push_back(Some(InReply::Data(vec![9])));
    let (data, seen) = run(script, END, |mut host| async move {
        host.cx.until(ASKED + Time::from_us(100)).await;
        host.interrupt_in(&mut endpoint(), 4).await
    });
    assert_eq!(data, Ok(vec![9]));
    let times: Vec<Time> = seen.tokens.iter().map(|&(at, _)| at).collect();
    assert_eq!(times.len(), 4);
    // Each IN follows the start-of-frame packet of its frame closely.
    for (index, &at) in (0..).zip(&times) {
        let frame = ASKED + Time::from_ms(1 + 4 * index);
        assert!(at > frame && at < frame + Time::from_us(10), "an IN at {at}");
    }
}

// USB 2.0 section 5.7.4: a NAKed interrupt OUT waits for the next period.
#[test]
fn a_nakked_interrupt_out_waits_for_the_next_period() {
    let script = Script { outs: vec![Some(OutReply::Nak)].into(), ..Script::default() };
    let (result, seen) = run(script, END, |mut host| async move {
        host.cx.until(ASKED + Time::from_us(100)).await;
        host.interrupt_out(&mut endpoint(), 2, &[3]).await
    });
    assert_eq!(result, Ok(()));
    assert_eq!(seen.taken, [vec![3]]);
    let [(first, _), (second, _)] = seen.tokens[..] else {
        panic!("tokens {:?}", seen.tokens.len());
    };
    let apart = second - first;
    assert!(apart > Time::from_us(1999) && apart < Time::from_us(2001), "{apart} apart");
}

// USB 2.0 sections 5.7.3 and 5.8.3: an endpoint sends at most its maximum
// packet size.
#[test]
fn a_packet_longer_than_the_maximum_packet_size_is_a_finding() {
    let (mut sim, pins, bench, _) = bench(|mut host, _| async move {
        host.reset().await;
        let mut endpoint = Endpoint { max_packet: 8, ..endpoint() };
        host.bulk_in(&mut endpoint, 64).await
    });
    function(&mut sim, bench, pins, packets(&[16]));
    match sim.run_until(END) {
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::Protocol, by, .. },
            ..
        }) => {
            assert_eq!(by, "USB, a data packet longer than the endpoint's maximum packet size");
        }
        other => panic!("no finding but {other:?}"),
    }
}
