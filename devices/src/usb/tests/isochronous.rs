//! Tests of isochronous transactions of the host. They cite the USB 2.0
//! specification of 27 April 2000.

use microsim_proto::usb::packet::TokenPid;
use microsim_proto::usb::transaction::Function;

use super::*;

/// The maximum packet size of the endpoints here.
const SIZE: usize = 192;

fn endpoint(number: u8) -> Endpoint {
    Endpoint { max_packet: SIZE, ..Endpoint::new(ADDRESS, number) }
}

/// The endpoint of a token, when it ended and what it brought.
type Token = (u8, Time, Option<Vec<u8>>);

/// A function that answers `count` isochronous tokens: each OUT by taking its
/// data, and each IN with `data`.
fn isochronous(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    count: usize,
    data: Vec<u8>,
) -> Task<Vec<Token>> {
    let mut bench = sim.build(bench);
    let mut function = Function::new(&mut bench, pins, "a USB function");
    bench.spawn(move |cx| async move {
        assert_eq!(function.token().await, Err(Reset));
        function.set_address(ADDRESS);
        let mut tokens = Vec::new();
        while tokens.len() < count {
            let (pid, endpoint) = function.token().await.expect("no second reset");
            let at = cx.now();
            let taken = if pid == TokenPid::In {
                function.isochronous_in(data.clone()).await;
                None
            } else {
                function.isochronous_out().await
            };
            tokens.push((endpoint, at, taken));
        }
        tokens
    })
}

/// The number of the frame, from the end of the reset, that `at` is in.
fn frame_of(at: Time) -> u64 {
    (at - RESET_END).as_ps() / Time::from_ms(1).as_ps()
}

// USB 2.0 section 5.6.4: at most one transaction in a frame for an endpoint,
// and for a period of one frame, one in each.
#[test]
fn isochronous_transactions_go_out_one_in_each_frame() {
    let (mut sim, pins, bench, task) = bench(|mut host, _| async move {
        host.reset().await;
        for n in 0..4 {
            host.isochronous_out(&endpoint(1), &[n; SIZE]).await.unwrap();
        }
    });
    let function = isochronous(&mut sim, bench, pins, 4, Vec::new());
    finish(&mut sim, &task, Time::from_ms(70));
    let tokens = finish(&mut sim, &function, Time::from_ms(70));
    let taken: Vec<_> = tokens.iter().map(|(_, _, taken)| taken.clone()).collect();
    assert_eq!(taken, (0..4).map(|n| Some(vec![n; SIZE])).collect::<Vec<_>>());
    let first = frame_of(tokens[0].1);
    let frames: Vec<_> = tokens.iter().map(|&(_, at, _)| frame_of(at)).collect();
    assert_eq!(frames, [first, first + 1, first + 2, first + 3]);
}

// USB 2.0 section 5.6.2: a device with data both ways has two isochronous
// pipes.
#[test]
fn clones_of_the_host_run_two_isochronous_endpoints_in_the_same_frames() {
    let (mut sim, pins, bench, reset) = bench(|mut host, _| async move {
        host.reset().await;
        host
    });
    let function = isochronous(&mut sim, bench, pins, 6, vec![7; SIZE]);
    let mut host = finish(&mut sim, &reset, Time::from_ms(62));
    let mut other = host.clone();
    let speaker = sim.build(bench).spawn(move |_| async move {
        for _ in 0..3 {
            host.isochronous_out(&endpoint(1), &[1]).await.unwrap();
        }
    });
    let microphone = sim.build(bench).spawn(move |_| async move {
        let mut data = Vec::new();
        for _ in 0..3 {
            data.push(other.isochronous_in(&endpoint(2)).await);
        }
        data
    });
    finish(&mut sim, &speaker, Time::from_ms(70));
    assert_eq!(finish(&mut sim, &microphone, Time::from_ms(70)), vec![Ok(vec![7; SIZE]); 3]);
    let tokens = finish(&mut sim, &function, Time::from_ms(70));
    for pair in tokens.chunks(2) {
        assert_eq!(frame_of(pair[0].1), frame_of(pair[1].1));
        assert_ne!(pair[0].0, pair[1].0);
    }
}

// USB 2.0 section 5.6.5: nothing is retried, and the next frame has the data
// that comes next.
#[test]
fn an_isochronous_in_without_an_answer_is_not_retried() {
    let (mut sim, _, _, task) = bench(|mut host, _| async move {
        host.reset().await;
        host.isochronous_in(&endpoint(2)).await
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(70)), Err(Failure::Timeout));
}

// USB 2.0 section 5.6.3: the endpoint sends no more than its maximum.
#[test]
fn an_isochronous_packet_longer_than_the_endpoints_maximum_is_a_finding() {
    let (mut sim, pins, bench, _task) = bench(|mut host, _| async move {
        host.reset().await;
        host.isochronous_in(&endpoint(2)).await
    });
    isochronous(&mut sim, bench, pins, 1, vec![0; SIZE + 1]);
    let fault = sim.run_until(Time::from_ms(70)).unwrap_err().to_string();
    assert!(fault.contains("longer than the endpoint's maximum packet size"), "{fault}");
}
