//! Tests of control transfers against a function on endpoint 0 that does
//! as a script says. They cite the USB 2.0 specification of 27 April 2000.

use microsim_core::sim::{Sim, State, Time};
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};
use microsim_proto::usb::packet::TokenPid;
use microsim_proto::usb::transaction::{Endpoint, Failure, Function, InReply, OutReply, Reset};
use microsim_proto::usb::{Pins, Speed};

use super::{ControlError, Stage};
use crate::usb::tests::{ADDRESS, bench, finish};

/// A GET_DESCRIPTOR request for the device descriptor, of `length` bytes
/// (section 9.4.3).
fn descriptor_get(length: u16) -> [u8; 8] {
    let [low, high] = length.to_le_bytes();
    [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, low, high]
}

/// A SET_CONFIGURATION request, which has no data stage (section 9.4.7).
const SET_CONFIGURATION: [u8; 8] = [0x00, 0x09, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00];

/// A vendor request with no data stage, which has no time limit.
const VENDOR: [u8; 8] = [0x40, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00];

/// How the function behaves.
#[derive(Clone)]
struct Script {
    /// Its maximum packet size on endpoint 0.
    max_packet: usize,
    /// The data it returns for a control read, in packets of its maximum
    /// size, whatever wLength says.
    reply: Vec<u8>,
    /// How long after a SETUP it NAKs the data stage.
    busy: Time,
    /// How long after the first token of the status stage it NAKs it.
    busy_status: Time,
    /// The stage in which it answers STALL.
    stall: Option<Stage>,
    /// Whether it leaves the tokens of the data stage unanswered.
    silent: bool,
    /// The data that its status stage returns for a control write.
    status_data: Vec<u8>,
}

impl Script {
    fn new() -> Script {
        Script {
            max_packet: 8,
            reply: Vec::new(),
            busy: Time::ZERO,
            busy_status: Time::ZERO,
            stall: None,
            silent: false,
            status_data: Vec::new(),
        }
    }

    /// The answer to an IN in `stage`, with `sent` bytes of the reply
    /// already taken.
    fn in_reply(&self, stage: Option<Stage>, stalled: bool, busy: bool, sent: usize) -> InReply {
        if stalled {
            InReply::Stall
        } else if busy {
            InReply::Nak
        } else if stage == Some(Stage::Status) {
            InReply::Data(self.status_data.clone())
        } else {
            let end = (sent + self.max_packet).min(self.reply.len());
            InReply::Data(self.reply[sent..end].to_vec())
        }
    }
}

/// What the function saw: each token, when it ended, and the data of each
/// OUT of a data stage it took.
#[derive(Default)]
struct Seen {
    tokens: Vec<(Time, TokenPid)>,
    written: Vec<Vec<u8>>,
}

/// A function at [`ADDRESS`], of the bench's, that answers on endpoint 0 as
/// `script` says.
fn function(sim: &mut Sim, bench: ComponentId, pins: Pins, script: Script) -> State<Seen> {
    let mut bench = sim.build(bench);
    let mut function = Function::new(&mut bench, pins, "a USB function");
    let seen = bench.state(Seen::default());
    let mut record = seen.clone();
    bench.spawn(move |cx| async move {
        assert_eq!(function.token().await, Err(Reset));
        function.address_set(ADDRESS);
        let mut request = [0; 8];
        let mut setup_at = Time::ZERO;
        let mut status_at = None;
        let mut sent = 0;
        let mut stalled = false;
        loop {
            let Ok((pid, endpoint)) = function.token().await else {
                panic!("a second reset");
            };
            assert_eq!(endpoint, 0);
            let now = cx.now();
            record.with(|seen| seen.tokens.push((now, pid)));
            let read = request[0] & 0x80 != 0 && request[6..] != [0, 0];
            let stage = match pid {
                TokenPid::Setup => None,
                TokenPid::In if read => Some(Stage::Data),
                TokenPid::Out if !read => Some(Stage::Data),
                TokenPid::In | TokenPid::Out => Some(Stage::Status),
                TokenPid::Ping => unreachable!("full speed has no PING"),
            };
            if stage == Some(Stage::Status) && status_at.is_none() {
                status_at = Some(now);
            }
            let busy = match stage {
                Some(Stage::Data) => now < setup_at + script.busy,
                Some(Stage::Status) => now < status_at.unwrap_or(now) + script.busy_status,
                _ => false,
            };
            if stage.is_some() && script.stall == stage {
                stalled = true;
            }
            match pid {
                TokenPid::Setup => {
                    if let Some(taken) = function.setup(0).await {
                        request = taken.try_into().expect("eight bytes");
                        (setup_at, status_at, sent, stalled) = (now, None, 0, false);
                    }
                }
                TokenPid::Ping => unreachable!("full speed has no PING"),
                TokenPid::In if stage == Some(Stage::Data) && script.silent => {}
                TokenPid::In => {
                    let reply = script.in_reply(stage, stalled, busy, sent);
                    let length = match &reply {
                        InReply::Data(data) => data.len(),
                        _ => 0,
                    };
                    if function.r#in(0, reply).await {
                        sent += length;
                    }
                }
                TokenPid::Out => {
                    let reply = if stalled {
                        OutReply::Stall
                    } else if busy {
                        OutReply::Nak
                    } else {
                        OutReply::Accept
                    };
                    let taken = function.out(0, reply).await;
                    if let Some(data) = taken
                        && stage == Some(Stage::Data)
                    {
                        record.with(|seen| seen.written.push(data));
                    }
                }
            }
        }
    });
    seen
}

/// Endpoint 0 of the function, with a maximum packet size of 8.
fn endpoint() -> Endpoint {
    Endpoint { max_packet: 8, ..Endpoint::new(ADDRESS, 0) }
}

/// When the runs of most tests end: long after the reset recovery.
const END: Time = Time::from_ms(70);

/// Run a control read of `request` against `script` until `end`, and
/// return its result and what the function saw.
fn read(script: Script, request: [u8; 8], end: Time) -> (Result<Vec<u8>, ControlError>, Seen) {
    let (mut sim, pins, bench, task) = bench(move |mut host, _| async move {
        host.reset().await;
        host.control_read(&mut endpoint(), request).await
    });
    let seen = function(&mut sim, bench, pins, script);
    let result = finish(&mut sim, &task, end);
    (result, sim.with_state(&seen, std::mem::take))
}

/// Run a control write of `request` with `data` against `script` until
/// `end`, and return its result and what the function saw.
fn write(
    script: Script,
    request: [u8; 8],
    data: Vec<u8>,
    end: Time,
) -> (Result<(), ControlError>, Seen) {
    let (mut sim, pins, bench, task) = bench(move |mut host, _| async move {
        host.reset().await;
        host.control_write(&mut endpoint(), request, &data).await
    });
    let seen = function(&mut sim, bench, pins, script);
    let result = finish(&mut sim, &task, end);
    (result, sim.with_state(&seen, std::mem::take))
}

/// What the run of a control transfer against `script` stops with a
/// finding for.
fn found_by(script: Script, request: [u8; 8], data: Option<Vec<u8>>, end: Time) -> &'static str {
    let (mut sim, pins, bench, _) = bench(move |mut host, _| async move {
        host.reset().await;
        let mut endpoint = endpoint();
        match data {
            None => host.control_read(&mut endpoint, request).await.map(|_| ()),
            Some(data) => host.control_write(&mut endpoint, request, &data).await,
        }
    });
    function(&mut sim, bench, pins, script);
    match sim.run_until(end) {
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::Protocol, by, .. },
            ..
        }) => by,
        other => panic!("no finding but {other:?}"),
    }
}

/// The PIDs of the tokens the function saw.
fn pids(seen: &Seen) -> Vec<TokenPid> {
    seen.tokens.iter().map(|&(_, pid)| pid).collect()
}

fn bytes(count: u8) -> Vec<u8> {
    (1..=count).collect()
}

// USB 2.0 section 8.5.3, figure 8-37.
#[test]
fn a_control_read_takes_wlength_bytes_and_then_an_out_status_stage() {
    let script = Script { reply: bytes(16), ..Script::new() };
    let (result, seen) = read(script, descriptor_get(16), END);
    assert_eq!(result, Ok(bytes(16)));
    use TokenPid::{In, Out, Setup};
    assert_eq!(pids(&seen), [Setup, In, In, Out]);
}

// USB 2.0 section 8.5.3.2.
#[test]
fn a_control_read_ends_early_on_a_short_packet() {
    let script = Script { reply: bytes(18), ..Script::new() };
    let (result, seen) = read(script, descriptor_get(64), END);
    assert_eq!(result, Ok(bytes(18)));
    use TokenPid::{In, Out, Setup};
    assert_eq!(pids(&seen), [Setup, In, In, In, Out]);
}

// USB 2.0 section 8.5.3.2.
#[test]
fn a_control_read_of_a_multiple_of_the_packet_size_ends_on_a_zero_length_packet() {
    let script = Script { reply: bytes(16), ..Script::new() };
    let (result, seen) = read(script, descriptor_get(64), END);
    assert_eq!(result, Ok(bytes(16)));
    use TokenPid::{In, Out, Setup};
    assert_eq!(pids(&seen), [Setup, In, In, In, Out]);
}

// USB 2.0 section 8.5.3, figure 8-37.
#[test]
fn a_control_write_sends_its_data_in_packets_of_the_maximum_size() {
    let request = [0x21, 0x09, 0x00, 0x02, 0x00, 0x00, 20, 0x00];
    let (result, seen) = write(Script::new(), request, bytes(20), END);
    assert_eq!(result, Ok(()));
    assert_eq!(seen.written, [bytes(8), bytes(16)[8..].to_vec(), bytes(20)[16..].to_vec()]);
    use TokenPid::{In, Out, Setup};
    assert_eq!(pids(&seen), [Setup, Out, Out, Out, In]);
}

// USB 2.0 section 8.5.3, figure 8-37.
#[test]
fn a_request_without_a_data_stage_has_an_in_status_stage() {
    let (result, seen) = write(Script::new(), SET_CONFIGURATION, Vec::new(), END);
    assert_eq!(result, Ok(()));
    assert_eq!(pids(&seen), [TokenPid::Setup, TokenPid::In]);
}

// USB 2.0 section 8.5.3, figure 8-37: a read with wLength 0 has no data
// stage either.
#[test]
fn a_control_read_of_no_data_has_an_in_status_stage() {
    let (result, seen) = read(Script::new(), descriptor_get(0), END);
    assert_eq!(result, Ok(Vec::new()));
    assert_eq!(pids(&seen), [TokenPid::Setup, TokenPid::In]);
}

// USB 2.0 sections 4.4 and 5.5.5: a NAKed transaction is retried when bus
// time is available, and a NAK is no error (section 5.3.2).
#[test]
fn a_nakked_transaction_is_retried_as_soon_as_there_is_bus_time() {
    let script = Script { reply: bytes(8), busy: Time::from_us(200), ..Script::new() };
    let (result, seen) = read(script, descriptor_get(8), END);
    assert_eq!(result, Ok(bytes(8)));
    let ins: Vec<Time> =
        seen.tokens.iter().filter(|&&(_, pid)| pid == TokenPid::In).map(|&(at, _)| at).collect();
    // A NAKed IN takes a token, a turnaround and a handshake: about 60 bit
    // times, with the 2 between packets.
    assert!(ins.len() > 30, "{} INs", ins.len());
    for pair in ins.windows(2) {
        assert!(pair[1] - pair[0] < Speed::Full.bits(80), "INs {} apart", pair[1] - pair[0]);
    }
}

// USB 2.0 section 8.5.3.1: a STALL in the data stage ends the transfer,
// without a status stage.
#[test]
fn a_stall_in_the_data_stage_ends_the_transfer() {
    let script = Script { reply: bytes(18), stall: Some(Stage::Data), ..Script::new() };
    let (result, seen) = read(script, descriptor_get(18), END);
    assert_eq!(result, Err(ControlError::Stall(Stage::Data)));
    assert_eq!(pids(&seen), [TokenPid::Setup, TokenPid::In]);
}

// USB 2.0 section 8.5.3.1, table 8-7.
#[test]
fn a_stall_in_the_status_stage_ends_the_transfer() {
    let script = Script { stall: Some(Stage::Status), ..Script::new() };
    let (result, seen) = write(script, SET_CONFIGURATION, Vec::new(), END);
    assert_eq!(result, Err(ControlError::Stall(Stage::Status)));
    assert_eq!(pids(&seen), [TokenPid::Setup, TokenPid::In]);
}

// USB 2.0 section 5.3.2.
#[test]
fn three_errors_on_a_packet_end_the_transfer() {
    let script = Script { reply: bytes(8), silent: true, ..Script::new() };
    let (result, seen) = read(script, descriptor_get(8), END);
    assert_eq!(result, Err(ControlError::Errors(Stage::Data, Failure::Timeout)));
    use TokenPid::{In, Setup};
    assert_eq!(pids(&seen), [Setup, In, In, In]);
}

// USB 2.0 section 9.2.6.4.
#[test]
fn a_standard_request_without_data_completes_within_50_ms() {
    let script = Script { busy_status: Time::from_ms(49), ..Script::new() };
    let (result, _) = write(script, SET_CONFIGURATION, Vec::new(), END + Time::from_ms(50));
    assert_eq!(result, Ok(()));
}

// USB 2.0 section 9.2.6.4.
#[test]
fn a_standard_request_without_data_that_takes_longer_than_50_ms_is_a_finding() {
    let script = Script { busy_status: Time::from_ms(51), ..Script::new() };
    assert_eq!(
        found_by(script, SET_CONFIGURATION, Some(Vec::new()), END + Time::from_ms(50)),
        "USB, a request without a data stage completed later than 50 ms after it"
    );
}

// USB 2.0 section 9.2.6.5: class requests have the same limits.
#[test]
fn a_class_request_has_the_time_limits_of_a_standard_request() {
    let script = Script { busy_status: Time::from_ms(51), ..Script::new() };
    let request = [0x21, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00];
    assert_eq!(
        found_by(script, request, Some(Vec::new()), END + Time::from_ms(50)),
        "USB, a request without a data stage completed later than 50 ms after it"
    );
}

// USB 2.0 sections 9.2.6.4 and 9.2.6.5 bind standard and class requests
// only.
#[test]
fn a_vendor_request_has_no_time_limit() {
    let script = Script { busy_status: Time::from_ms(60), ..Script::new() };
    let (result, _) = write(script, VENDOR, Vec::new(), END + Time::from_ms(60));
    assert_eq!(result, Ok(()));
}

// USB 2.0 section 9.2.6.4.
#[test]
fn a_data_packet_later_than_500_ms_after_the_request_is_a_finding() {
    let script = Script { reply: bytes(8), busy: Time::from_ms(501), ..Script::new() };
    assert_eq!(
        found_by(script, descriptor_get(8), None, Time::from_ms(600)),
        "USB, a data packet of a request later than 500 ms after the request or the last packet"
    );
}

// USB 2.0 section 9.2.6.4.
#[test]
fn a_status_stage_later_than_50_ms_after_the_last_data_packet_is_a_finding() {
    let script = Script { reply: bytes(8), busy_status: Time::from_ms(51), ..Script::new() };
    assert_eq!(
        found_by(script, descriptor_get(8), None, END + Time::from_ms(50)),
        "USB, a status stage of a request completed later than 50 ms after the last data packet"
    );
}

// USB 2.0 section 5.5.3: an endpoint sends at most its maximum packet
// size.
#[test]
fn a_data_packet_longer_than_the_maximum_packet_size_is_a_finding() {
    let script = Script { reply: bytes(18), max_packet: 64, ..Script::new() };
    assert_eq!(
        found_by(script, descriptor_get(18), None, END),
        "USB, a data packet longer than the endpoint's maximum packet size"
    );
}

// USB 2.0 section 8.5.3: the setup stage says how much data there is.
#[test]
fn more_data_than_wlength_is_a_finding() {
    let script = Script { reply: bytes(18), ..Script::new() };
    assert_eq!(
        found_by(script, descriptor_get(12), None, END),
        "USB, more data in a control read than its request asked for"
    );
}

// USB 2.0 section 8.5.3.1, table 8-7.
#[test]
fn a_status_stage_with_data_is_a_finding() {
    let script = Script { status_data: vec![0], ..Script::new() };
    assert_eq!(
        found_by(script, SET_CONFIGURATION, Some(Vec::new()), END),
        "USB, a status stage with data"
    );
}
