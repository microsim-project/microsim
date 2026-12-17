//! Tests of sending and receiving at the pins. They cite the USB 2.0
//! specification of 27 April 2000.

use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Clock, Sim, Stop, Task, Time};
use microsim_core::{Fault, FindingKind};

use super::packet::{DataPid, HandshakePid, Packet, PacketError, Pid, Symbol, TokenPid, encode};
use super::{BIT_RATE, Event, LineState, Pins, RESET, Role, Transceiver};
use crate::Out;

/// When the host starts to send, long after the bus has settled as idle.
const START: Time = Time::from_us(1);

/// The bus with the pulls that hold it idle: the device's on D+ and the
/// host's on D−. The host's pull-down on D+ is left out, as a net cannot
/// yet resolve it against the stronger pull-up.
fn bus(sim: &mut Sim) -> Pins {
    let pins = Pins { dp: sim.add_net("D+"), dm: sim.add_net("D-") };
    let pull_up = sim.add_driver(pins.dp);
    sim.drive(pull_up, Drive::PullUp);
    let pull_down = sim.add_driver(pins.dm);
    sim.drive(pull_down, Drive::PullDown);
    pins
}

fn setup() -> Packet {
    Packet::Token { pid: TokenPid::Setup, address: 0, endpoint: 0 }
}

/// A host that sends `packets` from [`START`], each two bit times after
/// the last, the least that section 7.1.18.1 allows.
fn host(sim: &mut Sim, pins: Pins, packets: Vec<Vec<u8>>) {
    let mut host = Transceiver::new(sim, pins, Role::Host, "a USB host");
    sim.spawn(move |cx| async move {
        cx.until(START).await;
        for bytes in packets {
            // Two bit times after the end of the last, as send_next does.
            if let Some(end) = host.last_end() {
                cx.until(end + bit(2)).await;
            }
            host.send_bytes(&bytes).await;
        }
    });
}

/// A device that receives `count` packets.
fn device(sim: &mut Sim, pins: Pins, count: usize) -> Task<Vec<Result<Packet, PacketError>>> {
    let mut device = Transceiver::new(sim, pins, Role::Device, "a USB device");
    sim.spawn(move |_| async move {
        let mut received = Vec::new();
        for _ in 0..count {
            received.push(device.receive().await);
        }
        received
    })
}

/// Run to the end of a task and return its result.
fn finish<T: 'static>(sim: &mut Sim, task: &Task<T>) -> T {
    finish_at(sim, task, Time::from_ms(1))
}

/// Run until `end` and return the result of a task, which is done by then.
fn finish_at<T: 'static>(sim: &mut Sim, task: &Task<T>, end: Time) -> T {
    assert_eq!(sim.run_until(end), Ok(Stop::Deadline));
    sim.take_result(task).expect("the task is done")
}

/// Send `packets` from a host and receive them at a device.
fn across(packets: &[Vec<u8>]) -> Vec<Result<Packet, PacketError>> {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    host(&mut sim, pins, packets.to_vec());
    let device = device(&mut sim, pins, packets.len());
    finish(&mut sim, &device)
}

/// The finding that receiving what `transmit` sends stops with: what it is
/// and who noticed.
fn finding(transmit: impl FnOnce(&mut Sim, Pins)) -> (FindingKind, &'static str) {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    transmit(&mut sim, pins);
    device(&mut sim, pins, 2);
    match sim.run_until(Time::from_ms(1)) {
        Err(Fault::Finding { kind, by, .. }) => (kind, by),
        other => panic!("no finding but {other:?}"),
    }
}

/// Drive the bus to `states` from [`START`], one for each bit time of a
/// clock of `hz`, with each change moved by what `shift` gives for its bit
/// time, in picoseconds. Then let go.
fn transmit(
    sim: &mut Sim,
    pins: Pins,
    hz: u64,
    states: Vec<LineState>,
    shift: impl Fn(u64) -> i64 + Send + Sync + 'static,
) {
    let mut dp = Out::new(sim, pins.dp);
    let mut dm = Out::new(sim, pins.dm);
    sim.spawn(move |cx| async move {
        let clock = Clock::starting(hz, START);
        let at = |bit: u64| {
            let ps = clock.time_of_edge(bit).as_ps().checked_add_signed(shift(bit));
            Time::from_ps(ps.expect("a time after the start"))
        };
        let mut driven = None;
        for (bit, &state) in (0..).zip(&states) {
            if driven == Some(state) {
                continue;
            }
            cx.until(at(bit)).await;
            dp.set(matches!(state, LineState::J | LineState::Se1));
            dm.set(matches!(state, LineState::K | LineState::Se1));
            driven = Some(state);
        }
        cx.until(at(states.len() as u64)).await;
        dp.release();
        dm.release();
    });
}

/// The states of a packet's bytes and its EOP.
fn states(bytes: &[u8]) -> Vec<LineState> {
    let eop = [LineState::Se0, LineState::Se0, LineState::J];
    encode(bytes).into_iter().map(LineState::from).chain(eop).collect()
}

/// The changes of `net` in a run of the host alone, as times after
/// [`START`] and levels.
fn wave(send: Vec<u8>, net: impl Fn(Pins) -> NetId) -> Vec<(Time, Level)> {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    host(&mut sim, pins, vec![send]);
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    let history = sim.nets().history(net(pins));
    history.iter().filter(|&&(at, _)| at >= START).map(|&(at, level)| (at - START, level)).collect()
}

/// The time of bit time `bit` of a packet.
fn bit(bit: u64) -> Time {
    Clock::new(BIT_RATE).time_of_edge(bit)
}

// USB 2.0 section 8.4.
#[test]
fn packets_go_across_the_bus() {
    let packets = [
        setup(),
        Packet::Data { pid: DataPid::Data0, data: vec![0x80, 0x06, 0x00, 0x01, 0, 0, 0x40, 0] },
        Packet::Handshake(HandshakePid::Ack),
        Packet::Token { pid: TokenPid::In, address: 0x7F, endpoint: 0xF },
        Packet::Sof { frame: 0x7FF },
        Packet::Data { pid: DataPid::Data1, data: vec![0xFF; 64] },
    ];
    let bytes: Vec<Vec<u8>> = packets.iter().map(Packet::to_bytes).collect();
    let received = across(&bytes);
    assert_eq!(received, packets.map(Ok));
}

// USB 2.0 section 7.1.7.4.1 and section 7.1.10.
#[test]
fn a_packet_starts_with_the_idle_bus_going_to_k() {
    let wave = wave(Packet::Handshake(HandshakePid::Ack).to_bytes(), |pins| pins.dm);
    // D− rises at once for the first K of SYNC, and falls for J a bit time
    // later.
    assert_eq!(wave[..2], [(Time::ZERO, Level::High), (bit(1), Level::Low)]);
}

// USB 2.0 section 7.1.11.
#[test]
fn a_bit_time_is_a_twelfth_of_a_microsecond() {
    let wave = wave(Packet::Handshake(HandshakePid::Ack).to_bytes(), |pins| pins.dp);
    let sync: Vec<Time> = wave[..7].iter().map(|&(at, _)| at).collect();
    assert_eq!(sync, (0..7).map(bit).collect::<Vec<_>>());
    assert_eq!(bit(12), Time::from_us(1));
}

// USB 2.0 section 7.1.7.4.1, figure 7-30.
#[test]
fn a_packet_ends_with_two_bit_times_of_se0_and_one_of_j_then_the_bus_is_let_go() {
    // An ACK is 16 bit times: SYNC, then its PID, 01001011 on the wire,
    // which goes to K at bit time 13 and stays there. D− falls for SE0 at
    // 16, and D+ rises for J at 18. Neither changes when the bus is let go
    // at 19.
    let ack = Packet::Handshake(HandshakePid::Ack).to_bytes();
    let dp = wave(ack.clone(), |pins| pins.dp);
    assert_eq!(dp[dp.len() - 2..], [(bit(13), Level::Low), (bit(18), Level::High)]);
    let dm = wave(ack, |pins| pins.dm);
    assert_eq!(dm[dm.len() - 2..], [(bit(13), Level::High), (bit(16), Level::Low)]);
}

// USB 2.0 section 7.1.7.4.1.
#[test]
fn after_the_end_of_a_packet_the_pulls_hold_the_bus_in_j() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    host(&mut sim, pins, vec![setup().to_bytes()]);
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    let levels = (sim.nets().level(pins.dp), sim.nets().level(pins.dm));
    assert_eq!(levels, (Level::High, Level::Low));
    // Let go means a pull could change the level: nothing else drives it.
    let other = sim.add_driver(pins.dp);
    sim.drive(other, Drive::PullDown);
    assert_eq!(sim.nets().level(pins.dp), Level::Floating);
}

// USB 2.0 section 7.1.18.1.
#[test]
fn a_packet_two_bit_times_after_the_last_is_taken() {
    let ack = Packet::Handshake(HandshakePid::Ack);
    let received = across(&[ack.to_bytes(), ack.to_bytes(), ack.to_bytes()]);
    assert_eq!(received, [Ok(ack.clone()), Ok(ack.clone()), Ok(ack)]);
}

// USB 2.0 section 7.1.7.4.1.
#[test]
fn a_receiver_that_starts_in_the_middle_of_a_packet_takes_the_next() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    let nak = Packet::Handshake(HandshakePid::Nak);
    host(
        &mut sim,
        pins,
        vec![Packet::Data { pid: DataPid::Data0, data: vec![0; 8] }.to_bytes(), nak.to_bytes()],
    );
    let mut device = Transceiver::new(&mut sim, pins, Role::Device, "a USB device");
    let task = sim.spawn(move |cx| async move {
        cx.until(START + bit(20)).await;
        device.receive().await
    });
    assert_eq!(finish(&mut sim, &task), Ok(nak));
}

// USB 2.0 section 8.3.5 and section 8.7.1.
#[test]
fn a_packet_whose_crc_finds_an_error_is_a_finding() {
    let mut bytes = setup().to_bytes();
    bytes[1] ^= 1;
    let found = finding(|sim, pins| host(sim, pins, vec![bytes]));
    assert_eq!(found, (FindingKind::Protocol, "a USB packet whose CRC finds an error"));
}

// USB 2.0 section 8.7.1, table 8-8.
#[test]
fn a_packet_with_an_error_is_not_returned() {
    let mut sim = Sim::new();
    sim.allow(FindingKind::Protocol);
    let pins = bus(&mut sim);
    let mut bytes = setup().to_bytes();
    bytes[2] ^= 0x80;
    host(&mut sim, pins, vec![bytes, setup().to_bytes()]);
    let device = device(&mut sim, pins, 2);
    assert_eq!(finish(&mut sim, &device), [Err(PacketError::Crc), Ok(setup())]);
    assert_eq!(sim.findings().len(), 1);
}

// USB 2.0 section 7.1.9.1.
#[test]
fn seven_ones_in_a_row_are_a_finding() {
    let mut symbols = encode(&[]);
    symbols.extend([Symbol::K; 6]);
    let found = finding(|sim, pins| {
        let mut host = Transceiver::new(sim, pins, Role::Host, "a USB host");
        sim.spawn(move |cx| async move {
            cx.until(START).await;
            host.send_symbols(&symbols).await;
        });
    });
    assert_eq!(found, (FindingKind::Protocol, "a USB packet with a bit stuffing error"));
}

// USB 2.0 section 7.1.1.
#[test]
fn an_se1_is_a_finding() {
    let mut states = states(&[Pid::Ack.byte()]);
    states[10] = LineState::Se1;
    let found = finding(|sim, pins| transmit(sim, pins, BIT_RATE, states, |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "a USB packet with an SE1"));
}

// USB 2.0 section 7.1.7.4.1.
#[test]
fn an_se0_that_ends_in_k_is_no_end_of_packet() {
    let mut states = states(&[Pid::Ack.byte()]);
    let last = states.len() - 1;
    states[last] = LineState::K;
    let found = finding(|sim, pins| transmit(sim, pins, BIT_RATE, states, |_| 0));
    assert_eq!(
        found,
        (FindingKind::Protocol, "a USB packet that does not end with SE0 and then J")
    );
}

// USB 2.0 section 7.1.13.2.1, table 7-9.
#[test]
fn an_eop_whose_se0_is_shorter_than_160_ns_is_a_finding() {
    let mut states = states(&[Pid::Ack.byte()]);
    states.remove(states.len() - 2);
    let found = finding(|sim, pins| transmit(sim, pins, BIT_RATE, states, |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "USB TFEOPT, the SE0 of an EOP"));
}

// USB 2.0 section 7.1.13.2.1, table 7-9.
#[test]
fn an_eop_whose_se0_is_longer_than_175_ns_is_a_finding() {
    let states = states(&[Pid::Ack.byte()]);
    let end = states.len() as u64 - 1;
    // The J after the SE0 comes 9 ns late: 175.7 ns of SE0.
    let shift = move |bit| if bit >= end { 9000 } else { 0 };
    let found = finding(|sim, pins| transmit(sim, pins, BIT_RATE, states, shift));
    assert_eq!(found, (FindingKind::Protocol, "USB TFEOPT, the SE0 of an EOP"));
}

/// The bit time of the transition into the PID of an ACK, 01001011 on the
/// wire after SYNC: its first bit, a zero, changes the state.
const PID_START: u64 = 8;

// USB 2.0 section 7.1.13.1.1, table 7-9.
#[test]
fn a_transition_3_5_ns_off_its_bit_time_is_within_tdj1() {
    for late in [-3500, 3500] {
        let mut sim = Sim::new();
        let pins = bus(&mut sim);
        let shift = move |bit| if bit == PID_START { late } else { 0 };
        transmit(&mut sim, pins, BIT_RATE, states(&[Pid::Ack.byte()]), shift);
        let device = device(&mut sim, pins, 1);
        assert_eq!(finish(&mut sim, &device), [Ok(Packet::Handshake(HandshakePid::Ack))]);
    }
}

// USB 2.0 section 7.1.13.1.1, table 7-9.
#[test]
fn a_transition_more_than_3_5_ns_off_its_bit_time_is_a_finding() {
    let shift = |bit| if bit == PID_START { 3600 } else { 0 };
    let found = finding(|sim, pins| {
        transmit(sim, pins, BIT_RATE, states(&[Pid::Ack.byte()]), shift);
    });
    assert_eq!(found, (FindingKind::Protocol, "USB TDJ1, source jitter to the next transition"));
}

// USB 2.0 section 7.1.13.1.1, table 7-9.
#[test]
fn paired_transitions_more_than_4_ns_off_their_bit_times_are_a_finding() {
    // Each transition is within 3.5 ns of the last, but the one after next
    // is 4.5 ns late: SYNC's transitions are at bit times 0 to 6.
    let shift = |bit| match bit {
        0..3 => 0,
        3 => 3000,
        _ => 4500,
    };
    let found = finding(|sim, pins| {
        transmit(sim, pins, BIT_RATE, states(&[Pid::Ack.byte()]), shift);
    });
    assert_eq!(found, (FindingKind::Protocol, "USB TDJ2, source jitter for paired transitions"));
}

// USB 2.0 section 7.1.13.1.1, table 7-9.
#[test]
fn an_se0_more_than_2_ns_early_is_a_finding() {
    let states = states(&[Pid::Ack.byte()]);
    let se0 = states.len() as u64 - 3;
    let shift = move |bit| if bit == se0 { -2100 } else { 0 };
    let found = finding(|sim, pins| transmit(sim, pins, BIT_RATE, states, shift));
    assert_eq!(
        found,
        (FindingKind::Protocol, "USB TFDEOP, source jitter from a transition to the SE0 of an EOP")
    );
}

// USB 2.0 section 7.1.11, table 7-9.
#[test]
fn a_data_rate_under_11_97_mb_s_is_a_finding() {
    let packet = Packet::Data { pid: DataPid::Data0, data: vec![0; 16] }.to_bytes();
    let found = finding(|sim, pins| transmit(sim, pins, 11_960_000, states(&packet), |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "USB TFDRATE, the full-speed data rate"));
}

// USB 2.0 section 7.1.11, table 7-9.
#[test]
fn a_data_rate_over_12_03_mb_s_is_a_finding() {
    let packet = Packet::Data { pid: DataPid::Data0, data: vec![0; 16] }.to_bytes();
    let found = finding(|sim, pins| transmit(sim, pins, 12_040_000, states(&packet), |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "USB TFDRATE, the full-speed data rate"));
}

// USB 2.0 section 7.1.11, table 7-9.
#[test]
fn a_data_rate_within_0_25_percent_of_12_mb_s_is_within_tfdrate() {
    for hz in [11_975_000, 12_025_000] {
        let mut sim = Sim::new();
        let pins = bus(&mut sim);
        let packet = Packet::Data { pid: DataPid::Data0, data: vec![0; 16] };
        transmit(&mut sim, pins, hz, states(&packet.to_bytes()), |_| 0);
        let device = device(&mut sim, pins, 1);
        assert_eq!(finish(&mut sim, &device), [Ok(packet)]);
    }
}

// USB 2.0 section 8.3.1, table 8-1.
#[test]
fn a_pid_that_full_speed_has_no_use_for_is_not_modelled() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    host(&mut sim, pins, vec![vec![Pid::Ping.byte(), 0x00, 0x10]]);
    device(&mut sim, pins, 1);
    let Err(Fault::Unmodelled { what }) = sim.run_until(Time::from_ms(1)) else {
        panic!("no fault");
    };
    assert_eq!(what, "a USB PING token, which only high speed uses");
}

#[test]
fn receiving_on_a_floating_bus_is_a_finding() {
    let mut sim = Sim::new();
    let pins = Pins { dp: sim.add_net("D+"), dm: sim.add_net("D-") };
    device(&mut sim, pins, 1);
    let Err(Fault::Finding { kind, by, .. }) = sim.run_until(Time::from_ms(1)) else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::FloatingInput, "a USB device"));
}

#[test]
fn two_transceivers_that_send_at_once_contend() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    host(&mut sim, pins, vec![setup().to_bytes()]);
    let mut device = Transceiver::new(&mut sim, pins, Role::Device, "a USB device");
    sim.spawn(move |cx| async move {
        cx.until(START + bit(4)).await;
        device.send(&Packet::Handshake(HandshakePid::Nak)).await;
    });
    let Err(Fault::Finding { kind, .. }) = sim.run_until(Time::from_ms(1)) else {
        panic!("no finding");
    };
    assert_eq!(kind, FindingKind::Contention);
}

/// The time of `half_bits` half bit times.
fn half_bits(half_bits: u64) -> Time {
    Clock::new(2 * BIT_RATE).time_of_edge(half_bits)
}

/// A transceiver at the `role` end that sends `packet` at [`START`] and
/// waits for the response. Returns the response, and how long after the
/// end of the packet it stopped waiting.
fn ask(
    sim: &mut Sim,
    pins: Pins,
    role: Role,
    packet: Packet,
) -> Task<(Option<Result<Packet, PacketError>>, Time)> {
    let mut asker = Transceiver::new(sim, pins, role, "a USB asker");
    sim.spawn(move |cx| async move {
        cx.until(START).await;
        asker.send(&packet).await;
        let response = asker.receive_response().await;
        (response, cx.now() - asker.last_end().expect("sent"))
    })
}

/// A transceiver at the `role` end that takes a packet and answers with
/// `response`, starting `after` half bit times after the packet's end.
fn answer(sim: &mut Sim, pins: Pins, role: Role, response: Packet, after: u64) {
    let mut answerer = Transceiver::new(sim, pins, role, "a USB answerer");
    sim.spawn(move |cx| async move {
        answerer.receive().await.expect("a packet");
        let end = answerer.last_end().expect("received");
        cx.until(end + half_bits(after)).await;
        answerer.send(&response).await;
    });
}

fn in_token() -> Packet {
    Packet::Token { pid: TokenPid::In, address: 1, endpoint: 1 }
}

fn nak() -> Packet {
    Packet::Handshake(HandshakePid::Nak)
}

// USB 2.0 section 7.1.18.1.
#[test]
fn a_response_sent_next_starts_two_bit_times_after_the_end_of_the_packet() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    let asker = ask(&mut sim, pins, Role::Host, in_token());
    let mut device = Transceiver::new(&mut sim, pins, Role::Device, "a USB device");
    let started = sim.spawn(move |_| async move {
        device.receive().await.expect("a token");
        let end = device.last_end().expect("received");
        device.send_next(&nak()).await;
        // The NAK's SYNC, PID and EOP are 19 bit times.
        device.last_end().expect("sent") - bit(18) - end
    });
    let (response, _) = finish(&mut sim, &asker);
    assert_eq!(response, Some(Ok(nak())));
    assert_eq!(sim.take_result(&started), Some(bit(2)));
}

// USB 2.0 section 7.1.18.1.
#[test]
fn a_device_response_6_5_bit_times_after_the_end_of_the_packet_is_in_time() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    let asker = ask(&mut sim, pins, Role::Host, in_token());
    answer(&mut sim, pins, Role::Device, nak(), 13);
    assert_eq!(finish(&mut sim, &asker).0, Some(Ok(nak())));
}

// USB 2.0 section 7.1.18.1, table 7-14.
#[test]
fn a_device_response_later_than_6_5_bit_times_is_a_finding() {
    let found = finding_of(Role::Host, in_token(), nak(), 14);
    let by = "USB TRSPIPD1, the inter-packet delay of a device's response";
    assert_eq!(found, (FindingKind::Protocol, by));
}

// USB 2.0 section 7.1.18.1.
#[test]
fn a_host_response_7_5_bit_times_after_the_end_of_the_packet_is_in_time() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    let data = Packet::Data { pid: DataPid::Data1, data: vec![1, 2, 3] };
    let asker = ask(&mut sim, pins, Role::Device, data);
    let ack = Packet::Handshake(HandshakePid::Ack);
    answer(&mut sim, pins, Role::Host, ack.clone(), 15);
    assert_eq!(finish(&mut sim, &asker).0, Some(Ok(ack)));
}

// USB 2.0 section 7.1.18.1.
#[test]
fn a_host_response_later_than_7_5_bit_times_is_a_finding() {
    let data = Packet::Data { pid: DataPid::Data1, data: vec![1, 2, 3] };
    let found = finding_of(Role::Device, data, Packet::Handshake(HandshakePid::Ack), 16);
    let by = "USB, the inter-packet delay of a host's response";
    assert_eq!(found, (FindingKind::Protocol, by));
}

/// The finding that asking at the `role` end with `packet` stops with,
/// answered by `response` after `after` half bit times.
fn finding_of(
    role: Role,
    packet: Packet,
    response: Packet,
    after: u64,
) -> (FindingKind, &'static str) {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    ask(&mut sim, pins, role, packet);
    let other = if role == Role::Host { Role::Device } else { Role::Host };
    answer(&mut sim, pins, other, response, after);
    match sim.run_until(Time::from_ms(1)) {
        Err(Fault::Finding { kind, by, .. }) => (kind, by),
        other => panic!("no finding but {other:?}"),
    }
}

// USB 2.0 section 7.1.19.1 and section 8.7.2.
#[test]
fn a_response_that_does_not_start_within_16_bit_times_times_out_then() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    let asker = ask(&mut sim, pins, Role::Host, in_token());
    assert_eq!(finish(&mut sim, &asker), (None, bit(16)));
}

// USB 2.0 section 7.1.19.1.
#[test]
fn a_response_that_starts_after_16_bit_times_is_not_taken() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    let asker = ask(&mut sim, pins, Role::Host, in_token());
    answer(&mut sim, pins, Role::Device, nak(), 33);
    assert_eq!(finish(&mut sim, &asker), (None, bit(16)));
}

// USB 2.0 section 7.1.18.1, table 7-14.
#[test]
fn a_packet_less_than_two_bit_times_after_the_end_of_the_last_is_a_finding() {
    // The second ACK's SYNC follows the J of the first's EOP at once.
    let ack = states(&[Pid::Ack.byte()]);
    let both = [ack.clone(), ack].concat();
    let found = finding(|sim, pins| transmit(sim, pins, BIT_RATE, both, |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "USB TIPD, the inter-packet delay"));
}

/// How long the reset tests run: past a reset of 10 ms and what follows.
const RESET_END: Time = Time::from_ms(20);

/// A host that resets the bus from [`START`] for `span`, then sends a SETUP
/// token a microsecond later.
fn reset_then_setup(sim: &mut Sim, pins: Pins, span: Time) {
    let mut host = Transceiver::new(sim, pins, Role::Host, "a USB host");
    sim.spawn(move |cx| async move {
        cx.until(START).await;
        host.send_reset(span).await;
        cx.delay(Time::from_us(1)).await;
        host.send(&setup()).await;
    });
}

/// A device that takes two events, the second from `again` on, with when
/// it took each.
fn events(sim: &mut Sim, pins: Pins, again: Time) -> Task<[(Time, Event); 2]> {
    let mut device = Transceiver::new(sim, pins, Role::Device, "a USB device");
    sim.spawn(move |cx| async move {
        let first = device.next_event().await;
        let first = (cx.now(), first);
        cx.until(again).await;
        let second = device.next_event().await;
        [first, (cx.now(), second)]
    })
}

// USB 2.0 section 7.1.7.5, table 7-14.
#[test]
fn a_device_takes_se0_of_2_5_us_as_a_reset_before_it_ends() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    reset_then_setup(&mut sim, pins, RESET);
    let device = events(&mut sim, pins, Time::ZERO);
    let [(at, reset), (_, packet)] = finish_at(&mut sim, &device, RESET_END);
    assert_eq!((at - START, reset), (Time::from_ns(2500), Event::Reset));
    assert_eq!(packet, Event::Packet(Ok(setup())));
}

// USB 2.0 section 7.1.7.5, table 7-14.
#[test]
fn se0_shorter_than_2_5_us_is_no_reset() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    reset_then_setup(&mut sim, pins, Time::from_ns(2400));
    let mut device = Transceiver::new(&mut sim, pins, Role::Device, "a USB device");
    let device = sim.spawn(move |_| async move { device.next_event().await });
    assert_eq!(finish_at(&mut sim, &device, RESET_END), Event::Packet(Ok(setup())));
}

// USB 2.0 section 7.1.7.5, table 7-13.
#[test]
fn a_reset_shorter_than_10_ms_is_a_finding() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    reset_then_setup(&mut sim, pins, RESET - Time::from_ns(1));
    events(&mut sim, pins, Time::ZERO);
    let Err(Fault::Finding { kind, by, .. }) = sim.run_until(RESET_END) else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::Protocol, "USB TDRST, the duration of a reset"));
}

// USB 2.0 section 7.1.7.5, table 7-13.
#[test]
fn a_short_reset_is_a_finding_even_when_the_device_looks_again_after_it() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    reset_then_setup(&mut sim, pins, Time::from_ms(5));
    events(&mut sim, pins, Time::from_ms(8));
    let Err(Fault::Finding { by, time, .. }) = sim.run_until(RESET_END) else {
        panic!("no finding");
    };
    assert_eq!(by, "USB TDRST, the duration of a reset");
    assert_eq!(time, START + Time::from_ms(5), "found at the end of the reset");
}

#[test]
fn receiving_passes_over_a_reset() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    reset_then_setup(&mut sim, pins, RESET);
    let device = device(&mut sim, pins, 1);
    assert_eq!(finish_at(&mut sim, &device, RESET_END), [Ok(setup())]);
}

// USB 2.0 section 7.1.7.3, table 7-13.
#[test]
fn se0_of_2_5_us_at_a_host_is_a_disconnect_which_is_not_modelled() {
    let mut sim = Sim::new();
    let pins = bus(&mut sim);
    let mut device = Transceiver::new(&mut sim, pins, Role::Device, "a USB device");
    sim.spawn(move |cx| async move {
        cx.until(START).await;
        device.send_reset(Time::from_us(3)).await;
    });
    let mut host = Transceiver::new(&mut sim, pins, Role::Host, "a USB host");
    sim.spawn(move |_| async move { host.next_event().await });
    let Err(Fault::Unmodelled { what }) = sim.run_until(RESET_END) else {
        panic!("no fault");
    };
    assert_eq!(what, "a USB disconnect");
}
