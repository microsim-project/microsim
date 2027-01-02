//! Tests of sending and receiving at the pins. They cite the USB 2.0
//! specification of 27 April 2000.

use microsim_core::pin::Out;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level, NetId, Nets, Rails};
use microsim_core::sim::{Clock, Sim, Stop, Task, TaskCx, Time};
use microsim_core::units::Resistance;
use microsim_core::{Component, ComponentFault, ComponentId, Fault, Finding, FindingKind};

use super::packet::{DataPid, HandshakePid, Packet, PacketError, Pid, Symbol, TokenPid, encode};
use super::{BIT_RATE, Connection, Event, LineState, Pins, RESET, Role, SUSPEND, Transceiver};
use crate::Context;

mod high_speed;
mod low_speed;

/// When the host starts to send, long after the bus has settled as idle.
const START: Time = Time::from_us(10);

/// The bus with the pulls that hold it idle: the device's on D+ and the
/// host's on D−. The host's pull-down on D+ is left out, as these boards have
/// no source, without which no voltage says which pull is the stronger. The
/// pulls are the bench's, which it returns too.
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

/// A transceiver at the end that `role` says, in a component of its own:
/// U1 for the host and U2 for the device.
fn transceiver(
    sim: &mut Sim,
    pins: Pins,
    role: Role,
    by: &'static str,
    rails: Rails,
) -> Transceiver {
    let reference = match role {
        Role::Host => "U1",
        Role::Device => "U2",
    };
    let component = sim.component_add(reference, None);
    sim.rails_set(component, rails);
    Transceiver::new(&mut sim.build(component), pins, role, by)
}

/// The fault that the transceiver in `reference` stops the run with where
/// `what` is not modelled.
fn unmodelled_in(reference: &str, what: &'static str) -> Fault {
    let component = Component { reference: reference.into(), value: None };
    Fault::Component { component, fault: ComponentFault::Unmodelled { what } }
}

fn setup() -> Packet {
    Packet::Token { pid: TokenPid::Setup, address: 0, endpoint: 0 }
}

/// A host that sends `packets` from [`START`], each two bit times after
/// the last, the least that section 7.1.18.1 allows.
fn host(sim: &mut Sim, bench: ComponentId, pins: Pins, packets: Vec<Vec<u8>>, rails: Rails) {
    let mut host = transceiver(sim, pins, Role::Host, "a USB host", rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        for bytes in packets {
            // Two bit times after the end of the last, as send_next does.
            if let Some(end) = host.last_end() {
                cx.until(end + bit(2)).await;
            }
            host.bytes_send(&bytes).await;
        }
    });
}

/// A device that receives `count` packets.
fn device(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    count: usize,
    rails: Rails,
) -> Task<Vec<Result<Packet, PacketError>>> {
    let mut device = transceiver(sim, pins, Role::Device, "a USB device", rails);
    sim.build(bench).spawn(move |_| async move {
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
    sim.result_take(task).expect("the task is done")
}

/// Send `packets` from a host and receive them at a device.
fn across(packets: &[Vec<u8>]) -> Vec<Result<Packet, PacketError>> {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    host(&mut sim, bench, pins, packets.to_vec(), rails);
    let device = device(&mut sim, bench, pins, packets.len(), rails);
    finish(&mut sim, &device)
}

/// A bus on 3.3 V with both pull-downs of a host, and, with `device`, the
/// pull-up of a device on D+.
fn bus_pulled_down(sim: &mut Sim, device: bool) -> (Pins, ComponentId, Rails) {
    let rails = sim.supply_add("VCC", "GND", 3.3);
    let pins = Pins { dp: sim.net_add("D+"), dm: sim.net_add("D-") };
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let mut builder = sim.build(bench);
    let pulls = Electrical { pull_up: 1_500.0, pull_down: 15_000.0, ..Electrical::PLACEHOLDER };
    for net in [pins.dp, pins.dm] {
        let driver = builder.driver_add(net, pulls);
        builder.drive(driver, Drive::PullDown);
    }
    if device {
        let driver = builder.driver_add(pins.dp, pulls);
        builder.drive(driver, Drive::PullUp);
    }
    (pins, bench, rails)
}

/// Section 7.1.5.1: the host pulls both lines down with 15 kΩ, and the device
/// one of them up with 1.5 kΩ. That line is at 3.0 V then, above the 2.0 V of
/// VIH (section 7.1.4.1).
#[test]
fn a_device_pulls_a_line_up_against_the_pull_down_of_the_host() {
    let mut sim = Sim::new();
    let (pins, bench, rails) = bus_pulled_down(&mut sim, true);
    // Two packets with the least gap between them, after which the bus is idle
    // for long enough to suspend.
    let packets = vec![setup().to_bytes(), Packet::Sof { frame: 5 }.to_bytes()];
    host(&mut sim, bench, pins, packets, rails);
    let mut device = transceiver(&mut sim, pins, Role::Device, "a USB device", rails);
    let heard = sim.build(bench).spawn(async move |cx| {
        let mut heard = Vec::new();
        for _ in 0..3 {
            heard.push(device.next_event().await);
        }
        (heard, cx.now() - device.last_end().unwrap())
    });
    let (heard, idle) = finish_at(&mut sim, &heard, Time::from_ms(4));
    let packets = [setup(), Packet::Sof { frame: 5 }].map(|packet| Event::Packet(Ok(packet)));
    assert_eq!(heard, [&packets[..], &[Event::Suspend]].concat());
    // The J of the EOP and the idle state after it are one.
    assert_eq!(idle, SUSPEND);
}

/// The host's end of a bus on 3.3 V whose device, with its pull-up of 1.5 kΩ,
/// is behind a resistor of 33 Ω in each line, and the device's end.
fn bus_with_resistors(sim: &mut Sim) -> ([Pins; 2], ComponentId, Rails) {
    let (near, bench, rails) = bus_pulled_down(sim, false);
    let far = Pins { dp: sim.net_add("U2.D+"), dm: sim.net_add("U2.D-") };
    for (name, a, b) in [("R1", near.dp, far.dp), ("R2", near.dm, far.dm)] {
        let resistor = sim.component_add(name, None);
        let resistance = Resistance::from_ohms(33);
        sim.build(resistor).element_add(Element::Resistor { ends: [a, b], resistance });
    }
    let mut builder = sim.build(bench);
    let pull_up = Electrical { pull_up: 1_500.0, ..Electrical::PLACEHOLDER };
    let driver = builder.driver_add(far.dp, pull_up);
    builder.drive(driver, Drive::PullUp);
    ([near, far], bench, rails)
}

/// Section 7.1.1.1: a full-speed driver has 28 Ω to 44 Ω, for which boards put
/// a resistor in each line. The device then sees the lines only as voltages.
#[test]
fn a_bus_works_through_series_resistors() {
    let mut sim = Sim::new();
    let ([near, far], bench, rails) = bus_with_resistors(&mut sim);
    let mut host = transceiver(&mut sim, near, Role::Host, "a USB host", rails);
    sim.build(bench).spawn(async move |cx| {
        cx.until(START).await;
        host.reset_send(RESET).await;
        cx.delay(Time::from_us(10)).await;
        host.bytes_send(&setup().to_bytes()).await;
    });
    let mut device = transceiver(&mut sim, far, Role::Device, "a USB device", rails);
    let heard = sim.build(bench).spawn(async move |_| {
        [device.next_event().await, device.next_event().await, device.next_event().await]
    });
    let heard = finish_at(&mut sim, &heard, Time::from_ms(60));
    assert_eq!(heard, [Event::Reset, Event::Packet(Ok(setup())), Event::Suspend]);
    assert_eq!(sim.findings(), []);
}

/// Without a device both lines are low, which is SE0 (section 7.1.7.3).
#[test]
fn a_bus_without_a_device_is_at_se0() {
    let mut sim = Sim::new();
    let (pins, bench, rails) = bus_pulled_down(&mut sim, false);
    let device = transceiver(&mut sim, pins, Role::Device, "a USB listener", rails);
    let state = sim.build(bench).spawn(async move |cx| {
        cx.until(START).await;
        device.line_state()
    });
    assert_eq!(finish(&mut sim, &state), LineState::Se0);
}

/// The finding that receiving what `transmit` sends stops with: what it is
/// and who noticed.
fn finding(transmit: impl FnOnce(&mut Sim, ComponentId, Pins)) -> (FindingKind, &'static str) {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    transmit(&mut sim, bench, pins);
    device(&mut sim, bench, pins, 2, rails);
    match sim.run_until(Time::from_ms(1)) {
        Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) => (kind, by),
        other => panic!("no finding but {other:?}"),
    }
}

/// Drive the bus to `states` from [`START`], one for each bit time of a
/// clock of `hz`, with each change moved by what `shift` gives for its bit
/// time, in picoseconds. Then let go.
fn transmit(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    hz: u64,
    states: Vec<LineState>,
    shift: impl Fn(u64) -> i64 + Send + Sync + 'static,
) {
    let mut bench = sim.build(bench);
    let (mut dp, mut dm) = (
        Out::new(&mut bench, pins.dp, Electrical::PLACEHOLDER),
        Out::new(&mut bench, pins.dm, Electrical::PLACEHOLDER),
    );
    bench.spawn(move |cx| async move {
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
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    host(&mut sim, bench, pins, vec![send], rails);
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
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    host(&mut sim, bench, pins, vec![setup().to_bytes()], rails);
    assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
    let levels = (sim.nets().level(pins.dp), sim.nets().level(pins.dm));
    assert_eq!(levels, (Level::High, Level::Low));
    // Let go means a pull could change the level: nothing else drives it,
    // so a pull-down against the pull-up leaves a divider, whose level
    // depends on the reader.
    let other = sim.build(bench).driver_add(pins.dp, Electrical::PLACEHOLDER);
    sim.drive(other, Drive::PullDown);
    assert_eq!(sim.nets().level(pins.dp), Level::Unknown);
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
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let nak = Packet::Handshake(HandshakePid::Nak);
    host(
        &mut sim,
        bench,
        pins,
        vec![Packet::Data { pid: DataPid::Data0, data: vec![0; 8] }.to_bytes(), nak.to_bytes()],
        rails,
    );
    let mut device = transceiver(&mut sim, pins, Role::Device, "a USB device", rails);
    let task = sim.build(bench).spawn(move |cx| async move {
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
    let found = finding(|sim, bench, pins| {
        let rails = sim.rails(bench).unwrap();
        host(sim, bench, pins, vec![bytes], rails);
    });
    assert_eq!(found, (FindingKind::Protocol, "a USB packet whose CRC finds an error"));
}

// USB 2.0 section 8.7.1, table 8-8.
#[test]
fn a_packet_with_an_error_is_not_returned() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    sim.allow(FindingKind::Protocol);
    let (pins, bench) = bus(&mut sim, rails);
    let mut bytes = setup().to_bytes();
    bytes[2] ^= 0x80;
    host(&mut sim, bench, pins, vec![bytes, setup().to_bytes()], rails);
    let device = device(&mut sim, bench, pins, 2, rails);
    assert_eq!(finish(&mut sim, &device), [Err(PacketError::Crc), Ok(setup())]);
    assert_eq!(sim.findings().len(), 1);
}

// USB 2.0 section 7.1.9.1.
#[test]
fn seven_ones_in_a_row_are_a_finding() {
    let mut symbols = encode(&[]);
    symbols.extend([Symbol::K; 6]);
    let found = finding(|sim, bench, pins| {
        let rails = sim.rails(bench).unwrap();
        let mut host = transceiver(sim, pins, Role::Host, "a USB host", rails);
        sim.build(bench).spawn(move |cx| async move {
            cx.until(START).await;
            host.symbols_send(&symbols).await;
        });
    });
    assert_eq!(found, (FindingKind::Protocol, "a USB packet with a bit stuffing error"));
}

// USB 2.0 section 7.1.1.
#[test]
fn an_se1_is_a_finding() {
    let mut states = states(&[Pid::Ack.byte()]);
    states[10] = LineState::Se1;
    let found = finding(|sim, bench, pins| transmit(sim, bench, pins, BIT_RATE, states, |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "a USB packet with an SE1"));
}

// USB 2.0 section 7.1.7.4.1.
#[test]
fn an_se0_that_ends_in_k_is_no_end_of_packet() {
    let mut states = states(&[Pid::Ack.byte()]);
    let last = states.len() - 1;
    states[last] = LineState::K;
    let found = finding(|sim, bench, pins| transmit(sim, bench, pins, BIT_RATE, states, |_| 0));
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
    let found = finding(|sim, bench, pins| transmit(sim, bench, pins, BIT_RATE, states, |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "USB TFEOPT, the SE0 of an EOP"));
}

// USB 2.0 section 7.1.13.2.1, table 7-9.
#[test]
fn an_eop_whose_se0_is_longer_than_175_ns_is_a_finding() {
    let states = states(&[Pid::Ack.byte()]);
    let end = states.len() as u64 - 1;
    // The J after the SE0 comes 9 ns late: 175.7 ns of SE0.
    let shift = move |bit| if bit >= end { 9000 } else { 0 };
    let found = finding(|sim, bench, pins| transmit(sim, bench, pins, BIT_RATE, states, shift));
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
        let rails = sim.rails_add("VCC", "GND");
        let (pins, bench) = bus(&mut sim, rails);
        let shift = move |bit| if bit == PID_START { late } else { 0 };
        transmit(&mut sim, bench, pins, BIT_RATE, states(&[Pid::Ack.byte()]), shift);
        let device = device(&mut sim, bench, pins, 1, rails);
        assert_eq!(finish(&mut sim, &device), [Ok(Packet::Handshake(HandshakePid::Ack))]);
    }
}

// USB 2.0 section 7.1.13.1.1, table 7-9.
#[test]
fn a_transition_more_than_3_5_ns_off_its_bit_time_is_a_finding() {
    let shift = |bit| if bit == PID_START { 3600 } else { 0 };
    let found = finding(|sim, bench, pins| {
        transmit(sim, bench, pins, BIT_RATE, states(&[Pid::Ack.byte()]), shift);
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
    let found = finding(|sim, bench, pins| {
        transmit(sim, bench, pins, BIT_RATE, states(&[Pid::Ack.byte()]), shift);
    });
    assert_eq!(found, (FindingKind::Protocol, "USB TDJ2, source jitter for paired transitions"));
}

// USB 2.0 section 7.1.13.1.1, table 7-9.
#[test]
fn an_se0_more_than_2_ns_early_is_a_finding() {
    let states = states(&[Pid::Ack.byte()]);
    let se0 = states.len() as u64 - 3;
    let shift = move |bit| if bit == se0 { -2100 } else { 0 };
    let found = finding(|sim, bench, pins| transmit(sim, bench, pins, BIT_RATE, states, shift));
    assert_eq!(
        found,
        (FindingKind::Protocol, "USB TFDEOP, source jitter from a transition to the SE0 of an EOP")
    );
}

// USB 2.0 section 7.1.11, table 7-9.
#[test]
fn a_data_rate_under_11_97_mb_s_is_a_finding() {
    let packet = Packet::Data { pid: DataPid::Data0, data: vec![0; 16] }.to_bytes();
    let found =
        finding(|sim, bench, pins| transmit(sim, bench, pins, 11_960_000, states(&packet), |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "USB TFDRATE, the full-speed data rate"));
}

// USB 2.0 section 7.1.11, table 7-9.
#[test]
fn a_data_rate_over_12_03_mb_s_is_a_finding() {
    let packet = Packet::Data { pid: DataPid::Data0, data: vec![0; 16] }.to_bytes();
    let found =
        finding(|sim, bench, pins| transmit(sim, bench, pins, 12_040_000, states(&packet), |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "USB TFDRATE, the full-speed data rate"));
}

// USB 2.0 section 7.1.11, table 7-9.
#[test]
fn a_data_rate_within_0_25_percent_of_12_mb_s_is_within_tfdrate() {
    for hz in [11_975_000, 12_025_000] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let (pins, bench) = bus(&mut sim, rails);
        let packet = Packet::Data { pid: DataPid::Data0, data: vec![0; 16] };
        transmit(&mut sim, bench, pins, hz, states(&packet.to_bytes()), |_| 0);
        let device = device(&mut sim, bench, pins, 1, rails);
        assert_eq!(finish(&mut sim, &device), [Ok(packet)]);
    }
}

// USB 2.0 section 8.3.1, table 8-1.
#[test]
fn a_pid_that_full_speed_has_no_use_for_is_not_modelled() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    host(&mut sim, bench, pins, vec![vec![Pid::Ping.byte(), 0x00, 0x10]], rails);
    device(&mut sim, bench, pins, 1, rails);
    let what = "a USB PING token, which only high speed uses";
    assert_eq!(sim.run_until(Time::from_ms(1)), Err(unmodelled_in("U2", what)));
}

#[test]
fn receiving_on_a_floating_bus_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let pins = Pins { dp: sim.net_add("D+"), dm: sim.net_add("D-") };
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    device(&mut sim, bench, pins, 1, rails);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
        sim.run_until(Time::from_ms(1))
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::FloatingInput, "a USB device"));
}

#[test]
fn two_transceivers_that_send_at_once_contend() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    host(&mut sim, bench, pins, vec![setup().to_bytes()], rails);
    let mut device = transceiver(&mut sim, pins, Role::Device, "a USB device", rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.until(START + bit(4)).await;
        device.send(&Packet::Handshake(HandshakePid::Nak)).await;
    });
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, .. }, .. }) =
        sim.run_until(Time::from_ms(1))
    else {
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
    bench: ComponentId,
    pins: Pins,
    role: Role,
    packet: Packet,
    rails: Rails,
) -> Task<(Option<Result<Packet, PacketError>>, Time)> {
    let mut asker = transceiver(sim, pins, role, "a USB asker", rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        asker.send(&packet).await;
        let response = asker.response_receive().await;
        (response, cx.now() - asker.last_end().expect("sent"))
    })
}

/// A transceiver at the `role` end that takes a packet and answers with
/// `response`, starting `after` half bit times after the packet's end.
fn answer(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    role: Role,
    response: Packet,
    after: u64,
    rails: Rails,
) {
    let mut answerer = transceiver(sim, pins, role, "a USB answerer", rails);
    sim.build(bench).spawn(move |cx| async move {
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
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let asker = ask(&mut sim, bench, pins, Role::Host, in_token(), rails);
    let mut device = transceiver(&mut sim, pins, Role::Device, "a USB device", rails);
    let started = sim.build(bench).spawn(move |_| async move {
        device.receive().await.expect("a token");
        let end = device.last_end().expect("received");
        device.send_next(&nak()).await;
        // The NAK's SYNC, PID and EOP are 19 bit times.
        device.last_end().expect("sent") - bit(18) - end
    });
    let (response, _) = finish(&mut sim, &asker);
    assert_eq!(response, Some(Ok(nak())));
    assert_eq!(sim.result_take(&started), Some(bit(2)));
}

// USB 2.0 section 7.1.18.1.
#[test]
fn a_device_response_6_5_bit_times_after_the_end_of_the_packet_is_in_time() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let asker = ask(&mut sim, bench, pins, Role::Host, in_token(), rails);
    answer(&mut sim, bench, pins, Role::Device, nak(), 13, rails);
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
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let data = Packet::Data { pid: DataPid::Data1, data: vec![1, 2, 3] };
    let asker = ask(&mut sim, bench, pins, Role::Device, data, rails);
    let ack = Packet::Handshake(HandshakePid::Ack);
    answer(&mut sim, bench, pins, Role::Host, ack.clone(), 15, rails);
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
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    ask(&mut sim, bench, pins, role, packet, rails);
    let other = if role == Role::Host { Role::Device } else { Role::Host };
    answer(&mut sim, bench, pins, other, response, after, rails);
    match sim.run_until(Time::from_ms(1)) {
        Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) => (kind, by),
        other => panic!("no finding but {other:?}"),
    }
}

// USB 2.0 section 7.1.19.1 and section 8.7.2.
#[test]
fn a_response_that_does_not_start_within_16_bit_times_times_out_then() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let asker = ask(&mut sim, bench, pins, Role::Host, in_token(), rails);
    assert_eq!(finish(&mut sim, &asker), (None, bit(16)));
}

// USB 2.0 section 7.1.19.1.
#[test]
fn a_response_that_starts_after_16_bit_times_is_not_taken() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let asker = ask(&mut sim, bench, pins, Role::Host, in_token(), rails);
    answer(&mut sim, bench, pins, Role::Device, nak(), 33, rails);
    assert_eq!(finish(&mut sim, &asker), (None, bit(16)));
}

// USB 2.0 section 7.1.18.1, table 7-14.
#[test]
fn a_packet_less_than_two_bit_times_after_the_end_of_the_last_is_a_finding() {
    // The second ACK's SYNC follows the J of the first's EOP at once.
    let ack = states(&[Pid::Ack.byte()]);
    let both = [ack.clone(), ack].concat();
    let found = finding(|sim, bench, pins| transmit(sim, bench, pins, BIT_RATE, both, |_| 0));
    assert_eq!(found, (FindingKind::Protocol, "USB TIPD, the inter-packet delay"));
}

/// How long the reset tests run: past a reset of 10 ms and what follows.
const RESET_END: Time = Time::from_ms(20);

/// A host that resets the bus from [`START`] for `span`, then sends a SETUP
/// token a microsecond later.
fn reset_then_setup(sim: &mut Sim, bench: ComponentId, pins: Pins, span: Time, rails: Rails) {
    let mut host = transceiver(sim, pins, Role::Host, "a USB host", rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        host.reset_send(span).await;
        cx.delay(Time::from_us(1)).await;
        host.send(&setup()).await;
    });
}

/// A device that takes two events, the second from `again` on, with when
/// it took each.
fn events(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    again: Time,
    rails: Rails,
) -> Task<[(Time, Event); 2]> {
    let mut device = transceiver(sim, pins, Role::Device, "a USB device", rails);
    sim.build(bench).spawn(move |cx| async move {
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
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    reset_then_setup(&mut sim, bench, pins, RESET, rails);
    let device = events(&mut sim, bench, pins, Time::ZERO, rails);
    let [(at, reset), (_, packet)] = finish_at(&mut sim, &device, RESET_END);
    assert_eq!((at - START, reset), (Time::from_ns(2500), Event::Reset));
    assert_eq!(packet, Event::Packet(Ok(setup())));
}

// USB 2.0 section 7.1.7.5, table 7-14.
#[test]
fn se0_shorter_than_2_5_us_is_no_reset() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    reset_then_setup(&mut sim, bench, pins, Time::from_ns(2400), rails);
    let mut device = transceiver(&mut sim, pins, Role::Device, "a USB device", rails);
    let device = sim.build(bench).spawn(move |_| async move { device.next_event().await });
    assert_eq!(finish_at(&mut sim, &device, RESET_END), Event::Packet(Ok(setup())));
}

// USB 2.0 section 7.1.7.5, table 7-13.
#[test]
fn a_reset_shorter_than_10_ms_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    reset_then_setup(&mut sim, bench, pins, RESET - Time::from_ns(1), rails);
    events(&mut sim, bench, pins, Time::ZERO, rails);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
        sim.run_until(RESET_END)
    else {
        panic!("no finding");
    };
    assert_eq!((kind, by), (FindingKind::Protocol, "USB TDRST, the duration of a reset"));
}

// USB 2.0 section 7.1.7.5, table 7-13.
#[test]
fn a_short_reset_is_a_finding_even_when_the_device_looks_again_after_it() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    reset_then_setup(&mut sim, bench, pins, Time::from_ms(5), rails);
    events(&mut sim, bench, pins, Time::from_ms(8), rails);
    let Err(Fault::Component { fault: ComponentFault::Finding { by, time, .. }, .. }) =
        sim.run_until(RESET_END)
    else {
        panic!("no finding");
    };
    assert_eq!(by, "USB TDRST, the duration of a reset");
    assert_eq!(time, START + Time::from_ms(5), "found at the end of the reset");
}

#[test]
fn receiving_passes_over_a_reset() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    reset_then_setup(&mut sim, bench, pins, RESET, rails);
    let device = device(&mut sim, bench, pins, 1, rails);
    assert_eq!(finish_at(&mut sim, &device, RESET_END), [Ok(setup())]);
}

// USB 2.0 section 7.1.7.3, table 7-13.
#[test]
fn se0_of_2_5_us_at_a_host_is_a_disconnect_which_is_not_modelled() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let mut device = transceiver(&mut sim, pins, Role::Device, "a USB device", rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.until(START).await;
        device.reset_send(Time::from_us(3)).await;
    });
    let mut host = transceiver(&mut sim, pins, Role::Host, "a USB host", rails);
    sim.build(bench).spawn(move |_| async move { host.next_event().await });
    assert_eq!(sim.run_until(RESET_END), Err(unmodelled_in("U1", "a USB disconnect")));
}

/// How long the suspend and resume tests run: past 20 ms of resume
/// signalling from a few milliseconds in, and what follows.
const RESUME_END: Time = Time::from_ms(40);

/// A transceiver at the end that `role` says, which takes `count` events,
/// with when it took each.
fn listener(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    role: Role,
    count: usize,
    rails: Rails,
) -> Task<Vec<(Time, Event)>> {
    let mut transceiver = transceiver(sim, pins, role, "a USB listener", rails);
    sim.build(bench).spawn(move |cx| async move {
        let mut events = Vec::new();
        for _ in 0..count {
            let event = transceiver.next_event().await;
            events.push((cx.now(), event));
        }
        events
    })
}

/// What the run until [`RESUME_END`] stops with a finding for.
fn found_by(sim: &mut Sim) -> &'static str {
    match sim.run_until(RESUME_END) {
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::Protocol, by, .. },
            ..
        }) => by,
        other => panic!("no finding but {other:?}"),
    }
}

/// Drive K from `at` for `span`, then `end`, each state for its span, then
/// let go: resume signalling of any shape.
fn resume_shaped(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    at: Time,
    span: Time,
    end: Vec<(LineState, Time)>,
) {
    let mut bench = sim.build(bench);
    let (mut dp, mut dm) = (
        Out::new(&mut bench, pins.dp, Electrical::PLACEHOLDER),
        Out::new(&mut bench, pins.dm, Electrical::PLACEHOLDER),
    );
    bench.spawn(move |cx| async move {
        cx.until(at).await;
        for (state, span) in [(LineState::K, span)].into_iter().chain(end) {
            dp.set(matches!(state, LineState::J | LineState::Se1));
            dm.set(matches!(state, LineState::K | LineState::Se1));
            cx.delay(span).await;
        }
        dp.release();
        dm.release();
    });
}

/// A host that resumes the bus at `at` for `span`, then sends a SETUP
/// token a microsecond later.
fn resume_then_setup(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    at: Time,
    span: Time,
    rails: Rails,
) {
    let mut host = transceiver(sim, pins, Role::Host, "a USB host", rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.until(at).await;
        host.resume_send(span).await;
        cx.delay(Time::from_us(1)).await;
        host.send(&setup()).await;
    });
}

// USB 2.0 section 7.1.7.6.
#[test]
fn a_bus_idle_for_3_ms_suspends() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let device = listener(&mut sim, bench, pins, Role::Device, 1, rails);
    assert_eq!(finish_at(&mut sim, &device, RESUME_END), [(Time::from_ms(3), Event::Suspend)]);
}

// USB 2.0 section 7.1.7.6.
#[test]
fn a_packet_every_millisecond_keeps_the_bus_from_suspending() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let mut host = transceiver(&mut sim, pins, Role::Host, "a USB host", rails);
    let host = sim.build(bench).spawn(move |cx| async move {
        for frame in 1..=4 {
            cx.until(Time::from_ms(frame)).await;
            host.send(&Packet::Sof { frame: frame as u16 }).await;
        }
        host.last_end().expect("sent")
    });
    let device = listener(&mut sim, bench, pins, Role::Device, 5, rails);
    let events = finish_at(&mut sim, &device, RESUME_END);
    let last_end = sim.result_take(&host).expect("the host is done");
    assert!(events[..4].iter().all(|(_, event)| matches!(event, Event::Packet(Ok(_)))));
    assert_eq!(events[4], (last_end + Time::from_ms(3), Event::Suspend));
}

// USB 2.0 section 7.1.7.7, table 7-13 and table 7-10.
#[test]
fn a_host_resumes_a_suspended_device_with_20_ms_of_k_and_a_low_speed_eop() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let at = Time::from_ms(5);
    resume_then_setup(&mut sim, bench, pins, at, Time::from_ms(20), rails);
    let device = listener(&mut sim, bench, pins, Role::Device, 3, rails);
    let events = finish_at(&mut sim, &device, RESUME_END);
    assert_eq!(events[0], (Time::from_ms(3), Event::Suspend));
    assert_eq!(events[1], (at + bit(8), Event::Resume), "K longer than a packet holds a state");
    assert_eq!(events[2].1, Event::Packet(Ok(setup())));
}

/// The context of a peripheral whose clock is stopped until `starts`, so that
/// its waits for a time hold until then.
#[derive(Clone, Copy)]
struct Stopped {
    cx: TaskCx,
    starts: Time,
}

impl Context for Stopped {
    fn now(&self) -> Time {
        self.cx.now()
    }

    fn nets<T>(&self, read: impl FnOnce(&Nets) -> T) -> T {
        self.cx.nets(read)
    }

    fn drive(&self, driver: DriverId, drive: Drive) {
        self.cx.drive(driver, drive);
    }

    fn report(&self, finding: Finding<()>) {
        self.cx.report(finding);
    }

    fn unmodelled(&self, what: &'static str) {
        Context::unmodelled(&self.cx, what);
    }

    fn until(&self, time: Time) -> impl Future<Output = ()> + Send {
        self.cx.until(time.max(self.starts))
    }

    fn changed(&self, net: NetId) -> impl Future<Output = ()> + Send {
        self.cx.changed(net)
    }
}

/// A device whose clock is stopped does not see the time pass, but the bus has
/// been idle, or in K, for as long as the next change shows. So a resume is not
/// taken for a packet: USB 2.0 sections 7.1.7.6 and 7.1.7.7.
#[test]
fn a_suspend_and_a_resume_are_told_from_a_packet_after_a_stopped_clock() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let (at, span) = (Time::from_ms(5), Time::from_ms(20));
    resume_then_setup(&mut sim, bench, pins, at, span, rails);
    let component = sim.component_add("U2", None);
    sim.rails_set(component, rails);
    let mut builder = sim.build(component);
    let connection = Connection::new(&mut builder, pins, "a USB device");
    let device = builder.spawn(move |cx| async move {
        let cx = Stopped { cx, starts: at + span + Time::from_us(1) };
        let mut device = Transceiver::connect(cx, connection, Role::Device);
        let mut events = Vec::new();
        for _ in 0..3 {
            events.push(device.next_event().await);
        }
        events
    });
    let events = finish_at(&mut sim, &device, RESUME_END);
    assert_eq!(events, [Event::Suspend, Event::Resume, Event::Packet(Ok(setup()))]);
}

// USB 2.0 section 7.1.7.7, table 7-13.
#[test]
fn resume_signalling_from_a_host_shorter_than_20_ms_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    resume_then_setup(
        &mut sim,
        bench,
        pins,
        Time::from_ms(5),
        Time::from_ms(20) - Time::from_ns(1),
        rails,
    );
    listener(&mut sim, bench, pins, Role::Device, 3, rails);
    let by = "USB TDRSMDN, the duration of resume signalling from the host";
    assert_eq!(found_by(&mut sim), by);
}

// USB 2.0 section 7.1.7.7.
#[test]
fn resume_signalling_that_does_not_end_with_a_low_speed_eop_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    resume_shaped(&mut sim, bench, pins, Time::from_ms(5), Time::from_ms(20), vec![]);
    listener(&mut sim, bench, pins, Role::Device, 3, rails);
    let by = "USB, resume signalling that does not end with a low-speed EOP";
    assert_eq!(found_by(&mut sim), by);
}

// USB 2.0 section 7.1.7.7, table 7-10.
#[test]
fn a_low_speed_eop_whose_se0_is_shorter_than_1_25_us_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let end = vec![(LineState::Se0, Time::from_ns(1249)), (LineState::J, Time::from_ns(667))];
    resume_shaped(&mut sim, bench, pins, Time::from_ms(5), Time::from_ms(20), end);
    listener(&mut sim, bench, pins, Role::Device, 3, rails);
    let by = "USB TLEOPT, the SE0 of the low-speed EOP that ends resume signalling";
    assert_eq!(found_by(&mut sim), by);
}

// USB 2.0 section 7.1.7.6 and section 7.1.7.7.
#[test]
fn a_packet_on_a_suspended_bus_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let mut host = transceiver(&mut sim, pins, Role::Host, "a USB host", rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.until(Time::from_ms(4)).await;
        host.send(&Packet::Sof { frame: 4 }).await;
    });
    listener(&mut sim, bench, pins, Role::Device, 2, rails);
    let by = "USB, signalling on a suspended bus that is neither resume nor reset";
    assert_eq!(found_by(&mut sim), by);
}

// USB 2.0 section 7.1.7.5.
#[test]
fn a_reset_wakes_a_suspended_device() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let mut host = transceiver(&mut sim, pins, Role::Host, "a USB host", rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.until(Time::from_ms(4)).await;
        host.reset_send(RESET).await;
        cx.delay(Time::from_us(1)).await;
        host.send(&setup()).await;
    });
    let device = listener(&mut sim, bench, pins, Role::Device, 3, rails);
    let events: Vec<Event> =
        finish_at(&mut sim, &device, RESUME_END).into_iter().map(|(_, event)| event).collect();
    assert_eq!(events, [Event::Suspend, Event::Reset, Event::Packet(Ok(setup()))]);
}

/// A device that wakes its host at `at` for `span`, and then takes the
/// next event, which the host sends a SETUP token for after its own
/// resume signalling.
fn remote_wakeup(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    at: Time,
    span: Time,
    rails: Rails,
) -> Task<Event> {
    let mut device = transceiver(sim, pins, Role::Device, "a USB device", rails);
    sim.build(bench).spawn(move |cx| async move {
        cx.until(at).await;
        device.resume_send(span).await;
        device.next_event().await
    })
}

// USB 2.0 section 7.1.7.7, table 7-13 and table 7-14.
#[test]
fn a_host_takes_over_the_resume_signalling_of_a_device_that_wakes_it() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    let at = Time::from_ms(5);
    let device = remote_wakeup(&mut sim, bench, pins, at, Time::from_ms(2), rails);
    let mut host = transceiver(&mut sim, pins, Role::Host, "a USB host", rails);
    let host = sim.build(bench).spawn(move |cx| async move {
        let suspend = host.next_event().await;
        let resume = host.next_event().await;
        let heard = cx.now();
        // The host takes over within 1 ms (TURSM), while the device still
        // drives K.
        cx.delay(Time::from_us(100)).await;
        host.resume_send(Time::from_ms(20)).await;
        cx.delay(Time::from_us(1)).await;
        host.send(&setup()).await;
        (suspend, resume, heard)
    });
    assert_eq!(sim.run_until(RESUME_END), Ok(Stop::Deadline));
    let host = sim.result_take(&host).expect("the host is done");
    assert_eq!(host, (Event::Suspend, Event::Resume, at + bit(8)));
    assert_eq!(sim.result_take(&device), Some(Event::Packet(Ok(setup()))));
}

// USB 2.0 section 7.1.7.7, table 7-14.
#[test]
fn a_device_can_end_remote_wakeup_by_an_event_of_its_own() {
    for (end, is_long) in [(Time::from_ms(7), false), (Time::from_ms(21), true)] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let (pins, bench) = bus(&mut sim, rails);
        let mut device = transceiver(&mut sim, pins, Role::Device, "a USB device", rails);
        sim.build(bench).spawn(move |cx| async move {
            cx.until(Time::from_ms(5)).await;
            device.resume_send_until(cx.until(end)).await;
        });
        let mut host = transceiver(&mut sim, pins, Role::Host, "a USB host", rails);
        sim.build(bench).spawn(move |_| async move {
            assert_eq!(host.next_event().await, Event::Suspend);
            assert_eq!(host.next_event().await, Event::Resume);
            host.resume_send(Time::from_ms(20)).await;
        });
        if is_long {
            let by = "USB TDRSMUP, the duration of remote wakeup signalling";
            assert_eq!(found_by(&mut sim), by);
        } else {
            assert_eq!(sim.run_until(RESUME_END), Ok(Stop::Deadline));
        }
    }
}

// USB 2.0 section 7.1.7.7, table 7-14.
#[test]
fn a_device_that_wakes_its_host_before_5_ms_of_idle_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    remote_wakeup(
        &mut sim,
        bench,
        pins,
        Time::from_ms(5) - Time::from_ns(1),
        Time::from_ms(2),
        rails,
    );
    listener(&mut sim, bench, pins, Role::Host, 2, rails);
    assert_eq!(found_by(&mut sim), "USB TWTRSM, the idle time before remote wakeup");
}

// USB 2.0 section 7.1.7.7, table 7-14.
#[test]
fn remote_wakeup_shorter_than_1_ms_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    remote_wakeup(
        &mut sim,
        bench,
        pins,
        Time::from_ms(5),
        Time::from_ms(1) - Time::from_ns(1),
        rails,
    );
    assert_eq!(found_by(&mut sim), "USB TDRSMUP, the duration of remote wakeup signalling");
}

// USB 2.0 section 7.1.7.7, table 7-14.
#[test]
fn remote_wakeup_longer_than_15_ms_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    remote_wakeup(
        &mut sim,
        bench,
        pins,
        Time::from_ms(5),
        Time::from_ms(15) + Time::from_ns(1),
        rails,
    );
    assert_eq!(found_by(&mut sim), "USB TDRSMUP, the duration of remote wakeup signalling");
}

// USB 2.0 section 7.1.7.7, table 7-13.
#[test]
fn a_remote_wakeup_that_the_host_does_not_take_over_is_a_finding() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let (pins, bench) = bus(&mut sim, rails);
    remote_wakeup(&mut sim, bench, pins, Time::from_ms(5), Time::from_ms(2), rails);
    let by = "USB TDRSMDN, the duration of resume signalling from the host";
    assert_eq!(found_by(&mut sim), by);
}
