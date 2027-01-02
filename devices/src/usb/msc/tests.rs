//! Tests of a disk's host against a device on the bus layer, whose answers
//! each test gives. They cite BOT and SCSI as [`msc`](super) does.

use std::collections::{BTreeMap, VecDeque};

use microsim_core::sim::{Sim, State, Task, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_proto::usb::packet::{DataPid, TokenPid};
use microsim_proto::usb::transaction::{Direction, Endpoint, Function, InReply, OutReply, Reset};

use super::*;
use crate::usb::descriptor::Device;
use crate::usb::descriptor::tests::DEVICE;
use crate::usb::tests::{ADDRESS, bus, finish};
use crate::usb::{Enumerated, Host, TransferError};

/// A configuration of value 1 with a disk (BOT section 4).
const CONFIGURATION: [u8; 32] = [
    9, 2, 32, 0, 1, 1, 0, 0x80, 50, // configuration
    9, 4, 0, 0, 2, 8, 6, 0x50, 0, // interface 0
    7, 5, 0x01, 2, 64, 0, 0, // endpoint 1 OUT, bulk
    7, 5, 0x82, 2, 64, 0, 0, // endpoint 2 IN, bulk
];

/// Where the fields that tests change are.
const SUBCLASS: usize = 9 + 6;
const IN_ATTRIBUTES: usize = 25 + 3;

fn with(index: usize, value: u8) -> Configuration {
    let mut bytes = CONFIGURATION;
    bytes[index] = value;
    Configuration::parse(&bytes).expect("well-formed")
}

// BOT table 4.5: class 08h and protocol 50h. The subclass 06h is that of SCSI
// commands.
#[test]
fn a_disk_has_scsi_commands_over_the_bulk_only_transport() {
    let configuration = Configuration::parse(&CONFIGURATION).expect("well-formed");
    let storage = MassStorage::find(&configuration).expect("well-formed").expect("a disk");
    assert_eq!(storage.interface, 0);
    assert_eq!((storage.data_out.address, storage.data_in.address), (0x01, 0x82));
    assert_eq!(MassStorage::find(&with(SUBCLASS, 4)), Ok(None));
}

// BOT section 4.4: "The device shall support at least three endpoints: Control,
// Bulk-In and Bulk-Out."
#[test]
fn a_disk_has_a_pair_of_bulk_endpoints() {
    let what = "USB mass storage, a Bulk-Only interface without a pair of bulk endpoints";
    assert_eq!(MassStorage::find(&with(IN_ATTRIBUTES, 3)), Err(Malformed(what)));
}

/// How the device goes about a command.
#[derive(Clone, Default)]
struct Turn {
    /// The device halts the endpoint instead of taking the command.
    is_refused: bool,
    data: Vec<u8>,
    /// After the data for the host.
    halts_in: bool,
    /// Instead of the packet with this number from the host.
    halts_out: Option<usize>,
    /// bCSWStatus and dCSWDataResidue.
    status: u8,
    residue: u32,
    /// The status has another tag than the command.
    is_mistagged: bool,
}

/// What the device saw.
#[derive(Default)]
struct Seen {
    commands: Vec<Vec<u8>>,
    data: Vec<u8>,
    /// The requests on endpoint 0.
    requests: Vec<[u8; 8]>,
}

const SET_CONFIGURATION: [u8; 8] = [0x00, 9, 1, 0, 0, 0, 0, 0];
const RESET: [u8; 8] = [0x21, 0xFF, 0, 0, 0, 0, 0, 0];
/// CLEAR_FEATURE(ENDPOINT_HALT) (USB 2.0 section 9.4.1).
const CLEAR_IN: [u8; 8] = [0x02, 1, 0, 0, 0x82, 0, 0, 0];
const CLEAR_OUT: [u8; 8] = [0x02, 1, 0, 0, 0x01, 0, 0, 0];

/// The packets for the host for a command with `wrapper`.
fn replies(turn: &Turn, wrapper: &[u8]) -> VecDeque<InReply> {
    let mut replies: VecDeque<_> =
        turn.data.chunks(64).map(|packet| InReply::Data(packet.to_vec())).collect();
    if turn.halts_in {
        replies.push_back(InReply::Stall);
    }
    let mut status = vec![0x55, 0x53, 0x42, 0x53];
    status.extend(&wrapper[4..8]);
    status[4] ^= u8::from(turn.is_mistagged);
    status.extend(turn.residue.to_le_bytes());
    status.push(turn.status);
    replies.push_back(InReply::Data(status));
    replies
}

/// Be the device, which goes about each command as the next of `turns`.
async fn device(mut function: Function, mut turns: VecDeque<Turn>, mut seen: State<Seen>) {
    assert_eq!(function.token().await, Err(Reset));
    function.address_set(ADDRESS);
    let mut request = [0; 8];
    let mut to_host = VecDeque::new();
    // The packets that are to come from the host, and which of them halts.
    let (mut left, mut halt) = (0, None);
    loop {
        match function.token().await.expect("one reset") {
            (TokenPid::Setup, 0) => {
                if let Some(taken) = function.setup(0).await {
                    request = taken.try_into().expect("eight bytes");
                    seen.with(|seen| seen.requests.push(request));
                }
            }
            (TokenPid::In, 0) => {
                if function.r#in(0, InReply::Data(Vec::new())).await {
                    let halted = |clear| request == SET_CONFIGURATION || request == clear;
                    if halted(CLEAR_OUT) {
                        function.toggle_set(1, Direction::Out, DataPid::Data0);
                    }
                    if halted(CLEAR_IN) {
                        function.toggle_set(2, Direction::In, DataPid::Data0);
                    }
                }
            }
            (TokenPid::Out, 1) if left > 0 => {
                left -= 1;
                if halt == Some(0) {
                    left = 0;
                    function.out(1, OutReply::Stall).await;
                } else if let Some(data) = function.out(1, OutReply::Accept).await {
                    seen.with(|seen| seen.data.extend(data));
                }
                halt = halt.map(|packets: usize| packets.wrapping_sub(1));
            }
            (TokenPid::Out, 1) => {
                let turn = turns.pop_front().expect("a turn for each command");
                if turn.is_refused {
                    function.out(1, OutReply::Stall).await;
                    continue;
                }
                let wrapper = function.out(1, OutReply::Accept).await.expect("a command");
                to_host = replies(&turn, &wrapper);
                let length = u32::from_le_bytes(wrapper[8..12].try_into().expect("four bytes"));
                left = if wrapper[12] == 0 { length.div_ceil(64) } else { 0 };
                halt = turn.halts_out;
                seen.with(|seen| seen.commands.push(wrapper));
            }
            (TokenPid::In, 2) => {
                let reply = to_host.pop_front().unwrap_or(InReply::Nak);
                function.r#in(2, reply).await;
            }
            other => panic!("a token {other:?}"),
        }
    }
}

/// How the device goes about what [`Disk::open`] asks: it is a disk with 8
/// blocks of 512 bytes.
fn opening() -> Vec<Turn> {
    let mut inquiry = vec![0, 0x80, 4, 2, 31, 0, 0, 0];
    inquiry.extend(b"MICROSIMDisk            0.1 ");
    let capacity = vec![0, 0, 0, 7, 0, 0, 2, 0];
    [inquiry, vec![], capacity].map(|data| Turn { data, ..Turn::default() }).into()
}

/// A bus with a host that runs `test` with the disk of a device that goes about
/// the commands as `opening` and `turns` say.
fn bench<T, F>(
    turns: Vec<Turn>,
    test: impl FnOnce(Result<Disk, DiskError>) -> F + Send + 'static,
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
    let task = u1.spawn(|_| async move {
        host.reset().await;
        let device = Enumerated {
            control: Endpoint { max_packet: 8, ..Endpoint::new(ADDRESS, 0) },
            device: Device::parse(&DEVICE).expect("well-formed"),
            qualifier: None,
            configurations: vec![Configuration::parse(&CONFIGURATION).expect("well-formed")],
            language: None,
            strings: BTreeMap::new(),
        };
        test(Disk::open(&host, &device).await).await
    });
    let mut bench = sim.build(bench);
    let function = Function::new(&mut bench, pins, "a USB disk");
    let seen = bench.state(Seen::default());
    let record = seen.clone();
    bench.spawn(move |_| device(function, turns.into(), record));
    (sim, seen, task)
}

/// What `test` returns with an open disk, whose device goes about the commands
/// as `turns` say, and what the device saw after opening.
fn run<T, F>(turns: Vec<Turn>, test: impl FnOnce(Disk) -> F + Send + 'static) -> (T, Seen)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let turns = [opening(), turns].concat();
    let (mut sim, seen, task) = bench(turns, |disk| test(disk.expect("opened")));
    let result = finish(&mut sim, &task, Time::from_ms(100));
    let mut seen = sim.with_state(&seen, std::mem::take);
    assert_eq!(seen.requests.remove(0), SET_CONFIGURATION);
    seen.commands.drain(..3);
    (result, seen)
}

/// The sense data of a key, a code and a qualifier (SCSI table 27).
fn sense(key: u8, code: u8, qualifier: u8) -> Turn {
    let mut data = vec![0; 18];
    (data[0], data[2], data[7]) = (0x70, key, 10);
    (data[12], data[13]) = (code, qualifier);
    Turn { data, ..Turn::default() }
}

fn failed() -> Turn {
    Turn { status: 1, ..Turn::default() }
}

// BOT table 5.1, and SCSI tables 58, 202 and 119, with the command block padded
// with zeros. SCSI table 120: the last block's address and the block's length.
#[test]
fn opening_a_disk_reads_its_capacity() {
    let (mut sim, seen, task) = bench(opening(), |disk| async move {
        let disk = disk.expect("opened");
        (disk.block_count(), disk.block_size())
    });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(100)), (8, 512));
    let wrapper = |tag: u8, length: u8, flags: u8, command: &[u8]| {
        let mut wrapper = b"USBC".to_vec();
        wrapper.extend([tag, 0, 0, 0, length, 0, 0, 0, flags, 0, command.len() as u8]);
        wrapper.extend(command);
        wrapper.resize(31, 0);
        wrapper
    };
    let expected = [
        wrapper(1, 36, 0x80, &[0x12, 0, 0, 0, 36, 0]),
        wrapper(2, 0, 0, &[0; 6]),
        wrapper(3, 8, 0x80, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
    ];
    assert_eq!(sim.with_state(&seen, |seen| seen.commands.clone()), expected);
}

// SCSI table 97: the block's address and their number, both with the most
// significant byte first.
#[test]
fn a_disk_reads_blocks() {
    let data: Vec<u8> = (0..1024u32).map(|n| (n * 7) as u8).collect();
    let turn = Turn { data: data.clone(), ..Turn::default() };
    let (read, seen) = run(vec![turn], |mut disk| async move { disk.read(0x0102_0304, 2).await });
    assert_eq!(read, Ok(data));
    let command = &seen.commands[0];
    assert_eq!(command[8..15], [0, 4, 0, 0, 0x80, 0, 10]);
    assert_eq!(command[15..25], [0x28, 0, 1, 2, 3, 4, 0, 0, 2, 0]);
}

// SCSI table 216.
#[test]
fn a_disk_writes_blocks() {
    let data: Vec<u8> = (0..512u32).map(|n| (n * 3) as u8).collect();
    let written = data.clone();
    let turns = vec![Turn::default()];
    let (result, seen) = run(turns, |mut disk| async move { disk.write(5, &written).await });
    assert_eq!((result, seen.data), (Ok(()), data));
    let command = &seen.commands[0];
    assert_eq!(command[8..15], [0, 2, 0, 0, 0, 0, 10]);
    assert_eq!(command[15..25], [0x2A, 0, 0, 0, 0, 5, 0, 0, 1, 0]);
}

// SCSI table 28: "UNIT ATTENTION: Indicates that a unit attention condition has
// been established".
#[test]
fn opening_a_disk_asks_again_after_a_unit_attention() {
    let mut turns = opening();
    turns.splice(1..1, [failed(), sense(6, 0x28, 0)]);
    let (mut sim, _, task) =
        bench(turns, |disk| async move { disk.map(|disk| disk.block_count()) });
    assert_eq!(finish(&mut sim, &task, Time::from_ms(100)), Ok(8));
}

// BOT section 6.6.4: bCSWStatus is 01h for a command that failed. SCSI table
// 203: NOT READY with MEDIUM NOT PRESENT, 3Ah.
#[test]
fn a_command_that_fails_gives_the_sense_data() {
    let turns = vec![failed(), sense(2, 0x3A, 0)];
    let (result, seen) = run(turns, |mut disk| async move { disk.ready_test().await });
    assert_eq!(result, Err(DiskError::Sense(Sense { key: 2, code: 0x3A, qualifier: 0 })));
    assert_eq!(seen.commands[1][15..21], [0x03, 0, 0, 0, 18, 0]);
    assert_eq!(seen.requests, [[0; 8]; 0]);
}

// BOT section 6.7.2, case 5: a device with less data than the host expects may
// halt the Bulk-In endpoint after it, and returns the difference as the
// residue. BOT figure 2: the host clears the halt and reads the status.
#[test]
fn a_device_may_halt_the_endpoint_after_less_data() {
    let turn = Turn { data: vec![1; 64], halts_in: true, residue: 136, ..Turn::default() };
    let (reply, seen) =
        run(vec![turn], |mut disk| async move { disk.command(&[0x12], Data::In(200)).await });
    assert_eq!(reply, Ok(Reply { data: vec![1; 64], is_passed: true, residue: 136 }));
    assert_eq!(seen.requests, [CLEAR_IN]);
}

// BOT section 5.3.2: "the device may terminate the command by STALLing the
// endpoint in use".
#[test]
fn a_device_may_halt_the_endpoint_instead_of_taking_data() {
    let turn = Turn { halts_out: Some(1), status: 1, residue: 448, ..Turn::default() };
    let turns = vec![turn, sense(3, 0x0C, 0)];
    let (result, seen) = run(turns, |mut disk| async move { disk.write(0, &[7; 512]).await });
    assert_eq!(result, Err(DiskError::Sense(Sense { key: 3, code: 0x0C, qualifier: 0 })));
    assert_eq!((seen.data, seen.requests), (vec![7; 64], vec![CLEAR_OUT]));
}

// BOT section 5.2: the residue is "the difference between the amount of data
// expected" and "the actual amount of relevant data".
#[test]
fn blocks_that_the_device_did_not_process_are_an_error() {
    let turn = Turn { data: vec![0; 512], residue: 100, ..Turn::default() };
    let (result, _) = run(vec![turn], |mut disk| async move { disk.read(0, 1).await });
    assert_eq!(result, Err(DiskError::Residue(100)));
}

// BOT section 5.3.3.1: "The host shall perform a Reset Recovery when Phase
// Error status is returned in the CSW", which section 5.3.4 gives the order of.
// The endpoints work again after it.
#[test]
fn a_phase_error_resets_the_device() {
    let turns = vec![Turn { status: 2, ..Turn::default() }, Turn::default()];
    let (results, seen) =
        run(turns, |mut disk| async move { [disk.ready_test().await, disk.ready_test().await] });
    assert_eq!(results, [Err(DiskError::Phase), Ok(())]);
    assert_eq!(seen.requests, [RESET, CLEAR_IN, CLEAR_OUT]);
}

// BOT section 5.3.1: "If the host detects a STALL of the Bulk-Out endpoint
// during command transport, the host shall respond with a Reset Recovery".
#[test]
fn a_device_that_refuses_a_command_is_reset() {
    let turns = vec![Turn { is_refused: true, ..Turn::default() }];
    let (result, seen) = run(turns, |mut disk| async move { disk.ready_test().await });
    assert_eq!(result, Err(DiskError::Transfer(TransferError::Stall)));
    assert_eq!(seen.requests, [RESET, CLEAR_IN, CLEAR_OUT]);
}

/// What `turn` for a TEST UNIT READY is found to be.
fn found_by(turn: Turn) -> &'static str {
    let (mut sim, ..) = bench([opening(), vec![turn]].concat(), |disk| async move {
        disk.expect("opened").ready_test().await
    });
    match sim.run_until(Time::from_ms(100)) {
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::Protocol, by, .. },
            ..
        }) => by,
        other => panic!("no finding but {other:?}"),
    }
}

// BOT section 6.3.1: "the dCSWTag matches the dCBWTag from the corresponding
// CBW".
#[test]
fn a_status_with_another_tag_is_a_finding() {
    let turn = Turn { is_mistagged: true, ..Turn::default() };
    assert_eq!(found_by(turn), "USB mass storage, a command status wrapper that is not valid");
}

// BOT table 5.3 and section 6.3.2: "the dCSWDataResidue is less than or equal
// to dCBWDataTransferLength".
#[test]
fn a_status_that_is_reserved_or_has_too_large_a_residue_is_a_finding() {
    let what = "USB mass storage, a command status wrapper that is not meaningful";
    assert_eq!(found_by(Turn { status: 3, ..Turn::default() }), what);
    assert_eq!(found_by(Turn { residue: 1, ..Turn::default() }), what);
}
