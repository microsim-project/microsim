//! Channels and the scheduler.

use super::*;

const US: fn(u64) -> Time = Time::from_us;

fn bytes(count: u8) -> Vec<u8> {
    (0..count).collect()
}

fn data1(data: Vec<u8>) -> Reply {
    Reply::Data(DataPid::Data1, data)
}

/// USB_CHEPnR of a channel for the device's endpoint `n`.
const fn to(kind: u32, n: u32) -> u32 {
    kind | ADDRESS | n
}

/// Section 71.6.7 of SETUP: "set by the software to send a SETUP transaction",
/// and "cleared by hardware when the SETUP transaction is acknowledged". Both
/// toggles are then 1 (DTOGRX and DTOGTX).
#[test]
fn a_setup_sends_eight_bytes_as_data0() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Ack]);
    b.load(0, 0, &bytes(8)).chep_set(0, to(CONTROL, 0) | SETUP | DTOGTX | tx(VALID)).pass(US(50));
    let seen = b.seen();
    assert_eq!(seen.len(), 1);
    assert_eq!((seen[0].pid, seen[0].to), (TokenPid::Setup, (5, 0)));
    assert_eq!(seen[0].data, Some((DataPid::Data0, bytes(8))));
    assert_eq!(b.chep(0), to(CONTROL, 0) | VTTX | DTOGTX | DTOGRX);
    // Section 71.6.2: DIR is 0 for VTTX.
    assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF | ERR), CTR);
    // The data stage starts with DATA1, and so does the status stage.
    b.replies([data1(bytes(18)), Reply::Ack]);
    b.describe(0, 1, 0).chep_set(0, to(CONTROL, 0) | DTOGTX | DTOGRX | rx(VALID)).pass(US(50));
    assert_eq!(b.chep(0), to(CONTROL, 0) | VTRX | DTOGTX);
    assert_eq!(b.read(reg::ISTR) & (CTR | DIR | 0xF), CTR | DIR);
    assert_eq!(b.unload(0, 1), bytes(18));
    b.load(0, 0, &[]).chep_set(0, to(CONTROL, 0) | DTOGTX | tx(VALID)).pass(US(50));
    assert_eq!(b.seen()[2].data, Some((DataPid::Data1, vec![])));
    assert_eq!(b.chep(0), to(CONTROL, 0) | VTTX);
}

/// SETUP "changes its value only for control endpoints".
#[test]
fn only_a_control_channel_has_setup() {
    let mut b = HostBench::ready(Speed::Full);
    b.set(reg::CHEP0R + 4, to(BULK, 1) | SETUP).set(reg::CHEP0R + 8, to(CONTROL, 2) | SETUP);
    assert_eq!((b.chep(1), b.chep(2)), (to(BULK, 1), to(CONTROL, 2) | SETUP));
}

/// Section 71.6.7: DISABLE "is reported in case of ACK acknowledge is received
/// on a single-buffer channel", and the toggle changes.
#[test]
fn an_acknowledged_transaction_disables_the_channel() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Ack, data1(bytes(3))]);
    b.load(1, 0, &bytes(64)).chep_set(1, to(BULK, 2) | tx(VALID)).pass(US(80));
    assert_eq!(b.chep(1), to(BULK, 2) | VTTX | DTOGTX);
    b.describe(3, 1, 0).chep_set(3, to(BULK, 4) | DTOGRX | rx(VALID)).pass(US(80));
    assert_eq!(b.chep(3), to(BULK, 4) | VTRX);
    assert_eq!((b.count(3, 1), b.unload(3, 1)), (3, bytes(3)));
    assert_eq!(b.tokens(), [(TokenPid::Out, 2), (TokenPid::In, 4)]);
    assert!(b.seen()[1].is_acknowledged);
    // It asks for nothing more.
    b.pass(Time::from_ms(2));
    assert_eq!(b.seen().len(), 2);
}

/// Section 71.6.7: NAK "is moved to VALID by hardware at the start of the next
/// frame, or software can change it to immediately retry". The bit NAK counts
/// for firmware, which clears it.
#[test]
fn a_nak_is_tried_again_in_the_next_frame() {
    let mut b = HostBench::ready(Speed::Full);
    b.frame().describe(1, 1, 0).chep_set(1, to(BULK, 1) | rx(VALID)).pass(US(500));
    assert_eq!(b.chep(1), to(BULK, 1) | VTRX | NAKED | rx(NAK));
    assert_eq!(b.seen().len(), 1);
    b.chep_set(1, to(BULK, 1) | rx(VALID)).pass(US(50));
    assert_eq!(b.seen().len(), 2);
    b.replies([Reply::Data(DataPid::Data0, vec![7])]).chep_set(1, to(BULK, 1) | rx(NAK));
    b.pass(US(100));
    assert_eq!(b.seen().len(), 2);
    b.frame().pass(US(50));
    assert_eq!(b.seen().len(), 3);
    assert_eq!(b.chep(1), to(BULK, 1) | VTRX | DTOGRX);
    // An OUT does the same.
    b.load(2, 0, &[1]).chep_set(2, to(BULK, 2) | tx(VALID)).pass(US(50));
    assert_eq!(b.chep(2), to(BULK, 2) | VTTX | NAKED | tx(NAK));
}

/// "When in STALL state the channel behaves as disabled."
#[test]
fn a_stall_ends_the_transfer() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Stall, Reply::Stall]);
    b.load(1, 0, &[1]).chep_set(1, to(BULK, 1) | tx(VALID));
    b.describe(2, 1, 0).chep_set(2, to(BULK, 2) | rx(VALID)).pass(Time::from_ms(3));
    assert_eq!(b.chep(1), to(BULK, 1) | VTTX | tx(STALL));
    assert_eq!(b.chep(2), to(BULK, 2) | VTRX | rx(STALL));
    assert_eq!(b.seen().len(), 2);
}

/// Section 71.6.7: ERR_TX and ERR_RX are set with VTTX and VTRX, and
/// THREE_ERR_TX and THREE_ERR_RX "when 3 consecutive transaction errors
/// occurred", with what the last one was: a timeout, a CRC error, or a protocol
/// error. The host goes on until firmware disables the channel. All are cleared
/// by a write of 0.
#[test]
fn errors_say_what_they_were_after_three() {
    let mut crc = Packet::Data { pid: DataPid::Data0, data: vec![1, 2] }.to_bytes();
    crc[1] ^= 0x10;
    for (reply, code) in
        [(Reply::Nothing, 0b01), (Reply::Bytes(crc), 0b10), (Reply::Bytes(vec![0x55]), 0b11)]
    {
        let mut b = HostBench::ready(Speed::Full);
        b.mcu.sim.allow(FindingKind::Protocol);
        b.replies([reply.clone()]).describe(1, 1, 0).chep_set(1, to(BULK, 1) | rx(VALID));
        while b.chep(1) & VTRX == 0 {
            b.pass(US(1));
        }
        assert_eq!(b.chep(1), to(BULK, 1) | VTRX | ERR_RX | rx(VALID), "{reply:?}");
        assert_eq!(b.read(reg::ISTR) & (CTR | ERR), CTR | ERR);
        b.replies([reply.clone(), reply.clone()]);
        while b.seen().len() < 3 {
            b.pass(US(1));
        }
        b.pass(US(3));
        assert_eq!(b.chep(1) & THREE_ERR_RX, code << 29, "{reply:?}");
        // The device answers again.
        b.replies([Reply::Data(DataPid::Data0, vec![1])]).pass(US(50));
        b.chep_set(1, to(BULK, 1) | DTOGRX);
        assert_eq!(b.chep(1), to(BULK, 1) | DTOGRX);
    }
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Nothing, Reply::Nothing, Reply::Nothing, Reply::Nothing]);
    b.load(1, 0, &[1]).chep_set(1, to(BULK, 1) | tx(VALID));
    while b.seen().len() < 4 {
        b.pass(US(1));
    }
    assert_eq!(b.chep(1), to(BULK, 1) | VTTX | ERR_TX | 0b01 << 27 | tx(VALID));
}

/// An error starts the count anew after a transaction without one.
#[test]
fn only_errors_in_a_row_count() {
    let mut b = HostBench::ready(Speed::Full);
    b.describe(1, 1, 0).replies([Reply::Nothing, Reply::Nothing, Reply::Nak, Reply::Nothing]);
    b.chep_set(1, to(BULK, 1) | rx(VALID)).frame().pass(US(20));
    assert!(b.seen().len() >= 4);
    assert_eq!(b.chep(1) & (ERR_RX | THREE_ERR_RX), ERR_RX);
}

/// USB 2.0 section 8.6.4: the host acknowledges data that it already has, as
/// the device did not see the ACK before, and does not take it.
#[test]
fn data_with_the_wrong_toggle_is_acknowledged_and_dropped() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([data1(vec![1]), Reply::Data(DataPid::Data0, vec![2, 2])]);
    b.describe(1, 1, 0).chep_set(1, to(BULK, 1) | rx(VALID)).pass(US(50));
    assert!(b.seen().iter().all(|seen| seen.is_acknowledged));
    assert_eq!(b.seen().len(), 2);
    assert_eq!((b.chep(1), b.unload(1, 1)), (to(BULK, 1) | VTRX | DTOGRX, vec![2, 2]));
}

/// Section 71.7.3 of the size in the descriptor: it is there "to allow buffer
/// overflow detection".
#[test]
fn a_packet_longer_than_the_buffer_is_a_finding() {
    let mut b = HostBench::ready(Speed::Full);
    b.mcu.sim.allow(FindingKind::Protocol);
    b.replies([Reply::Data(DataPid::Data0, bytes(5))]);
    b.set(reg::SRAM + 12, 2 << 26 | buffer(1, 1)).chep_set(1, to(BULK, 1) | rx(VALID)).pass(US(20));
    assert_eq!(b.chep(1) & (VTRX | ERR_RX), VTRX | ERR_RX);
    assert!(!b.seen()[0].is_acknowledged);
    let findings = format!("{:?}", b.mcu.sim.findings());
    assert!(findings.contains("longer than the channel's buffer"), "{findings}");
}

/// Section 71.4.6: at the start of a frame the host serves the periodic
/// channels that were enabled then, each once, and after them the others in
/// rounds. Both go by the number of the channel, with OUT first.
#[test]
fn periodic_channels_go_first_and_the_others_in_rounds() {
    let mut b = HostBench::ready(Speed::Full);
    let ack = || Reply::Ack;
    b.frame().pass(US(900)).replies([ack(), ack(), ack(), Reply::Nothing, Reply::Nothing]);
    b.load(1, 0, &[1]).describe(1, 1, 0).load(2, 0, &[1]).load(3, 0, &[1]).load(4, 0, &[1]);
    // Enabled after the start of the frame, a periodic channel waits.
    b.chep_set(3, to(INTERRUPT, 3) | tx(VALID)).chep_set(4, to(INTERRUPT, 4) | tx(VALID));
    b.pass(US(40));
    assert_eq!(b.seen().len(), 0);
    b.pass(US(50));
    b.chep_set(2, to(BULK, 2) | tx(VALID)).chep_set(1, to(BULK, 1) | tx(VALID) | rx(VALID));
    b.frame().pass(US(100));
    use TokenPid::{In, Out};
    let order = [(Out, 3), (Out, 4), (Out, 1), (In, 1), (Out, 2), (In, 1), (Out, 2)];
    assert_eq!(b.tokens()[..7], order);
}

/// Section 71.4.6: near the end of a frame "pending transactions which have not
/// been serviced" are for the next one.
#[test]
fn a_transaction_that_does_not_fit_waits_for_the_next_frame() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Ack]).frame().pass(US(970));
    b.load(1, 0, &bytes(64)).chep_set(1, to(BULK, 1) | tx(VALID)).pass(US(25));
    assert_eq!(b.seen().len(), 0);
    b.pass(US(100));
    assert_eq!(b.seen().len(), 1);
    assert_eq!(b.seen()[0].frame, b.log().frames.last().unwrap().1);
}

/// Section 71.6.7: a transaction whose channel is disabled "is regularly
/// terminated on the USB but the relative VTRX interrupt is not generated".
#[test]
fn a_disabled_channel_says_nothing_of_its_last_transaction() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Ack]).load(1, 0, &bytes(64)).chep_set(1, to(BULK, 1) | tx(VALID));
    b.pass(US(20)).chep_set(1, to(BULK, 1)).pass(US(100));
    assert_eq!(b.seen().len(), 1);
    assert_eq!((b.chep(1), b.read(reg::ISTR) & CTR), (to(BULK, 1), 0));
}

/// An interrupt channel asks once in each frame.
#[test]
fn an_interrupt_channel_is_polled_each_frame() {
    let mut b = HostBench::ready(Speed::Full);
    b.describe(1, 1, 0).chep_set(1, to(INTERRUPT, 1) | rx(VALID)).pass(Time::from_ms(5));
    let frames: Vec<u16> = b.seen().iter().map(|seen| seen.frame).collect();
    assert_eq!(frames, [1, 2, 3, 4, 5]);
}

/// Section 71.4.4: "Connection to low speed devices is supported, both with a
/// direct connection and through a hub." The latter, by LS_EP, is not modelled.
#[test]
fn a_low_speed_device_gets_its_transactions_at_low_speed() {
    let mut b = HostBench::ready(Speed::Low);
    b.replies([Reply::Ack, data1(bytes(8))]);
    b.load(0, 0, &bytes(8)).chep_set(0, to(CONTROL, 0) | SETUP | tx(VALID)).pass(US(250));
    assert_eq!(b.chep(0), to(CONTROL, 0) | VTTX | DTOGTX | DTOGRX);
    b.describe(0, 1, 0).chep_set(0, to(CONTROL, 0) | DTOGTX | DTOGRX | rx(VALID)).pass(US(250));
    assert_eq!(b.unload(0, 1), bytes(8));
    assert_eq!(b.mcu.sim.findings(), []);
}

#[test]
fn what_a_channel_cannot_do_is_a_fault_by_name() {
    let mut b = HostBench::ready(Speed::Full);
    assert!(b.refused(reg::CHEP0R, LS_EP).contains("behind a hub"));
    assert!(b.refused(reg::CHEP0R, 1 << 31).contains(RESERVED));
    b.load(0, 0, &bytes(7)).chep_set(0, to(CONTROL, 0) | SETUP | tx(VALID));
    let fault = b.try_pass(US(50)).unwrap_err();
    assert!(fault.contains("not eight bytes"), "{fault}");
}
