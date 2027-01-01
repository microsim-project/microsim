//! Double-buffered and isochronous channels: sections 71.5.4 and 71.5.6.

use super::*;

const US: fn(u64) -> Time = Time::from_us;
const DOUBLE: u32 = BULK | EPKIND | ADDRESS;

/// Table 736: an OUT takes the buffer of DTOGTX as long as SW_BUF, DTOGRX,
/// differs. ACK leaves the channel VALID, and with both the same it "is
/// automatically suspended transparently to the application". The first
/// transaction goes whatever they are, as for a device (section 71.5.3).
#[test]
fn a_double_buffered_out_goes_on_with_the_other_buffer() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies(vec![Reply::Ack; 5]);
    b.load(1, 0, &[1]).load(1, 1, &[2; 2]).chep_set(1, DOUBLE | tx(VALID) | 1).pass(US(200));
    let sent = |b: &HostBench| b.seen().iter().map(|seen| seen.data.clone()).collect::<Vec<_>>();
    let (even, odd) = (DataPid::Data0, DataPid::Data1);
    assert_eq!(sent(&b), [Some((even, vec![1])), Some((odd, vec![2; 2]))]);
    assert_eq!(b.chep(1), DOUBLE | VTTX | tx(VALID) | 1);
    // The application hands over the first buffer, by toggling SW_BUF.
    b.load(1, 0, &[3; 3]).chep_set(1, DOUBLE | DTOGRX | tx(VALID) | 1).pass(US(200));
    assert_eq!(sent(&b)[2..], [Some((even, vec![3; 3]))]);
    assert_eq!(b.chep(1), DOUBLE | VTTX | DTOGTX | DTOGRX | tx(VALID) | 1);
    // A channel that was disabled starts anew.
    b.chep_set(1, DOUBLE | DTOGTX | DTOGRX | 1);
    b.chep_set(1, DOUBLE | DTOGTX | DTOGRX | tx(VALID) | 1).pass(US(100));
    assert_eq!(sent(&b)[3..], [Some((odd, vec![2; 2])), Some((even, vec![3; 3]))]);
}

/// The same for an IN, with the first buffer first: table 736 has the buffers
/// the other way around, as table 735 does (see the tests of a device).
#[test]
fn a_double_buffered_in_goes_on_with_the_other_buffer() {
    let mut b = HostBench::ready(Speed::Full);
    b.replies([
        Reply::Data(DataPid::Data0, vec![1]),
        Reply::Data(DataPid::Data1, vec![2; 2]),
        Reply::Data(DataPid::Data0, vec![3; 3]),
    ]);
    b.describe(1, 0, 0).describe(1, 1, 0).chep_set(1, DOUBLE | rx(VALID) | 1).pass(US(200));
    assert_eq!(b.seen().len(), 2);
    assert_eq!((b.unload(1, 0), b.unload(1, 1)), (vec![1], vec![2; 2]));
    assert_eq!(b.chep(1), DOUBLE | VTRX | rx(VALID) | 1);
    b.chep_set(1, DOUBLE | DTOGTX | rx(VALID) | 1).pass(US(20));
    assert_eq!(b.unload(1, 0), [3; 3]);
}

/// Section 71.5.6: isochronous packets go once in a frame, as DATA0 and without
/// a handshake. The toggle changes, and the status "of the completed buffer is
/// automatically set to DISABLED".
#[test]
fn isochronous_transfers_have_no_handshake() {
    const TO: u32 = ISOCHRONOUS | ADDRESS | 1;
    let mut b = HostBench::ready(Speed::Full);
    b.replies([Reply::Nothing]).load(1, 0, &[1]).load(1, 1, &[2; 2]);
    b.chep_set(1, TO | tx(VALID)).frame().pass(US(50));
    assert_eq!(b.chep(1), TO | VTTX | DTOGTX);
    b.replies([Reply::Nothing]).chep_set(1, TO | DTOGTX | tx(VALID)).pass(US(100));
    assert_eq!(b.seen().len(), 1);
    b.frame().pass(US(50));
    assert_eq!(b.chep(1), TO | VTTX);
    let sent: Vec<_> = b.seen().iter().map(|seen| seen.data.clone().unwrap()).collect();
    assert_eq!(sent, [(DataPid::Data0, vec![1]), (DataPid::Data0, vec![2; 2])]);

    b.replies([Reply::Data(DataPid::Data0, vec![5; 5])]);
    b.describe(2, 0, 0).describe(2, 1, 0).chep_set(2, TO | rx(VALID)).frame().pass(US(50));
    assert_eq!(b.chep(2), TO | VTRX | DTOGRX);
    assert_eq!(b.unload(2, 0), [5; 5]);
    assert!(!b.seen()[2].is_acknowledged);
}

/// "Resend of data or token" there is none: an isochronous IN that the device
/// does not answer is over with ERR_RX, and so is one whose data has an error.
/// "THREE_ERR_RX is not generated for isochronous transactions."
#[test]
fn a_failed_isochronous_transaction_is_not_repeated() {
    const TO: u32 = ISOCHRONOUS | ADDRESS | 1;
    let mut b = HostBench::ready(Speed::Full);
    b.mcu.sim.allow(FindingKind::Protocol);
    b.describe(1, 0, 0).describe(1, 1, 0);
    for _ in 0..4 {
        b.replies([Reply::Nothing]).chep_set(1, TO | rx(VALID)).frame().pass(US(50));
        assert_eq!(b.chep(1), TO | VTRX | ERR_RX);
    }
    assert_eq!(b.seen().len(), 4);
    let mut crc = Packet::Data { pid: DataPid::Data0, data: vec![1, 2] }.to_bytes();
    crc[1] ^= 0x10;
    b.replies([Reply::Bytes(crc)]).chep_set(1, TO | rx(VALID)).frame().pass(US(50));
    assert_eq!(b.chep(1), TO | VTRX | ERR_RX | DTOGRX);
    assert_eq!(b.unload(1, 0), [0x11, 2]);
}

/// Section 71.5.3: a double-buffered channel has one direction.
#[test]
fn a_double_buffered_channel_enabled_both_ways_is_a_fault() {
    let mut b = HostBench::ready(Speed::Full);
    b.load(1, 0, &[1]).describe(1, 1, 0).chep_set(1, DOUBLE | tx(VALID) | rx(VALID) | 1);
    let fault = b.try_pass(US(50)).unwrap_err();
    assert!(fault.contains("enabled in both directions"), "{fault}");
}
