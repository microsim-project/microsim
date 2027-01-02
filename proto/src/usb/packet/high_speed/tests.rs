//! Tests cite the USB 2.0 specification of 27 April 2000.

use Symbol::{J, K};

use super::*;
use crate::usb::Speed;
use crate::usb::packet::{DataPid, HandshakePid, Packet, TokenPid};

fn ack() -> Vec<u8> {
    Packet::Handshake(HandshakePid::Ack).to_bytes()
}

// Section 7.1.10: "15 KJ pairs followed by 2 K's, for a total of 32 symbols".
#[test]
fn sync_is_fifteen_kj_pairs_and_two_ks() {
    let symbols = encode(&ack());
    let expected = [[K, J].repeat(15), vec![K, K]].concat();
    assert_eq!(symbols[..32], expected);
}

// Section 7.1.13.2.2: "if the last symbol prior to the EOP field is a J, this
// would lead to an EOP of KKKKKKKK", and for a SOF "40 K's on the wire".
#[test]
fn a_packet_ends_with_eight_symbols_that_are_not_its_last_and_a_sof_with_forty() {
    let sof = Packet::Sof { frame: 0x2A5 }.to_bytes();
    for (bytes, count) in [(ack(), 8), (sof, 40)] {
        let symbols = encode(&bytes);
        let (packet, eop) = symbols.split_at(symbols.len() - count);
        assert_eq!(eop, vec![packet.last().unwrap().other(); count]);
    }
}

// Section 7.1.20, the symbols of Test_Packet, which are a whole packet with
// runs of every length.
#[test]
fn the_test_packet_has_the_symbols_of_section_7_1_20() {
    let symbols = |runs: &[(&str, usize)]| {
        let text: String = runs.iter().map(|&(run, count)| run.repeat(count)).collect();
        text.chars().map(|c| if c == 'J' { J } else { K }).collect::<Vec<_>>()
    };
    let expected = symbols(&[
        ("KJ", 15),
        ("KK", 1),
        ("KKJKJKKK", 1),
        ("JKJKJKJK", 9),
        ("JJKKJJKK", 8),
        ("JJJJKKKK", 8),
        ("JJJJJJJKKKKKKK", 8),
        ("JJJJJJJK", 8),
        ("JKKKKKKK", 10),
        ("JK", 1),
        ("JJJKKKJJKKKKJKKK", 1),
        ("JJJJJJJJ", 1),
    ]);
    let packet = decode(&expected).unwrap();
    assert!(matches!(
        Packet::from_bytes_at(Speed::High, &packet),
        Ok(Packet::Data { pid: DataPid::Data0, data }) if data.len() == 53
    ));
    assert_eq!(encode(&packet), expected);
}

// Section 7.1.9.2: "bit stuffing throughout the packet", also where the packet
// ends with six ones.
#[test]
fn every_packet_decodes_to_what_was_encoded() {
    for length in 0..40 {
        for byte in [0x00, 0x55, 0x7E, 0xFC, 0xFF] {
            let packet = Packet::Data { pid: DataPid::MData, data: vec![byte; length] };
            let bytes = packet.to_bytes();
            assert_eq!(decode(&encode(&bytes)), Ok(bytes.clone()), "{length} times {byte:#x}");
            assert_eq!(Packet::from_bytes_at(Speed::High, &bytes), Ok(packet));
        }
    }
    let raw = [0x69, 0xFC];
    assert_eq!(decode(&encode(&raw)), Ok(raw.to_vec()));
}

#[test]
fn a_packet_that_is_cut_short_has_no_end() {
    let symbols = encode(&ack());
    for length in 0..symbols.len() {
        assert_eq!(decode(&symbols[..length]), Err(PacketError::HighSpeedEop), "{length}");
    }
}

// Section 7.1.13.2.2 has 8 symbols, and 40 for a SOF. Only hubs add to them.
#[test]
fn an_end_of_packet_of_another_length_is_an_error() {
    let mut symbols = encode(&ack());
    symbols.push(*symbols.last().unwrap());
    assert_eq!(decode(&symbols), Err(PacketError::HighSpeedEop));
    let mut sof = encode(&Packet::Sof { frame: 1 }.to_bytes());
    sof.pop();
    assert_eq!(decode(&sof), Err(PacketError::HighSpeedEop));
}

#[test]
fn a_packet_needs_its_whole_sync_and_whole_bytes() {
    let symbols = encode(&ack());
    assert_eq!(decode(&symbols[2..]), Err(PacketError::Sync));
    // A zero more in the packet.
    let mut longer = symbols.clone();
    longer.insert(32, J);
    longer[33..].iter_mut().for_each(|symbol| *symbol = symbol.other());
    assert_eq!(decode(&longer), Err(PacketError::Bytes));
}

// Section 8.4.4: "The maximum data payload size for high-speed devices is 1024
// bytes", and for full-speed ones 1023.
#[test]
fn only_high_speed_takes_1024_bytes() {
    let packet = Packet::Data { pid: DataPid::Data0, data: vec![0; 1024] };
    let bytes = packet.to_bytes();
    assert_eq!(Packet::from_bytes_at(Speed::High, &bytes), Ok(packet));
    assert_eq!(Packet::from_bytes_at(Speed::Full, &bytes), Err(PacketError::Length));
}

// Section 8.3.1, table 8-1.
#[test]
fn high_speed_has_ping_data2_mdata_and_nyet() {
    let packets = [
        Packet::Token { pid: TokenPid::Ping, address: 5, endpoint: 2 },
        Packet::Data { pid: DataPid::Data2, data: vec![1, 2] },
        Packet::Data { pid: DataPid::MData, data: vec![] },
        Packet::Handshake(HandshakePid::Nyet),
    ];
    for packet in packets {
        let bytes = packet.to_bytes();
        assert_eq!(Packet::from_bytes_at(Speed::High, &bytes), Ok(packet.clone()));
        assert!(matches!(Packet::from_bytes(&bytes), Err(PacketError::Unmodelled(_))));
    }
}

// Sections 8.4.2 and 8.3.1.
#[test]
fn split_transactions_are_not_modelled_at_high_speed() {
    for pid in [Pid::Split, Pid::Pre] {
        let read = Packet::from_bytes_at(Speed::High, &[pid.byte()]);
        assert!(matches!(read, Err(PacketError::Unmodelled(_))), "{pid:?}");
    }
}
