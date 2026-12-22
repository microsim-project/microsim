//! Tests cite the USB 2.0 specification of 27 April 2000.

use Symbol::{J, K};

use super::*;

/// The symbols of the SYNC field.
const SYNC_SYMBOLS: [Symbol; 8] = [K, J, K, J, K, J, K, K];

fn setup(address: u8, endpoint: u8) -> Packet {
    Packet::Token { pid: TokenPid::Setup, address, endpoint }
}

fn data0(data: &[u8]) -> Packet {
    Packet::Data { pid: DataPid::Data0, data: data.to_vec() }
}

// USB 2.0 section 8.3.1, table 8-1.
#[test]
fn pids_have_the_packet_types_of_table_8_1() {
    let codes = [
        (Pid::Out, 0b0001),
        (Pid::In, 0b1001),
        (Pid::Sof, 0b0101),
        (Pid::Setup, 0b1101),
        (Pid::Data0, 0b0011),
        (Pid::Data1, 0b1011),
        (Pid::Data2, 0b0111),
        (Pid::MData, 0b1111),
        (Pid::Ack, 0b0010),
        (Pid::Nak, 0b1010),
        (Pid::Stall, 0b1110),
        (Pid::Nyet, 0b0110),
        (Pid::Pre, 0b1100),
        (Pid::Split, 0b1000),
        (Pid::Ping, 0b0100),
    ];
    for (pid, code) in codes {
        assert_eq!(pid.code(), code, "{pid:?}");
    }
}

// USB 2.0 section 8.3.1, figure 8-1.
#[test]
fn a_pid_field_is_its_type_then_the_complement_of_its_type() {
    assert_eq!(Pid::Setup.byte(), 0b0010_1101);
    assert_eq!(Pid::Ack.byte(), 0b1101_0010);
    for pid in Pid::ALL {
        assert_eq!(Pid::from_byte(pid.byte()), Ok(pid));
    }
}

// USB 2.0 section 8.3.1.
#[test]
fn a_pid_whose_check_field_is_not_the_complement_of_its_type_is_an_error() {
    for bit in 0..8 {
        assert_eq!(Pid::from_byte(Pid::In.byte() ^ 1 << bit), Err(PacketError::Pid));
    }
}

// USB 2.0 section 8.3.1, table 8-1.
#[test]
fn the_reserved_pid_is_an_error() {
    assert_eq!(Pid::from_byte(0b1111_0000), Err(PacketError::Pid));
}

// USB 2.0 section 7.1.10, figure 7-35.
#[test]
fn a_packet_starts_with_three_kj_pairs_and_two_ks() {
    assert_eq!(encode(&[]), SYNC_SYMBOLS);
}

// USB 2.0 section 7.1.8 and section 8.1.
#[test]
fn a_zero_changes_the_state_and_a_one_keeps_it_least_significant_bit_first() {
    // 0b0000_0110 goes out as 0, 1, 1, 0, 0, 0, 0, 0.
    assert_eq!(encode(&[0b0000_0110])[8..], [J, J, J, K, J, K, J, K]);
}

// USB 2.0 section 7.1.9, figure 7-32.
#[test]
fn a_zero_is_stuffed_after_six_ones_counting_the_one_that_ends_sync() {
    let symbols = encode(&[0xFF]);
    // The one at the end of SYNC and five more, a stuffed zero, then the
    // other three.
    assert_eq!(symbols[8..], [K, K, K, K, K, J, J, J, J]);
}

// USB 2.0 section 7.1.9.
#[test]
fn a_zero_is_stuffed_after_six_ones_at_the_end_of_a_packet() {
    let symbols = encode(&[0x00, 0b1111_1100]);
    assert_eq!(symbols.len(), 8 + 16 + 1);
    let [.., last_one, stuffed] = symbols[..] else { unreachable!() };
    assert_ne!(stuffed, last_one);
}

// USB 2.0 section 7.1.9.
#[test]
fn decoding_drops_the_stuffed_zeros() {
    let bytes = [0xFF, 0xFF, 0x3F, 0x00, 0x7E, 0xFC];
    assert_eq!(decode(&encode(&bytes)), Ok(bytes.to_vec()));
}

// USB 2.0 section 7.1.9.1.
#[test]
fn seven_ones_in_a_row_are_a_bit_stuffing_error() {
    // SYNC ends with a one, and six more make seven in a row.
    let mut symbols = SYNC_SYMBOLS.to_vec();
    symbols.extend([K; 6]);
    symbols.extend([J, J]);
    assert_eq!(decode(&symbols), Err(PacketError::BitStuff));
}

// USB 2.0 section 7.1.10 and section 8.2.
#[test]
fn a_packet_without_its_sync_field_is_an_error() {
    let symbols = encode(&[Pid::Ack.byte()]);
    assert_eq!(decode(&symbols[2..]), Err(PacketError::Sync));
    assert_eq!(decode(&[]), Err(PacketError::Sync));
}

// USB 2.0 section 7.1.9.1, figure 7-33.
#[test]
fn one_more_bit_time_before_the_end_of_packet_is_dribble_and_dropped() {
    let mut symbols = encode(&[Pid::Ack.byte()]);
    symbols.push(*symbols.last().unwrap());
    assert_eq!(decode(&symbols), Ok(vec![Pid::Ack.byte()]));
}

// USB 2.0 section 8.3.4.
#[test]
fn a_packet_of_part_of_a_byte_is_an_error() {
    let symbols = encode(&[Pid::Ack.byte()]);
    let last = *symbols.last().unwrap();
    // A change is a zero, which no dribble makes.
    let mut changed = symbols.clone();
    changed.push(last.other());
    assert_eq!(decode(&changed), Err(PacketError::Bytes));
    let mut two_more = symbols.clone();
    two_more.extend([last, last]);
    assert_eq!(decode(&two_more), Err(PacketError::Bytes));
    assert_eq!(decode(&symbols[..symbols.len() - 1]), Err(PacketError::Bytes));
}

// USB 2.0 section 8.3.2 and section 8.4.1, figure 8-5.
#[test]
fn a_token_is_its_pid_then_seven_bits_of_address_and_four_of_endpoint() {
    let bytes = Packet::Token { pid: TokenPid::In, address: 0x05, endpoint: 0x3 }.to_bytes();
    assert_eq!(bytes[0], Pid::In.byte());
    // 0x05 | 0x3 << 7 is 0x185.
    assert_eq!(bytes[1], 0x85);
    assert_eq!(bytes[2] & 0x07, 0x01);
}

// USB 2.0 section 8.3.3 and section 8.4.3, figure 8-13.
#[test]
fn an_sof_is_its_pid_then_eleven_bits_of_frame_number() {
    let bytes = Packet::Sof { frame: MAX_FRAME }.to_bytes();
    assert_eq!(bytes[0], Pid::Sof.byte());
    assert_eq!(bytes[1], 0xFF);
    assert_eq!(bytes[2] & 0x07, 0x07);
}

// USB 2.0 section 8.3.5 and section 8.3.5.1.
//
// From all ones, eleven zeros leave 10111. Inverted that is 01000, sent
// most significant bit first after the fields, so the second bit of the
// CRC, bit 12 of the fields, is the only one set.
#[test]
fn the_crc5_of_a_setup_to_address_0_endpoint_0_is_01000() {
    assert_eq!(setup(0, 0).to_bytes(), [0x2D, 0x00, 0x10]);
}

// USB 2.0 section 8.3.5 and section 8.3.5.2.
//
// No data leaves the remainder as it was seeded, all ones, which inverted
// are all zeros.
#[test]
fn the_crc16_of_no_data_is_all_zeros() {
    assert_eq!(data0(&[]).to_bytes(), [Pid::Data0.byte(), 0x00, 0x00]);
}

// USB 2.0 section 8.3.5.1.
#[test]
fn a_token_and_its_crc5_leave_the_residual_01100() {
    for (address, endpoint) in [(0, 0), (1, 0), (0x7F, 0xF), (0x2A, 0x5), (0x55, 0xA)] {
        let bytes = setup(address, endpoint).to_bytes();
        assert_eq!(CRC5.remainder(bits(&bytes[1..])), 0b01100);
    }
}

// USB 2.0 section 8.3.5.2.
#[test]
fn data_and_its_crc16_leave_the_residual_1000000000001101() {
    for data in [&[][..], &[0x00], &[0xFF; 3], &[0x12, 0x34, 0x56, 0x78], &[0xA5; 64]] {
        let bytes = data0(data).to_bytes();
        assert_eq!(CRC16.remainder(bits(&bytes[1..])), 0b1000_0000_0000_1101);
    }
}

// USB 2.0 section 8.4.
#[test]
fn packets_come_back_from_their_bytes() {
    let packets = [
        setup(0, 0),
        Packet::Token { pid: TokenPid::Out, address: MAX_ADDRESS, endpoint: MAX_ENDPOINT },
        Packet::Token { pid: TokenPid::In, address: 0x2A, endpoint: 0x1 },
        Packet::Sof { frame: 0 },
        Packet::Sof { frame: 0x5A5 },
        data0(&[]),
        Packet::Data { pid: DataPid::Data1, data: (0..=255).collect() },
        data0(&[0xFF; MAX_DATA]),
        Packet::Handshake(HandshakePid::Ack),
        Packet::Handshake(HandshakePid::Nak),
        Packet::Handshake(HandshakePid::Stall),
    ];
    for packet in packets {
        let bytes = packet.to_bytes();
        assert_eq!(Packet::from_bytes(&bytes).as_ref(), Ok(&packet));
        assert_eq!(decode(&encode(&bytes)), Ok(bytes));
    }
}

// USB 2.0 section 8.3.5.
#[test]
fn the_crcs_find_every_single_bit_error() {
    for packet in [setup(0x2A, 0x5), Packet::Sof { frame: 0x123 }, data0(&[0x12, 0x34, 0x56])] {
        let bytes = packet.to_bytes();
        for bit in 8..bytes.len() * 8 {
            let mut corrupted = bytes.clone();
            corrupted[bit / 8] ^= 1 << (bit % 8);
            assert_eq!(Packet::from_bytes(&corrupted), Err(PacketError::Crc), "bit {bit}");
        }
    }
}

// USB 2.0 section 8.3.5.
#[test]
fn the_crcs_find_every_double_bit_error() {
    for packet in [setup(0x2A, 0x5), data0(&[0x12, 0x34, 0x56, 0x78])] {
        let bytes = packet.to_bytes();
        let bits = bytes.len() * 8;
        for first in 8..bits {
            for second in first + 1..bits {
                let mut corrupted = bytes.clone();
                corrupted[first / 8] ^= 1 << (first % 8);
                corrupted[second / 8] ^= 1 << (second % 8);
                assert_eq!(Packet::from_bytes(&corrupted), Err(PacketError::Crc));
            }
        }
    }
}

// USB 2.0 section 8.4.1, section 8.4.4 and section 8.4.5.
#[test]
fn a_packet_of_the_wrong_length_for_its_pid_is_an_error() {
    let token = setup(1, 2).to_bytes();
    assert_eq!(Packet::from_bytes(&token[..2]), Err(PacketError::Length));
    assert_eq!(Packet::from_bytes(&[&token[..], &[0]].concat()), Err(PacketError::Length));
    assert_eq!(Packet::from_bytes(&[Pid::Ack.byte(), 0]), Err(PacketError::Length));
    assert_eq!(Packet::from_bytes(&[Pid::Data1.byte(), 0]), Err(PacketError::Length));
    assert_eq!(Packet::from_bytes(&[]), Err(PacketError::Length));
}

// USB 2.0 section 8.4.4.
#[test]
fn a_data_packet_of_more_than_1023_bytes_is_an_error() {
    let data = vec![0; MAX_DATA + 1];
    let mut bytes = vec![Pid::Data0.byte()];
    bytes.extend_from_slice(&data);
    bytes.extend_from_slice(&(CRC16.generate(bits(&data)) as u16).to_le_bytes());
    assert_eq!(Packet::from_bytes(&bytes), Err(PacketError::Length));
}

// USB 2.0 section 8.3.1, table 8-1.
#[test]
fn a_pid_that_only_high_speed_or_low_speed_uses_is_not_modelled() {
    for pid in [Pid::Data2, Pid::MData, Pid::Nyet, Pid::Pre, Pid::Split, Pid::Ping] {
        assert!(
            matches!(Packet::from_bytes(&[pid.byte()]), Err(PacketError::Unmodelled(_))),
            "{pid:?}"
        );
    }
}

#[test]
#[should_panic(expected = "a USB address has 7 bits")]
fn a_token_to_an_address_over_127_does_not_fit() {
    setup(0x80, 0).to_bytes();
}

#[test]
#[should_panic(expected = "a full-speed USB data packet has 1023 bytes at most")]
fn a_data_packet_of_more_than_1023_bytes_does_not_fit() {
    data0(&[0; MAX_DATA + 1]).to_bytes();
}
