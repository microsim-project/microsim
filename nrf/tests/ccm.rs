//! The CCM. 4413_417 v1.11 section 6.4.
//!
//! The packets are the sample data of the Bluetooth Core Specification 5.4,
//! volume 6 part C section 1, and one of 251 bytes that the AESCCM of Python's
//! `cryptography` encrypted.

use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bytes, bytes_set, idle, skip};
use crate::ecb;

const CCM: u32 = 0x4000_F000;
const KSGEN: u32 = CCM;
const CRYPT: u32 = CCM + 0x004;
const STOP: u32 = CCM + 0x008;
const RATEOVERRIDE_TASK: u32 = CCM + 0x00C;
const ENDKSGEN: u32 = CCM + 0x100;
const ENDCRYPT: u32 = CCM + 0x104;
const SHORTS: u32 = CCM + 0x200;
const INTENSET: u32 = CCM + 0x304;
const MICSTATUS: u32 = CCM + 0x400;
const ENABLE: u32 = CCM + 0x500;
const MODE: u32 = CCM + 0x504;
const CNFPTR: u32 = CCM + 0x508;
const INPTR: u32 = CCM + 0x50C;
const OUTPTR: u32 = CCM + 0x510;
const SCRATCHPTR: u32 = CCM + 0x514;
const MAXPACKETSIZE: u32 = CCM + 0x518;
const RATEOVERRIDE: u32 = CCM + 0x51C;

/// MODE.
const DECRYPTION: u32 = 1;
const EXTENDED: u32 = 1 << 24;

const CONFIGURATION: u32 = 0x2000_0100;
const INPUT: u32 = 0x2000_0200;
const OUTPUT: u32 = 0x2000_0400;
const SCRATCH: u32 = 0x2000_0600;

/// The cycles of a microsecond.
const US: u64 = 64;
/// The time of a keystream in the default mode, which was 10.3 µs on an
/// nRF52840-QIAA-D. Section 6.4.10.1: tkgen is 50 µs at most.
const T_KGEN: u64 = 660;

const KEY: [u8; 16] = [
    0x99, 0xAD, 0x1B, 0x52, 0x26, 0xA3, 0x7E, 0x3E, 0x05, 0x8E, 0x3B, 0x8E, 0x27, 0xC2, 0xC6, 0x66,
];
const IV: [u8; 8] = [0x24, 0xAB, 0xDC, 0xBA, 0xBE, 0xBA, 0xAF, 0xDE];

/// The CCM data structure of table 11, for the packet with `counter` from the
/// central, if `direction` is 1.
fn configuration(counter: u64, direction: u8) -> Vec<u8> {
    let counter = &counter.to_le_bytes()[..5];
    [&KEY[..], counter, &[0; 3], &[direction], &IV].concat()
}

/// A packet: header, length, RFU and payload.
fn packet(header: u8, payload: &[u8]) -> Vec<u8> {
    [&[header, payload.len() as u8, 0], payload].concat()
}

/// A CCM in `mode` that gets the packet `input`, and whose KSGEN starts CRYPT.
fn chip(mode: u32, configuration: &[u8], input: &[u8]) -> Standalone {
    let mut mcu = idle();
    bytes_set(&mut mcu, CONFIGURATION, configuration);
    bytes_set(&mut mcu, INPUT, input);
    bytes_set(&mut mcu, OUTPUT, &[0xA5; 300]);
    for (register, value) in [
        (MODE, mode),
        (CNFPTR, CONFIGURATION),
        (INPTR, INPUT),
        (OUTPTR, OUTPUT),
        (SCRATCHPTR, SCRATCH),
        (SHORTS, 1),
        (ENABLE, 2),
    ] {
        mcu.set(register, value);
    }
    mcu
}

/// The packet that the CCM makes of `input`, and MICSTATUS. It leaves what is
/// after the packet as it was.
#[track_caller]
fn crypt(mode: u32, configuration: &[u8], input: &[u8]) -> (Vec<u8>, u32) {
    let mut mcu = chip(mode, configuration, input);
    mcu.set(KSGEN, 1);
    skip(&mut mcu, 5000 * US);
    assert_eq!(events(&mut mcu), [1, 1]);
    let size = 3 + bytes(&mcu, OUTPUT, 2)[1] as usize;
    assert_eq!(bytes(&mcu, OUTPUT + size as u32, 1), [0xA5]);
    (bytes(&mcu, OUTPUT, size), mcu.get(MICSTATUS))
}

fn events(mcu: &mut Standalone) -> [u32; 2] {
    [ENDKSGEN, ENDCRYPT].map(|event| mcu.get(event))
}

/// A packet of the sample data.
struct Sample {
    counter: u64,
    direction: u8,
    header: u8,
    plain: &'static [u8],
    encrypted: &'static [u8],
}

const SAMPLES: [Sample; 3] = [
    Sample {
        counter: 0,
        direction: 1,
        header: 0x0F,
        plain: &[6],
        encrypted: &[0x9F, 0xCD, 0xA7, 0xF4, 0x48],
    },
    Sample {
        counter: 0,
        direction: 0,
        header: 0x07,
        plain: &[6],
        encrypted: &[0xA3, 0x4C, 0x13, 0xA4, 0x15],
    },
    Sample {
        counter: 1,
        direction: 1,
        header: 0x0E,
        plain: b"abcdefghijklmnopqrstuvwxyz1",
        encrypted: &[
            0x0C, 0x12, 0xD6, 0x64, 0x15, 0x22, 0x6D, 0xF2, 0x6B, 0x17, 0x83, 0x9A, 0x06, 0x04,
            0x05, 0x59, 0x6B, 0x95, 0x17, 0x08, 0x38, 0x28, 0x1A, 0xD3, 0xA7, 0xBC, 0x33, 0x85,
            0x54, 0x8A, 0x8B,
        ],
    },
];

/// Section 6.4.2: "Encrypts the packet", "Appends a four byte long Message
/// Integrity Check (MIC) field", and "adds four bytes to the length".
#[test]
fn a_packet_is_encrypted_and_gets_a_mic() {
    for sample in SAMPLES {
        let configuration = configuration(sample.counter, sample.direction);
        let (output, _) = crypt(0, &configuration, &packet(sample.header, sample.plain));
        assert_eq!(output, packet(sample.header, sample.encrypted));
    }
}

/// Section 6.4.3: it "subtracts four bytes from the length".
#[test]
fn a_packet_is_decrypted_and_its_mic_checked() {
    for sample in SAMPLES {
        let configuration = configuration(sample.counter, sample.direction);
        let input = packet(sample.header, sample.encrypted);
        let (output, micstatus) = crypt(DECRYPTION, &configuration, &input);
        assert_eq!((output, micstatus), (packet(sample.header, sample.plain), 1));
    }
}

/// Section 6.4.3: "The packet header (S0) and payload are included in the MIC
/// authentication."
#[test]
fn a_change_of_the_packet_is_a_mic_error() {
    let sample = &SAMPLES[2];
    let configuration = configuration(1, 1);
    let input = packet(sample.header, sample.encrypted);
    for (byte, bit) in [(0, 1), (3, 1), (29, 0x80), (33, 1)] {
        let mut input = input.clone();
        input[byte] ^= bit;
        assert_eq!(crypt(DECRYPTION, &configuration, &input).1, 0, "{byte}");
    }
    // Bluetooth Core Specification, volume 6 part E section 2.2: NESN, SN and
    // MD are "masked to zero".
    let mut input = input.clone();
    input[0] ^= 0x1C;
    assert_eq!(crypt(DECRYPTION, &configuration, &input).1, 1);
}

/// MICSTATUS is of "the previous decryption operation" (section 6.4.9.11).
#[test]
fn the_mic_status_changes_with_each_decryption() {
    let sample = &SAMPLES[0];
    let input = packet(sample.header, sample.encrypted);
    let mut mcu = chip(DECRYPTION, &configuration(0, 1), &input);
    for (first, status) in [(0x9F, 1), (0, 0), (0x9F, 1)] {
        bytes_set(&mut mcu, INPUT + 3, &[first]);
        mcu.set(KSGEN, 1);
        skip(&mut mcu, 200 * US);
        assert_eq!(mcu.get(MICSTATUS), status);
    }
}

/// Section 6.4.2: "Empty packets (length field is set to 0) will not be
/// encrypted but instead moved unmodified". Section 6.4.3 has "These packets
/// will always pass the MIC check", where MICSTATUS is 0 after one on an
/// nRF52840-QIAA-D.
#[test]
fn an_empty_packet_is_moved_as_it_is() {
    let input = packet(0x0D, &[]);
    assert_eq!(crypt(0, &configuration(5, 0), &input).0, input);
    assert_eq!(crypt(DECRYPTION, &configuration(5, 0), &input), (input, 0));
}

/// Section 6.4.3: "CCM will therefore generate a MIC error for packets where
/// the length field is set to 1, 2, 3, or 4." On an nRF52840-QIAA-D the length
/// wraps as it loses the MIC, and no payload is written.
#[test]
fn a_packet_with_no_more_than_a_mic_is_a_mic_error() {
    for (size, length) in [(1, 0xFD), (2, 0xFE), (3, 0xFF), (4, 0)] {
        let input = packet(2, &[0; 4][..size]);
        let mut mcu = chip(DECRYPTION, &configuration(5, 0), &input);
        mcu.set(KSGEN, 1);
        skip(&mut mcu, 200 * US);
        assert_eq!((events(&mut mcu), mcu.get(MICSTATUS)), ([1, 1], 0));
        assert_eq!(bytes(&mcu, OUTPUT, 7), [2, length, 0, 0xA5, 0xA5, 0xA5, 0xA5]);
    }
}

/// The document only says how large the scratch area is. On an nRF52840-QIAA-D
/// KSGEN puts 4 bytes of the keystream at its start and the rest at byte 16,
/// and CRYPT the MIC at byte 4. These are the words that it had.
#[test]
fn the_scratch_area_has_the_keystream_and_the_mic() {
    let configuration: Vec<u8> =
        (0..33).map(|n| if (16..25).contains(&n) { 0 } else { n }).collect();
    let mut mcu = chip(0, &configuration, &packet(0, &[3, 4, 5, 6, 7]));
    mcu.set(SHORTS, 0);
    bytes_set(&mut mcu, SCRATCH, &[0xA5; 48]);
    let words = |mcu: &Standalone| {
        let bytes = bytes(mcu, SCRATCH, 48);
        bytes.chunks(4).map(|word| u32::from_le_bytes(word.try_into().unwrap())).collect::<Vec<_>>()
    };
    let none = 0xA5A5_A5A5;
    let payload = [
        0xB961_CA4F,
        0xD7D0_2853,
        0xB960_6A98,
        0x3978_C73E,
        0x3338_2229,
        0x219D_34B2,
        0xA5FD_06BB,
        none,
    ];
    mcu.set(KSGEN, 1);
    skip(&mut mcu, 20 * US);
    assert_eq!(words(&mcu), [&[0x9CE1_D5AF, none, none, none][..], &payload].concat());
    mcu.set(CRYPT, 1);
    skip(&mut mcu, 100 * US);
    assert_eq!(words(&mcu), [&[0x9CE1_D5AF, 0xB36D_1E97, none, none][..], &payload].concat());
}

/// Table 11: bit 7 of the fifth octet of PKTCTR and the three after it are
/// ignored.
#[test]
fn the_ignored_bits_of_the_counter_are_ignored() {
    let sample = &SAMPLES[0];
    let mut configuration = configuration(0, 1);
    configuration[20..24].copy_from_slice(&[0x80, 1, 2, 3]);
    let (output, _) = crypt(0, &configuration, &packet(sample.header, sample.plain));
    assert_eq!(output, packet(sample.header, sample.encrypted));
}

/// Section 6.4.1: "The maximum length of the keystream in extended mode is 251
/// bytes, which means that the maximum packet payload size is 251."
#[test]
fn the_extended_mode_has_packets_of_251_bytes() {
    let configuration = configuration(0x55_1234_5678, 0);
    let plain: Vec<u8> = (0..251_u32).map(|n| (7 * n + 3) as u8).collect();
    let input = packet(2, &plain);
    let (output, _) = crypt(EXTENDED, &configuration, &input);
    assert_eq!(output[..11], [2, 255, 0, 0x87, 0xAB, 0x24, 0x73, 0xA4, 0x3D, 0xFF, 0x2B]);
    assert_eq!(output[250..], [0x85, 0x45, 0x9C, 0x3B, 0x2B, 0xE2, 0x16, 0xFC]);
    assert_eq!(crypt(EXTENDED | DECRYPTION, &configuration, &output), (input, 1));
}

/// The cycle after KSGEN at which ENDKSGEN comes, and that after it at which
/// ENDCRYPT does, for a packet of `length` bytes in `mode`.
fn times(mode: u32, length: usize) -> [u64; 2] {
    let mut mcu = chip(mode, &configuration(0, 1), &packet(2, &vec![0; length]));
    let mut before = mcu.cycles();
    mcu.set(KSGEN, 1);
    [ENDKSGEN, ENDCRYPT].map(|event| {
        let start = before;
        while mcu.get(event) == 0 {
            skip(&mut mcu, 1);
        }
        before = mcu.cycles();
        before - start
    })
}

/// The document has no time for an encryption, and 50 µs at most for a
/// keystream (section 6.4.10.1). Those of an nRF52840-QIAA-D, in sixteenths of
/// a microsecond, which do not depend on the data rate.
#[test]
fn an_encryption_takes_its_time_by_its_length() {
    for (length, crypt) in [(0, 39), (1, 238), (16, 298), (27, 398), (28, 402), (251, 2078)] {
        let (mode, keystream) = if length > 27 { (EXTENDED, 725) } else { (0, 165) };
        for rate in if length == 251 { 0..1 } else { 0..4 } {
            let took = times(mode | rate << 16, length);
            for (took, expected) in took.into_iter().zip([keystream, crypt]) {
                assert!(took.abs_diff(4 * expected) <= 4, "{length}: {took}");
            }
        }
    }
}

/// Section 6.4.9.13: DATARATE is the "Radio data rate that the CCM shall run
/// synchronous with". On an nRF52840-QIAA-D an empty packet takes 22.5 µs at
/// 1 Mbit/s, as do those of up to 4 bytes, and one of 5 bytes 65.5 µs, which
/// are 16 and 56 µs on the air.
#[test]
fn a_decryption_takes_its_time_on_the_air_and_some_more() {
    for length in 0..=4 {
        assert!(times(DECRYPTION, length)[1].abs_diff(1440) <= 2, "{length}");
    }
    for (rate, us) in [(0, 56), (1, 28), (2, 448), (3, 112)] {
        let took = times(DECRYPTION | rate << 16, 5)[1];
        assert!(took.abs_diff(us * US + 608) <= 2, "{rate}: {took}");
    }
}

/// The interrupt of the CCM.
#[test]
fn the_end_of_a_packet_is_an_interrupt() {
    let mut mcu = chip(0, &configuration(0, 1), &packet(2, &[1]));
    mcu.set(INTENSET, 1 << 1);
    mcu.set(KSGEN, 1);
    skip(&mut mcu, T_KGEN + 1);
    assert!(!mcu.requested(15));
    skip(&mut mcu, 20 * US);
    assert!(mcu.requested(15));
}

/// Section 6.4.1: "A new keystream needs to be generated before a new packet
/// encryption or packet decryption operation can start."
#[test]
fn a_keystream_is_for_one_packet() {
    let input = packet(2, &[1, 2, 3]);
    let ready = || {
        let mut mcu = chip(0, &configuration(0, 0), &input);
        mcu.set(SHORTS, 0);
        mcu
    };
    let mut mcu = ready();
    assert!(mcu.try_set(CRYPT, 1).is_err());
    let mut mcu = ready();
    mcu.set(KSGEN, 1);
    skip(&mut mcu, 100 * US);
    assert_eq!(events(&mut mcu), [1, 0]);
    mcu.set(CRYPT, 1);
    skip(&mut mcu, 100 * US);
    assert_eq!(events(&mut mcu), [1, 1]);
    assert!(mcu.try_set(CRYPT, 1).is_err());
}

/// Section 6.7.1: the ECB "will be aborted" by a CCM that needs the AES core.
#[test]
fn the_ccm_takes_the_aes_core_from_the_ecb() {
    let mut mcu = chip(0, &configuration(0, 0), &packet(2, &[1]));
    ecb::prepare(&mut mcu);
    mcu.set(ecb::STARTECB, 1);
    skip(&mut mcu, 100);
    mcu.set(KSGEN, 1);
    skip(&mut mcu, 2);
    assert_eq!(ecb::events(&mut mcu), [0, 1]);
}

/// Whether a run stops with a fault after `change` and a KSGEN that starts a
/// CRYPT.
fn is_fault(mode: u32, input: &[u8], change: &[(u32, u32)]) -> bool {
    let mut mcu = chip(mode, &configuration(0, 0), input);
    for &(register, value) in change {
        mcu.set(register, value);
    }
    let end = mcu.time_of_cycle(mcu.cycles() + 5000 * US);
    mcu.try_set(KSGEN, 1).is_err() || mcu.advance_to(end).is_err()
}

/// Section 6.4.1: "The length of the generated keystream must be greater or
/// equal to the length of the subsequent packet payload", which is 27 in the
/// default mode, and MAXPACKETSIZE in the other.
#[test]
fn a_payload_longer_than_the_keystream_is_a_fault() {
    let of = |size: usize| packet(2, &vec![0; size]);
    assert!(!is_fault(0, &of(27), &[]));
    assert!(is_fault(0, &of(28), &[]));
    assert!(!is_fault(EXTENDED, &of(40), &[(MAXPACKETSIZE, 40)]));
    assert!(is_fault(EXTENDED, &of(41), &[(MAXPACKETSIZE, 40)]));
    assert!(!is_fault(DECRYPTION, &of(31), &[]));
    // LENGTH has 5 bits.
    assert!(is_fault(DECRYPTION, &of(32), &[]));
}

/// What the document does not define.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let input = packet(2, &[1]);
    assert!(!is_fault(0, &input, &[]));
    for change in [
        (MODE, 1 << 1),
        (CNFPTR, 0),
        (INPTR, 0),
        (OUTPTR, 0x2004_0000 - 7),
        (SCRATCHPTR, 0x2004_0000 - 42),
        (ENABLE, 0),
    ] {
        assert!(is_fault(0, &input, &[change]), "{change:x?}");
    }
    for size in [0, 0x1A, 0xFC] {
        assert!(is_fault(EXTENDED, &input, &[(MAXPACKETSIZE, size)]), "{size}");
    }
    for (register, value) in [(STOP, 1), (KSGEN, 1), (CRYPT, 1), (ENABLE, 0)] {
        let mut mcu = chip(0, &configuration(0, 0), &input);
        mcu.set(KSGEN, 1);
        assert!(mcu.try_set(register, value).is_err(), "{register:#x}");
    }
    let mut mcu = chip(0, &configuration(0, 0), &input);
    mcu.set(STOP, 1);
    mcu.set(RATEOVERRIDE, 3);
    assert!(mcu.try_set(RATEOVERRIDE, 4).is_err());
    assert!(mcu.try_set(RATEOVERRIDE_TASK, 1).is_err());
}

/// The nonce at CRYPT must be the one that the keystream was made with.
#[test]
fn a_data_structure_that_changes_after_the_keystream_is_a_fault() {
    let mut mcu = chip(0, &configuration(0, 0), &packet(2, &[1]));
    mcu.set(SHORTS, 0);
    mcu.set(KSGEN, 1);
    skip(&mut mcu, 100 * US);
    bytes_set(&mut mcu, CONFIGURATION, &configuration(1, 0));
    mcu.set(CRYPT, 1);
    let end = mcu.time_of_cycle(mcu.cycles() + 100);
    assert!(mcu.advance_to(end).is_err());
}
