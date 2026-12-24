//! Tests of the descriptors of CDC-ACM devices, and of a port against a device
//! at the pins. They cite CDC and PSTN as [`cdc`](super) does.

use super::*;
use crate::usb::descriptor::tests::CONFIGURATION as WITHOUT_UNION;

mod port;

/// A configuration of value 1 with a serial port: communications interface 0,
/// with the functional descriptors of PSTN table 9 but for the capabilities,
/// 02h, and data interface 1.
const CONFIGURATION: [u8; 67] = [
    9, 2, 67, 0, 2, 1, 0, 0x80, 50, // configuration
    9, 4, 0, 0, 1, 2, 2, 1, 0, // interface 0
    5, 0x24, 0x00, 0x10, 0x01, // header, CDC 1.10
    4, 0x24, 0x02, 0x02, // Abstract Control Management
    5, 0x24, 0x06, 0, 1, // union
    5, 0x24, 0x01, 0x03, 1, // Call Management
    7, 5, 0x83, 3, 8, 0, 2, // endpoint 3 IN, interrupt, every 2 frames
    9, 4, 1, 0, 2, 10, 0, 0, 0, // interface 1
    7, 5, 0x01, 2, 8, 0, 0, // endpoint 1 OUT, bulk
    7, 5, 0x81, 2, 8, 0, 0, // endpoint 1 IN, bulk
];

/// Where the fields that tests change are.
const SUBCLASS: usize = 9 + 6;
const HEADER_SUBTYPE: usize = 18 + 2;
const CAPABILITIES: usize = 23 + 3;
const SUBORDINATE: usize = 27 + 4;
const INTERVAL: usize = 37 + 6;
const NOTIFICATIONS_TYPE: usize = 37 + 3;
const OUT_TYPE: usize = 53 + 3;
const IN_TYPE: usize = 60 + 3;

/// [`CONFIGURATION`] with the byte at each index changed.
fn with(changes: &[(usize, u8)]) -> Configuration {
    let mut bytes = CONFIGURATION;
    for &(index, value) in changes {
        bytes[index] = value;
    }
    Configuration::parse(&bytes).expect("well-formed")
}

/// How [`CONFIGURATION`] is malformed with those changes.
fn malformed(changes: &[(usize, u8)]) -> &'static str {
    Acm::find(&with(changes)).expect_err("malformed").0
}

// PSTN section 5.4, table 9: the interfaces of an Abstract Control Model device
// and its functional descriptors.
#[test]
fn the_union_gives_the_data_interface_of_a_port() {
    let acm = Acm::find(&with(&[])).expect("well-formed").expect("a port");
    assert_eq!((acm.interface, acm.capabilities), (0, 0x02));
    assert_eq!((acm.data_out.address, acm.data_in.address), (0x01, 0x81));
    assert_eq!(acm.notifications.map(|endpoint| endpoint.address), Some(0x83));
}

// CDC table 4.
#[test]
fn a_device_of_another_subclass_has_no_port() {
    assert_eq!(Acm::find(&with(&[(SUBCLASS, 0x06)])), Ok(None));
}

// CDC section 5.2: "The first functional descriptor returned by the device for
// the interface shall be a header functional descriptor."
#[test]
fn functional_descriptors_start_with_a_header() {
    assert_eq!(
        malformed(&[(HEADER_SUBTYPE, 0x07)]),
        "USB CDC, functional descriptors that do not start with a header"
    );
}

// CDC section 3.2: "a Union shall be made between all the interfaces that make
// up the functional unit of the device".
#[test]
fn a_port_has_a_union_with_its_data_interface() {
    let configuration = Configuration::parse(&WITHOUT_UNION).expect("well-formed");
    assert_eq!(
        Acm::find(&configuration),
        Err(Malformed("USB CDC, a communications interface without a union"))
    );
    assert_eq!(
        malformed(&[(SUBORDINATE, 7)]),
        "USB CDC, a union of an ACM device without a data interface"
    );
}

// CDC section 3.5.2: the endpoints of a data interface are "restricted to being
// either isochronous or bulk, and are expected to exist in pairs of the same
// type".
#[test]
fn a_data_interface_has_a_pair_of_endpoints_of_one_type() {
    let what = "USB CDC, a data interface without a pair of bulk or isochronous endpoints";
    assert_eq!(malformed(&[(OUT_TYPE, 1)]), what);
    assert_eq!(malformed(&[(OUT_TYPE, 3), (IN_TYPE, 3)]), what);
    assert!(Acm::find(&with(&[(OUT_TYPE, 1), (IN_TYPE, 1)])).is_ok());
}

// USB 2.0 table 9-13: the bInterval of a full-speed interrupt endpoint is from
// 1 to 255.
#[test]
fn the_interval_of_the_notifications_is_not_0() {
    assert_eq!(malformed(&[(INTERVAL, 0)]), "USB, an interrupt endpoint whose bInterval is 0");
}

// PSTN section 6.3.11, table 17.
#[test]
fn a_line_coding_is_seven_bytes() {
    let coding =
        LineCoding { rate: 9600, stop_bits: StopBits::Two, parity: Parity::Even, data_bits: 7 };
    let bytes = [0x80, 0x25, 0, 0, 2, 2, 7];
    assert_eq!(coding.to_bytes(), bytes);
    assert_eq!(LineCoding::parse(&bytes), Ok(coding));
    assert_eq!(LineCoding::new(115_200).to_bytes(), [0, 0xC2, 1, 0, 0, 0, 8]);
}

// PSTN table 17.
#[test]
fn a_line_coding_outside_the_table_is_malformed() {
    for (bytes, what) in [
        (&[0, 0, 0, 0, 0, 0][..], "USB CDC, a line coding that is not 7 bytes long"),
        (&[0, 0, 0, 0, 3, 0, 8], "USB CDC, a bCharFormat other than 0 to 2"),
        (&[0, 0, 0, 0, 0, 5, 8], "USB CDC, a bParityType other than 0 to 4"),
        (&[0, 0, 0, 0, 0, 0, 9], "USB CDC, a bDataBits other than 5, 6, 7, 8 or 16"),
    ] {
        assert_eq!(LineCoding::parse(bytes), Err(Malformed(what)));
    }
}

// PSTN section 6.5.4, table 31.
#[test]
fn a_serial_state_has_a_bit_for_each_signal() {
    let none = SerialState::default();
    for (bit, state) in [
        SerialState { carrier: true, ..none },
        SerialState { ready: true, ..none },
        SerialState { is_break: true, ..none },
        SerialState { ring: true, ..none },
        SerialState { framing_error: true, ..none },
        SerialState { parity_error: true, ..none },
        SerialState { overrun: true, ..none },
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(SerialState::parse(1 << bit), Ok(state));
    }
    let reserved = Malformed("USB CDC, a SERIAL_STATE with a reserved bit set");
    assert_eq!(SerialState::parse(1 << 7), Err(reserved));
}
