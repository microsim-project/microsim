//! Tests of reading descriptors. They cite the USB 2.0 specification of
//! 27 April 2000.

use std::ops::Range;

use microsim_proto::usb::Speed;
use microsim_proto::usb::transaction::Endpoint;

use super::{
    Configuration, Device, EndpointDescriptor, Interface, Malformed, Qualifier, TransferType,
    languages, string,
};

/// A device descriptor: USB 2.0, class 0, bMaxPacketSize0 8, vendor 1234h,
/// product 5678h, release 1.00, strings 1, 2 and 3, one configuration.
pub(crate) const DEVICE: [u8; 18] =
    [18, 1, 0x00, 0x02, 0, 0, 0, 8, 0x34, 0x12, 0x78, 0x56, 0x00, 0x01, 1, 2, 3, 1];

/// A configuration like that of a CDC-ACM device: value 1, bus-powered at
/// 100 mA, a communication interface with a class-specific descriptor and
/// an interrupt IN endpoint, and a data interface with bulk OUT and IN
/// endpoints of 64 bytes.
pub(crate) const CONFIGURATION: [u8; 53] = [
    9, 2, 53, 0, 2, 1, 0, 0x80, 50, // configuration
    9, 4, 0, 0, 1, 2, 2, 1, 0, // interface 0
    5, 0x24, 0x00, 0x10, 0x01, // a class-specific header
    7, 5, 0x83, 3, 8, 0, 16, // endpoint 3 IN, interrupt
    9, 4, 1, 0, 2, 10, 0, 0, 0, // interface 1
    7, 5, 0x01, 2, 64, 0, 0, // endpoint 1 OUT, bulk
    7, 5, 0x81, 2, 64, 0, 0, // endpoint 1 IN, bulk
];

fn configuration() -> Vec<u8> {
    CONFIGURATION.to_vec()
}

/// `bytes` with `index` set to `value`.
fn with(bytes: &[u8], index: usize, value: u8) -> Vec<u8> {
    let mut bytes = bytes.to_vec();
    bytes[index] = value;
    bytes
}

// USB 2.0 section 9.6.1, table 9-8.
#[test]
fn a_device_descriptor_reads_as_its_fields() {
    let device = Device::parse(&DEVICE).expect("well-formed");
    assert_eq!(
        device,
        Device {
            usb: 0x0200,
            class: 0,
            subclass: 0,
            protocol: 0,
            max_packet0: 8,
            vendor: 0x1234,
            product: 0x5678,
            release: 0x0100,
            manufacturer_string: 1,
            product_string: 2,
            serial_string: 3,
            configurations: 1,
        }
    );
}

// USB 2.0 section 9.6.1, table 9-8.
#[test]
fn a_device_descriptor_has_a_bmaxpacketsize0_of_8_16_32_or_64() {
    for size in [8, 16, 32, 64] {
        assert!(Device::parse(&with(&DEVICE, 7, size)).is_ok());
    }
    assert_eq!(
        Device::parse(&with(&DEVICE, 7, 12)),
        Err(Malformed("USB, a bMaxPacketSize0 other than 8, 16, 32 or 64"))
    );
}

// USB 2.0 section 9.6.1, table 9-8.
#[test]
fn a_device_descriptor_is_18_bytes_of_type_device() {
    assert_eq!(
        Device::parse(&DEVICE[..8]),
        Err(Malformed("USB, a device descriptor that is not 18 bytes long"))
    );
    assert_eq!(
        Device::parse(&with(&DEVICE, 0, 8)),
        Err(Malformed("USB, a device descriptor whose bLength is less than 18"))
    );
    assert_eq!(
        Device::parse(&with(&DEVICE, 1, 2)),
        Err(Malformed("USB, a device descriptor whose bDescriptorType is not DEVICE"))
    );
}

// USB 2.0 section 9.6.2, table 9-9.
#[test]
fn a_device_qualifier_descriptor_reads_as_its_fields() {
    let bytes = [10, 6, 0x00, 0x02, 2, 3, 4, 64, 1, 0];
    let expected = Qualifier {
        usb: 0x0200,
        class: 2,
        subclass: 3,
        protocol: 4,
        max_packet0: 64,
        configurations: 1,
    };
    assert_eq!(Qualifier::parse(&bytes), Ok(expected));
    for (index, value) in [(0, 9), (1, 1), (3, 1), (7, 24)] {
        assert!(Qualifier::parse(&with(&bytes, index, value)).is_err(), "byte {index}");
    }
    assert!(Qualifier::parse(&bytes[..9]).is_err());
}

/// Endpoint 3 IN of the first configuration, with `size` as wMaxPacketSize and
/// `interval`.
fn endpoint_of(size: u16, interval: u8) -> Result<EndpointDescriptor, Malformed> {
    let mut bytes = configuration();
    [bytes[27], bytes[28]] = size.to_le_bytes();
    bytes[29] = interval;
    let configuration = Configuration::parse(&bytes)?;
    Ok(configuration.interfaces[0].endpoints[0].clone())
}

// USB 2.0 section 9.6.6, table 9-13: bits 12 and 11 of wMaxPacketSize are the
// additional transactions of a microframe, where 11 is reserved, as are bits 15
// to 13.
#[test]
fn wmaxpacketsize_has_the_transactions_of_a_microframe() {
    for (size, transactions) in [(0x0400, 1), (0x0c00, 2), (0x1400, 3)] {
        let endpoint = endpoint_of(size, 1).unwrap();
        assert_eq!((endpoint.max_packet, endpoint.transactions), (1024, transactions));
        let expected =
            Endpoint { max_packet: 1024, transactions, is_interrupt: true, ..Endpoint::new(5, 3) };
        assert_eq!(endpoint.endpoint(5), expected);
    }
    let by = "USB, an endpoint descriptor whose wMaxPacketSize has reserved bits set";
    for size in [0x1c00, 0x2400, 0x8400] {
        assert_eq!(endpoint_of(size, 1), Err(Malformed(by)));
    }
}

// USB 2.0 section 9.6.6, table 9-13: "For high-speed interrupt endpoints, the
// bInterval value is used as the exponent for a 2^(bInterval-1) value; e.g., a
// bInterval of 4 means a period of 8".
#[test]
fn binterval_is_an_exponent_at_high_speed() {
    let interrupt = endpoint_of(8, 4).unwrap();
    assert_eq!(
        [Speed::Low, Speed::Full, Speed::High].map(|speed| interrupt.period(speed)),
        [4, 4, 8]
    );
    assert_eq!(endpoint_of(8, 16).unwrap().period(Speed::High), 32768);
    let isochronous = EndpointDescriptor { attributes: 1, ..interrupt };
    assert_eq!([Speed::Full, Speed::High].map(|speed| isochronous.period(speed)), [8, 8]);
}

// USB 2.0 sections 9.4.3 and 9.6.3 to 9.6.6: interfaces follow the
// configuration, each with its endpoints, and class-specific descriptors
// follow what they extend.
#[test]
fn a_configuration_reads_as_its_interfaces_and_their_endpoints() {
    let configuration = Configuration::parse(&configuration()).expect("well-formed");
    let endpoint = |address, attributes, max_packet, interval| EndpointDescriptor {
        address,
        attributes,
        max_packet,
        transactions: 1,
        interval,
        extra: Vec::new(),
    };
    assert_eq!(
        configuration,
        Configuration {
            value: 1,
            string: 0,
            attributes: 0x80,
            max_power: 50,
            interfaces: vec![
                Interface {
                    number: 0,
                    alternate: 0,
                    class: 2,
                    subclass: 2,
                    protocol: 1,
                    string: 0,
                    endpoints: vec![endpoint(0x83, 3, 8, 16)],
                    extra: vec![vec![5, 0x24, 0x00, 0x10, 0x01]],
                },
                Interface {
                    number: 1,
                    alternate: 0,
                    class: 10,
                    subclass: 0,
                    protocol: 0,
                    string: 0,
                    endpoints: vec![endpoint(0x01, 2, 64, 0), endpoint(0x81, 2, 64, 0)],
                    extra: Vec::new(),
                },
            ],
            extra: Vec::new(),
        }
    );
}

// USB 2.0 section 9.6.6, table 9-13.
#[test]
fn an_endpoint_descriptor_gives_its_number_direction_and_transfer_type() {
    let configuration = Configuration::parse(&configuration()).expect("well-formed");
    let interrupt = &configuration.interfaces[0].endpoints[0];
    assert_eq!((interrupt.number(), interrupt.is_in()), (3, true));
    assert_eq!(interrupt.transfer_type(), TransferType::Interrupt);
    let out = &configuration.interfaces[1].endpoints[0];
    assert_eq!((out.number(), out.is_in()), (1, false));
    assert_eq!(out.transfer_type(), TransferType::Bulk);
}

// USB 2.0 section 9.6.3, table 9-10.
#[test]
fn the_first_bytes_of_a_configuration_give_its_total_length() {
    assert_eq!(Configuration::total_length(&configuration()[..9]), Ok(53));
}

// USB 2.0 section 9.6.3, table 9-10.
#[test]
fn a_configuration_whose_total_length_is_not_its_length_is_malformed() {
    assert_eq!(
        Configuration::parse(&CONFIGURATION[..37]),
        Err(Malformed(
            "USB, a configuration whose wTotalLength is not the length of its descriptors"
        ))
    );
}

// USB 2.0 section 9.6.5, table 9-12.
#[test]
fn an_interface_whose_endpoints_are_not_as_many_as_it_declares_is_malformed() {
    let mut bytes = configuration();
    bytes[30 + 4] = 1;
    assert_eq!(
        Configuration::parse(&bytes),
        Err(Malformed("USB, an interface whose bNumEndpoints is not the number of its endpoints"))
    );
}

// USB 2.0 section 9.6.5: the alternate settings of an interface share its
// number, and count once in bNumInterfaces.
#[test]
fn alternate_settings_count_as_one_interface() {
    let mut bytes = configuration();
    bytes.extend([9, 4, 1, 1, 0, 10, 0, 0, 0]);
    bytes[2] = 62;
    let configuration = Configuration::parse(&bytes).expect("well-formed");
    assert_eq!(configuration.interfaces.len(), 3);
    assert_eq!(configuration.interfaces[2].alternate, 1);
    assert_eq!(
        Configuration::parse(&with(&bytes, 4, 3)),
        Err(Malformed(
            "USB, a configuration whose bNumInterfaces is not the number of its interfaces"
        ))
    );
}

// USB 2.0 section 9.6.3, table 9-10: bit 7 of bmAttributes is reserved and
// set to one.
#[test]
fn a_configuration_whose_attributes_have_bit_7_clear_is_malformed() {
    assert_eq!(
        Configuration::parse(&with(&configuration(), 7, 0x40)),
        Err(Malformed("USB, a configuration whose bmAttributes has bit 7 clear"))
    );
}

// USB 2.0 section 9.6.6: there is never an endpoint descriptor for
// endpoint 0.
#[test]
fn an_endpoint_descriptor_for_endpoint_0_is_malformed() {
    assert_eq!(
        Configuration::parse(&with(&configuration(), 25, 0x80)),
        Err(Malformed("USB, an endpoint descriptor for endpoint 0"))
    );
}

// USB 2.0 section 9.4.3: endpoint descriptors follow their interface.
#[test]
fn an_endpoint_descriptor_before_any_interface_is_malformed() {
    let bytes = [9, 2, 16, 0, 0, 1, 0, 0x80, 50, 7, 5, 0x81, 2, 64, 0, 0];
    assert_eq!(
        Configuration::parse(&bytes),
        Err(Malformed("USB, an endpoint descriptor before any interface"))
    );
}

// USB 2.0 section 9.6: each descriptor begins with its length.
#[test]
fn a_descriptor_whose_length_does_not_fit_its_configuration_is_malformed() {
    assert_eq!(
        Configuration::parse(&with(&configuration(), 18, 40)),
        Err(Malformed("USB, a descriptor whose bLength runs past the end of its configuration"))
    );
    assert_eq!(
        Configuration::parse(&with(&configuration(), 18, 0)),
        Err(Malformed("USB, a descriptor whose bLength is less than 2"))
    );
}

/// [`configuration`] with the bytes in `range` replaced by `descriptor`.
fn replaced(range: Range<usize>, descriptor: &[u8]) -> Vec<u8> {
    let mut bytes = configuration();
    bytes.splice(range, descriptor.iter().copied());
    bytes[2] = bytes.len() as u8;
    bytes
}

// USB 2.0 section 9.5: a descriptor shorter than defined is invalid. Tables
// 9-10, 9-12 and 9-13 have the lengths.
#[test]
fn a_descriptor_shorter_than_defined_is_malformed() {
    assert_eq!(
        Configuration::parse(&with(&configuration(), 0, 8)),
        Err(Malformed("USB, a configuration descriptor whose bLength is less than 9"))
    );
    assert_eq!(
        Configuration::parse(&replaced(9..18, &[8, 4, 0, 0, 1, 2, 2, 1])),
        Err(Malformed("USB, an interface descriptor whose bLength is less than 9"))
    );
    assert_eq!(
        Configuration::parse(&replaced(23..30, &[6, 5, 0x83, 3, 8, 0])),
        Err(Malformed("USB, an endpoint descriptor whose bLength is less than 7"))
    );
}

// USB 2.0 section 9.5: the bytes past the defined length are ignored, and the
// next descriptor is found by bLength. The endpoint descriptors of the audio
// class have 9 bytes.
#[test]
fn the_extra_bytes_of_a_longer_descriptor_are_ignored() {
    let expected = Configuration::parse(&configuration());
    assert!(expected.is_ok());
    let bytes = configuration();
    for range in [0..9, 9..18, 23..30] {
        let mut longer = bytes[range.clone()].to_vec();
        longer[0] += 2;
        longer.extend([0xaa, 0x05]);
        assert_eq!(Configuration::parse(&replaced(range, &longer)), expected);
    }
}

// USB 2.0 sections 9.4.3 and 9.5.
#[test]
fn a_configuration_descriptor_longer_than_its_configuration_is_malformed() {
    let mut bytes = configuration();
    bytes[0] = bytes.len() as u8 + 1;
    assert_eq!(
        Configuration::parse(&bytes),
        Err(Malformed("USB, a descriptor whose bLength runs past the end of its configuration"))
    );
}

// USB 2.0 section 9.6.7, table 9-16.
#[test]
fn a_string_descriptor_is_utf_16_without_a_nul() {
    let bytes = [10, 3, b'U', 0, b'S', 0, b'B', 0, 0xac, 0x20];
    assert_eq!(string(&bytes), Ok("USB€".to_owned()));
}

// USB 2.0 section 9.6.7, table 9-15.
#[test]
fn string_descriptor_zero_lists_the_languages() {
    assert_eq!(languages(&[6, 3, 0x09, 0x04, 0x07, 0x04]), Ok(vec![0x0409, 0x0407]));
}

// USB 2.0 section 9.6.7, table 9-16.
#[test]
fn a_string_descriptor_that_does_not_fit_its_length_is_malformed() {
    assert_eq!(
        string(&[6, 3, b'U', 0]),
        Err(Malformed("USB, a string descriptor whose bLength is not its length"))
    );
    assert_eq!(
        string(&[5, 3, b'U', 0, b'S']),
        Err(Malformed("USB, a string descriptor of an odd number of bytes"))
    );
    assert_eq!(
        string(&[4, 2, b'U', 0]),
        Err(Malformed("USB, a string descriptor whose bDescriptorType is not STRING"))
    );
    assert_eq!(
        string(&[4, 3, 0x00, 0xd8]),
        Err(Malformed("USB, a string descriptor that is not UTF-16"))
    );
}
