//! Tests of enumeration against a device that answers standard requests
//! from its descriptors. They cite the USB 2.0 specification of 27 April
//! 2000.

use microsim_core::sim::Time;
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_proto::usb::transaction::Endpoint;

use super::Enumerated;
use crate::usb::RequestError;
use crate::usb::descriptor::tests::{CONFIGURATION, DEVICE};
use crate::usb::descriptor::{Configuration, Device};
use crate::usb::request::tests::{Descriptors, Seen, device};
use crate::usb::tests::{bench, finish};

/// The address that the tests give the device.
const ADDRESS: u8 = 5;

/// When the runs end: long after the two resets and the requests.
const END: Time = Time::from_ms(200);

/// Enumerate a device that answers from `descriptors`, and return what
/// enumeration found and what the device saw.
fn enumerate(descriptors: Descriptors) -> (Result<Enumerated, RequestError>, Seen) {
    let (mut sim, pins, bench, task) =
        bench(|mut host, _| async move { host.enumerate(ADDRESS).await });
    let seen = device(&mut sim, bench, pins, descriptors);
    let result = finish(&mut sim, &task, END);
    (result, sim.with_state(&seen, std::mem::take))
}

/// What the run of an enumeration of a device that answers from
/// `descriptors` stops with a finding for.
fn found_by(descriptors: Descriptors) -> &'static str {
    let (mut sim, pins, bench, _) =
        bench(|mut host, _| async move { host.enumerate(ADDRESS).await });
    device(&mut sim, bench, pins, descriptors);
    match sim.run_until(END) {
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::Protocol, by, .. },
            ..
        }) => by,
        other => panic!("no finding but {other:?}"),
    }
}

/// The requests a device saw, without when.
fn requests(seen: &Seen) -> Vec<[u8; 8]> {
    seen.requests.iter().map(|&(_, request)| request).collect()
}

// USB 2.0 section 9.1.2.
#[test]
fn enumeration_returns_the_descriptors_and_strings() {
    let (enumerated, _) = enumerate(Descriptors::new());
    let strings = [(1, "Microsim"), (2, "Test device"), (3, "0001")];
    assert_eq!(
        enumerated,
        Ok(Enumerated {
            control: Endpoint { max_packet: 8, ..Endpoint::new(ADDRESS, 0) },
            device: Device::parse(&DEVICE).expect("well-formed"),
            qualifier: None,
            configurations: vec![Configuration::parse(&CONFIGURATION).expect("well-formed")],
            language: Some(0x0409),
            strings: strings.into_iter().map(|(index, text)| (index, text.to_owned())).collect(),
        })
    );
}

// USB 2.0 sections 9.1.2, 9.4.3, 9.4.6 and 9.6.7: the requests in order,
// with the second reset after the first request.
#[test]
fn enumeration_reads_bmaxpacketsize0_resets_and_then_addresses_the_device() {
    let (_, seen) = enumerate(Descriptors::new());
    let get = |kind, index, language: u16, length: u16| {
        let [language_low, language_high] = language.to_le_bytes();
        let [length_low, length_high] = length.to_le_bytes();
        [0x80, 0x06, index, kind, language_low, language_high, length_low, length_high]
    };
    let address_set = [0x00, 0x05, ADDRESS, 0, 0, 0, 0, 0];
    assert_eq!(
        requests(&seen),
        [
            get(1, 0, 0, 64),
            address_set,
            get(1, 0, 0, 18),
            get(2, 0, 0, 9),
            get(2, 0, 0, 53),
            get(3, 0, 0, 255),
            get(3, 1, 0x0409, 255),
            get(3, 2, 0x0409, 255),
            get(3, 3, 0x0409, 255),
        ]
    );
    let [first, second] = seen.resets[..] else {
        panic!("resets at {:?}", seen.resets);
    };
    assert!(first < seen.requests[0].0, "the first reset is first");
    assert!(seen.requests[0].0 < second && second < seen.requests[1].0, "a reset between");
}

// USB 2.0 section 8.5.3.2: a device whose endpoint 0 takes 64 bytes
// returns all of its descriptor in the first data packet.
#[test]
fn a_device_with_a_bmaxpacketsize0_of_64_enumerates() {
    let mut descriptors = Descriptors::new();
    descriptors.device[7] = 64;
    let (enumerated, _) = enumerate(descriptors);
    let enumerated = enumerated.expect("enumerated");
    assert_eq!(enumerated.control.max_packet, 64);
    assert_eq!(enumerated.device.max_packet0, 64);
}

// USB 2.0 section 9.6.7: a device without strings has no string
// descriptors, not even zero.
#[test]
fn a_device_without_strings_is_asked_for_none() {
    let mut descriptors = Descriptors::new();
    descriptors.device[14..17].fill(0);
    descriptors.strings.clear();
    let (enumerated, seen) = enumerate(descriptors);
    let enumerated = enumerated.expect("enumerated");
    assert_eq!((enumerated.language, enumerated.strings.len()), (None, 0));
    assert!(requests(&seen).iter().all(|request| request[3] != 3));
}

// USB 2.0 section 9.6.1, table 9-8.
#[test]
fn a_first_answer_with_a_wrong_bmaxpacketsize0_is_a_finding() {
    let mut descriptors = Descriptors::new();
    descriptors.device[7] = 24;
    assert_eq!(found_by(descriptors), "USB, a bMaxPacketSize0 other than 8, 16, 32 or 64");
}

// USB 2.0 section 9.6.7: a device without a string sets the indices that
// would name it to zero.
#[test]
fn a_string_that_a_descriptor_names_but_the_device_lacks_is_a_finding() {
    let mut descriptors = Descriptors::new();
    descriptors.strings.retain(|&(index, _, _)| index != 3);
    assert_eq!(found_by(descriptors), "USB, a string that a descriptor names but the device lacks");
}

// USB 2.0 section 9.6.7, table 9-15.
#[test]
fn string_descriptor_zero_without_a_language_is_a_finding() {
    let mut descriptors = Descriptors::new();
    descriptors.strings[0].2 = vec![2, 3];
    assert_eq!(found_by(descriptors), "USB, string descriptor zero that lists no language");
}
