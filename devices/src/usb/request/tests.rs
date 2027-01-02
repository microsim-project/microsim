//! Tests of standard requests against a device that answers them from its
//! descriptors. They cite the USB 2.0 specification of 27 April 2000.

use microsim_core::sim::{Builder, Sim, State, Time};
use microsim_core::{ComponentFault, ComponentId, Fault, FindingKind};
use microsim_proto::usb::packet::TokenPid;
use microsim_proto::usb::transaction::{Endpoint, Function, InReply, OutReply, Reset};
use microsim_proto::usb::{Connection, Pins, Speed};

use super::{Recipient, RequestError};
use crate::usb::descriptor::tests::{CONFIGURATION, DEVICE};
use crate::usb::descriptor::{Configuration, Device, Malformed};
use crate::usb::tests::{bench, finish};

/// What the device answers with.
#[derive(Clone)]
pub(crate) struct Descriptors {
    pub(crate) device: Vec<u8>,
    pub(crate) configuration: Vec<u8>,
    /// String descriptors, each with its index and LANGID.
    pub(crate) strings: Vec<(u8, u16, Vec<u8>)>,
    /// The device_qualifier and other_speed_configuration descriptors.
    pub(crate) other_speed: Option<[Vec<u8>; 2]>,
}

impl Descriptors {
    /// [`DEVICE`] and [`CONFIGURATION`], with US English strings.
    pub(crate) fn new() -> Descriptors {
        let string = |text: &str| {
            let units: Vec<u16> = text.encode_utf16().collect();
            let mut bytes = vec![u8::try_from(2 + 2 * units.len()).expect("short"), 3];
            bytes.extend(units.iter().flat_map(|unit| unit.to_le_bytes()));
            bytes
        };
        Descriptors {
            device: DEVICE.to_vec(),
            configuration: CONFIGURATION.to_vec(),
            strings: vec![
                (0, 0, vec![4, 3, 0x09, 0x04]),
                (1, 0x0409, string("Microsim")),
                (2, 0x0409, string("Test device")),
                (3, 0x0409, string("0001")),
            ],
            other_speed: None,
        }
    }
}

/// What the device saw: when each reset started, each request and when
/// its SETUP ended, and its address and configuration after each
/// request's status stage.
#[derive(Default)]
pub(crate) struct Seen {
    pub(crate) resets: Vec<Time>,
    pub(crate) requests: Vec<(Time, [u8; 8])>,
    pub(crate) addresses: Vec<(Time, u8)>,
    pub(crate) configuration: u8,
}

/// A device that answers standard requests on endpoint 0 from
/// `descriptors`, in packets of bMaxPacketSize0, and STALLs any other
/// (section 9.4). It takes a new address once the status stage of
/// SET_ADDRESS is over (section 9.4.6), and a reset takes it back to
/// address 0.
pub(crate) fn device(
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    descriptors: Descriptors,
) -> State<Seen> {
    device_at(Speed::Full, sim, bench, pins, descriptors)
}

/// As [`device`], on a bus at `speed`.
pub(crate) fn device_at(
    speed: Speed,
    sim: &mut Sim,
    bench: ComponentId,
    pins: Pins,
    descriptors: Descriptors,
) -> State<Seen> {
    let mut bench = sim.build(bench);
    let connection = Connection::new(&mut bench, pins, "a USB device").with_speed(speed);
    device_on(connection, &mut bench, descriptors)
}

/// As [`device`], on a `connection` of its component's.
pub(crate) fn device_on(
    connection: Connection,
    bench: &mut Builder,
    descriptors: Descriptors,
) -> State<Seen> {
    let mut function = Function::connect(bench.cx(), connection);
    let seen = bench.state(Seen::default());
    let mut record = seen.clone();
    let max_packet = usize::from(descriptors.device[7]);
    bench.spawn(move |cx| async move {
        let mut request = [0; 8];
        // The data of a read, and how much of it was taken.
        let mut answer: Option<Vec<u8>> = None;
        let mut sent = 0;
        let mut configuration = 0;
        loop {
            let (pid, endpoint) = match function.token().await {
                Ok(token) => token,
                Err(Reset) => {
                    let now = cx.now();
                    record.with(|seen| seen.resets.push(now));
                    continue;
                }
            };
            assert_eq!(endpoint, 0);
            let read = request[0] & 0x80 != 0 && request[6..] != [0, 0];
            match pid {
                TokenPid::Setup => {
                    if let Some(taken) = function.setup(0).await {
                        request = taken.try_into().expect("eight bytes");
                        let now = cx.now();
                        record.with(|seen| seen.requests.push((now, request)));
                        answer = respond(&descriptors, request, configuration);
                        sent = 0;
                    }
                }
                TokenPid::Ping => function.ping(OutReply::Accept).await,
                TokenPid::In if read => {
                    let reply = match &answer {
                        None => InReply::Stall,
                        Some(data) => {
                            let length = usize::from(u16::from_le_bytes([request[6], request[7]]));
                            let end = (sent + max_packet).min(data.len()).min(length);
                            InReply::Data(data[sent.min(end)..end].to_vec())
                        }
                    };
                    let length = match &reply {
                        InReply::Data(data) => data.len(),
                        _ => 0,
                    };
                    if function.r#in(0, reply).await {
                        sent += length;
                    }
                }
                TokenPid::In => {
                    let reply =
                        if answer.is_some() { InReply::Data(Vec::new()) } else { InReply::Stall };
                    if function.r#in(0, reply).await {
                        let value = request[2];
                        match request[..2] {
                            [0x00, 0x05] => function.address_set(value),
                            [0x00, 0x09] => configuration = value,
                            _ => {}
                        }
                        let (now, address) = (cx.now(), function.address());
                        record.with(|seen| {
                            seen.addresses.push((now, address));
                            seen.configuration = configuration;
                        });
                    }
                }
                TokenPid::Out => {
                    let reply = if answer.is_some() { OutReply::Accept } else { OutReply::Stall };
                    function.out(0, reply).await;
                }
            }
        }
    });
    seen
}

/// The answer to `request`: the data of a read, nothing for a request
/// without data, or `None` to STALL it.
fn respond(descriptors: &Descriptors, request: [u8; 8], configuration: u8) -> Option<Vec<u8>> {
    let [kind, code, index, value_high, language_low, language_high, ..] = request;
    let language = u16::from_le_bytes([language_low, language_high]);
    match (kind, code) {
        (0x80, 0x06) => match value_high {
            1 if index == 0 => Some(descriptors.device.clone()),
            2 if index == 0 => Some(descriptors.configuration.clone()),
            6 | 7 if index == 0 => {
                let at = usize::from(value_high - 6);
                descriptors.other_speed.as_ref().map(|descriptors| descriptors[at].clone())
            }
            3 => descriptors
                .strings
                .iter()
                .find(|&&(at, lang, _)| at == index && lang == language)
                .map(|(_, _, bytes)| bytes.clone()),
            _ => None,
        },
        (0x80, 0x00) => Some(vec![0, 0]),
        (0x82, 0x00) => Some(vec![1, 0]),
        (0x80, 0x08) => Some(vec![configuration]),
        (0x00, 0x05 | 0x09) | (0x01, 0x0b) => Some(Vec::new()),
        _ => None,
    }
}

/// When the runs end: long after the reset and its recovery.
const END: Time = Time::from_ms(100);

/// Run `test` with the host, once it has reset the bus, and endpoint 0 of
/// a device answering from `descriptors`. Returns what `test` returned and
/// what the device saw.
fn with_device<T, F>(
    descriptors: Descriptors,
    test: impl FnOnce(crate::usb::Host, Endpoint) -> F + Send + 'static,
) -> (T, Seen)
where
    T: Send + 'static,
    F: Future<Output = T> + Send + 'static,
{
    let (mut sim, pins, bench, task) = bench(move |mut host, _| async move {
        host.reset().await;
        test(host, Endpoint { max_packet: 8, ..Endpoint::new(0, 0) }).await
    });
    let seen = device(&mut sim, bench, pins, descriptors);
    let result = finish(&mut sim, &task, END);
    (result, sim.with_state(&seen, std::mem::take))
}

/// What the run with a device answering from `descriptors` stops with a
/// finding for, when the host reads its device and configuration
/// descriptors.
fn found_by(descriptors: Descriptors) -> &'static str {
    let (mut sim, pins, bench, _) = bench(|mut host, _| async move {
        host.reset().await;
        let mut endpoint = Endpoint { max_packet: 8, ..Endpoint::new(0, 0) };
        let _ = host.device_descriptor(&mut endpoint).await;
        let _ = host.configuration_descriptor(&mut endpoint, 0).await;
    });
    device(&mut sim, bench, pins, descriptors);
    match sim.run_until(END) {
        Err(Fault::Component {
            fault: ComponentFault::Finding { kind: FindingKind::Protocol, by, .. },
            ..
        }) => by,
        other => panic!("no finding but {other:?}"),
    }
}

// USB 2.0 sections 9.4.3 and 9.6.1.
#[test]
fn a_host_reads_the_device_descriptor() {
    let (device, seen) = with_device(Descriptors::new(), |mut host, mut endpoint| async move {
        host.device_descriptor(&mut endpoint).await
    });
    assert_eq!(device, Ok(Device::parse(&DEVICE).expect("well-formed")));
    assert_eq!(seen.requests[0].1, [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0]);
}

// USB 2.0 section 9.4.3: the configuration descriptor first, for its
// wTotalLength, then all of the configuration.
#[test]
fn a_host_reads_a_configuration_in_two_requests() {
    let (configuration, seen) =
        with_device(Descriptors::new(), |mut host, mut endpoint| async move {
            host.configuration_descriptor(&mut endpoint, 0).await
        });
    assert_eq!(configuration, Ok(Configuration::parse(&CONFIGURATION).expect("well-formed")));
    let requests: Vec<[u8; 8]> = seen.requests.iter().map(|&(_, request)| request).collect();
    assert_eq!(
        requests,
        [[0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 9, 0], [0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 53, 0]]
    );
}

// USB 2.0 section 9.6.7.
#[test]
fn a_host_reads_the_languages_and_a_string_in_one() {
    let (strings, seen) = with_device(Descriptors::new(), |mut host, mut endpoint| async move {
        let languages = host.languages(&mut endpoint).await;
        let product = host.string(&mut endpoint, 2, 0x0409).await;
        (languages, product)
    });
    assert_eq!(strings, (Ok(vec![0x0409]), Ok("Test device".to_owned())));
    assert_eq!(seen.requests[1].1, [0x80, 0x06, 0x02, 0x03, 0x09, 0x04, 255, 0]);
}

// USB 2.0 sections 9.2.6.3 and 9.4.6: the device takes the address after
// the status stage, and has 2 ms before it must answer at it.
#[test]
fn set_address_moves_the_endpoint_to_the_new_address_2_ms_after_the_status_stage() {
    let ((result, address, back), seen) =
        with_device(Descriptors::new(), |mut host, mut endpoint| async move {
            let result = host.address_set(&mut endpoint, 7).await;
            let back = host.cx.now();
            (result, endpoint.address, back)
        });
    assert_eq!((result, address), (Ok(()), 7));
    let [(status, 7)] = seen.addresses[..] else {
        panic!("addresses {:?}", seen.addresses);
    };
    assert!(back >= status + Time::from_ms(2), "back at {back}, status at {status}");
    assert!(back < status + Time::from_ms(2) + Time::from_us(10), "back at {back}");
}

// USB 2.0 sections 9.2.6.3 and 9.4.6: after SET_ADDRESS, the device
// answers at the new address only.
#[test]
fn a_device_answers_at_its_new_address_after_set_address() {
    let (result, _) = with_device(Descriptors::new(), |mut host, mut endpoint| async move {
        host.address_set(&mut endpoint, 7).await.expect("addressed");
        let at_new = host.device_descriptor(&mut endpoint).await.map(|device| device.vendor);
        let mut old = Endpoint { max_packet: 8, ..Endpoint::new(0, 0) };
        let at_old = host.device_descriptor(&mut old).await.map(|device| device.vendor);
        (at_new, at_old)
    });
    let (at_new, at_old) = result;
    assert_eq!(at_new, Ok(0x1234));
    assert!(matches!(at_old, Err(RequestError::Control(_))), "{at_old:?}");
}

// USB 2.0 sections 9.4.2 and 9.4.7.
#[test]
fn set_configuration_selects_the_configuration_that_get_configuration_returns() {
    let (values, seen) = with_device(Descriptors::new(), |mut host, mut endpoint| async move {
        let before = host.configuration_get(&mut endpoint).await;
        host.configuration_set(&mut endpoint, 1).await.expect("configured");
        let after = host.configuration_get(&mut endpoint).await;
        (before, after)
    });
    assert_eq!(values, (Ok(0), Ok(1)));
    assert_eq!(seen.configuration, 1);
}

// USB 2.0 section 9.4.10.
#[test]
fn set_interface_names_the_alternate_setting_and_the_interface() {
    let (result, seen) = with_device(Descriptors::new(), |mut host, mut endpoint| async move {
        host.interface_set(&mut endpoint, 2, 1).await
    });
    assert_eq!(result, Ok(()));
    assert_eq!(seen.requests[0].1, [0x01, 0x0b, 1, 0, 2, 0, 0, 0]);
}

// USB 2.0 section 9.4.5, table 9-3.
#[test]
fn get_status_asks_the_recipient_it_names() {
    let (statuses, seen) = with_device(Descriptors::new(), |mut host, mut endpoint| async move {
        let device = host.status_get(&mut endpoint, Recipient::Device).await;
        let halted = host.status_get(&mut endpoint, Recipient::Endpoint(0x81)).await;
        (device, halted)
    });
    assert_eq!(statuses, (Ok(0), Ok(1)));
    assert_eq!(seen.requests[1].1, [0x82, 0x00, 0x00, 0x00, 0x81, 0x00, 2, 0]);
}

// USB 2.0 section 9.4: a device STALLs a request that it does not support.
#[test]
fn a_descriptor_that_the_device_does_not_have_stalls() {
    let (result, _) = with_device(Descriptors::new(), |mut host, mut endpoint| async move {
        host.string(&mut endpoint, 9, 0x0409).await
    });
    assert_eq!(
        result,
        Err(RequestError::Control(crate::usb::ControlError::Stall(crate::usb::Stage::Data)))
    );
}

// USB 2.0 section 9.6.1, table 9-8.
#[test]
fn a_malformed_device_descriptor_is_a_finding() {
    let mut descriptors = Descriptors::new();
    descriptors.device[1] = 2;
    assert_eq!(
        found_by(descriptors),
        "USB, a device descriptor whose bDescriptorType is not DEVICE"
    );
}

// USB 2.0 section 9.6.3, table 9-10.
#[test]
fn a_malformed_configuration_is_a_finding() {
    let mut descriptors = Descriptors::new();
    descriptors.configuration[4] = 3;
    assert_eq!(
        found_by(descriptors),
        "USB, a configuration whose bNumInterfaces is not the number of its interfaces"
    );
}

// The finding names what is malformed in the error too.
#[test]
fn a_malformed_answer_is_also_an_error() {
    let mut descriptors = Descriptors::new();
    descriptors.device[7] = 12;
    let (mut sim, pins, bench, task) = bench(|mut host, _| async move {
        host.reset().await;
        let mut endpoint = Endpoint { max_packet: 8, ..Endpoint::new(0, 0) };
        host.device_descriptor(&mut endpoint).await
    });
    sim.allow(FindingKind::Protocol);
    device(&mut sim, bench, pins, descriptors);
    assert_eq!(
        finish(&mut sim, &task, END),
        Err(RequestError::Malformed(Malformed(
            "USB, a bMaxPacketSize0 other than 8, 16, 32 or 64"
        )))
    );
}
