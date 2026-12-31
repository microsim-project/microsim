//! A low-speed USB keyboard that types a script, for firmware that is its host.
//!
//! It has one interface, of the HID class in its boot protocol, with an
//! interrupt IN endpoint. Its reports are those of `hid_keyboard_report_t` in
//! TinyUSB.

use microsim_core::sim::{TaskCx, Time};
use microsim_proto::usb::Connection;
use microsim_proto::usb::packet::{DataPid, TokenPid};
use microsim_proto::usb::transaction::{Direction, Function, InReply, OutReply};

/// The size of a packet of endpoint 0 at low speed (USB 2.0 section 5.5.3).
const PACKET: usize = 8;

const DEVICE: [u8; 18] =
    [18, 1, 0x10, 0x01, 0, 0, 0, PACKET as u8, 0x34, 0x12, 0x78, 0x56, 0, 1, 0, 0, 0, 1];

/// The report descriptor. The host has no use for it but its length, as it sets
/// the boot protocol.
const REPORT: [u8; 63] = [
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x05, 0x75, 0x01,
    0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01, 0x95, 0x06,
    0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xC0,
];

/// The configuration, its interface, the HID descriptor and endpoint 1 IN with
/// an interval of 10 ms.
const CONFIGURATION: [u8; 34] = [
    9, 2, 34, 0, 1, 1, 0, 0xA0, 50, // The configuration.
    9, 4, 0, 0, 1, 3, 1, 1, 0, // The interface: HID, boot, keyboard.
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, 63, 0, // The HID descriptor.
    7, 5, 0x81, 3, 8, 0, 10, // The endpoint.
];

/// What the keyboard has seen, for the test.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Seen {
    /// The LEDs, each time that the host has set them.
    pub leds: Vec<u8>,
    /// When the host has polled endpoint 1.
    pub polls: Vec<Time>,
}

/// A keyboard on `pins` that sends `reports`, one with each poll, and then
/// unplugs itself.
pub async fn keyboard(
    cx: TaskCx,
    connection: Connection,
    reports: Vec<[u8; 8]>,
    unplug: impl FnOnce(),
) -> Seen {
    let mut function = Function::connect(cx, connection);
    let mut seen = Seen::default();
    let mut reports = reports.into_iter();
    loop {
        // A reset puts the function back by itself.
        let Ok((pid, endpoint)) = function.token().await else { continue };
        match (pid, endpoint) {
            (TokenPid::Setup, 0) => {
                if let Some(request) = function.setup(0).await {
                    control(&mut function, &request, &mut seen).await;
                }
            }
            (TokenPid::In, 1) => {
                seen.polls.push(cx.now());
                let Some(report) = reports.next() else {
                    function.r#in(1, InReply::Nak).await;
                    // The host has the last report.
                    cx.delay(Time::from_ms(5)).await;
                    unplug();
                    return seen;
                };
                assert!(function.r#in(1, InReply::Data(report.to_vec())).await);
            }
            other => panic!("the host sends no {other:?}"),
        }
    }
}

/// Take part in a control transfer.
async fn control(function: &mut Function, request: &[u8], seen: &mut Seen) {
    let length = usize::from(u16::from_le_bytes([request[6], request[7]]));
    let answer: &[u8] = match (request[0], request[1], request[3]) {
        (0x80, 6, 1) => &DEVICE,
        (0x80, 6, 2) => &CONFIGURATION,
        (0x81, 6, 0x22) => &REPORT,
        // SET_ADDRESS, SET_CONFIGURATION, SET_IDLE, SET_PROTOCOL and
        // SET_REPORT.
        (0x00, 5 | 9, _) | (0x21, 0x09..=0x0B, _) => &[],
        other => panic!("the host makes no request {other:X?}"),
    };
    if request[0] & 0x80 != 0 {
        let mut data = &answer[..answer.len().min(length)];
        loop {
            // The status stage, an OUT without data, can come at any time.
            match function.token().await {
                Ok((TokenPid::In, 0)) => {
                    let (packet, rest) = data.split_at(data.len().min(PACKET));
                    if function.r#in(0, InReply::Data(packet.to_vec())).await {
                        data = rest;
                    }
                }
                Ok((TokenPid::Out, 0)) => {
                    assert_eq!(function.out(0, OutReply::Accept).await, Some(vec![]));
                    return;
                }
                other => panic!("{other:?} in the data stage of an IN"),
            }
        }
    }
    let mut data = vec![];
    while data.len() < length {
        assert_eq!(function.token().await, Ok((TokenPid::Out, 0)));
        data.extend(function.out(0, OutReply::Accept).await.unwrap());
    }
    assert_eq!(function.token().await, Ok((TokenPid::In, 0)));
    assert!(function.r#in(0, InReply::Data(vec![])).await);
    match request[1] {
        5 => function.address_set(request[2]),
        9 if request[0] == 0 => function.toggle_set(1, Direction::In, DataPid::Data0),
        9 => seen.leds.extend(data),
        _ => {}
    }
}
