//! What the device tells the host of itself.
//!
//! The technical reference manual only has the JTAG capabilities. The others
//! are those that `lsusb -v` shows of an ESP32-C3 on a XIAO
//! (<https://sigmdel.ca/michel/ha/xiao/xiao_esp32c3_intro_en.html>), which does
//! not say the language of the strings, here English of the United States.
// TODO: compare them with those of a chip, byte by byte.

/// The types of descriptor (USB 2.0 table 9-5), and that of the JTAG
/// capabilities (TRM 1.4 table 30.3-4).
const DEVICE: u8 = 1;
const CONFIGURATION: u8 = 2;
const STRING: u8 = 3;
const JTAG: u8 = 0x20;

/// USB 2.0, a device of several functions, with VID 303A, PID 1001 and release
/// 1.01.
const DEVICE_DESCRIPTOR: [u8; 18] =
    [18, DEVICE, 0x00, 0x02, 0xEF, 2, 1, 64, 0x3A, 0x30, 0x01, 0x10, 0x01, 0x01, 1, 2, 3, 1];

/// One configuration, self-powered and with at most 500 mA.
#[rustfmt::skip]
const CONFIGURATION_DESCRIPTOR: [u8; 98] = [
    9, CONFIGURATION, 98, 0, 3, 1, 0, 0xC0, 250,
    // Interfaces 0 and 1 are the serial port.
    8, 11, 0, 2, 2, 2, 0, 0,
    9, 4, 0, 0, 1, 2, 2, 0, 0,
    // CDC 1.10, "line coding and serial state", interface 1 for the data, and
    // call management over it.
    5, 0x24, 0, 0x10, 0x01,
    4, 0x24, 2, 0x02,
    5, 0x24, 6, 0, 1,
    5, 0x24, 1, 0x03, 1,
    7, 5, 0x82, 3, 64, 0, 1,
    9, 4, 1, 0, 2, 10, 2, 0, 0,
    7, 5, 0x01, 2, 64, 0, 1,
    7, 5, 0x81, 2, 64, 0, 1,
    // Interface 2 is JTAG.
    9, 4, 2, 0, 2, 0xFF, 0xFF, 1, 0,
    7, 5, 0x02, 2, 64, 0, 1,
    7, 5, 0x83, 2, 64, 0, 1,
];

/// The JTAG capabilities descriptor. TRM 1.4 table 30.3-5.
const JTAG_CAPABILITIES: [u8; 10] = [1, 10, 1, 8, 0x40, 0x1F, 1, 0, 255, 0];

/// The descriptor that the high and the low byte of wValue name, on a chip with
/// the MAC address `mac`.
pub(super) fn descriptor([kind, index]: [u8; 2], mac: [u8; 6]) -> Option<Vec<u8>> {
    Some(match (kind, index) {
        (DEVICE, 0) => DEVICE_DESCRIPTOR.to_vec(),
        (CONFIGURATION, 0) => CONFIGURATION_DESCRIPTOR.to_vec(),
        (STRING, 0) => vec![4, STRING, 0x09, 0x04],
        (STRING, 1) => string("Espressif"),
        (STRING, 2) => string("USB JTAG/serial debug unit"),
        (STRING, 3) => string(&mac.map(|byte| format!("{byte:02X}")).join(":")),
        (JTAG, 0) => JTAG_CAPABILITIES.to_vec(),
        _ => return None,
    })
}

fn string(text: &str) -> Vec<u8> {
    let units: Vec<u8> = text.encode_utf16().flat_map(u16::to_le_bytes).collect();
    [&[units.len() as u8 + 2, STRING], &units[..]].concat()
}
