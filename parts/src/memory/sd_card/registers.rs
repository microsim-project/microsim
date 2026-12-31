//! The registers of the card: section 5 of the specification, and the statuses
//! of sections 4.3.10.4 and 4.10.2.

use microsim_proto::sd::crc7;

/// The voltages of the OCR, 2.7 V to 3.6 V: table 5-1.
pub(super) const VOLTAGES: u32 = 0x00FF_8000;
/// "Card power up status bit (busy)" of the OCR: 1 once the card is ready.
const READY: u32 = 1 << 31;
/// CCS of the OCR: the card is an SDHC or SDXC card, addressed by block.
const HIGH_CAPACITY: u32 = 1 << 30;

/// How many blocks a step of C_SIZE has: 512 Kbyte.
pub(super) const SIZE_STEP: u32 = 1024;

/// The status of a function that the switch command does not know.
const NO_FUNCTION: u8 = 0xF;

/// The OCR, of which CCS is "valid only when the card power up status bit is
/// set".
pub(super) fn ocr(is_ready: bool) -> u32 {
    VOLTAGES | if is_ready { READY | HIGH_CAPACITY } else { 0 }
}

/// The CID of the card with `serial_number`: table 5-2.
///
/// The manufacturer, 0, and the name are nobody's.
pub(super) fn cid(serial_number: u32) -> [u8; 16] {
    let [a, b, c, d] = serial_number.to_be_bytes();
    // The product revision is 1.0, and the date January 2024.
    sealed([0, b'M', b'S', b'M', b'I', b'C', b'R', b'O', 0x10, a, b, c, d, 0x01, 0x81])
}

/// The CSD, version 2.0, of a card of `blocks`: table 5-16.
///
/// The card command classes are 0, 2, 4, 5, 7, 8 and 10. TRAN_SPEED follows
/// the speed mode.
pub(super) fn csd(blocks: u32, is_high_speed: bool) -> [u8; 16] {
    let speed = if is_high_speed { 0x5A } else { 0x32 };
    let [_, a, b, c] = (blocks / SIZE_STEP - 1).to_be_bytes();
    sealed([0x40, 0x0E, 0, speed, 0x5B, 0x59, 0, a, b, c, 0x7F, 0x80, 0x0A, 0x40, 0])
}

/// A CID or CSD with its CRC7 and its last bit, which is 1.
fn sealed(fields: [u8; 15]) -> [u8; 16] {
    let mut register = [0; 16];
    register[..15].copy_from_slice(&fields);
    let bits = u128::from_be_bytes(register) >> 8;
    register[15] = crc7(bits, 120) << 1 | 1;
    register
}

/// The SCR: table 5-17.
///
/// The card is of version 3.0X of the specification, has no security, reads
/// erased blocks as zeros and has buses of one line and of four. It has none of
/// the commands of CMD_SUPPORT.
pub(super) const SCR: [u8; 8] = [0x02, 0x05, 0x80, 0, 0, 0, 0, 0];

/// The SD Status with `lines` of data: table 4-44.
///
/// The card has Speed Class 2, moves at 1 Mbyte/s and has allocation units of 4
/// Mbyte. It does not support the calculation of an erase timeout.
pub(super) fn sd_status(lines: usize) -> [u8; 64] {
    let mut status = [0; 64];
    status[0] = if lines == 4 { 0b10 << 6 } else { 0 };
    status[8] = 0x01;
    status[9] = 0x01;
    status[10] = 0x9 << 4;
    status
}

/// What CMD6 with `argument` selects and answers with, in high-speed mode or
/// not before it: the access mode after it, if it switches, and the status of
/// table 4-13.
///
/// Of the functions there is high speed, function 1 of group 1.
pub(super) fn switch(argument: u32, is_high_speed: bool) -> (Option<bool>, [u8; 64]) {
    let asked = |group: u32| (argument >> (4 * group) & 0xF) as u8;
    // Tables 4-15 and 4-16 for the access mode, and 4-17 for the others.
    let access_mode = match asked(0) {
        0xF => u8::from(is_high_speed),
        mode @ (0 | 1) => mode,
        _ => NO_FUNCTION,
    };
    let others = (1..6).map(|group| match asked(group) {
        0 | 0xF => 0,
        _ => NO_FUNCTION,
    });
    let functions: Vec<u8> = std::iter::once(access_mode).chain(others).collect();
    let is_valid = functions.iter().all(|&function| function != NO_FUNCTION);

    let mut status = [0; 64];
    // The most current of the speed modes in table 3-14, at 3.6 V.
    let milliamperes: u16 = match access_mode {
        _ if !is_valid => 0,
        0 => 100,
        _ => 200,
    };
    status[..2].copy_from_slice(&milliamperes.to_be_bytes());
    // "Function 15 and 0 are always enabled."
    for group in 0..6 {
        status[2 + 2 * group..][..2].copy_from_slice(&[0x80, 0x01]);
    }
    status[13] |= 1 << 1;
    for pair in 0..3 {
        status[16 - pair] = functions[2 * pair + 1] << 4 | functions[2 * pair];
    }
    let is_set = argument >> 31 != 0 && is_valid;
    (is_set.then_some(access_mode == 1), status)
}
