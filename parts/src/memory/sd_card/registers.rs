//! The registers of the card: section 5 of the specification, and the statuses
//! of sections 4.3.10.4 and 4.10.2.

use microsim_proto::sd::crc7;

use super::SDSC_MAX;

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

/// The bits of the CSD that a host may write, in its byte 14: tables 5-4 and
/// 5-16.
pub(super) const COPY: u8 = 1 << 6;
pub(super) const PERM_WRITE_PROTECT: u8 = 1 << 5;
pub(super) const TMP_WRITE_PROTECT: u8 = 1 << 4;
/// FILE_FORMAT_GRP and FILE_FORMAT, of a card of standard capacity alone.
pub(super) const FILE_FORMAT: u8 = 1 << 7 | 0b11 << 2;

/// SECTOR_SIZE and WP_GRP_SIZE of a card of standard capacity: 128 write blocks
/// and 32 sectors.
const SECTOR: u32 = 128;
const GROUP: u32 = 32;

/// Whether a card of `blocks` is of high capacity.
pub(super) fn is_high_capacity(blocks: u32) -> bool {
    blocks > SDSC_MAX
}

/// How many blocks a write protect group has: section 5.3.2.
pub(super) fn group_size(blocks: u32) -> u32 {
    let write_block = standard_size(blocks).map_or(1, |size| 1 << (size.length - 9));
    SECTOR * GROUP * write_block
}

/// The size of a card of standard capacity in its CSD.
pub(super) struct StandardSize {
    /// READ_BL_LEN and WRITE_BL_LEN.
    length: u32,
    c_size: u32,
    c_size_mult: u32,
}

/// How the CSD of a card of standard capacity says that it has `blocks`, if it
/// can: section 5.3.2.
///
/// A card of more than 1 Gbyte has write blocks of 1024 bytes (section 4.3.2).
pub(super) fn standard_size(blocks: u32) -> Option<StandardSize> {
    if blocks == 0 || is_high_capacity(blocks) {
        return None;
    }
    let length = if blocks > 4096 * 512 { 10 } else { 9 };
    let step = 1 << (length - 9);
    let c_size_mult = (0..8).find(|mult| {
        let unit = step << (mult + 2);
        blocks.is_multiple_of(unit) && blocks / unit <= 4096
    })?;
    let c_size = blocks / (step << (c_size_mult + 2)) - 1;
    Some(StandardSize { length, c_size, c_size_mult })
}

/// The OCR of a card that `is_high_capacity`, or not. CCS is "valid only when
/// the card power up status bit is set".
pub(super) fn ocr(is_ready: bool, is_high_capacity: bool) -> u32 {
    let capacity = if is_high_capacity { HIGH_CAPACITY } else { 0 };
    VOLTAGES | if is_ready { READY | capacity } else { 0 }
}

/// The CID of the card with `serial_number`: table 5-2.
///
/// The manufacturer, 0, and the name are nobody's.
pub(super) fn cid(serial_number: u32) -> [u8; 16] {
    let [a, b, c, d] = serial_number.to_be_bytes();
    // The product revision is 1.0, and the date January 2024.
    sealed([0, b'M', b'S', b'M', b'I', b'C', b'R', b'O', 0x10, a, b, c, d, 0x01, 0x81])
}

/// The CSD of a card of `blocks`, with `flags` in the bits that a host may
/// write.
///
/// It has version 1.0 on a card of standard capacity (table 5-4), and version
/// 2.0 on others (table 5-16). TRAN_SPEED follows the speed mode.
pub(super) fn csd(blocks: u32, is_high_speed: bool, flags: u8) -> [u8; 16] {
    let speed = if is_high_speed { 0x5A } else { 0x32 };
    let Some(StandardSize { length, c_size, c_size_mult }) = standard_size(blocks) else {
        // The card command classes are 0, 2, 4, 5, 7, 8 and 10.
        let [_, a, b, c] = (blocks / SIZE_STEP - 1).to_be_bytes();
        return sealed([
            0x40, 0x0E, 0, speed, 0x5B, 0x59, 0, a, b, c, 0x7F, 0x80, 0x0A, 0x40, flags,
        ]);
    };
    // From bit 95 on, 64 bits at a time.
    let high = 0x000E_0000 | u32::from(speed);
    // Class 6, write protection, is one more. Table 5-4 has its bit at 0, but
    // tables 4.3.7-4 and 4-26 have cards of standard capacity with it.
    let classes = 0b0101_1111_0101;
    let middle = classes << 20 | length << 16 | 1 << 15 | c_size >> 2;
    // Currents of up to 60 mA at the least voltage, and 80 mA at the most.
    let currents = 0b110_110_110_110;
    let low = (c_size & 0b11) << 30
        | currents << 18
        | c_size_mult << 15
        | 1 << 14
        | (SECTOR - 1) << 7
        | (GROUP - 1);
    // WP_GRP_ENABLE, and an R2W_FACTOR of 4.
    let last = 1 << 31 | 0b010 << 26 | length << 22 | u32::from(flags) << 8;
    let words = [high, middle, low, last].map(u32::to_be_bytes);
    let mut fields = [0; 15];
    fields.copy_from_slice(&words.as_flattened()[..15]);
    sealed(fields)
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

/// The SD Status of a card of `blocks` with `lines` of data: table 4-44.
///
/// The card has Speed Class 2, moves at 1 Mbyte/s and has the largest
/// allocation units that table 4-48 allows a card of up to 32 Gbyte. It does
/// not support the calculation of an erase timeout.
pub(super) fn sd_status(blocks: u32, lines: usize) -> [u8; 64] {
    let allocation_unit = match blocks / 2048 {
        ..=64 => 0x6,
        65..=256 => 0x7,
        257..=512 => 0x8,
        _ => 0x9,
    };
    let mut status = [0; 64];
    status[0] = if lines == 4 { 0b10 << 6 } else { 0 };
    status[8] = 0x01;
    status[9] = 0x01;
    status[10] = allocation_unit << 4;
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
