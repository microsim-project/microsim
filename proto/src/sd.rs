//! The checksums of the SD bus, which the host and the card share.
//!
//! From the SD Association's Physical Layer Simplified Specification, version
//! 9.10, section 4.5.

/// The CRC7 of the lowest `count` bits of `bits`, the highest first.
///
/// Its polynomial is x7 + x3 + 1. It protects the commands, the responses and
/// the CSD and CID registers.
pub fn crc7(bits: u128, count: u32) -> u8 {
    (0..count).rev().fold(0, |crc, bit| {
        let carry = crc >> 6 & 1 ^ (bits >> bit & 1) as u8;
        (crc << 1 & 0x7F) ^ (carry * 0b1001)
    })
}

/// The CRC16 of a data line, `crc` before it, after one more `bit`.
///
/// Its polynomial is x16 + x12 + x5 + 1, and it starts at 0. Each data line has
/// a CRC of its own.
pub fn crc16(crc: u16, bit: bool) -> u16 {
    let carry = crc >> 15 != u16::from(bit);
    crc << 1 ^ if carry { 0x1021 } else { 0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The examples of section 4.5: CMD0, CMD17 and the response to CMD17.
    #[test]
    fn the_crc7_of_commands_and_responses_is_right() {
        assert_eq!(crc7(0x40_0000_0000, 40), 0b100_1010);
        assert_eq!(crc7(0x51_0000_0000, 40), 0b010_1010);
        assert_eq!(crc7(0x11_0000_0900, 40), 0b011_0011);
    }

    /// Section 4.5: "512 bytes with 0xFF data --> CRC16 = 0x7FA1".
    #[test]
    fn the_crc16_of_a_block_is_right() {
        assert_eq!((0..512 * 8).fold(0, |crc, _| crc16(crc, true)), 0x7FA1);
    }
}
