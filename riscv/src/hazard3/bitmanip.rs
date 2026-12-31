//! The bit-manipulation instructions of the RP2350's Hazard3: Zba, Zbb, Zbs
//! and Zbkb, and Hazard3's own Xh3bextm.
//!
//! RP2350 datasheet f6dffdf503a8, sections 3.8.1.15 to 3.8.1.18 and 3.8.6.4.
//! The encodings are those of Bit Manipulation 1.0.0, chapter 2, and Scalar
//! Cryptography v1.0.1, chapter 3. Hazard3 has no Zbc: its carry-less
//! multiplies are no instructions here.

use crate::encoding::{funct3, funct7, rs2};

/// The register-immediate instruction `op` on `rs1`, or `None` if `op` is
/// none of RV32I's shifts or the bit-manipulation instructions in their
/// encodings.
///
/// The shift amount is in bits 24 to 20, where an R-type instruction has
/// rs2. The unary instructions have their own code there.
pub(crate) fn op_imm(op: u32, rs1: u32) -> Option<u32> {
    let shamt = rs2(op) as u32;
    let bit = 1 << shamt;
    Some(match (funct3(op), funct7(op), shamt) {
        (0b001, 0b000_0000, _) => rs1 << shamt,
        (0b001, 0b001_0100, _) => rs1 | bit,
        (0b001, 0b010_0100, _) => rs1 & !bit,
        (0b001, 0b011_0100, _) => rs1 ^ bit,
        (0b001, 0b011_0000, 0b0_0000) => rs1.leading_zeros(),
        (0b001, 0b011_0000, 0b0_0001) => rs1.trailing_zeros(),
        (0b001, 0b011_0000, 0b0_0010) => rs1.count_ones(),
        (0b001, 0b011_0000, 0b0_0100) => rs1 as u8 as i8 as u32,
        (0b001, 0b011_0000, 0b0_0101) => rs1 as u16 as i16 as u32,
        (0b001, 0b000_0100, 0b0_1111) => zip(rs1),
        (0b101, 0b000_0000, _) => rs1 >> shamt,
        (0b101, 0b010_0000, _) => ((rs1 as i32) >> shamt) as u32,
        (0b101, 0b011_0000, _) => rs1.rotate_right(shamt),
        (0b101, 0b010_0100, _) => rs1 >> shamt & 1,
        (0b101, 0b001_0100, 0b0_0111) => orc_b(rs1),
        (0b101, 0b011_0100, 0b1_1000) => rs1.swap_bytes(),
        (0b101, 0b011_0100, 0b0_0111) => brev8(rs1),
        (0b101, 0b000_0100, 0b0_1111) => unzip(rs1),
        _ => return None,
    })
}

/// The register-register instruction `op` on `rs1` and `rs2`, or `None` if
/// `op` is none of Zba, Zbb, Zbs or Zbkb.
///
/// zext.h is pack with rs2 = x0.
pub(crate) fn op(op: u32, rs1: u32, rs2: u32) -> Option<u32> {
    let shamt = rs2 & 0x1F;
    let bit = 1 << shamt;
    Some(match (funct7(op), funct3(op)) {
        (0b001_0000, 0b010) => (rs1 << 1).wrapping_add(rs2),
        (0b001_0000, 0b100) => (rs1 << 2).wrapping_add(rs2),
        (0b001_0000, 0b110) => (rs1 << 3).wrapping_add(rs2),
        (0b010_0000, 0b111) => rs1 & !rs2,
        (0b010_0000, 0b110) => rs1 | !rs2,
        (0b010_0000, 0b100) => rs1 ^ !rs2,
        (0b000_0101, 0b100) => (rs1 as i32).min(rs2 as i32) as u32,
        (0b000_0101, 0b101) => rs1.min(rs2),
        (0b000_0101, 0b110) => (rs1 as i32).max(rs2 as i32) as u32,
        (0b000_0101, 0b111) => rs1.max(rs2),
        (0b011_0000, 0b001) => rs1.rotate_left(shamt),
        (0b011_0000, 0b101) => rs1.rotate_right(shamt),
        (0b001_0100, 0b001) => rs1 | bit,
        (0b010_0100, 0b001) => rs1 & !bit,
        (0b011_0100, 0b001) => rs1 ^ bit,
        (0b010_0100, 0b101) => rs1 >> shamt & 1,
        (0b000_0100, 0b100) => rs2 << 16 | rs1 & 0xFFFF,
        (0b000_0100, 0b111) => (rs2 & 0xFF) << 8 | rs1 & 0xFF,
        _ => return None,
    })
}

/// h3.bextm or h3.bextmi on `rs1` and `rs2`, or `None` if `op` is neither.
///
/// Both shift right and keep 1 to 8 low bits. Bits 31 to 29 and 25 are
/// reserved, and an encoding with any of them set is no instruction, as in
/// Hazard3's hdl/rv_opcodes.vh at commit 86fc4e3. RP2350 datasheet
/// f6dffdf503a8, section 3.8.6.4.
pub(crate) fn custom_0(op: u32, rs1: u32, rs2: u32) -> Option<u32> {
    if op & 0xE200_0000 != 0 {
        return None;
    }
    let shamt = match funct3(op) {
        0b000 => rs2 & 0x1F,
        0b100 => crate::encoding::rs2(op) as u32,
        _ => return None,
    };
    let bits = (op >> 26 & 7) + 1;
    Some(rs1 >> shamt & ((1 << bits) - 1))
}

/// orc.b: each byte all ones if it has any bit set, else zero.
fn orc_b(x: u32) -> u32 {
    let bytes = x.to_le_bytes().map(|byte| if byte == 0 { 0 } else { 0xFF });
    u32::from_le_bytes(bytes)
}

/// brev8: the bits of each byte in reverse order.
fn brev8(x: u32) -> u32 {
    u32::from_le_bytes(x.to_le_bytes().map(u8::reverse_bits))
}

/// zip: the low half into the even bits, the high half into the odd ones.
fn zip(x: u32) -> u32 {
    (0..16)
        .fold(0, |zipped, i| zipped | (x >> i & 1) << (2 * i) | (x >> (i + 16) & 1) << (2 * i + 1))
}

/// unzip: the even bits into the low half, the odd ones into the high half.
fn unzip(x: u32) -> u32 {
    (0..16).fold(0, |unzipped, i| {
        unzipped | (x >> (2 * i) & 1) << i | (x >> (2 * i + 1) & 1) << (i + 16)
    })
}
