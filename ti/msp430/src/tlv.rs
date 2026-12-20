//! Segment A of the information memory, which holds each chip's
//! calibration data in a tag-length-value structure. SLAU144K chapter 24,
//! SLAS735J tables 10 and 11.
//!
//! Its first word is a checksum of the 31 words after it: the twos
//! complement of their bitwise XOR, section 24.3. Then come the tags, each
//! with the length of what follows it, from 010C2h to the end of the
//! segment, section 24.1. SLAS735J gives TAG_DCO_30 at 010F6h and
//! TAG_ADC10_1 at 010DAh. Between them, and before TAG_ADC10_1, the model
//! has the TAG_EMPTY structures of SLAU144K table 24-1, an example device
//! whose tags are at the same addresses, holding 0FFh.
//!
//! The calibration data differs from chip to chip, so a chip is built with
//! it: see [`crate::chip::Config`]. A value it is not given holds nothing
//! known, and neither does the checksum then.

// TODO: check on an MSP430G2553 that its segment A has the empty areas of
// SLAU144K table 24-1, which is an example.

use crate::bcs::Calibrated;

/// Segment A's first address.
pub const SEGMENT_A: u32 = 0x10C0;

/// Segment A's size, in bytes.
pub const SIZE: usize = 64;

/// The tag of the DCO's calibration. SLAS735J table 10.
pub const TAG_DCO_30: u8 = 0x01;
/// The tag of the ADC10's calibration.
pub const TAG_ADC10_1: u8 = 0x10;
/// The tag of an empty area.
pub const TAG_EMPTY: u8 = 0xFE;

/// Where TAG_DCO_30 is.
const DCO_30: u32 = 0x10F6;
/// Where TAG_ADC10_1 is.
const ADC10_1: u32 = 0x10DA;

/// The ADC10's calibration, by the labels of SLAS735J table 11.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Adc10Calibration {
    /// CAL_ADC_GAIN_FACTOR.
    pub gain_factor: u16,
    /// CAL_ADC_OFFSET.
    pub offset: u16,
    /// CAL_ADC_15VREF_FACTOR.
    pub vref15_factor: u16,
    /// CAL_ADC_15T30.
    pub t30_15: u16,
    /// CAL_ADC_15T85.
    pub t85_15: u16,
    /// CAL_ADC_25VREF_FACTOR.
    pub vref25_factor: u16,
    /// CAL_ADC_25T30.
    pub t30_25: u16,
    /// CAL_ADC_25T85.
    pub t85_25: u16,
}

impl Adc10Calibration {
    /// The words, in order from offset 2 after the tag.
    fn words(self) -> [u16; 8] {
        [
            self.gain_factor,
            self.offset,
            self.vref15_factor,
            self.t30_15,
            self.t85_15,
            self.vref25_factor,
            self.t30_25,
            self.t85_25,
        ]
    }
}

/// Segment A, byte by byte from [`SEGMENT_A`], with the DCO's calibration
/// constants `dco`, CALBC1_xMHZ and CALDCO_xMHZ, and the ADC10's
/// calibration `adc10`: `None` where it holds nothing known.
pub fn segment_a(
    dco: &[(Calibrated, u8, u8)],
    adc10: Option<Adc10Calibration>,
) -> [Option<u8>; SIZE] {
    let mut bytes = [None; SIZE];
    let mut put = |addr: u32, byte| bytes[(addr - SEGMENT_A) as usize] = Some(byte);
    let empty = |put: &mut dyn FnMut(u32, u8), at: u32, length: u8| {
        put(at, TAG_EMPTY);
        put(at + 1, length);
        for addr in at + 2..at + 2 + u32::from(length) {
            put(addr, 0xFF);
        }
    };
    empty(&mut put, SEGMENT_A + 2, 0x16);
    put(ADC10_1, TAG_ADC10_1);
    put(ADC10_1 + 1, 0x10);
    if let Some(adc10) = adc10 {
        for (n, word) in adc10.words().into_iter().enumerate() {
            let [low, high] = word.to_le_bytes();
            put(ADC10_1 + 2 + 2 * n as u32, low);
            put(ADC10_1 + 3 + 2 * n as u32, high);
        }
    }
    empty(&mut put, ADC10_1 + 0x12, 0x08);
    put(DCO_30, TAG_DCO_30);
    put(DCO_30 + 1, 0x08);
    for &(at, bcsctl1, dcoctl) in dco {
        put(at.address(), bcsctl1);
        put(at.address() - 1, dcoctl);
    }
    let words = bytes[2..].chunks(2).map(|word| Some(u16::from_le_bytes([word[0]?, word[1]?])));
    let xor =
        words.collect::<Option<Vec<_>>>().map(|words| words.into_iter().fold(0, |x, w| x ^ w));
    if let Some(xor) = xor {
        let [low, high] = 0u16.wrapping_sub(xor).to_le_bytes();
        (bytes[0], bytes[1]) = (Some(low), Some(high));
    }
    bytes
}

#[cfg(test)]
mod tests;
