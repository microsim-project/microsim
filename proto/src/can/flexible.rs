//! CAN FD: what a node needs for it, and the CRC field of its frames.
//!
//! The Bosch specification is CAN with Flexible Data-Rate, version 1.0 of April
//! 17th, 2012. ISO 11898-1:2015 changed the CRC field, as Arthur Mutter of
//! Robert Bosch describes in the CAN Newsletter 1/2015, pages 4 to 10.

use super::BitTiming;

/// Which CRC field the frames of a bus have. Nodes with different ones do not
/// understand each other.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CrcField {
    /// That of ISO 11898-1:2015, with the count of the stuff bits.
    #[default]
    Iso,
    /// That of Bosch's CAN FD Specification 1.0.
    Bosch,
}

/// What a node has for CAN FD, for [`Node::with_flexible`].
///
/// [`Node::with_flexible`]: super::Node::with_flexible
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flexible {
    /// The timing of the bits in the data phase of a frame that switches the
    /// bit rate, on the same clock.
    pub data: BitTiming,
    pub crc: CrcField,
    /// Take a recessive bit after FDF, which is reserved, as a protocol
    /// exception: leave the bus until it was recessive for 11 bits. It is a
    /// form error otherwise.
    pub has_exceptions: bool,
    /// Compare the bits of the data phase later than at the sample point, for a
    /// transceiver whose delay is long.
    pub compensation: Option<Compensation>,
}

/// The transceiver delay compensation of a transmitter (CAN FD section 8.1).
///
/// The secondary sample point is after the start of a bit by the delay that the
/// node measures in each frame, from its edge from FDF to the reserved bit,
/// plus an offset. A bit that is another there than it was sent is an error,
/// which the node takes note of at the next sample point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Compensation {
    /// The cycles of the node's clock in which the delay is measured, and which
    /// the other fields count.
    pub quantum: u32,
    /// What is added to the delay.
    pub offset: u32,
    /// The least position of the secondary sample point. An edge that would
    /// have it earlier is passed over.
    pub least: u32,
    /// The latest position.
    pub most: u32,
}

/// The bits between the fixed stuff bits of the CRC field.
const BETWEEN_STUFF_BITS: usize = 4;

/// The CRC field of a CAN FD frame with `bytes` bytes of data, without its
/// delimiter but with the fixed stuff bits (CAN FD sections 3.2.1 and 5). They
/// are the first bit and every fifth after it. `stuffed` are the bits before
/// it, among them `stuff_bits` stuff bits.
pub(super) fn crc_field(
    format: CrcField,
    bytes: usize,
    stuffed: &[bool],
    stuff_bits: usize,
) -> Vec<bool> {
    // "CRC_17 [...] with a DATA FIELD up to sixteen byte long".
    let (order, polynomial) = if bytes <= 16 { (17, 0x1_685B) } else { (21, 0x10_2899) };
    let (start, count) = match format {
        CrcField::Bosch => (0, vec![]),
        CrcField::Iso => (1 << (order - 1), stuff_count(stuff_bits)),
    };
    let crc = stuffed.iter().chain(&count).fold(start, |crc, &bit| {
        let next = bit != (crc >> (order - 1) & 1 != 0);
        let shifted = crc << 1 & ((1 << order) - 1);
        if next { shifted ^ polynomial } else { shifted }
    });
    let mut bits = count;
    bits.extend((0..order).rev().map(|bit| crc >> bit & 1 != 0));
    let mut field: Vec<bool> = Vec::new();
    let mut last = stuffed.last().copied().unwrap_or_default();
    for group in bits.chunks(BETWEEN_STUFF_BITS) {
        field.push(!last);
        field.extend(group);
        last = group[group.len() - 1];
    }
    field
}

/// Whether the bit at `index` of a CRC field is a fixed stuff bit.
pub(super) fn is_fixed(index: usize) -> bool {
    index.is_multiple_of(BETWEEN_STUFF_BITS + 1)
}

/// The Stuff Count: the number modulo 8 in Gray code, and a bit that makes the
/// parity even (CAN Newsletter 1/2015, page 9, table 1).
fn stuff_count(stuff_bits: usize) -> Vec<bool> {
    let count = stuff_bits % 8;
    let gray = count ^ count >> 1;
    let parity = gray.count_ones() as usize % 2;
    (0..4).rev().map(|bit| (gray << 1 | parity) >> bit & 1 != 0).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn text(bits: &[bool]) -> String {
        bits.iter().map(|&bit| if bit { '1' } else { '0' }).collect()
    }

    /// CAN Newsletter 1/2015 page 9 table 1.
    #[test]
    fn the_stuff_count_is_in_gray_code_with_a_parity_bit() {
        let table = ["0000", "0011", "0110", "0101", "1100", "1111", "1010", "1001"];
        for (count, bits) in table.into_iter().enumerate() {
            assert_eq!(text(&stuff_count(count)), bits);
            assert_eq!(text(&stuff_count(count + 8)), bits);
        }
    }

    /// CAN FD section 5: a fixed stuff bit before the first bit and after each
    /// fourth, "the inverse value of the bit preceding" it. The same newsletter
    /// has the patterns of ISO's in figure 13 on page 10, for a stuff count of
    /// 0 after a recessive bit, and of 3 after one too.
    #[test]
    fn the_crc_field_has_fixed_stuff_bits() {
        let stuffed = [false, true, true, false, true];
        for (format, bytes, len) in [
            (CrcField::Bosch, 16, 17 + 5),
            (CrcField::Bosch, 20, 21 + 6),
            (CrcField::Iso, 16, 4 + 17 + 6),
            (CrcField::Iso, 20, 4 + 21 + 7),
        ] {
            let field = crc_field(format, bytes, &stuffed, 0);
            assert_eq!(field.len(), len, "{format:?} {bytes}");
            let mut last = stuffed[4];
            for (index, &bit) in field.iter().enumerate() {
                assert!(!is_fixed(index) || bit != last, "{format:?} {bytes} {index}");
                last = bit;
            }
        }
        assert_eq!(text(&crc_field(CrcField::Iso, 0, &stuffed, 0)[..6]), "000001");
        assert_eq!(text(&crc_field(CrcField::Iso, 0, &stuffed, 3)[..6]), "001010");
    }

    /// CAN FD section 3.2.1: the sequence is the remainder of the bits, with as
    /// many zeroes after them as it is long, divided by x17 + x16 + x14 + x13 +
    /// x11 + x6 + x4 + x3 + x + 1, or x21 + x20 + x13 + x11 + x7 + x4 + x3 + 1.
    /// A start of "10...0", ISO's, is the same as its first bit inverted, and
    /// ISO's covers the Stuff Count.
    #[test]
    fn the_crc_sequence_is_the_remainder_of_the_division() {
        let bits: Vec<bool> = (0..97_u32).map(|n| (n * n + n / 7) % 3 == 1).collect();
        let short: &[usize] = &[17, 16, 14, 13, 11, 6, 4, 3, 1, 0];
        let long: &[usize] = &[21, 20, 13, 11, 7, 4, 3, 0];
        for (bytes, powers) in [(0, short), (16, short), (20, long), (64, long)] {
            for format in [CrcField::Bosch, CrcField::Iso] {
                let mut covered = bits.clone();
                if format == CrcField::Iso {
                    covered[0] ^= true;
                    covered.extend(stuff_count(5));
                }
                let mut dividend = covered.clone();
                let order = powers[0];
                dividend.extend(vec![false; order]);
                for at in 0..covered.len() {
                    if dividend[at] {
                        powers.iter().for_each(|power| dividend[at + order - power] ^= true);
                    }
                }
                let field = crc_field(format, bytes, &bits, 5).into_iter().enumerate();
                let sent: Vec<bool> =
                    field.filter(|&(index, _)| !is_fixed(index)).map(|(_, bit)| bit).collect();
                assert_eq!(sent[sent.len() - order..], dividend[covered.len()..]);
            }
        }
    }
}
