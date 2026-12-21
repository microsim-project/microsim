//! The AHB-to-APB bridge, as a peripheral whose registers take only words
//! sees a byte or half-word access: RM0490 rev 6 section 2.1.
//!
//! "Unless otherwise specified, when a 16- or 8-bit access is performed on an
//! APB register, the access is transformed into a 32-bit access: the bridge
//! duplicates the 16- or 8-bit data to feed the 32-bit vector." A write then
//! puts its data in every lane of the word, as section 11.4.6 shows for the
//! DMA, and a read gives the lane of its address. The CPU and the DMA both
//! reach the peripherals through the bridge, so the same access does the
//! same from either. A peripheral that says otherwise, such as SPIx_DR with
//! its byte and half-word accesses, takes the access as it comes.

use microsim_core::peripheral::Size;

/// A narrow access, as the bridge makes it a word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Word {
    /// The address of the word.
    pub addr: u32,
    /// The bits of the word that the access itself covers. The others hold
    /// copies of its data on a write.
    pub covered: u32,
}

impl Word {
    /// The word that an access of `size` at `addr` covers part of.
    pub fn of(addr: u32, size: Size) -> Self {
        let bits = match size {
            Size::Byte => 0xFF,
            Size::Half => 0xFFFF,
            Size::Word => u32::MAX,
        };
        let shift = 8 * (addr & 3 & !(size.bytes() - 1));
        Word { addr: addr & !3, covered: bits << shift }
    }

    /// The data a write of `value` puts on the bus: in every lane.
    pub fn written(self, value: u32) -> u32 {
        let low = self.covered >> self.covered.trailing_zeros();
        (value & low).wrapping_mul(u32::MAX / low)
    }

    /// The data a read gives, from the word the register holds.
    pub fn read(self, word: u32) -> u32 {
        (word & self.covered) >> self.covered.trailing_zeros()
    }

    /// The data of a write of `value`, with the copies that land in
    /// `reserved` bits cleared. A reserved bit keeps its reset value, so the
    /// copies have no effect there, and they are no fault of the firmware's.
    pub fn written_but(self, value: u32, reserved: u32) -> u32 {
        self.written(value) & !(reserved & !self.covered)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RM0490 rev 6 section 11.4.6: "An AHB byte write transfer of 0xB0 to one
    /// of the 0x0, 0x1, 0x2, or 0x3 addresses, is converted to an APB word
    /// write transfer of 0xB0B0B0B0 to the 0x0 address."
    #[test]
    fn a_byte_is_written_to_every_lane_of_its_word() {
        for offset in 0..4 {
            let word = Word::of(0x4000_4428 + offset, Size::Byte);
            assert_eq!(word.addr, 0x4000_4428);
            assert_eq!(word.written(0xB0), 0xB0B0_B0B0);
        }
    }

    /// RM0490 rev 6 section 11.4.6: "An AHB half-word write transfer of 0xB1B0
    /// to the 0x0 or 0x2 addresses is converted to an APB word write transfer
    /// of 0xB1B0B1B0 to the 0x0 address."
    #[test]
    fn a_half_word_is_written_to_both_halves_of_its_word() {
        for offset in [0, 2] {
            let word = Word::of(0x4000_4428 + offset, Size::Half);
            assert_eq!(word.addr, 0x4000_4428);
            assert_eq!(word.written(0xB1B0), 0xB1B0_B1B0);
        }
    }

    #[test]
    fn a_word_is_written_as_it_is() {
        let word = Word::of(0x4000_4428, Size::Word);
        assert_eq!((word.addr, word.written(0x1234_5678)), (0x4000_4428, 0x1234_5678));
    }

    /// RM0490 rev 6 section 2.1: the access "is transformed into a 32-bit
    /// access", so a narrow read takes the lanes of its address from the
    /// word.
    #[test]
    fn a_narrow_read_gives_the_lanes_of_its_address() {
        let word = 0x1234_5678;
        assert_eq!(Word::of(0x4000_4401, Size::Byte).read(word), 0x56);
        assert_eq!(Word::of(0x4000_4403, Size::Byte).read(word), 0x12);
        assert_eq!(Word::of(0x4000_4402, Size::Half).read(word), 0x1234);
        assert_eq!(Word::of(0x4000_4400, Size::Word).read(word), word);
    }

    #[test]
    fn copies_in_reserved_bits_are_dropped_and_the_access_keeps_its_own() {
        let word = Word::of(0x4000_5428, Size::Byte);
        assert_eq!(word.written_but(0xAB, !0xFF), 0xAB);
        let word = Word::of(0x4000_5429, Size::Byte);
        assert_eq!(word.written_but(0xAB, !0xFF), 0xABAB, "lane 1 is its own, if reserved");
    }
}
