//! The sniffer, which calculates a checksum of the data that one channel
//! reads (RP2040-datasheet build 4c5ccacb2c2f section 2.5.5.2).
//!
//! A CRC takes the bits of a transfer from the highest of its size to the
//! lowest, and from the lowest to the highest with "bit reversed data". The
//! sum adds a byte or a halfword extended with zeros.
//!
//! What the datasheet leaves open faults: a CALC that table 147 does not list,
//! a channel the DMA does not have, and a CRC-16 or a parity that starts from
//! a SNIFF_DATA wider than its result.
// TODO: check on hardware in which order a CRC takes the bits of a halfword
// and a word, that a sum extends narrow data with zeros, what the bits above
// a CRC-16 and a parity do, and how many cycles after a channel's last write
// SNIFF_DATA has the result. Recorded with the other questions about the
// RP2040's hardware.

use microsim_core::peripheral::Size;

use super::CHANNELS;
use crate::bus::Refused;

// The fields of SNIFF_CTRL (table 147).
const EN: u32 = 1 << 0;
const BSWAP: u32 = 1 << 9;
const OUT_REV: u32 = 1 << 10;
const OUT_INV: u32 = 1 << 11;
/// The read-write fields, bits 11 to 0.
const CTRL_RW: u32 = 0xFFF;

/// The IEEE 802.3 polynomial of CRC-32.
const CRC32: u32 = 0x04C1_1DB7;
/// The polynomial of CRC-16-CCITT.
const CRC16: u32 = 0x1021;

/// The sniffer's registers.
#[derive(Clone, Copy, Default)]
pub(super) struct Sniffer {
    ctrl: u32,
    /// The result, as it is before OUT_REV and OUT_INV.
    data: u32,
}

impl Sniffer {
    /// SNIFF_CTRL.
    pub(super) fn ctrl(&self) -> u32 {
        self.ctrl
    }

    /// Write SNIFF_CTRL.
    pub(super) fn ctrl_write(&mut self, value: u32) -> Result<(), Refused> {
        self.ctrl = value & CTRL_RW;
        if self.ctrl & EN == 0 {
            return Ok(());
        }
        if self.channel() >= CHANNELS {
            return Err(Refused::Unmodelled("sniffing a DMA channel the DMA does not have"));
        }
        match self.calc() {
            0..=3 | 14 | 15 => Ok(()),
            _ => Err(Refused::Unmodelled("the DMA sniffer with a reserved CALC")),
        }
    }

    /// SNIFF_DATA as it reads: reversed with OUT_REV and inverted with
    /// OUT_INV.
    pub(super) fn data(&self) -> u32 {
        let data = if self.ctrl & OUT_REV != 0 { self.data.reverse_bits() } else { self.data };
        if self.ctrl & OUT_INV != 0 { !data } else { data }
    }

    /// Write SNIFF_DATA, the seed.
    pub(super) fn data_write(&mut self, value: u32) {
        self.data = value;
    }

    fn calc(&self) -> u32 {
        self.ctrl >> 5 & 0xF
    }

    fn channel(&self) -> usize {
        (self.ctrl >> 1 & 0xF) as usize
    }

    /// Whether the sniffer is enabled and has `channel` selected.
    pub(super) fn is_on(&self, channel: usize) -> bool {
        self.ctrl & EN != 0 && self.channel() == channel
    }

    /// Advance the checksum by what a transfer has read, after the BSWAP of
    /// its channel.
    pub(super) fn observe(&mut self, value: u32, size: Size) -> Result<(), Refused> {
        let value = match size {
            Size::Byte => value & 0xFF,
            Size::Half => value & 0xFFFF,
            Size::Word => value,
        };
        let value = if self.ctrl & BSWAP != 0 { bytes_swapped(value, size) } else { value };
        let bits = 8 * size.bytes();
        // The same bits with the first to be taken at the top.
        let msb_first = value << (32 - bits);
        let lsb_first = value.reverse_bits();
        self.data = match self.calc() {
            0 => crc(self.data, 32, CRC32, msb_first, bits),
            1 => crc(self.data, 32, CRC32, lsb_first, bits),
            2 | 3 if self.data > 0xFFFF => {
                return Err(Refused::Unmodelled(
                    "a CRC-16 of the DMA sniffer from a seed of more than 16 bits",
                ));
            }
            2 => crc(self.data, 16, CRC16, msb_first, bits),
            3 => crc(self.data, 16, CRC16, lsb_first, bits),
            14 if self.data > 1 => {
                return Err(Refused::Unmodelled(
                    "a parity of the DMA sniffer from a seed of more than one bit",
                ));
            }
            14 => self.data ^ value.count_ones() & 1,
            _ => self.data.wrapping_add(value),
        };
        Ok(())
    }
}

/// `value` with the bytes of its `size` in the reverse order.
pub(super) fn bytes_swapped(value: u32, size: Size) -> u32 {
    match size {
        Size::Byte => value,
        Size::Half => (value as u16).swap_bytes().into(),
        Size::Word => value.swap_bytes(),
    }
}

/// The CRC `state`, `width` bits wide, after the first `bits` bits of `data`,
/// from its top.
fn crc(state: u32, width: u32, polynomial: u32, data: u32, bits: u32) -> u32 {
    // Kept at the top of the word, so that both widths shift out bit 31.
    let shift = 32 - width;
    let state = (0..bits).fold(state << shift, |state, bit| {
        let out = (state ^ data << bit) >> 31;
        (state << 1) ^ (out * (polynomial << shift))
    });
    state >> shift
}
