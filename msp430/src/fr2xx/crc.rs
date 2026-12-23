//! The CRC module: a CRC-CCITT signature of the bytes written to it.
//! SLAU445I chapter 11.
//!
//! The signature is that of the polynomial x^16 + x^12 + x^5 + 1, section
//! 11.1, in CRCINIRES, which a write seeds. A byte written to CRCDIRB enters
//! it most significant bit first, the CRC-CCITT of most software, and one
//! written to CRCDI least significant bit first: "bit 0 is the MSB" of the
//! standard, figure 11-1. A word enters as its lower byte, then its upper
//! one, section 11.3.1. CRCRESR is CRCINIRES with its 16 bits reversed. The
//! reference data of example 11-2 gives the same results.
//!
//! A byte takes one cycle of MCLK and a word two, after which "the result is
//! available in the signature result registers at the next read access". The
//! next instruction comes later than that, so the model has the result at
//! once.
//!
//! Reading CRCDIRB "returns the register CRCDI content". What CRCDI reads
//! after a write to CRCDIRB, the documents do not say, so such a read is
//! undefined. Table 11-1 gives CRCRESR as "Read only" but its bytes as
//! "Read/write", so a write to it is undefined too. Any reset sets the
//! registers to their reset values, which table 11-1 gives.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::{read_lane, write_lane};

/// The offsets of the registers. SLAU445I table 11-1.
const CRCDI: u32 = 0x00;
const CRCDIRB: u32 = 0x02;
const CRCINIRES: u32 = 0x04;
const CRCRESR: u32 = 0x06;

/// The polynomial, most significant bit first, without its x^16.
const POLYNOMIAL: u16 = 0x1021;

/// The CRC module.
#[derive(Clone, Debug)]
pub struct Crc {
    base: u32,
    /// CRCDI, if the last data written was to it rather than to CRCDIRB.
    data: Option<u16>,
    /// CRCINIRES, the signature.
    signature: u16,
}

impl Crc {
    pub fn new(base: u32) -> Crc {
        Crc { base, data: Some(0), signature: 0xFFFF }
    }

    /// Add `byte` to the signature, most significant bit first.
    fn add(&mut self, byte: u8) {
        self.signature ^= u16::from(byte) << 8;
        for _ in 0..8 {
            let carry = self.signature & 0x8000 != 0;
            self.signature <<= 1;
            if carry {
                self.signature ^= POLYNOMIAL;
            }
        }
    }

    /// Add the bytes that an access of `size` writes as `value`, lower byte
    /// first, with the bits of each reversed if `reversed`.
    fn add_written(&mut self, size: Size, value: u32, reversed: bool) {
        let bytes = match size {
            Size::Byte => vec![value as u8],
            _ => vec![value as u8, (value >> 8) as u8],
        };
        for byte in bytes {
            self.add(if reversed { byte.reverse_bits() } else { byte });
        }
    }

    /// What CRCDI and CRCDIRB read.
    fn data(&self) -> Result<u16, PeripheralFault> {
        self.data.ok_or(PeripheralFault::Undefined {
            what: "a read of CRCDI or CRCDIRB after a write to CRCDIRB, which SLAU445I section \
                   11.4.2 does not give",
        })
    }
}

impl MemoryMapped for Crc {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        let value = match offset & !1 {
            CRCDI | CRCDIRB => self.data()?,
            CRCINIRES => self.signature,
            CRCRESR => self.signature.reverse_bits(),
            _ => return Err(PeripheralFault::NoModel { register: None, offset }),
        };
        Ok(read_lane(value, offset, size))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        match offset & !1 {
            CRCDI => {
                let old = self.data.unwrap_or(0);
                self.data = Some(write_lane(old, offset, size, value));
                self.add_written(size, value, true);
            }
            CRCDIRB => {
                self.data = None;
                self.add_written(size, value, false);
            }
            CRCINIRES => self.signature = write_lane(self.signature, offset, size, value),
            CRCRESR => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to CRCRESR, which SLAU445I table 11-1 gives as read only and \
                           its bytes as read/write",
                });
            }
            _ => return Err(PeripheralFault::NoModel { register: None, offset }),
        }
        Ok(())
    }
}

impl Peripheral for Crc {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        *self = Crc::new(self.base);
        Ok(())
    }
}
