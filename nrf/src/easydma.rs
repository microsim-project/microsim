//! EasyDMA, by which a peripheral reads and writes the RAM.
//!
//! 4413_417 v1.11 section 4.6. A channel has a pointer to a buffer, PTR, its
//! size, MAXCNT, and AMOUNT, which counts what the last transfer moved. Some
//! have LIST, with which each transfer continues where the last one's buffer
//! ended.
//!
//! An access takes no time here and never waits for the RAM.
// TODO: model the accesses to a RAM slave that has another master at the same
// time, and what each peripheral does then.

use crate::interface::Refused;
use crate::nvmc::Area;

/// Where most peripherals have their channels: RXD.PTR and TXD.PTR.
pub(crate) const RXD: u32 = 0x534;
pub(crate) const TXD: u32 = 0x544;

/// The offsets of the registers from PTR.
const PTR: u32 = 0x0;
const MAXCNT: u32 = 0x4;
const AMOUNT: u32 = 0x8;
const LIST: u32 = 0xC;

/// The buffer of a transfer. The first `taken` bytes have been, or are being,
/// transferred, and the first `done` have been.
#[derive(Clone, Copy)]
pub(crate) struct Buffer {
    pub address: u32,
    pub size: u32,
    pub taken: u32,
    pub done: u32,
}

/// The registers of a channel.
#[derive(Clone, Copy, Default)]
pub(crate) struct Channel {
    ptr: u32,
    maxcnt: u32,
    pub amount: u32,
    /// LIST: use the array list. Not every channel has the register.
    list: Option<bool>,
    /// MAXCNT and AMOUNT count samples of 16 bits, not bytes.
    has_samples: bool,
}

impl Channel {
    /// A channel with the register LIST.
    pub fn with_list() -> Channel {
        Channel { list: Some(false), ..Channel::default() }
    }

    /// A channel that transfers samples of 16 bits, of which MAXCNT has the
    /// number.
    pub fn of_samples() -> Channel {
        Channel { has_samples: true, ..Channel::default() }
    }

    /// The buffer of a transfer that starts, which must be in `ram`.
    ///
    /// "If the TXD.PTR and the RXD.PTR are not pointing to the Data RAM region,
    /// an EasyDMA transfer may result in a HardFault or RAM corruption."
    ///
    /// The array list "assumes that the list is organized as a linear array
    /// where items are located one after the other in RAM", so PTR moves on by
    /// a buffer.
    // TODO: check on hardware that PTR reads as the next buffer's address.
    pub fn buffer(&mut self, (start, size): Area) -> Result<Buffer, Refused> {
        let bytes = if self.has_samples { 2 * self.maxcnt } else { self.maxcnt };
        if self.has_samples && !self.ptr.is_multiple_of(2) {
            return Err(Refused::Undefined("an EasyDMA buffer of samples at an odd address"));
        }
        let first = u64::from(self.ptr);
        let ram = u64::from(start)..=u64::from(start) + u64::from(size);
        if bytes != 0 && !(ram.contains(&first) && ram.contains(&(first + u64::from(bytes)))) {
            return Err(Refused::Undefined("an EasyDMA buffer outside the RAM"));
        }
        let buffer = Buffer { address: self.ptr, size: bytes, taken: 0, done: 0 };
        if self.list == Some(true) {
            self.ptr += self.maxcnt;
        }
        Ok(buffer)
    }

    /// Read the register at `offset` from PTR.
    pub fn read(&self, offset: u32) -> Result<u32, Refused> {
        Ok(match offset {
            PTR => self.ptr,
            MAXCNT => self.maxcnt,
            AMOUNT => self.amount,
            LIST => self.list.ok_or(Refused::NoModel)?.into(),
            _ => return Err(Refused::NoModel),
        })
    }

    /// Write the register at `offset` from PTR.
    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        match offset {
            PTR => self.ptr = value,
            MAXCNT if value > 0xFFFF => {
                return Err(Refused::Undefined("a MAXCNT above 0xFFFF"));
            }
            MAXCNT if self.has_samples && value > 0x7FFF => {
                return Err(Refused::Undefined("a MAXCNT above 0x7FFF"));
            }
            MAXCNT => self.maxcnt = value,
            AMOUNT => {
                return Err(Refused::Undefined("a write of AMOUNT, which can only be read"));
            }
            LIST if self.list.is_none() => return Err(Refused::NoModel),
            LIST if value > 1 => return Err(Refused::Undefined("a reserved value of LIST")),
            LIST => self.list = Some(value == 1),
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}
