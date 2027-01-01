//! The packet memory of the USB, the USB SRAM: RM0456 rev 7 sections 71.5.2 and
//! 71.7.
//!
//! Its 512 words hold the packets, and in the first 16 the buffer descriptors:
//! USB_CHEP_TXRXBD_n and USB_CHEP_RXTXBD_n for endpoint n.

use std::ops::Range;

use microsim_core::PeripheralFault;
use microsim_core::sim::Time;

use super::{undefined, unmodelled};

/// The size of the memory in bytes.
pub const SIZE: usize = 2048;

/// The most data of a packet that is not isochronous (USB 2.0 sections 5.5.3,
/// 5.7.3 and 5.8.3).
pub const MAX_PACKET: usize = 64;

// The fields of a buffer descriptor, sections 71.7.1 to 71.7.4.
const ADDR: u32 = 0xFFFF;
const COUNT: u32 = 0x3FF << 16;
const NUM_BLOCK: u32 = 0b1_1111 << 26;
const BLSIZE: u32 = 1 << 31;

/// ES0587 rev 6 section 2.20.1: how long after CTR the memory is complete.
const SETTLES: Time = Time::from_ns(800);

const OUTSIDE: &str = "a packet buffer of the USB outside the USB SRAM";

/// The memory.
#[derive(Clone)]
pub struct Memory {
    /// What was never written is unknown: "Reset value: 0xXXXX XXXX".
    words: Vec<Option<u32>>,
    /// What the last packet was written to, and until when that lasts.
    settles: Option<(Time, [Range<usize>; 2])>,
}

impl Memory {
    pub fn new() -> Memory {
        Memory { words: vec![None; SIZE / 4], settles: None }
    }

    /// The word at `offset`, and whether it is read too soon after a packet.
    pub fn read(&self, offset: usize, now: Time) -> (u32, bool) {
        let is_early = self.settles.as_ref().is_some_and(|(until, ranges)| {
            now < *until && ranges.iter().any(|range| range.contains(&offset))
        });
        (self.words[offset / 4].unwrap_or(0), is_early)
    }

    pub fn write(&mut self, offset: usize, value: u32) {
        self.words[offset / 4] = Some(value);
    }

    fn descriptor(&self, index: usize) -> Result<u32, PeripheralFault> {
        match self.words[index] {
            Some(descriptor) => Ok(descriptor),
            None => undefined("a buffer descriptor in the USB SRAM that was never written"),
        }
    }

    /// Where the buffer of a descriptor starts.
    fn address(descriptor: u32) -> Result<usize, PeripheralFault> {
        match (descriptor & ADDR) as usize {
            address if address % 4 != 0 => {
                undefined("a packet buffer of the USB that is not at a multiple of 4")
            }
            address => Ok(address),
        }
    }

    /// The packet that the descriptor with the index `index` has for the host.
    pub fn packet(&self, index: usize, most: usize) -> Result<Vec<u8>, PeripheralFault> {
        let descriptor = self.descriptor(index)?;
        let count = ((descriptor & COUNT) >> COUNT.trailing_zeros()) as usize;
        let address = Memory::address(descriptor)?;
        if count > most {
            return undefined("a packet of the USB of more than 64 bytes that is not isochronous");
        }
        if address + count > SIZE {
            return undefined(OUTSIDE);
        }
        let byte = |at: usize| Some(self.words[at / 4]?.to_le_bytes()[at % 4]);
        let Some(packet) = (address..address + count).map(byte).collect() else {
            return undefined("a packet of the USB with data that was never written");
        };
        Ok(packet)
    }

    /// How much data the buffer of the descriptor with the index `index` has
    /// room for (table 746).
    pub fn room(&self, index: usize) -> Result<usize, PeripheralFault> {
        let descriptor = self.descriptor(index)?;
        let blocks = ((descriptor & NUM_BLOCK) >> NUM_BLOCK.trailing_zeros()) as usize;
        let room = match descriptor & BLSIZE {
            0 if blocks == 0 => {
                return undefined("a reception buffer of the USB with NUM_BLOCK and BLSIZE at 0");
            }
            0 => 2 * blocks,
            _ => (32 * (blocks + 1)).min(1023),
        };
        if Memory::address(descriptor)? + room > SIZE {
            return undefined(OUTSIDE);
        }
        Ok(room)
    }

    /// Copy a packet from the host to the buffer of the descriptor with the
    /// index `index`, "up to the last available location" (section 71.5.2).
    /// Returns whether it fitted.
    pub fn store(&mut self, index: usize, data: &[u8]) -> Result<bool, PeripheralFault> {
        let room = self.room(index)?;
        let address = Memory::address(self.descriptor(index)?)?;
        for (at, &byte) in (address..address + room).zip(data) {
            let word = &mut self.words[at / 4];
            let mut bytes = word.unwrap_or(0).to_le_bytes();
            bytes[at % 4] = byte;
            *word = Some(u32::from_le_bytes(bytes));
        }
        Ok(data.len() <= room)
    }

    /// Note the length of a packet that has been stored at `now` in the
    /// descriptor with the index `index`.
    pub fn count_set(&mut self, index: usize, count: usize, now: Time) {
        let descriptor = self.words[index].unwrap_or(0);
        self.words[index] = Some(descriptor & !COUNT | (count as u32) << COUNT.trailing_zeros());
        let address = (descriptor & ADDR) as usize;
        let ranges = [4 * index..4 * index + 4, address..address + count];
        self.settles = Some((now + SETTLES, ranges));
    }
}

/// Refuse an access that is not of a word: section 71.7.
pub fn size_check(is_word: bool) -> Result<(), PeripheralFault> {
    if is_word { Ok(()) } else { unmodelled("an access to the USB SRAM that is not of a word") }
}

/// Refuse a packet for which THR512 is set as it goes.
pub fn isochronous_check(count: usize) -> Result<(), PeripheralFault> {
    if count < 512 {
        return Ok(());
    }
    let what = "an isochronous packet of 512 bytes or more, for which USB_ISTR has THR512";
    Err(PeripheralFault::Unmodelled { what })
}
