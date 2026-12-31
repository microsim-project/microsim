//! What the serial NOR flash memories have in common: their bus, and the block
//! protect bits of their status registers.

use std::ops::Range;

use microsim_proto::spi::{Deselected, Target};

#[cfg(test)]
pub mod testing;

/// The data lines of a part of an instruction.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Lines {
    One,
    Two,
    Four,
}

/// The chip's side of the bus, with one, two or four data lines.
pub struct Bus {
    pub spi: Target,
}

impl Bus {
    /// Whether /CS rises after `clocks` clocks of the instruction.
    pub async fn ends_after(&mut self, clocks: u64) -> bool {
        self.spi.ignore().await;
        self.spi.clocks() == clocks
    }

    /// An address of three bytes.
    pub async fn address(&mut self, lines: Lines) -> Result<usize, Deselected> {
        let mut address = 0;
        for _ in 0..3 {
            address = address << 8 | usize::from(self.receive(lines).await?);
        }
        Ok(address)
    }

    pub async fn receive(&mut self, lines: Lines) -> Result<u8, Deselected> {
        match lines {
            Lines::One => self.spi.receive().await,
            Lines::Two => self.spi.dual_receive().await,
            Lines::Four => self.spi.quad_receive().await,
        }
    }

    pub async fn send(&mut self, byte: u8, lines: Lines) -> Result<(), Deselected> {
        match lines {
            Lines::One => self.spi.send(byte).await,
            Lines::Two => self.spi.dual_send(byte).await,
            Lines::Four => self.spi.quad_send(byte).await,
        }
    }

    /// Drive `lines` to a level nobody knows from here on.
    pub async fn send_unknown(&mut self, lines: Lines) -> Result<(), Deselected> {
        match lines {
            Lines::One => self.spi.transmit(0, 0xFF).await,
            Lines::Two => self.spi.dual_send_unknown().await,
            Lines::Four => self.spi.quad_send_unknown().await,
        }
    }

    /// The bytes until /CS rises, and whether the last is whole.
    pub async fn data(&mut self, lines: Lines) -> (Vec<u8>, bool) {
        let (mut bytes, from) = (Vec::new(), self.spi.clocks());
        while let Ok(byte) = self.receive(lines).await {
            bytes.push(byte);
        }
        let per_byte = match lines {
            Lines::One => 8,
            Lines::Two => 4,
            Lines::Four => 2,
        };
        (bytes, (self.spi.clocks() - from).is_multiple_of(per_byte))
    }
}

/// Program `page` into `memory`: clear the bits that it has as 0.
pub fn program(memory: &mut [u8], page: &[u8]) {
    for (byte, new) in memory.iter_mut().zip(page) {
        *byte &= new;
    }
}

const SECTOR: usize = 4 * 1024;
const BLOCK: usize = 64 * 1024;

/// The block protect bits of the first status register: three for the size, the
/// one that takes the bottom of the memory and the one that counts in sectors.
const SIZE_BITS: u8 = 0b111 << 2;
const BOTTOM: u8 = 1 << 5;
const SECTORS: u8 = 1 << 6;
/// CMP, S14, in the second status register, which protects the rest instead.
const COMPLEMENT: u8 = 1 << 6;

/// Whether the block protect bits of `status`, the first two status registers,
/// protect any of `range` in a memory of `size` bytes.
pub fn is_block_protected(range: &Range<usize>, status: [u8; 2], size: usize) -> bool {
    let bounded = selected(status[0], size);
    if status[1] & COMPLEMENT == 0 {
        range.start < bounded.end && bounded.start < range.end
    } else {
        range.start < bounded.start || bounded.end < range.end
    }
}

/// What the block protect bits select, which is protected with CMP at 0.
fn selected(status: u8, size: usize) -> Range<usize> {
    let bits = (status & SIZE_BITS) >> 2;
    let selected = match bits {
        0 => 0,
        6 | 7 => size,
        // The lowest bit counts for nothing with the highest set.
        _ if status & SECTORS != 0 => SECTOR << (bits - 1).min(3),
        _ => BLOCK << (bits - 1),
    };
    if status & BOTTOM == 0 { size - selected..size } else { 0..selected }
}
