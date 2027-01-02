//! The SHA accelerator. TRM 1.4 chapter 21.
//!
//! It has the working mode "Typical SHA", in which the CPU writes each block
//! and reads the digest: a model computes the block as it is started, and keeps
//! the result back until the accelerator would have it.
//!
//! SHA_M_n_REG and SHA_H_n_REG have the bytes of a message and of its digest in
//! the order of a little-endian memory, which the manual does not say.
//! ESP-IDF's `sha_ll_fill_text_block` and `sha_ll_read_digest` copy them word
//! by word.
//!
//! # Timing model
//!
//! No document has the time that a block takes. Here it is a cycle of
//! CRYPTO_CLK (table 6.2-5) for each round of the algorithm, 80 with SHA-1 and
//! 64 with the others, and [`MORE`]. On an ESP32-C3 of revision 0.4 a program
//! that waits for BUSY took as long with that.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - the working mode DMA-SHA, as the GDMA has no model
//! - an algorithm that the chip does not have
//! - a digest that is read or written, or a block that is started, while the
//!   accelerator works on another

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use crate::Shared;
use crate::block::{Model, READ_ONLY, Refused, WRITE_ONLY};
use crate::clocks::{Beat, Source};

const MODE: u32 = 0x00;
const DMA_BLOCK_NUM: u32 = 0x0C;
const START: u32 = 0x10;
const CONTINUE: u32 = 0x14;
const BUSY: u32 = 0x18;
const DMA_START: u32 = 0x1C;
const DMA_CONTINUE: u32 = 0x20;
const INT_CLEAR: u32 = 0x24;
const INT_ENA: u32 = 0x28;
const DATE: u32 = 0x2C;
const H_0: u32 = 0x40;
const H_7: u32 = 0x5C;
const M_0: u32 = 0x80;

/// The cycles of a block besides its rounds. With 4 to 8 a program sees the end
/// as it did on the chip.
const MORE: u64 = 6;
const M_15: u32 = 0xBC;

/// The values of SHA_MODE_REG (table 21.3-2).
const SHA1: u32 = 0;
const SHA224: u32 = 1;
const SHA256: u32 = 2;

/// The initial hash value H(0) of the algorithm `mode`. FIPS 180-4 sections
/// 5.3.1 to 5.3.3.
fn initial(mode: u32) -> [u32; 8] {
    match mode {
        SHA1 => [0x6745_2301, 0xEFCD_AB89, 0x98BA_DCFE, 0x1032_5476, 0xC3D2_E1F0, 0, 0, 0],
        SHA224 => [
            0xC105_9ED8,
            0x367C_D507,
            0x3070_DD17,
            0xF70E_5939,
            0xFFC0_0B31,
            0x6858_1511,
            0x64F9_8FA7,
            0xBEFA_4FA4,
        ],
        _ => [
            0x6A09_E667,
            0xBB67_AE85,
            0x3C6E_F372,
            0xA54F_F53A,
            0x510E_527F,
            0x9B05_688C,
            0x1F83_D9AB,
            0x5BE0_CD19,
        ],
    }
}

#[derive(Clone)]
pub(crate) struct Sha {
    mode: u32,
    blocks: u32,
    int_ena: u32,
    date: u32,
    /// SHA_H_n_REG, as the algorithms have the words.
    hash: [u32; 8],
    /// SHA_M_n_REG, as written.
    message: [u32; 16],
    /// When the block is done that the accelerator works on.
    done: Time,
}

impl Sha {
    pub fn new() -> Sha {
        Sha {
            mode: 0,
            blocks: 0,
            int_ena: 0,
            date: 0x2019_0402,
            hash: [0; 8],
            message: [0; 16],
            done: Time::ZERO,
        }
    }

    fn is_busy(&self, bus: &BusCx) -> bool {
        bus.time() < self.done
    }

    fn idle_check(&self, bus: &BusCx) -> Result<(), Refused> {
        match self.is_busy(bus) {
            true => Err(Refused::Undefined("an access to the SHA's digest while it is busy")),
            false => Ok(()),
        }
    }

    /// Add the block in SHA_M_n_REG to the hash.
    fn block_add(&mut self, bus: &BusCx) {
        let mut block = [0; 64];
        for (bytes, word) in block.as_chunks_mut().0.iter_mut().zip(self.message) {
            *bytes = word.to_le_bytes();
        }
        let rounds = if self.mode == SHA1 {
            let [a, b, c, d, e, ..] = self.hash;
            let mut state = [a, b, c, d, e];
            sha1::block_api::compress(&mut state, &[block]);
            self.hash[..5].copy_from_slice(&state);
            80
        } else {
            sha2::block_api::compress256(&mut self.hash, &[block]);
            64
        };
        let clocks = &bus.shared::<Shared>().clocks;
        let clock = match clocks.source {
            Source::Pll => Beat::of(160_000_000),
            // CPU_CLK, which APB_CLK is then too (table 6.2-4).
            _ => clocks.apb.beat(),
        };
        self.done = clock.time_of(clock.edges(bus.time()) + rounds + MORE);
    }
}

impl Model for Sha {
    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            MODE => self.mode,
            DMA_BLOCK_NUM => self.blocks,
            START | CONTINUE | DMA_START | DMA_CONTINUE | INT_CLEAR => return Err(WRITE_ONLY),
            BUSY => self.is_busy(bus).into(),
            INT_ENA => self.int_ena,
            DATE => self.date,
            H_0..=H_7 => {
                self.idle_check(bus)?;
                self.hash[((offset - H_0) / 4) as usize].swap_bytes()
            }
            M_0..=M_15 => self.message[((offset - M_0) / 4) as usize],
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        match offset {
            // The boot ROM writes it before each block, also while the
            // accelerator works on the last.
            MODE if value & 7 != self.mode && self.is_busy(bus) => {
                return Err(Refused::Undefined("a change of SHA_MODE while the SHA is busy"));
            }
            MODE => self.mode = value & 7,
            DMA_BLOCK_NUM => self.blocks = value & 0x3F,
            START | CONTINUE if value & 1 != 0 => {
                self.idle_check(bus)?;
                if self.mode > SHA256 {
                    return Err(Refused::Undefined("a SHA_MODE above 2"));
                }
                if offset == START {
                    self.hash = initial(self.mode);
                }
                self.block_add(bus);
            }
            DMA_START | DMA_CONTINUE if value & 1 != 0 => {
                return Err(Refused::Unmodelled("the working mode DMA-SHA"));
            }
            START | CONTINUE | DMA_START | DMA_CONTINUE | INT_CLEAR => {}
            BUSY => return Err(READ_ONLY),
            INT_ENA => self.int_ena = value & 1,
            DATE => self.date = value & 0x3FFF_FFFF,
            H_0..=H_7 => {
                self.idle_check(bus)?;
                self.hash[((offset - H_0) / 4) as usize] = value.swap_bytes();
            }
            // "the software can also write the next message block (to be
            // processed) in registers SHA_M_n_REG, if any, while the hardware
            // starts SHA calculation" (section 21.4.2.1).
            M_0..=M_15 => self.message[((offset - M_0) / 4) as usize] = value,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}
