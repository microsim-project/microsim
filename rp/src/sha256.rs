//! The RP2350's SHA-256 accelerator: RP2350 datasheet section 12.13.
//!
//! It takes a message in blocks of 16 words at WDATA, "one 512-bit block at a
//! time", which software pads. "Once a full block is transferred, the SHA core
//! takes a further 57 cycles to complete the block digest" (section 12.13.2).
//!
//! WDATA is the one register that does not ignore the width of a write: "The
//! bus interface accumulates 8 and 16-bit writes in a 32-bit shift register"
//! (section 12.13.3).
//!
//! The sum's "Contents are undefined when CSR_SUM_VLD is 0" (table 1392). They
//! are the sum of the blocks before then: "if skipped we get the previous
//! block's digest" (section 12.12.4.1). The boot ROM reads them so.
//!
//! DREQ_SHA256 offers the DMA the transfers that the block being written has
//! room for, of the size that DMA_SIZE says: "there is no FIFO, and data goes
//! straight into the core's message schedule", so none while the core digests.
//!
//! Not modelled, and faults: a write to WDATA before the core is ready, which
//! sets ERR_WDATA_NOT_RDY, as the datasheet does not say what becomes of the
//! word, a write that takes the shift register over 32 bits, which "will
//! silently drop data", a processor's write to WDATA while a busy DMA channel
//! is paced by the DREQ, and the reserved DMA_SIZE.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::{self, first};
use sha2::block_api::compress256;

use crate::bus::{Block, Bus, Modelled, Refused};
use crate::dreq::Dreq;

const CSR: u32 = 0x00;
const WDATA: u32 = 0x04;
const SUM0: u32 = 0x08;

/// The bits of CSR (table 1390).
const BSWAP: u32 = 1 << 12;
const DMA_SIZE: u32 = 0b11 << 8;
/// 16 bits, and the unit of the field.
const DMA_SIZE_16: u32 = 1 << 8;
const DMA_SIZE_RESET: u32 = 2 << 8;
const ERR_WDATA_NOT_RDY: u32 = 1 << 4;
const SUM_VLD: u32 = 1 << 2;
const WDATA_RDY: u32 = 1 << 1;
const START: u32 = 1 << 0;

/// The cycles that the core takes for a block (section 12.13.2).
const DIGEST_CYCLES: u64 = 57;

/// The bytes of a block.
const BLOCK_BYTES: usize = 64;

/// The most transfers a DREQ carries. The DMA's counter goes no higher.
const MAX_OFFER: usize = 63;

/// What the sum starts as: "fractional bits of square roots of first 8 primes"
/// (table 1390), from FIPS 180-4 section 5.3.3.
const INITIAL: [u32; 8] = [
    0x6A09_E667,
    0xBB67_AE85,
    0x3C6E_F372,
    0xA54F_F53A,
    0x510E_527F,
    0x9B05_688C,
    0x1F83_D9AB,
    0x5BE0_CD19,
];

/// The registers the model implements.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CSR", offset: CSR, reset: Some(0x1206) },
    // A read is a fault.
    Modelled { name: "WDATA", offset: WDATA, reset: None },
    Modelled { name: "SUM0", offset: SUM0, reset: Some(0) },
    Modelled { name: "SUM1", offset: 0x0C, reset: Some(0) },
    Modelled { name: "SUM2", offset: 0x10, reset: Some(0) },
    Modelled { name: "SUM3", offset: 0x14, reset: Some(0) },
    Modelled { name: "SUM4", offset: 0x18, reset: Some(0) },
    Modelled { name: "SUM5", offset: 0x1C, reset: Some(0) },
    Modelled { name: "SUM6", offset: 0x20, reset: Some(0) },
    Modelled { name: "SUM7", offset: 0x24, reset: Some(0) },
];

/// DREQ_SHA256, which requests a block from reset on.
pub(crate) fn dreq(sim: &mut sim::Builder) -> Dreq {
    Dreq::new(sim, "DREQ_SHA256", BLOCK_BYTES / 4)
}

#[derive(Clone)]
pub(crate) struct Sha256 {
    dreq: Dreq,
    /// The transfers that the DREQ last carried.
    offered: usize,
    /// BSWAP and DMA_SIZE.
    control: u32,
    /// The sum of the blocks that are complete.
    sum: [u32; 8],
    /// The bytes of the block being written, as the core takes them.
    block: Vec<u8>,
    /// The shift register, and how many of its bytes are full.
    shift: (u32, u32),
    /// The sum with the block being digested, and the cycle it is there from.
    digest: Option<([u32; 8], u64)>,
}

impl Sha256 {
    /// The accelerator after reset.
    pub(crate) fn new(dreq: Dreq) -> Sha256 {
        Sha256 {
            dreq,
            offered: BLOCK_BYTES / 4,
            control: BSWAP | DMA_SIZE_RESET,
            sum: [0; 8],
            block: Vec::new(),
            shift: (0, 0),
            digest: None,
        }
    }

    /// Complete the digest if it is due by `cycle`.
    fn settle(&mut self, cycle: u64) {
        if let Some((sum, _)) = self.digest.take_if(|&mut (_, ends)| cycle >= ends) {
            self.sum = sum;
        }
    }

    /// Take the lowest bytes of `value`, as many as `size` has.
    fn data(&mut self, value: u32, size: Size, cx: &BusCx) -> Result<(), Refused> {
        if !cx.outside() && self.dreq.served(cx.nets) {
            return Err(Refused::Unmodelled("a core's write to WDATA while the DMA serves it"));
        }
        if self.digest.is_some() {
            return Err(Refused::Unmodelled("a write to WDATA while WDATA_RDY is 0"));
        }
        let (shift, full) = self.shift;
        let bytes = match size {
            Size::Byte => 1,
            Size::Half => 2,
            Size::Word => 4,
        };
        if full + bytes > 4 {
            return Err(Refused::Unmodelled("writes to WDATA of widths that do not make a word"));
        }
        let kept = value & (u32::MAX >> (32 - 8 * bytes));
        self.shift = (shift | kept << (8 * full), full + bytes);
        if full + bytes < 4 {
            return Ok(());
        }
        let (word, _) = std::mem::take(&mut self.shift);
        let swap = self.control & BSWAP != 0;
        self.block.extend(if swap { word.to_le_bytes() } else { word.to_be_bytes() });
        if let Ok(block) = <[u8; BLOCK_BYTES]>::try_from(&self.block[..]) {
            let mut sum = self.sum;
            compress256(&mut sum, &[block]);
            self.digest = Some((sum, cx.cycle + DIGEST_CYCLES));
            self.block.clear();
        }
        Ok(())
    }

    /// The transfers of DMA_SIZE that the block has room for.
    fn room(&self) -> usize {
        if self.digest.is_some() {
            return 0;
        }
        let left = BLOCK_BYTES - self.block.len() - self.shift.1 as usize;
        (left >> ((self.control & DMA_SIZE) / DMA_SIZE_16)).min(MAX_OFFER)
    }

    /// Offer the DMA the room there is at the cycle `cx.cycle`. Gives the one
    /// at which the digest under way is complete.
    fn offer(&mut self, cx: &mut BusCx) -> Option<u64> {
        self.settle(cx.cycle);
        let room = self.room();
        if room != self.offered {
            self.dreq.offer(room, cx);
            self.offered = room;
        }
        self.digest.map(|(_, ends)| ends)
    }

    /// WDATA_RDY and SUM_VLD.
    fn flags(&self) -> u32 {
        let ready = self.digest.is_none();
        let valid = ready && self.block.is_empty() && self.shift.1 == 0;
        (if ready { WDATA_RDY } else { 0 }) | (if valid { SUM_VLD } else { 0 })
    }
}

impl Block for Sha256 {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.settle(cx.cycle);
        match offset {
            CSR => Ok(self.control | self.flags()),
            // Type WF in table 1391, which does not say what a read gives.
            WDATA => Err(Refused::Unmodelled("a read of a write-only register")),
            _ => {
                let word = offset.checked_sub(SUM0).ok_or(Refused::NoModel)? / 4;
                self.sum.get(word as usize).copied().ok_or(Refused::NoModel)
            }
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.settle(cx.cycle);
        match offset {
            CSR => {
                if value & DMA_SIZE == DMA_SIZE {
                    return Err(Refused::Unmodelled("the reserved DMA_SIZE of the SHA-256"));
                }
                self.control = value & (BSWAP | DMA_SIZE);
                if value & START != 0 {
                    let (control, offered) = (self.control, self.offered);
                    *self = Sha256 { control, offered, sum: INITIAL, ..Sha256::new(self.dreq) };
                }
                Ok(())
            }
            WDATA => self.data(value, Size::Word, cx),
            SUM0..=0x24 => Err(Refused::Unmodelled("a write to a read-only register")),
            _ => Err(Refused::NoModel),
        }
    }

    fn write_narrow(
        &mut self,
        offset: u32,
        value: u32,
        size: Size,
        cx: &mut BusCx,
    ) -> Option<Result<(), Refused>> {
        (offset == WDATA).then(|| {
            self.settle(cx.cycle);
            self.data(value, size, cx)
        })
    }

    fn clears(&self, offset: u32) -> u32 {
        if offset == CSR { ERR_WDATA_NOT_RDY } else { 0 }
    }

    fn reset(&mut self) {
        *self = Sha256 { offered: self.offered, ..Sha256::new(self.dreq) };
    }
}

/// Keep the DREQ at the room there is.
pub(crate) async fn run(cx: Cx<Bus<Sha256>>) {
    loop {
        let ends = cx.access(|sha256, bus| sha256.block.offer(bus));
        let mut waits = vec![cx.written()];
        waits.extend(ends.map(|cycle| cx.until(cycle)));
        first(waits).await;
    }
}
