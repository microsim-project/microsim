//! What a channel of a DMA with blocks has beyond the STM32's.
//!
//! This is the PY32F032's: PY32F032 Reference Manual (Chinese) V0.3 sections
//! 11.3.5 and 11.4. It has the STM32's registers and flags but for this:
//!
//! - The items of DMA_CNDTRx are a block. HTIF and TCIF are the block's, and
//!   are called HBTIF and BTCIF. A flag in GIF's place, TCIF, rises after the
//!   last block, and hardware clears EN then.
//! - In circular mode, NBT in DMA_CCCFGRx is the number of blocks, and 0 is for
//!   no end. A last block of NDTL items may follow them.
//! - An address may go down, and may go on where it is in the next block.
//! - With BTCSUSP, a channel in circular mode waits after a block until BTCIF
//!   is cleared.
//! - A memory-to-memory transfer keeps the bus until its end, or with M2MARB
//!   lets the arbiter pick anew after each item.
//! - With TRANST, one request is for a whole block, and is acknowledged with
//!   its last item.
//! - There are as many priorities as channels: seven on the PY32L090 (PY32L090
//!   Reference Manual (Chinese) V0.2 sections 9.3.4 and 9.5.3).

use microsim_core::PeripheralFault;

use super::{CIRC, DIR, EN, MEM2MEM, MINC, PINC};

/// The offset of DMA_CCCFGR1.
pub const CCCFGR: u32 = 0x18;

// DMA_CCRx, section 11.4.3. BTCIE, HBTIE and TEIE, DIR and CIRC are a place
// above the STM32's TCIE, HTIE, TEIE, DIR and CIRC.
const TCIE: u32 = 1 << 1;
const TRANST: u32 = 1 << 7;
const MEM2MEM_HERE: u32 = 1 << 19;
const PNORLD: u32 = 1 << 20;
const MNORLD: u32 = 1 << 21;
const BTCSUSP: u32 = 1 << 22;
const M2MARB: u32 = 1 << 23;
/// What may change while EN is set: its table has the others read-only then.
pub const WHILE_ENABLED: u32 = 0b1_1111;

/// DMA_CCRx and DMA_CCCFGRx of a channel, and where it is in its blocks.
#[derive(Clone, Copy, Debug, Default)]
pub struct Blocks {
    /// The channels of the DMA, which has as many priorities.
    channels: u32,
    /// DMA_CCRx as it was written.
    pub ccr: u32,
    /// The blocks and the items of the last block that are left.
    nbt: u32,
    ndtl: u32,
    /// The block under way is that of NDTL.
    is_tail: bool,
}

impl Blocks {
    /// Those of a channel of a DMA that has `channels`.
    pub fn new(channels: u32) -> Blocks {
        Blocks { channels, ..Blocks::default() }
    }

    /// PL.
    pub fn priority(&self) -> u32 {
        self.ccr >> 16 & 0b111
    }

    /// Take DMA_CCRx at `value`. Returns it as the STM32's.
    pub fn ccr_take(&mut self, value: u32) -> Result<u32, PeripheralFault> {
        let field = |shift: u32, bits: u32| value >> shift & bits;
        let refused = |what| Err(PeripheralFault::Unmodelled { what });
        if value >> 24 != 0 {
            return refused("a reserved bit of DMA_CCRx");
        }
        if field(16, 0b111) >= self.channels || field(8, 0b11) == 0b11 || field(10, 0b11) == 0b11 {
            return refused("a reserved value of DMA_CCRx's PL, PINC or MINC");
        }
        self.ccr = value;
        let bit = |set: bool, bit: u32| if set { bit } else { 0 };
        Ok(value & EN
            | field(2, 0b1_1111) << 1
            | bit(field(8, 0b11) != 0, PINC)
            | bit(field(10, 0b11) != 0, MINC)
            | field(12, 0b1111) << 8
            | bit(value & MEM2MEM_HERE != 0, MEM2MEM))
    }

    pub fn cccfgr(&self) -> u32 {
        self.ndtl << 16 | self.nbt
    }

    pub fn cccfgr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & 0xFF00 != 0 {
            return Err(PeripheralFault::Unmodelled { what: "a reserved bit of DMA_CCCFGRx" });
        }
        (self.nbt, self.ndtl) = (value & 0xFF, value >> 16);
        Ok(())
    }

    /// Whether the interrupt after the last block is enabled.
    pub fn interrupts_at_the_end(&self) -> bool {
        self.ccr & TCIE != 0
    }

    pub fn is_tail(&self) -> bool {
        self.is_tail
    }

    pub fn start(&mut self) {
        self.is_tail = false;
    }

    /// A step of the peripheral's or the memory's address is down.
    pub fn goes_down(&self) -> (bool, bool) {
        (self.ccr >> 8 & 0b11 == 0b10, self.ccr >> 10 & 0b11 == 0b10)
    }

    /// The peripheral's and the memory's address start again with a block.
    pub fn reloads(&self) -> (bool, bool) {
        (self.ccr & PNORLD == 0, self.ccr & MNORLD == 0)
    }

    /// A request is for a whole block.
    pub fn is_bulk(&self) -> bool {
        self.ccr & (TRANST | MEM2MEM_HERE) == TRANST
    }

    /// The channel keeps the bus until its last item.
    pub fn holds_the_bus(&self) -> bool {
        self.ccr & (MEM2MEM_HERE | M2MARB) == MEM2MEM_HERE
    }

    /// The channel waits after a block for BTCIF to be cleared.
    pub fn suspends(&self) -> bool {
        self.ccr & (BTCSUSP | CIRC << 1) == BTCSUSP | CIRC << 1
    }

    /// An item of the block is done.
    pub fn count(&mut self) {
        if self.is_tail {
            self.ndtl -= 1;
        }
    }

    /// A block of `programmed` items is over. Returns the items of the next, if
    /// there is one.
    pub fn next(&mut self, programmed: u32) -> Option<u32> {
        if self.ccr & CIRC << 1 == 0 || self.is_tail {
            return None;
        }
        if self.nbt == 0 {
            return Some(programmed);
        }
        self.nbt -= 1;
        if self.nbt != 0 {
            return Some(programmed);
        }
        self.is_tail = self.ndtl != 0;
        self.is_tail.then_some(self.ndtl)
    }
}

const _: () = assert!(DIR << 1 == 1 << 5 && CIRC << 1 == 1 << 6);
