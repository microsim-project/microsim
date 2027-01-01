//! The doorbells of the RP2350: section 3.1.6 of its datasheet.
//!
//! "There are 8 doorbell flags in each direction, combined into a single
//! doorbell interrupt per core." A core can set and clear its own flags and the
//! other's. The datasheet does not say what comes of a flag that one core sets
//! in the cycle in which the other clears it. Here core 0 is the first of the
//! two.
// TODO: check on hardware which of the two wins.

use microsim_core::peripheral::BusCx;

use crate::bus::{Refused, Requests};

const OUT_SET: u32 = 0x180;
const OUT_CLR: u32 = 0x184;
const IN_SET: u32 = 0x188;
const IN_CLR: u32 = 0x18C;

/// The first and the last register of the doorbells.
pub(super) const FIRST: u32 = OUT_SET;
pub(super) const LAST: u32 = IN_CLR;

/// The flags in each register (tables 74 to 77).
const FLAGS: u32 = 0xFF;

#[derive(Default)]
pub(super) struct Doorbells {
    /// The flags that are set for each core.
    incoming: [u32; 2],
    /// The cores whose interrupt is requested, one bit each.
    requests: Requests,
}

/// The core whose flags the register at `offset` has, for an access by `core`.
fn rung(offset: u32, core: usize) -> Result<usize, Refused> {
    match offset {
        OUT_SET | OUT_CLR => Ok(1 - core),
        IN_SET | IN_CLR => Ok(core),
        _ => Err(Refused::NoModel),
    }
}

impl Doorbells {
    /// The registers that set flags and those that clear them "return the same
    /// result".
    pub(super) fn read(&self, offset: u32, cx: &BusCx) -> Result<u32, Refused> {
        Ok(self.incoming[rung(offset, cx.core())?])
    }

    pub(super) fn write(&mut self, offset: u32, value: u32, cx: &BusCx) -> Result<(), Refused> {
        let flags = &mut self.incoming[rung(offset, cx.core())?];
        match offset {
            OUT_SET | IN_SET => *flags |= value & FLAGS,
            _ => *flags &= !value,
        }
        let rings = |core: usize| u32::from(self.incoming[core] != 0) << core;
        self.requests.set(cx.cycle, rings(0) | rings(1));
        Ok(())
    }

    /// The cores whose interrupt is requested at the edge `cycle`, one bit
    /// each: it "remains raised until all bits are cleared".
    pub(super) fn requested(&self, cycle: u64) -> u32 {
        self.requests.at(cycle)
    }
}
