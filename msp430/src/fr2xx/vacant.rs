//! Vacant memory: where the address space has nothing. SLAU445I section
//! 1.9.2.
//!
//! "Vacant memory is nonexistent memory space. Accesses to vacant memory
//! space generate a system (non)maskable interrupt (SNMI), when the interrupt
//! is enabled (VMAIE = 1). Reads from vacant memory result in the value
//! 3FFFh. In the case of a fetch, this is taken as JMP $." Each access, a
//! read, a write or a fetch, sets VMAIFG in SFRIFG1, see
//! [`crate::fr2xx::sfr`], and a write changes nothing. A byte read gives the
//! byte of 3FFFh that its address selects, as "the value 03FFFh is driven on
//! the data bus", table 1-6, note 2.
//!
//! Vacant memory is what is neither a memory, a memory without a model, such
//! as the boot loader's, nor the peripherals' addresses, 0h to 0FFFh, of the
//! 20-bit address space. An
//! address among the peripherals' that no peripheral has is left out: a
//! fetch from one causes a PUC, section 1.9.2, and a read or a write faults,
//! as the documents do not say whether a peripheral answers in the gaps
//! between its registers.

use std::ops::Range;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::read_lane;
use super::sfr::{IFG1, ifg1};
use super::sys::Shared;

/// The word that vacant memory reads as, which a fetch takes as JMP $.
pub const WORD: u16 = 0x3FFF;

/// The end of the 20-bit address space.
const END: u32 = 0x10_0000;

/// The ranges of vacant memory from `start` to the end of the address
/// space, around `taken`.
pub fn ranges(start: u32, mut taken: Vec<Range<u32>>) -> Vec<Range<u32>> {
    taken.sort_by_key(|range| range.start);
    let mut vacant = Vec::new();
    let mut from = start;
    for range in taken {
        if range.start > from {
            vacant.push(from..range.start);
        }
        from = from.max(range.end);
    }
    if from < END {
        vacant.push(from..END);
    }
    vacant
}

/// Vacant memory, as a peripheral that has the addresses of nothing else.
#[derive(Clone, Debug, Default)]
pub struct Vacant;

/// An access to vacant memory: set VMAIFG.
pub fn accessed(cx: &mut BusCx) {
    cx.shared_mut::<Shared>().sfr[IFG1] |= ifg1::VMAIFG;
}

impl MemoryMapped for Vacant {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        accessed(cx);
        Ok(read_lane(WORD, addr, size))
    }

    fn write(&mut self, _: u32, _: Size, _: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        accessed(cx);
        Ok(())
    }
}

/// Vacant memory keeps nothing.
impl Peripheral for Vacant {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
