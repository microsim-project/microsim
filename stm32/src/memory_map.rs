//! The memories of a chip besides its flash and main SRAM, and the addresses
//! that have something on the chip which the model does not.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::Context;

/// The size of a page of SRAM1 on a chip with an SRAM2, whose pages each have a
/// supply of their own: RM0456 rev 7 section 10.10.2.
pub(crate) const SRAM1_PAGE: u32 = 0x1_0000;

/// The size of SRAM2's first page, which PWR_CR1's RRSB1 is for: RM0456 rev 7
/// section 10.10.1. RRSB2 is for the rest.
pub(crate) const SRAM2_PAGE_1: u32 = 0x2000;

/// What a family's memory map has besides the flash, the main SRAM and the
/// peripherals.
#[derive(Clone, Copy, Debug)]
pub struct MemoryMap {
    /// Where the main SRAM is a second time.
    pub sram_alias: Option<u32>,
    /// Memories and aliases without a model.
    pub unmodelled: &'static [Unmodelled],
    /// Those besides, while TrustZone is off and while it is on, on a chip that
    /// has it.
    pub trustzone: [&'static [Unmodelled]; 2],
}

/// Something on the chip without a model: touching it stops the run, naming it.
#[derive(Clone, Copy, Debug)]
pub struct Unmodelled {
    /// Such as `"system memory"`.
    pub name: &'static str,
    /// The first and last address of each block.
    pub ranges: &'static [(u32, u32)],
    /// Such as `"the bootloader in the system memory"`.
    pub what: &'static str,
}

impl MemoryMap {
    /// Nothing else, or nothing that is known of.
    pub const PLAIN: MemoryMap =
        MemoryMap { sram_alias: None, unmodelled: &[], trustzone: [&[], &[]] };
}

/// Add what `map` has without a model.
pub(crate) fn add(map: &MemoryMap, cx: &mut Context) {
    #[cfg(feature = "stm32u5")]
    let others = map.trustzone[usize::from(cx.trustzone)];
    #[cfg(not(feature = "stm32u5"))]
    let others = &[];
    for &Unmodelled { name, ranges, what } in map.unmodelled.iter().chain(others) {
        let (first, others) = ranges.split_first().expect("it has a block");
        let id = cx.builder.peripheral(name, first.0, first.1, Refusing(what));
        for &(first, last) in others {
            cx.builder.claim(id, first, last);
        }
    }
}

/// Refuses every access.
struct Refusing(&'static str);

impl MemoryMapped for Refusing {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: self.0 })
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: self.0 })
    }
}

impl Peripheral for Refusing {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
