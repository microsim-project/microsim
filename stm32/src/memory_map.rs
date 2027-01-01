//! The memories of a chip besides its flash and main SRAM, and the addresses
//! that have something on the chip which the model does not.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::Context;
#[cfg(feature = "stm32u5")]
use crate::Description;

/// The size of a page of SRAM1 on a chip with an SRAM2, whose pages each have a
/// supply of their own: RM0456 rev 7 section 10.10.2.
pub(crate) const SRAM1_PAGE: u32 = 0x1_0000;

/// The size of SRAM2's first page, which PWR_CR1's RRSB1 is for: RM0456 rev 7
/// section 10.10.1. RRSB2 is for the rest.
pub(crate) const SRAM2_PAGE_1: u32 = 0x2000;

/// The size of a page of SRAM3 or SRAM5, whose pages each have a supply of
/// their own: RM0456 rev 7 table 45.
#[cfg(feature = "stm32u5")]
pub(crate) const SRAM3_PAGE: u32 = 0x1_0000;

/// The names of the pages of SRAM1, SRAM3 and SRAM5.
pub(crate) const SRAM1_PAGES: [&str; 12] = [
    "ram",
    "sram1 page 2",
    "sram1 page 3",
    "sram1 page 4",
    "sram1 page 5",
    "sram1 page 6",
    "sram1 page 7",
    "sram1 page 8",
    "sram1 page 9",
    "sram1 page 10",
    "sram1 page 11",
    "sram1 page 12",
];
#[cfg(feature = "stm32u5")]
const SRAM3_PAGES: [&str; 13] = [
    "sram3 page 1",
    "sram3 page 2",
    "sram3 page 3",
    "sram3 page 4",
    "sram3 page 5",
    "sram3 page 6",
    "sram3 page 7",
    "sram3 page 8",
    "sram3 page 9",
    "sram3 page 10",
    "sram3 page 11",
    "sram3 page 12",
    "sram3 page 13",
];
#[cfg(feature = "stm32u5")]
const SRAM5_PAGES: [&str; 13] = [
    "sram5 page 1",
    "sram5 page 2",
    "sram5 page 3",
    "sram5 page 4",
    "sram5 page 5",
    "sram5 page 6",
    "sram5 page 7",
    "sram5 page 8",
    "sram5 page 9",
    "sram5 page 10",
    "sram5 page 11",
    "sram5 page 12",
    "sram5 page 13",
];

/// The name and the base of each of SRAM3's pages in `chip`.
#[cfg(feature = "stm32u5")]
pub(crate) fn sram3_pages(chip: &Description) -> impl Iterator<Item = (&'static str, u32)> {
    pages(&SRAM3_PAGES, chip.sram3)
}

/// The same of SRAM5.
#[cfg(feature = "stm32u5")]
pub(crate) fn sram5_pages(chip: &Description) -> impl Iterator<Item = (&'static str, u32)> {
    pages(&SRAM5_PAGES, chip.sram5)
}

/// The pages of `sram`, with its base and its size, by the `names` of as many
/// as it can have.
#[cfg(feature = "stm32u5")]
fn pages(
    names: &'static [&'static str],
    sram: Option<(u32, u32)>,
) -> impl Iterator<Item = (&'static str, u32)> {
    let (base, size) = sram.unwrap_or_default();
    assert!(size.div_ceil(SRAM3_PAGE) as usize <= names.len(), "each page has a name");
    names.iter().copied().zip((base..base + size).step_by(SRAM3_PAGE as usize))
}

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
