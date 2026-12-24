//! The memories of a chip besides its flash and main SRAM, and the addresses
//! that have something on the chip which the model does not.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::Context;

/// What a family's memory map has besides the flash, the main SRAM and the
/// peripherals.
#[derive(Clone, Copy, Debug)]
pub struct MemoryMap {
    /// Where the main SRAM is a second time.
    pub sram_alias: Option<u32>,
    /// Memories and aliases without a model.
    pub unmodelled: &'static [Unmodelled],
}

/// Something on the chip without a model: touching it stops the run, naming it.
#[derive(Clone, Copy, Debug)]
pub struct Unmodelled {
    /// Such as `"BKPSRAM"`.
    pub name: &'static str,
    /// The first and last address of each block.
    pub ranges: &'static [(u32, u32)],
    /// Such as `"the backup SRAM"`.
    pub what: &'static str,
}

impl MemoryMap {
    /// Nothing else, or nothing that is known of.
    pub const PLAIN: MemoryMap = MemoryMap { sram_alias: None, unmodelled: &[] };

    /// RM0456 rev 7 table 6 and figure 3, for the STM32U535 and STM32U545.
    ///
    /// The core reaches SRAM1 and SRAM2 "through the system bus, or through the
    /// C-bus depending on the selected address" (section 2.3.3). Bit 28 of an
    /// address selects its secure alias. No document says what that does while
    /// TrustZone is off, so it is a fault.
    // TODO: find out what the secure aliases do with TZEN = 0 on hardware.
    pub(crate) const U5: MemoryMap = MemoryMap {
        sram_alias: Some(0x0A00_0000),
        unmodelled: &[
            // Table 51.
            Unmodelled {
                name: "system memory",
                ranges: &[(0x0BF9_0000, 0x0BF9_7FFF)],
                what: "the bootloader in the system memory",
            },
            Unmodelled {
                name: "OTP",
                ranges: &[(0x0BFA_0000, 0x0BFA_01FF)],
                what: "the one-time programmable area",
            },
            Unmodelled {
                name: "FDCAN1 RAM",
                ranges: &[(0x4000_AC00, 0x4000_AFFF)],
                what: "the message RAM of the FDCAN1",
            },
            Unmodelled {
                name: "USB RAM",
                ranges: &[(0x4001_6400, 0x4001_6BFF)],
                what: "the packet memory of the USB",
            },
            Unmodelled {
                name: "BKPSRAM",
                ranges: &[(0x4003_6400, 0x4003_6BFF)],
                what: "the backup SRAM",
            },
            Unmodelled {
                name: "secure alias",
                ranges: &[
                    (0x0C00_0000, 0x0FFF_FFFF),
                    (0x3000_0000, 0x3FFF_FFFF),
                    (0x5000_0000, 0x5FFF_FFFF),
                ],
                what: "an address for secure code, with TrustZone off",
            },
        ],
    };
}

/// Add what `map` has without a model.
pub(crate) fn add(map: &MemoryMap, cx: &mut Context) {
    for &Unmodelled { name, ranges, what } in map.unmodelled {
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
