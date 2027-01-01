//! The RAM interface of the ATtiny40, RAMAR and RAMDR: doc8263B section 5.2.3.
//!
//! RAMAR has the address of a byte of SRAM, and an access of RAMDR is one of
//! that byte. It counts from the start of the memory, "linearly in the range
//! 0..255" (section 5.4.1), while the data space has SRAM from 0x40 on. So the
//! addresses from 0x40 on are those of the data space, and those below it are
//! of its last 64 bytes, at 0x100 to 0x13F (table 5-1).
//!
//! An access of RAMDR by the program does not reach this model: the CPU's bus
//! has SRAM, and asks for the address (`chip.rs`). SBI and CBI on it are a
//! fault, as the datasheet and Microchip's simulator core differ about the bits
//! that they leave alone.
//!
//! "The initial value of RAMAR is undefined and a proper value must be
//! therefore written before the RAM may be accessed". An access before that is
//! a fault. A read of RAMAR itself is a finding, as an interrupt handler may
//! save it.

use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::{Finding, PeripheralFault};

/// The registers' names in the descriptions.
pub(crate) const RAMAR: &str = "RAMAR";
pub(crate) const RAMDR: &str = "RAMDR";

/// The size of the SRAM that the interface reaches.
pub(crate) const SIZE: u16 = 0x100;

/// The first address of SRAM in the data space, and the first that RAMAR does
/// not share with it.
const SRAM: u16 = 0x40;

/// RAMAR, and what RAMDR is to a debugger.
#[derive(Clone, Debug)]
pub(crate) struct RamInterface {
    /// Where RAMAR is on this device.
    ramar: u16,
    /// RAMAR, once the program has written it.
    address: Option<u8>,
}

impl RamInterface {
    pub fn new(ramar: u16) -> Self {
        RamInterface { ramar, address: None }
    }

    /// The address in the data space of the byte that RAMDR is.
    pub fn data_address(&self) -> Result<u16, PeripheralFault> {
        match self.address.map(u16::from) {
            Some(address) if address < SRAM => Ok(SIZE + address),
            Some(address) => Ok(address),
            None => Err(PeripheralFault::Undefined {
                what: "an access of RAMDR before RAMAR is written after a reset",
            }),
        }
    }

    fn check(&self, addr: u32) -> Result<(), PeripheralFault> {
        if addr == u32::from(self.ramar) {
            return Ok(());
        }
        Err(PeripheralFault::Unmodelled {
            what: "an access of RAMDR by other than the program, which reaches SRAM itself",
        })
    }
}

impl MemoryMapped for RamInterface {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.check(addr)?;
        if self.address.is_none() {
            cx.report(Finding::undefined_register(cx.time(), RAMAR));
        }
        Ok(self.address.unwrap_or_default().into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.check(addr)?;
        self.address = Some(value as u8);
        Ok(())
    }
}

impl Peripheral for RamInterface {
    fn poll(&mut self, _: &mut BusCx) {}

    /// Section 5.4.1: the initial value is undefined.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.address = None;
        Ok(())
    }
}
