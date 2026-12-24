//! The flash memory interface of the STM32U5: RM0456 rev 7 chapter 7.
//!
//! Only the access control register, FLASH_ACR, is modelled. Its LATENCY sets
//! the wait states of a flash read, and its LPM the low-power reads, which take
//! longer. Both limit HCLK by the voltage range (tables 54 and 55): see
//! [`crate::clocks::FlashLimits::U5`]. The check works both ways: RCC refuses
//! to raise HCLK beyond what they allow, and FLASH refuses to lower LATENCY or
//! to set LPM below what HCLK needs. What wait states cost in time is not
//! modelled, nor what the prefetch saves.
//!
//! PRFTEN is kept. It "must be set only if at least one wait state is needed"
//! (section 7.3.3), but ST's HAL sets it as firmware starts, at 4 MHz without a
//! wait state. So the model takes it at any LATENCY.
// TODO: measure on hardware what a wait state costs with and without the
// prefetch and the ICACHE, and model it. RM0456 says that a new LATENCY or LPM
// is to be read back, but not how long that takes. The model makes it at once.
//!
//! Not modelled, and a fault: the power-down modes of the banks, with PDREQ1,
//! PDREQ2 and SLEEP_PD, reserved bits, and the other registers, for programming
//! and erasing flash, the option bytes and the protection of the flash.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::clocks::FlashLimits;
use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub const ACR: u32 = 0x00;

// FLASH_ACR, section 7.9.1.
pub const LATENCY: u32 = 0b1111;
pub const PRFTEN: u32 = 1 << 8;
pub const LPM: u32 = 1 << 11;
pub const PDREQ1: u32 = 1 << 12;
pub const PDREQ2: u32 = 1 << 13;
pub const SLEEP_PD: u32 = 1 << 14;

/// The one register the model implements.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "ACR", offset: ACR, reset: Some(0) }];

/// The flash interface of the STM32U5, of which only FLASH_ACR is modelled.
pub struct Flash {
    base: u32,
    names: Names,
    gate: Gate,
    acr: u32,
}

/// Add FLASH.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let flash = Flash::new(description, cx.gate(&description.name));
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, flash);
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Flash {
    fn new(description: &PeripheralDescription, gate: Gate) -> Self {
        Flash { base: description.base, names: Names::new(description), gate, acr: 0 }
    }

    /// The offset of an access at `addr`, if it is FLASH_ACR's and FLASH has
    /// its clock.
    fn acr(&self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return unmodelled("the flash interface with its clock disabled in RCC");
        }
        let offset = addr - self.base;
        if offset & !3 == ACR { Ok(offset) } else { Err(self.names.no_model(offset)) }
    }

    /// Take a new FLASH_ACR.
    fn write_acr(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & (PDREQ1 | PDREQ2 | SLEEP_PD) != 0 {
            return unmodelled("a power-down mode of the flash (FLASH_ACR PDREQ or SLEEP_PD)");
        }
        if value & !(LATENCY | PRFTEN | LPM) != 0 {
            return unmodelled("a reserved bit of FLASH_ACR");
        }
        let limits = if value & LPM != 0 { FlashLimits::U5_LOW_POWER } else { FlashLimits::U5 };
        let now = cx.clock.time_of_edge(cx.cycle);
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        clocks.settle(now)?;
        clocks.set_flash_reads(limits, value & LATENCY)?;
        self.acr = value;
        Ok(())
    }
}

/// FLASH_ACR takes words, half-words and bytes (section 7.9.1).
impl MemoryMapped for Flash {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (mask, shift) = crate::rcc::lanes(self.acr(addr, cx)?, size);
        Ok((self.acr & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (mask, shift) = crate::rcc::lanes(self.acr(addr, cx)?, size);
        self.write_acr(self.acr & !mask | value << shift & mask, cx)
    }
}

/// Nothing here changes over time.
impl Peripheral for Flash {
    fn poll(&mut self, _: &mut BusCx) {}

    /// FLASH_ACR goes back to its reset value. What it sets in the clock tree,
    /// the chip puts back itself.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.acr = 0;
        Ok(())
    }
}
