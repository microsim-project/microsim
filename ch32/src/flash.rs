//! The flash's wait states: reference manual V1.9 section 16.3.1.
//!
//! FLASH_ACTLR's LATENCY is 0 for a SYSCLK of up to 24 MHz and 1 for one of up
//! to 48 MHz. The manual only recommends these, but does not say what a faster
//! clock does, so one is a fault.
//!
//! The core does not wait for them: its cycles are not measured yet.
// TODO: measure on hardware what a wait state costs.
//!
//! Unlocking, erasing and programming the flash and its option bytes have no
//! model: the other registers are a fault that names them.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::rcc::word_check;

const ACTLR: u32 = 0x00;
const LATENCY: u32 = 0b11;

/// The registers the model implements.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "ACTLR", offset: ACTLR, reset: Some(0) }];

struct Flash {
    base: u32,
    names: Names,
}

/// Add the flash interface.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let flash = Flash { base: description.base, names: Names::new(description) };
    cx.add(description, flash);
}

/// Refuse a SYSCLK of `hz` with `latency` wait states, if it is too fast.
pub fn sysclk_check(hz: u64, latency: u32) -> Result<(), PeripheralFault> {
    let max = if latency == 0 { 24_000_000 } else { 48_000_000 };
    if hz <= max {
        return Ok(());
    }
    Err(PeripheralFault::Unmodelled {
        what: "a SYSCLK above what FLASH_ACTLR LATENCY is for, at which flash reads may fail",
    })
}

impl MemoryMapped for Flash {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr - self.base {
            ACTLR => {
                word_check(size)?;
                Ok(cx.shared::<Shared>().clocks.flash_latency())
            }
            offset => Err(self.names.no_model(offset & !3)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = addr - self.base;
        if offset != ACTLR {
            return Err(self.names.no_model(offset & !3));
        }
        word_check(size)?;
        if value & !LATENCY != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "setting a reserved bit in FLASH_ACTLR",
            });
        }
        if value > 1 {
            return Err(PeripheralFault::Unmodelled { what: "an invalid LATENCY in FLASH_ACTLR" });
        }
        let shared = cx.shared_mut::<Shared>();
        sysclk_check(shared.clocks.hclk() * shared.hpre, value)?;
        shared.clocks.flash_latency_set(value)
    }
}

/// The wait states are in what the peripherals share, which the chip resets.
impl Peripheral for Flash {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
