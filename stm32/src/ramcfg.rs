//! The RAM configuration controller of the STM32U5: RM0456 rev 7 chapter 6, as
//! on the STM32U545, which has SRAM1, SRAM2 and SRAM4 and the backup SRAM.
//!
//! WSC in RAMCFG_MxCR has the wait states of a read. In voltage range 4, the
//! SRAMs need one above 16 MHz (table 47). SRAM1 or SRAM2 without it is a
//! finding, once HCLK or the voltage range makes it one: "To correctly read
//! data from SRAMs, the number of wait states must be correctly programmed"
//! (section 6.3.4). The model does not check SRAM4 and the backup SRAM, which
//! firmware may leave unused, and WSC does not change how long an access takes.
// TODO: measure on hardware what the wait states cost, and model them with those
// of the flash.
//!
//! There are no ECC errors in the model, so that their flags in RAMCFG_MxISR
//! stay clear, and clearing them does nothing. SRAMBUSY is set while a tamper
//! has SRAM2 or the backup SRAM erased (see [`access`]). The erase keys are
//! taken, but not an erase.
//!
//! Not modelled, and a fault: accesses narrower than a word, of which chapter 6
//! says nothing, accesses with the clock disabled in RCC, erasing an SRAM
//! (SRAMER), the ECC (ECCE, ALE and RAMCFG_MxIER), the write protection of
//! SRAM2 (RAMCFG_M2WPR1 and RAMCFG_M2WPR2), the registers of the SRAMs that the
//! chip does not have, and reserved bits.

use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_core::{Finding, FindingKind, PeripheralFault};

use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub mod access;

/// The offsets of a memory's registers from its first.
const CR: u32 = 0x00;
const IER: u32 = 0x04;
const ISR: u32 = 0x08;
const SEAR: u32 = 0x0C;
const DEAR: u32 = 0x10;
const ICR: u32 = 0x14;
const WPR1: u32 = 0x18;
const WPR2: u32 = 0x1C;
const ECCKEYR: u32 = 0x24;
const ERKEYR: u32 = 0x28;
/// The distance between the registers of two memories.
const STRIDE: u32 = 0x40;

/// WSC, section 6.6.1.
const WSC: u32 = 0b111 << 16;
const SRAMER: u32 = 1 << 8;
/// RAMCFG_MxISR's, section 6.6.3.
const SRAMBUSY: u32 = 1 << 8;
const ALE: u32 = 1 << 4;
const ECCE: u32 = 1 << 0;

const fn register(name: &'static str, memory: u32, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset: STRIDE * (memory - 1) + offset, reset: Some(0) }
}

/// The registers of SRAM1, SRAM2, SRAM4 and the backup SRAM, memory 5, with the
/// reset values of section 6.6, and the ECC off, as the option bytes have it on
/// a new chip.
pub const REGISTERS: &[ModelledRegister] = &[
    register("M1CR", 1, CR),
    register("M1ISR", 1, ISR),
    register("M1ERKEYR", 1, ERKEYR),
    register("M2CR", 2, CR),
    register("M2IER", 2, IER),
    register("M2ISR", 2, ISR),
    register("M2SEAR", 2, SEAR),
    register("M2DEAR", 2, DEAR),
    register("M2ICR", 2, ICR),
    register("M2WPR1", 2, WPR1),
    register("M2WPR2", 2, WPR2),
    register("M2ECCKEYR", 2, ECCKEYR),
    register("M2ERKEYR", 2, ERKEYR),
    register("M4CR", 4, CR),
    register("M4ISR", 4, ISR),
    register("M4ERKEYR", 4, ERKEYR),
    register("M5CR", 5, CR),
    register("M5IER", 5, IER),
    register("M5ISR", 5, ISR),
    register("M5SEAR", 5, SEAR),
    register("M5DEAR", 5, DEAR),
    register("M5ICR", 5, ICR),
    register("M5ECCKEYR", 5, ECCKEYR),
    register("M5ERKEYR", 5, ERKEYR),
];

/// The most that HCLK runs at in voltage range 4 without a wait state of the
/// SRAMs (table 47).
const RANGE_4_HZ: u64 = 16_000_000;

/// Report SRAM1 or SRAM2 having too few wait states for HCLK, if they do.
///
/// RCC and PWR call it after a change of HCLK or of the voltage range.
pub fn check(cx: &mut BusCx) {
    let shared = cx.shared::<Shared>();
    let needs_one = shared.clocks.range() == 4 && shared.clocks.hclk() > RANGE_4_HZ;
    if needs_one && !shared.srams_wait {
        cx.report(Finding {
            kind: FindingKind::SpeedGrade,
            net: None,
            time: cx.clock.time_of_edge(cx.cycle),
            by: "HCLK above 16 MHz in voltage range 4, with no wait state of SRAM1 or SRAM2 \
                 (RAMCFG_MxCR WSC)",
            component: (),
        });
    }
}

/// The RAM configuration controller.
pub struct Ramcfg {
    base: u32,
    names: Names,
    gate: Gate,
    /// WSC of memories 1 to 5. The chip has no memory 3.
    waits: [u32; 5],
}

pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let gate = cx.gate(&description.name);
    let names = Names::new(description);
    cx.add(description, Ramcfg { base: description.base, names, gate, waits: [0; 5] });
}

/// RAMCFG refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Ramcfg {
    /// The memory, from 0, and its register that `addr` has.
    fn find(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<(usize, u32), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("RAMCFG with its clock disabled in RCC_AHB1ENR");
        }
        let offset = addr - self.base;
        if !REGISTERS.iter().any(|register| register.offset == offset & !3) {
            return Err(self.names.no_model(offset));
        }
        if size != Size::Word {
            return refused("an access to RAMCFG narrower than a word");
        }
        Ok(((offset / STRIDE) as usize, offset % STRIDE))
    }

    fn cr_write(
        &mut self,
        memory: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & SRAMER != 0 {
            return refused("erasing an SRAM (RAMCFG_MxCR SRAMER)");
        }
        if value & (ALE | ECCE) != 0 {
            return refused("the ECC of an SRAM (RAMCFG_MxCR ECCE and ALE)");
        }
        if value & !WSC != 0 {
            return refused("setting a reserved bit of RAMCFG_MxCR");
        }
        self.waits[memory] = value;
        self.publish(cx);
        Ok(())
    }

    fn publish(&self, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().srams_wait = self.waits[..2].iter().all(|&wsc| wsc != 0);
        check(cx);
    }
}

/// RAMCFG's registers take word accesses only.
impl MemoryMapped for Ramcfg {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match self.find(addr, size, cx)? {
            (memory, CR) => self.waits[memory],
            (memory, ISR) if cx.shared::<Shared>().srams.is_erasing(memory, cx.cycle) => SRAMBUSY,
            // Write-only, or with nothing to show.
            _ => 0,
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (memory, register) = self.find(addr, size, cx)?;
        match register {
            CR => self.cr_write(memory, value, cx),
            IER if value != 0 => refused("the interrupts of the ECC (RAMCFG_MxIER)"),
            WPR1 | WPR2 if value != 0 => {
                refused("write protection of SRAM2 (RAMCFG_M2WPR1 and RAMCFG_M2WPR2)")
            }
            ICR if value & !0b11 != 0 => refused("setting a reserved bit of RAMCFG_MxICR"),
            ECCKEYR | ERKEYR if value & !0xFF != 0 => {
                refused("setting a reserved bit of a key register of RAMCFG")
            }
            // Read-only, or without an effect.
            _ => Ok(()),
        }
    }
}

/// Nothing here changes over time.
impl Peripheral for Ramcfg {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.waits = [0; 5];
        self.publish(cx);
        Ok(())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.waits = [0; 5];
        self.publish(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
