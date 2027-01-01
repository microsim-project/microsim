//! ICACHE, the instruction cache of the STM32U5: RM0456 rev 7 chapter 8.
//!
//! Firmware can enable it, choose its ways and invalidate it, and its flags and
//! interrupt follow. What it does to the time of an instruction is not
//! modelled: instructions take the cycles they take from a memory without wait
//! states, as they do on a hit, and flash takes no longer without the cache
//! (see [`crate::flash::u5`]).
//!
//! It invalidates its lines after a reset, when CACHEINV is set and when EN is
//! cleared (section 8.4.5), with BUSYF set until it is done, which sets
//! BSYENDF. It has no clock enable.
// TODO: measure on hardware how long an invalidation takes, which no document
// says, whether starting one clears BSYENDF, and what a miss costs.
//!
//! The cache takes a write to memory it caches for an error, and sets ERRF. The
//! model does not, as it does not hear the memory's attributes, which are the
//! MPU's.
//!
//! Not modelled, and a fault: the hit and miss monitors, the remapping of
//! external memories, an invalidation while another runs, reserved bits, and
//! accesses narrower than a word, of which the manual says nothing.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::{Finding, PeripheralFault};

use crate::u5::Line;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const SR: u32 = 0x04;
    pub const IER: u32 = 0x08;
    pub const FCR: u32 = 0x0C;
}

// ICACHE_CR, section 8.7.1.
pub const EN: u32 = 1 << 0;
pub const CACHEINV: u32 = 1 << 1;
pub const WAYSEL: u32 = 1 << 2;
/// HITMEN, MISSMEN, HITMRST and MISSMRST.
pub const MONITORS: u32 = 0b1111 << 16;

// ICACHE_SR, section 8.7.2. ICACHE_IER and ICACHE_FCR have the bits of BSYENDF
// and ERRF at the same places (sections 8.7.3 and 8.7.4).
pub const BUSYF: u32 = 1 << 0;
pub const BSYENDF: u32 = 1 << 1;
pub const ERRF: u32 = 1 << 2;

/// The cycles that an invalidation takes: a stand-in, one for each of the 256
/// lines of a way (section 8.4.3).
pub const INVALIDATION: u64 = 256;

/// The registers of ICACHE that are modelled, with the reset values of section
/// 8.7.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(WAYSEL) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(BUSYF) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "FCR", offset: reg::FCR, reset: Some(0) },
];

/// Add ICACHE.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("ICACHE has one interrupt") };
    let names = Names::new(description);
    let regs = Regs {
        base: description.base,
        names,
        irq,
        cr: WAYSEL,
        sr: BUSYF,
        ier: 0,
        is_revision_x: cx.is_revision_of(Line::U585, &["X"]),
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Invalidate the lines, after a reset and whenever the registers ask for it.
async fn behaviour(cx: Cx<Regs>) {
    cx.running().await;
    loop {
        while cx.regs(|regs| regs.sr & BUSYF == 0) {
            cx.written().await;
        }
        cx.clocks(INVALIDATION).await;
        cx.regs(|regs| regs.sr = regs.sr & !BUSYF | BSYENDF);
    }
}

/// ICACHE's registers.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    cr: u32,
    sr: u32,
    ier: u32,
    /// The STM32U575 and STM32U585 of revision X.
    is_revision_x: bool,
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Regs {
    /// The offset of an access of `size` at `addr`.
    fn offset(&self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        match size {
            Size::Word => Ok(addr - self.base),
            _ => unmodelled("an access to ICACHE narrower than a word"),
        }
    }

    fn cr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & MONITORS != 0 {
            return unmodelled("the hit and miss monitors of the ICACHE");
        }
        if value & !(EN | CACHEINV | WAYSEL) != 0 {
            return unmodelled("a reserved bit of ICACHE_CR");
        }
        if (self.cr ^ value) & WAYSEL != 0 && self.cr & EN != 0 {
            // Section 8.7.1: "It can be written by software only when cache is
            // disabled (EN = 0)."
            return unmodelled("changing ICACHE_CR's WAYSEL while the cache is enabled");
        }
        let disables = self.cr & !value & EN != 0;
        if value & CACHEINV != 0 || disables {
            if self.sr & BUSYF != 0 {
                return unmodelled("invalidating the ICACHE while it is busy with that already");
            }
            self.sr |= BUSYF;
        }
        // Section 8.4.11: "CACHEINV is automatically cleared."
        self.cr = value & !CACHEINV;
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        match self.offset(addr, size)? {
            reg::CR => Ok(self.cr),
            reg::SR => Ok(self.sr),
            reg::IER => Ok(self.ier),
            // Write-only.
            reg::FCR => Ok(0),
            offset => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match self.offset(addr, size)? {
            reg::CR => self.cr_write(value)?,
            // Read-only.
            reg::SR => {}
            reg::IER if value & !(BSYENDF | ERRF) != 0 => {
                return unmodelled("a reserved bit of ICACHE_IER");
            }
            reg::IER => self.ier = value,
            reg::FCR if value & !(BSYENDF | ERRF) != 0 => {
                return unmodelled("a reserved bit of ICACHE_FCR");
            }
            reg::FCR => self.sr &= !value,
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }
}

impl Registers for Regs {
    /// Section 8.6: each flag with its enable bit requests the one interrupt.
    fn interrupts(&self, _: u64) -> u64 {
        if self.sr & self.ier != 0 { 1 << self.irq } else { 0 }
    }

    /// ES0499 rev 12 section 2.2.11, on revision X only: after Stop 2 and Stop
    /// 3 mode, a fetch from the line that was the last before is corrupted. The
    /// instruction after the WFI is likely in that line.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        let shared = cx.shared::<Shared>();
        let is_deep = mode.is_some() && shared.standby.is_none() && shared.lpms >= 2;
        if self.is_revision_x && self.cr & EN != 0 && is_deep {
            let by = "Stop 2 or Stop 3 mode with the ICACHE on, whose first line may be corrupted \
                      after it (ES0499 rev 12 section 2.2.11)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        Ok(false)
    }
}
