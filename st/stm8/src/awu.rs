//! The auto-wakeup unit, AWU. RM0016 rev 14, chapter 12.
//!
//! A counter on the LSI that wakes the chip from Active-halt mode after a
//! time that AWU_APR and AWU_TBR set. HALT with AWU_CSR.AWUEN set enters
//! Active-halt mode, see [`crate::halt`], and the "AWU counters are
//! reloaded and start to count a new AWU time interval" (section 12.3.1).
//! The interval is AWUTB's multiple of APRDIV LSI periods, APRDIV being
//! AWU_APR + 2 (section 12.4.2 and table 25). The AWU forces the LSI on in
//! Active-halt mode, and lets it go as the chip wakes (section 10.2.3, see
//! [`crate::lsi`]). The counters count from the first LSI edge after HALT,
//! and at the end of the interval set AWU_CSR.AWUF, which requests the
//! interrupt until a read of AWU_CSR clears it. With AWUTB 0, "No
//! interrupt", the chip stays in Active-halt mode until another interrupt
//! wakes it.
//!
//! The counters run in Active-halt mode alone: "The counters only start
//! when the MCU enters Active-halt mode after a HALT instruction" (section
//! 12.3.1), and figure 25 gates the interrupt with "AWUEN & HALT/WAIT".
//! The model stops them as the chip wakes, by the AWU or another interrupt,
//! and reloads them each time it enters Active-halt mode, by HALT or by an
//! IRET with CFG_GCR.AL set.
// TODO: measure on hardware whether the counters run on in Run mode after
// the chip wakes, and whether they reload as an IRET with AL set goes back
// to Active-halt mode, where no HALT executes. Also where the interval
// starts against HALT.
//!
//! Section 12.4.2 gives APRDIV as AWU_APR + 2, from 0x00 for 2 to 0x3E for
//! 64. Section 12.3.2's first example, for 6 ms at 128 kHz, has "APRDIV =
//! 48" and "the APR\[5:0\] value is 48 (0x30)", which disagrees: the model
//! takes the register's description.
//!
//! Not modelled, and a fault: measuring the LSI with AWU_CSR.MSR, the AWU
//! on the HSE, which OPT4.CKAWUSEL selects, as the FLASH refuses OPT4 other
//! than as shipped (see [`crate::flash`]), Active-halt mode with AWU_APR
//! kept at its reset value, 0x3F, which "must not be kept" (section
//! 12.4.2), as "The prescaler counter starts to count only if APR\[5:0\]
//! value is different from its reset value", Active-halt mode with the
//! AWU's clock gate closed, WFI with AWUEN set, which section 12.4.1 has
//! the AWU wake the chip from too (see [`crate::chip`]), reserved bits and
//! accesses wider than a byte.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Size};
use microsim_core::sim::first;

use crate::description::ModelledRegister;
use crate::gate::Gate;
use crate::halt;
use crate::lsi::User;
use crate::shared::Shared;

const CSR: u32 = 0x00;
const APR: u32 = 0x01;
const TBR: u32 = 0x02;

/// The registers the model implements. RM0016 rev 14, table 26, where
/// AWU_CSR is the datasheets' AWU_CSR1.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CSR1", offset: CSR, reset: Some(0x00) },
    ModelledRegister { name: "APR", offset: APR, reset: Some(APR_RESET) },
    ModelledRegister { name: "TBR", offset: TBR, reset: Some(0x00) },
];

// AWU_CSR's bits. Section 12.4.1.
const AWUF: u8 = 1 << 5;
const AWUEN: u8 = 1 << 4;
const MSR: u8 = 1 << 0;

/// AWU_APR's reset value, which firmware has to change. Section 12.4.2.
const APR_RESET: u8 = 0x3F;
/// AWU_APR's APR. Section 12.4.2.
const APR_BITS: u8 = 0x3F;
/// AWU_TBR's AWUTB. Section 12.4.3.
const AWUTB: u8 = 0x0F;

/// The registers and the counters.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    gate: Gate,
    irq: u32,
    /// AWU_CSR's AWUEN.
    enabled: bool,
    awuf: bool,
    apr: u8,
    tbr: u8,
    /// The chip is in Active-halt mode, and the AWU holds the LSI.
    active: bool,
    /// The LSI edge at which the interval ends, while the counters count.
    until: Option<u64>,
}

pub type Awu = Async<Regs>;

/// The AWU at `base`, behind `gate`, requesting IRQ `irq`, as after reset.
pub fn new(base: u32, gate: Gate, irq: u32) -> Awu {
    let regs = Regs {
        base,
        gate,
        irq,
        enabled: false,
        awuf: false,
        apr: APR_RESET,
        tbr: 0,
        active: false,
        until: None,
    };
    Async::new(regs, behaviour)
}

/// Set AWUF at the end of each interval. Wake for that, as the chip enters
/// Active-halt mode, and when the chip's clock changes, which moves the
/// cycle at which an LSI edge falls.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let wake = cx.access(Regs::count);
        let waits = [cx.written(), cx.clock_changed()].into_iter();
        first(waits.chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl Regs {
    /// Whether AWUEN is set, for HALT to enter Active-halt mode.
    pub fn enabled(&self) -> bool {
        self.enabled
    }

    /// The LSI periods of an interval: AWUTB's multiple of APRDIV, none
    /// for AWUTB 0. Section 12.4.3 and table 25.
    fn periods(&self) -> Option<u64> {
        let multiple = match self.tbr {
            0 => return None,
            tb @ 1..=13 => 1 << (tb - 1),
            14 => 5 << 11,
            _ => 30 << 11,
        };
        Some(multiple * (u64::from(self.apr) + 2))
    }

    /// Set AWUF if the interval has ended by the cycle being processed, or
    /// give the cycle at which it ends.
    fn count(&mut self, cx: &mut BusCx) -> Option<u64> {
        let edge = self.until?;
        let lsi = &cx.shared::<Shared>().lsi;
        let end = lsi.edge(edge).expect("the LSI runs while the AWU counts");
        if end <= cx.clock.time_of_edge(cx.cycle) {
            self.awuf = true;
            self.until = None;
            return None;
        }
        Some(cx.clock.edge_at_or_after(end))
    }

    /// Enter Active-halt mode: hold the LSI and reload the counters.
    fn enter(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return Err(PeripheralFault::Unmodelled {
                what: "Active-halt mode with the AWU's clock gate closed (CLK_PCKENR2)",
            });
        }
        if self.apr == APR_RESET {
            return Err(PeripheralFault::Unmodelled {
                what: "Active-halt mode with AWU_APR at its reset value, which \"must not be \
                       kept\" (RM0016 rev 14 section 12.4.2)",
            });
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        let lsi = &mut cx.shared_mut::<Shared>().lsi;
        lsi.start(now, User::Awu);
        let from = lsi.edge_after(now).expect("the LSI runs");
        self.active = true;
        self.until = self.periods().map(|periods| from + periods);
        Ok(())
    }

    /// Leave Active-halt mode: stop the counters and let the LSI go.
    fn leave(&mut self, cx: &mut BusCx) {
        if std::mem::take(&mut self.active) {
            cx.shared_mut::<Shared>().lsi.release(User::Awu);
        }
        self.until = None;
    }

    /// The register at `addr`, as the core reads it.
    fn value(&self, addr: u32) -> Option<u8> {
        Some(match addr - self.base {
            CSR => self.csr(),
            APR => self.apr,
            TBR => self.tbr,
            _ => return None,
        })
    }

    fn csr(&self) -> u8 {
        let awuf = if self.awuf { AWUF } else { 0 };
        let awuen = if self.enabled { AWUEN } else { 0 };
        awuf | awuen
    }

    fn write_register(&mut self, offset: u32, value: u8) -> Result<(), PeripheralFault> {
        let reserved = |bits: u8| {
            if value & !bits != 0 {
                return Err(PeripheralFault::Unmodelled {
                    what: "setting a reserved bit of an AWU register",
                });
            }
            Ok(())
        };
        match offset {
            CSR => {
                // AWUF is read-only: "Writing to this bit does not change
                // its value" (section 12.4.1).
                reserved(AWUF | AWUEN | MSR)?;
                if value & MSR != 0 {
                    return Err(PeripheralFault::Unmodelled {
                        what: "measuring the LSI with a timer (AWU_CSR.MSR)",
                    });
                }
                self.enabled = value & AWUEN != 0;
            }
            APR => {
                reserved(APR_BITS)?;
                self.apr = value;
            }
            TBR => {
                reserved(AWUTB)?;
                self.tbr = value;
            }
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    /// A read of AWU_CSR clears AWUF. Section 12.4.1.
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the AWU wider than a byte",
            });
        }
        let value = self.value(addr).ok_or(PeripheralFault::BadDataAddress { addr })?;
        if addr - self.base == CSR {
            self.awuf = false;
        }
        Ok(value.into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the AWU wider than a byte",
            });
        }
        self.write_register(addr - self.base, value as u8)
    }

    fn peek(&self, addr: u32, size: Size, _: &PeekCx) -> Option<u32> {
        (size == Size::Byte).then(|| self.value(addr)).flatten().map(u32::from)
    }
}

impl Registers for Regs {
    /// AWUF requests the interrupt.
    fn interrupts(&self, _cycle: u64) -> u64 {
        if self.awuf { 1 << self.irq } else { 0 }
    }

    /// The counters run in Active-halt mode, and stop as the chip wakes.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        match mode {
            Some(halt::ACTIVE_HALT) => self.enter(cx)?,
            Some(_) => return Ok(false),
            None => self.leave(cx),
        }
        Ok(true)
    }
}

#[cfg(test)]
mod tests;
