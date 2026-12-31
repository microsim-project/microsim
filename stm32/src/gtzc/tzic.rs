//! The TrustZone illegal access controllers: RM0456 rev 7 sections 5.7 and
//! 5.10.
//!
//! Each illegal access sets a flag in GTZCx_TZIC_SRy, enabled or not, which a 1
//! in GTZCx_TZIC_FCRy clears. An enabled one requests the interrupt GTZC, which
//! both share. The registers are for Secure and privileged code alone, and an
//! access to them that is not Secure is an illegal one.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};

use super::{
    DOCUMENTED, GTZC2, REGISTERS, RESERVED, Source, access_check, refused, source_of,
    trusted_passes, tzsc,
};
use crate::gate::Gate;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

/// The offsets of the first enable, status and clear register.
const IER1: u32 = 0x00;
const SR1: u32 = 0x10;
const FCR1: u32 = 0x20;

pub const REGISTERS_1: &[ModelledRegister] = &[
    tzsc::register("IER1", IER1),
    tzsc::register("IER2", IER1 + 4),
    tzsc::register("IER3", IER1 + 8),
    tzsc::register("IER4", IER1 + 12),
    tzsc::register("SR1", SR1),
    tzsc::register("SR2", SR1 + 4),
    tzsc::register("SR3", SR1 + 8),
    tzsc::register("SR4", SR1 + 12),
    tzsc::register("FCR1", FCR1),
    tzsc::register("FCR2", FCR1 + 4),
    tzsc::register("FCR3", FCR1 + 8),
    tzsc::register("FCR4", FCR1 + 12),
];

pub const REGISTERS_2: &[ModelledRegister] = &[
    tzsc::register("IER1", IER1),
    tzsc::register("IER2", IER1 + 4),
    tzsc::register("SR1", SR1),
    tzsc::register("SR2", SR1 + 4),
    tzsc::register("FCR1", FCR1),
    tzsc::register("FCR2", FCR1 + 4),
];

/// The TZIC of GTZC1 or GTZC2.
struct Tzic {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// The place of IER1 among the registers of both, and how many it has.
    first: usize,
    count: usize,
    source: Source,
    enabled: [u32; 4],
    flags: [u32; 4],
}

pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("a TZIC has one interrupt") };
    let (first, count) = match description.name.as_str() {
        "GTZC1_TZIC" => (0, GTZC2),
        _ => (GTZC2, REGISTERS - GTZC2),
    };
    let tzic = Tzic {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        first,
        count,
        source: source_of(&description.name),
        enabled: [0; 4],
        flags: [0; 4],
    };
    cx.add(description, tzic);
}

impl Tzic {
    /// The first register of the kind that the one at `addr` is of, and which
    /// of them it is.
    fn find(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<(u32, usize), PeripheralFault> {
        access_check(self.gate.is_on(cx), size)?;
        let offset = addr - self.base;
        let index = (offset % 0x10 / 4) as usize;
        if index >= self.count || offset > FCR1 + 0xC {
            return Err(self.names.no_model(offset));
        }
        Ok((offset & !0xF, index))
    }
}

impl MemoryMapped for Tzic {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (kind, index) = self.find(addr, size, cx)?;
        if !trusted_passes(true, self.source, cx) {
            return Ok(0);
        }
        Ok(match kind {
            IER1 => self.enabled[index],
            SR1 => self.flags[index],
            // Write-only.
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
        let (kind, index) = self.find(addr, size, cx)?;
        if !trusted_passes(true, self.source, cx) {
            return Ok(());
        }
        let register = self.first + index;
        match kind {
            // Read-only.
            SR1 => {}
            _ if value & !DOCUMENTED[register] != 0 => return refused(RESERVED),
            IER1 => {
                self.enabled[index] = value & cx.shared::<Shared>().u5.gtzc.present[register];
            }
            _ => self.flags[index] &= !value,
        }
        Ok(())
    }
}

impl Peripheral for Tzic {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    fn interrupts(&self, _: u64) -> u64 {
        let requests =
            self.enabled.iter().zip(self.flags).any(|(enabled, flags)| enabled & flags != 0);
        if requests { 1 << self.irq } else { 0 }
    }

    /// An illegal access: see [`super::raise`].
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused(
                "an illegal access while the GTZC that hears of it has its clock disabled in RCC",
            );
        }
        self.flags[signal.number as usize - self.first] |= 1 << signal.data[0];
        Ok(())
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        (self.enabled, self.flags) = ([0; 4], [0; 4]);
        Ok(())
    }
}
