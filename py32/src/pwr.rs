//! The power controller, PWR: PY32F030 Reference Manual V1.6 chapter 6.
//!
//! PWR_CR1's DBP lets RCC_BDCR and the RTC's registers be written (sections
//! 8.6.18 and 24.3.1). The rest of the register says how the chip goes into
//! Stop mode and wakes from it, so the model keeps it and it changes nothing.
//! Section 6.6 has a power reset alone put the registers back, so DBP stays set
//! through a system reset.
// TODO: measure on hardware: whether a system reset clears DBP. Section 6.6.1
// has PWR_CR1 "reset by POR", but says of DBP "After reset, the RTC is
// write-protected".
//!
//! Without the voltage detector, PWR_SR's PVDO reads as 0, and the settings of
//! the detector in PWR_CR2 are kept.
//!
//! Not modelled, and a fault: the voltage detector (PVDE), the regulator's bias
//! from BIAS_CR (BIAS_CR_SEL), reserved bits and values, byte accesses, which
//! section 6.6 rules out, and accesses with the clock disabled in RCC.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_stm32::gate::Gate;
use microsim_stm32::rcc::lanes;
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription, Shared};

use crate::Description;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const SR: u32 = 0x14;
}

// PWR_CR1, section 6.6.1.
const BIAS_CR: u32 = 0xF;
const BIAS_CR_SEL: u32 = 1 << 4;
const DBP: u32 = 1 << 8;
/// VOS, MRRDY_TIME, FLS_SLPTIME, LPR and HSION_CTRL.
const STOP_BITS: u32 = 1 << 9 | 0b11 << 10 | 0b11 << 12 | 1 << 14 | 1 << 19;
const SRAM_RETV: u32 = 0b111 << 16;
const CR1_RESET: u32 = 0x0003_0000;

// PWR_CR2, section 6.6.2.
const PVDE: u32 = 1 << 0;
/// SRCSEL, PVDT, FLTEN and FLT_TIME.
const PVD_BITS: u32 = 1 << 2 | 0b111 << 4 | 1 << 8 | 0b111 << 9;
const CR2_RESET: u32 = 0x0000_0500;

/// The registers of PWR.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(CR1_RESET) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(CR2_RESET) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
];

pub struct Pwr {
    base: u32,
    names: Names,
    gate: Gate,
    cr1: u32,
    cr2: u32,
}

/// Add PWR.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let pwr = Pwr {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        cr1: CR1_RESET,
        cr2: CR2_RESET,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, pwr);
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

impl Pwr {
    fn check(&self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("PWR with its clock disabled in RCC_APBENR1");
        }
        if size == Size::Byte {
            return refused("a byte access to a PWR register");
        }
        Ok(())
    }

    fn register(&self, offset: u32) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::CR1 => self.cr1,
            reg::CR2 => self.cr2,
            reg::SR => 0,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn write_cr1(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(BIAS_CR | BIAS_CR_SEL | DBP | STOP_BITS | SRAM_RETV) != 0 {
            return refused("a reserved bit of PWR_CR1");
        }
        if value & BIAS_CR_SEL != 0 {
            return refused("the regulator's bias from PWR_CR1's BIAS_CR (BIAS_CR_SEL)");
        }
        if (value & SRAM_RETV) >> 16 < 0b011 {
            return refused("a reserved value of PWR_CR1's SRAM_RETV");
        }
        self.cr1 = value;
        self.publish(cx);
        Ok(())
    }

    /// Tell RCC and the RTC whether DBP lets them be written.
    fn publish(&self, cx: &mut BusCx) {
        cx.shared_mut::<Shared>().dbp = self.cr1 & DBP != 0;
    }
}

impl MemoryMapped for Pwr {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        Ok((self.register(offset & !3)? & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.check(size, cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let value = self.register(offset & !3)? & !mask | value << shift & mask;
        match offset & !3 {
            reg::CR1 => self.write_cr1(value, cx)?,
            reg::CR2 if value & PVDE != 0 => {
                return refused("the voltage detector (PWR_CR2 PVDE)");
            }
            reg::CR2 if value & !PVD_BITS != 0 => return refused("a reserved bit of PWR_CR2"),
            reg::CR2 => self.cr2 = value,
            // PWR_SR is read-only.
            _ => {}
        }
        Ok(())
    }
}

/// Nothing here changes over time.
impl Peripheral for Pwr {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if cause == Reset::PowerOn {
            (self.cr1, self.cr2) = (CR1_RESET, CR2_RESET);
        }
        self.publish(cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    //! PWR tests against the PY32F030 Reference Manual V1.6 ("RM"), on
    //! [`crate::testing`]'s bench.

    use super::*;
    use crate::testing::{Bench, RCC_APBENR1};

    const PWR: u32 = 0x4000_7000;
    const RCC_BDCR: u32 = 0x4002_105C;
    const BDRST: u32 = 1 << 16;
    /// SCB's AIRCR with SYSRESETREQ.
    const SYSTEM_RESET: (u32, u32) = (0xE000_ED0C, 0x05FA_0004);

    fn bench() -> Bench {
        Bench::new(PWR).enable(RCC_APBENR1, 1 << 28)
    }

    /// RM section 6.6: the reset values.
    #[test]
    fn registers_reset_to_the_manuals_values() {
        let mut b = bench();
        let values = [reg::CR1, reg::CR2, reg::SR].map(|offset| b.read(offset));
        assert_eq!(values, [0x0003_0000, 0x0000_0500, 0]);
    }

    /// RM section 8.6.18, RCC_BDCR: "When PWR_CR1.DBP is 1, it is allowed to
    /// write to this register."
    #[test]
    fn dbp_lets_rcc_bdcr_be_written() {
        let mut b = bench();
        let bdcr = |b: &mut Bench, value: u32| {
            b.mcu.write(RCC_BDCR, Size::Word, value).unwrap();
            b.mcu.read(RCC_BDCR, Size::Word).unwrap()
        };
        assert_eq!(bdcr(&mut b, BDRST), 0);
        b.set(reg::CR1, CR1_RESET | DBP);
        assert_eq!(bdcr(&mut b, BDRST), BDRST);
        b.set(reg::CR1, CR1_RESET);
        assert_eq!(bdcr(&mut b, 0), BDRST);
    }

    /// RM section 6.6.1: "reset by POR".
    #[test]
    fn a_system_reset_keeps_the_registers() {
        let mut b = bench();
        b.set(reg::CR1, CR1_RESET | DBP).set(reg::CR2, 0);
        let _ = b.mcu.write(SYSTEM_RESET.0, Size::Word, SYSTEM_RESET.1);
        let later = b.mcu.now() + microsim_core::sim::Time::from_ms(10);
        b.mcu.run_to(later).unwrap();
        let mut b = b.enable(RCC_APBENR1, 1 << 28);
        assert_eq!((b.read(reg::CR1), b.read(reg::CR2)), (CR1_RESET | DBP, 0));
        b.mcu.write(RCC_BDCR, Size::Word, BDRST).unwrap();
        assert_eq!(b.mcu.read(RCC_BDCR, Size::Word), Ok(BDRST));
    }

    /// RM section 6.6: "The peripheral's registers can be accessed through
    /// half-word or word."
    #[test]
    fn registers_take_halfwords_but_not_bytes() {
        let mut b = bench();
        b.mcu.write(PWR + 2, Size::Half, 0b111).unwrap();
        assert_eq!(b.read(reg::CR1), 0x0007_0000);
        let text = b.mcu.write(PWR + 1, Size::Byte, 1).unwrap_err().to_string();
        assert!(text.contains("a byte access to a PWR register"), "{text}");
    }

    /// What the model does not do is refused.
    #[test]
    fn what_is_not_modelled_is_refused() {
        let mut b = bench();
        for (offset, value, what) in [
            (reg::CR1, CR1_RESET | 1 << 5, "a reserved bit of PWR_CR1"),
            (reg::CR1, CR1_RESET | BIAS_CR_SEL, "BIAS_CR_SEL"),
            (reg::CR1, 0b010 << 16, "SRAM_RETV"),
            (reg::CR2, PVDE, "the voltage detector"),
            (reg::CR2, 1 << 3, "a reserved bit of PWR_CR2"),
        ] {
            let text = b.refused(offset, value);
            assert!(text.contains(what), "{what}: {text}");
        }
        let text = Bench::new(PWR).unreadable(reg::CR1);
        assert!(text.contains("PWR with its clock disabled"), "{text}");
    }
}
