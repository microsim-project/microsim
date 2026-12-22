//! The power controller, PWR: PY32F030 Reference Manual V1.6 chapter 6.
//!
//! PWR_CR1's DBP lets RCC_BDCR and the RTC's registers be written (sections
//! 8.6.18 and 24.3.1). Section 6.6 has a power reset alone put the registers
//! back, so DBP stays set through a system reset.
// TODO: measure on hardware: whether a system reset clears DBP. Section 6.6.1
// has PWR_CR1 "reset by POR", but says of DBP "After reset, the RTC is
// write-protected".
//!
//! Deep sleep is Stop mode (section 6.3), which turns off the PLL, the HSI and
//! the HSE. HCLK and PCLK stop, and with them the core, SysTick and the
//! peripherals of [`stops`], which hold where they were. The LSI and the LSE
//! run on as they are enabled, and so do the IWDG, the RTC and the LPTIM on
//! them. The pins keep their levels.
//!
//! An interrupt from an EXTI line wakes the chip: of a pin, or of the RTC or
//! the LPTIM through the direct lines 19 and 29. The chip wakes on HSISYS (see
//! [`crate::rcc`]). The core runs again after "LPR to MR wakeup time + HSI
//! wakeup time + Flash wakeup time" (table 6-5): MRRDY_TIME, if LPR had the
//! low-power regulator supply the chip, the HSI's start-up, and FLS_SLPTIME.
//! HSION_CTRL starts the HSI together with the main regulator, not after it.
//! The voltages that VOS and SRAM_RETV select change nothing in the model. The
//! chip clears VOS as it wakes (section 5.3).
// TODO: measure on hardware: the wake-up time. The model adds up what the
// manual lists. Datasheet V1.8 table 5-10 gives 3.5 us with the main regulator
// and 6 us with the low-power one, but not the settings, and the sum is that
// for the low-power regulator with FLS_SLPTIME at 2 us. Also when HCLK reaches
// the peripherals as the chip wakes (the model: as the core runs), and whether
// HSION_CTRL matters without LPR (the model: no).
//!
//! A peripheral that Stop mode would leave in a state the model does not have
//! refuses it, by its own name. Table 6-5 has the chip ignore Stop mode
//! while an EXTI line, the RTC's alarm or a peripheral's interrupt is pending,
//! and that is refused too, unless the interrupt is enabled in the NVIC: then
//! the core does not go to sleep at all.
//!
//! Without the voltage detector, PWR_SR's PVDO reads as 0, and the settings of
//! the detector in PWR_CR2 are kept.
//!
//! Not modelled, and a fault: the voltage detector (PVDE), the regulator's bias
//! from BIAS_CR (BIAS_CR_SEL), reserved bits and values, byte accesses, which
//! section 6.6 rules out, and accesses with the clock disabled in RCC. So is
//! Stop mode with FLS_SLPTIME at 11, for code that wakes in the SRAM and leaves
//! the flash alone for 3 us, as the model does not check that it does.

use std::task::Waker;

use microsim_core::PeripheralFault;
use microsim_core::chip::DomainId;
use microsim_core::peripheral::{
    BusCx, MemoryMapped, Peripheral, Reset, Size, WaitFor, WaitRequest,
};
use microsim_core::sim::Time;
use microsim_stm32::gate::Gate;
use microsim_stm32::rcc::lanes;
use microsim_stm32::{Context, ModelledRegister, Names, PeripheralDescription, Shared};

use crate::Description;
use crate::rcc::HSI_START_UP;

pub mod reg {
    pub const CR1: u32 = 0x00;
    pub const CR2: u32 = 0x04;
    pub const SR: u32 = 0x14;
}

// PWR_CR1, section 6.6.1.
const BIAS_CR: u32 = 0xF;
const BIAS_CR_SEL: u32 = 1 << 4;
const DBP: u32 = 1 << 8;
const VOS: u32 = 1 << 9;
const MRRDY_TIME: u32 = 0b11 << 10;
const FLS_SLPTIME: u32 = 0b11 << 12;
const LPR: u32 = 1 << 14;
const HSION_CTRL: u32 = 1 << 19;
const STOP_BITS: u32 = VOS | MRRDY_TIME | FLS_SLPTIME | LPR | HSION_CTRL;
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

/// Whether a peripheral of `kind` runs on HCLK or PCLK alone, so that Stop mode
/// freezes it (table 6-2).
///
/// The others stay on the chip's clock, which goes on in Stop mode as a measure
/// of time.
pub fn stops(kind: &str) -> bool {
    let kind = kind.strip_suffix("_f002a").unwrap_or(kind);
    kind.starts_with("tim")
        || matches!(kind, "adc" | "usart" | "spi" | "i2c" | "dma" | "wwdg" | "led")
}

pub struct Pwr {
    base: u32,
    names: Names,
    gate: Gate,
    cr1: u32,
    cr2: u32,
    waker: Option<Waker>,
    /// The last cycle without HCLK, while the chip wakes from Stop mode.
    starts: Option<u64>,
}

/// Add PWR.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let pwr = Pwr {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        cr1: CR1_RESET,
        cr2: CR2_RESET,
        waker: None,
        starts: None,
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

    /// How long the chip takes to wake from Stop mode: table 6-5, and section
    /// 6.6.1 for the times.
    fn wake_up_time(&self) -> Time {
        let regulator = match self.cr1 & LPR {
            0 => Time::ZERO,
            _ => Time::from_us(2 + u64::from((self.cr1 & MRRDY_TIME) >> 10)),
        };
        let flash = [5, 2, 3, 0][((self.cr1 & FLS_SLPTIME) >> 12) as usize];
        let hsi = match self.cr1 & HSION_CTRL {
            0 => regulator + HSI_START_UP,
            _ => regulator.max(HSI_START_UP),
        };
        hsi + Time::from_us(flash)
    }

    /// Go into Stop mode.
    fn enter(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.cr1 & FLS_SLPTIME == FLS_SLPTIME {
            return refused(
                "Stop mode with PWR_CR1's FLS_SLPTIME at 11, which rules out the flash after it",
            );
        }
        cx.gate(Pwr::stopped(cx), false);
        Ok(())
    }

    /// Wake from Stop mode, on HSISYS, which RCC selected on the way in.
    fn wake(&mut self, cx: &mut BusCx) {
        let hz = u128::from(cx.shared::<Shared>().clocks.hclk());
        let time = u128::from(self.wake_up_time().as_ps());
        let cycles = (time * hz).div_ceil(1_000_000_000_000) as u64;
        cx.halt_core(cycles);
        // A domain runs from the edge after the one that opens it.
        self.starts = Some(cx.cycle + cycles - 1);
        self.cr1 &= !VOS;
    }

    /// The domain of what Stop mode stops.
    fn stopped(cx: &BusCx) -> DomainId {
        cx.shared::<Shared>().stopped.expect("a chip with a PWR has the domain")
    }

    /// Tell RCC and the RTC whether DBP lets them be written, and the
    /// comparators whether LPR is set.
    fn publish(&self, cx: &mut BusCx) {
        let shared = cx.shared_mut::<Shared>();
        shared.dbp = self.cr1 & DBP != 0;
        shared.low_power_regulator = self.cr1 & LPR != 0;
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

impl Peripheral for Pwr {
    /// HCLK starts again once the chip has woken.
    fn poll(&mut self, cx: &mut BusCx) {
        let Some(cycle) = self.starts else { return };
        if cx.cycle >= cycle {
            self.starts = None;
            cx.gate(Pwr::stopped(cx), true);
        } else if let Some(waker) = &self.waker {
            cx.wait(WaitRequest::Cancel(0, WaitFor::Cycle(cycle)));
            cx.wait(WaitRequest::Wait(0, WaitFor::Cycle(cycle), waker.clone()));
        }
    }

    fn set_waker(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match mode {
            Some(_) => self.enter(cx)?,
            None => self.wake(cx),
        }
        Ok(())
    }

    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if cause == Reset::PowerOn {
            (self.cr1, self.cr2) = (CR1_RESET, CR2_RESET);
        }
        self.starts = None;
        self.publish(cx);
        Ok(())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        (self.cr1, self.cr2) = (CR1_RESET, CR2_RESET);
        self.publish(cx);
        Ok(())
    }
}

#[cfg(test)]
mod stop_tests;
#[cfg(test)]
mod tests {
    //! PWR tests against the PY32F030 Reference Manual V1.6 ("RM"), on
    //! [`crate::testing`]'s bench.

    use super::*;
    use crate::testing::{Bench, RCC_APBENR1};

    const PWR: u32 = 0x4000_7000;
    const RCC_BDCR: u32 = 0x4002_105C;
    const BDRST: u32 = 1 << 16;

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
        b.system_reset();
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
