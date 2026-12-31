//! Stop mode tests, on a whole PY32F030 that goes into Stop mode when the test
//! tells it to, and is woken by a pin, the RTC or the LPTIM.
//!
//! RM is the PY32F030 Reference Manual V1.6, DS the PY32F030 Datasheet V1.8.
//!
//! The firmware drives PA5 high right before it goes into deep sleep, and low
//! with its first instructions after it. It runs with PRIMASK set, so that an
//! interrupt wakes it without a handler, and from the SRAM, so that it can go
//! to sleep while the flash is busy. The test sets the peripherals up from
//! outside, as a debugger would.

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, SourceId};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::timer::{BIF, BKE, CC1E, MOE, OSSI, oc1m};

use super::pvd::PVDE;
use super::*;
use crate::py32f030::{Config, Standalone, device};
use crate::testing::{HSE_PADS, LSE_PADS, crystal_add};

const PWR_CR1: u32 = 0x4000_7000;
const PWR_CR2: u32 = 0x4000_7004;
const RCC_CR: u32 = 0x4002_1000;
const RCC_ICSCR: u32 = 0x4002_1004;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_PLLCFGR: u32 = 0x4002_100C;
const RCC_ECSCR: u32 = 0x4002_1010;
const RCC_CIER: u32 = 0x4002_1018;
const RCC_CIFR: u32 = 0x4002_101C;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_APBENR2: u32 = 0x4002_1040;
const RCC_CCIPR: u32 = 0x4002_1054;
const RCC_BDCR: u32 = 0x4002_105C;
const RCC_CSR: u32 = 0x4002_1060;
const EXTI: u32 = 0x4002_1800;
const EXTI_SWIER: u32 = EXTI + 0x08;
const EXTI_PR: u32 = EXTI + 0x0C;
const EXTI_IMR: u32 = EXTI + 0x80;
const EXTI_EMR: u32 = EXTI + 0x84;
const FLASH: u32 = 0x4002_2000;
const GPIOA: u32 = 0x5000_0000;
const SCR: u32 = 0xE000_ED10;
const GPIOB: u32 = 0x5000_0400;
const SYSCFG_CFGR2: u32 = 0x4001_0018;
const TIM1: u32 = 0x4001_2C00;
const TIM3: u32 = 0x4000_0400;
const TIM3_CNT: u32 = TIM3 + 0x24;
const RTC: u32 = 0x4000_2800;
const LED: u32 = 0x4000_2400;
const WWDG_CR: u32 = 0x4000_2C00;
const IWDG_KR: u32 = 0x4000_3000;
const I2C: u32 = 0x4000_5400;
const LPTIM: u32 = 0x4000_7C00;
const COMP1: u32 = 0x4001_0200;
const ADC: u32 = 0x4001_2400;
const SPI1: u32 = 0x4001_3000;
const USART1: u32 = 0x4001_3800;
const DBG_CR: u32 = 0x4001_5804;

/// RCC_APBENR1's bits: TIM3, the RTC, the WWDG, the I2C, DBG, PWR and the
/// LPTIM. RM section 8.6.15.
const APB1: u32 = 1 << 1 | 1 << 10 | 1 << 11 | 1 << 21 | 1 << 27 | 1 << 28 | 1 << 31;
/// RCC_APBENR2's USART1EN. RM section 8.6.16.
const USART1EN: u32 = 1 << 14;

/// The interrupts of the voltage detector, the RTC, of EXTI's lines 0 and 1, of
/// the comparators, and of the LPTIM, as bits of NVIC_ISER. RM section 12.1.3.
const IRQS: u32 = 1 << 1 | 1 << 2 | 1 << 5 | 1 << 12 | 1 << 17;

/// What the firmware reads from the SRAM: whether to go into deep sleep, the
/// interrupts to enable before, and where to write 0 before, unless that is 0.
const GO: u32 = 0x2000_0000;
const ISER: u32 = 0x2000_0004;
const CLEAR: u32 = 0x2000_0008;

/// Copies its loop to the SRAM, and goes into deep sleep with WFI each time the
/// test sets [`GO`].
const FIRMWARE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =wait
        ldr r1, =0x20000100
        movs r2, #0
    copy:
        ldr r3, [r0, r2]
        str r3, [r1, r2]
        adds r2, #4
        cmp r2, #64
        bne copy
        adds r7, r1, #1
        ldr r0, =0x20000000
        ldr r1, =0xE000E100   @ NVIC_ISER
        ldr r2, =0xE000ED10   @ SCR
        ldr r3, =0x50000018   @ GPIOA_BSRR
        movs r4, #0x20        @ PA5
        lsls r5, r4, #16
        movs r6, #4           @ SLEEPDEEP
        str r6, [r2]
        bx r7
        .align 2
    wait:
        ldr r6, [r0]
        cmp r6, #0
        beq wait
        movs r6, #0
        str r6, [r0]
        movs r7, #0xC0
        lsls r7, #1           @ NVIC_ICPR - NVIC_ISER
        mvns r6, r6
        str r6, [r1, r7]
        movs r6, #0
        ldr r7, [r0, #4]
        str r7, [r1]
        ldr r7, [r0, #8]
        cmp r7, #0
        beq 1f
        str r6, [r7]
    1:
        str r4, [r3]
        wfi
        str r5, [r3]
        b wait
        .align 2
        .ltorg
        .space 64
    "
);

struct Bench {
    mcu: Standalone,
    pa0: DriverId,
    pa3: DriverId,
}

/// A chip with the clocks of its peripherals on, PA5 an output, PA0 driven low
/// from outside and under EXTI's line 0 for rising edges, and PA3 driven high.
fn bench() -> Bench {
    on(Config::new(device()))
}

fn on(config: Config) -> Bench {
    with_cr1(config, CR1_RESET)
}

/// A PY32F040, whose peripherals here are where the PY32F030's are, with
/// `options` other than as shipped.
fn f040(options: &[(&str, u32)]) -> Bench {
    f040_of("pre-C", options)
}

/// The same of version `version`.
fn f040_of(version: &str, options: &[(&str, u32)]) -> Bench {
    let config = Config::new(crate::py32f040::device()).revision(version).unwrap();
    let config = options.iter().fold(config, |config, &(name, value)| config.option(name, value));
    with_cr1(config, F040.reset)
}

/// The same for a chip whose PWR_CR1 has `cr1` after reset.
fn with_cr1(config: Config, cr1: u32) -> Bench {
    with_clocks(config, APB1, cr1)
}

/// The same with `apb1` in RCC_APBENR1.
fn with_clocks(config: Config, apb1: u32, cr1: u32) -> Bench {
    with_exti(config, apb1, cr1, EXTI_IMR)
}

/// The same with EXTI_IMR at `imr`.
fn with_exti(config: Config, apb1: u32, cr1: u32, imr: u32) -> Bench {
    let mut mcu = Standalone::new(config.params(Param::Typical).skip_start_up()).unwrap();
    mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let [pa0, pa3] = ["PA0", "PA3"].map(|pin| {
        let net = mcu.pad(pin).unwrap();
        mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER)
    });
    mcu.drive(pa0, Drive::Low);
    mcu.drive(pa3, Drive::High);
    let mut b = Bench { mcu, pa0, pa3 };
    b.set(GO, 0).set(CLEAR, 0).set(ISER, IRQS);
    b.set(RCC_IOPENR, 1).set(RCC_APBENR1, apb1).set(RCC_APBENR2, USART1EN);
    // PA0 an input, PA5 an output, and PA2 and PA3 USART1's (AF1).
    b.modify(GPIOA, 0b11 | 0b11 << 10 | 0xF << 4, 0b01 << 10 | 0b1010 << 4);
    b.set(GPIOA + 0x20, 0x1100);
    b.modify(imr, 0, 1).set(EXTI, 1).set(PWR_CR1, cr1 | DBP);
    // The firmware copies its loop meanwhile.
    b.after(Time::from_us(50));
    b
}

impl Bench {
    #[track_caller]
    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    #[track_caller]
    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    #[track_caller]
    fn modify(&mut self, addr: u32, clear: u32, set: u32) -> &mut Self {
        let value = self.read(addr) & !clear | set;
        self.set(addr, value)
    }

    #[track_caller]
    fn after(&mut self, time: Time) -> &mut Self {
        let end = self.mcu.sim.now() + time;
        assert_eq!(self.mcu.advance_to(end), Ok(Stop::Deadline));
        self
    }

    /// Have the firmware go into deep sleep.
    #[track_caller]
    fn stop(&mut self) -> &mut Self {
        self.set(GO, 1).after(Time::from_us(10));
        assert!(self.stopped(), "nothing woke the chip");
        self
    }

    /// Have the firmware sleep with WFE in place of WFI.
    #[track_caller]
    fn with_wfe(&mut self) -> &mut Self {
        let loaded = 0x2000_0100..0x2000_0140;
        let mut halves = loaded.step_by(2);
        let wfi = halves.find(|&addr| self.mcu.read(addr, Size::Half) == Ok(0xBF30)).unwrap();
        self.mcu.write(wfi, Size::Half, 0xBF20).unwrap();
        self
    }

    /// The text of the fault that going into deep sleep, or what follows,
    /// raises.
    #[track_caller]
    fn refused(&mut self, time: Time) -> String {
        self.set(GO, 1);
        let end = self.mcu.sim.now() + time;
        self.mcu.advance_to(end).unwrap_err().to_string()
    }

    /// Raise PA0, and return when it rose.
    fn press(&mut self) -> Time {
        self.mcu.drive(self.pa0, Drive::High);
        self.mcu.sim.now()
    }

    /// Whether PA5 is high: the firmware is in deep sleep.
    fn stopped(&self) -> bool {
        self.mcu.nets().level(self.mcu.pad("PA5").unwrap()) == Level::High
    }

    /// When a pin last went to `level`.
    fn went(&self, pin: &str, level: Level) -> Time {
        let history = self.mcu.nets().history(self.mcu.pad(pin).unwrap());
        history.iter().rev().find(|&&(_, to)| to == level).unwrap().0
    }

    /// Give the RTC the clock that RCC_BDCR `source` selects, and have it count
    /// seconds of four of its periods, with the interrupts `enables`.
    fn rtc(&mut self, source: u32, enables: u32) -> &mut Self {
        self.set(RCC_CSR, 1).set(RCC_BDCR, source).after(Time::from_ms(2));
        self.set(RTC + 0x04, 1 << 4).set(RTC + 0x08, 0).set(RTC + 0x0C, 3).set(RTC + 0x04, 0);
        self.after(Time::from_us(200)).set(RTC, enables)
    }

    /// Start the LPTIM on the clock that RCC_CCIPR `source` selects, for 50 of
    /// its periods.
    fn lptim(&mut self, source: u32) -> &mut Self {
        let oscillator = if source == LPTIM_ON_LSE { RCC_BDCR } else { RCC_CSR };
        self.set(oscillator, 1).after(Time::from_ms(2));
        self.set(RCC_CCIPR, source).set(LPTIM + 0x08, 1 << 1).set(LPTIM + 0x10, 1);
        self.set(LPTIM + 0x18, 50).set(LPTIM + 0x10, 0b11)
    }
}

/// A chip with a crystal of `hz` on `pads` that starts in `start_up`.
fn with_crystal(pads: [&str; 2], hz: u64, start_up: Time) -> Bench {
    let mut b = bench();
    let ends = pads.map(|pad| b.mcu.pad(pad).unwrap());
    crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, hz, Some(start_up));
    b
}

/// A chip with an LSE that takes 1 ms to start.
fn with_lse() -> Bench {
    with_crystal(LSE_PADS, 32_768, Time::from_ms(1))
}

/// RCC_BDCR with the LSI, or the LSE, as RTCCLK. RM section 8.6.18.
const RTC_ON_LSI: u32 = 1 << 15 | 0b10 << 8;
const RTC_ON_LSE: u32 = 1 << 15 | 0b01 << 8 | 1;
/// RTC_CRH's SECIE. RM section 24.4.1.
const SECIE: u32 = 1;

/// RCC_CCIPR with PCLK, the LSI or the LSE as the LPTIM's clock. RM section
/// 8.6.17.
const LPTIM_ON_PCLK: u32 = 0;
const LPTIM_ON_LSI: u32 = 0b01 << 18;
const LPTIM_ON_LSE: u32 = 0b11 << 18;

/// The periods of the 32.768 kHz of the LSI and the LSE.
fn periods(count: u64) -> Time {
    Time::from_ps(count * 1_000_000_000_000 / 32_768)
}

/// The most that the firmware takes from its wake-up until PA5 is low, and an
/// edge to go through EXTI: 8 cycles of 8 MHz.
const REACTION: Time = Time::from_us(1);

/// An edge on a pin under an EXTI line wakes the chip, which runs again after
/// what the settings of PWR_CR1 add up to.
///
/// RM table 6-5: "LPR to MR wakeup time + HSI wakeup time + Flash wakeup time".
/// Section 6.6.1: MRRDY_TIME gives 2 to 5 us, and FLS_SLPTIME 5, 2 or 3 us. DS
/// table 5-15: the HSI takes 2 us. DS table 5-10 has 3.5 us with the main
/// regulator and 6 us with the low-power one, and does not give the settings.
#[test]
fn a_pin_wakes_the_chip_from_stop_in_the_time_that_pwr_cr1_sets() {
    let mrrdy = |value: u32| value << 10;
    let flash = |value: u32| value << 12;
    for (cr1, us) in [
        (0, 7),
        (flash(1), 4),
        (flash(2), 5),
        (mrrdy(3), 7),
        (LPR, 9),
        (LPR | flash(1), 6),
        (LPR | mrrdy(1), 10),
        (LPR | mrrdy(3) | flash(2), 10),
        (LPR | HSION_CTRL, 7),
        (LPR | HSION_CTRL | mrrdy(3), 10),
    ] {
        let mut b = bench();
        b.set(PWR_CR1, CR1_RESET | cr1).stop().after(Time::from_ms(5));
        assert!(b.stopped());
        let pressed = b.press();
        b.after(Time::from_us(20));
        let took = b.went("PA5", Level::Low) - pressed;
        let expected = Time::from_us(us);
        assert!((expected..=expected + REACTION).contains(&took), "{took:?} with {cr1:#x}");
    }
}

/// PY32F040 Datasheet V1.1 table 5-11: with the main regulator, the chip wakes
/// in 3 us with the HSI at 24 MHz and in 4.5 us at 8 MHz, and with the
/// low-power one in 6 us and 7 us. For these two the model has 5.75 us and 7.25
/// us.
///
/// FLS_SLPTIME is 1, 2 or 3 us in section 6.6.1 of the Chinese V0.4 of its
/// reference manual, and 5, 2 or 3 us in that of the English V0.2, which does
/// not fit the 3 us.
#[test]
fn the_py32f040_wakes_from_stop_in_the_datasheets_time() {
    // RCC_ICSCR's HSI_FS and HSI_TRIM, from the factory's word: section 4.4.1.
    let trims = [(8, 0x1FFF_3208), (24, 0x1FFF_3220)];
    for (mhz, word, cr1, ns) in [
        (24, trims[1].1, 0, 3_000),
        (8, trims[0].1, 0, 4_500),
        (8, trims[0].1, 1 << 12, 5_500),
        (8, trims[0].1, 2 << 12, 6_500),
        (24, trims[1].1, LPR, 5_750),
        (8, trims[0].1, LPR, 7_250),
        (8, trims[0].1, LPR | HSION_CTRL, 5_250),
    ] {
        let mut b = f040(&[]);
        let trim = b.read(word);
        b.modify(RCC_ICSCR, 0xFFFF, trim).set(PWR_CR1, cr1).stop().after(Time::from_ms(5));
        let pressed = b.press();
        b.after(Time::from_us(20));
        let took = b.went("PA5", Level::Low) - pressed;
        let expected = Time::from_ns(ns);
        assert!((expected..=expected + REACTION).contains(&took), "{took}, {cr1:#x}, {mhz} MHz");
    }
}

/// PWR_CR1's SRAM_RETV_CTRL on the PY32F031, 1 after reset: PY32F031 Reference
/// Manual V0.6 section 6.6.1.
const F031_CR1_RESET: u32 = 1 << 18;

fn f031() -> Bench {
    // RCC_APBENR1 has TIM2 in place of TIM3: section 8.6.15.
    let apb1 = APB1 & !(1 << 1) | 1;
    with_clocks(Config::new(crate::py32f031::device()), apb1, F031_CR1_RESET)
}

/// PY32F031 Datasheet V1.1 table 5-12: with the main regulator, the chip wakes
/// in 6.5 us with the HSI at 24 MHz and in 9.4 us at 8 MHz, and with the
/// low-power one in 10.2 us and 13.1 us.
#[test]
fn the_py32f031_wakes_from_stop_in_the_datasheets_time() {
    // RCC_ICSCR's HSI_FS and HSI_TRIM, from the factory's words.
    for (word, cr1, ns) in [
        (0x1FFF_0F10, 0, 6_500),
        (0x1FFF_0F04, 0, 9_400),
        (0x1FFF_0F10, LPR, 10_200),
        (0x1FFF_0F04, LPR, 13_100),
    ] {
        let mut b = f031();
        let trim = b.read(word);
        b.modify(RCC_ICSCR, 0xFFFF, trim).set(PWR_CR1, F031_CR1_RESET | cr1);
        b.stop().after(Time::from_ms(5));
        let pressed = b.press();
        b.after(Time::from_us(20));
        let took = b.went("PA5", Level::Low) - pressed;
        let expected = Time::from_ns(ns);
        assert!((expected..=expected + REACTION).contains(&took), "{took}, {cr1:#x}, {word:#x}");
    }
}

/// PY32F021 Datasheet (Chinese) V0.5 table 5-10: with the HSI at 24 MHz, the
/// chip wakes in 6.5 us with the main regulator and in 10.2 us with the
/// low-power one.
#[test]
fn the_py32f021_wakes_from_stop_in_the_datasheets_time() {
    for (cr1, ns) in [(0, 6_500), (LPR, 10_200)] {
        // Its RCC_APBENR1 is the PY32F031's.
        let apb1 = APB1 & !(1 << 1) | 1;
        let mut b = with_clocks(Config::new(crate::py32f021::device()), apb1, F031_CR1_RESET);
        let trim = b.read(0x1FFF_0F10);
        b.modify(RCC_ICSCR, 0xFFFF, trim).set(PWR_CR1, F031_CR1_RESET | cr1);
        b.stop().after(Time::from_ms(5));
        let pressed = b.press();
        b.after(Time::from_us(20));
        let took = b.went("PA5", Level::Low) - pressed;
        let expected = Time::from_ns(ns);
        assert!((expected..=expected + REACTION).contains(&took), "{took}, {cr1:#x}");
    }
}

/// PY32F031 Reference Manual V0.6 section 6.6.1: the hardware clears LPR and
/// sets SRAM_RETV_CTRL as the chip wakes from Stop mode.
#[test]
fn waking_from_stop_clears_the_py32f031s_lpr_and_sets_sram_retv_ctrl() {
    let mut b = f031();
    b.set(PWR_CR1, LPR | DBP).stop().press();
    b.after(Time::from_us(20));
    assert_eq!(b.read(PWR_CR1), F031_CR1_RESET | DBP);
}

/// PY32F031 Reference Manual V0.6 section 6.6.1: FLS_SLPTIME at 01 and at 11 is
/// for a program that runs from the SRAM after the wake-up.
#[test]
fn stop_of_the_py32f031_without_the_flash_after_it_is_refused() {
    for value in [0b01, 0b11] {
        let mut b = f031();
        let text = b.set(PWR_CR1, F031_CR1_RESET | value << 12).refused(Time::from_us(20));
        assert!(text.contains("FLS_SLPTIME"), "{text}");
    }
}

/// The PY32F032's EXTI_IMR and EXTI_EMR: PY32F032 Reference Manual (Chinese)
/// V0.3 sections 12.3.7 and 12.3.8.
const F032_EXTI_IMR: u32 = EXTI + 0x18;
const F032_EXTI_EMR: u32 = EXTI + 0x1C;

/// A PY32F032 with VR_MODE at DLPR, as Stop mode needs.
fn f032() -> Bench {
    let config = Config::new(crate::py32f032::device());
    with_exti(config, APB1, F032_CR1_RESET | VR_MODE_DLPR, F032_EXTI_IMR)
}

/// PY32F032 Datasheet V0.11 table 5-13: with the HSI at 8 MHz the chip wakes in
/// 15 us, and with HSION_CTRL at 1 and FLS_SLPTIME at 10 in 10 us. The first
/// has neither setting, which the model takes as those after reset but
/// HSION_CTRL at 0.
#[test]
fn the_py32f032_wakes_from_stop_in_the_datasheets_time() {
    let cr1 = F032_CR1_RESET | VR_MODE_DLPR;
    for (cr1, us) in [(cr1 & !F032_HSION_CTRL, 15), (cr1 | F032_HSION_CTRL | 2 << 12, 10)] {
        let mut b = f032();
        b.set(PWR_CR1, cr1).stop().after(Time::from_ms(5));
        assert!(b.stopped());
        let pressed = b.press();
        b.after(Time::from_us(30));
        let took = b.went("PA5", Level::Low) - pressed;
        let expected = Time::from_us(us);
        assert!((expected..=expected + REACTION).contains(&took), "{took}, {cr1:#x}");
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 table 6-1's note: "Stop mode is
/// limited to DLPR", not the main or the low-power regulator.
#[test]
fn stop_of_the_py32f032_without_dlpr_is_refused() {
    let text = f032().set(PWR_CR1, F032_CR1_RESET).refused(Time::from_us(20));
    assert!(text.contains("VR_MODE"), "{text}");
}

/// PY32F032 Reference Manual (Chinese) V0.3 section 12.2.7: the RTC's wake-up
/// is on EXTI's line 20 and the LPTIM's on 27. Section 12.3.8: their events are
/// unmasked after reset too, so masking one of the two still has them wake the
/// chip.
#[test]
fn the_rtc_and_the_lptim_wake_the_py32f032_through_lines_20_and_27() {
    // LPTIM1SEL is RCC_CCIPR's bits 17:16: section 8.7.17.
    const LPTIM1_ON_LSI: u32 = 0b01 << 16;
    let mut b = f032();
    b.rtc(RTC_ON_LSI, SECIE).set(RTC + 0x04, 0).stop().after(periods(8));
    assert!(!b.stopped(), "the RTC");
    let mut b = f032();
    b.lptim(LPTIM1_ON_LSI).stop().after(periods(60));
    assert!(!b.stopped(), "the LPTIM");
    for (line, name) in [(20, "RTC"), (27, "LPTIM")] {
        let mut b = f032();
        b.rtc(RTC_ON_LSI, if line == 20 { SECIE } else { 0 }).set(RTC + 0x04, 0);
        if line == 27 {
            b.lptim(LPTIM1_ON_LSI);
        }
        b.modify(F032_EXTI_IMR, 1 << line, 0).modify(F032_EXTI_EMR, 1 << line, 0);
        let text = b.refused(Time::from_us(20));
        assert!(text.contains(name) && text.contains("line of EXTI masked"), "{text}");
    }
}

/// PY32F040 Reference Manual V0.2 section 6.6.1: VOS is two bits. Section 5.3
/// has the chip clear it as it leaves Stop mode.
#[test]
fn waking_from_stop_clears_both_bits_of_the_py32f040s_vos() {
    let mut b = f040(&[]);
    b.set(PWR_CR1, LPR | DBP | F040_VOS).stop().press();
    b.after(Time::from_us(20));
    assert_eq!(b.read(PWR_CR1), LPR | DBP);
}

/// PY32F040 Reference Manual V0.2 table 6-2: the voltage detector works in Stop
/// mode and wakes the chip. Section 6.6.2: PVDT 110 is about 3.0 V.
#[test]
fn the_voltage_detector_wakes_the_py32f040_from_stop() {
    let mut b = f040(&[]);
    b.mcu.volts_set(3.3);
    b.set(PWR_CR2, 0b110 << 4 | PVDE).after(Time::from_us(10));
    b.modify(EXTI, 0, 1 << 16).modify(EXTI_IMR, 0, 1 << 16);
    b.stop().after(Time::from_ms(1));
    assert!(b.stopped());
    b.mcu.volts_set(2.95);
    b.after(Time::from_us(20));
    assert!(b.stopped(), "above the threshold of a falling VCC, 2.9 V");
    b.mcu.volts_set(2.85);
    b.after(Time::from_us(20));
    assert!(!b.stopped());
    assert_eq!((b.read(PWR_CR2 + 0x10), b.read(EXTI_PR)), (PVDO, 1 << 16));
}

/// The chip clears VOS as it wakes, and keeps the rest of PWR_CR1.
///
/// RM section 5.3: "When the chip exits the stop mode, [...] the VOS bit is
/// also cleared by hardware."
#[test]
fn waking_from_stop_clears_vos() {
    let mut b = bench();
    b.set(PWR_CR1, CR1_RESET | LPR | VOS).stop().press();
    b.after(Time::from_us(20));
    assert_eq!(b.read(PWR_CR1), CR1_RESET | LPR);
}

/// An EXTI line that EXTI_IMR masks does not wake the chip, and neither does
/// one whose interrupt the NVIC has disabled.
///
/// RM table 6-5: "the corresponding EXTI interrupt vector must be enabled in
/// the NVIC".
#[test]
fn a_masked_line_or_a_disabled_interrupt_does_not_wake_the_chip() {
    let mut masked = bench();
    masked.modify(EXTI_IMR, 1, 0);
    let mut disabled = bench();
    disabled.set(ISER, 0);
    for mut b in [masked, disabled] {
        b.stop().press();
        b.after(Time::from_ms(1));
        assert!(b.stopped());
    }
}

/// An EXTI line in event mode ends WFE, from Stop mode or from Sleep mode, and
/// leaves nothing pending. It does not end WFI.
///
/// RM table 6-5: "If using WFE to enter stop mode: - Any EXTI Line configured
/// in event mode." Section 6.2.2 says the same of Sleep mode, where "it is not
/// necessary to clear the peripheral interrupt pending bit or the NVIC IRQ
/// channel pending bit".
#[test]
fn an_event_on_a_pin_ends_wfe_but_not_wfi() {
    for (wfe, deep) in [(true, true), (true, false), (false, true)] {
        let mut b = bench();
        b.modify(EXTI_IMR, 1, 0).set(EXTI_EMR, 1);
        if wfe {
            b.with_wfe();
        }
        if !deep {
            b.set(CLEAR, SCR);
        }
        b.stop().after(Time::from_ms(1));
        let pressed = b.press();
        b.after(Time::from_us(20));
        assert_eq!(b.stopped(), !wfe);
        if wfe {
            let took = b.went("PA5", Level::Low) - pressed;
            let least = if deep { Time::from_us(7) } else { Time::ZERO };
            assert!((least..=least + REACTION).contains(&took), "{took:?}");
        }
        assert_eq!(b.read(EXTI_PR), 0);
    }
}

/// The direct lines send events too: the interrupt request of the RTC or the
/// LPTIM ends WFE in Stop mode through EXTI_EMR, with its interrupt disabled in
/// the NVIC.
///
/// RM section 12.2.5: "The direct type event will generate an interrupt in the
/// EXTI module, and will generate an event signal to wake up the system and the
/// CPU subsystem."
#[test]
fn the_rtc_and_the_lptim_end_wfe_through_their_direct_lines() {
    let lines = 1 << 19 | 1 << 29;
    let mut rtc = bench();
    rtc.rtc(RTC_ON_LSI, 0).set(RTC + 0x04, 0);
    // Clear SECF right after it was set, and see the next one.
    while rtc.read(RTC + 0x04) & SECIE == 0 {
        rtc.after(Time::from_us(1));
    }
    rtc.set(RTC + 0x04, 0).set(RTC, SECIE);
    let mut lptim = with_lse();
    lptim.lptim(LPTIM_ON_LSI);
    for (mut b, name) in [(rtc, "the RTC"), (lptim, "the LPTIM")] {
        b.with_wfe().set(ISER, 0).modify(EXTI_IMR, lines, 0).set(EXTI_EMR, lines);
        b.stop().after(periods(70));
        assert!(!b.stopped(), "{name} did not wake the chip");
    }
}

/// The RTC counts on in Stop mode, from the LSI or the LSE, and its second
/// interrupt wakes the chip.
///
/// RM table 6-2, RTC.
#[test]
fn the_rtc_wakes_the_chip_from_stop() {
    for source in [RTC_ON_LSI, RTC_ON_LSE] {
        let mut b = with_lse();
        b.rtc(source, 0).set(RTC + 0x04, 0);
        // Clear SECF right after it was set, and see the next one.
        while b.read(RTC + 0x04) & SECIE == 0 {
            b.after(Time::from_us(1));
        }
        b.set(RTC + 0x04, 0);
        let second = b.mcu.sim.now();
        b.set(RTC, SECIE).stop().after(periods(5));
        assert!(!b.stopped());
        let took = b.went("PA5", Level::Low) - second;
        let next = periods(4) + Time::from_us(7);
        assert!((next - Time::from_us(2)..=next + REACTION).contains(&took), "{took:?}");
    }
}

/// RTC_OUT goes on in Stop mode, with the pulse of each second.
///
/// RM table 6-2, RTC.
#[test]
fn rtc_out_goes_on_in_stop_mode() {
    let mut b = bench();
    // PA4 is RTC_OUT (AF15), which BKP_RTCCR's ASOE and ASOS select.
    b.modify(GPIOA, 0b11 << 8, 0b10 << 8).modify(GPIOA + 0x20, 0xF << 16, 0xF << 16);
    b.rtc(RTC_ON_LSI, 0).set(RTC + 0x2C, 0b11 << 8);
    b.stop();
    let start = b.mcu.sim.now();
    b.after(periods(40));
    assert!(b.stopped());
    let history = b.mcu.nets().history(b.mcu.pad("PA4").unwrap());
    let rises = history.iter().filter(|&&(time, to)| time > start && to == Level::High);
    let rises: Vec<Time> = rises.map(|&(time, _)| time).collect();
    assert_eq!(rises.len(), 10);
    for pair in rises.windows(2) {
        assert!((pair[1] - pair[0]).as_ps().abs_diff(periods(4).as_ps()) < 200_000);
    }
}

/// The LPTIM counts on in Stop mode, from the LSI or the LSE, and its interrupt
/// wakes the chip. Its start may still be on its way as the chip goes into Stop
/// mode, as in the examples of Puya's application note AN1065 V1.6.
///
/// RM table 21-3: "No effect when LPTIM is clocked by LSE or LSI. LPTIM
/// interrupts cause the device to exit Stop." The model has the start arrive
/// three periods after the LPTIM is enabled, which takes two.
#[test]
fn the_lptim_wakes_the_chip_from_stop() {
    for source in [LPTIM_ON_LSI, LPTIM_ON_LSE] {
        let mut b = with_lse();
        let ends = HSE_PADS.map(|pad| b.mcu.pad(pad).unwrap());
        crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 24_000_000, Some(Time::from_us(100)));
        // AN1065 V1.6 section 16: the HSE has to be on before the LSE.
        b.set(RCC_ECSCR, 0x0001_000C).modify(RCC_CR, 0, 1 << 16).lptim(source);
        let started = b.mcu.sim.now();
        b.stop().after(periods(60));
        assert!(!b.stopped());
        let took = b.went("PA5", Level::Low) - started;
        let least = periods(2 + 3 + 50 - 1) + Time::from_us(7);
        assert!((least..=least + periods(1) + REACTION).contains(&took), "{took:?}");
        assert_eq!(b.read(LPTIM), 1 << 1, "ARRM");
    }
}

/// AN1065 V1.6 section 16: "In the LPTIM's one-shot mode, ARRMCF must be
/// cleared before each entry into Stop, and 4 LSI clock cycles waited".
#[test]
fn stop_too_soon_after_arrmcf_is_a_finding() {
    for (wait, expected) in [(None, 1), (Some(3), 1), (Some(5), 0)] {
        let mut b = with_lse();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(ISER, 0).lptim(LPTIM_ON_LSI).after(Time::from_ms(2));
        assert_eq!(b.read(LPTIM), 1 << 1, "ARRM");
        // The next round, without the interrupt, which would keep the chip out
        // of Stop mode with ARRM set.
        b.set(LPTIM + 0x10, 0).set(LPTIM + 0x08, 0);
        if let Some(wait) = wait {
            b.set(LPTIM + 0x04, 1 << 1).after(periods(wait));
        }
        b.set(LPTIM + 0x10, 1).set(LPTIM + 0x18, 50).set(LPTIM + 0x10, 0b11).stop();
        let found = b.mcu.sim.findings();
        assert_eq!(found.len(), expected, "{wait:?}: {found:?}");
        assert!(found.iter().all(|finding| finding.by.contains("ARRMCF")));
    }
}

/// PY32F040 Reference Manual V0.2 table 24-2: on the LSI the LPTIM counts on in
/// Stop mode, and its interrupt wakes the chip. In continuous mode it does so
/// again and again.
///
/// AN1034E V1.7 section 10: in continuous mode ARRMCF must be cleared before
/// each entry into Stop mode, "and the system must wait for one LSI clock cycle
/// multiplied by the PSC factor", but from version C on "only one LSI clock
/// cycle".
#[test]
fn the_py32f040s_lptim_wakes_it_in_continuous_mode() {
    for (version, presc, wait, expected) in [
        ("pre-C", 2, 0, 1),
        ("pre-C", 2, 3, 1),
        ("pre-C", 2, 5, 0),
        ("pre-C", 0, 2, 0),
        ("C", 2, 0, 1),
        ("C", 2, 2, 0),
    ] {
        let mut b = f040_of(version, &[]);
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(LPTIM + 0x0C, presc << 9).lptim(LPTIM_ON_LSI);
        b.set(LPTIM + 0x10, 0b101).stop().after(periods(65 << presc));
        assert!(!b.stopped());
        assert_eq!(b.read(LPTIM) & 1 << 1, 1 << 1, "ARRM");
        assert!(b.mcu.sim.findings().is_empty());
        b.set(LPTIM + 0x04, 1 << 1).after(periods(wait));
        b.stop();
        let found = b.mcu.sim.findings().to_vec();
        assert_eq!(found.len(), expected, "{version}, /{}, {wait}: {found:?}", 1 << presc);
        assert!(found.iter().all(|finding| finding.by.contains("in continuous mode")));
        b.after(periods(55 << presc));
        assert!(!b.stopped(), "again");
    }
}

/// AN1034E V1.7 section 10: in once mode, "wake-up from STOP and wait 4 LSI
/// clock cycles before entering STOP again".
#[test]
fn stop_too_soon_after_a_single_count_is_a_finding_on_the_py32f040() {
    for (wait, expected) in [(1, 1), (5, 0)] {
        let mut b = f040(&[]);
        b.mcu.sim.allow(FindingKind::Erratum);
        b.lptim(LPTIM_ON_LSI).stop();
        while b.stopped() {
            b.after(Time::from_us(10));
        }
        b.after(periods(wait)).set(LPTIM + 0x04, 1 << 1).set(LPTIM + 0x10, 0);
        b.set(LPTIM + 0x10, 1).set(LPTIM + 0x18, 50).set(LPTIM + 0x10, 0b11).stop();
        let found = b.mcu.sim.findings();
        assert_eq!(found.len(), expected, "{wait}: {found:?}");
        assert!(found.iter().all(|finding| finding.by.contains("single count")));
    }
}

/// PY32F031 Reference Manual V0.6 table 23-3: on the LSI the LPTIM counts on in
/// Stop mode, and its interrupt wakes the chip.
///
/// AN1038 V1.6 section 13: before each entry into Stop mode ARRMCF must be
/// cleared, and then an LSI cycle waited in continuous mode, whatever the
/// prescaler, and four in single mode.
#[test]
fn the_py32f031s_lptim_wakes_it_in_both_modes() {
    const SINGLE: u32 = 0b011;
    const CONTINUOUS: u32 = 0b101;
    for (mode, wait, expected) in
        [(CONTINUOUS, 0, 1), (CONTINUOUS, 2, 0), (SINGLE, 3, 1), (SINGLE, 5, 0)]
    {
        let mut b = f031();
        b.mcu.sim.allow(FindingKind::Erratum);
        b.set(LPTIM + 0x0C, 1 << 9).lptim(LPTIM_ON_LSI);
        b.set(LPTIM + 0x10, mode).stop().after(periods(130));
        assert!(!b.stopped(), "{mode:#b}");
        assert_eq!(b.read(LPTIM) & 1 << 1, 1 << 1, "ARRM");
        assert!(b.mcu.sim.findings().is_empty(), "{:?}", b.mcu.sim.findings());
        b.set(LPTIM + 0x04, 1 << 1).after(periods(wait));
        b.set(LPTIM + 0x10, mode).stop();
        let found = b.mcu.sim.findings().to_vec();
        assert_eq!(found.len(), expected, "{mode:#b}, {wait}: {found:?}");
        assert!(found.iter().all(|finding| finding.by.contains("ARRMCF")));
        b.after(periods(130));
        assert!(!b.stopped(), "again");
    }
}

/// A timer holds its count in Stop mode, and counts on from there as the chip
/// runs again.
///
/// RM table 6-2, Timers.
#[test]
fn a_timer_holds_its_count_in_stop() {
    let mut b = bench();
    b.set(TIM3, 1);
    let start = b.mcu.sim.now();
    b.stop().after(Time::from_ms(3)).press();
    b.after(Time::from_us(50));
    let asleep = b.went("PA5", Level::Low) - b.went("PA5", Level::High);
    let awake = (b.mcu.sim.now() - start - asleep).as_ps() * 8 / 1_000_000;
    let count = u64::from(b.read(TIM3_CNT));
    // PA5 rises and falls a few cycles before the timer stops, and after it
    // starts.
    assert!((awake..=awake + 6).contains(&count), "{count} counts in {awake} cycles awake");
}

/// The window watchdog stands still in Stop mode, and does not reset the chip.
///
/// RM table 6-2, WWDG. It counts PCLK over 4096, so it would run out within
/// 33 ms at 8 MHz.
#[test]
fn the_window_watchdog_stands_still_in_stop() {
    let mut b = bench();
    b.set(WWDG_CR, 0xFF).stop().after(Time::from_ms(100)).press();
    b.after(Time::from_us(20));
    assert_eq!(b.read(WWDG_CR), 0xFF);
}

/// The independent watchdog runs on in Stop mode and resets the chip, whose
/// timers then count again.
///
/// RM table 6-2, IWDG, and table 6-1. It counts the LSI over 4 from 0xFFF: 500
/// ms at 32.768 kHz.
#[test]
fn the_independent_watchdog_resets_the_chip_in_stop() {
    let mut b = bench();
    b.set(IWDG_KR, 0xCCCC).stop().after(Time::from_ms(490));
    assert!(b.stopped());
    b.after(Time::from_ms(30));
    assert_eq!(b.read(RCC_CSR) & 1 << 29, 1 << 29, "IWDGRSTF");
    b.set(RCC_APBENR1, APB1).set(TIM3, 1).after(Time::from_us(10));
    assert_ne!(b.read(TIM3_CNT), 0);
}

/// PY32F040 Reference Manual V0.2 section 4.7.6, IWDG_STOP: "Set the timer
/// running state of iwdg in stop mode", 0 to freeze it and 1, as shipped, to
/// have it run on. Section 25.3.1: from 0xFFF, over 4, that is 500 ms.
#[test]
fn iwdg_stop_freezes_the_py32f040s_watchdog_in_stop() {
    for (option, resets) in [(1, true), (0, false)] {
        let mut b = f040(&[("IWDG_STOP", option)]);
        b.set(IWDG_KR, 0xCCCC).stop().after(Time::from_ms(490));
        assert!(b.stopped());
        b.after(Time::from_ms(30));
        assert_eq!(b.read(RCC_CSR) >> 29 & 1 == 1, resets, "IWDGRSTF with {option}");
    }
}

/// PY32F040 Reference Manual V0.2 table 6-2: the RTC runs on in Stop mode and
/// wakes the chip, through EXTI's line 19 (section 12.2.6).
#[test]
fn the_rtc_wakes_the_py32f040_from_stop() {
    let mut b = f040(&[]);
    b.rtc(RTC_ON_LSI, SECIE).set(RTC + 0x04, 0).stop().after(periods(5));
    assert!(!b.stopped());
}

/// The chip wakes on the HSI, at the frequency it had, undivided and through
/// the same prescaler, with the PLL and the HSE off, and no HSIRDYF.
///
/// RM table 6-1: "HSI maintains the frequency configuration before entering
/// stop and does not divide the frequency". Section 8.6.1: Stop mode clears
/// PLLON and HSEON. Puya's application note AN1065 V1.6 section 7: waking puts
/// HSIDIV back to its default, and firmware has to turn the PLL off and switch
/// to the HSI first, so that it does not is a finding.
#[test]
fn hsisys_is_the_system_clock_after_stop() {
    let mut b = with_crystal(HSE_PADS, 24_000_000, Time::from_us(100));
    // The factory's trim for 24 MHz, HSIDIV 001, and the PLL on the HSE.
    b.set(RCC_ICSCR, 0x00FF_90FF).set(RCC_ECSCR, 0x0001_000C).set(RCC_CIER, 1 << 3);
    b.set(RCC_CR, 1 << 8 | 0b001 << 11 | 1 << 16).after(Time::from_us(200));
    b.set(RCC_PLLCFGR, 1);
    b.modify(RCC_CR, 0, 1 << 24).set(FLASH, 1).set(RCC_CFGR, 0b1000 << 8 | 0b010);
    b.after(Time::from_us(100));
    assert_eq!((b.mcu.chip.clock().hz(), b.read(RCC_CFGR) & 0b111 << 3), (24_000_000, 2 << 3));
    b.mcu.sim.allow(FindingKind::Erratum);
    b.stop().press();
    let found: Vec<_> = b.mcu.sim.findings().iter().map(|finding| finding.by).collect();
    assert_eq!(found, ["Stop mode with the PLL on (RCC_CR PLLON)"]);
    b.after(Time::from_us(20));
    assert_eq!(b.mcu.chip.clock().hz(), 12_000_000);
    assert_eq!(b.read(RCC_CFGR), 0b1000 << 8);
    assert_eq!(b.read(RCC_CR), 1 << 8 | 1 << 10, "HSION and HSIRDY alone");
    assert_eq!(b.read(RCC_CIFR), 0);
}

/// Stop mode does not start from the LSI or the LSE as the system clock.
///
/// RM table 6-1: "The system clock cannot select LSI or LSE".
#[test]
fn stop_from_the_lsi_or_the_lse_is_refused() {
    for (sw, oscillator) in [(3, RCC_CSR), (4, RCC_BDCR)] {
        let mut b = with_lse();
        b.set(oscillator, 1).after(Time::from_ms(2)).set(RCC_CFGR, sw).after(Time::from_ms(1));
        let text = b.refused(Time::from_ms(5));
        assert!(text.contains("RCC") && text.contains("the LSI or the LSE"), "{text}");
    }
}

/// An interrupt that is pending, but not enabled in the NVIC, keeps the chip
/// out of Stop mode, which the model refuses.
///
/// RM table 6-5: "all EXTI line pending bits (EXTI_PR register), all peripheral
/// interrupt pending bits and RTC alarm flags must be reset. Otherwise, the
/// stop mode entry procedure is ignored".
#[test]
fn stop_with_an_interrupt_pending_is_refused() {
    let short = Time::from_us(20);
    let mut b = bench();
    b.set(ISER, 0).set(EXTI_SWIER, 1);
    let text = b.refused(short);
    assert!(text.contains("EXTI") && text.contains("a bit of EXTI_PR"), "{text}");

    let mut b = bench();
    b.set(ISER, 0).rtc(RTC_ON_LSI, SECIE).after(Time::from_ms(1));
    let text = b.refused(short);
    assert!(text.contains("RTC") && text.contains("a pending interrupt in RTC_CRL"), "{text}");
    // SECF alone does not matter, and ALRF does.
    b = bench();
    b.set(ISER, 0).rtc(RTC_ON_LSI, 0).after(Time::from_ms(1)).stop();

    let mut b = with_lse();
    b.set(ISER, 0).lptim(LPTIM_ON_LSI).after(Time::from_ms(3));
    let text = b.refused(short);
    assert!(text.contains("LPTIM") && text.contains("ARRM and ARRMIE"), "{text}");
}

/// Once EXTI_PR is clear again, the chip goes into Stop mode.
#[test]
fn the_chip_can_go_into_stop_again_and_again() {
    let mut b = bench();
    for _ in 0..3 {
        b.mcu.drive(b.pa0, Drive::Low);
        b.set(EXTI_PR, 1).stop().after(Time::from_ms(1)).press();
        b.after(Time::from_us(20));
        assert!(!b.stopped());
    }
}

/// An edge at any cycle around the entry into Stop mode wakes the chip, or
/// keeps it from entering.
///
/// RM table 6-5.
#[test]
fn a_wake_up_event_as_the_chip_goes_into_stop_is_not_missed() {
    for k in 0..40 {
        let mut b = bench();
        b.after(Time::from_us(1)).set(GO, 1).after(Time::from_ns(125 * k)).press();
        b.after(Time::from_us(30));
        assert!(!b.stopped(), "an edge {k} cycles after the go");
    }
}

/// An interrupt whose direct line is masked would not wake the chip, so Stop
/// mode with it on is refused. Without the interrupt the mask does not matter.
///
/// RM section 12.3.8, IM19 and IM29.
#[test]
fn stop_with_a_direct_line_masked_is_refused() {
    let lines = 1 << 19 | 1 << 29;
    let short = Time::from_us(20);
    let mut b = bench();
    b.rtc(RTC_ON_LSI, 1 << 1).modify(EXTI_IMR, lines, 0);
    let text = b.refused(short);
    assert!(text.contains("RTC") && text.contains("line of EXTI masked"), "{text}");

    let mut b = with_lse();
    b.lptim(LPTIM_ON_LSI).modify(EXTI_IMR, lines, 0);
    let text = b.refused(short);
    assert!(text.contains("LPTIM") && text.contains("line of EXTI masked"), "{text}");

    let mut b = bench();
    b.rtc(RTC_ON_LSI, 0).modify(EXTI_IMR, lines, 0).stop();
}

/// Settings and operations that Stop mode would leave as the model does not
/// have them refuse it.
///
/// RM section 6.6.1 for FLS_SLPTIME, section 6.3.1 for the flash, section
/// 28.9.2 for DBG_STOP, and table 21-3, which has the LPTIM go on only from the
/// LSI or the LSE.
#[test]
fn stop_that_is_not_modelled_is_refused() {
    let short = Time::from_us(20);
    let check = |b: &mut Bench, peripheral: &str, what: &str| {
        let text = b.refused(short);
        assert!(text.contains(peripheral) && text.contains(what), "{text}");
    };
    let mut b = bench();
    b.set(PWR_CR1, CR1_RESET | 0b11 << 12);
    check(&mut b, "PWR", "FLS_SLPTIME");

    let mut b = bench();
    b.set(RCC_CIER, 1).set(RCC_CSR, 1);
    check(&mut b, "RCC", "ready interrupt is enabled");

    let mut b = bench();
    b.set(DBG_CR, 1 << 1);
    check(&mut b, "DBG", "DBG_STOP");

    let mut b = with_lse();
    b.set(LPTIM + 0x0C, 1 << 9)
        .lptim(LPTIM_ON_PCLK)
        .after(Time::from_us(10))
        .set(LPTIM + 0x04, 1 << 1);
    b.set(LPTIM + 0x18, 0xFFFF).after(Time::from_us(1)).set(LPTIM + 0x10, 0b11);
    check(&mut b, "LPTIM", "counts PCLK");

    // The erasure of a page that the firmware starts right before.
    let mut b = bench();
    // The factory's timing for 8 MHz: RM sections 4.5.3 to 4.5.7.
    let words = [0x30, 0x34, 0x38, 0x3C, 0x40].map(|word| b.read(0x1FFF_0F00 + word));
    for (register, value) in [
        (0x100, words[0] & 0xFF),
        (0x104, words[0] >> 16),
        (0x110, words[0] >> 8 & 0xFF),
        (0x108, words[1] & 0xFF),
        (0x10C, words[1] >> 16),
        (0x114, words[2]),
        (0x118, words[3]),
        (0x11C, words[4] & 0xFFFF),
        (0x120, words[4] >> 16),
    ] {
        b.set(FLASH + register, value);
    }
    b.set(FLASH + 0x08, 0x4567_0123).set(FLASH + 0x08, 0xCDEF_89AB).set(FLASH + 0x14, 1 << 1);
    b.set(CLEAR, 0x0800_3000);
    check(&mut b, "FLASH", "BSY");
}

/// A frame that Stop mode interrupts stands still, and goes on as the chip runs
/// again.
///
/// RM table 6-2, USART1.
#[test]
fn a_transmitter_holds_its_frame_in_stop() {
    let mut b = bench();
    // 9600 baud: a bit of 104 us.
    b.set(USART1 + 0x08, 833).set(USART1 + 0x0C, 1 << 13 | 1 << 3).after(Time::from_ms(2));
    b.set(USART1 + 0x04, 0).after(Time::from_us(500)).stop().after(Time::from_ms(20)).press();
    b.after(Time::from_ms(2));
    let asleep = b.went("PA5", Level::Low) - b.went("PA5", Level::High);
    // The start bit and eight zeros.
    let low = b.went("PA2", Level::High) - b.went("PA2", Level::Low);
    let bits = (low - asleep).as_ps() / 1_000;
    assert!((936_000..=938_000).contains(&bits), "{bits} ns");
}

/// The receiver may stay on in Stop mode as long as RX does not change, and
/// receives frames after it. It would miss a change, which is refused.
///
/// RM table 6-2, USART1.
#[test]
fn a_receiver_stays_on_in_stop_while_rx_is_quiet() {
    let bit = Time::from_us(2);
    let on = || {
        let mut b = bench();
        // 500 kbaud.
        b.set(USART1 + 0x08, 16).set(USART1 + 0x0C, 1 << 13 | 1 << 2).after(Time::from_us(50));
        b
    };
    let mut b = on();
    b.stop().after(Time::from_ms(1)).press();
    b.after(Time::from_us(20));
    b.mcu.drive(b.pa3, Drive::Low);
    b.after(bit);
    b.mcu.drive(b.pa3, Drive::High);
    b.after(bit * 10);
    assert_eq!((b.read(USART1) & 1 << 5, b.read(USART1 + 0x04)), (1 << 5, 0xFF));

    // An edge in Stop mode, which the receiver misses as the chip wakes, and
    // one while the chip wakes.
    for wakes in [false, true] {
        let mut b = on();
        b.stop();
        if wakes {
            b.press();
            b.after(bit);
        }
        b.mcu.drive(b.pa3, Drive::Low);
        if !wakes {
            b.after(Time::from_ms(1)).press();
        }
        let end = b.mcu.sim.now() + Time::from_ms(1);
        let text = b.mcu.advance_to(end).unwrap_err().to_string();
        assert!(text.contains("USART1") && text.contains("a change of RX in Stop mode"), "{text}");
    }

    let mut b = on();
    b.mcu.drive(b.pa3, Drive::Low);
    b.after(bit);
    let text = b.refused(Time::from_us(5));
    assert!(text.contains("USART1") && text.contains("during a frame"), "{text}");
}

/// A change of CTS that sets no flag, as the clock is off, is refused. PA0 is
/// CTS here (AF1) and wakes the chip.
///
/// RM table 6-2, USART1.
#[test]
fn a_change_of_cts_in_stop_mode_is_refused() {
    let mut b = bench();
    b.modify(GPIOA + 0x20, 0xF, 1).modify(GPIOA, 0b11, 0b10);
    b.set(USART1 + 0x08, 16).set(USART1 + 0x14, 1 << 9).set(USART1 + 0x0C, 1 << 13);
    b.stop().after(Time::from_ms(1)).press();
    let end = b.mcu.sim.now() + Time::from_ms(1);
    let text = b.mcu.advance_to(end).unwrap_err().to_string();
    assert!(text.contains("USART1") && text.contains("a change of CTS in Stop mode"), "{text}");
}

/// An I2C that is on but idle does not keep the chip out of Stop mode. One in a
/// transfer does in the model.
///
/// RM table 6-2, I2C.
#[test]
fn stop_during_an_i2c_transfer_is_refused() {
    let on = || {
        let mut b = bench();
        // PA9 and PA10 are SCL and SDA (AF6), open-drain with pull-ups. FREQ is
        // 8 MHz, for 100 kHz.
        b.modify(GPIOA, 0xF << 18, 0b1010 << 18).set(GPIOA + 0x04, 0b11 << 9);
        b.modify(GPIOA + 0x0C, 0xF << 18, 0b0101 << 18).set(GPIOA + 0x24, 0x660);
        b.set(I2C + 0x04, 8).set(I2C + 0x1C, 40).set(I2C + 0x20, 9);
        b.after(Time::from_us(5)).set(I2C, 1);
        b
    };
    on().stop();
    let mut b = on();
    b.set(I2C, 1 | 1 << 8).after(Time::from_us(20));
    let text = b.refused(Time::from_us(20));
    assert!(text.contains("I2C") && text.contains("during an I2C transfer"), "{text}");
}

/// An I2C that is on sees nothing of the bus in Stop mode: neither a transfer
/// to its address nor BUSY is left of it.
///
/// RM table 6-2 has the I2C off in Stop mode.
#[test]
fn an_i2c_target_misses_a_transfer_in_stop_mode() {
    let mut b = bench();
    // SCL and SDA as above, with other drivers on them.
    b.modify(GPIOA, 0xF << 18, 0b1010 << 18).set(GPIOA + 0x04, 0b11 << 9);
    b.modify(GPIOA + 0x0C, 0xF << 18, 0b0101 << 18).set(GPIOA + 0x24, 0x660);
    let part = b.mcu.sim.component_add("controller", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let [scl, sda] = ["PA9", "PA10"].map(|pin| {
        let pin = b.mcu.pad(pin).unwrap();
        b.mcu.nets_mut().driver_add(pin, part, Electrical::PLACEHOLDER)
    });
    b.set(I2C + 0x04, 8).set(I2C + 0x08, 0x42);
    b.after(Time::from_us(5)).set(I2C, 1 << 10 | 1).stop();
    // A START, the address 42h with its ninth clock, and a STOP.
    let bits = [0, 1, 0, 0, 0, 0, 1, 0, 1];
    let clocks = bits.into_iter().map(|bit| [(sda, bit != 0), (scl, true), (scl, false)]);
    let end = [(sda, false), (scl, true), (sda, true)];
    let start = [(sda, false), (scl, false)];
    for (line, high) in start.into_iter().chain(clocks.flatten()).chain(end) {
        b.mcu.drive(line, if high { Drive::HighZ } else { Drive::Low });
        b.after(Time::from_us(3));
    }
    assert!(b.stopped());
    b.press();
    b.after(Time::from_us(50));
    assert!(!b.stopped());
    assert_eq!((b.read(I2C + 0x14), b.read(I2C + 0x18)), (0, 0));
}

/// An SPI target that is selected does not keep the chip out of Stop mode, but
/// a frame that comes there is a fault, once the chip wakes.
///
/// RM table 6-2 has the SPI off in Stop mode, and no document says what an SCK
/// does then.
#[test]
fn a_frame_to_an_spi_target_in_stop_mode_is_a_fault() {
    let mut b = bench();
    // PB3 is SCK (AF0), and SSM without SSI selects the target.
    let sck = b.mcu.pad("PB3").unwrap();
    let part = b.mcu.sim.component_add("controller", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let sck = b.mcu.nets_mut().driver_add(sck, part, Electrical::PLACEHOLDER);
    b.mcu.drive(sck, Drive::Low);
    b.modify(RCC_IOPENR, 0, 0b10).modify(GPIOB, 0b11 << 6, 0b10 << 6);
    b.modify(RCC_APBENR2, 0, 1 << 12).after(Time::from_us(1));
    b.set(SPI1, 1 << 10 | 1 << 9 | 1 << 6).stop();
    for _ in 0..8 {
        b.mcu.drive(sck, Drive::High);
        b.after(Time::from_us(1));
        b.mcu.drive(sck, Drive::Low);
        b.after(Time::from_us(1));
    }
    b.press();
    let end = b.mcu.sim.now() + Time::from_us(30);
    let text = b.mcu.advance_to(end).unwrap_err().to_string();
    assert!(text.contains("SPI1") && text.contains("an SCK that runs in Stop mode"), "{text}");
}

/// The ADC stands still in Stop mode, so one that converts keeps the chip out
/// of it in the model. RM table 6-2, ADC.
#[test]
fn stop_during_an_adc_conversion_is_refused() {
    let on = || {
        let mut b = bench();
        b.modify(RCC_APBENR2, 0, 1 << 20);
        let (pa1, gnd) = (b.mcu.pad("PA1").unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.source_add(pa1, gnd, 1.0);
        // ADC_SMPR for the longest sampling, ADC_CHSELR, and ADEN in ADC_CR.
        b.set(ADC + 0x14, 7).set(ADC + 0x28, 1 << 1).set(ADC + 0x08, 1);
        b.after(Time::from_us(5));
        b
    };
    on().stop();
    let mut b = on();
    b.set(ADC + 0x08, 1 << 2);
    let text = b.refused(Time::from_us(5));
    assert!(text.contains("ADC") && text.contains("Stop mode during"), "{text}");
}

/// COMP1_CSR's PWRMODE for medium speed. RM section 15.4.1.
const MEDIUM_SPEED: u32 = 0b01 << 18;

/// COMP1 on, with PA1 at 1 V against PB1 at 2 V, `mode` in COMP1_CSR and the
/// clock that RCC_BDCR `source` selects as the LSC, or PCLK. PA1's source.
fn with_comparator(b: &mut Bench, mode: u32, source: Option<u32>) -> SourceId {
    let gnd = b.mcu.rails.gnd;
    let [pa1, pb1] = ["PA1", "PB1"].map(|pin| b.mcu.pad(pin).unwrap());
    let input = b.mcu.sim.source_add(pa1, gnd, 1.0);
    b.mcu.sim.source_add(pb1, gnd, 2.0);
    b.modify(RCC_APBENR2, 0, 1 << 21);
    if let Some(source) = source {
        b.set(RCC_CSR, 1).set(RCC_BDCR, source).after(Time::from_ms(2));
        b.set(RCC_CCIPR, 1 << 8);
    }
    b.set(COMP1, mode | 0b10 << 8 | 6 << 4 | 1).after(Time::from_ms(1));
    b.modify(EXTI, 0, 1 << 17).modify(EXTI_IMR, 0, 1 << 17);
    input
}

/// RM section 15.3.9: "The same mechanism is used for wake-up from low power."
/// Section 15.3.3: "When you need to work in stop mode, choose LSE or LSI."
/// Section 15.3.7: with LPR set, "you need to first set COMP at Medium speed".
#[test]
fn a_comparator_wakes_the_chip_from_stop() {
    let lse = 1 << 25 | 1;
    for (source, lpr, mode) in [(0, 0, 0), (lse, 0, 0), (0, LPR, MEDIUM_SPEED)] {
        let mut b = with_lse();
        let input = with_comparator(&mut b, mode, Some(source));
        b.set(PWR_CR1, CR1_RESET | DBP | lpr).stop().after(Time::from_ms(5));
        assert!(b.stopped());
        let now = b.mcu.sim.now();
        b.mcu.nets_mut().source_set(input, 3.0, now);
        b.after(Time::from_us(100));
        let took = b.went("PA5", Level::Low) - now;
        // The next edge of the clock, and the wake-up time.
        assert!(took <= periods(1) + Time::from_us(12), "{took:?} with {source:#x}");
        assert_eq!(b.read(EXTI_PR), 1 << 17);
    }
}

/// RM sections 15.3.3 and 15.3.7, as above.
#[test]
fn stop_with_a_comparator_that_cannot_work_in_it_is_refused() {
    for (source, lpr, what) in [
        (None, 0, "a comparator that is on has PCLK"),
        (Some(0), LPR, "a comparator in high speed mode"),
    ] {
        let mut b = bench();
        with_comparator(&mut b, 0, source);
        b.set(PWR_CR1, CR1_RESET | DBP | lpr);
        let text = b.refused(Time::from_us(10));
        assert!(text.contains("COMP1") && text.contains(what), "{text}");
    }
}

/// A comparator that breaks TIM1 in Stop mode turns its outputs off there.
///
/// RM section 17.3.12: "This feature functions even if the MCU oscillator is
/// off". Section 10.1.2: COMP1_BRK_TIM1, bit 3 of SYSCFG_CFGR2.
#[test]
fn a_comparator_breaks_a_timer_in_stop() {
    let mut b = with_lse();
    let input = with_comparator(&mut b, 0, Some(1 << 25 | 1));
    // TIM1_BKIN pulled up on PA6, and OC1 active on PA8 (AF2).
    b.modify(RCC_APBENR2, 0, 1 | 1 << 11).set(SYSCFG_CFGR2, 1 << 3);
    b.modify(EXTI_IMR, 1 << 17, 0);
    b.modify(GPIOA + 0x0C, 0, 1 << 12).modify(GPIOA + 0x20, 0, 2 << 24);
    b.set(GPIOA + 0x24, 2).modify(GPIOA, 0b110011 << 12, 0b100010 << 12);
    b.after(Time::from_us(1));
    b.set(TIM1 + 0x18, oc1m(0b101)).set(TIM1 + 0x20, CC1E);
    b.set(TIM1 + 0x44, MOE | OSSI | BKE).stop().after(Time::from_ms(1));
    let level = |b: &Bench| b.mcu.nets().level(b.mcu.pad("PA8").unwrap());
    assert_eq!(level(&b), Level::High);
    b.mcu.sim.source_set(input, 2.5);
    b.after(Time::from_ms(1));
    assert!(b.stopped());
    assert_eq!(level(&b), Level::Low);
    b.press();
    b.after(Time::from_us(50));
    assert_eq!((b.read(TIM1 + 0x10) & BIF, b.read(TIM1 + 0x44) & MOE), (BIF, 0));
}

/// RM table 6-2: the PVD works in Stop mode and wakes the chip from it. Section
/// 6.6.2: the filter counts the LSI, here 4 of its clocks from the next edge
/// on.
#[test]
fn the_voltage_detector_wakes_the_chip_from_stop() {
    let mut b = bench();
    b.mcu.volts_set(3.3);
    b.set(RCC_CSR, 1).after(Time::from_ms(1));
    b.set(RCC_CCIPR, 1 << 7).set(PWR_CR2, 0x0500 | 0b110 << 4 | 1);
    b.modify(EXTI, 0, 1 << 16).modify(EXTI_IMR, 0, 1 << 16).after(Time::from_ms(1));
    b.stop().after(Time::from_ms(5));
    assert!(b.stopped());
    b.mcu.volts_set(2.8);
    let fell = b.mcu.sim.now();
    b.after(Time::from_us(300));
    let took = b.went("PA5", Level::Low) - fell;
    assert!(took >= periods(4) && took <= periods(5) + Time::from_us(12), "{took:?}");
    assert_eq!(b.read(EXTI_PR), 1 << 16);
}

/// RM section 6.3: Stop mode stops PCLK, which the filter counts after reset.
#[test]
fn stop_while_the_voltage_detectors_filter_counts_pclk_is_refused() {
    let on = |cr2| {
        let mut b = bench();
        b.mcu.volts_set(3.3);
        b.set(PWR_CR2, cr2);
        b
    };
    let text = on(0x0501).refused(Time::from_us(10));
    assert!(text.contains("PWR") && text.contains("the voltage detector's filter"), "{text}");
    on(0x0001).stop();
}

/// The LED controller counts PCLK (RM section 16.3.2), which Stop mode stops,
/// so the digit that is lit stays lit.
#[test]
fn the_led_controller_holds_its_digit_in_stop() {
    let mut b = bench();
    b.modify(RCC_APBENR2, 0, 1 << 23);
    // LED_PR and LED_TR for digits of 1.6 ms, and LEDON.
    b.set(LED + 0x04, 255).set(LED + 0x08, 1 << 8 | 50).set(LED, 1);
    b.stop().after(Time::from_ms(20));
    b.press();
    b.after(Time::from_ms(1));
    assert_eq!(b.read(LED + 0x1C), 0);
    b.after(Time::from_ms(1));
    assert_eq!(b.read(LED + 0x1C), 1);
}

/// RM table 6-2: the brown-out reset works in Stop mode and can wake the chip.
/// RM section 4.8.6, BOR_LEV 011: 2.4 V for a rising VCC and 2.3 V for a
/// falling one.
#[test]
fn a_brown_out_resets_the_chip_in_stop_mode() {
    let config = Config::new(device()).option("BOR_EN", 1).option("BOR_LEV", 0b011);
    let mut b = on(config);
    b.mcu.volts_set(3.3);
    b.after(Time::from_us(10)).stop();
    b.after(Time::from_us(100));
    assert!(b.stopped() && !b.mcu.chip.held_in_reset());
    b.mcu.volts_set(2.2);
    b.after(Time::from_us(100));
    assert!(b.mcu.chip.held_in_reset());
    b.mcu.volts_set(3.3);
    b.after(Time::from_us(100));
    assert!(!b.stopped() && !b.mcu.chip.held_in_reset());
}
