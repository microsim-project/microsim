//! Tests of Stop 0 to Stop 3 on a whole STM32U545 that goes into the mode when
//! the test tells it to: RM0456 rev 7 and DS14216 rev 5.
//!
//! The firmware drives PA5 high right before it goes into deep sleep, and low
//! with its first instructions after it. It runs with PRIMASK set, so that an
//! interrupt wakes it without a handler. The test sets the peripherals up from
//! outside, as a debugger would.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Square};
use microsim_core::units::Frequency;
use microsim_core::{ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::super::{APC, BOOSTEN, CSSF, FSTEN, REGSEL, RRSB, STOPF, VOS, reg as pwr};
use super::*;
use crate::crystal::LSE_HZ;
use crate::fmac::reg as fmac;
use crate::rcc::u5::kernels::tests::{FDCAN1EN, lse_start};
use crate::rcc::u5::pll::{FRACEN, FROM_MSIS, PEN};
use crate::rcc::u5::pll_tests::to_160_mhz;
use crate::rcc::u5::tests::{assert_khz, one_wait_state, refusal, refusal_of};
use crate::rcc::u5::{
    HSE, HSEON, HSERDY, HSI48ON, HSI48RDY, HSION, HSIRDY, MSIKON, MSIKRDY, MSIRGSEL, MSISON,
    MSISRDY, PLL1ON, PLL2ON, PLL2RDY, PLL3ON, PLL3RDY, RMVF, SHSION, SHSIRDY, STOPKERWUCK,
    STOPWUCK, reg as rcc,
};
use crate::rtc::RTCAPBAMEN;
use crate::stm32u545::{Standalone, device};
use crate::testing::{WFE, WFI, crystal_place, patched};
use crate::{Config, Param};

/// RM0456 rev 7 table 6.
const PWR: u32 = 0x4602_0800;
const RCC: u32 = 0x4602_0C00;
const EXTI: u32 = 0x4602_2000;
const EXTI_SWIER1: u32 = EXTI + 0x08;
const EXTI_RPR1: u32 = EXTI + 0x0C;
const EXTI_IMR1: u32 = EXTI + 0x80;
const EXTI_EMR1: u32 = EXTI + 0x84;
const FLASH_ACR: u32 = 0x4002_2000;
const GPIOA: u32 = 0x4202_0000;
const FMAC: u32 = 0x4002_1400;
const FDCAN1: u32 = 0x4000_A400;
const FDCAN1_RAM: u32 = 0x4000_AC00;
const TIM2: u32 = 0x4000_0000;
const TIM2_CNT: u32 = TIM2 + 0x24;
const IWDG: u32 = 0x4000_3000;
const USART1: u32 = 0x4001_3800;
const LPUART1: u32 = 0x4600_2400;
const RTC: u32 = 0x4600_7800;
/// RTC_CR SSRUIE.
const SSRUIE: u32 = 1 << 7;
const DBGMCU_CR: u32 = 0xE004_4004;

// The enable registers, sections 11.8.30 to 11.8.36.
const AHB1ENR: u32 = 0x88;
const AHB2ENR1: u32 = 0x8C;
const AHB3ENR: u32 = 0x94;
const APB1ENR1: u32 = 0x9C;
const APB1ENR2: u32 = 0xA0;
const APB2ENR: u32 = 0xA4;
const APB3ENR: u32 = 0xA8;
const FMACEN: u32 = 1 << 2;
const TIM2EN: u32 = 1 << 0;
const USART1EN: u32 = 1 << 14;
const RTCAPBEN: u32 = 1 << 21;

/// The vectors EXTI0, RTC and RCC, table 186.
const EXTI0_IRQ: u32 = 1 << 11;
const RTC_IRQ: u32 = 1 << 2;
const RCC_IRQ: u32 = 1 << 9;

/// What the firmware reads from the SRAM: whether to go into deep sleep, and
/// the interrupts to enable before.
const GO: u32 = 0x2000_0000;
const ISER: u32 = 0x2000_0004;
/// The same for the interrupts from 64 on, and what it reads from NVIC_ISPR2
/// before it goes into deep sleep.
const ISER2: u32 = 0x2000_0008;
const ISPR2: u32 = 0x2000_000C;
/// The interrupts to enable from 32 on.
const ISER1: u32 = 0x2000_0010;
/// Those from 96 on.
const ISER3: u32 = 0x2000_0014;

/// Deep sleep with WFI each time the test sets [`GO`].
const FIRMWARE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0x20000000
        ldr r1, =0xE000E100   @ NVIC_ISER0
        ldr r2, =0xE000ED10   @ SCR
        ldr r3, =0x42020018   @ GPIOA_BSRR
        movs r4, #0x20        @ PA5
        lsls r5, r4, #16
        movs r6, #4           @ SLEEPDEEP
        str r6, [r2]
    wait:
        ldr r6, [r0]
        cmp r6, #0
        beq wait
        movs r6, #0
        str r6, [r0]
        ldr r6, [r0, #4]
        str r6, [r1]
        ldr r6, [r0, #8]
        str r6, [r1, #8]
        ldr r6, [r0, #16]
        str r6, [r1, #4]
        ldr r6, [r0, #20]
        str r6, [r1, #12]
        ldr r6, [r1, #0x108]
        str r6, [r0, #12]
        str r4, [r3]
        dsb
        wfi
        str r5, [r3]
        b wait
    "
);

struct Bench {
    mcu: Standalone,
    pa0: DriverId,
}

/// A U545 with the clocks of its peripherals on, PA0 driven low from outside
/// and under EXTI's line 0 for rising edges, and PA5 an output.
fn bench() -> Bench {
    running(FIRMWARE, Param::Typical)
}

fn running(elf: &[u8], param: Param) -> Bench {
    of_config(elf, Config::new(device()).params(param))
}

/// The chip of `config`, set up as that of [`bench`].
fn running_on(config: Config) -> Bench {
    of_config(FIRMWARE, config.params(Param::Typical))
}

fn of_config(elf: &[u8], config: Config) -> Bench {
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let net = mcu.pad("PA0").unwrap();
    let pa0 = mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    mcu.drive(pa0, Drive::Low);
    let mut b = Bench { mcu, pa0 };
    b.modify(RCC + AHB2ENR1, 0, 1).modify(RCC + AHB3ENR, 0, 1 << 2);
    b.modify(RCC + APB1ENR1, 0, TIM2EN);
    b.modify(GPIOA, 0b11 | 0b11 << 10, 0b01 << 10);
    // PA0 is line 0's after a reset (section 23.6.8).
    b.set(EXTI, 1).set(EXTI_IMR1, 1).set(ISER, EXTI0_IRQ);
    one_wait_state(&mut b.mcu);
    b
}

impl Bench {
    fn read(&mut self, addr: u32) -> u32 {
        self.mcu.read(addr, Size::Word).unwrap()
    }

    fn set(&mut self, addr: u32, value: u32) -> &mut Self {
        self.mcu.write(addr, Size::Word, value).unwrap();
        self
    }

    fn modify(&mut self, addr: u32, clear: u32, set: u32) -> &mut Self {
        let value = self.read(addr) & !clear | set;
        self.set(addr, value)
    }

    fn run(&mut self, time: Time) -> Result<Stop, Fault> {
        let end = self.mcu.sim.now() + time;
        self.mcu.advance_to(end)
    }

    fn after(&mut self, time: Time) -> &mut Self {
        assert_eq!(self.run(time), Ok(Stop::Deadline));
        self
    }

    /// Select `lpms`, have the firmware go into deep sleep, and run on.
    fn sleep(&mut self, lpms: u32) -> Result<Stop, Fault> {
        self.modify(PWR + pwr::CR1, LPMS, lpms).set(GO, 1).run(Time::from_us(100))
    }

    fn stop(&mut self, lpms: u32) -> &mut Self {
        assert_eq!(self.sleep(lpms), Ok(Stop::Deadline));
        assert!(self.stopped(), "nothing woke the chip");
        self
    }

    /// Raise PA0, and return how long the chip takes until its first
    /// instructions.
    fn press(&mut self) -> Time {
        self.mcu.drive(self.pa0, Drive::High);
        let pressed = self.mcu.sim.now();
        self.after(Time::from_ms(1));
        assert!(!self.stopped());
        self.went(Level::Low) - pressed
    }

    fn level(&self, pin: &str) -> Level {
        self.mcu.nets().level(self.mcu.pad(pin).unwrap())
    }

    /// Whether PA5 is high, or floats in Stop 3: the firmware is in deep sleep.
    fn stopped(&self) -> bool {
        self.level("PA5") != Level::Low
    }

    /// When PA5 last went to `level`.
    fn went(&self, level: Level) -> Time {
        let history = self.mcu.nets().history(self.mcu.pad("PA5").unwrap());
        history.iter().rev().find(|&&(_, to)| to == level).unwrap().0
    }

    /// Have MSIS and MSIK in the ranges `msis` and `msik`.
    fn ranges(&mut self, msis: u32, msik: u32) -> &mut Self {
        self.set(RCC + rcc::ICSCR1, msis << 28 | msik << 24 | MSIRGSEL)
    }

    /// Change to voltage range `range`.
    fn range(&mut self, range: u32) -> &mut Self {
        self.set(PWR + pwr::VOSR, (4 - range) << 16).after(Time::from_us(100))
    }

    /// Give the RTC the LSE, and have its wakeup timer request the interrupt
    /// 2.5 ms from WUTE on: RTCCLK / 16, with a reload value of 4.
    fn wakeup_timer(&mut self) -> &mut Self {
        crystal_place(&mut self.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
        self.modify(RCC + APB3ENR, 0, RTCAPBEN).set(PWR + pwr::DBPR, 1);
        self.set(RCC + rcc::BDCR, 1 << 15 | 0b01 << 8 | 1).after(Time::from_ms(2));
        self.set(RTC + 0x24, 0xCA).set(RTC + 0x24, 0x53);
        self.set(RTC + 0x14, 4).set(ISER, RTC_IRQ).set(RTC + 0x18, 1 << 14 | 1 << 10)
    }
}

/// An edge on a pin under an EXTI line wakes the chip, in the time that the
/// datasheet gives.
///
/// DS14216 rev 5 tables 74 and 75: "Wake-up in FLASH", on the LDO and the SMPS,
/// with FLASHFWU and SRAM4FWU clear, typical and at most. About four cycles of
/// EXTI and the firmware come on top.
#[test]
fn a_pin_wakes_the_chip_in_the_time_the_datasheet_gives() {
    for (smps, lpms, [msi_24, hsi_16, msi_1]) in [
        (0, 0, [[11.0, 12.0], [11.0, 12.0], [37.0, 39.0]]),
        (0, 1, [[22.0, 24.0], [21.5, 24.0], [48.0, 51.0]]),
        (0, 2, [[23.0, 25.0], [22.5, 25.0], [57.0, 60.0]]),
        (REGSEL, 0, [[11.0, 12.0], [11.0, 12.0], [37.0, 39.0]]),
        (REGSEL, 1, [[16.5, 18.0], [16.0, 18.0], [42.5, 45.0]]),
        (REGSEL, 2, [[20.5, 22.0], [20.0, 22.0], [54.0, 70.0]]),
    ] {
        for (stopwuck, range, mhz, times) in
            [(0, 1, 24.0, msi_24), (STOPWUCK, 4, 16.0, hsi_16), (0, 7, 1.0, msi_1)]
        {
            for (param, us) in [Param::Typical, Param::Maximum].into_iter().zip(times) {
                let mut b = running(FIRMWARE, param);
                b.set(PWR + pwr::CR3, smps | FSTEN).after(Time::from_us(30));
                b.ranges(range, 4).set(RCC + rcc::CFGR1, stopwuck);
                let took = b.stop(lpms).press().as_ps() as f64 / 1e6;
                let cycles = (took - us) * mhz;
                assert!(
                    (3.0..5.0).contains(&cycles),
                    "{took} µs from Stop {lpms} at {mhz} MHz, and not {us} µs"
                );
            }
        }
    }
}

/// FLASHFWU and SRAM4FWU shorten the wake-up from Stop 0 and Stop 1, and
/// SRAM4FWU alone that from Stop 2.
///
/// DS14216 rev 5 tables 74 and 75: "Wake-up in FLASH", typical and at most, for
/// MSI at 24 MHz. RM0456 rev 7 section 10.10.2 has FLASHFWU for Stop 0 and Stop
/// 1 only. No document has the time with one of the two for those.
#[test]
fn flashfwu_and_sram4fwu_shorten_the_wake_up() {
    let both = FLASHFWU | SRAM4FWU;
    for (smps, lpms, cr2, times) in [
        (0, 0, both, [2.35, 2.5]),
        (0, 1, both, [13.0, 15.0]),
        (0, 2, both, [20.0, 23.0]),
        (0, 2, SRAM4FWU, [20.0, 23.0]),
        (REGSEL, 0, both, [2.35, 2.5]),
        (REGSEL, 1, both, [7.65, 8.3]),
        (REGSEL, 2, SRAM4FWU, [17.5, 19.0]),
        (0, 0, FLASHFWU, [11.0, 12.0]),
        (0, 1, SRAM4FWU, [22.0, 24.0]),
        (0, 2, FLASHFWU, [23.0, 25.0]),
    ] {
        for (param, us) in [Param::Typical, Param::Maximum].into_iter().zip(times) {
            let mut b = running(FIRMWARE, param);
            b.set(PWR + pwr::CR3, smps | FSTEN).after(Time::from_us(30));
            b.ranges(1, 4).set(PWR + pwr::CR2, cr2);
            let took = b.stop(lpms).press().as_ps() as f64 / 1e6;
            let cycles = (took - us) * 24.0;
            assert!((3.0..5.0).contains(&cycles), "{took} µs from Stop {lpms}, and not {us} µs");
        }
    }
}

/// On MSIS at another frequency, the wake-up time is on the line through the
/// datasheet's two, in periods of the clock.
///
/// DS14216 rev 5 table 74, Stop 2: 23 µs at 24 MHz, and 57 µs at 1 MHz. That is
/// 21.52 µs and 35.48 cycles, so 30.39 µs at 4 MHz. No document has the times
/// between.
#[test]
fn the_wake_up_time_follows_the_frequency_of_msis() {
    let took = bench().stop(2).press();
    // Four cycles of 250 ns come on top, as above, and up to one to the edge.
    assert!(Time::from_ns(31_390) <= took && took < Time::from_ns(31_640), "{took:?}");
}

/// The mode stops SysTick and the timers, which go on where they were. The
/// first instruction runs when they do.
///
/// RM0456 rev 7 section 10.7.6: "all clocks in the core domain are stopped",
/// and "All SRAMs and register contents are preserved".
#[test]
fn a_timer_holds_its_count_in_stop_mode() {
    let mut b = bench();
    b.set(TIM2, 1).stop(1);
    let stands = b.read(TIM2_CNT);
    assert_ne!(stands, 0);
    assert_eq!(b.after(Time::from_ms(5)).read(TIM2_CNT), stands);
    b.press();
    let awake = b.mcu.sim.now() - b.went(Level::Low);
    let counted = u64::from(b.read(TIM2_CNT) - stands);
    // 4 MHz.
    let expected = awake.as_ps() / 250_000;
    assert!((expected..expected + 15).contains(&counted), "{counted} and not {expected}");
}

/// An event of an EXTI line ends WFE, and no interrupt is needed.
///
/// RM0456 rev 7 tables 102 to 104: "If WFE was used for entry and SEVONPEND =
/// 0: any EXTI line configured in event mode".
#[test]
fn an_event_of_an_exti_line_ends_wfe() {
    let mut b = running(&patched(FIRMWARE, &[(WFI, WFE)]), Param::Typical);
    b.set(EXTI_IMR1, 0).set(EXTI_EMR1, 1).set(ISER, 0).stop(2).press();
}

/// A failure of the LSE that its clock security system finds wakes the chip by
/// EXTI line 24, with its interrupt, vector 125, or its event.
///
/// RM0456 rev 7 section 11.4.12: the line supports "wake-up from Stop 0, Stop
/// 1, or Stop 2 mode". What it does in Stop 3 the manual does not say.
#[test]
fn a_failure_of_the_lse_wakes_the_chip_from_stop_0_to_stop_2() {
    let watched = |elf: &[u8]| {
        let mut b = running(elf, Param::Typical);
        lse_start(&mut b.mcu);
        // LSECSSON, and the LSE for the RTC.
        b.modify(RCC + rcc::BDCR, 0, 0b01 << 8 | 1 << 5);
        b.set(EXTI, 1 << 24).set(EXTI_IMR1, 0).set(ISER, 0);
        let (rails, net) = (b.mcu.rails, b.mcu.pad("PC14").unwrap());
        let mut u2 = b.mcu.sim.component_build("U2", None).on(rails);
        let short = u2.driver_add(net, Electrical::PLACEHOLDER);
        (b, short)
    };
    // STR R6, [R1, #12] in place of #8: NVIC_ISER3, which has vector 125.
    let with_iser3 = patched(FIRMWARE, &[(0x608E, 0x60CE)]);
    let with_wfe = patched(FIRMWARE, &[(WFI, WFE)]);
    for (elf, mask, iser) in [(&with_iser3, EXTI_IMR1, 1 << 29), (&with_wfe, EXTI_EMR1, 0)] {
        for lpms in 0..=3 {
            let (mut b, short) = watched(elf);
            b.set(mask, 1 << 24).set(ISER2, iser).stop(lpms);
            b.mcu.drive(short, Drive::Low);
            if lpms == 3 {
                let what = "a failure of the LSE in Stop 3 mode, after which RM0456 does not say \
                            what EXTI line 24 sees";
                assert_eq!(b.run(Time::from_ms(1)), refusal(what));
                continue;
            }
            b.after(Time::from_ms(1));
            assert!(!b.stopped(), "Stop {lpms}");
            // LSECSSD.
            assert_ne!(b.read(RCC + rcc::BDCR) & 1 << 6, 0);
        }
    }
    // Awake again, it is not in the Stop 3 mode that LPMS selects.
    let (mut b, short) = watched(FIRMWARE);
    b.set(EXTI, 1).set(EXTI_IMR1, 1).set(ISER, EXTI0_IRQ).stop(2).press();
    b.modify(PWR + pwr::CR1, LPMS, 0b011);
    b.mcu.drive(short, Drive::Low);
    b.after(Time::from_us(10));
    assert_ne!(b.read(RCC + rcc::BDCR) & 1 << 6, 0);
}

/// MSIS and MSIK start again as the chip wakes, in the ranges they had, and the
/// other oscillators and PLL1 do not. The chip is in voltage range 4, without
/// the booster, after Stop 2.
///
/// RM0456 rev 7 section 11.6: "The frequency (range and user trim) of MSIS and
/// MSIK oscillators is the one configured before entering Stop mode, except if
/// above 24 MHz." Section 10.7.8: "When exiting the Stop 2 mode, the MCU is in
/// Run mode, range 4." Section 10.10.4: BOOSTEN "is reset when going in all
/// Stop modes".
#[test]
fn the_chip_wakes_from_stop_2_on_msis_in_range_4() {
    let mut b = bench();
    b.mcu = to_160_mhz(b.mcu);
    b.modify(RCC + rcc::CR, 0, HSION | HSI48ON | SHSION).after(Time::from_us(10));
    assert_khz(&mut b.mcu, 160_000);
    let vosr = b.read(PWR + pwr::VOSR);
    assert_eq!(vosr & (VOS | BOOSTEN), VOS | BOOSTEN);
    b.stop(2);
    assert!(b.press() > Time::from_us(23));
    let on = MSISON | MSISRDY | MSIKON | MSIKRDY;
    let clocks = on | HSION | HSIRDY | HSI48ON | HSI48RDY | SHSION | SHSIRDY | HSEON | PLL1ON;
    assert_eq!(b.read(RCC + rcc::CR) & clocks, on);
    assert_eq!(b.read(RCC + rcc::CFGR1), 0);
    assert_eq!(b.read(PWR + pwr::VOSR), 1 << 15);
    assert_khz(&mut b.mcu, 4_000);
}

/// PLL2 and PLL3 go off in Stop mode, and lose the fraction they use.
///
/// RM0456 rev 7 section 11.8.1: PLL2ON and PLL3ON are "cleared by hardware when
/// entering Stop, Standby, or Shutdown mode". Section 11.4.6: "The fractional
/// information used by the PLL is reset when disabling the PLL."
#[test]
fn pll2_and_pll3_are_off_after_stop_mode() {
    let mut b = bench();
    b.mcu = to_160_mhz(b.mcu);
    // MSIS x (40 + 1 / 8192).
    let cfgr = FROM_MSIS | FRACEN;
    b.set(RCC + rcc::PLL2DIVR, 39).set(RCC + rcc::PLL2FRACR, 1 << 3).set(RCC + rcc::PLL2CFGR, cfgr);
    b.set(RCC + rcc::PLL3DIVR, 39).set(RCC + rcc::PLL3CFGR, cfgr);
    b.modify(RCC + rcc::CR, 0, PLL2ON | PLL3ON).after(Time::from_us(60));
    let bits = PLL2ON | PLL2RDY | PLL3ON | PLL3RDY;
    assert_eq!(b.read(RCC + rcc::CR) & bits, bits);
    b.stop(2).press();
    assert_eq!(b.read(RCC + rcc::CR) & bits, 0);
    b.set(PWR + pwr::VOSR, VOS).after(Time::from_us(100));
    b.modify(RCC + rcc::CR, 0, PLL3ON);
    // Another bit of the register does not latch the fraction.
    b.set(RCC + rcc::PLL2CFGR, cfgr | PEN);
    let cr = b.read(RCC + rcc::CR) | PLL2ON;
    let what = "PLL2 on again with a fraction that PLLxFRACEN, still set, did not latch since \
                (RM0456 rev 7 section 11.4.6)";
    assert_eq!(b.mcu.write(RCC + rcc::CR, Size::Word, cr), refusal(what));
}

/// MCO goes on in Stop mode with the LSI or the LSE, and LSCO too. With a clock
/// that Stop mode stops, MCO refuses it.
///
/// RM0456 rev 7 section 11.4.22: MCO "remains available in Stop0, Stop1 and
/// Stop2. In Stop modes, selection of available clock signals may be limited."
/// LSCO "remains available in all Stop modes".
#[test]
fn mco_and_lsco_go_on_in_stop_mode() {
    for lpms in [0, 1, 2] {
        let mut b = bench();
        b.set(PWR + pwr::DBPR, 1).set(RCC + rcc::BDCR, 1 << 26).after(Time::from_ms(1));
        b.set(RCC + rcc::BDCR, 1 << 26 | 1 << 24).set(RCC + rcc::CFGR1, 0b0110 << 24);
        b.modify(GPIOA, 0b11 << 16, 0b10 << 16).stop(lpms);
        let from = b.mcu.now();
        b.after(Time::from_ms(1));
        for pad in ["PA8", "PA2"] {
            let changes = b.mcu.nets().changes_in(b.mcu.pad(pad).unwrap(), from..b.mcu.now());
            assert!((63..=65).contains(&changes.count()), "Stop {lpms}, {pad}");
        }
        b.press();
    }
    // The LSE on MCO.
    let mut b = bench();
    crystal_place(&mut b.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_us(100));
    b.set(PWR + pwr::DBPR, 1).set(RCC + rcc::BDCR, 1).after(Time::from_ms(1));
    b.set(RCC + rcc::BDCR, 1 << 7 | 1).after(Time::from_ms(1));
    b.set(RCC + rcc::CFGR1, 0b0111 << 24).modify(GPIOA, 0b11 << 16, 0b10 << 16).stop(2);
    let from = b.mcu.now();
    b.after(Time::from_ms(1));
    let changes = b.mcu.nets().changes_in(b.mcu.pad("PA8").unwrap(), from..b.mcu.now());
    assert!((64..=67).contains(&changes.count()));
    let mut b = bench();
    b.set(RCC + rcc::CFGR1, 0b0010 << 24).set(GO, 1);
    let what = "Stop mode with the clock output MCO (RCC_CFGR1 MCOSEL) of a clock that stops";
    let until = b.mcu.now() + Time::from_us(100);
    assert_eq!(b.mcu.advance_to(until), refusal(what));
}

/// A bypassed LSE runs on in Stop mode, where a change of its clock is a fault
/// too.
///
/// RM0456 rev 7 section 11.4.7. The manual does not say what becomes of the
/// chip then.
#[test]
fn a_change_of_the_clock_on_osc32_in_is_a_fault_in_stop_mode() {
    let mut b = bench();
    let (rails, net) = (b.mcu.rails, b.mcu.pad("PC14").unwrap());
    let mut u2 = b.mcu.sim.component_build("U2", None).on(rails);
    let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
    let clock = Square::new(Frequency::from_hz(LSE_HZ), Time::ZERO);
    b.mcu.drive(driver, Drive::Clock(clock));
    b.set(PWR + pwr::DBPR, 1).set(RCC + rcc::BDCR, 0b101).after(Time::from_us(100));
    b.stop(2).after(Time::from_ms(1));
    b.mcu.drive(driver, Drive::Low);
    let what = "a change of the clock on the LSE's pin while LSEON is set";
    assert_eq!(b.run(Time::from_ms(1)), refusal(what));
}

/// The HSE stops in Stop mode, and an RTC that counts it with it, which the
/// model does not follow.
#[test]
fn stop_mode_with_an_rtc_on_the_hse_is_a_fault() {
    for (cr, expected) in [
        (0, Ok(Stop::Deadline)),
        (1 << 10, refusal("the HSE stopping while the RTC or the TAMP counts it")),
    ] {
        let mut b = bench();
        crystal_place(&mut b.mcu, ["PH0", "PH1"], 16_000_000, Time::from_ms(1));
        b.modify(RCC + AHB2ENR1, 0, 1 << 7).modify(RCC + APB3ENR, 0, RTCAPBEN);
        b.modify(RCC + rcc::CR, 0, HSEON).set(PWR + pwr::DBPR, 1);
        b.set(RCC + rcc::BDCR, 1 << 15 | 0b11 << 8).after(Time::from_ms(2));
        // RTC_WPR's keys, and RTC_CR's WUTE.
        b.set(RTC + 0x24, 0xCA).set(RTC + 0x24, 0x53).set(RTC + 0x18, cr);
        assert_eq!(b.sleep(1), expected);
    }
}

/// The MSI is in PLL mode again after Stop mode.
///
/// RM0456 rev 7 section 11.6: "The PLL-mode accuracy is kept after wake-up from
/// Stop 0, Stop 1, or Stop 2 mode without stabilization time if MSIPLLFAST =
/// 1."
#[test]
fn the_msi_wakes_in_pll_mode() {
    let mut b = bench();
    lse_start(&mut b.mcu);
    // MSIPLLEN, MSIPLLSEL and MSIPLLFAST.
    b.modify(RCC + rcc::CR, 0, 1 << 7 | 1 << 6 | 1 << 3).stop(2).press();
    // MSIS on MCO.
    b.modify(GPIOA, 0b11 << 16, 0b10 << 16).set(RCC + rcc::CFGR1, 0b0010 << 24);
    b.after(Time::from_us(10));
    let clock = b.mcu.nets().wave(b.mcu.pad("PA8").unwrap()).clock().unwrap();
    assert_eq!(clock.frequency().as_hz(), 3_997_696);
}

/// Range 0 of MSIS and MSIK, 48 MHz, becomes range 1, 24 MHz.
///
/// RM0456 rev 7 section 11.6: "In this case, the MSIS or MSIK range is the 24
/// MHz range." Section 11.8.2 calls that "range 2 (24 MHz)", but lists 24 MHz
/// as range 1.
#[test]
fn msis_and_msik_wake_at_24_mhz_at_most() {
    let mut b = bench();
    b.range(1).ranges(0, 0);
    assert_khz(&mut b.mcu, 48_000);
    b.stop(2).press();
    assert_eq!(b.read(RCC + rcc::ICSCR1), 1 << 28 | 1 << 24 | MSIRGSEL);
    assert_khz(&mut b.mcu, 24_000);
    // The MSI at 48 MHz is too fast for range 4, in which the chip is now.
    let write = b.mcu.write(RCC + rcc::ICSCR1, Size::Word, MSIRGSEL);
    assert_eq!(
        write,
        refusal(
            "the MSI at 48 MHz in voltage range 4, which allows 24 MHz (RM0456 rev 7 table 115)"
        )
    );
}

/// The ranges in RCC_ICSCR1 stay as they are while MSIRGSEL does not select
/// them.
///
/// RM0456 rev 7 section 11.8.2: MSIRGSEL selects the ranges "provided by
/// MSISRANGE[3:0] and MSIKRANGE[3:0]", and MSIS and MSIK are at 4 MHz before.
#[test]
fn ranges_that_are_not_selected_stay_over_stop_mode() {
    let mut b = bench();
    b.set(RCC + rcc::ICSCR1, 0).stop(2).press();
    assert_eq!(b.read(RCC + rcc::ICSCR1), 0);
    assert_khz(&mut b.mcu, 4_000);
}

/// The HSE stops, and starts again when the firmware says so, in its start-up
/// time.
///
/// RM0456 rev 7 section 10.7.6: "The PLL, MSIS, MSIK, HSI16 and HSE oscillators
/// are disabled."
#[test]
fn the_hse_is_off_after_stop_mode() {
    let mut b = bench();
    crystal_place(&mut b.mcu, ["PH0", "PH1"], 16_000_000, Time::from_ms(1));
    b.modify(RCC + rcc::CR, 0, HSEON).after(Time::from_ms(2));
    b.set(RCC + rcc::CFGR1, HSE).after(Time::from_us(1));
    assert_khz(&mut b.mcu, 16_000);
    b.stop(0).press();
    assert_eq!(b.read(RCC + rcc::CR) & (HSEON | HSERDY), 0);
    assert_khz(&mut b.mcu, 4_000);
    b.modify(RCC + rcc::CR, 0, HSEON).after(Time::from_us(900));
    assert_eq!(b.read(RCC + rcc::CR) & HSERDY, 0);
    b.after(Time::from_us(200));
    assert_eq!(b.read(RCC + rcc::CR) & HSERDY, HSERDY);
}

/// STOPWUCK and STOPKERWUCK select the oscillators that start as the chip
/// wakes.
///
/// RM0456 rev 7 section 11.8.6, and section 11.8.1: MSIKON "is set by hardware
/// to force the MSIK oscillator on when STOPWUCK = 0 or STOPKERWUCK = 0 when
/// exiting Stop modes".
#[test]
fn stopwuck_and_stopkerwuck_select_the_oscillators_after_stop() {
    let msis = MSISON | MSISRDY;
    let msik = MSIKON | MSIKRDY;
    let hsi16 = HSION | HSIRDY;
    for (cfgr1, on, sws, khz) in [
        (0, msis | msik, 0b00, 4_000),
        (STOPKERWUCK, msis | msik | hsi16, 0b00, 4_000),
        (STOPWUCK, hsi16 | msik, 0b01, 16_000),
        (STOPWUCK | STOPKERWUCK, hsi16, 0b01, 16_000),
    ] {
        let mut b = bench();
        b.set(RCC + rcc::CFGR1, cfgr1).modify(RCC + rcc::CR, MSIKON, 0);
        b.stop(0).press();
        assert_eq!(b.read(RCC + rcc::CR), on, "{cfgr1:#x}");
        assert_eq!(b.read(RCC + rcc::CFGR1), cfgr1 | sws << 2 | sws);
        assert_khz(&mut b.mcu, khz);
    }
}

/// The chip wakes on a clock too fast for the wait states or the range that it
/// has then only by a mistake of the firmware's, which is a fault.
///
/// RM0456 rev 7 table 54: range 4 allows 12 MHz without a wait state.
#[test]
fn waking_on_a_clock_too_fast_for_the_flash_is_refused() {
    let mut b = bench();
    b.modify(FLASH_ACR, 0b1111, 0).set(RCC + rcc::CFGR1, STOPWUCK);
    assert_eq!(b.sleep(0), refusal_of("RCC", crate::clocks::TOO_FAST));
}

/// Range 4 may need a wait state of the SRAMs that the range before Stop 2 did
/// not.
///
/// RM0456 rev 7 section 6.3.4: a wait state above 16 MHz in range 4.
#[test]
fn waking_from_stop_2_too_fast_for_the_srams_is_a_finding() {
    let mut b = bench();
    b.range(1).ranges(1, 4);
    b.set(0x4002_6000, 0).set(0x4002_6040, 0);
    b.stop(2);
    b.mcu.drive(b.pa0, Drive::High);
    let woken = b.run(Time::from_ms(1));
    assert!(
        matches!(
            woken,
            Err(Fault::Component {
                fault: ComponentFault::Finding { kind: FindingKind::SpeedGrade, .. },
                ..
            })
        ),
        "{woken:?}"
    );
}

/// A USART that is idle over Stop mode sends as before after it, at the baud
/// rate of the clock that runs then.
///
/// RM0456 rev 7 table 102: "All I/O pins keep the same state as in Run mode",
/// and section 10.7.6 as above. BRR is 417.
#[test]
fn a_usart_sends_after_stop_mode() {
    // USART1SEL at PCLK2 and SYSCLK (section 11.8.46), and STOPWUCK.
    for (sel, stopwuck, mhz) in [(0, 0, 4), (1, 0, 4), (0, STOPWUCK, 16), (1, STOPWUCK, 16)] {
        let mut b = bench();
        b.set(RCC + rcc::CFGR1, stopwuck).set(RCC + rcc::CCIPR1, sel);
        b.modify(RCC + APB2ENR, 0, USART1EN);
        // PA9 is TX, AF7 (DS14216 rev 5 table 27).
        b.modify(GPIOA + 0x24, 0xF << 4, 7 << 4).modify(GPIOA, 0b11 << 18, 0b10 << 18);
        b.set(USART1 + 0x0C, 417).set(USART1, 1 << 3 | 1).after(Time::from_ms(5));
        b.stop(0).press();
        // The start bit and bit 0 of 0x55: 0, then 1, a bit each.
        b.set(USART1 + 0x28, 0x55).after(Time::from_ms(3));
        let history = b.mcu.nets().history(b.mcu.pad("PA9").unwrap());
        let edges: Vec<_> = history.iter().rev().take(10).map(|&(at, _)| at).collect();
        for pair in edges.windows(2) {
            assert_eq!(pair[0] - pair[1], Time::from_ps(417_000_000 / mhz), "{sel} at {mhz} MHz");
        }
    }
}

/// A reset while the chip wakes ends the wake-up, and clears STOPF. The next
/// Stop mode is a whole one.
///
/// RM0456 rev 7 section 10.10.15.
#[test]
fn a_reset_ends_a_wake_up() {
    let mut b = bench();
    b.ranges(7, 4).stop(2);
    b.mcu.drive(b.pa0, Drive::High);
    b.after(Time::from_us(20)).mcu.reset(Reset::External).unwrap();
    b.modify(RCC + AHB3ENR, 0, 1 << 2).modify(RCC + AHB2ENR1, 0, 1);
    assert_eq!(b.read(PWR + pwr::SR), 0);
    b.modify(GPIOA, 0b11 << 10, 0b01 << 10).stop(2).after(Time::from_ms(2));
    assert!(b.stopped());
}

/// STOPF is set in Stop mode, until CSSF clears it.
///
/// RM0456 rev 7 section 10.10.15.
#[test]
fn stopf_is_set_until_cssf() {
    let mut b = bench();
    assert_eq!(b.read(PWR + pwr::SR), 0);
    b.stop(0).press();
    assert_eq!(b.read(PWR + pwr::SR), STOPF);
    b.set(PWR + pwr::SR, 0);
    assert_eq!(b.read(PWR + pwr::SR), STOPF);
    b.set(PWR + pwr::SR, CSSF);
    assert_eq!(b.read(PWR + pwr::SR), 0);
}

/// FSTEN is kept over every reset but a power-on reset.
///
/// RM0456 rev 7 section 10.10.3: "System reset: not affected, except REGSEL
/// that is cleared to 0".
#[test]
fn only_a_power_on_reset_clears_fsten() {
    let mut b = bench();
    b.set(PWR + pwr::CR3, FSTEN | REGSEL).after(Time::from_us(30));
    for (cause, cr3) in [(Reset::External, FSTEN), (Reset::PowerOn, 0)] {
        b.mcu.reset(cause).unwrap();
        b.modify(RCC + AHB3ENR, 0, 1 << 2);
        assert_eq!(b.read(PWR + pwr::CR3), cr3, "{cause:?}");
    }
}

/// The RTC's wakeup timer wakes the chip, on the LSE, with RTCAPBAMEN set.
/// Without it, the entry is refused.
///
/// RM0456 rev 7 table 637, and section 11.8.45: "This bit must be set to allow
/// the peripheral to wake up from Stop modes."
#[test]
fn the_rtc_wakes_the_chip_with_rtcapbamen() {
    for lpms in 0..=2 {
        let mut b = bench();
        b.wakeup_timer().set(RCC + rcc::SRDAMR, 0b111 << 11);
        let masked = refusal_of(
            "RTC",
            "Stop mode with an interrupt of the RTC on and RCC_SRDAMR's RTCAPBAMEN clear, so that \
             it does not wake the chip",
        );
        assert_eq!(b.sleep(lpms), masked);
        // SSR's underflow, in binary mode, instead of the wakeup timer.
        let mut b = bench();
        b.wakeup_timer().set(RTC + 0x18, 0).set(RTC + 0x0C, 1 << 7);
        b.after(Time::from_ms(1)).set(RTC + 0x0C, 1 << 7 | 0b01 << 8).set(RTC + 0x0C, 0b01 << 8);
        b.set(RTC + 0x18, SSRUIE).set(RCC + rcc::SRDAMR, 0b111 << 11);
        assert_eq!(b.sleep(lpms), masked);
        let mut b = bench();
        b.set(RCC + rcc::SRDAMR, RTCAPBAMEN).wakeup_timer().stop(lpms);
        let since = b.went(Level::High);
        b.after(Time::from_ms(4));
        assert!(!b.stopped());
        let slept = b.went(Level::Low) - since;
        assert!(Time::from_us(2_300) < slept && slept < Time::from_us(2_700), "{slept:?}");
    }
}

/// A flag of the RTC whose interrupt the NVIC does not have enabled aborts the
/// entry, which the model refuses.
///
/// RM0456 rev 7 table 102: "the peripheral flags generating wake-up interrupts
/// must be cleared. Otherwise, the Stop 0 mode entry procedure is ignored".
#[test]
fn stop_mode_with_a_flag_of_the_rtc_set_is_refused() {
    let mut b = bench();
    b.set(RCC + rcc::SRDAMR, RTCAPBAMEN).wakeup_timer();
    b.set(ISER, 0).after(Time::from_ms(4));
    let what = "Stop, Standby or Shutdown mode with a flag of the RTC and its interrupt enable \
                set, which aborts the entry";
    assert_eq!(b.sleep(0), refusal_of("RTC", what));
}

/// TAMP's base, and the bits of TAMP_IN5, PA1.
const TAMP: u32 = 0x4600_7C00;
const TAMP5: u32 = 1 << 4;
const TAMP_IRQ: u32 = 1 << 4;

/// [`bench`] with TAMP_IN5, PA1, low from outside, and its interrupt on. It is
/// in potential mode, as a confirmed tamper has more to it.
fn tamper_bench() -> (Bench, DriverId) {
    let mut b = bench();
    let part = b.mcu.sim.component_add("tamper", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad("PA1").unwrap();
    let pa1 = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(pa1, Drive::Low);
    b.modify(RCC + APB3ENR, 0, RTCAPBEN).set(PWR + pwr::DBPR, 1);
    b.set(TAMP + 0x04, TAMP5).set(TAMP, TAMP5).set(TAMP + 0x2C, TAMP5).set(ISER, TAMP_IRQ);
    (b, pa1)
}

/// Raise TAMP_IN5 with the chip in Stop mode, and expect it to wake and TAMP to
/// have the flag.
fn tamper(b: &mut Bench, pa1: DriverId) {
    b.after(Time::from_us(100));
    assert!(b.stopped());
    b.mcu.drive(pa1, Drive::High);
    b.after(Time::from_us(200));
    assert!(!b.stopped());
    assert_eq!(b.read(TAMP + 0x30), TAMP5);
}

/// A tamper input wakes the chip from Stop 0 to Stop 2, with no clock, if
/// RTCAPBAMEN is set.
///
/// RM0456 rev 7 table 649, and section 11.8.45: "This bit must be set to allow
/// the peripheral to wake up from Stop modes."
#[test]
fn a_tamper_wakes_the_chip_with_rtcapbamen() {
    for lpms in 0..=2 {
        let (mut b, pa1) = tamper_bench();
        b.set(RCC + rcc::SRDAMR, RTCAPBAMEN).stop(lpms);
        tamper(&mut b, pa1);
        let what = "Stop mode with an interrupt of TAMP on and RCC_SRDAMR's RTCAPBAMEN clear, so \
                    that it does not wake the chip";
        // Internal tamper 5, the calendar's, would wake it too.
        for bits in [TAMP5, 1 << 20] {
            let (mut b, _) = tamper_bench();
            b.set(RCC + rcc::SRDAMR, 0b111 << 11);
            b.set(TAMP, bits).set(TAMP + 0x2C, bits);
            assert_eq!(b.sleep(lpms), refusal_of("TAMP", what));
        }
        // Without its interrupt it is not to wake the chip.
        let (mut b, _) = tamper_bench();
        b.set(RCC + rcc::SRDAMR, 0b111 << 11).set(TAMP + 0x2C, 0).stop(lpms);
    }
}

/// TAMP wakes the chip from Stop 3 as the source of WKUP8, for which
/// RTCAPBAMEN does not matter.
///
/// RM0456 rev 7 tables 97 and 105.
#[test]
fn a_tamper_wakes_the_chip_from_stop_3_through_wkup8() {
    for enabled in [1 << 7, 0] {
        let (mut b, pa1) = tamper_bench();
        b.set(ISER, 0).set(ISER2, S3WU_IRQ).set(PWR + pwr::CR1, 3);
        b.set(PWR + pwr::WUCR3, 0b11 << 14).set(PWR + pwr::WUCR1, enabled).set(GO, 1);
        if enabled == 0 {
            let what = "Stop 3 mode with an interrupt of TAMP on and not as the source of WKUP8 \
                        (PWR_WUCR1 and PWR_WUCR3), so that it does not wake the chip";
            assert_eq!(b.run(Time::from_us(100)), refusal_of("TAMP", what));
            continue;
        }
        tamper(&mut b, pa1);
        assert_eq!(b.read(PWR + pwr::WUSR), 1 << 7);
    }
}

/// As for the RTC: RM0456 rev 7 table 102.
#[test]
fn stop_mode_with_a_flag_of_tamp_set_is_refused() {
    let (mut b, pa1) = tamper_bench();
    b.set(RCC + rcc::SRDAMR, RTCAPBAMEN).set(ISER, 0);
    b.mcu.drive(pa1, Drive::High);
    let what = "Stop, Standby or Shutdown mode with a flag of TAMP and its interrupt enable set, \
                which aborts the entry";
    assert_eq!(b.after(Time::from_us(1)).sleep(0), refusal_of("TAMP", what));
}

/// The IWDG counts on in Stop mode, and resets the chip out of it.
///
/// RM0456 rev 7 table 625, and DS14216 rev 5 table 126: 4096 steps of 4 periods
/// of the LSI are 512 ms at 32 kHz.
#[test]
fn the_iwdg_resets_the_chip_out_of_stop_mode() {
    let mut b = bench();
    let start = b.mcu.sim.now();
    b.modify(RCC + rcc::CSR, 0, RMVF).set(IWDG, 0xCCCC).stop(2);
    b.after(Time::from_ms(490) - (b.mcu.sim.now() - start));
    assert!(b.stopped());
    b.after(Time::from_ms(50));
    assert_eq!(b.read(RCC + rcc::CSR) >> 25, 1 << 4 | 1 << 1, "IWDGRSTF and PINRSTF");
    // HCLK runs, and the core: the firmware takes the next request.
    assert_khz(&mut b.mcu, 4_000);
    b.modify(RCC + AHB2ENR1, 0, 1).set(GO, 1).after(Time::from_us(100));
    assert_eq!(b.read(GO), 0);
}

/// What sets a chip up for a mode that is refused.
type Prepare = fn(&mut Bench);

/// What Stop mode would do that the model does not have is refused.
///
/// RM0456 rev 7 sections 10.5.2 and 10.7.6 to 10.7.11.
#[test]
fn a_mode_that_pwr_does_not_model_is_refused() {
    let cases: [(u32, Prepare, &str, &'static str); 4] = [
        (
            3,
            |b| {
                b.set(PWR + pwr::WUCR1, 1);
                b.mcu.drive(b.pa0, Drive::High);
                b.after(Time::from_us(5)).set(EXTI_RPR1, 1).set(ISER, 0);
            },
            "PWR",
            "Stop 3 mode with a flag of PWR_WUSR set, which the chip leaves at once",
        ),
        (
            0,
            |b| {
                b.range(3);
            },
            "PWR",
            "Stop 0 or Stop 1 mode in voltage range 1 to 3, as RM0456 rev 7 sections 10.5.2 and \
             10.7.6 disagree on the range after it",
        ),
        (
            2,
            |b| {
                b.set(PWR + pwr::VOSR, 0b01 << 16);
            },
            "PWR",
            "Stop mode while the voltage or the regulator still changes",
        ),
        (
            0,
            |b| {
                b.set(PWR + pwr::CR3, REGSEL);
            },
            "PWR",
            "Stop mode while the voltage or the regulator still changes",
        ),
    ];
    for (lpms, prepare, peripheral, what) in cases {
        let mut b = bench();
        prepare(&mut b);
        assert_eq!(b.sleep(lpms), refusal_of(peripheral, what));
    }
}

/// A peripheral that may be at work in Stop mode, or keeps the chip out of it,
/// refuses it.
///
/// RM0456 rev 7 sections 10.7.2 and 75.12.2, and tables 102 and 625.
#[test]
fn a_peripheral_at_work_refuses_stop_mode() {
    let cases: [(u32, Prepare, &str, &'static str); 4] = [
        (
            0,
            |b| {
                b.modify(RCC + APB2ENR, 0, USART1EN);
                // UE and TE, at 9600 baud, and a byte to send.
                b.set(USART1 + 0x0C, 417).set(USART1, 1 << 3 | 1).set(USART1 + 0x28, 0x55);
            },
            "PWR",
            "Stop mode with a U(S)ART, an SPI, an I2C or a DMA at work, which may ask for its \
             clock there",
        ),
        (
            0,
            |b| {
                b.set(ISER, 0).set(EXTI_SWIER1, 1);
                assert_eq!(b.read(EXTI_RPR1), 1);
            },
            "EXTI",
            "Stop, Standby or Shutdown mode with a bit of EXTI_RPR1 or EXTI_FPR1 set, which aborts \
             the entry",
        ),
        (
            0,
            |b| {
                b.set(IWDG, 0xCCCC).set(IWDG, 0x5555).set(IWDG + 0x08, 0x800);
            },
            "IWDG",
            "Stop, Standby or Shutdown mode while IWDG_SR shows an update under way",
        ),
        (
            0,
            |b| {
                b.set(DBGMCU_CR, 1 << 1);
            },
            "DBGMCU",
            "Stop mode with DBG_CR's DBG_STOP set, which keeps HCLK running",
        ),
    ];
    for (lpms, prepare, peripheral, what) in cases {
        let mut b = bench();
        prepare(&mut b);
        assert_eq!(b.sleep(lpms), refusal_of(peripheral, what));
    }
}

/// HSIKERON and MSIKERON "must be configured at 0 before entering Stop 3 mode".
///
/// RM0456 rev 7 section 11.8.1.
#[test]
fn an_oscillator_kept_on_is_refused_in_stop_3() {
    let what = "Stop 3 mode with HSIKERON or MSIKERON set, which RM0456 rev 7 section 11.8.1 wants \
                clear";
    for keron in [1 << 9, 1 << 1] {
        assert_eq!(bench().modify(RCC + rcc::CR, 0, keron).sleep(3), refusal(what));
        bench().modify(RCC + rcc::CR, 0, keron).stop(0).press();
    }
}

/// The fault of a write to a peripheral whose kernel clock is off.
const OFF: &str = "a write to a peripheral whose kernel clock is off since Stop mode";

/// A USART that is idle on the HSI16 over Stop mode sends after it at the same
/// baud rate, once the HSI16 is ready: by STOPKERWUCK or STOPWUCK, or when the
/// firmware switches it on.
///
/// RM0456 rev 7 section 66.8.1, UESM clear: "the USART cannot request its
/// kernel clock and is not functional in low-power mode". Section 11.8.6 has
/// STOPKERWUCK and STOPWUCK. BRR is 1667, so 104.19 µs per bit.
#[test]
fn a_usart_on_the_hsi16_sends_after_stop_mode_once_that_is_ready() {
    for (stopwuck, cr2) in
        [(STOPWUCK, 0), (STOPKERWUCK, FLASHFWU | SRAM4FWU), (STOPKERWUCK, 0), (0, 0)]
    {
        let mut b = bench();
        b.modify(RCC + rcc::CR, 0, HSION).after(Time::from_us(10));
        b.set(RCC + rcc::CFGR1, stopwuck).set(RCC + rcc::CCIPR1, 0b10);
        b.set(PWR + pwr::CR2, cr2).modify(RCC + APB2ENR, 0, USART1EN);
        b.modify(GPIOA + 0x24, 0xF << 4, 7 << 4).modify(GPIOA, 0b11 << 18, 0b10 << 18);
        b.set(USART1 + 0x0C, 1667).set(USART1, 1 << 3 | 1).after(Time::from_ms(2));
        let start = b.mcu.sim.now();
        b.stop(0).press();
        if stopwuck == 0 {
            assert_eq!(b.mcu.write(USART1 + 0x28, Size::Word, 0x55), refusal_of("USART1", OFF));
            // The firmware reads it at any time.
            assert_eq!(b.read(USART1 + 0x0C), 1667);
            b.modify(RCC + rcc::CR, 0, HSION).after(Time::from_us(10));
        }
        b.set(USART1 + 0x28, 0x55).after(Time::from_ms(2));
        let history = b.mcu.nets().history(b.mcu.pad("PA9").unwrap());
        let edges: Vec<_> = history.iter().map(|&(at, _)| at).filter(|&at| at > start).collect();
        assert_eq!(edges.len(), 10, "{stopwuck:#x}");
        // The start bit begins at the write, between two edges of the HSI16.
        for pair in edges[1..].windows(2) {
            assert_eq!(pair[1] - pair[0], Time::from_ps(1667 * 62_500), "{stopwuck:#x}");
        }
    }
}

/// LPUART1 that was idle on MSIK over Stop mode sends after it at the range
/// that MSIK wakes in, and does not if MSIK stays off.
///
/// RM0456 rev 7 section 11.8.1: MSIK is on "when STOPWUCK = 0 or STOPKERWUCK =
/// 0 when exiting Stop modes", and section 11.6: a range "above 24 MHz" is "the
/// 24 MHz range". LPUART_BRR is 256 times 417.
#[test]
fn lpuart1_on_msik_sends_after_stop_mode() {
    let off = STOPWUCK | STOPKERWUCK;
    for (stop_wake_up, msik, mhz) in [(0, 4, Some(4)), (0, 0, Some(24)), (off, 4, None)] {
        let mut b = bench();
        // Stop 2 allows voltage range 1, which 48 MHz needs. LPUART1SEL at MSIK
        // (section 11.8.48), and PA2 as LPUART1_TX (AF8).
        b.range(1).ranges(4, msik).set(RCC + rcc::CFGR1, stop_wake_up);
        b.set(RCC + rcc::CCIPR3, 0b100).modify(RCC + APB3ENR, 0, 1 << 6);
        b.modify(GPIOA + 0x20, 0xF << 8, 8 << 8).modify(GPIOA, 0b11 << 4, 0b10 << 4);
        b.set(LPUART1 + 0x0C, 417 << 8).set(LPUART1, 1 << 3 | 1).after(Time::from_ms(2));
        let start = b.mcu.sim.now();
        b.stop(2).press();
        let Some(mhz) = mhz else {
            assert_eq!(b.mcu.write(LPUART1 + 0x28, Size::Word, 0), refusal_of("LPUART1", OFF));
            continue;
        };
        b.set(LPUART1 + 0x28, 0x55).after(Time::from_ms(2));
        let history = b.mcu.nets().history(b.mcu.pad("PA2").unwrap());
        let edges: Vec<_> = history.iter().map(|&(at, _)| at).filter(|&at| at > start).collect();
        assert_eq!(edges.len(), 10);
        // The start bit begins at the write, between two edges of MSIK.
        for pair in edges[1..].windows(2) {
            assert_eq!(pair[1] - pair[0], Time::from_ps(417_000_000 / mhz), "at {mhz} MHz");
        }
    }
}

/// An SPI and an I2C on MSIK do not keep the chip out of Stop mode, and take no
/// writes after it while MSIK is off.
///
/// RM0456 rev 7 sections 11.8.1 and 11.8.46.
#[test]
fn an_spi_or_an_i2c_without_its_kernel_clock_refuses_writes() {
    // SPI1SEL and I2C1SEL, and the registers SPI_CFG1 and I2C_TIMINGR.
    let cases = [
        ("SPI1", 0b11 << 20, APB2ENR, 1 << 12, 0x4001_3008),
        ("I2C1", 0b11 << 10, APB1ENR1, 1 << 21, 0x4000_5410),
    ];
    for (name, ccipr1, enr, bit, register) in cases {
        let mut b = bench();
        b.set(RCC + rcc::CFGR1, STOPWUCK | STOPKERWUCK).set(RCC + rcc::CCIPR1, ccipr1);
        b.modify(RCC + enr, 0, bit).stop(0).press();
        let value = b.read(register);
        assert_eq!(b.mcu.write(register, Size::Word, value), refusal_of(name, OFF));
        b.modify(RCC + rcc::CR, 0, MSIKON).after(Time::from_us(50)).set(register, value);
    }
}

/// The interrupt of the LSI or the LSE getting ready does not wake the chip.
/// It is there once the chip has woken.
///
/// RM0456 rev 7 table 118. The LSI's start-up takes 230 µs (DS14216 rev 5 table
/// 86).
#[test]
fn a_clock_getting_ready_in_stop_mode_leaves_the_chip_asleep() {
    for (flag, on) in [(1, 1 << 26), (2, 1)] {
        let mut b = bench();
        crystal_place(&mut b.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
        b.set(PWR + pwr::DBPR, 1).set(RCC + rcc::CIER, flag).modify(ISER, 0, RCC_IRQ);
        b.set(RCC + rcc::BDCR, on).stop(0).after(Time::from_ms(5));
        assert!(b.stopped(), "flag {flag}");
        b.press();
        assert_eq!(b.read(RCC + rcc::CIFR), flag);
        assert!(b.mcu.chip.io.interrupts(b.mcu.cycles()).low() & u64::from(RCC_IRQ) != 0);
    }
}

/// An LPTIM, by its base, its number, its interrupt from 64 on, and the enable
/// register and bit of RCC: RM0456 rev 7 tables 6 and 186, and sections 11.8.34
/// and 11.8.36.
const LPTIMS: [(u32, u32, u32, u32, u32); 4] = [
    (0x4600_4400, 1, 67 - 64, APB3ENR, 1 << 11),
    (0x4000_9400, 2, 68 - 64, APB1ENR2, 1 << 5),
    (0x4600_4800, 3, 98 - 64, APB3ENR, 1 << 12),
    (0x4600_4C00, 4, 110 - 64, APB3ENR, 1 << 13),
];

/// The bench with the LSI on, every LPTIM's kernel clock the LSI, and the LPTIM
/// of [`LPTIMS`] at `index` enabled. LPTIM_ARR has 319, which is 10 ms, and the
/// interrupt of its match is enabled.
fn lptim_bench(index: usize) -> Bench {
    let (base, _, _, enr, bit) = LPTIMS[index];
    let mut b = bench();
    b.set(PWR + pwr::DBPR, 1).modify(RCC + rcc::BDCR, 0, 1 << 26).after(Time::from_ms(1));
    b.set(RCC + rcc::CCIPR1, 0b01 << 18).set(RCC + rcc::CCIPR3, 0b01 << 10 | 0b01 << 8);
    b.modify(RCC + enr, 0, bit).set(ISER, 0).set(RCC + rcc::SRDAMR, bit & 0b111 << 11);
    b.set(base + 0x10, 1).set(base + 0x18, 319).set(base + 0x08, 1 << 1);
    b.after(Time::from_ms(1));
    b
}

/// An LPTIM on the LSI counts on in Stop mode, and its interrupt wakes the
/// chip: LPTIM1, LPTIM3 and LPTIM4 down to Stop 2, and LPTIM2 down to Stop 1.
///
/// RM0456 rev 7 table 614, and table 100, note 18: "LPTIM is functional and
/// autonomous in Stop mode, and generates a wake-up interrupt on events."
#[test]
fn an_lptim_on_the_lsi_wakes_the_chip() {
    for (index, (base, number, line, ..)) in LPTIMS.into_iter().enumerate() {
        for lpms in 0..=if number == 2 { 1 } else { 2 } {
            let mut b = lptim_bench(index);
            b.set(ISER2 + line / 32 * (ISER3 - ISER2), 1 << (line % 32));
            // CNTSTRT.
            b.set(base + 0x10, 1 << 2 | 1);
            let start = b.mcu.sim.now();
            b.stop(lpms).after(Time::from_ms(9));
            assert!(b.stopped(), "LPTIM{number}");
            b.after(Time::from_ms(2));
            assert!(!b.stopped(), "LPTIM{number} in Stop {lpms}");
            let slept = b.went(Level::Low) - start;
            // Three edges until it starts, and 320 of 32 kHz.
            assert!(Time::from_us(10_050) < slept && slept < Time::from_us(10_160), "{slept:?}");
            assert_eq!(b.read(base) & 0b10, 0b10);
        }
    }
}

/// An LPTIM's output goes on in Stop mode, and its count is right after it.
///
/// RM0456 rev 7 table 614.
#[test]
fn an_lptim_on_the_lsi_gives_pwm_in_stop_mode() {
    let mut b = lptim_bench(0);
    let base = LPTIMS[0].0;
    // PB3 as LPTIM1_CH1 (AF2), high from 160 counts on: 5 ms of 10 ms.
    b.modify(RCC + AHB2ENR1, 0, 0b10);
    b.modify(GPIOA + 0x400, 0b11 << 6, 0b10 << 6).set(GPIOA + 0x420, 2 << 12);
    b.set(base + 0x08, 0).after(Time::from_ms(1));
    b.set(base + 0x14, 159).set(base + 0x2C, 1 << 1).after(Time::from_ms(1));
    b.set(ISER, EXTI0_IRQ).set(base + 0x10, 1 << 2 | 1).stop(2).after(Time::from_ms(42));
    let net = b.mcu.pad("PB3").unwrap();
    let edges: Vec<_> = b.mcu.nets().history(net).iter().map(|&(time, _)| time).collect();
    for pair in edges[edges.len() - 7..].windows(2) {
        let us = (pair[1] - pair[0]).as_ps() / 1_000_000;
        assert!((4_998..=5_002).contains(&us), "{us} µs");
    }
    assert!(b.stopped());
    // 43.1 ms after the start are 1379 edges, of which three start the counter,
    // modulo 320.
    b.press();
    let count = b.read(base + 0x1C);
    assert!((95..=97).contains(&count), "{count}");
}

/// An LPTIM clocked by Input1 counts its edges in Stop mode without any
/// oscillator, and its interrupt wakes the chip.
///
/// RM0456 rev 7 section 58.4.4: "pulse counter function when all the embedded
/// oscillators are turned off after entering a low-power mode".
#[test]
fn an_lptim_counts_the_edges_of_input1_in_stop_mode() {
    let mut b = bench();
    let (base, _, line, enr, bit) = LPTIMS[0];
    // PB5 as LPTIM1_IN1 (AF1).
    b.modify(RCC + AHB2ENR1, 0, 0b10);
    b.modify(GPIOA + 0x400, 0b11 << 10, 0b10 << 10).set(GPIOA + 0x420, 1 << 20);
    let part = b.mcu.sim.component_add("counted", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad("PB5").unwrap();
    let in1 = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(in1, Drive::Low);
    let pulses = |b: &mut Bench, count| {
        for _ in 0..count {
            b.mcu.drive(in1, Drive::High);
            b.after(Time::from_us(50));
            b.mcu.drive(in1, Drive::Low);
            b.after(Time::from_us(50));
        }
    };
    b.modify(RCC + enr, 0, bit).set(RCC + rcc::SRDAMR, bit);
    // CKSEL, ENABLE, LPTIM_ARR, ARRMIE and CNTSTRT.
    b.set(base + 0x0C, 1).set(base + 0x10, 1).set(base + 0x18, 9).set(base + 0x08, 1 << 1);
    b.set(base + 0x10, 1 << 2 | 1);
    // The first five edges are lost.
    pulses(&mut b, 5);
    b.set(ISER2, 1 << line).stop(2);
    pulses(&mut b, 9);
    assert!(b.stopped());
    pulses(&mut b, 1);
    assert!(!b.stopped());
    assert_eq!(b.read(base) & 0b10, 0b10);
}

/// An LPTIM that is enabled refuses the Stop modes in which it has no function,
/// a kernel clock that stops there, and an interrupt that would not wake the
/// chip.
///
/// RM0456 rev 7 tables 100 and 614 and section 11.8.45.
#[test]
fn an_lptim_refuses_a_stop_mode_it_does_not_run_in() {
    let deep = "a Stop mode in which the LPTIM has no function with LPTIM_CR's ENABLE set: Stop \
                3, and for LPTIM2 Stop 2";
    for (index, lpms) in [(0, 3), (1, 2), (1, 3), (2, 3), (3, 3)] {
        let name = ["LPTIM1", "LPTIM2", "LPTIM3", "LPTIM4"][index];
        assert_eq!(lptim_bench(index).sleep(lpms), refusal_of(name, deep));
    }
    let asleep = "Stop mode with an interrupt or a DMA request of an LPTIM on and its LPTIMxAMEN in \
                  RCC_SRDAMR clear, so that it does nothing there";
    for (index, name) in [(0, "LPTIM1"), (2, "LPTIM3"), (3, "LPTIM4")] {
        let mut b = lptim_bench(index);
        b.set(RCC + rcc::SRDAMR, 0b111 << 11 & !LPTIMS[index].4);
        assert_eq!(b.sleep(0), refusal_of(name, asleep));
    }
    // Without an interrupt, it need not wake the chip.
    let mut b = lptim_bench(0);
    b.set(RCC + rcc::SRDAMR, 0).set(LPTIMS[0].0 + 0x08, 0).after(Time::from_ms(1)).stop(2);

    // PCLK1 and MSIK, as after a reset.
    let clock = "Stop mode with an LPTIM enabled on another clock than the LSI, the LSE and \
                 Input1, for which it may ask there";
    for (index, name) in [(1, "LPTIM2"), (0, "LPTIM1")] {
        let (base, _, _, enr, bit) = LPTIMS[index];
        let mut b = bench();
        b.modify(RCC + enr, 0, bit).set(base + 0x10, 1);
        assert_eq!(b.sleep(0), refusal_of(name, clock));
    }
}

/// A flash operation that has yet to end delays the entry, which the model
/// refuses.
///
/// RM0456 rev 7 section 10.7.6: "If the flash memory programming is ongoing,
/// the Stop 0 mode entry is delayed until the memory access is finished."
#[test]
fn stop_mode_during_a_flash_operation_is_refused() {
    let mut b = bench();
    // The keys, and PER, BKER and STRT for page 0 of bank 2, as the firmware is
    // in bank 1 (section 7.9.9).
    b.set(0x4002_2008, 0x4567_0123).set(0x4002_2008, 0xCDEF_89AB);
    b.set(0x4002_2028, 1 << 1 | 1 << 11).set(0x4002_2028, 1 << 16 | 1 << 11 | 1 << 1);
    let what = "a low-power mode while FLASH_NSSR's BSY is set";
    assert_eq!(b.sleep(0), refusal_of("FLASH", what));
}

/// The bit of PWR_S3WU, vector 77 of table 186, in NVIC_ISER2 and NVIC_ISPR2.
const S3WU_IRQ: u32 = 1 << (77 - 64);

/// The chip of [`running`], with PA0 enabled as WKUP1 and PWR_S3WU in the NVIC,
/// and without an interrupt of EXTI.
fn stop_3_bench(param: Param) -> Bench {
    let mut b = running(FIRMWARE, param);
    b.set(ISER, 0).set(PWR + pwr::WUCR1, 1).set(ISER2, S3WU_IRQ);
    b.set(PWR + pwr::CR3, FSTEN);
    b
}

/// A flag of PWR_WUSR wakes the chip from Stop 3 through PWR_S3WU, in the time
/// that the datasheet gives.
///
/// DS14216 rev 5 tables 74 and 75: "Wake-up in FLASH", typical and at most, for
/// MSI at 24 MHz, HSI at 16 MHz and MSI at 1 MHz with FSTEN set, and MSI at 24
/// MHz with it clear. A few cycles and the firmware come on top.
#[test]
fn a_wake_up_pin_ends_stop_3_in_the_time_the_datasheet_gives() {
    for (smps, times) in [
        (0, [[28.5, 37.0], [28.0, 36.0], [68.5, 91.0], [68.0, 130.0]]),
        (REGSEL, [[32.5, 37.0], [32.0, 36.0], [72.5, 94.0], [130.0, 160.0]]),
    ] {
        let clocks =
            [(0, 1, 24.0, FSTEN), (STOPWUCK, 4, 16.0, FSTEN), (0, 7, 1.0, FSTEN), (0, 1, 24.0, 0)];
        for ((stopwuck, range, mhz, fsten), times) in clocks.into_iter().zip(times) {
            for (param, us) in [Param::Typical, Param::Maximum].into_iter().zip(times) {
                let mut b = stop_3_bench(param);
                b.set(PWR + pwr::CR3, smps | fsten).after(Time::from_us(30));
                b.ranges(range, 4).set(RCC + rcc::CFGR1, stopwuck);
                b.stop(3);
                b.mcu.drive(b.pa0, Drive::High);
                let pressed = b.mcu.sim.now();
                b.after(Time::from_ms(1));
                // PA5 is low from when the pins leave analog mode, right before
                // the firmware runs.
                let took = (b.went(Level::Low) - pressed).as_ps() as f64 / 1e6;
                let cycles = (took - us) * mhz;
                assert!((0.0..5.0).contains(&cycles), "{took} µs at {mhz} MHz, and not {us} µs");
            }
        }
    }
}

/// The pins float in Stop 3, but for the pulls of PWR while APC is set, and are
/// as they were after it.
///
/// RM0456 rev 7 section 10.7.9 and figure 35. PA13 is a debug pin, whose pull
/// of the reset goes too.
#[test]
fn the_pins_float_in_stop_3_but_for_the_pulls_of_pwr() {
    for (apc, pulled) in [(0, Level::Floating), (APC, Level::High)] {
        let mut b = stop_3_bench(Param::Typical);
        b.mcu.sim.allow(FindingKind::FloatingInput);
        // PA1 an output that is high, and PA2 an input with a pull-down.
        b.modify(GPIOA, 0b1111 << 2, 0b01 << 2).set(GPIOA + 0x18, 1 << 1);
        b.modify(GPIOA + 0x0C, 0, 0b10 << 4);
        b.set(PWR + pwr::PUCRA, 1 << 3).set(PWR + pwr::APCR, apc);
        let pins = ["PA1", "PA2", "PA3", "PA13"];
        b.stop(3);
        assert_eq!(b.level("PA5"), Level::Floating);
        let off = [Level::Floating, Level::Floating, pulled, Level::Floating];
        assert_eq!(pins.map(|pin| b.level(pin)), off);
        b.press();
        let on = [Level::High, Level::Low, pulled, Level::High];
        assert_eq!(pins.map(|pin| b.level(pin)), on);
        assert_eq!(b.read(GPIOA + 0x10) & 0b110, 0b010);
    }
}

/// An EXTI line does not wake the chip from Stop 3, nor sees its pin there.
///
/// RM0456 rev 7 section 10.7.9: "Wake-up from Stop 3 mode is no longer possible
/// using EXTI interrupt handler".
#[test]
fn exti_does_not_wake_the_chip_from_stop_3() {
    let mut b = bench();
    // WKUP1 on PB2, and EXTI's line 0 on PA0.
    let part = b.mcu.sim.component_add("button", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad("PB2").unwrap();
    let pb2 = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(pb2, Drive::Low);
    b.set(PWR + pwr::WUCR3, 1).set(PWR + pwr::WUCR1, 1).set(ISER2, S3WU_IRQ).stop(3);
    b.mcu.drive(b.pa0, Drive::High);
    b.after(Time::from_ms(1));
    assert!(b.stopped());
    b.mcu.drive(pb2, Drive::High);
    b.after(Time::from_ms(1));
    assert!(!b.stopped());
    assert_eq!(b.read(EXTI_RPR1), 0);
    // It sees the pin again.
    b.mcu.drive(b.pa0, Drive::Low);
    b.after(Time::from_us(5));
    b.mcu.drive(b.pa0, Drive::High);
    b.after(Time::from_us(5));
    assert_eq!(b.read(EXTI_RPR1), 1);
}

/// PWR requests PWR_S3WU for a flag only while LPMS selects Stop 3 mode.
///
/// RM0456 rev 7 table 110.
#[test]
fn pwr_s3wu_is_requested_in_stop_3_mode_only() {
    // WFI returns at once with the interrupt pending, whatever the mode.
    for (lpms, pending) in [(2, 0), (3, S3WU_IRQ)] {
        let mut b = stop_3_bench(Param::Typical);
        b.mcu.drive(b.pa0, Drive::High);
        b.after(Time::from_us(5));
        assert_eq!(b.read(PWR + pwr::WUSR), 1);
        b.modify(PWR + pwr::CR1, LPMS, lpms).after(Time::from_us(5));
        b.set(EXTI_RPR1, 1).set(GO, 1).after(Time::from_us(100));
        assert_eq!((b.read(ISPR2), b.stopped()), (pending, pending == 0));
    }

    let mut b = stop_3_bench(Param::Typical);
    b.set(EXTI, 0).stop(2);
    b.mcu.drive(b.pa0, Drive::High);
    b.after(Time::from_ms(1));
    assert!(b.stopped());
}

/// Stop 3 keeps SRAM1 and SRAM4, and the pages of SRAM2 that RRSB1 and RRSB2
/// select.
///
/// RM0456 rev 7 sections 10.7.9, 10.10.1 and 10.10.2.
#[test]
fn stop_3_keeps_the_pages_of_sram2_that_rrsb_selects() {
    let words = [0x2002_FFFC, 0x2800_0000, 0x2003_0000, 0x2003_1FFC, 0x2003_2000, 0x2003_FFFC];
    for (rrsb, page_1, page_2) in [(0, 0, 0), (1 << 5, 7, 0), (1 << 6, 0, 7), (0b11 << 5, 7, 7)] {
        let mut b = stop_3_bench(Param::Typical);
        words.iter().for_each(|&addr| _ = b.set(addr, 7));
        b.set(PWR + pwr::CR1, rrsb).stop(3).press();
        let kept = words.map(|addr| b.read(addr));
        assert_eq!(kept, [7, 7, page_1, page_1, page_2, page_2], "RRSB {rrsb:#x}");
    }
}

/// PWR_CR2 switches off the pages of SRAM1 and SRAM2, and SRAM4, in every Stop
/// mode, but for SRAM2 in Stop 3.
///
/// RM0456 rev 7 section 10.10.2 and its note: "The SRAM2 page 2 retention in
/// Stop 3 is controlled by RRSB2 bit in PWR_CR1".
#[test]
fn pwr_cr2_switches_the_srams_off_in_stop_mode() {
    // The ends of the pages, by their bit of PWR_CR2.
    let pages = [
        (0, [0x2000_0100, 0x2000_FFFC]),
        (1, [0x2001_0000, 0x2001_FFFC]),
        (2, [0x2002_0000, 0x2002_FFFC]),
        (4, [0x2003_0000, 0x2003_1FFC]),
        (5, [0x2003_2000, 0x2003_FFFC]),
        (6, [0x2800_0000, 0x2800_3FFC]),
    ];
    for lpms in 0..=3 {
        for (off, _) in pages {
            let mut b = stop_3_bench(Param::Typical);
            // From Stop 0 to Stop 2 EXTI wakes the chip, and PWR from Stop 3.
            b.set(ISER, EXTI0_IRQ);
            pages.iter().flat_map(|(_, words)| words).for_each(|&addr| _ = b.set(addr, 7));
            b.set(PWR + pwr::CR1, RRSB).set(PWR + pwr::CR2, 1 << off);
            b.stop(lpms).press();
            assert_eq!(b.read(PWR + pwr::CR2), 1 << off);
            for (bit, words) in pages {
                let is_kept = bit != off || lpms == 3 && matches!(bit, 4 | 5);
                let expected = if is_kept { 7 } else { 0 };
                let read = words.map(|addr| b.read(addr));
                assert_eq!(read, [expected; 2], "SRAM {bit} in Stop {lpms} with {off} off");
            }
        }
    }
}

/// RM0456 rev 7 section 10.10.2: with PRAMPDS the "FMAC, FDCAN, and
/// USB/OTG_FS/OTG_HS SRAM content" is "lost in Stop modes".
#[test]
fn prampds_has_the_fmac_lose_its_memory_in_stop_mode() {
    for (cr2, expected) in [(0, 0x0300), (1 << 11, 0)] {
        let mut b = stop_3_bench(Param::Typical);
        b.mcu.sim.allow(FindingKind::UnwrittenMemory);
        b.modify(RCC + AHB1ENR, 0, FMACEN).set(ISER, EXTI0_IRQ);
        // Two coefficients of a half.
        b.set(FMAC + fmac::X1BUFCFG, 2 << 8 | 2).set(FMAC + fmac::X2BUFCFG, 2 << 8);
        b.set(FMAC + fmac::YBUFCFG, 1 << 8 | 4).set(FMAC + fmac::PARAM, 0x8200_0002);
        b.set(FMAC + fmac::WDATA, 0x4000).set(FMAC + fmac::WDATA, 0x4000);
        b.set(PWR + pwr::CR2, cr2).stop(1).press();
        b.set(FMAC + fmac::PARAM, 0x8800_0002);
        b.set(FMAC + fmac::WDATA, 0x0200)
            .set(FMAC + fmac::WDATA, 0x0400)
            .run(Time::from_us(10))
            .unwrap();
        assert_eq!(b.read(FMAC + fmac::RDATA), expected);
    }
}

/// The same with PKARAMPDS: "PKA SRAM content lost in Stop modes". The PKA has
/// a word of it as not known.
#[test]
fn pkarampds_has_the_pka_lose_its_ram_in_stop_mode() {
    const PKA_RAM: u32 = 0x420C_2400;
    for (cr2, is_kept) in [(0, true), (1 << 11, true), (1 << 12, false)] {
        let mut b = stop_3_bench(Param::Typical);
        b.modify(RCC + rcc::AHB2ENR1, 0, 1 << 19).set(ISER, EXTI0_IRQ);
        b.after(Time::from_ms(1)).set(PKA_RAM, 5);
        b.set(PWR + pwr::CR2, cr2).stop(1).press();
        let read = b.mcu.read(PKA_RAM, Size::Word);
        assert_eq!(read.is_ok(), is_kept, "{cr2:#x}");
        b.set(PKA_RAM, 6);
        assert_eq!(b.read(PKA_RAM), 6);
    }
}

/// A reset of the PKA after that clears the RAM: "PKA_RAM is cleared
/// automatically" (RM0456 rev 7 section 53.3.3).
#[test]
fn a_reset_clears_the_ram_that_the_pka_lost_in_stop_mode() {
    let mut b = stop_3_bench(Param::Typical);
    b.modify(RCC + rcc::AHB2ENR1, 0, 1 << 19).set(ISER, EXTI0_IRQ);
    b.set(PWR + pwr::CR2, 1 << 12).stop(1).press();
    // RCC_AHB2RSTR1's PKARST.
    b.set(RCC + 0x64, 1 << 19).set(RCC + 0x64, 0).after(Time::from_ms(1));
    assert_eq!(b.read(0x420C_2400), 0);
}

/// TIM3's count as the FDCAN's timestamp takes its kernel clock, the HSE, which
/// is off after Stop mode.
#[test]
fn the_fdcan_reads_no_timestamp_of_tim3_without_its_kernel_clock() {
    let mut b = stop_3_bench(Param::Typical);
    fdcan_clock(&mut b);
    // INIT and CCE in FDCAN_CCCR, and TSS in FDCAN_TSCC.
    b.set(FDCAN1 + 0x18, 0b1).set(FDCAN1 + 0x18, 0b11).set(FDCAN1 + 0x20, 0b10);
    b.set(ISER, EXTI0_IRQ).stop(1).press();
    let read = b.mcu.read(FDCAN1 + 0x24, Size::Word);
    let what = "reading FDCAN_TSCV with the kernel clock of the FDCAN off";
    assert_eq!(read, refusal_of("FDCAN1", what));
}

/// The same for the message RAM of the FDCAN, which it keeps otherwise. The
/// HSE, its kernel clock, is off after Stop mode, until the firmware starts it.
#[test]
fn prampds_has_the_fdcan_lose_its_message_ram_in_stop_mode() {
    for (cr2, expected) in [(0, 0x1234_5678), (1 << 11, 0)] {
        let mut b = stop_3_bench(Param::Typical);
        b.mcu.sim.allow(FindingKind::UnwrittenMemory);
        fdcan_clock(&mut b);
        b.set(ISER, EXTI0_IRQ).set(FDCAN1_RAM, 0x1234_5678);
        b.set(PWR + pwr::CR2, cr2).stop(1).press();
        assert_eq!(b.read(FDCAN1_RAM), expected);
        let what = "a write to a peripheral whose kernel clock is off since Stop mode";
        let write = b.mcu.write(FDCAN1_RAM, Size::Word, 1);
        assert_eq!(write, refusal_of("FDCAN1", what));
        b.modify(RCC + rcc::CR, 0, HSEON).after(Time::from_ms(2)).set(FDCAN1_RAM, 1);
        assert_eq!(b.read(FDCAN1_RAM), 1);
    }
    let mut b = stop_3_bench(Param::Typical);
    // No pin has its RX.
    b.mcu.sim.allow(FindingKind::FloatingInput);
    fdcan_clock(&mut b);
    // FDCAN_CCCR, whose INIT takes it off the bus.
    b.set(FDCAN1 + 0x18, 0);
    assert_eq!(b.sleep(1), refusal_of("FDCAN1", "Stop mode with INIT in FDCAN_CCCR clear"));
}

/// Clock FDCAN1 from a crystal of 4 MHz on the HSE.
fn fdcan_clock(b: &mut Bench) {
    crystal_place(&mut b.mcu, ["PH0", "PH1"], 4_000_000, Time::from_ms(1));
    b.modify(RCC + AHB2ENR1, 0, 1 << 7).modify(RCC + rcc::CR, 0, HSEON);
    b.after(Time::from_ms(2)).set(RCC + APB1ENR2, FDCAN1EN);
}

#[test]
fn stop_mode_while_the_fmac_calculates_is_refused() {
    let mut b = stop_3_bench(Param::Typical);
    b.mcu.sim.allow(FindingKind::UnwrittenMemory);
    b.modify(RCC + AHB1ENR, 0, FMACEN).set(FMAC + fmac::X1BUFCFG, 64 << 8 | 64);
    b.set(FMAC + fmac::X2BUFCFG, 127 << 8 | 128).set(FMAC + fmac::YBUFCFG, 64 << 8);
    b.set(FMAC + fmac::PARAM, 0x8900_3F40);
    (0..64).for_each(|_| _ = b.set(FMAC + fmac::WDATA, 0));
    let what = "Stop mode while the FMAC calculates";
    assert_eq!(b.sleep(1), refusal_of("FMAC", what));
}

/// The chip is in voltage range 4 after Stop 3, with STOPF set and the
/// registers as they were.
///
/// RM0456 rev 7 section 10.7.9: "All SRAMs and register contents are
/// preserved", and "the MCU is in Run mode, range 4".
#[test]
fn the_chip_wakes_from_stop_3_in_range_4() {
    let mut b = stop_3_bench(Param::Typical);
    b.range(1).ranges(1, 4).set(TIM2 + 0x2C, 1234).stop(3).press();
    assert_eq!(b.read(PWR + pwr::VOSR) & VOS, 0);
    assert_eq!(b.read(PWR + pwr::SR), STOPF);
    assert_eq!(b.read(TIM2 + 0x2C), 1234);
    assert_eq!(b.read(PWR + pwr::WUSR), 1);
    assert_khz(&mut b.mcu, 24_000);
}

/// The RTC wakes the chip from Stop 3 as the source of WKUP7, for which
/// RTCAPBAMEN does not matter. Without WKUP7, it would not.
///
/// RM0456 rev 7 tables 97 and 105.
#[test]
fn the_rtc_wakes_the_chip_from_stop_3_through_wkup7() {
    // Disabled, on a pin, and on the RTC.
    for (source, enabled) in [(0b11, 0), (0, 1 << 6), (0b11, 1 << 6)] {
        let mut b = bench();
        // Nothing drives WKUP7's pin.
        b.mcu.sim.allow(FindingKind::FloatingInput);
        b.wakeup_timer().set(ISER, 0).set(ISER2, S3WU_IRQ);
        // LPMS may select the mode before the event is enabled.
        b.set(PWR + pwr::CR1, 3);
        b.set(PWR + pwr::WUCR3, source << 12).set(PWR + pwr::WUCR1, enabled);
        b.set(GO, 1);
        if (source, enabled) != (0b11, 1 << 6) {
            let what = "Stop 3 mode with an interrupt of the RTC on and not as the source of \
                        WKUP7 (PWR_WUCR1 and PWR_WUCR3), so that it does not wake the chip";
            assert_eq!(b.run(Time::from_us(100)), refusal_of("RTC", what));
            continue;
        }
        b.after(Time::from_us(100));
        assert!(b.stopped());
        let since = b.mcu.sim.now();
        b.after(Time::from_ms(4));
        assert!(!b.stopped());
        let slept = b.went(Level::Low) - since;
        assert!(Time::from_us(2_200) < slept && slept < Time::from_us(2_700), "{slept:?}");
    }
}

/// A reset out of Stop 3 gives the pins back to the ports.
///
/// RM0456 rev 7 table 105.
#[test]
fn a_reset_ends_stop_3() {
    let mut b = stop_3_bench(Param::Typical);
    b.stop(3);
    assert_eq!(b.level("PA13"), Level::Floating);
    b.mcu.reset(Reset::External).unwrap();
    b.after(Time::from_us(30));
    assert_eq!(b.level("PA13"), Level::High);
}

/// A reset ends the request of PWR_S3WU with the flag and LPMS.
///
/// RM0456 rev 7 sections 10.10.1 and 10.10.18, and table 110.
#[test]
fn a_reset_ends_the_request_of_pwr_s3wu() {
    for (resets, pending) in [(false, S3WU_IRQ), (true, 0)] {
        let mut b = stop_3_bench(Param::Typical);
        b.set(PWR + pwr::CR1, 3);
        b.mcu.drive(b.pa0, Drive::High);
        b.after(Time::from_us(5));
        if resets {
            b.mcu.reset(Reset::External).unwrap();
            b.after(Time::from_us(30)).modify(RCC + AHB2ENR1, 0, 1);
        }
        b.set(GO, 1).after(Time::from_us(100));
        assert_eq!(b.read(ISPR2), pending);
    }
}

/// RM0456 rev 7 section 11.6: Stop mode stops every oscillator but the LSI and
/// the LSE. So it does the clocks for the timers and the LPTIMs to capture,
/// which come back with the wake-up.
#[test]
fn stop_mode_stops_the_clocks_to_capture() {
    let clock = |b: &Bench, name: &str| {
        let nets = b.mcu.nets();
        nets.wave(nets.find(name).unwrap()).clock().is_some()
    };
    let mut b = bench();
    b.set(PWR + pwr::DBPR, 1).modify(RCC + rcc::BDCR, 0, 1 << 26);
    // TIMICSEL.
    b.set(RCC + rcc::CCIPR1, 0b100 << 29).after(Time::from_ms(1));
    for name in ["RCC_MSIS", "RCC_MSI_1024", "RCC_LSI"] {
        assert!(clock(&b, name), "{name}");
    }
    b.stop(0);
    assert!(!clock(&b, "RCC_MSIS") && !clock(&b, "RCC_MSI_1024") && clock(&b, "RCC_LSI"));
    b.press();
    assert!(clock(&b, "RCC_MSIS") && clock(&b, "RCC_MSI_1024") && clock(&b, "RCC_LSI"));
}

fn undefined(peripheral: &str, what: &'static str) -> Fault {
    let Err(Fault::Component { component, .. }) = refusal_of::<()>(peripheral, what) else {
        unreachable!("it is one of a component")
    };
    let fault = PeripheralFault::Undefined { what };
    Fault::Component {
        component,
        fault: ComponentFault::Peripheral { peripheral: peripheral.into(), fault },
    }
}

mod adc1;
mod adc4;
mod adf;
mod comp;
mod crs;
mod dac;
mod dcmi;
mod dma;
mod i2c;
mod iwdg;
mod lpgpio;
mod mdf;
mod monitor;
mod nrst;
mod octospi;
mod opamp;
mod sai;
mod sdmmc;
mod serial;
mod spi;
mod u585;
mod u595;
mod u599;
