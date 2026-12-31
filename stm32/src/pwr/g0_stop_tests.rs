//! Stop 0 and Stop 1 mode tests, on a whole STM32G071 that goes into either
//! when the test tells it to, and is woken by a pin.
//!
//! The firmware is that of the STM32C031's tests, which cover what the two
//! chips share.

use microsim_arm::mcu::Standalone;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{Component, ComponentFault, Fault, FindingKind};
use microsim_loader::{EM_ARM, elf_parse};

use super::stop_testing::{DEEP, FIRMWARE, GO, ISER};
use super::*;
use crate::stm32g071::{Config, PART, Param, device};
use crate::testing::{WFE, WFI, crystal_place, patched};
use crate::{lptim, rtc, tamp};

const RTC: u32 = 0x4000_2800;
const TAMP: u32 = 0x4000_B000;
const PWR_CR1: u32 = 0x4000_7000;
const PWR_SR2: u32 = 0x4000_7014;
const RCC_CR: u32 = 0x4002_1000;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_PLLCFGR: u32 = 0x4002_100C;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_BDCR: u32 = 0x4002_105C;
const RCC_CSR: u32 = 0x4002_1060;
const FLASH_ACR: u32 = 0x4002_2000;
const EXTI_RTSR1: u32 = 0x4002_1800;
const EXTI_IMR1: u32 = 0x4002_1880;
const EXTI_EMR1: u32 = 0x4002_1884;
const GPIOA: u32 = 0x5000_0000;
const IWDG_KR: u32 = 0x4000_3000;
const I2C1: u32 = 0x4000_5400;
const LPTIM1: u32 = 0x4000_7C00;
const LPTIM2: u32 = 0x4000_9400;
const LPUART1: u32 = 0x4000_8000;

/// RCC_APBENR1's bits: LPUART1, I2C1, PWR and LPTIM1. RM0444 rev 6 section
/// 5.4.15.
const APB1: u32 = 1 << 20 | 1 << 21 | 1 << 28 | 1 << 31;
/// EXTI0_1, as a bit of NVIC_ISER. RM0444 rev 6 table 61.
const EXTI0_1_IRQ: u32 = 1 << 5;

/// The LPMS of each Stop mode. RM0444 rev 6 section 4.4.1.
const STOP_0: u32 = 0b000;
const STOP_1: u32 = 0b001;

/// The time in Stop 1 below which ES0418 rev 6 section 2.2.12 may strike.
const SHORTEST: Time = Time::from_us(400);

/// `peripheral` refusing something it does not model.
pub(super) fn refused(peripheral: &str, what: &'static str) -> Result<Stop, Fault> {
    Err(Fault::Component {
        component: Component { reference: "U1".into(), value: Some(PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: peripheral.into(),
            fault: PeripheralFault::Unmodelled { what },
        },
    })
}

struct Bench {
    mcu: Standalone,
    pa0: DriverId,
}

/// A G071 with the clocks of its peripherals on, PA0 driven low from outside
/// and under EXTI's line 0 for rising edges, and PA5 an output.
fn bench() -> Bench {
    bench_as(Config::new(device()))
}

/// [`bench`] with the chip that `config` describes.
fn bench_as(config: Config) -> Bench {
    running(FIRMWARE, config)
}

/// [`bench`] with firmware that sleeps with WFE in place of WFI, and with the
/// other `patches`.
fn with_wfe(patches: &[(u16, u16)]) -> Bench {
    let patches = [&[(WFI, WFE)], patches].concat();
    running(&patched(FIRMWARE, &patches), Config::new(device()))
}

fn running(elf: &[u8], config: Config) -> Bench {
    let config = config.params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let part = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(part, mcu.rails);
    let net = mcu.pad("PA0").unwrap();
    let pa0 = mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    mcu.drive(pa0, Drive::Low);
    let mut b = Bench { mcu, pa0 };
    b.set(RCC_IOPENR, 1).set(RCC_APBENR1, APB1);
    b.modify(GPIOA, 0b11 | 0b11 << 10, 0b01 << 10);
    b.modify(EXTI_IMR1, 0, 1).set(EXTI_RTSR1, 1).set(ISER, EXTI0_1_IRQ);
    b
}

/// [`bench`] with an 8 MHz HSE crystal, which is SYSCLK, and RCC_CR's HSIDIV
/// at `hsidiv`.
fn on_the_hse(hsidiv: u32) -> Bench {
    let mut b = bench();
    crystal_place(&mut b.mcu, ["PF0", "PF1"], 8_000_000, Time::from_us(100));
    b.modify(RCC_CR, 0, 1 << 16 | hsidiv << 11).set(RCC_CFGR, 0b001).after(Time::from_us(200));
    assert_eq!(b.mcu.chip.clock().hz(), 8_000_000);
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

    /// Have the firmware go into deep sleep, and run for 10 µs.
    fn sleep(&mut self) -> Result<Stop, Fault> {
        self.set(GO, 1).run(Time::from_us(10))
    }

    fn stop(&mut self) -> &mut Self {
        assert_eq!(self.sleep(), Ok(Stop::Deadline));
        assert!(self.stopped(), "nothing woke the chip");
        self
    }

    /// Raise PA0, and return when it rose.
    fn press(&mut self) -> Time {
        self.mcu.drive(self.pa0, Drive::High);
        self.mcu.sim.now()
    }

    /// Raise PA0, and run until the chip has woken.
    fn wake(&mut self) -> &mut Self {
        self.press();
        self.after(Time::from_us(15));
        assert!(!self.stopped());
        self
    }

    /// Whether PA5 is high: the firmware is in deep sleep.
    fn stopped(&self) -> bool {
        self.mcu.nets().level(self.mcu.pad("PA5").unwrap()) == Level::High
    }

    /// When PA5 last went to `level`.
    fn went(&self, level: Level) -> Time {
        let history = self.mcu.nets().history(self.mcu.pad("PA5").unwrap());
        history.iter().rev().find(|&&(_, to)| to == level).unwrap().0
    }
}

/// An edge on a pin under an EXTI line wakes the chip from either mode, in the
/// time that the datasheet gives.
///
/// RM0444 rev 6 tables 31 and 32. DS12232 rev 5 table 34, tWUSTOP0 and
/// tWUSTOP1, in range 1 or range 2 with HCLK at 16 MHz, up to "the execution
/// of the first user instruction".
#[test]
fn a_pin_wakes_the_chip_in_the_time_the_datasheet_gives() {
    for (lpms, fpd, typical, most) in [
        (STOP_0, 0, 2_000, 2_400),
        (STOP_0, FPD_STOP, 5_600, 6_000),
        (STOP_1, 0, 5_000, 7_500),
        (STOP_1, FPD_STOP, 9_000, 11_200),
    ] {
        for range in [VOS_RANGE_1, VOS_RANGE_2] {
            let mut b = bench();
            // Range 2 allows 16 MHz with one wait state: RM0444 rev 6 table
            // 13.
            b.modify(FLASH_ACR, 0, 1).set(PWR_CR1, range | fpd | lpms);
            b.after(Time::from_us(50)).stop().after(Time::from_ms(5));
            assert!(b.stopped());
            let pressed = b.press();
            b.after(Time::from_us(15));
            let took = b.went(Level::Low) - pressed;
            let limits = Time::from_ns(typical)..=Time::from_ns(most);
            assert!(limits.contains(&took), "{took:?}, LPMS {lpms}, FPD_STOP {fpd:#x}");
            assert_eq!(b.read(PWR_CR1) & VOS, range);
        }
    }
}

/// At a slower HCLK the chip takes longer to wake: 13 cycles of the wake-up
/// time are cycles of HCLK, and the rest is the time it takes at 16 MHz.
///
/// DS12232 rev 5 table 34 gives tWUSTOP0 and tWUSTOP1 for HCLK at 16 MHz
/// alone. A revision B STM32G071 on a NUCLEO-G071RB, from SRAM, took 33, 19,
/// 17 and 15.5 cycles to wake from Stop 0 at HCLK of 16, 8, 4 and 2 MHz, and
/// 69, 41, 27 and 20.5 from Stop 1. The firmware's few cycles to PA5 come on
/// top, and are longer at 2 MHz too.
#[test]
fn a_slower_hclk_wakes_the_chip_later() {
    let took = |lpms: u32, hsidiv: u32| {
        let mut b = bench();
        b.modify(RCC_CR, 0, hsidiv << 11).set(PWR_CR1, VOS_RANGE_1 | lpms);
        b.after(Time::from_us(50)).stop().after(Time::from_ms(5));
        let pressed = b.press();
        b.after(Time::from_us(40));
        b.went(Level::Low) - pressed
    };
    // 13 cycles at 2 MHz in place of 13 at 16 MHz: 6.5 µs less 0.8125 µs.
    // The firmware's cycles to PA5, at most 6, add 0.4375 µs each.
    let later = Time::from_ps(5_687_500);
    for lpms in [STOP_0, STOP_1] {
        let (fast, slow) = (took(lpms, 0), took(lpms, 0b011));
        let limits = fast + later..=fast + later + Time::from_ps(6 * 437_500);
        assert!(limits.contains(&slow), "{fast:?} and {slow:?}, LPMS {lpms}");
    }
}

/// tWUSTOP0 and tWUSTOP1 are parameters of the chip, one for each of FPD_STOP's
/// settings.
///
/// DS12232 rev 5 table 34, at most. EXTI's few cycles come on top.
#[test]
fn a_slow_chip_takes_the_longest_time_to_wake() {
    for (lpms, fpd, symbol, most) in [
        (STOP_0, 0, "tWUSTOP0(FPD_STOP=0)", 2_400),
        (STOP_0, FPD_STOP, "tWUSTOP0(FPD_STOP=1)", 6_000),
        (STOP_1, 0, "tWUSTOP1(FPD_STOP=0)", 7_500),
        (STOP_1, FPD_STOP, "tWUSTOP1(FPD_STOP=1)", 11_200),
    ] {
        let mut b = bench_as(Config::new(device()).param(symbol, Param::Maximum).unwrap());
        b.set(PWR_CR1, VOS_RANGE_1 | fpd | lpms).stop().after(Time::from_us(500));
        let pressed = b.press();
        b.after(Time::from_us(15));
        let took = b.went(Level::Low) - pressed;
        let limits = Time::from_ns(most)..=Time::from_ns(most + 400);
        assert!(limits.contains(&took), "{took:?} with {symbol}");
    }
}

/// The RTC's wakeup timer wakes the chip from either mode, through EXTI's
/// direct line 19, in the time that the datasheet gives.
///
/// RM0444 rev 6 section 4.3.10 and table 157. DS12232 rev 5 table 34, tWUSTOP0
/// and tWUSTOP1 with the flash memory powered down.
#[test]
fn the_rtc_wakes_the_chip() {
    for (lpms, typical, most) in [(STOP_0, 5_600, 6_000), (STOP_1, 9_000, 11_200)] {
        let mut b = bench();
        b.set(RCC_APBENR1, APB1 | 1 << 10).set(PWR_CR1, CR1_RESET | DBP | lpms);
        b.set(RCC_BDCR, 1 << 15 | 0b10 << 8).modify(ISER, 0, 1 << 2);
        let began = b.mcu.sim.now();
        for key in [rtc::KEY1, rtc::KEY2] {
            b.set(RTC + rtc::reg::WPR, key);
        }
        // The LSI's first edge takes WUTE, and WUTF rises 257.5 periods of
        // RTCCLK later: 8.05 ms after the LSI's start.
        b.set(RTC + rtc::reg::WUTR, 15).set(RTC + rtc::reg::CR, rtc::WUTE | rtc::WUTIE);
        b.stop().after(Time::from_ms(8));
        assert!(b.stopped());
        b.after(Time::from_ms(1));
        assert!(!b.stopped(), "LPMS {lpms}");
        // The LSI starts in 80 µs (DS12232 rev 5 table 42).
        let rose = began + Time::from_us(80) + Time::from_ns(2575 * 31_250 / 10);
        let took = b.went(Level::Low) - rose;
        assert!((Time::from_ns(typical)..=Time::from_ns(most)).contains(&took), "{took:?}");
        assert_eq!(b.read(RTC + rtc::reg::SR), rtc::WUTF);
    }
}

/// The mask that lets EXTI's line 21 through.
#[derive(Clone, Copy, PartialEq)]
enum Unmasked {
    Interrupt,
    Event,
    Neither,
}

/// The interrupt of TAMP wakes the chip from Stop mode, through EXTI's direct
/// line 21, and so does the line's event, which ends WFE with the interrupt
/// disabled in the NVIC. With the line masked, the entry is refused.
///
/// RM0444 rev 6 tables 31, 65 and 163.
#[test]
fn tamp_wakes_the_chip() {
    for unmasked in [Unmasked::Interrupt, Unmasked::Event, Unmasked::Neither] {
        let mut b = if unmasked == Unmasked::Event { with_wfe(&[]) } else { bench() };
        b.set(RCC_APBENR1, APB1 | 1 << 10).set(PWR_CR1, CR1_RESET | DBP);
        b.set(RCC_BDCR, 1 << 15 | 0b10 << 8).modify(ISER, 0, 1 << 2);
        for key in [rtc::KEY1, rtc::KEY2] {
            b.set(RTC + rtc::reg::WPR, key);
        }
        b.set(RTC + rtc::reg::ICSR, rtc::INIT).after(Time::from_us(200));
        b.set(RTC + rtc::reg::PRER, 3).set(RTC + rtc::reg::TR, 0x0023_5950);
        b.set(RTC + rtc::reg::DR, 0x0099_9231).set(RTC + rtc::reg::ICSR, 0);
        b.set(TAMP + tamp::reg::IER, tamp::ITAMP5);
        if unmasked != Unmasked::Interrupt {
            b.modify(EXTI_IMR1, 1 << 21, 0).set(ISER, 0);
        }
        if unmasked == Unmasked::Event {
            b.set(EXTI_EMR1, 1 << 21);
        }
        if unmasked == Unmasked::Neither {
            let what = "Stop mode with an interrupt of TAMP on and its line 21 masked in \
                        EXTI_IMR1 and EXTI_EMR1, so that it does not wake the chip";
            assert_eq!(b.sleep(), refused("TAMP", what));
            continue;
        }
        // The last second begins in 9 seconds of 125 µs.
        b.stop().after(Time::from_us(1_000));
        assert!(b.stopped());
        b.after(Time::from_ms(1));
        assert!(!b.stopped());
        assert_eq!(b.read(TAMP + tamp::reg::SR), tamp::ITAMP5);
    }
}

/// LPTIM1 and LPTIM2 end WFE in Sleep mode through EXTI's direct lines 29 and
/// 30, with their interrupts disabled in the NVIC.
///
/// RM0444 rev 6 table 65 and section 13.3.2: "The EXTI direct event is able to
/// generate a CPU event. This CPU event wakes up the CPU."
#[test]
fn the_lptims_end_wfe_through_their_direct_lines() {
    for (base, line) in [(LPTIM1, 29), (LPTIM2, 30)] {
        for unmasked in [true, false] {
            let mut b = with_wfe(&[DEEP]);
            b.set(RCC_APBENR1, 0b11 << 30).set(ISER, 0);
            b.set(EXTI_EMR1, u32::from(unmasked) << line);
            b.set(base + lptim::reg::IER, lptim::ARRM).set(base + lptim::reg::CR, lptim::ENABLE);
            b.set(base + lptim::reg::ARR, 800).after(Time::from_us(1));
            b.set(base + lptim::reg::CR, lptim::ENABLE | lptim::SNGSTRT);
            // 800 periods of 16 MHz are 50 µs.
            b.stop().after(Time::from_us(30));
            assert!(b.stopped());
            b.after(Time::from_us(20));
            assert_eq!(b.stopped(), !unmasked, "line {line}");
        }
    }
}

/// A rising edge of RTC_TS wakes the chip from Stop mode, through the RTC's
/// interrupt with TSIE on EXTI's direct line 19, two ticks of ck_apre later.
///
/// RM0444 rev 6 sections 30.3.14 and 30.4, and table 156: RTC_TS is
/// "Functional in all low-power modes".
#[test]
fn rtc_ts_wakes_the_chip() {
    let mut b = bench();
    let part = b.mcu.sim.component_add("bench", None);
    b.mcu.sim.rails_set(part, b.mcu.rails);
    let net = b.mcu.pad("PC13").unwrap();
    let pc13 = b.mcu.nets_mut().driver_add(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(pc13, Drive::Low);
    b.set(RCC_APBENR1, APB1 | 1 << 10).set(PWR_CR1, CR1_RESET | DBP);
    b.set(RCC_BDCR, 1 << 15 | 0b10 << 8).modify(ISER, 0, 1 << 2);
    for key in [rtc::KEY1, rtc::KEY2] {
        b.set(RTC + rtc::reg::WPR, key);
    }
    b.set(RTC + rtc::reg::ICSR, rtc::INIT).after(Time::from_us(200));
    b.set(RTC + rtc::reg::PRER, 3).set(RTC + rtc::reg::ICSR, 0).after(Time::from_us(200));
    b.set(RTC + rtc::reg::CR, rtc::TSE | rtc::TSIE);
    b.stop().after(Time::from_us(100));
    assert!(b.stopped());
    b.mcu.drive(pc13, Drive::High);
    // ck_apre ticks every 31.25 µs, at the LSI's edges.
    b.after(Time::from_us(30));
    assert!(b.stopped());
    b.after(Time::from_us(50));
    assert!(!b.stopped());
    assert_eq!(b.read(RTC + rtc::reg::SR), rtc::TSF);
}

/// A tamper input wakes the chip from Stop mode, through TAMP's interrupt on
/// EXTI's direct line 21, with PA0's own line masked.
///
/// RM0444 rev 6 sections 31.3.4 and 31.4, and table 163.
#[test]
fn a_tamper_input_wakes_the_chip() {
    let mut b = bench();
    b.modify(EXTI_IMR1, 1, 0).set(RCC_APBENR1, APB1 | 1 << 10).set(PWR_CR1, CR1_RESET | DBP);
    b.modify(ISER, 0, 1 << 2);
    b.set(TAMP + tamp::reg::IER, 1 << 1).set(TAMP + tamp::reg::CR1, tamp::CR1_RESET | 1 << 1);
    b.stop().after(Time::from_us(100));
    assert!(b.stopped());
    b.wake();
    assert_eq!(b.read(TAMP + tamp::reg::SR), 1 << 1);
}

/// A tamper input with filtering wakes the chip from Stop mode on the LSI,
/// which runs on there.
///
/// RM0444 rev 6 table 162: "level detection with filtering mode which remain
/// active only when the clock source is LSE or LSI." With PA0 low, TAMP2TRG 0
/// is its active level, and the flag rises up to 670 LSI edges, 21 ms, after
/// the input is enabled.
#[test]
fn a_tamper_input_with_filtering_wakes_the_chip() {
    let mut b = bench();
    b.modify(EXTI_IMR1, 1, 0).set(RCC_APBENR1, APB1 | 1 << 10).set(PWR_CR1, CR1_RESET | DBP);
    b.set(RCC_BDCR, 1 << 15 | 0b10 << 8).modify(ISER, 0, 1 << 2).after(Time::from_us(200));
    b.set(TAMP + tamp::reg::FLTCR, 7 | 1 << 3 | tamp::TAMPPUDIS);
    b.set(TAMP + tamp::reg::IER, 1 << 1).set(TAMP + tamp::reg::CR1, tamp::CR1_RESET | 1 << 1);
    b.stop().after(Time::from_ms(5));
    assert!(b.stopped());
    b.after(Time::from_ms(20));
    assert!(!b.stopped());
    assert_eq!(b.read(TAMP + tamp::reg::SR), 1 << 1);
}

/// HSISYS is the system clock after Stop mode from the PLL, which is off.
///
/// RM0444 rev 6 section 5.3: "When leaving the Stop 0 or Stop 1 modes, HSISYS
/// becomes automatically the system clock." Section 5.4.1: PLLON is "Cleared
/// by hardware when entering Stop, Standby or Shutdown mode".
#[test]
fn the_pll_is_off_after_stop() {
    let pllcfgr = 0b10 | 8 << 8 | 1 << 29 | 1 << 28;
    let mut b = bench();
    b.modify(FLASH_ACR, 0, 2).set(RCC_PLLCFGR, pllcfgr).modify(RCC_CR, 0, 1 << 24);
    b.set(RCC_CFGR, 0b010).after(Time::from_us(50));
    assert_eq!(b.mcu.chip.clock().hz(), 64_000_000);
    b.stop().wake();
    assert_eq!(b.mcu.chip.clock().hz(), 16_000_000);
    assert_eq!(b.read(RCC_CFGR), 0);
    assert_eq!(b.read(RCC_CR), 0x0000_0500, "HSION and HSIRDY only");
    assert_eq!(b.read(RCC_PLLCFGR), pllcfgr);
    // Nor does PLLRDY rise once the HSI has run for the PLL's lock time.
    b.after(Time::from_us(50));
    assert_eq!(b.read(RCC_CR), 0x0000_0500);
    // The PLL at 64 MHz no longer rules out range 2.
    b.modify(PWR_CR1, VOS, VOS_RANGE_2);
}

/// With HSIDIV other than 000, the chip fails to enter Stop mode while SYSCLK
/// is the HSE.
///
/// ES0418 rev 6 section 2.2.6, on every revision of the G071.
#[test]
fn stop_from_the_hse_with_hsidiv_is_refused() {
    for lpms in [STOP_0, STOP_1] {
        let what = "Stop mode with the HSE as SYSCLK and RCC_CR's HSIDIV not 000, which the chip \
                    fails to enter (ES0418 rev 6 section 2.2.6)";
        let mut b = on_the_hse(0b001);
        b.modify(PWR_CR1, LPMS, lpms);
        assert_eq!(b.sleep(), refused("RCC", what));

        let mut b = on_the_hse(0b000);
        b.modify(PWR_CR1, LPMS, lpms).stop().after(SHORTEST).wake();
        assert_eq!(b.mcu.chip.clock().hz(), 16_000_000);
    }
    // From HSISYS the divider does not matter.
    let mut b = bench();
    b.modify(RCC_CR, 0, 0b001 << 11).stop().wake();
    assert_eq!(b.mcu.chip.clock().hz(), 8_000_000);
}

/// Leaving Stop 1 less than 400 µs after going into it is a finding on
/// revisions B and Y, which a test can allow. Stop 0 may be as short as it
/// likes, and so may Stop 1 on revision X.
///
/// ES0418 rev 6 section 2.2.12: "Ensure that at least 400 µs elapses between
/// entering Low-power run, Stop 1, or Standby mode and returning to Run
/// mode." Table 3: a limitation of revisions B and Y, and not of X.
#[test]
fn a_short_stop_1_is_a_finding_on_revisions_b_and_y() {
    let in_stop = |revision: &str, lpms: u32, time: Time| {
        let mut b = bench_as(Config::new(device()).revision(revision).unwrap());
        b.modify(PWR_CR1, LPMS, lpms).stop();
        let spent = b.mcu.sim.now() - b.went(Level::High);
        // The wake-up takes 9 µs of it.
        b.after(time - spent - Time::from_us(9));
        b
    };
    let mut b = in_stop("Y", STOP_1, SHORTEST - Time::from_us(1));
    b.press();
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
        b.run(Time::from_us(15))
    else {
        panic!("no finding")
    };
    let erratum = "Stop 1 mode for less than 400 µs (ES0418 rev 6 section 2.2.12)";
    assert_eq!((kind, by), (FindingKind::Erratum, erratum));

    let mut b = in_stop("Y", STOP_1, SHORTEST - Time::from_us(1));
    b.mcu.sim.allow(FindingKind::Erratum);
    b.wake();
    in_stop("Y", STOP_1, SHORTEST + Time::from_us(1)).wake();
    let mut b = in_stop("B", STOP_1, SHORTEST - Time::from_us(1));
    b.press();
    assert!(b.run(Time::from_us(15)).is_err());
    in_stop("Y", STOP_0, Time::from_us(30)).wake();
    in_stop("X", STOP_1, Time::from_us(30)).wake();
}

/// Stop mode while the regulator changes its range is refused.
///
/// RM0444 rev 6 section 4.4.6, VOSF, and DS12232 rev 5 table 35: 20 µs.
#[test]
fn stop_while_the_regulator_changes_its_range_is_refused() {
    let mut b = bench();
    b.modify(FLASH_ACR, 0, 1).modify(PWR_CR1, VOS, VOS_RANGE_2);
    assert_eq!(b.read(PWR_SR2) & VOSF, VOSF);
    assert_eq!(b.sleep(), refused("PWR", "Stop mode while PWR_SR2's VOSF is set"));
}

/// LPTIM1 on PCLK holds its count in Stop mode and does not wake the chip,
/// even with its interrupt enabled.
///
/// RM0444 rev 6 section 5.2: "The functionality in Stop mode (including
/// wake-up) is supported only when the clock is LSI or LSE." Table 61: vector
/// 17.
#[test]
fn an_lptim_on_pclk_stands_still_in_stop() {
    let mut b = bench();
    // ARRMIE, ENABLE, ARR for 1 ms at 16 MHz, and CNTSTRT.
    b.set(LPTIM1 + 0x08, 1 << 1).set(LPTIM1 + 0x10, 1).set(LPTIM1 + 0x18, 15_999);
    b.after(Time::from_us(10)).set(LPTIM1 + 0x10, 0b101);
    let start = b.mcu.sim.now();
    b.modify(ISER, 0, 1 << 17).stop().after(Time::from_ms(20));
    assert!(b.stopped());
    b.wake();
    let asleep = b.went(Level::Low) - b.went(Level::High);
    let awake = (b.mcu.sim.now() - start - asleep).as_ps() * 16 / 1_000_000;
    let count = u64::from(b.read(LPTIM1 + 0x1C));
    // The start takes a few cycles to arrive, and PA5 rises and falls a few
    // before the timer stops and after it starts.
    assert!(count.abs_diff(awake) <= 6, "{count} counts in {awake} cycles awake");
}

/// A flag of LPTIM1 whose interrupt the NVIC does not have enabled aborts the
/// entry into Stop mode, which the model refuses.
///
/// RM0444 rev 6 table 31: "the peripheral flags generating wake-up interrupts
/// must be cleared. Otherwise, the Stop 0 mode entry procedure is ignored".
#[test]
fn stop_with_a_flag_of_an_lptim_set_is_refused() {
    let what = "Stop, Standby or Shutdown mode with a flag of LPTIM_ISR set whose interrupt is \
                enabled, which aborts the entry";
    for (ier, result) in [(1 << 4, refused("LPTIM1", what)), (0, Ok(Stop::Deadline))] {
        let mut b = bench();
        // ARROKIE, or no interrupt, and ARROK.
        b.set(LPTIM1 + 0x08, ier).set(LPTIM1 + 0x10, 1).set(LPTIM1 + 0x18, 100);
        b.after(Time::from_us(10));
        assert_eq!(b.read(LPTIM1), 1 << 4);
        assert_eq!(b.sleep(), result);
    }
}

/// A receiver whose clock Stop mode stops refuses it.
///
/// RM0444 rev 6 section 34.5: an LPUART "not functional in a given Stop mode"
/// is to be disabled before. Section 32.4.16 says the same of an I2C with
/// WUPEN clear.
#[test]
fn stop_with_a_receiver_on_pclk_is_refused() {
    let mut b = bench();
    b.set(LPUART1 + 0x0C, 0x1000).set(LPUART1, 1 << 2 | 1);
    let what = "Stop mode with the receiver on, whose clock it stops";
    assert_eq!(b.sleep(), refused("LPUART1", what));

    let mut b = bench();
    b.set(I2C1 + 0x10, 0x0010_0F0F).set(I2C1, 1);
    let what = "Stop mode with the I2C on (I2C_CR1 PE), whose clock it stops";
    assert_eq!(b.sleep(), refused("I2C1", what));
}

/// The independent watchdog runs on in both modes and resets the chip.
///
/// RM0444 rev 6 section 4.3.6, and section 3.7.8, IWDG_STOP as shipped:
/// "Independent watchdog counter is running in Stop mode". DS12232 rev 5 table
/// 69: 512 ms at the most with PR = 0 and an LSI at 32 kHz.
#[test]
fn the_independent_watchdog_resets_the_chip_in_stop() {
    for lpms in [STOP_0, STOP_1] {
        let mut b = bench();
        b.modify(PWR_CR1, LPMS, lpms).set(IWDG_KR, 0xCCCC).stop().after(Time::from_ms(500));
        assert!(b.stopped());
        b.after(Time::from_ms(20));
        assert_eq!(b.read(RCC_CSR) & 1 << 29, 1 << 29, "IWDGRSTF");
    }
}

/// TIM16 holds its count in Stop mode, on revision B, where SYSCLK clocks it,
/// as on the others.
///
/// RM0444 rev 6 table 31: in Stop mode "all clocks in the VCORE domain are
/// stopped". ES0418 rev 6 section 2.8.6: on revision B, "TIM16 and TIM17 are
/// unduly clocked by SYSCLK".
#[test]
fn tim16_stands_still_in_stop_on_every_revision() {
    const TIM16: u32 = 0x4001_4400;
    const RCC_APBENR2: u32 = 0x4002_1040;
    for revision in ["B", "Y"] {
        let mut b = bench_as(Config::new(device()).revision(revision).unwrap());
        // TIM16EN, and the counter at 1 MHz: PSC 15, with an update to load it.
        b.set(RCC_APBENR2, 1 << 17).set(TIM16 + 0x28, 15).set(TIM16 + 0x14, 1);
        b.set(TIM16 + 0x2C, 0xFFFF).set(TIM16, 1);
        let start = b.mcu.sim.now();
        b.stop().after(Time::from_ms(20));
        assert!(b.stopped());
        b.wake();
        let asleep = b.went(Level::Low) - b.went(Level::High);
        let awake = (b.mcu.sim.now() - start - asleep).as_ps() / 1_000_000;
        let count = u64::from(b.read(TIM16 + 0x24));
        assert!(count.abs_diff(awake) <= 2, "revision {revision}: {count} in {awake} µs awake");
    }
}

/// Stop mode with TIM1 on PLLQCLK is refused, as Stop mode stops the PLL and
/// PCLK is no longer from PLLRCLK after it.
///
/// RM0444 rev 6 sections 5.2.13 and 5.3.
#[test]
fn stop_with_tim1_on_pllqclk_is_refused() {
    const RCC_APBENR2: u32 = 0x4002_1040;
    const RCC_CCIPR: u32 = 0x4002_1054;
    let pllcfgr = 0b10 | 16 << 8 | 1 << 24 | 1 << 25 | 1 << 28 | 3 << 29;
    let mut b = bench();
    b.modify(FLASH_ACR, 0, 2).set(RCC_PLLCFGR, pllcfgr).modify(RCC_CR, 0, 1 << 24);
    b.set(RCC_CFGR, 0b010).after(Time::from_us(50));
    b.set(RCC_APBENR2, 1 << 11).set(RCC_CCIPR, 1 << 22);
    let what = "Stop mode with TIM1 or TIM15 clocked on PLLQCLK, which Stop mode stops";
    assert_eq!(b.sleep(), refused("RCC", what));
}

/// Stop mode with USART2 on HSI16 is refused, as the USART may request HSI16
/// in Stop mode, which the model does not have.
///
/// RM0444 rev 6 table 27 note 5: "Some peripherals with wake-up from Stop
/// capability can request HSI16 to be enabled." Section 5.4.21: USART2SEL 10
/// selects HSI16.
#[test]
fn stop_with_usart2_on_hsi16_is_refused() {
    const RCC_CCIPR: u32 = 0x4002_1054;
    let mut b = bench();
    b.set(RCC_CCIPR, 0b10 << 2).set(RCC_APBENR1, 1 << 17);
    let what = "Stop mode with a USART or I2C clocked in RCC on the HSI, which it may request in \
                Stop mode";
    assert_eq!(b.sleep(), refused("RCC", what));
}

/// Stop mode with USART2 on the LSE is refused, as the LSE runs on in Stop
/// mode, and the model stops the USART's clock there.
///
/// RM0444 rev 6 section 5.4.21: USART2SEL 11 selects the LSE. Section 4.3: in
/// Stop 0 and Stop 1, "The LSI and the LSE can be kept running".
#[test]
fn stop_with_usart2_on_the_lse_is_refused() {
    const RCC_CCIPR: u32 = 0x4002_1054;
    let mut b = bench();
    crystal_place(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    b.set(RCC_APBENR1, APB1).set(PWR_CR1, CR1_RESET | DBP);
    b.set(RCC_BDCR, 1).after(Time::from_ms(2));
    b.set(RCC_CCIPR, 0b11 << 2).set(RCC_APBENR1, APB1 | 1 << 17);
    let what = "Stop mode with a USART clocked in RCC on the LSE, which runs on in Stop mode";
    assert_eq!(b.sleep(), refused("RCC", what));
}
