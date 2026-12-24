//! Stop mode tests, on a whole STM32C031 that goes into Stop mode when the
//! test tells it to, and is woken by a pin or by the RTC's alarm.
//!
//! The firmware drives PA5 high right before it goes into deep sleep, and
//! low with its first instructions after it. It runs with PRIMASK set, so
//! that an interrupt wakes it without a handler. The test sets the
//! peripherals up from outside, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::crystal::LSE_HZ;
use crate::stm32c031::{Config, device};
use crate::testing::{WFE, WFI, in_u1, patched, place_crystal};
use crate::timer::{BIE, BIF, BKBID, BKE, BKF, BKP, CC1NE, MOE, OSSI, cce, ois, oisn};

const PWR_CR1: u32 = 0x4000_7000;
const RCC_CR: u32 = 0x4002_1000;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_CIER: u32 = 0x4002_1018;
const RCC_CIFR: u32 = 0x4002_101C;
const RCC_CICR: u32 = 0x4002_1020;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_APBENR2: u32 = 0x4002_1040;
const RCC_CSR1: u32 = 0x4002_105C;
const RCC_CSR2: u32 = 0x4002_1060;
const EXTI: u32 = 0x4002_1800;
const EXTI_RTSR1: u32 = EXTI;
const EXTI_SWIER1: u32 = EXTI + 0x08;
const EXTI_RPR1: u32 = EXTI + 0x0C;
const EXTI_IMR1: u32 = EXTI + 0x80;
const EXTI_EMR1: u32 = EXTI + 0x84;
const GPIOA: u32 = 0x5000_0000;
const TIM1: u32 = 0x4001_2C00;
const TIM3: u32 = 0x4000_0400;
const USART2: u32 = 0x4000_4400;
const I2C1: u32 = 0x4000_5400;
const WWDG_CR: u32 = 0x4000_2C00;
const IWDG_KR: u32 = 0x4000_3000;
const DBG_CR: u32 = 0x4001_5804;
const RTC: u32 = 0x4000_2800;
const RTC_TR: u32 = RTC;
const RTC_DR: u32 = RTC + 0x04;
const RTC_ICSR: u32 = RTC + 0x0C;
const RTC_PRER: u32 = RTC + 0x10;
const RTC_CR: u32 = RTC + 0x18;
const RTC_WPR: u32 = RTC + 0x24;
const RTC_ALRMAR: u32 = RTC + 0x40;

/// RCC_APBENR1's bits: TIM3, the RTC, the WWDG, USART2, I2C1, DBG and PWR.
/// RM0490 rev 6 section 6.4.14.
const APB1: u32 = 1 << 1 | 1 << 10 | 1 << 11 | 1 << 17 | 1 << 21 | 1 << 27 | 1 << 28;
/// RCC_APBENR2's TIM1EN. RM0490 rev 6 section 6.4.15.
const TIM1EN: u32 = 1 << 11;

/// The interrupts of the RTC and of EXTI's lines 0 and 1, as bits of
/// NVIC_ISER. RM0490 rev 6 table 56.
const RTC_IRQ: u32 = 1 << 2;
const EXTI0_1_IRQ: u32 = 1 << 5;

/// What the firmware reads from the SRAM: whether to go into deep sleep, and
/// the interrupts to enable before.
pub(super) const GO: u32 = 0x2000_0000;
pub(super) const ISER: u32 = 0x2000_0004;

/// Deep sleep with WFI each time the test sets [`GO`].
pub(super) const FIRMWARE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0x20000000
        ldr r1, =0xE000E100   @ NVIC_ISER
        ldr r2, =0xE000ED10   @ SCR
        ldr r3, =0x50000018   @ GPIOA_BSRR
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
        str r4, [r3]
        wfi
        str r5, [r3]
        b wait
    "
);

/// FIRMWARE's `movs r6, #4`, which sets SLEEPDEEP, and the same with 0, which
/// leaves it clear.
pub(super) const DEEP: (u16, u16) = (0x2604, 0x2600);

/// PWR refusing something it does not model, or another peripheral.
fn refused(peripheral: &str, what: &'static str) -> Result<Stop, Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: peripheral.into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

struct Bench {
    mcu: Standalone,
    pa0: DriverId,
}

/// A C031 with the clocks of its peripherals on, PA0 driven low from outside
/// and under EXTI's line 0 for rising edges, and PA5 an output.
fn bench() -> Bench {
    on(Config::new(device()).params(Param::Typical))
}

fn on(config: Config) -> Bench {
    running(FIRMWARE, config)
}

/// [`bench`] with firmware that sleeps with WFE in place of WFI.
fn with_wfe() -> Bench {
    running(&patched(FIRMWARE, &[(WFI, WFE)]), Config::new(device()).params(Param::Typical))
}

fn running(elf: &[u8], config: Config) -> Bench {
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    let part = mcu.sim.add_component("bench", None);
    mcu.sim.set_rails(part, mcu.rails);
    let net = mcu.pin("PA0").unwrap();
    let pa0 = mcu.nets_mut().add_driver(net, part, Electrical::PLACEHOLDER);
    mcu.drive(pa0, Drive::Low);
    let mut b = Bench { mcu, pa0 };
    b.set(RCC_IOPENR, 1).set(RCC_APBENR1, APB1).set(RCC_APBENR2, TIM1EN);
    b.modify(GPIOA, 0b11 | 0b11 << 10, 0b01 << 10);
    b.modify(EXTI_IMR1, 0, 1).set(EXTI_RTSR1, 1).set(ISER, RTC_IRQ | EXTI0_1_IRQ);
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

    /// Whether PA5 is high: the firmware is in deep sleep.
    fn stopped(&self) -> bool {
        self.mcu.nets().level(self.mcu.pin("PA5").unwrap()) == Level::High
    }

    /// The levels of PA8, PA7 and PA11, TIM1's outputs in [`breaking`].
    fn levels(&self) -> [Level; 3] {
        ["PA8", "PA7", "PA11"].map(|pin| self.mcu.nets().level(self.mcu.pin(pin).unwrap()))
    }

    /// When a pin last went to `level`.
    fn went(&self, pin: &str, level: Level) -> Time {
        let history = self.mcu.nets().history(self.mcu.pin(pin).unwrap());
        history.iter().rev().find(|&&(_, to)| to == level).unwrap().0
    }

    /// Give the RTC the clock that RCC_CSR1 `source` selects, a second of
    /// four of its periods, and an alarm at each second.
    fn rtc(&mut self, source: u32) -> &mut Self {
        self.set(RCC_CSR1, source).set(RTC_WPR, 0xCA).set(RTC_WPR, 0x53);
        self.set(RTC_ICSR, crate::rtc::INIT).after(Time::from_ms(2));
        self.set(RTC_PRER, 3).set(RTC_TR, 0).set(RTC_DR, crate::rtc::DR_RESET);
        self.set(RTC_ALRMAR, 0x8080_8080).set(RTC_ICSR, 0)
    }
}

/// RCC_CSR1 with the LSI, or the LSE, as RTCCLK. RM0490 rev 6 section
/// 6.4.22.
const FROM_LSI: u32 = 1 << 15 | 0b10 << 8;
const FROM_LSE: u32 = 1 << 15 | 0b01 << 8 | 1;

/// An edge on a pin under an EXTI line wakes the chip, which runs again in
/// the time that the datasheet gives, longer with the flash memory powered
/// down.
///
/// RM0490 rev 6 tables 28 and 29. DS13867 rev 4 table 36, tWULPSTOP: 2.7 µs
/// typical and 3.1 µs at most from a flash memory left on, and 5.9 µs and
/// 6.4 µs from one powered down, up to "the execution of the first user
/// instruction".
#[test]
fn a_pin_wakes_the_chip_from_stop_in_the_time_the_datasheet_gives() {
    for (fpd, typical, most) in [(0, 2_700, 3_100), (FPD_STOP, 5_900, 6_400)] {
        let mut b = bench();
        b.set(PWR_CR1, 0x200 | fpd).stop().after(Time::from_ms(5));
        assert!(b.stopped());
        let pressed = b.press();
        b.after(Time::from_us(10));
        let took = b.went("PA5", Level::Low) - pressed;
        let limits = Time::from_ns(typical)..=Time::from_ns(most);
        assert!(limits.contains(&took), "{took:?} with FPD_STOP {fpd:#x}");
    }
}

/// tWULPSTOP is a parameter of the chip, one for each of FPD_STOP's settings.
///
/// DS13867 rev 4 table 36: at most 3.1 µs, or 6.4 µs with the flash memory
/// powered down. EXTI's few cycles come on top.
#[test]
fn a_slow_chip_takes_the_longest_time_to_wake_from_stop() {
    for (fpd, most) in [(0, 3_100), (FPD_STOP, 6_400)] {
        let mut b = on(Config::new(device()).params(Param::Maximum));
        b.set(PWR_CR1, 0x200 | fpd).stop().after(Time::from_us(100));
        let pressed = b.press();
        b.after(Time::from_us(10));
        let took = b.went("PA5", Level::Low) - pressed;
        let limits = Time::from_ns(most)..=Time::from_ns(most + 400);
        assert!(limits.contains(&took), "{took:?} with FPD_STOP {fpd:#x}");
    }
}

/// A wake-up pin sets its flag in Stop mode, and does not wake the chip from
/// it.
///
/// RM0490 rev 6 section 5.4.5, and table 28, in which only an EXTI line or an
/// interrupt ends Stop mode.
#[test]
fn a_wake_up_pin_sets_its_flag_in_stop_mode_without_waking_the_chip() {
    const PWR_CR3: u32 = PWR_CR1 + reg::CR3;
    const PWR_SR1: u32 = PWR_CR1 + reg::SR1;
    let mut b = bench();
    b.modify(EXTI_IMR1, 1, 0).set(PWR_CR3, 1).stop().press();
    b.after(Time::from_us(100));
    assert!(b.stopped());
    assert_eq!(b.read(PWR_SR1), 1);
}

/// An EXTI line that EXTI_IMR1 masks does not wake the chip, and neither does
/// one whose interrupt the NVIC has disabled.
///
/// RM0490 rev 6 table 29.
#[test]
fn a_masked_line_or_a_disabled_interrupt_does_not_wake_the_chip() {
    let mut masked = bench();
    masked.modify(EXTI_IMR1, 1, 0);
    let mut disabled = bench();
    disabled.set(ISER, 0);
    for mut b in [masked, disabled] {
        b.stop().press();
        b.after(Time::from_ms(1));
        assert!(b.stopped());
    }
}

/// An EXTI line that only EXTI_EMR1 unmasks ends WFE, from Stop mode or from
/// Sleep mode, and leaves nothing pending. It does not end WFI.
///
/// RM0490 rev 6 table 28: "WFE" with an "EXTI event" ends either. Section
/// 14.3.1: the pending registers are "not set for an unmasked CPU event".
/// DS13867 rev 4 table 36, tWULPSTOP: 5.9 µs from Stop mode with
/// the flash memory powered down, as after reset.
#[test]
fn an_event_on_a_pin_ends_wfe_but_not_wfi() {
    for (wfe, deep) in [(true, true), (true, false), (false, true)] {
        let mut patches = vec![];
        patches.extend(wfe.then_some((WFI, WFE)));
        patches.extend((!deep).then_some(DEEP));
        let config = Config::new(device()).params(Param::Typical);
        let mut b = running(&patched(FIRMWARE, &patches), config);
        b.modify(EXTI_IMR1, 1, 0).set(EXTI_EMR1, 1).stop().after(Time::from_ms(1));
        assert!(b.stopped());
        let pressed = b.press();
        b.after(Time::from_us(20));
        assert_eq!(b.stopped(), !wfe);
        if wfe {
            let took = b.went("PA5", Level::Low) - pressed;
            let least = if deep { Time::from_ns(5_900) } else { Time::ZERO };
            assert!((least..=least + Time::from_ns(500)).contains(&took), "{took:?}");
        }
        assert_eq!(b.read(EXTI_RPR1), 0);
    }
}

/// The RTC's alarm ends WFE in Stop mode through EXTI_EMR1's line 19, with its
/// interrupt disabled in the NVIC.
///
/// RM0490 rev 6 section 14.3.2: "The EXTI direct event is able to generate a
/// CPU event. This CPU event wakes up the CPU."
#[test]
fn the_alarm_ends_wfe_through_its_direct_line() {
    let mut b = with_wfe();
    b.rtc(FROM_LSI).set(RTC_CR, crate::rtc::ALRAE | crate::rtc::ALRAIE);
    b.set(ISER, 0).modify(EXTI_IMR1, 1 << 19, 0).set(EXTI_EMR1, 1 << 19);
    b.stop().after(Time::from_ms(1));
    assert!(!b.stopped());
}

/// The RTC counts on in Stop mode, from the LSI or the LSE, and its alarm
/// wakes the chip.
///
/// RM0490 rev 6 section 5.3, "Auto-wake-up from Stop mode".
#[test]
fn the_alarm_wakes_the_chip_from_stop() {
    for (source, hz) in [(FROM_LSI, 32_000), (FROM_LSE, LSE_HZ)] {
        let mut b = bench();
        place_crystal(&mut b.mcu, ["PC14", "PC15"], LSE_HZ, Time::from_ms(1));
        b.rtc(source).set(RTC_CR, crate::rtc::ALRAE | crate::rtc::ALRAIE);
        let set = b.mcu.sim.now();
        b.stop().after(Time::from_ms(1));
        assert!(!b.stopped());
        // Counting starts at the fourth edge, and the first second is over
        // four edges later.
        let took = b.went("PA5", Level::Low) - set;
        let edge = |k: u64| Time::from_ps(k * 1_000_000_000_000 / hz);
        let limits = edge(7) + Time::from_ns(5_900)..=edge(8) + Time::from_ns(6_400);
        assert!(limits.contains(&took), "{took:?}");
    }
}

/// A timer holds its count in Stop mode, and counts on from there as the
/// chip runs again.
///
/// RM0490 rev 6 section 6.3: "Stop mode stops all the clocks in the VCORE
/// domain".
#[test]
fn a_timer_holds_its_count_in_stop() {
    let mut b = bench();
    b.set(TIM3, 1);
    let start = b.mcu.sim.now();
    b.stop().after(Time::from_ms(3)).press();
    b.after(Time::from_us(50));
    let asleep = b.went("PA5", Level::Low) - b.went("PA5", Level::High);
    let awake = (b.mcu.sim.now() - start - asleep).as_ps() * 12 / 1_000_000;
    let count = u64::from(b.read(TIM3 + 0x24));
    // PA5 rises and falls a few cycles before the timer stops, and after it
    // starts.
    assert!((awake..=awake + 6).contains(&count), "{count} counts in {awake} cycles awake");
}

/// The window watchdog stands still in Stop mode, and does not reset the
/// chip.
///
/// RM0490 rev 6 section 6.3. It counts PCLK over 4096, so it would run out
/// within 22 ms at 12 MHz.
#[test]
fn the_window_watchdog_stands_still_in_stop() {
    let mut b = bench();
    b.set(WWDG_CR, 0xFF).stop().after(Time::from_ms(100)).press();
    b.after(Time::from_us(10));
    assert_eq!(b.read(WWDG_CR), 0xFF);
}

/// The independent watchdog runs on in Stop mode and resets the chip, whose
/// timers then count again.
///
/// RM0490 rev 6 section 5.3: the chip leaves Stop mode "upon BOR/PDR and IWDG
/// reset". Section 4.7.6, IWDG_STOP as shipped: "Independent watchdog counter
/// is running in Stop mode". DS13867 rev 4 table 59: 512 ms at the most with
/// PR = 0 and an LSI at 32 kHz.
#[test]
fn the_independent_watchdog_resets_the_chip_in_stop() {
    let mut b = bench();
    b.set(IWDG_KR, 0xCCCC).stop().after(Time::from_ms(500));
    assert!(b.stopped());
    b.after(Time::from_ms(20));
    assert_eq!(b.read(RCC_CSR2) & 1 << 29, 1 << 29, "IWDGRSTF");
    b.set(RCC_APBENR1, APB1).set(TIM3, 1).after(Time::from_us(10));
    assert_ne!(b.read(TIM3 + 0x24), 0);
}

/// HSISYS is the system clock after Stop mode, whichever it was before, with
/// HSIDIV as before, HSEON clear and no HSIRDYF.
///
/// RM0490 rev 6 table 29 and sections 6.4.1, 6.4.3 and 6.4.6.
#[test]
fn hsisys_is_the_system_clock_after_stop() {
    let mut b = bench();
    place_crystal(&mut b.mcu, ["PF0", "PF1"], 8_000_000, Time::from_us(100));
    // HSIRDYIE, HSIDIV 011 for 6 MHz, HSEON, and SW on the HSE.
    b.set(RCC_CIER, 1 << 3).modify(RCC_CR, 0b111 << 11, 0b011 << 11 | 1 << 16);
    b.set(RCC_CFGR, 0b001).after(Time::from_us(200));
    // HSION off, and gone when HSIRDY has dropped.
    b.modify(RCC_CR, 1 << 8, 0).after(Time::from_us(10));
    assert_eq!(b.mcu.chip.clock().hz(), 8_000_000);
    b.set(RCC_CICR, 1 << 3);
    assert_eq!(b.read(RCC_CIFR), 0);
    b.stop().press();
    b.after(Time::from_us(10));
    assert_eq!(b.mcu.chip.clock().hz(), 6_000_000);
    assert_eq!(b.read(RCC_CFGR), 0);
    let cr = b.read(RCC_CR);
    assert_eq!(cr & (0b111 << 11 | 1 << 8 | 1 << 10), 0b011 << 11 | 1 << 8 | 1 << 10);
    assert_eq!(cr & (0b11 << 16), 0, "HSEON and HSERDY");
    assert_eq!(b.read(RCC_CIFR), 0);
}

/// The LSI as the system clock runs on in Stop mode if LSION keeps it, and
/// the wake-up time does not depend on it.
///
/// RM0490 rev 6 section 6.3 and table 29.
#[test]
fn the_chip_wakes_on_hsisys_from_stop_on_the_lsi() {
    let mut b = bench();
    b.set(RCC_CSR2, 1).after(Time::from_us(200)).set(RCC_CFGR, 0b011);
    b.after(Time::from_ms(1));
    assert_eq!(b.mcu.chip.clock().hz(), 32_000);
    b.set(GO, 1).after(Time::from_ms(5));
    assert!(b.stopped());
    let pressed = b.press();
    b.after(Time::from_us(10));
    let took = b.went("PA5", Level::Low) - pressed;
    assert!(took <= Time::from_ns(6_400), "{took:?}");
    assert_eq!(b.read(RCC_CSR2) & 0b11, 0b11, "LSION and LSIRDY");
}

/// The RTC's shadow registers are not copied in Stop mode: until the fourth
/// RTCCLK edge after it they read as before, with RSF still set.
///
/// RM0490 rev 6 section 24.3.5: "The copy is not performed in Stop and
/// Standby mode. When exiting these modes, the shadow registers are updated
/// after up to 4 RTCCLK periods." Section 24.3.8: "After waking up from
/// low-power mode (Stop or Standby), RSF must be cleared by software."
#[test]
fn the_shadow_registers_are_stale_after_stop() {
    use crate::rtc::RSF;
    for clears in [false, true] {
        let mut b = bench();
        b.rtc(FROM_LSI).after(Time::from_ms(1));
        let before = b.read(RTC_TR);
        b.read(RTC_DR);
        b.stop().after(Time::from_ms(10)).press();
        b.after(Time::from_us(10));
        assert_eq!(b.read(RTC_ICSR) & RSF, RSF);
        if clears {
            b.modify(RTC_ICSR, RSF, 0);
            assert_eq!(b.read(RTC_ICSR) & RSF, 0);
        }
        let stale = b.read(RTC_TR);
        b.read(RTC_DR);
        assert!(stale - before <= 1, "{stale:#x} after {before:#x}");
        b.after(Time::from_us(125));
        assert_eq!(b.read(RTC_ICSR) & RSF, RSF);
        // 11 ms are 88 seconds of 125 µs.
        assert!(b.read(RTC_TR) >= before + 0x100, "the calendar counted in Stop mode");
    }
}

/// A frame that Stop mode interrupts stands still, and goes on as the chip
/// runs again.
///
/// RM0490 rev 6 section 6.3.
#[test]
fn a_transmitter_holds_its_frame_in_stop() {
    let mut b = bench();
    // PA2 is USART2_TX (AF1), at 9600 baud: a bit of 104 µs.
    b.modify(GPIOA, 0b11 << 4, 0b10 << 4).set(GPIOA + 0x20, 1 << 8);
    b.set(USART2 + 0x0C, 1250).set(USART2, 1 << 3 | 1).after(Time::from_ms(2));
    b.set(USART2 + 0x28, 0).after(Time::from_us(500)).stop().after(Time::from_ms(20)).press();
    b.after(Time::from_ms(2));
    let asleep = b.went("PA5", Level::Low) - b.went("PA5", Level::High);
    // The start bit and eight zeros.
    let low = b.went("PA2", Level::High) - b.went("PA2", Level::Low);
    let bits = (low - asleep).as_ps() / 1_000;
    assert!((937_000..=938_000).contains(&bits), "{bits} ns");
}

/// A pending EXTI line or alarm whose interrupt the NVIC does not have
/// enabled aborts the entry into Stop mode, which the model refuses.
///
/// RM0490 rev 6 table 28, note 2: "Any EXTI line interrupt flag [...] or any
/// peripheral wake-up interrupt flag is set."
#[test]
fn stop_with_a_wake_up_flag_set_is_refused() {
    let mut b = bench();
    b.set(ISER, 0).set(EXTI_SWIER1, 1).after(Time::from_us(1));
    let what = "Stop, Standby or Shutdown mode with a bit of EXTI_RPR1 or EXTI_FPR1 set, which \
                aborts the entry";
    assert_eq!(b.sleep(), refused("EXTI", what));

    let mut b = bench();
    b.set(ISER, 0).rtc(FROM_LSI).set(RTC_CR, crate::rtc::ALRAE | crate::rtc::ALRAIE);
    b.after(Time::from_ms(1));
    let what = "Stop, Standby or Shutdown mode with a flag of the RTC and its interrupt enable \
                set, which aborts the entry";
    assert_eq!(b.sleep(), refused("RTC", what));
}

/// An edge or an alarm at any cycle around the entry into Stop mode wakes the
/// chip, or keeps it from entering.
///
/// RM0490 rev 6 tables 28 and 29.
#[test]
fn a_wake_up_event_as_the_chip_goes_into_stop_is_not_missed() {
    let cycle = |k: u64| Time::from_ps(k * 1_000_000 / 12);
    for k in 0..30 {
        let mut b = bench();
        b.after(Time::from_us(1)).set(GO, 1).after(cycle(k)).press();
        b.after(Time::from_us(20));
        assert!(!b.stopped(), "an edge {k} cycles after the go");
    }
    let alarm = {
        let mut b = bench();
        b.rtc(FROM_LSI).set(RTC_CR, crate::rtc::ALRAE | crate::rtc::ALRAIE);
        b.stop().after(Time::from_ms(1));
        b.went("PA5", Level::Low) - Time::from_ns(5_900)
    };
    for k in 0..40 {
        let mut b = bench();
        b.rtc(FROM_LSI).set(RTC_CR, crate::rtc::ALRAE | crate::rtc::ALRAIE);
        let wait = alarm - cycle(k) - b.mcu.sim.now();
        b.after(wait).set(GO, 1).after(Time::from_us(20));
        assert!(!b.stopped(), "an alarm {k} cycles after the go");
        assert!(b.went("PA5", Level::High) > alarm - cycle(k), "the firmware went");
    }
}

/// An alarm whose EXTI line is masked would not wake the chip, so Stop mode
/// with it on is refused. Without an alarm the mask does not matter.
///
/// RM0490 rev 6 section 5.3 and table 29.
#[test]
fn stop_with_the_alarm_on_and_its_line_masked_is_refused() {
    let mut b = bench();
    b.rtc(FROM_LSI).modify(EXTI_IMR1, 1 << 19, 0);
    b.set(RTC_ALRMAR, 0x8023_5959).set(RTC_CR, crate::rtc::ALRAE | crate::rtc::ALRAIE);
    let what = "Stop mode with an interrupt of the RTC on and its line 19 masked in EXTI_IMR1 and \
                EXTI_EMR1, so that it does not wake the chip";
    assert_eq!(b.sleep(), refused("RTC", what));

    let mut b = bench();
    b.rtc(FROM_LSI).modify(EXTI_IMR1, 1 << 19, 0).stop();
}

/// Clocks that Stop mode would leave as the model does not have them refuse
/// it: HSIKERON, an awaited clock ready interrupt, and DBG_STOP.
///
/// RM0490 rev 6 sections 6.4.1, 6.4.5 and 30.10.2.
#[test]
fn stop_with_a_clock_it_does_not_model_is_refused() {
    let mut b = bench();
    b.modify(RCC_CR, 0, 1 << 9);
    let what = "Stop mode with the HSI kept running (RCC_CR HSIKERON)";
    assert_eq!(b.sleep(), refused("RCC", what));

    let mut b = bench();
    b.set(RCC_CIER, 1).set(RCC_CSR2, 1);
    let what = "Stop mode before a clock whose ready interrupt is enabled in RCC_CIER is ready";
    assert_eq!(b.sleep(), refused("RCC", what));

    let mut b = bench();
    b.set(DBG_CR, 1 << 1);
    let what = "Stop mode with DBG_CR's DBG_STOP set, which keeps HCLK running";
    assert_eq!(b.sleep(), refused("DBG", what));
}

/// A peripheral that would miss what its pins do while its clock is stopped
/// refuses Stop mode.
///
/// RM0490 rev 6 sections 25.4.16 and 26.6 rule it out for the I2C and the
/// USARTs. The timers' inputs are sampled with their clock (section
/// 18.3.5).
#[test]
fn stop_with_a_peripheral_that_would_miss_edges_is_refused() {
    let mut b = bench();
    b.set(USART2 + 0x0C, 1250).set(USART2, 1 << 2 | 1);
    let what = "Stop mode with the receiver on, whose clock it stops";
    assert_eq!(b.sleep(), refused("USART2", what));

    let mut b = bench();
    b.set(I2C1 + 0x10, 0x0010_0F0F).set(I2C1, 1);
    let what = "Stop mode with the I2C on (I2C_CR1 PE), whose clock it stops";
    assert_eq!(b.sleep(), refused("I2C1", what));

    // CC1S = 01 and CC1E, on PA6, TIM3_CH1 (AF1).
    let mut b = bench();
    b.modify(GPIOA, 0b11 << 12, 0b10 << 12).modify(GPIOA + 0x0C, 0, 0b01 << 12);
    b.set(GPIOA + 0x20, 1 << 24).set(TIM3 + 0x18, 1).set(TIM3 + 0x20, 1);
    let what = "Stop mode with a channel that captures, whose clock it stops";
    assert_eq!(b.sleep(), refused("TIM3", what));

    // Trigger mode (SMS = 110) from TIM1, ITR0.
    let mut b = bench();
    b.set(TIM3 + 0x08, 0b110);
    let what = "Stop mode with a timer that follows a trigger, whose clock it stops";
    assert_eq!(b.sleep(), refused("TIM3", what));

    // Section 17.3.16: "An asynchronous (clockless) operation is only
    // guaranteed when the programmable filter is disabled."
    let (mut b, _) = breaking(MOE | OSSI | BKE | BKP | 1 << BKF.trailing_zeros());
    let what = "Stop mode with a filter on a break input (TIMx_BDTR BKF, BK2F), \
                whose clock it stops";
    assert_eq!(b.sleep(), refused("TIM1", what));
}

/// A break enabled right before Stop mode might not act in it.
///
/// RM0490 rev 6 section 17.3.16: a write of BKE is effective after "a delay of
/// 1 APB clock cycle". PCLK is HCLK / 16 here, PPRE at 111.
#[test]
fn stop_before_a_break_input_is_enabled_is_refused() {
    let (mut b, _) = breaking(MOE | OSSI | BKP);
    b.modify(RCC_CFGR, 0, 0b111 << 12).after(Time::from_us(5)).set(GO, 1);
    while !b.stopped() {
        b.after(Time::from_ns(10));
    }
    b.set(TIM1 + 0x44, MOE | OSSI | BKP | BKE);
    let what = "Stop mode before a write of the break's bits in TIMx_BDTR has taken effect, \
                for which it needs its clock";
    assert_eq!(b.run(Time::from_us(10)), refused("TIM1", what));
}

/// No document says whether a timer without a clock holds a bidirectional break
/// input low.
#[test]
fn stop_with_a_bidirectional_break_input_is_refused() {
    let (mut b, bkin) = breaking(MOE | OSSI | BKP);
    b.mcu.drive(bkin, Drive::High);
    b.after(Time::from_us(1)).set(TIM1 + 0x44, MOE | OSSI | BKE | BKBID);
    let what = "Stop mode with a bidirectional break input (TIMx_BDTR BKBID, BK2BID)";
    assert_eq!(b.sleep(), refused("TIM1", what));
}

/// A chip whose TIM1 has TIMx_BDTR at `bdtr`, with TIM1_BKIN on PA6 driven low
/// by the driver returned.
///
/// OC1 is active on PA8, with its complement on PA7 idling high. OC4, which has
/// no complement, is inactive on PA11 and idles high. RM0490 rev 6 section
/// 17.4.8 for OCxM and section 17.4.2 for OISx.
fn breaking(bdtr: u32) -> (Bench, DriverId) {
    let mut b = bench();
    let part = b.mcu.sim.add_component("break", None);
    b.mcu.sim.set_rails(part, b.mcu.rails);
    let net = b.mcu.pin("PA6").unwrap();
    let bkin = b.mcu.nets_mut().add_driver(net, part, Electrical::PLACEHOLDER);
    b.mcu.drive(bkin, Drive::Low);
    // PA6, PA7, PA8 and PA11 on AF2.
    b.set(GPIOA + 0x20, 2 << 24 | 2 << 28).set(GPIOA + 0x24, 2 | 2 << 12);
    b.modify(GPIOA, 0b11_1111 << 12 | 0b11 << 22, 0b10_1010 << 12 | 0b10 << 22);
    b.set(TIM1 + 0x04, ois(4) | oisn(1));
    b.set(TIM1 + 0x18, 0b101 << 4).set(TIM1 + 0x1C, 0b100 << 12);
    b.set(TIM1 + 0x20, cce(1) | CC1NE | cce(4)).set(TIM1 + 0x0C, BIE);
    b.set(TIM1 + 0x44, bdtr).after(Time::from_us(1));
    (b, bkin)
}

/// A break in Stop mode turns the outputs off at once, and the dead-time and
/// the interrupt follow once the chip wakes, for which the break is no reason.
///
/// RM0490 rev 6 section 17.3.16: "The MOE bit is cleared asynchronously [...]
/// This feature is enabled even if the MCU oscillator is off", and "The outputs
/// are first put in inactive state (depending on the polarity). This is done
/// asynchronously so that it works even if no clock is provided to the timer.
/// If the timer clock is still present, then the dead-time generator is
/// reactivated". Section 5.3.5: EXTI wakes the chip.
#[test]
fn a_break_in_stop_mode_turns_the_outputs_off_at_once() {
    for pulse in [None, Some(Time::from_ns(10))] {
        let (mut b, bkin) = breaking(MOE | OSSI | BKE | BKP | 4);
        b.set(ISER, 1 << 13 | EXTI0_1_IRQ).stop().after(Time::from_ns(1_234_567));
        assert_eq!(b.levels(), [Level::High, Level::Low, Level::Low], "held until the break");

        b.mcu.drive(bkin, Drive::High);
        let broke = b.mcu.sim.now();
        if let Some(pulse) = pulse {
            b.after(pulse).mcu.drive(bkin, Drive::Low);
        }
        b.after(Time::from_ms(1));
        assert!(b.stopped(), "a break wakes nothing");
        assert_eq!(b.levels(), [Level::Low, Level::Low, Level::High]);
        assert_eq!((b.went("PA8", Level::Low), b.went("PA11", Level::High)), (broke, broke));

        let pressed = b.press();
        b.after(Time::from_us(20));
        assert!(!b.stopped());
        assert_eq!(b.levels(), [Level::Low, Level::High, Level::High]);
        assert!(b.went("PA7", Level::High) > pressed, "the dead-time needs the clock");
        assert_eq!((b.read(TIM1 + 0x10) & BIF, b.read(TIM1 + 0x44) & MOE), (BIF, 0));
        assert_eq!(b.sleep(), Ok(Stop::Deadline));
        assert!(!b.stopped(), "TIM1_BRK_UP_TRG_COM is requested now");
    }
}

/// RM0490 rev 6 section 17.3.16: "If OSSI=0, the timer releases the output
/// control".
#[test]
fn a_break_in_stop_mode_releases_the_outputs_without_ossi() {
    let (mut b, bkin) = breaking(MOE | BKE | BKP);
    b.stop().after(Time::from_ns(12_345));
    b.mcu.drive(bkin, Drive::High);
    let broke = b.mcu.sim.now();
    b.after(Time::from_us(10));
    assert_eq!(b.levels(), [Level::Floating; 3]);
    assert_eq!(b.went("PA8", Level::Floating), broke);
}

/// An SPI target that is selected does not keep the chip out of Stop mode, but
/// a frame that comes there is a fault, once the chip wakes.
///
/// RM0490 rev 6 section 27.5.9: "It is important to do this before the system
/// enters a low-power mode when the peripheral clock is stopped. Ongoing
/// transactions can be corrupted in this case."
#[test]
fn a_frame_to_an_spi_target_in_stop_mode_is_a_fault() {
    const SPI1_CR1: u32 = 0x4001_3000;
    const GPIOB: u32 = 0x5000_0400;
    let mut b = bench();
    // PB3 is SCK (AF0), and SSM without SSI selects the target.
    let sck = b.mcu.pin("PB3").unwrap();
    let part = b.mcu.sim.add_component("controller", None);
    b.mcu.sim.set_rails(part, b.mcu.rails);
    let sck = b.mcu.nets_mut().add_driver(sck, part, Electrical::PLACEHOLDER);
    b.mcu.drive(sck, Drive::Low);
    b.modify(RCC_IOPENR, 0, 0b10).modify(GPIOB, 0b11 << 6, 0b10 << 6);
    b.modify(RCC_APBENR2, 0, 1 << 12).after(Time::from_us(1));
    b.set(SPI1_CR1, 1 << 10 | 1 << 9 | 1 << 6).stop();
    for _ in 0..8 {
        b.mcu.drive(sck, Drive::High);
        b.after(Time::from_us(1));
        b.mcu.drive(sck, Drive::Low);
        b.after(Time::from_us(1));
    }
    b.press();
    assert_eq!(
        b.run(Time::from_us(30)),
        refused("SPI1", "an SCK that runs in Stop mode while an SPI target is selected")
    );
}
