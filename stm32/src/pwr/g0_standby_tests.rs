//! Standby tests, on a whole STM32G071, of what it does otherwise than the
//! STM32C031, whose tests have the bench and what the two chips share.

use microsim_core::sim::net::{Drive, Level};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::g0_stop_tests::refused;
use super::standby_tests::{
    APB1, Bench, GO, IWDG, LAST, PWR, RCC_APBENR1, RCC_CR, RCC_CSR2, RTC, on,
};
use super::*;
use crate::rcc::IWDGRSTF;
use crate::rtc;
use crate::stm32g071::{Config, device};
use crate::testing::place_crystal;

const RCC_BDCR: u32 = 0x4002_105C;
/// RCC_BDCR's LSEON and LSERDY. RM0444 rev 6 section 5.4.23.
const LSEON: u32 = 1 << 0;
const LSERDY: u32 = 1 << 1;

/// The time in Standby below which ES0418 rev 6 section 2.2.12 may strike.
const SHORTEST: Time = Time::from_us(400);

fn bench() -> Bench {
    on(Config::new(device()))
}

/// [`bench`], in Standby for longer than [`SHORTEST`], with `cr3` in PWR_CR3
/// beside WKUP1.
fn asleep(cr3: u32) -> Bench {
    let mut b = bench();
    b.set(PWR + reg::CR3, EIWUL | cr3 | 1).standby().after(SHORTEST);
    b
}

impl Bench {
    /// Run the RTC from the LSI, with a second every four edges of it, from
    /// midnight.
    fn start_rtc(&mut self) -> &mut Self {
        self.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY | DBP);
        self.set(RCC_BDCR, 1 << 15 | 0b10 << 8).after(Time::from_us(100));
        for key in [rtc::KEY1, rtc::KEY2] {
            self.set(RTC + rtc::reg::WPR, key);
        }
        self.set(RTC + rtc::reg::ICSR, rtc::INIT).after(Time::from_us(100));
        self.set(RTC + rtc::reg::PRER, 3).set(RTC + rtc::reg::ICSR, 0).after(Time::from_us(200))
    }

    /// Wake the chip by PA0, and wait until it runs.
    fn wake(&mut self) -> &mut Self {
        self.press();
        self.after(Time::from_us(40));
        assert!(!self.off(), "the chip runs");
        self
    }
}

/// A wake-up pin wakes the chip in the time that the datasheet gives.
///
/// DS12232 rev 5 table 34, tWUSTBY: 14.5 µs typically and 30 µs at most. The
/// firmware's few instructions up to PA5 come on top.
#[test]
fn a_wake_up_pin_wakes_the_chip_in_the_time_the_datasheet_gives() {
    let mut b = asleep(0);
    assert!(b.off(), "nothing woke the chip");
    let pressed = b.press();
    b.after(Time::from_us(40));
    let took = b.went("PA5", Level::High) - pressed;
    assert!((Time::from_ns(14_500)..=Time::from_us(30)).contains(&took), "{took:?}");
}

/// The SRAM keeps what it holds if RRS is set, and loses it otherwise.
///
/// RM0444 rev 6 sections 4.3.8 and 4.4.3, RRS.
#[test]
fn rrs_keeps_the_sram() {
    for (rrs, kept) in [(0, [0, 0]), (RRS, [0, 0x1234_5678])] {
        let mut b = bench();
        b.set(PWR + reg::CR3, EIWUL | rrs | 1).set(LAST, 0x1234_5678).standby();
        b.after(SHORTEST).press();
        // GO is still set, which would send the chip into Standby again. The
        // wake-up flag, still set too, makes that a fault: clear it here.
        b.after(Time::from_us(14));
        b.set(GO, 0).after(Time::from_us(20));
        assert_eq!([b.read(GO), b.read(LAST)], kept, "{rrs:#x}");
    }
}

/// PWR_CR1 and PWR_CR2 are reset, and so is the regulator's range. The other
/// registers are kept, and SBF is set.
///
/// Sources disagree. RM0444 rev 6 section 4.3.8: "All registers are reset after
/// wake-up from Standby except for Power control register 3 (PWR_CR3)".
/// Sections 4.4.4, 4.4.5 and 4.4.8 to 4.4.19 say of each of the others that it
/// "is neither reset upon exiting Standby mode nor with the PWRRST bit", and
/// table 45 that the pulls "are effective until the APC bit [...] is cleared".
#[test]
fn pwr_keeps_the_registers_whose_descriptions_say_so() {
    let mut b = bench();
    let kept = [(reg::CR3, EIWUL | APC | 1), (reg::CR4, 1 << 3), (reg::PUCRB, 1 << 7)];
    for (offset, value) in kept {
        b.set(PWR + offset, value);
    }
    b.set(PWR + reg::CR2, CR2_RESET | PVDRT);
    b.set(0x4002_2000, 0x0004_0601); // FLASH_ACR: a wait state for range 2
    b.set(PWR + reg::CR1, CR1_RESET & !VOS | VOS_RANGE_2 | LPMS_STANDBY).after(Time::from_us(30));
    b.standby().after(SHORTEST);
    assert_eq!(b.level("PB7"), Level::High);
    b.wake();
    assert_eq!(b.level("PB7"), Level::High);
    assert_eq!((b.pwr(reg::CR1), b.pwr(reg::CR2)), (CR1_RESET, CR2_RESET));
    assert_eq!(b.pwr(reg::SR1), SBF | 1);
    for (offset, value) in kept {
        assert_eq!(b.pwr(offset), value, "{offset:#x}");
    }
}

/// The chip wakes on HSI16, whatever clocked it before.
///
/// RM0444 rev 6 section 4.3: "The system clock, when exiting Standby mode, is
/// the HSI16 oscillator clock."
#[test]
fn the_chip_wakes_on_hsi16() {
    let mut b = bench();
    let cr = b.read(RCC_CR);
    b.set(RCC_CR, cr | 1 << 11);
    assert_eq!(b.mcu.chip.clock().hz(), 8_000_000);
    b.standby().after(SHORTEST).wake();
    assert_eq!(b.mcu.chip.clock().hz(), 16_000_000);
    assert_eq!(b.read(RCC_CR), cr);
}

/// The LSE runs on in Standby, and RCC_BDCR is kept.
///
/// RM0444 rev 6 section 5.1.1: the registers of the RTC domain "are not
/// impacted", and table 27.
#[test]
fn the_rtc_domain_and_the_lse_run_on() {
    let mut b = bench();
    place_crystal(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY | DBP).set(RCC_BDCR, LSEON);
    // LSERDY takes some cycles of the LSE after the start-up.
    b.after(Time::from_ms(200));
    assert_eq!(b.read(RCC_BDCR), LSEON | LSERDY);
    b.standby().after(SHORTEST).wake();
    assert_eq!(b.read(RCC_BDCR), LSEON | LSERDY);
}

/// The watchdog runs on in Standby and resets the chip.
///
/// RM0444 rev 6 section 4.3.8, and DS12232 rev 5 table 69: 512 ms with a
/// prescaler of 4 and a reload value of 0xFFF, at 32 kHz.
#[test]
fn the_watchdog_wakes_the_chip() {
    let mut b = bench();
    b.set(IWDG, 0xCCCC).standby().after(Time::from_ms(511));
    assert!(b.off());
    b.after(Time::from_ms(2));
    assert!(!b.off());
    assert_eq!(b.read(RCC_CSR2) & IWDGRSTF, IWDGRSTF);
    assert_eq!(b.pwr(reg::SR1), SBF);
}

/// Leaving Standby less than 400 µs after going into it is a finding, by a
/// wake-up pin and by NRST, which a test can allow.
///
/// ES0418 rev 6 section 2.2.12: "Ensure that at least 400 µs elapses between
/// entering Low-power run, Stop 1, or Standby mode and returning to Run mode."
#[test]
fn a_short_standby_is_a_finding() {
    // [`Bench::standby`] runs for 10 µs, of which the entry takes less than 1.
    let short = SHORTEST - Time::from_us(12);
    let wake_up = Time::from_ns(14_500);
    for (by_pin, time) in [(true, short - wake_up), (false, short)] {
        for allowed in [false, true] {
            let mut b = bench();
            b.standby().after(time);
            if allowed {
                b.mcu.sim.allow(FindingKind::Erratum);
            }
            let (driver, drive) = if by_pin { (b.pa0, Drive::High) } else { (b.nrst, Drive::Low) };
            b.mcu.drive(driver, drive);
            let result = b.run(Time::from_us(1));
            if allowed {
                assert!(result.is_ok());
                continue;
            }
            let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
                result
            else {
                panic!("no finding: {result:?}")
            };
            let erratum = "Standby mode for less than 400 µs (ES0418 rev 6 section 2.2.12)";
            assert_eq!((kind, by), (FindingKind::Erratum, erratum));
        }
        let mut b = bench();
        b.standby().after(time + Time::from_us(3));
        let (driver, drive) = if by_pin { (b.pa0, Drive::High) } else { (b.nrst, Drive::Low) };
        b.mcu.drive(driver, drive);
        b.after(Time::from_us(1));
    }
}

/// A chip that has left Standby is reset without a finding, however soon.
#[test]
fn a_reset_after_the_wake_up_is_no_short_standby() {
    let mut b = asleep(0);
    b.wake().mcu.reset(Reset::Software).unwrap();
    b.after(Time::from_us(40));
}

/// The RTC counts on in Standby, on the LSI too. The shadow registers are
/// updated "after up to 4 RTCCLK periods" once the chip has left it: the model
/// says at the fourth edge.
///
/// RM0444 rev 6 sections 30.3.5 and 30.4.
#[test]
fn the_calendar_counts_on_in_standby() {
    let mut b = bench();
    b.start_rtc();
    // Four RTCCLK edges at 32 kHz are a second, so 10 ms are 80.
    b.standby().after(Time::from_ms(10)).wake();
    b.set(RCC_APBENR1, APB1);
    assert_eq!(b.read(RTC + rtc::reg::PRER), 3);
    // The chip has run for some 25 µs, and an edge comes every 31.25 µs.
    b.after(Time::from_us(60));
    assert_eq!(b.read(RTC + rtc::reg::ICSR) & rtc::RSF, 0, "at most the third edge");
    b.after(Time::from_us(45));
    assert_eq!(b.read(RTC + rtc::reg::ICSR) & rtc::RSF, rtc::RSF);
    let time = b.read(RTC + rtc::reg::TR);
    let seconds = (time >> 8 & 0xF) * 60 + (time >> 4 & 0xF) * 10 + (time & 0xF);
    assert!((80..=83).contains(&seconds), "{time:#x}");
}

/// Going into Standby with an interrupt of the RTC on is refused: it would wake
/// the chip.
///
/// RM0444 rev 6 table 157.
#[test]
fn an_rtc_interrupt_in_standby_is_refused() {
    let what = "Standby or Shutdown mode with an interrupt of the RTC on, which wakes the chip";
    for cr in [rtc::ALRAE | rtc::ALRAIE, rtc::ALRBE | rtc::ALRBIE] {
        let mut b = bench();
        b.start_rtc().set(RTC + rtc::reg::ALRMAR, rtc::MSK4);
        b.set(RTC + rtc::reg::ALRMBR, rtc::MSK4).set(RTC + rtc::reg::CR, cr);
        assert_eq!(b.sleep(), refused("RTC", what));
    }
}
