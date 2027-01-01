//! Standby tests, on a whole STM32G071, of what it does otherwise than the
//! STM32C031, whose tests have the bench and what the two chips share.

use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, Level, Wave};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::g0_stop_tests::refused;
use super::standby_testing::{
    APB1, Bench, GO, IWDG, LAST, PWR, RCC_APBENR1, RCC_CR, RCC_CSR2, RTC, on,
};
use super::*;
use crate::rcc::{IWDGRSTF, PINRSTF, PWRRSTF};
use crate::stm32g071::{Config, device};
use crate::testing::crystal_place;
use crate::{rtc, tamp};

const RCC_BDCR: u32 = 0x4002_105C;
const TAMP: u32 = 0x4000_B000;
/// RCC_BDCR's LSEON and LSERDY. RM0444 rev 6 section 5.4.23.
const LSEON: u32 = 1 << 0;
const LSERDY: u32 = 1 << 1;
/// Its LSCOEN and LSCOSEL.
const LSCOEN: u32 = 1 << 24;
const LSCOSEL: u32 = 1 << 25;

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
    fn rtc_start(&mut self) -> &mut Self {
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

/// tWUSTBY is a parameter of the chip.
///
/// DS12232 rev 5 table 34: at most 30 µs. The firmware's few instructions up to
/// PA5 come on top.
#[test]
fn a_slow_chip_takes_the_longest_time_to_wake() {
    let mut b = on(Config::new(device()).param("tWUSTBY", Param::Maximum).unwrap());
    b.standby().after(Time::from_ms(5));
    let pressed = b.press();
    b.after(Time::from_us(60));
    let took = b.went("PA5", Level::High) - pressed;
    assert!((Time::from_us(30)..=Time::from_us(35)).contains(&took), "{took:?}");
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
    crystal_place(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY | DBP).set(RCC_BDCR, LSEON);
    // LSERDY takes some cycles of the LSE after the start-up.
    b.after(Time::from_ms(200));
    assert_eq!(b.read(RCC_BDCR), LSEON | LSERDY);
    b.standby().after(SHORTEST).wake();
    assert_eq!(b.read(RCC_BDCR), LSEON | LSERDY);
}

/// LSCO goes on in Standby, and after it.
///
/// RM0444 rev 6 section 5.2.15: "This function remains available in Stop 0,
/// Stop 1 and Standby modes."
#[test]
fn lsco_goes_on_in_standby() {
    let mut b = bench();
    b.rtc_start();
    let bdcr = b.read(RCC_BDCR);
    b.set(RCC_BDCR, bdcr | LSCOEN).after(Time::from_us(100));
    let hz = |b: &Bench| b.mcu.nets().wave(b.mcu.pad("PA2").unwrap()).clock();
    let clock = hz(&b).unwrap();
    assert_eq!(clock.frequency().as_hz(), 32_000);
    b.standby().after(SHORTEST);
    assert!(b.off());
    assert_eq!(hz(&b), Some(clock));
    b.wake();
    assert_eq!(hz(&b), Some(clock));
    assert_eq!(b.read(RCC_BDCR), bdcr | LSCOEN);
}

/// A revision B STM32G071 on a NUCLEO-G071RB has LSCO go on in Standby on an
/// LSI that only LSION keeps on: the ST-LINK went on receiving it on PA2 with
/// PWR_SR1's SBF set. The wake-up resets LSION (RM0444 rev 6 section 5.4.24),
/// which stops the LSI, and the pin is low then, as without a clock.
#[test]
fn lsco_goes_on_in_standby_on_the_lsi_that_lsion_keeps_on() {
    let mut b = bench();
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY | DBP).set(PWR + reg::CR3, EIWUL | 1);
    b.set(RCC_CSR2, 1).after(Time::from_us(200)).set(RCC_BDCR, LSCOEN);
    b.after(Time::from_us(100));
    let pin = b.mcu.pad("PA2").unwrap();
    let hz = |b: &Bench| b.mcu.nets().wave(pin).clock().map(|clock| clock.frequency().as_hz());
    b.standby().after(SHORTEST);
    assert!(b.off());
    assert_eq!(hz(&b), Some(32_000));
    b.wake().after(Time::from_us(100));
    assert_eq!(b.mcu.nets().wave(pin), Wave::Steady(Level::Low));
    assert_eq!(b.read(RCC_BDCR), LSCOEN);
}

/// DS12232 rev 5 section 3.9 has LSCO "in all low-power modes", and RM0444
/// rev 6 section 5.2.15 in Stop 0, Stop 1 and Standby. A revision B STM32G071
/// on a NUCLEO-G071RB has it go on in Shutdown on the LSE.
#[test]
fn lsco_goes_on_in_shutdown_on_the_lse() {
    let mut b = bench();
    crystal_place(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_SHUTDOWN | DBP).set(RCC_BDCR, LSEON);
    b.after(Time::from_ms(200)).set(RCC_BDCR, LSEON | LSCOEN | LSCOSEL);
    b.after(Time::from_us(100));
    b.standby().after(SHORTEST);
    assert!(b.off());
    let clock = b.mcu.nets().wave(b.mcu.pad("PA2").unwrap()).clock();
    assert_eq!(clock.map(|clock| clock.frequency().as_hz()), Some(32_768));
}

/// The LSI stops in Shutdown (RM0444 rev 6 table 27), and so does the pin on a
/// revision B STM32G071 on a NUCLEO-G071RB, which the model does not follow.
#[test]
fn shutdown_with_lsco_on_the_lsi_is_refused() {
    let what = "Shutdown mode with the clock output LSCO on the LSI, which stops";
    let mut b = bench();
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_SHUTDOWN | DBP).set(RCC_CSR2, 1);
    b.after(Time::from_us(200)).set(RCC_BDCR, LSCOEN);
    assert_eq!(b.sleep(), refused("RCC", what));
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
    b.rtc_start();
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

/// The time from the RTCCLK edge, at 32 kHz from the LSI's start 80 µs after
/// `began` (DS12232 rev 5 table 42), to `woke`, which is shorter than its
/// period.
fn since_edge(began: Time, woke: Time) -> Time {
    Time::from_ps((woke - began - Time::from_us(80)).as_ps() % 31_250_000)
}

/// Each interrupt of the RTC wakes the chip from Standby as a wake-up pin does,
/// and sets WUFI until its flag is cleared, but no WUFx.
///
/// RM0444 rev 6 sections 4.3.10 and 4.4.5, and table 157: alarm A, alarm B and
/// the wakeup timer. DS12232 rev 5 table 34, tWUSTBY.
#[test]
fn an_rtc_interrupt_wakes_the_chip() {
    // The wakeup timer's flag rises on a falling edge of RTCCLK, half a
    // period after the rising one.
    let half = Time::from_ns(15_625);
    for (cr, flag, after_edge) in [
        (rtc::ALRAE | rtc::ALRAIE, rtc::ALRAF, Time::ZERO),
        (rtc::ALRBE | rtc::ALRBIE, rtc::ALRBF, Time::ZERO),
        (rtc::WUTE | rtc::WUTIE, rtc::WUTF, half),
    ] {
        let mut b = bench();
        let began = b.mcu.sim.now() + after_edge;
        // The alarms at 00:01:00, 7.5 ms on, and the wakeup timer after 257.5
        // periods, 8.05 ms.
        let alarm = rtc::MSK4 | 1 << 8;
        b.rtc_start().set(RTC + rtc::reg::ALRMAR, alarm).set(RTC + rtc::reg::ALRMBR, alarm);
        b.set(RTC + rtc::reg::WUTR, 15).set(RTC + rtc::reg::CR, cr);
        b.standby().after(Time::from_ms(6));
        assert!(b.off(), "{cr:#x}");
        b.after(Time::from_ms(3));
        assert!(!b.off(), "{cr:#x}");
        let took = since_edge(began, b.went("PA5", Level::High));
        assert!((Time::from_ns(14_500)..=Time::from_us(30)).contains(&took), "{took:?}");
        assert_eq!(b.pwr(reg::SR1), SBF | WUFI);
        assert_eq!(b.read(RTC + rtc::reg::SR), flag);
        b.set(PWR + reg::CR1, CR1_RESET | DBP).set(RTC + rtc::reg::SCR, flag);
        assert_eq!(b.pwr(reg::SR1), SBF);
    }
}

/// The wakeup timer wakes the chip from Standby again and again. An entry with
/// its flag still set is refused.
///
/// RM0444 rev 6 section 4.3.10: "at regular intervals". Section 4.3.8: "The RTC
/// flag corresponding to the chosen wake-up source [...] is cleared".
#[test]
fn the_wakeup_timer_wakes_the_chip_at_regular_intervals() {
    let mut b = bench();
    b.rtc_start().set(RTC + rtc::reg::WUTR, 15).set(RTC + rtc::reg::CR, rtc::WUTE | rtc::WUTIE);
    let mut woke = Vec::new();
    // The first time 257.5 periods of RTCCLK after WUTE, 8.05 ms.
    for _ in 0..3 {
        b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY | DBP).standby().after(Time::from_ms(9));
        assert!(!b.off());
        woke.push(b.went("PA5", Level::High));
        b.set(RCC_APBENR1, APB1).set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY | DBP);
        b.set(RTC + rtc::reg::SCR, rtc::WUTF);
    }
    // 256 periods of RTCCLK.
    assert_eq!([woke[1] - woke[0], woke[2] - woke[1]], [Time::from_ms(8); 2]);
    b.after(Time::from_ms(8));
    let what = "Stop, Standby or Shutdown mode with a flag of the RTC and its interrupt enable \
                set, which aborts the entry";
    assert_eq!(b.sleep(), refused("RTC", what));
}

/// The interrupt of TAMP wakes the chip from Standby, and TAMP's registers are
/// kept.
///
/// RM0444 rev 6 sections 4.3.8, 31.4 and 31.6.8, and table 163.
#[test]
fn tamp_wakes_the_chip_and_keeps_its_registers() {
    for overflows in [true, false] {
        let mut b = bench();
        b.rtc_start().set(RTC + rtc::reg::ICSR, rtc::INIT).after(Time::from_us(100));
        let date = if overflows { 0x0099_9231 } else { 0x0098_7231 };
        b.set(RTC + rtc::reg::TR, 0x0023_5950).set(RTC + rtc::reg::DR, date);
        b.set(RTC + rtc::reg::ICSR, 0);
        b.set(TAMP + tamp::reg::BKP0R + 16, 0x1234_5678).set(TAMP + tamp::reg::IER, tamp::ITAMP5);
        // The last second begins in 9 seconds of 125 µs.
        b.standby().after(Time::from_us(1_000));
        assert!(b.off());
        b.after(Time::from_ms(1));
        assert_eq!(b.off(), !overflows);
        if !overflows {
            b.wake();
        }
        assert_eq!(b.pwr(reg::SR1), SBF | if overflows { WUFI } else { 1 });
        assert_eq!(b.read(TAMP + tamp::reg::IER), tamp::ITAMP5);
        let (flag, kept) = if overflows { (tamp::ITAMP5, 0) } else { (0, 0x1234_5678) };
        assert_eq!(b.read(TAMP + tamp::reg::SR), flag);
        assert_eq!(b.read(TAMP + tamp::reg::BKP0R + 16), kept);
        if overflows {
            b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY | DBP);
            let what = "Stop, Standby or Shutdown mode with a flag of TAMP and its interrupt \
                        enable set, which aborts the entry";
            assert_eq!(b.sleep(), refused("TAMP", what));
        }
    }
}

/// A tamper input wakes the chip from Standby, through TAMP's interrupt on the
/// internal wake-up line, with WKUP1 on the same pin disabled.
///
/// RM0444 rev 6 sections 31.3.4 and 31.4, and table 163.
#[test]
fn a_tamper_input_wakes_the_chip() {
    let mut b = bench();
    b.set(PWR + reg::CR3, EIWUL).set(RCC_APBENR1, APB1 | 1 << 10);
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY | DBP);
    b.set(TAMP + tamp::reg::IER, 1 << 1).set(TAMP + tamp::reg::CR1, tamp::CR1_RESET | 1 << 1);
    b.standby().after(SHORTEST);
    b.wake();
    assert_eq!(b.pwr(reg::SR1), SBF | WUFI);
    assert_eq!(b.read(TAMP + tamp::reg::SR), 1 << 1);
}

/// The RTC does not wake the chip while EIWUL is clear, nor by a flag whose
/// interrupt is disabled.
///
/// RM0444 rev 6 section 4.4.3, EIWUL: "Enable internal wake-up line", and table
/// 157.
#[test]
fn the_rtc_needs_eiwul_and_its_interrupt_enabled_to_wake_the_chip() {
    for (eiwul, wutie) in [(0, rtc::WUTIE), (EIWUL, 0)] {
        let mut b = bench();
        b.rtc_start().set(PWR + reg::CR3, eiwul | 1);
        b.set(RTC + rtc::reg::WUTR, 15).set(RTC + rtc::reg::CR, rtc::WUTE | wutie);
        b.standby().after(Time::from_ms(20));
        assert!(b.off(), "{eiwul:#x}");
        b.wake();
        assert_eq!(b.pwr(reg::SR1), SBF | 1, "{eiwul:#x}: no WUFI");
        assert_eq!(b.read(RTC + rtc::reg::SR), rtc::WUTF);
    }
}

/// An interrupt of the RTC at any cycle around the entry into Standby wakes the
/// chip, or refuses the entry.
///
/// RM0444 rev 6 section 4.3.8.
#[test]
fn an_rtc_interrupt_as_the_chip_goes_into_standby_is_not_missed() {
    let ready = || {
        let mut b = bench();
        b.rtc_start().set(RTC + rtc::reg::WUTR, 15);
        b.set(RTC + rtc::reg::CR, rtc::WUTE | rtc::WUTIE);
        b.mcu.sim.allow(FindingKind::Erratum);
        b
    };
    let mut b = ready();
    b.standby().after(Time::from_ms(9));
    let rise = b.went("PA5", Level::High) - Time::from_us(16);
    let (mut woken, mut refusals) = (0, 0);
    for cycle in 0..80 {
        let mut b = ready();
        let wait = rise + Time::from_ps(cycle * 62_500) - b.mcu.sim.now();
        b.after(wait).set(GO, 1);
        if b.run(Time::from_us(40)).is_err() {
            refusals += 1;
        } else {
            // The SRAM has lost GO, unless the chip never went to Standby.
            assert!(!b.off(), "GO at cycle {cycle}");
            assert_eq!(b.read(GO), 0, "GO at cycle {cycle}");
            woken += 1;
        }
    }
    assert!(woken > 0 && refusals > 0, "{woken} woken, {refusals} refused");
}

/// Leaving Standby keeps RCC's reset flags and sets none.
///
/// Sources disagree. RM0444 rev 6 section 5.4.24: the flags "are only reset
/// upon power reset", and section 5.1.1 that leaving Standby is one. A revision
/// B STM32G071 on a NUCLEO-G071RB keeps SFTRSTF and PINRSTF through a wake by
/// the RTC (ENG-1147, 2026-12-24).
#[test]
fn leaving_standby_keeps_the_reset_flags() {
    let mut b = bench();
    assert_eq!(b.read(RCC_CSR2) >> 25, (PWRRSTF | PINRSTF) >> 25);
    b.standby().after(SHORTEST).wake();
    assert_eq!(b.read(RCC_CSR2) >> 25, (PWRRSTF | PINRSTF) >> 25);
}

/// REGLPS reads 1 as the chip wakes from Standby.
///
/// RM0444 rev 6 section 4.4.6: REGLPS tells "whether the low-power regulator is
/// ready after a power-on reset or Standby/Shutdown". A revision B STM32G071 on
/// a NUCLEO-G071RB reads PWR_SR2 as 0x0000_0180 from its first instructions
/// after a wake by the RTC (ENG-1147, 2026-12-24).
#[test]
fn reglps_is_set_as_the_chip_wakes_from_standby() {
    let mut b = bench();
    b.standby().after(SHORTEST).wake();
    assert_eq!(b.pwr(reg::SR2), FLASH_RDY | REGLPS);
}
