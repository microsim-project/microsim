//! Shutdown tests, on a whole STM32C031 and a whole STM32G071, with the bench
//! of the Standby tests.

use microsim_core::param::Param;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::{Component, ComponentFault, Fault};

use super::standby_testing::{
    Bench, DBG_CR, GO, IWDG, LAST, PWR, RCC_CR, RCC_CSR1, RCC_CSR2, RTC, on,
};
use super::standby_tests::refused;
use super::*;
use crate::rcc::{IWDGRSTF, PINRSTF, PWRRSTF};
use crate::testing::crystal_place;
use crate::{Config, Description, rtc, stm32c031, stm32g071};

/// The chips, with the typical and the longest wake-up time.
///
/// DS13867 rev 4 table 36 and DS12232 rev 5 table 34, tWUSHDN.
fn both() -> [(&'static Description, Time, Time); 2] {
    [
        (stm32c031::device(), Time::from_us(385), Time::from_us(466)),
        (stm32g071::device(), Time::from_us(258), Time::from_us(340)),
    ]
}

/// The chip of `config`, whose deep sleep is Shutdown.
fn with(config: Config) -> Bench {
    let mut b = on(config);
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_SHUTDOWN);
    b
}

fn bench(device: &'static Description) -> Bench {
    with(Config::new(device))
}

impl Bench {
    /// Wake the chip from Shutdown by PA0.
    fn wake_up(&mut self) -> &mut Self {
        self.press();
        self.after(Time::from_us(500));
        assert!(!self.off(), "the chip runs");
        self
    }
}

/// A wake-up pin wakes the chip in the time that the datasheet gives.
#[test]
fn a_wake_up_pin_wakes_the_chip_in_the_time_the_datasheet_gives() {
    for (device, typical, longest) in both() {
        let mut b = bench(device);
        b.standby().after(Time::from_ms(5));
        assert!(b.off(), "nothing woke the chip");
        let pressed = b.press();
        b.after(Time::from_us(500));
        let took = b.went("PA5", Level::High) - pressed;
        assert!((typical..=longest).contains(&took), "{}: {took:?}", device.name);
    }
}

/// Every value of LPMS from 0b100 is Shutdown.
///
/// RM0490 rev 6 section 5.4.1 and RM0444 rev 6 section 4.4.1: "1XX: Shutdown
/// mode".
#[test]
fn lpms_from_4_to_7_is_shutdown() {
    for lpms in 0b100..=0b111 {
        let mut b = bench(stm32c031::device());
        b.set(PWR + reg::CR1, CR1_RESET | lpms).standby().wake_up();
        assert_eq!(b.pwr(reg::SR1), 0, "{lpms:#b}: not Standby, which sets SBF");
    }
}

/// The chip leaves Shutdown with a power-on reset: every register goes back,
/// those of PWR that Standby keeps among them, and the SRAM is lost, whatever
/// RRS says.
///
/// RM0490 rev 6 section 6.1.1: "When exiting Shutdown mode, the brown-out reset
/// is generated, resetting all registers." RM0444 rev 6 section 4.3.9: "All
/// registers (except for the ones in the RTC domain), the WUFx bits in PWR_SR1
/// register inclusive, are reset upon wake-up from Shutdown."
#[test]
fn everything_is_lost() {
    for (device, ..) in both() {
        let c0 = device.name.starts_with("STM32C0");
        let mut b = bench(device);
        let cr = b.read(RCC_CR);
        b.set(RCC_CR, cr | 1 << 11).set(LAST, 0x1234_5678).set(DBG_CR, 1 << 1);
        b.set(RCC_CSR2, 1 << 23); // RMVF
        b.set(PWR + reg::CR4, 1 << 3).set(PWR + reg::PUCRB, 1);
        b.set(PWR + reg::CR3, EIWUL | 1 | if c0 { 0 } else { RRS });
        if c0 {
            b.set(PWR + reg::BKP0R, 0xCAFE);
        }
        b.standby().wake_up();
        assert_eq!(b.read(RCC_CR), cr);
        assert_eq!((b.read(GO), b.read(LAST)), (0, 0), "{}", device.name);
        for (offset, reset) in [
            (reg::CR1, CR1_RESET),
            (reg::CR3, CR3_RESET),
            (reg::CR4, 0),
            (reg::SR1, 0),
            (reg::PUCRB, 0),
        ] {
            assert_eq!(b.pwr(offset), reset, "{} {offset:#x}", device.name);
        }
        if c0 {
            assert_eq!(b.pwr(reg::BKP0R), 0);
        }
        assert_eq!(b.read(DBG_CR), 0);
        assert_eq!(b.read(RCC_CSR2) >> 25, (PWRRSTF | PINRSTF) >> 25, "{}", device.name);
    }
}

/// PWR's pulls hold the pins in Shutdown, and end with it.
///
/// RM0490 rev 6 note 10 of table 27: the configuration "is lost when exiting
/// Shutdown mode".
#[test]
fn the_pulls_end_with_shutdown() {
    for (device, ..) in both() {
        let mut b = bench(device);
        b.set(PWR + reg::PUCRA, 1 << 6).set(PWR + reg::CR3, APC | EIWUL | 1);
        b.standby().after(Time::from_ms(1));
        assert_eq!(b.level("PA6"), Level::High);
        b.press();
        b.after(Time::from_us(10));
        assert!(b.off(), "the chip still wakes");
        assert_eq!(b.level("PA6"), Level::Floating);
    }
}

/// NRST ends Shutdown, with the flags of a power-on reset.
///
/// RM0490 rev 6 section 5.3.2: "The device exits any low-power mode upon
/// external reset on NRST pin."
#[test]
fn nrst_ends_shutdown() {
    for (device, ..) in both() {
        let mut b = bench(device);
        b.set(RCC_CSR2, 1 << 23).standby();
        b.mcu.drive(b.nrst, Drive::Low);
        b.after(Time::from_us(100));
        assert!(b.off(), "NRST holds it");
        b.mcu.drive(b.nrst, Drive::HighZ);
        b.after(Time::from_us(10));
        assert!(!b.off());
        assert_eq!(b.pwr(reg::SR1), 0);
        assert_eq!(b.read(RCC_CSR2) >> 25, (PWRRSTF | PINRSTF) >> 25, "{}", device.name);
    }
}

/// NRST is driven low while the chip wakes.
///
/// RM0490 rev 6 section 6.1.2, and RM0444 rev 6 section 5.1.2: "Upon power-on
/// reset or wake-up from Standby or Shutdown mode".
#[test]
fn nrst_is_driven_low_while_the_chip_wakes() {
    for (device, typical, _) in both() {
        let mut b = bench(device);
        b.standby();
        assert_eq!(b.level("PF2"), Level::High);
        b.press();
        b.after(typical - Time::from_us(5));
        assert_eq!(b.level("PF2"), Level::Low);
        b.after(Time::from_us(10));
        assert_eq!(b.level("PF2"), Level::High);
    }
}

/// tWUSHDN is a parameter of the chip, which holds NRST low until it has
/// passed.
///
/// DS13867 rev 4 table 36 and DS12232 rev 5 table 34, at most.
#[test]
fn a_slow_chip_takes_the_longest_time_to_wake() {
    for (device, _, most) in both() {
        let mut b = with(Config::new(device).param("tWUSHDN", Param::Maximum).unwrap());
        b.standby();
        b.press();
        b.after(most - Time::from_us(5));
        assert_eq!(b.level("PF2"), Level::Low);
        b.after(Time::from_us(10));
        assert_eq!(b.level("PF2"), Level::High);
    }
}

/// The watchdog stops in Shutdown and does not wake the chip. One that software
/// started stays off after it, and a hardware watchdog starts anew.
///
/// RM0490 rev 6 table 27, IWDG and LSI, and section 22.3.3.
#[test]
fn the_watchdog_stops_in_shutdown() {
    for (device, ..) in both() {
        for hardware in [false, true] {
            let option = if hardware { 0 } else { 1 };
            let mut b = with(Config::new(device).option("IWDG_SW", option));
            b.set(IWDG, 0xCCCC).set(RCC_CSR2, 1 << 23).standby().after(Time::from_ms(1100));
            assert!(b.off(), "{} {hardware}", device.name);
            b.wake_up();
            b.after(Time::from_ms(510));
            assert_eq!(b.read(RCC_CSR2) & IWDGRSTF, 0, "{} {hardware}", device.name);
            b.after(Time::from_ms(5));
            assert_eq!(b.read(RCC_CSR2) & IWDGRSTF != 0, hardware, "{}", device.name);
        }
    }
}

/// The G071's LSE runs on in Shutdown, and RCC_BDCR is kept. The C031 loses
/// both.
///
/// RM0444 rev 6 section 5.1.1: "all registers except those in the RTC domain",
/// and table 27. RM0490 rev 6 table 27.
#[test]
fn only_the_g071_keeps_the_rtc_domain() {
    const LSE: u32 = 0b11; // LSEON and LSERDY
    for (device, ..) in both() {
        let g0 = device.name.starts_with("STM32G0");
        let mut b = bench(device);
        crystal_place(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
        let dbp = if g0 { DBP } else { 0 };
        b.set(PWR + reg::CR1, CR1_RESET | LPMS_SHUTDOWN | dbp).set(RCC_CSR1, 1);
        b.after(Time::from_ms(200));
        assert_eq!(b.read(RCC_CSR1), LSE, "{}", device.name);
        b.standby().wake_up();
        assert_eq!(b.read(RCC_CSR1), if g0 { LSE } else { 0 }, "{}", device.name);
    }
}

/// The G071's RTC on the LSE wakes the chip from Shutdown, and keeps its
/// calendar and its flag, for which WUFI is set.
///
/// RM0444 rev 6 sections 4.3.9, 4.3.10 and 30.4. DS12232 rev 5 table 34,
/// tWUSHDN.
#[test]
fn the_g071s_rtc_wakes_the_chip() {
    let (device, typical, longest) = both()[1];
    let mut b = bench(device);
    crystal_place(&mut b.mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_SHUTDOWN | DBP);
    b.set(RCC_CSR1, 1 << 15 | 0b01 << 8 | 1).after(Time::from_ms(200));
    for key in [rtc::KEY1, rtc::KEY2] {
        b.set(RTC + rtc::reg::WPR, key);
    }
    b.set(RTC + rtc::reg::ICSR, rtc::INIT).after(Time::from_ms(1));
    b.set(RTC + rtc::reg::TR, 0x0012_3456).set(RTC + rtc::reg::ICSR, 0);
    // A second is 32768 periods, of which a cycle of ck_wut is 16.
    b.set(RTC + rtc::reg::WUTR, 2047).set(RTC + rtc::reg::CR, rtc::WUTE);
    b.after(Time::from_ms(1_100));
    assert_eq!(b.read(RTC + rtc::reg::SR), rtc::WUTF);
    b.set(RTC + rtc::reg::SCR, rtc::WUTF).set(RTC + rtc::reg::CR, rtc::WUTE | rtc::WUTIE);
    b.standby().after(Time::from_ms(800));
    assert!(b.off());
    b.after(Time::from_ms(300));
    assert!(!b.off(), "the chip runs");
    assert_eq!(b.pwr(reg::SR1), WUFI, "not SBF");
    assert_eq!(b.read(RTC + rtc::reg::SR), rtc::WUTF);
    let woke = b.went("PA5", Level::High);
    b.after(Time::from_ms(1));
    let time = b.read(RTC + rtc::reg::TR);
    assert!((0x0012_3457..=0x0012_3458).contains(&time), "{time:#x}");

    // The next one, from the same edges, tells how long the wake-up took.
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_SHUTDOWN | DBP);
    b.set(RTC + rtc::reg::SCR, rtc::WUTF);
    b.after(woke + Time::from_ms(1_000) - typical - Time::from_us(20) - b.mcu.sim.now());
    let mut before = b.mcu.sim.now();
    while b.read(RTC + rtc::reg::SR) == 0 {
        b.after(Time::from_us(1));
        before = b.mcu.sim.now();
    }
    let took = woke + Time::from_ms(1_000) - before + Time::from_us(1);
    assert!((typical..=longest).contains(&took), "{took:?}");
}

/// The G071's RTC on the LSI, which stops in Shutdown while the RTC domain runs
/// on, is refused.
///
/// RM0444 rev 6 table 27.
#[test]
fn the_g071s_rtc_on_the_lsi_is_refused() {
    let mut b = bench(stm32g071::device());
    b.set(PWR + reg::CR1, CR1_RESET | LPMS_SHUTDOWN | DBP);
    b.set(RCC_CSR2, 1).after(Time::from_ms(1)).set(RCC_CSR1, 1 << 15 | 0b10 << 8);
    let fault = Fault::Component {
        component: Component { reference: "U1".into(), value: Some(stm32g071::PART.into()) },
        fault: ComponentFault::Peripheral {
            peripheral: "RCC".into(),
            fault: PeripheralFault::Unmodelled {
                what: "Shutdown mode with the RTC on the LSI, which stops",
            },
        },
    };
    assert_eq!(b.sleep(), Err(fault));
}

/// The C031's RTC loses its supply in Shutdown, so its clock does not matter.
///
/// RM0490 rev 6 table 27.
#[test]
fn the_c031s_rtc_on_the_lsi_goes_off_with_it() {
    let mut b = bench(stm32c031::device());
    b.set(RCC_CSR2, 1).after(Time::from_ms(1)).set(RCC_CSR1, 1 << 15 | 0b10 << 8);
    assert_eq!(b.read(RCC_CSR1), 1 << 15 | 0b10 << 8);
    b.standby().wake_up();
    assert_eq!(b.read(RCC_CSR1), 0);
}

/// The ports let go of the pins, those of the debug port included, which have
/// pulls out of reset.
///
/// RM0490 rev 6 table 39 and section 8.3.1.
#[test]
fn the_debug_pins_lose_their_pulls() {
    for (device, ..) in both() {
        let mut b = bench(device);
        assert_eq!((b.level("PA13"), b.level("PA14")), (Level::High, Level::Low));
        b.standby();
        assert_eq!((b.level("PA13"), b.level("PA14")), (Level::Floating, Level::Floating));
        b.wake_up();
        assert_eq!((b.level("PA13"), b.level("PA14")), (Level::High, Level::Low));
    }
}

/// A wake-up flag that is set aborts the entry, which is refused.
///
/// RM0490 rev 6 table 28.
#[test]
fn a_wake_up_flag_refuses_the_entry() {
    let mut b = bench(stm32c031::device());
    b.press();
    b.after(Time::from_us(1));
    let what =
        "Standby or Shutdown mode with a wake-up flag set in PWR_SR1, which aborts the entry";
    let result: Result<Stop, Fault> = b.sleep();
    assert_eq!(result, refused("PWR", what));
}

/// Standby and Shutdown can follow each other. Shutdown clears SBF, whatever
/// ends it.
///
/// RM0490 rev 6 section 6.1.1.
#[test]
fn shutdown_after_standby_clears_sbf() {
    for by_nrst in [false, true] {
        let mut b = bench(stm32c031::device());
        b.set(PWR + reg::CR1, CR1_RESET | LPMS_STANDBY).standby().wake_up();
        assert_eq!(b.pwr(reg::SR1), SBF | 1);
        b.mcu.drive(b.pa0, Drive::Low);
        b.after(Time::from_us(1)).set(PWR + reg::SCR, 1);
        b.set(PWR + reg::CR1, CR1_RESET | LPMS_SHUTDOWN).standby();
        if by_nrst {
            b.mcu.drive(b.nrst, Drive::Low);
            b.after(Time::from_us(100));
            b.mcu.drive(b.nrst, Drive::HighZ);
            b.after(Time::from_us(10));
        } else {
            b.wake_up();
        }
        assert_eq!(b.pwr(reg::SR1), 0, "by NRST: {by_nrst}");
    }
}
