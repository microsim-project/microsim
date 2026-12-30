//! Tests of RCC_BDCR on the STM32U545, on the whole chip: RM0456 rev 7 sections
//! 11.4.7, 11.4.8 and 11.8.49 and DS14216 rev 5.

use microsim_core::Fault;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Square};
use microsim_core::units::Frequency;

use super::backup::*;
use super::tests::{chip, pass, read, refusal, with, write};
use super::*;
use crate::Param;
use crate::stm32u545::Standalone;
use crate::testing::crystal_place;

const PWR_DBPR: u32 = 0x4602_0828;
/// GPIOC's MODER.
const GPIOC_MODER: u32 = 0x4202_0800;

/// `mcu` with DBP set and the clock of GPIOC on.
pub fn unlocked(mut mcu: Standalone) -> Standalone {
    write(&mut mcu, reg::AHB3ENR, 1 << 31 | 1 << 2).unwrap();
    write(&mut mcu, reg::AHB2ENR1, 1 << 30 | 1 << 2).unwrap();
    mcu.write(PWR_DBPR, Size::Word, 1).unwrap();
    mcu
}

/// The chip with a crystal of `hz` on PC14 and PC15 that starts in 1 ms.
fn with_crystal(hz: u64) -> Standalone {
    let mut mcu = unlocked(chip());
    crystal_place(&mut mcu, ["PC14", "PC15"], hz, Time::from_ms(1));
    mcu
}

/// The chip with the LSE ready.
fn on_lse() -> Standalone {
    let mut mcu = with_crystal(32_768);
    bdcr_write(&mut mcu, LSEON).unwrap();
    pass(&mut mcu, Time::from_us(1010));
    assert_eq!(read(&mut mcu, reg::BDCR), LSEON | LSERDY);
    mcu
}

pub fn bdcr_write(mcu: &mut Standalone, value: u32) -> Result<(), Fault> {
    write(mcu, reg::BDCR, value)
}

/// RM0456 rev 7 section 11.8.49: "After LSEON is cleared, this LSERDY bit goes
/// low after six external low-speed oscillator clock cycles", which are 183 µs.
#[test]
fn lserdy_follows_the_crystal_and_drops_six_cycles_after_lseon() {
    let mut mcu = with_crystal(32_768);
    write(&mut mcu, reg::CIER, LSERDYF).unwrap();
    bdcr_write(&mut mcu, LSEON).unwrap();
    pass(&mut mcu, Time::from_us(990));
    assert_eq!((read(&mut mcu, reg::BDCR), read(&mut mcu, reg::CIFR)), (LSEON, 0));
    pass(&mut mcu, Time::from_us(20));
    assert_eq!(read(&mut mcu, reg::BDCR), LSEON | LSERDY);
    assert_eq!(read(&mut mcu, reg::CIFR), LSERDYF);
    bdcr_write(&mut mcu, 0).unwrap();
    pass(&mut mcu, Time::from_us(180));
    assert_eq!(read(&mut mcu, reg::BDCR), LSERDY);
    let what = "switching the LSE on again before its ready flag drops";
    assert_eq!(bdcr_write(&mut mcu, LSEON), refusal(what));
    pass(&mut mcu, Time::from_us(10));
    assert_eq!(read(&mut mcu, reg::BDCR), 0);
}

/// RM0456 rev 7 section 11.4.7: "The LSE crystal is a 32.768 kHz" one.
#[test]
fn the_lse_needs_its_crystal() {
    let missing = "the LSE on a board without an LSE crystal (RCC_BDCR LSEON)";
    assert_eq!(bdcr_write(&mut unlocked(chip()), LSEON), refusal(missing));
    let fault = bdcr_write(&mut with_crystal(38_000), LSEON).unwrap_err().to_string();
    assert!(fault.contains("a crystal of another frequency than the LSE's 32.768 kHz"), "{fault}");
}

/// RM0456 rev 7 section 13.3.13: while LSEON is set, the oscillator "takes
/// control of its associated pins".
#[test]
fn the_lse_has_its_pins_while_it_runs() {
    let mut mcu = on_lse();
    let moder = mcu.read(GPIOC_MODER, Size::Word).unwrap();
    let output = moder & !(0b11 << 28) | 1 << 28;
    let fault = mcu.write(GPIOC_MODER, Size::Word, output).unwrap_err().to_string();
    assert!(fault.contains("a change of a GPIO pin that the LSE has while it runs"), "{fault}");
    bdcr_write(&mut mcu, 0).unwrap();
    mcu.write(GPIOC_MODER, Size::Word, output).unwrap();
}

/// RM0456 rev 7 section 11.8.49: LSESYSRDY "is set after two LSE clock cycles",
/// 61 µs, and "The LSE clock must be already enabled and stable".
#[test]
fn lsesysrdy_rises_two_cycles_after_lsesysen() {
    let mut mcu = with_crystal(32_768);
    let what = "setting RCC_BDCR's LSESYSEN before LSERDY is set";
    assert_eq!(bdcr_write(&mut mcu, LSEON | LSESYSEN), refusal(what));
    let mut mcu = on_lse();
    bdcr_write(&mut mcu, LSEON | LSESYSEN).unwrap();
    pass(&mut mcu, Time::from_us(60));
    assert_eq!(read(&mut mcu, reg::BDCR), LSEON | LSERDY | LSESYSEN);
    pass(&mut mcu, Time::from_us(2));
    assert_eq!(read(&mut mcu, reg::BDCR), LSEON | LSERDY | LSESYSEN | LSESYSRDY);
    bdcr_write(&mut mcu, LSEON).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR), LSEON | LSERDY);
}

/// RM0456 rev 7 section 11.8.49: LSEBYP, LSEDRV and LSEGFON "can be written
/// only when" the LSE "is disabled (LSEON = 0 and LSERDY = 0)".
#[test]
fn the_settings_of_the_lse_stay_while_it_runs() {
    let what = "a change of RCC_BDCR's LSEBYP, LSEDRV or LSEGFON before LSEON and LSERDY are clear";
    for setting in [LSEDRV, LSEGFON] {
        let mut mcu = with_crystal(32_768);
        bdcr_write(&mut mcu, setting).unwrap();
        bdcr_write(&mut mcu, setting | LSEON).unwrap();
        assert_eq!(read(&mut mcu, reg::BDCR), setting | LSEON);
        assert_eq!(bdcr_write(&mut mcu, LSEON), refusal(what), "LSEON is set");
        pass(&mut mcu, Time::from_us(1010));
        assert_eq!(read(&mut mcu, reg::BDCR), setting | LSEON | LSERDY);
        bdcr_write(&mut mcu, setting).unwrap();
        assert_eq!(bdcr_write(&mut mcu, 0), refusal(what), "LSERDY is still set");
    }
    assert_eq!(bdcr_write(&mut on_lse(), LSEON | LSEBYP), refusal(what));
}

/// The chip with a clock of `hz` on PC14.
pub fn with_clock(hz: u64) -> (Standalone, DriverId) {
    let mut mcu = unlocked(chip());
    let (rails, net) = (mcu.rails, mcu.pad("PC14").unwrap());
    let mut u2 = mcu.sim.component_build("U2", None).on(rails);
    let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
    mcu.sim.drive(driver, clock(hz));
    (mcu, driver)
}

pub fn clock(hz: u64) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), Time::from_ns(7)))
}

/// The clock on PA2, LSCO's pin, in hertz.
fn lsco_hz(mcu: &Standalone) -> Option<u64> {
    let clock = mcu.nets().wave(mcu.pad("PA2").unwrap()).clock()?;
    Some(clock.frequency().as_hz())
}

/// RM0456 rev 7 section 11.4.7: with LSEBYP and LSEON, the external clock
/// "must drive the OSC32_IN pin while the OSC32_OUT pin can be used as GPIO".
/// It goes on over a reset, as section 11.8.49 has it.
#[test]
fn a_bypassed_lse_is_the_clock_on_osc32_in() {
    let (mut mcu, _) = with_clock(20_000);
    let on = LSEBYP | LSEON;
    bdcr_write(&mut mcu, on).unwrap();
    // The first rising edge is at most a period, 50 µs, away.
    pass(&mut mcu, Time::from_us(51));
    assert_eq!(read(&mut mcu, reg::BDCR), on | LSERDY);
    let moder = mcu.read(GPIOC_MODER, Size::Word).unwrap();
    mcu.write(GPIOC_MODER, Size::Word, moder & !(0b11 << 30) | 1 << 30).unwrap();
    let fault = mcu.write(GPIOC_MODER, Size::Word, 0).unwrap_err().to_string();
    assert!(fault.contains("a change of a GPIO pin that the LSE has while it runs"), "{fault}");
    // Two cycles are 100 µs.
    bdcr_write(&mut mcu, on | LSESYSEN).unwrap();
    pass(&mut mcu, Time::from_us(98));
    assert_eq!(read(&mut mcu, reg::BDCR), on | LSESYSEN | LSERDY);
    pass(&mut mcu, Time::from_us(3));
    let on = on | LSESYSEN | LSCOEN | LSCOSEL;
    bdcr_write(&mut mcu, on).unwrap();
    pass(&mut mcu, Time::from_us(200));
    assert_eq!(lsco_hz(&mcu), Some(20_000));
    mcu.reset(Reset::Software).unwrap();
    pass(&mut mcu, Time::from_us(200));
    assert_eq!(read(&mut mcu, reg::BDCR), on | LSERDY | LSESYSRDY);
    assert_eq!(lsco_hz(&mcu), Some(20_000));
}

/// DS14216 rev 5 table 79: fLSE_ext is 5 to 40 kHz. RM0456 rev 7 section
/// 11.4.7: "In this mode, an external clock source must be provided."
#[test]
fn a_bypassed_lse_takes_5_to_40_khz() {
    for (hz, takes) in [(4_999, false), (5_000, true), (40_000, true), (40_001, false)] {
        let result = bdcr_write(&mut with_clock(hz).0, LSEBYP | LSEON);
        let fault = result.err().map(|fault| fault.to_string());
        let what = "a clock on the LSE's pin outside the datasheet's range (RCC_BDCR LSEBYP)";
        assert_eq!(fault.is_none(), takes, "{hz} Hz: {fault:?}");
        assert!(fault.is_none_or(|fault| fault.contains(what)));
    }
    let what = "the LSE bypass without a clock on its pin (RCC_BDCR LSEBYP and LSEON)";
    assert_eq!(bdcr_write(&mut with_crystal(32_768), LSEBYP | LSEON), refusal(what));
}

/// The manual does not say what becomes of the chip when the clock changes, but
/// for the clock security system. The clock may stop once LSEON is clear.
#[test]
fn a_change_of_the_clock_on_osc32_in_is_a_fault() {
    let changed = "a change of the clock on the LSE's pin while LSEON is set";
    for resets in [false, true] {
        for drive in [Drive::Low, clock(30_000)] {
            let (mut mcu, driver) = with_clock(32_768);
            bdcr_write(&mut mcu, LSEBYP | LSEON).unwrap();
            pass(&mut mcu, Time::from_us(100));
            if resets {
                mcu.reset(Reset::Software).unwrap();
                pass(&mut mcu, Time::from_us(100));
            }
            mcu.sim.drive(driver, drive);
            let until = mcu.now() + Time::from_us(1);
            assert_eq!(mcu.advance_to(until), refusal(changed), "{drive:?}, {resets}");
        }
    }
    let (mut mcu, driver) = with_clock(32_768);
    bdcr_write(&mut mcu, LSEBYP | LSEON).unwrap();
    bdcr_write(&mut mcu, LSEBYP).unwrap();
    mcu.sim.drive(driver, Drive::Low);
    pass(&mut mcu, Time::from_us(100));
}

/// RM0456 rev 7 section 11.4.8: the LSI's frequency "is either 32 kHz or 250 Hz
/// depending on LSIPREDIV". DS14216 rev 5 table 86 has the same start-up time
/// for both.
#[test]
fn lsiprediv_has_the_lsi_run_at_250_hz() {
    let mut mcu = unlocked(chip());
    let on = LSION | LSIPREDIV;
    bdcr_write(&mut mcu, on).unwrap();
    pass(&mut mcu, Time::from_us(231));
    assert_eq!(read(&mut mcu, reg::BDCR), on | LSIRDY);
    bdcr_write(&mut mcu, on | LSCOEN).unwrap();
    pass(&mut mcu, Time::from_ms(10));
    assert_eq!(lsco_hz(&mcu), Some(250));
    mcu.reset(Reset::Software).unwrap();
    pass(&mut mcu, Time::from_ms(10));
    assert_eq!(lsco_hz(&mcu), Some(250), "after a reset");
}

/// The watchdog counts the divided LSI: 4 × 10 of its cycles are 160 ms, after
/// up to three cycles for the refresh (RM0456 rev 7 table 625).
#[test]
fn the_iwdg_counts_the_divided_lsi() {
    const IWDG: u32 = 0x4000_3000;
    const IWDGRSTF: u32 = 1 << 29;
    let mut mcu = unlocked(chip());
    bdcr_write(&mut mcu, LSIPREDIV).unwrap();
    for (offset, value) in [(0, 0xCCCC), (0, 0x5555), (8, 9)] {
        mcu.write(IWDG + offset, Size::Word, value).unwrap();
    }
    pass(&mut mcu, Time::from_ms(30));
    mcu.write(IWDG, Size::Word, 0xAAAA).unwrap();
    pass(&mut mcu, Time::from_ms(155));
    assert_eq!(read(&mut mcu, reg::CSR) & IWDGRSTF, 0);
    pass(&mut mcu, Time::from_ms(25));
    assert_eq!(read(&mut mcu, reg::CSR) & IWDGRSTF, IWDGRSTF);
}

/// RM0456 rev 7 section 11.8.49: LSIPREDIV "can be written only when the LSI is
/// disabled (LSION = 0 and LSIRDY = 0)", and "cannot be changed if the LSI is
/// used by the IWDG or by the RTC".
#[test]
fn lsiprediv_stays_while_the_lsi_runs() {
    let what = "a change of RCC_BDCR's LSIPREDIV before the LSI and LSIRDY are off";
    let mut mcu = unlocked(chip());
    bdcr_write(&mut mcu, LSION).unwrap();
    assert_eq!(bdcr_write(&mut mcu, LSION | LSIPREDIV), refusal(what));
    pass(&mut mcu, Time::from_us(300));
    bdcr_write(&mut mcu, 0).unwrap();
    assert_eq!(bdcr_write(&mut mcu, LSIPREDIV), refusal(what), "LSIRDY is still set");
    pass(&mut mcu, Time::from_us(100));
    let on_rtc = RTCSEL_LSI | RTCEN;
    bdcr_write(&mut mcu, on_rtc | LSIPREDIV).unwrap();
    assert_eq!(bdcr_write(&mut mcu, on_rtc), refusal(what));
    // A backup domain reset stops the LSI and clears LSIPREDIV.
    bdcr_write(&mut mcu, on_rtc | LSIPREDIV | BDRST).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(read(&mut mcu, reg::BDCR), BDRST);
    bdcr_write(&mut mcu, LSION).unwrap();
    pass(&mut mcu, Time::from_us(300));
    bdcr_write(&mut mcu, LSION | LSCOEN).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(lsco_hz(&mcu), Some(32_000));
}

/// DS14216 rev 5 table 86: tSU(LSI) is 230 µs, and at most 260. RM0456 rev 7
/// section 11.8.49: "After LSION is cleared, LSIRDY goes low after three
/// internal low-speed oscillator clock cycles", which are 92 to 96 µs.
#[test]
fn lsirdy_follows_tsu_and_drops_three_cycles_after_lsion() {
    for (param, us) in [(Param::Typical, 230), (Param::Maximum, 260)] {
        let mut mcu = unlocked(with(param));
        write(&mut mcu, reg::CIER, LSIRDYF).unwrap();
        bdcr_write(&mut mcu, LSION).unwrap();
        pass(&mut mcu, Time::from_us(us - 1));
        assert_eq!((read(&mut mcu, reg::BDCR), read(&mut mcu, reg::CIFR)), (LSION, 0));
        pass(&mut mcu, Time::from_us(2));
        assert_eq!(read(&mut mcu, reg::BDCR), LSION | LSIRDY);
        assert_eq!(read(&mut mcu, reg::CIFR), LSIRDYF);
        bdcr_write(&mut mcu, 0).unwrap();
        pass(&mut mcu, Time::from_us(90));
        assert_eq!(read(&mut mcu, reg::BDCR), LSIRDY);
        pass(&mut mcu, Time::from_us(7));
        assert_eq!(read(&mut mcu, reg::BDCR), 0);
    }
}

/// RM0456 rev 7 section 11.8.49: "Any internal or external reset does not have
/// any effect on these bits." A power-on reset is one of the backup domain too
/// (section 11.3.3).
#[test]
fn the_low_speed_clocks_run_on_over_a_reset() {
    let mut mcu = on_lse();
    let on = LSEON | LSESYSEN | LSION;
    bdcr_write(&mut mcu, on).unwrap();
    pass(&mut mcu, Time::from_us(300));
    let ready = on | LSERDY | LSESYSRDY | LSIRDY;
    assert_eq!(read(&mut mcu, reg::BDCR), ready);
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR), ready);
    // DBP is clear again.
    bdcr_write(&mut mcu, 0).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR), ready);
    let mut mcu = unlocked(mcu);
    bdcr_write(&mut mcu, 0).unwrap();
    pass(&mut mcu, Time::from_us(200));
    assert_eq!(read(&mut mcu, reg::BDCR), 0, "they still stop");
    bdcr_write(&mut mcu, LSION).unwrap();
    mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR), 0);
}

/// RM0456 rev 7 section 11.8.49: BDRST resets "the entire backup domain", until
/// it is cleared.
#[test]
fn bdrst_resets_rcc_bdcr() {
    let mut mcu = on_lse();
    let what = "a backup domain reset while the LSE runs or LSERDY is set";
    assert_eq!(bdcr_write(&mut mcu, LSEON | BDRST), refusal(what));
    let mut mcu = unlocked(chip());
    bdcr_write(&mut mcu, LSEDRV | LSION).unwrap();
    pass(&mut mcu, Time::from_us(300));
    bdcr_write(&mut mcu, LSEDRV | LSION | BDRST).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(read(&mut mcu, reg::BDCR), BDRST, "the LSI has stopped");
    bdcr_write(&mut mcu, 0).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR), 0);
}

#[test]
fn what_rcc_bdcr_does_not_model_is_refused() {
    let mut mcu = unlocked(chip());
    for (value, what) in [(1 << 10, RESERVED), (1 << 31, RESERVED)] {
        assert_eq!(bdcr_write(&mut mcu, value), refusal(what), "{value:#x}");
    }
}

/// RM0456 rev 7 section 11.8.49: "Once the RTC and TAMP clock source has been
/// selected, it cannot be changed anymore unless the backup domain is reset".
#[test]
fn rtcsel_stays_until_a_backup_domain_reset() {
    let mut mcu = unlocked(chip());
    bdcr_write(&mut mcu, RTCSEL_LSI).unwrap();
    let what = "a change of RCC_BDCR's RTCSEL once set, which only a backup domain reset or a \
                failure of the LSE allows";
    for value in [0, RTCSEL_LSE, RTCSEL] {
        assert_eq!(bdcr_write(&mut mcu, value), refusal(what), "{value:#X}");
    }
    bdcr_write(&mut mcu, BDRST).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR), BDRST);
    bdcr_write(&mut mcu, RTCSEL_LSE).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR), RTCSEL_LSE);
}

/// RM0456 rev 7 section 11.8.49: LSIRDY "is set when the LSI is used by IWDG or
/// RTC, even if LSION = 0". RTCSEL alone does not use it.
#[test]
fn rtcen_runs_the_lsi_if_rtcsel_selects_it() {
    let mut mcu = unlocked(chip());
    bdcr_write(&mut mcu, RTCSEL_LSI).unwrap();
    pass(&mut mcu, Time::from_us(300));
    assert_eq!(read(&mut mcu, reg::BDCR), RTCSEL_LSI);
    bdcr_write(&mut mcu, RTCSEL_LSI | RTCEN).unwrap();
    pass(&mut mcu, Time::from_us(229));
    assert_eq!(read(&mut mcu, reg::BDCR), RTCSEL_LSI | RTCEN);
    pass(&mut mcu, Time::from_us(2));
    assert_eq!(read(&mut mcu, reg::BDCR), RTCSEL_LSI | RTCEN | LSIRDY);
    // LSION takes no start of its own, and leaves the LSI to the RTC.
    bdcr_write(&mut mcu, RTCSEL_LSI | RTCEN | LSION).unwrap();
    bdcr_write(&mut mcu, RTCSEL_LSI | RTCEN).unwrap();
    pass(&mut mcu, Time::from_us(200));
    assert_eq!(read(&mut mcu, reg::BDCR), RTCSEL_LSI | RTCEN | LSIRDY);
    bdcr_write(&mut mcu, RTCSEL_LSI).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(read(&mut mcu, reg::BDCR), RTCSEL_LSI);
}

/// RM0456 rev 7 section 11.8.49: "After LSION is cleared, LSIRDY goes low after
/// three internal low-speed oscillator clock cycles", which are 94 µs. An LSI
/// that is asked for before starts then, as the model has it.
#[test]
fn an_lsi_that_is_asked_for_again_starts_as_lsirdy_drops() {
    for again in [LSION, RTCSEL_LSI | RTCEN] {
        let mut mcu = unlocked(chip());
        bdcr_write(&mut mcu, LSION).unwrap();
        pass(&mut mcu, Time::from_us(300));
        // A backup domain reset clears LSION.
        bdcr_write(&mut mcu, BDRST).unwrap();
        bdcr_write(&mut mcu, 0).unwrap();
        bdcr_write(&mut mcu, again).unwrap();
        for (us, ready) in [(90, LSIRDY), (10, 0), (220, 0), (10, LSIRDY)] {
            pass(&mut mcu, Time::from_us(us));
            assert_eq!(read(&mut mcu, reg::BDCR), again | ready);
        }
    }
}
