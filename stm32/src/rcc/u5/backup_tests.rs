//! Tests of RCC_BDCR on the STM32U545, on the whole chip: RM0456 rev 7 sections
//! 11.4.7, 11.4.8 and 11.8.49 and DS14216 rev 5.

use microsim_core::Fault;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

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
fn unlocked(mut mcu: Standalone) -> Standalone {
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

fn bdcr_write(mcu: &mut Standalone, value: u32) -> Result<(), Fault> {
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
    let what = "switching the LSE or the LSI on again before its ready flag drops";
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

/// RM0456 rev 7 section 11.8.49: LSEDRV "can be written only when the external
/// 32 kHz oscillator is disabled (LSEON = 0 and LSERDY = 0)".
#[test]
fn lsedrv_stays_while_the_lse_runs() {
    let mut mcu = with_crystal(32_768);
    bdcr_write(&mut mcu, LSEDRV).unwrap();
    bdcr_write(&mut mcu, LSEDRV | LSEON).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR), LSEDRV | LSEON);
    pass(&mut mcu, Time::from_us(1010));
    let what = "a change of RCC_BDCR's LSEDRV before LSEON and LSERDY are clear";
    assert_eq!(bdcr_write(&mut mcu, LSEON), refusal(what));
    bdcr_write(&mut mcu, LSEDRV).unwrap();
    assert_eq!(bdcr_write(&mut mcu, 0), refusal(what), "LSERDY is still set");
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
    for (value, what) in [
        (LSEBYP, "the LSE bypass, a clock on OSC32_IN (RCC_BDCR LSEBYP)"),
        (LSECSSON, "the clock security system on the LSE (RCC_BDCR LSECSSON)"),
        (LSEGFON, "the glitch filter of the LSE (RCC_BDCR LSEGFON)"),
        (RTCSEL, "HSE / 32 as the clock of the RTC and the TAMP (RCC_BDCR RTCSEL)"),
        (LSCOEN, "the clock output LSCO (RCC_BDCR LSCOEN or LSCOSEL)"),
        (LSCOSEL, "the clock output LSCO (RCC_BDCR LSCOEN or LSCOSEL)"),
        (LSIPREDIV, "the LSI divided by 128 (RCC_BDCR LSIPREDIV)"),
        (1 << 10, RESERVED),
        (1 << 31, RESERVED),
    ] {
        assert_eq!(bdcr_write(&mut mcu, value), refusal(what), "{value:#x}");
    }
}

/// RM0456 rev 7 section 11.8.49: "Once the RTC and TAMP clock source has been
/// selected, it cannot be changed anymore unless the backup domain is reset".
#[test]
fn rtcsel_stays_until_a_backup_domain_reset() {
    let mut mcu = unlocked(chip());
    bdcr_write(&mut mcu, RTCSEL_LSI).unwrap();
    let what = "a change of RCC_BDCR's RTCSEL once set, which only a backup domain reset allows";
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
    let what = "switching the LSE or the LSI on again before its ready flag drops";
    assert_eq!(bdcr_write(&mut mcu, RTCSEL_LSI | RTCEN), refusal(what));
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(read(&mut mcu, reg::BDCR), RTCSEL_LSI);
}
