//! The power-on reset, at the pins: RM0490 rev 6 section 5.2.1 and
//! DS13867 rev 4 table 26.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32c031::{Config, Standalone, Stop, device};

/// Enables GPIOA, drives PA5 high and spins.
const PA5_ON: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA5 an output
        ldr r1, =0xEBFFF7FF
        str r1, [r0]
        ldr r0, =0x50000018 @ GPIOA_BSRR
        movs r1, #0x20
        str r1, [r0]
    spin:
        b spin
    "
);

/// The chip built as `config`, running [`PA5_ON`].
fn chip(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&parse_elf(PA5_ON, EM_ARM).unwrap()).unwrap();
    mcu
}

/// When PA5 first went high, running `mcu` for a millisecond.
fn pa5_high(mut mcu: Standalone) -> Time {
    assert_eq!(mcu.run_to(Time::from_ms(1)), Ok(Stop::Deadline));
    let pa5 = mcu.pin("PA5").unwrap();
    let history = mcu.nets().history(pa5);
    let high = history.iter().find(|&&(_, level)| level == Level::High);
    high.expect("PA5 went high").0
}

/// The chip is held in reset until `release`, and not after.
fn held_until(mut mcu: Standalone, release: Time) {
    let before = release - Time::from_ns(100);
    assert_eq!(mcu.run_to(before), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset(), "held at {before}");
    let pa5 = mcu.pin("PA5").unwrap();
    assert_eq!(mcu.nets().level(pa5), Level::Floating, "PA5 in its reset state");
    assert_eq!(mcu.run_to(release), Ok(Stop::Deadline));
    assert!(!mcu.chip.held_in_reset(), "let go at {release}");
}

/// DS13867 rev 4 table 26: tRSTTEMPO is 270 µs typical.
#[test]
fn a_chip_stays_in_reset_for_270_us_after_power_on() {
    held_until(chip(Config::new(device())), Time::from_us(270));
}

/// The firmware starts after tRSTTEMPO, a few instructions before PA5
/// goes high.
#[test]
fn the_firmware_starts_after_the_temporization() {
    let high = pa5_high(chip(Config::new(device())));
    assert!(high > TYPICAL && high < TYPICAL + Time::from_us(2), "PA5 high at {high}");
}

/// DS13867 rev 4 table 26: tRSTTEMPO is 500 µs at most.
#[test]
fn the_maximum_temporization_is_500_us() {
    held_until(chip(Config::new(device()).start_up(StartUp::Maximum)), Time::from_us(500));
}

/// A temporization measured on hardware takes the place of the
/// datasheet's.
#[test]
fn a_measured_temporization_replaces_the_datasheets() {
    let measured = Time::from_us(312);
    held_until(chip(Config::new(device()).start_up(StartUp::Exactly(measured))), measured);
}

/// Skipping the wait runs the first instruction at power-on.
#[test]
fn a_chip_that_skips_the_wait_runs_at_once() {
    let high = pa5_high(chip(Config::new(device()).start_up(StartUp::Skip)));
    assert!(high < Time::from_us(2), "PA5 high at {high}");
}

/// RM0490 rev 6 section 5.2.1: tRSTTEMPO starts when VDD crosses VPOR, so
/// a later reset does not wait for it again. The firmware starts at once,
/// as on a chip that skips the wait at power-on.
#[test]
fn a_reset_after_power_on_does_not_wait_again() {
    let at_once = pa5_high(chip(Config::new(device()).start_up(StartUp::Skip)));
    let mut mcu = chip(Config::new(device()));
    let reset = Time::from_ms(1);
    assert_eq!(mcu.run_to(reset), Ok(Stop::Deadline));
    mcu.reset(Reset::External).unwrap();
    let pa5 = mcu.pin("PA5").unwrap();
    assert_eq!(mcu.nets().level(pa5), Level::Floating);
    assert_eq!(mcu.run_to(reset + Time::from_us(2)), Ok(Stop::Deadline));
    assert_eq!(mcu.nets().history(pa5).last(), Some(&(reset + at_once, Level::High)));
}
