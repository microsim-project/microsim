//! The reset logic, at the pins: the power-on reset and NRST, RM0490 rev 6
//! sections 5.2.1, 6.1.2 and 8.3.15, and DS13867 rev 4 tables 26 and 53.

use microsim_asm::thumb_asm;
use microsim_core::chip::BuildError;
use microsim_core::param::{self, Param};
use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::{ComponentFault, FindingKind};
use microsim_desc::Limits;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::Description;
use crate::stm32c031::{Config, Standalone, Stop, device};
use crate::testing::in_u1;

/// The STM32C031's tRSTTEMPO, typical: DS13867 rev 4 table 26.
const TYPICAL: Time = Time::from_us(270);

/// The STM32C031's tRSTTEMPO, at most: DS13867 rev 4 table 26.
const MAXIMUM: Time = Time::from_us(500);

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

/// Enables GPIOF, drives PF2 high and spins.
const PF2_ON: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR
        movs r1, #0x20
        str r1, [r0]
        ldr r0, =0x50001400 @ GPIOF_MODER: PF2 an output
        ldr r1, =0xFFFFFFDF
        str r1, [r0]
        ldr r0, =0x50001418 @ GPIOF_BSRR
        movs r1, #0x04
        str r1, [r0]
    spin:
        b spin
    "
);

/// Drives PA5 high, as [`PA5_ON`] does, and then asks for a software reset
/// through AIRCR.SYSRESETREQ, once: it counts its starts in RAM.
const PA5_ON_THEN_RESET: &[u8] = thumb_asm!(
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
        ldr r0, =0x20000800 @ the starts
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        cmp r1, #1
        bne spin
        ldr r0, =0xE000ED0C @ AIRCR
        ldr r1, =0x05FA0004 @ VECTKEY and SYSRESETREQ
        str r1, [r0]
    spin:
        b spin
    "
);

/// Shows RCC_CSR2's reset flags, bits 31:25, on PA6 to PA0 and clears them
/// with RMVF. On its first start it then asks for a software reset. It counts
/// its starts in RAM.
const RESET_FLAGS_ON_PA: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x40021034 @ RCC_IOPENR
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x50000000 @ GPIOA_MODER: PA0 to PA6 outputs
        ldr r1, =0xEBFFD555
        str r1, [r0]
        ldr r0, =0x40021060 @ RCC_CSR2
        ldr r1, [r0]
        lsrs r1, r1, #25
        ldr r2, =0x50000014 @ GPIOA_ODR
        str r1, [r2]
        ldr r1, =0x00800000 @ RMVF
        str r1, [r0]
        ldr r0, =0x20000800 @ the starts
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        cmp r1, #1
        bne spin
        ldr r0, =0xE000ED0C @ AIRCR
        ldr r1, =0x05FA0004 @ VECTKEY and SYSRESETREQ
        str r1, [r0]
    spin:
        b spin
    "
);

/// The reset flags that [`RESET_FLAGS_ON_PA`] shows on PA6 to PA0 now, from
/// LPWRRSTF down to OBLRSTF.
fn flags_on_pa(mcu: &Standalone) -> u32 {
    (0..7)
        .map(|n| mcu.pad(&format!("PA{n}")).unwrap())
        .map(|pin| mcu.nets().level(pin))
        .enumerate()
        .map(|(n, level)| match level {
            Level::High => 1 << n,
            Level::Low => 0,
            level => panic!("PA{n} is {level:?}"),
        })
        .sum()
}

const PINRSTF: u32 = 1 << 1;
const PWRRSTF: u32 = 1 << 2;
const SFTRSTF: u32 = 1 << 3;

fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// The chip built as `config`, running `firmware`.
fn with(config: Config, firmware: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(firmware, EM_ARM).unwrap()).unwrap();
    mcu
}

/// The chip built as `config`, running [`PA5_ON`].
fn chip(config: Config) -> Standalone {
    with(config, PA5_ON)
}

/// When PA5 first went high, running `mcu` for a millisecond.
fn pa5_high(mut mcu: Standalone) -> Time {
    assert_eq!(mcu.advance_to(Time::from_ms(1)), Ok(Stop::Deadline));
    let pa5 = mcu.pad("PA5").unwrap();
    let history = mcu.nets().history(pa5);
    let high = history.iter().find(|&&(_, level)| level == Level::High);
    high.expect("PA5 went high").0
}

/// How long the firmware takes from its start to PA5 going high.
fn to_pa5() -> Time {
    pa5_high(chip(Config::new(device()).params(Param::Typical).skip_start_up()))
}

/// What PA5 does from the start of [`PA5_ON`], low and then high, at
/// cycles from the start.
fn pa5_start() -> [(u64, Level); 2] {
    let mut mcu = chip(Config::new(device()).params(Param::Typical).skip_start_up());
    assert_eq!(mcu.advance_to(us(10)), Ok(Stop::Deadline));
    let clock = mcu.chip.clock();
    let pa5 = mcu.pad("PA5").unwrap();
    let history = mcu.nets().history(pa5);
    let [_, low, high] = history else { panic!("PA5 did {history:?}") };
    [low, high].map(|&(time, level)| (clock.edge_at_or_after(time), level))
}

/// What PA5 does when [`PA5_ON`] starts at `cycle` of `mcu`.
fn pa5_from(mcu: &Standalone, cycle: u64) -> [(Time, Level); 2] {
    pa5_start().map(|(start, level)| (mcu.time_of_cycle(cycle + start), level))
}

/// The cycle of `mcu` at or after `time`.
fn cycle(mcu: &Standalone, time: Time) -> u64 {
    mcu.chip.clock().edge_at_or_after(time)
}

/// When the option bytes are loaded after a temporization of
/// `temporization`: at the fourth cycle after it, at 12 MHz.
fn loaded(mcu: &Standalone, temporization: Time) -> Time {
    let clock = mcu.chip.clock();
    clock.time_of_edge(clock.edge_at_or_after(temporization) + LOAD_CYCLES)
}

/// The chip is held in reset until `release`, and not after.
fn held_until(mut mcu: Standalone, release: Time) {
    let before = release - Time::from_ns(10);
    assert_eq!(mcu.advance_to(before), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset(), "held at {before}");
    let pa5 = mcu.pad("PA5").unwrap();
    assert_eq!(mcu.nets().level(pa5), Level::Floating, "PA5 in its reset state");
    assert_eq!(mcu.advance_to(release), Ok(Stop::Deadline));
    assert!(!mcu.chip.held_in_reset(), "let go at {release}");
}

/// A driver of the board's on NRST, which is PF2's pin.
fn nrst_button(mcu: &mut Standalone) -> (NetId, DriverId) {
    let nrst = mcu.pad("PF2").unwrap();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    (nrst, mcu.nets_mut().driver_add(nrst, bench, Electrical::PLACEHOLDER))
}

/// Press `button` from `from` to `to`.
fn press(mcu: &mut Standalone, button: DriverId, from: Time, to: Time) {
    mcu.driver_schedule(button, Drive::Low, from);
    mcu.driver_schedule(button, Drive::HighZ, to);
}

/// PA5's changes after `from`.
fn pa5_since(mcu: &Standalone, from: Time) -> Vec<(Time, Level)> {
    let pa5 = mcu.pad("PA5").unwrap();
    mcu.nets().history(pa5).iter().copied().filter(|&(time, _)| time > from).collect()
}

/// The chip stays in reset for tRSTTEMPO after power-on, and until the
/// option bytes are loaded four cycles later.
///
/// DS13867 rev 4 table 26: tRSTTEMPO is 270 µs typical. RM0490 rev 6 section
/// 6.1.2: the option bytes are loaded "in the fourth clock cycle after the
/// end of tRSTTEMPO", and NRST is driven low until then.
#[test]
fn a_chip_stays_in_reset_until_the_option_bytes_load_after_270_us() {
    let mcu = chip(Config::new(device()).params(Param::Typical));
    let release = loaded(&mcu, TYPICAL);
    assert_eq!(release.as_ps(), 270_333_333);
    held_until(mcu, release);
}

/// The firmware starts once the chip is let go, a few instructions before
/// PA5 goes high.
#[test]
fn the_firmware_starts_after_the_temporization() {
    let high = pa5_high(chip(Config::new(device()).params(Param::Typical)));
    assert!(high > TYPICAL && high < TYPICAL + us(2), "PA5 high at {high}");
}

/// The maximum tRSTTEMPO is 500 µs.
///
/// DS13867 rev 4 table 26.
#[test]
fn the_maximum_temporization_is_500_us() {
    let mcu = chip(Config::new(device()).param("tRSTTEMPO", Param::Maximum).unwrap());
    let release = loaded(&mcu, MAXIMUM);
    held_until(mcu, release);
}

/// The temporization is the chip's datasheet's, as another chip's
/// datasheet may give another.
#[test]
fn the_temporization_is_the_chips_datasheets() {
    let mut other = device().clone();
    other.temporization = Limits { minimum: None, typical: Some(us(123)), maximum: Some(us(456)) };
    let other: &'static Description = Box::leak(Box::new(other));
    for (param, tempo) in [(Param::Typical, us(123)), (Param::Maximum, us(456))] {
        let mcu = chip(Config::new(other).params(param));
        let release = loaded(&mcu, tempo);
        held_until(mcu, release);
    }
}

/// A temporization measured on hardware takes the place of the
/// datasheet's. One longer than the datasheet's maximum is refused, unless
/// it is forced, as for a chip out of its specification.
#[test]
fn a_measured_temporization_replaces_the_datasheets() {
    let measured = us(312);
    let mcu = chip(Config::new(device()).param("tRSTTEMPO", measured).unwrap());
    let release = loaded(&mcu, measured);
    held_until(mcu, release);
    let error = Config::new(device()).param("tRSTTEMPO", "600 us").unwrap_err();
    assert_eq!(
        error.to_string(),
        "parameter tRSTTEMPO: 600 µs is outside the datasheet's limits, at most 500 µs"
    );
    let mcu = chip(Config::new(device()).param_force("tRSTTEMPO", "600 us").unwrap());
    let release = loaded(&mcu, us(600));
    held_until(mcu, release);
}

/// Unless told otherwise, the temporization is anywhere from the typical
/// 270 µs to the maximum 500 µs, as the simulation's seed and the chip's
/// reference choose, as DS13867 rev 4 table 26 gives no minimum.
#[test]
fn the_temporization_is_random_between_the_typical_and_the_maximum() {
    let mcu = chip(Config::new(device()));
    let draw = param::draw(mcu.sim.seed(), "U1", "tRSTTEMPO");
    let tempo = device().temporization.nearest(Param::Random, draw).unwrap();
    assert!(tempo > TYPICAL && tempo < MAXIMUM, "{tempo}");
    let release = loaded(&mcu, tempo);
    held_until(mcu, release);
}

/// The temporization has no minimum, so it cannot be set to one.
#[test]
fn the_temporization_is_not_set_to_a_minimum() {
    let error = Config::new(device()).param("tRSTTEMPO", Param::Minimum).unwrap_err();
    assert_eq!(
        error.to_string(),
        "parameter tRSTTEMPO: the datasheet gives no minimum, only a typical and a maximum"
    );
}

/// Skipping the wait runs the first instruction at power-on.
#[test]
fn a_chip_that_skips_the_wait_runs_at_once() {
    let high = pa5_high(chip(Config::new(device()).params(Param::Typical).skip_start_up()));
    assert!(high < us(2), "PA5 high at {high}");
}

/// A later reset does not wait for tRSTTEMPO again.
///
/// RM0490 rev 6 section 5.2.1: tRSTTEMPO starts when VDD crosses VPOR. The
/// firmware starts at once, as on a chip that skips the wait at power-on.
#[test]
fn a_reset_after_power_on_does_not_wait_again() {
    let at_once = to_pa5();
    let mut mcu = chip(Config::new(device()).params(Param::Typical));
    let reset = Time::from_ms(1);
    assert_eq!(mcu.advance_to(reset), Ok(Stop::Deadline));
    mcu.reset(Reset::External).unwrap();
    let pa5 = mcu.pad("PA5").unwrap();
    assert_eq!(mcu.nets().level(pa5), Level::Floating);
    assert_eq!(mcu.advance_to(reset + us(2)), Ok(Stop::Deadline));
    assert_eq!(mcu.nets().history(pa5).last(), Some(&(reset + at_once, Level::High)));
}

/// The chip drives NRST low after power-on until the option bytes are
/// loaded, and the pull-up holds it high after.
///
/// RM0490 rev 6 section 6.1.2: "Upon power reset ... the NRST pin is
/// configured as Reset input/output and driven low by the system until it
/// is reconfigured to the expected mode when the option bytes are loaded".
/// DS13867 rev 4 section 5.3.14: the pin "is connected to a permanent
/// pull-up resistor, RPU".
#[test]
fn nrst_is_driven_low_after_power_on_and_pulled_up_after() {
    let mut mcu = chip(Config::new(device()).params(Param::Typical));
    let release = loaded(&mcu, TYPICAL);
    assert_eq!(mcu.advance_to(Time::from_ms(1)), Ok(Stop::Deadline));
    let nrst = mcu.pad("PF2").unwrap();
    assert_eq!(mcu.nets().history(nrst), [(Time::ZERO, Level::Low), (release, Level::High)]);
}

/// A low level on NRST resets the chip at once and holds it in reset until
/// NRST rises. The firmware starts again then.
///
/// RM0490 rev 6 section 6.1.2: system reset is generated by a "low level on
/// NRST (external reset)", and "sets all registers to their reset values".
#[test]
fn a_low_level_on_nrst_resets_the_chip_and_holds_it() {
    let mut mcu = chip(Config::new(device()).params(Param::Typical).skip_start_up());
    let (_, button) = nrst_button(&mut mcu);
    press(&mut mcu, button, us(20), us(40));
    assert_eq!(mcu.advance_to(us(30)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert!(!mcu.chip.held_in_reset());
    let [low, high] = pa5_from(&mcu, cycle(&mcu, us(40)));
    assert_eq!(pa5_since(&mcu, us(10)), [(us(20), Level::Floating), low, high]);
}

/// NRST held low at power-on keeps the chip in reset after the option bytes
/// are loaded, until it rises.
///
/// RM0490 rev 6 section 8.3.15: upon power-on, unless "the level on the NRST
/// pin can exceed the minimum VIH(NRST) level ... the device does not exit
/// the power-on reset."
#[test]
fn nrst_held_low_at_power_on_keeps_the_chip_in_reset_until_it_rises() {
    let mut mcu = chip(Config::new(device()));
    let (_, button) = nrst_button(&mut mcu);
    mcu.drive(button, Drive::Low);
    mcu.driver_schedule(button, Drive::HighZ, Time::from_ms(1));
    assert_eq!(mcu.advance_to(Time::from_ms(2)), Ok(Stop::Deadline));
    let started = pa5_from(&mcu, cycle(&mcu, Time::from_ms(1)));
    assert_eq!(pa5_since(&mcu, Time::ZERO), started);
}

/// The same holds with PF2-NRST as a GPIO pin.
///
/// RM0490 rev 6 section 8.3.15: "This applies to any NRST configuration set
/// through the NRST_MODE[1:0] bitfield, the GPIO mode inclusive."
#[test]
fn in_gpio_mode_nrst_held_low_at_power_on_keeps_the_chip_in_reset() {
    let mut mcu = chip(Config::new(device()).option("NRST_MODE", 0b10));
    let (_, button) = nrst_button(&mut mcu);
    mcu.drive(button, Drive::Low);
    mcu.driver_schedule(button, Drive::HighZ, Time::from_ms(1));
    assert_eq!(mcu.advance_to(Time::from_ms(2)), Ok(Stop::Deadline));
    let started = pa5_from(&mcu, cycle(&mcu, Time::from_ms(1)));
    assert_eq!(pa5_since(&mcu, Time::ZERO), started);
}

/// In reset input mode, a low level on NRST resets the chip as well.
///
/// RM0490 rev 6 section 4.7.6, NRST_MODE 01: "a low level on the NRST pin
/// generates system reset".
#[test]
fn in_reset_input_mode_a_low_level_on_nrst_resets_the_chip() {
    let mut mcu = chip(
        Config::new(device()).option("NRST_MODE", 0b01).params(Param::Typical).skip_start_up(),
    );
    let (_, button) = nrst_button(&mut mcu);
    press(&mut mcu, button, us(20), us(40));
    assert_eq!(mcu.advance_to(us(30)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
}

/// In GPIO mode a low level on PF2 resets nothing, once the chip runs.
///
/// RM0490 rev 6 section 6.1.2: "The reset function of the pin is not
/// available."
#[test]
fn in_gpio_mode_a_low_level_on_pf2_resets_nothing() {
    let mut mcu = chip(Config::new(device()).option("NRST_MODE", 0b10));
    let (_, button) = nrst_button(&mut mcu);
    press(&mut mcu, button, Time::from_ms(1), Time::from_ms(2));
    assert_eq!(mcu.advance_to(Time::from_ms(3)), Ok(Stop::Deadline));
    assert_eq!(pa5_since(&mcu, Time::from_ms(1)), []);
}

/// In GPIO mode, PF2 is the GPIO port's once the chip runs: it loses the
/// pull-up and the firmware drives it.
///
/// RM0490 rev 6 section 6.1.2: "In this mode, the pin can be used as PF2
/// GPIO." DS13867 rev 4 table 12, note 1: the pin has the "FT I/O structure
/// when the PF2-NRST pin is configured as GPIO", which has no pull-up of its
/// own.
#[test]
fn in_gpio_mode_pf2_is_a_gpio_pin() {
    let mut mcu =
        with(Config::new(device()).option("NRST_MODE", 0b10).params(Param::Typical), PA5_ON);
    let release = loaded(&mcu, TYPICAL);
    assert_eq!(mcu.advance_to(Time::from_ms(1)), Ok(Stop::Deadline));
    let pf2 = mcu.pad("PF2").unwrap();
    assert_eq!(mcu.nets().history(pf2), [(Time::ZERO, Level::Low), (release, Level::Floating)]);

    let mut mcu = with(Config::new(device()).option("NRST_MODE", 0b10), PF2_ON);
    assert_eq!(mcu.advance_to(Time::from_ms(1)), Ok(Stop::Deadline));
    assert_eq!(mcu.nets().level(pf2), Level::High);
}

/// As the reset pin, PF2 is no GPIO pin: setting it up in GPIOF is a fault.
///
/// RM0490 rev 6 section 6.1.2, in the reset modes: "The GPIO functionality
/// (PF2) is not available."
#[test]
fn as_the_reset_pin_pf2_is_no_gpio_pin() {
    let what = "a GPIO pin that the option bytes make the NRST pin (FLASH_OPTR NRST_MODE)";
    for mode in [0b01, 0b11] {
        let mut mcu = with(Config::new(device()).option("NRST_MODE", mode), PF2_ON);
        assert_eq!(
            mcu.advance_to(Time::from_ms(1)),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "GPIOF".into(),
                fault: PeripheralFault::Unmodelled { what },
            })),
            "NRST_MODE {mode:#04b}"
        );
    }
}

/// A pulse on NRST shorter than VNF(NRST) is a finding, and one of that
/// length is not.
///
/// DS13867 rev 4 table 53: an "NRST input not filtered pulse" is 350 ns at
/// least, and a filtered one 70 ns at most. In between, the chip may or may
/// not reset.
#[test]
fn a_pulse_on_nrst_shorter_than_350_ns_is_a_finding() {
    let mut mcu = chip(Config::new(device()).params(Param::Typical).skip_start_up());
    let (_, button) = nrst_button(&mut mcu);
    let rose = us(20) + Time::from_ns(349);
    press(&mut mcu, button, us(20), rose);
    let fault = ComponentFault::Finding {
        kind: FindingKind::PulseDuration,
        net: Some("PF2".into()),
        time: rose,
        by: BY,
    };
    assert_eq!(mcu.advance_to(us(100)), Err(in_u1(fault)));

    let mut mcu = chip(Config::new(device()).params(Param::Typical).skip_start_up());
    let (_, button) = nrst_button(&mut mcu);
    press(&mut mcu, button, us(20), us(20) + Time::from_ns(350));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
}

/// A pulse that comes and goes between two cycles of the chip resets it
/// for a cycle, and is a finding once.
#[test]
fn a_pulse_shorter_than_a_cycle_resets_the_chip_and_is_a_finding() {
    let mut mcu = chip(Config::new(device()).params(Param::Typical).skip_start_up());
    let (nrst, button) = nrst_button(&mut mcu);
    mcu.sim.allow(FindingKind::PulseDuration);
    // Cycles of 83.3 ns, at 20 µs and 20.083 µs.
    let rose = us(20) + Time::from_ns(50);
    press(&mut mcu, button, us(20) + Time::from_ns(10), rose);
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    let component = mcu.sim.component_of(mcu.id.device());
    assert_eq!(mcu.sim.findings(), [Finding::pulse_duration(nrst, rose, BY).of(component)]);
    let seen = cycle(&mcu, rose);
    let [low, high] = pa5_from(&mcu, seen + 1);
    assert_eq!(pa5_since(&mcu, us(10)), [(mcu.time_of_cycle(seen), Level::Floating), low, high]);
}

/// NRST at a level nobody knows is a finding.
///
/// It may or may not reset the chip.
#[test]
fn nrst_at_a_level_nobody_knows_is_a_finding() {
    let mut mcu = chip(Config::new(device()).params(Param::Typical).skip_start_up());
    let (_, button) = nrst_button(&mut mcu);
    mcu.driver_schedule(button, Drive::Unknown, us(20));
    let fault = ComponentFault::Finding {
        kind: FindingKind::UnknownInput,
        net: Some("PF2".into()),
        time: us(20),
        by: BY,
    };
    assert_eq!(mcu.advance_to(us(100)), Err(in_u1(fault)));
}

/// The options are as the chip is shipped: NRST_MODE bidirectional.
///
/// RM0490 rev 6 table 18 gives the factory value of FLASH_OPTR, and section
/// 6.1.2 has the reset input/output mode as the "default at device
/// delivery".
#[test]
fn the_options_are_as_shipped() {
    let config = Config::new(device());
    assert_eq!(config.option_value("NRST_MODE"), 0b11);
    assert_eq!(config.option_value("IRHEN"), 1);
    assert_eq!(config.option_value("RDP"), 0xAA);
    assert_eq!(config.option_value("BOR_EN"), 0);
}

/// NRST_MODE 00 is refused.
///
/// RM0490 rev 6 section 4.7.6: "00: Reserved".
#[test]
fn a_reserved_nrst_mode_is_refused() {
    let error = Standalone::new(Config::new(device()).option("NRST_MODE", 0b00)).err();
    let why = "option NRST_MODE is 0b00, which RM0490 reserves".to_owned();
    assert_eq!(error, Some(BuildError::Config { chip: device().name.clone(), why }));
}

/// An option whose effect is not modelled is refused unless it is as
/// shipped. NRST_MODE and IRHEN are modelled, and NBOOT1 has no effect on a
/// chip that boots from main flash (RM0490 rev 6 table 9).
#[test]
fn an_option_that_is_not_modelled_is_refused_unless_as_shipped() {
    let error = Standalone::new(Config::new(device()).option("BOR_EN", 1)).err();
    let why = "option BOR_EN is 0b1, not 0b0 as shipped, and what it does is not modelled";
    let refused = BuildError::Config { chip: device().name.clone(), why: why.into() };
    assert_eq!(error, Some(refused));
    assert!(Standalone::new(Config::new(device()).option("BOR_EN", 0)).is_ok());
    assert!(Standalone::new(Config::new(device()).option("IRHEN", 0)).is_ok());
    assert!(Standalone::new(Config::new(device()).option("NBOOT1", 0)).is_ok());
}

/// [`PA5_ON_THEN_RESET`] built as `config` from power-on, run for 100 µs.
/// Returns the chip and when it was reset: when PA5 let go, after the
/// firmware drove it high.
fn reset_by_firmware(config: Config) -> (Standalone, Time) {
    let mut mcu = with(config.params(Param::Typical).skip_start_up(), PA5_ON_THEN_RESET);
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    let pa5 = mcu.pad("PA5").unwrap();
    let history = mcu.nets().history(pa5);
    let [_, _, _, (reset, Level::Floating), ..] = history[..] else {
        panic!("PA5 did {history:?}")
    };
    (mcu, reset)
}

/// Firmware that writes AIRCR.SYSRESETREQ resets the chip: it lets go of
/// its pins and the firmware starts again.
///
/// RM0490 rev 6 section 6.1.2: a system reset is generated by a "software
/// reset (SW reset) (see Software reset)", and "sets all registers to their
/// reset values". DDI 0419E section B1.5.16: SYSRESETREQ "requests a reset
/// by an external system resource". The firmware counts its starts in RAM,
/// which a system reset keeps.
#[test]
fn firmware_resets_the_chip_through_sysresetreq() {
    let (mcu, reset) = reset_by_firmware(Config::new(device()).option("NRST_MODE", 0b01));
    let [low, high] = pa5_from(&mcu, cycle(&mcu, reset) + 1);
    assert_eq!(pa5_since(&mcu, us(2)), [(reset, Level::Floating), low, high]);
}

/// In the bidirectional mode, a software reset drives NRST low for 20 µs,
/// and the chip stays in reset until NRST rises.
///
/// RM0490 rev 6 section 6.1.2: "each internal reset source is led to a pulse
/// generator the output of which drives this pin. ... The pulse generator
/// guarantees a minimum reset pulse duration of 20 µs for each internal
/// reset source to be output on the NRST pin." Not settled: the pulse may
/// be longer, and the model drives the minimum.
#[test]
fn in_the_bidirectional_mode_a_software_reset_pulses_nrst_for_20_us() {
    let (mcu, reset) = reset_by_firmware(Config::new(device()));
    let rose = mcu.time_of_cycle(cycle(&mcu, reset + PULSE));
    let nrst = mcu.pad("PF2").unwrap();
    let pulse = [(Time::ZERO, Level::High), (reset, Level::Low), (rose, Level::High)];
    assert_eq!(mcu.nets().history(nrst), pulse);
    let [low, high] = pa5_from(&mcu, cycle(&mcu, rose));
    assert_eq!(pa5_since(&mcu, us(2)), [(reset, Level::Floating), low, high]);
}

/// In the reset input and GPIO modes, a software reset does not show on
/// NRST, and the firmware starts again in the next cycle.
///
/// RM0490 rev 6 section 6.1.2: in reset input mode "resets generated
/// internally by the device are not visible on the pin". Section 4.7.6,
/// NRST_MODE 10: "PF2 GPIO: only internal RESET is possible". Not settled: no
/// document gives how long the reset lasts, and the model takes a cycle.
#[test]
fn in_the_other_modes_a_software_reset_does_not_show_on_nrst() {
    for (mode, level) in [(0b01, Level::High), (0b10, Level::Floating)] {
        let (mcu, reset) = reset_by_firmware(Config::new(device()).option("NRST_MODE", mode));
        let nrst = mcu.pad("PF2").unwrap();
        assert_eq!(mcu.nets().history(nrst), [(Time::ZERO, level)], "NRST_MODE {mode:#04b}");
        let [low, high] = pa5_from(&mcu, cycle(&mcu, reset) + 1);
        assert_eq!(pa5_since(&mcu, us(2)), [(reset, Level::Floating), low, high]);
    }
}

/// With IRHEN, the chip drives NRST low after the 20 µs until it reads low,
/// and stays in reset as long. Without it, the pulse ends after 20 µs
/// whatever NRST reads.
///
/// RM0490 rev 6 section 4.7.6, IRHEN: "1: Internal resets drives NRST pin
/// low until it is seen as low level". In this model the chip's low is
/// seen at once, unless something else drives NRST to a level nobody
/// knows, as the board does here until 50 µs.
#[test]
fn with_irhen_a_software_reset_holds_nrst_low_until_it_reads_low() {
    let let_go = us(50);
    for irhen in [1, 0] {
        let mut mcu = with(
            Config::new(device()).option("IRHEN", irhen).params(Param::Typical).skip_start_up(),
            PA5_ON_THEN_RESET,
        );
        mcu.sim.allow(FindingKind::UnknownInput);
        let (_, board) = nrst_button(&mut mcu);
        mcu.drive(board, Drive::Unknown);
        mcu.driver_schedule(board, Drive::HighZ, let_go);
        assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
        let pa5 = mcu.pad("PA5").unwrap();
        let history = mcu.nets().history(pa5);
        let [_, _, _, (reset, Level::Floating), (low, _), _] = history[..] else {
            panic!("IRHEN {irhen}: PA5 did {history:?}")
        };
        let started = cycle(&mcu, low) - pa5_start()[0].0;
        let restart = if irhen == 1 { let_go } else { reset + PULSE };
        assert_eq!(started, cycle(&mcu, restart), "IRHEN {irhen}");
    }
}

/// Firmware tells a power-on, a software reset and a reset on NRST apart by
/// the reset flags in RCC_CSR2.
///
/// RM0490 rev 6 section 6.4.23: PWRRSTF is set "when a BOR or POR/PDR
/// occurs", SFTRSTF "when a software reset occurs", PINRSTF "when a system
/// reset from PF2-NRST pin or from any other source occurs", and RMVF clears
/// them.
#[test]
fn firmware_reads_the_cause_of_each_reset_in_rcc_csr2() {
    let mut mcu =
        with(Config::new(device()).params(Param::Typical).skip_start_up(), RESET_FLAGS_ON_PA);
    let (_, button) = nrst_button(&mut mcu);
    assert_eq!(mcu.advance_to(us(2)), Ok(Stop::Deadline));
    assert_eq!(flags_on_pa(&mcu), PWRRSTF | PINRSTF, "after power-on");
    assert_eq!(mcu.advance_to(us(50)), Ok(Stop::Deadline));
    assert_eq!(flags_on_pa(&mcu), SFTRSTF | PINRSTF, "after the software reset");
    press(&mut mcu, button, us(60), us(70));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert_eq!(flags_on_pa(&mcu), PINRSTF, "after a reset on NRST");
}

/// The chip waits for the temporization again, DS13867 rev 4 table 26, and
/// drives nothing but NRST until then. SRAM does not hold what it did.
#[test]
fn a_chip_whose_supply_returns_starts_as_at_power_on() {
    const STARTS: u32 = 0x2000_0800;
    let mut mcu = with(Config::new(device()).params(Param::Typical), PA5_ON);
    let pa5 = mcu.pad("PA5").unwrap();
    mcu.sim.allow(FindingKind::Unpowered);
    assert_eq!(mcu.advance_to(us(1_000)), Ok(Stop::Deadline));
    mcu.write(STARTS, Size::Word, 5).unwrap();
    assert_eq!(mcu.nets().level(pa5), Level::High);
    mcu.volts_set(0.0);
    assert_eq!(mcu.advance_to(us(2_000)), Ok(Stop::Deadline));
    let nrst = mcu.pad("PF2").unwrap();
    assert_eq!([pa5, nrst].map(|net| mcu.nets().level(net)), [Level::Floating; 2]);
    mcu.volts_set(3.3);
    let release = loaded(&mcu, us(2_000) + TYPICAL);
    assert_eq!(mcu.advance_to(release - Time::from_ns(10)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.nets().level(nrst), Level::Low);
    assert_eq!(mcu.advance_to(release), Ok(Stop::Deadline));
    assert!(!mcu.chip.held_in_reset());
    assert_eq!(mcu.nets().level(nrst), Level::High);
    assert_eq!(mcu.advance_to(us(3_000)), Ok(Stop::Deadline));
    let start = cycle(&mcu, release);
    assert_eq!(pa5_since(&mcu, us(2_000)), pa5_from(&mcu, start));
    assert_ne!(mcu.mem.peek(STARTS, Size::Word), Some(5));
}
