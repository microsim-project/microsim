//! Tests of the HSE's bypass, on whole chips whose registers the test reads and
//! writes, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Rails};
use microsim_core::units::Frequency;
use microsim_core::{Fault, FindingKind};
use microsim_loader::Segment;

use super::*;
use crate::testing::place_crystal;
use crate::{Config, Description, stm32c031, stm32g071};

const RCC_CR: u32 = 0x4002_1000;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_PLLCFGR: u32 = 0x4002_100C;
const RCC_IOPENR: u32 = 0x4002_1034;
const FLASH_ACR: u32 = 0x4002_2000;
const PWR_CR1: u32 = 0x4000_7000;
const GPIOF_MODER: u32 = 0x5000_1400;
const GPIOF_PUPDR: u32 = GPIOF_MODER + 0x0C;

const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;
const HSEBYP: u32 = 1 << 18;
const PLLON: u32 = 1 << 24;
const PLLRDY: u32 = 1 << 25;
/// SW's value for the HSE.
const SW_HSE: u32 = 0b001;

const MHZ: u64 = 1_000_000;

fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

fn clock(hz: u64, from: Time) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), from))
}

/// `device` in an endless loop, its port F clocked, with an oscillator U2 on
/// `pad` that has not driven yet.
fn on(device: &'static Description, pad: &str) -> (Standalone, DriverId) {
    let mut mcu = Standalone::new(Config::new(device).skip_start_up()).unwrap();
    // The stack's top, the reset vector, and `b .`.
    let words = [0x2000_0400_u32, 0x0800_0009, 0xE7FE_E7FE];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    mcu.write(RCC_IOPENR, Size::Word, 1 << 5).unwrap();
    let (rails, net) = (mcu.rails, mcu.pin(pad).unwrap());
    let mut u2 = mcu.sim.build_component("U2", None).on(rails);
    let driver = u2.add_driver(net, Electrical::PLACEHOLDER);
    (mcu, driver)
}

/// The STM32G071 with a clock of `hz` on OSC_IN from 0 s on.
fn g071(hz: u64) -> (Standalone, DriverId) {
    let (mut mcu, driver) = on(stm32g071::device(), "PF0");
    mcu.sim.drive(driver, clock(hz, Time::ZERO));
    (mcu, driver)
}

fn read(mcu: &mut Standalone, address: u32) -> u32 {
    mcu.read(address, Size::Word).unwrap()
}

fn try_modify(mcu: &mut Standalone, address: u32, clear: u32, set: u32) -> Result<(), Fault> {
    let old = mcu.read(address, Size::Word)?;
    mcu.write(address, Size::Word, old & !clear | set)
}

#[track_caller]
fn modify(mcu: &mut Standalone, address: u32, clear: u32, set: u32) {
    try_modify(mcu, address, clear, set).unwrap();
}

/// The text of the fault that setting `bits` in RCC_CR raises.
#[track_caller]
fn refusal(mcu: &mut Standalone, bits: u32) -> String {
    try_modify(mcu, RCC_CR, 0, bits).unwrap_err().to_string()
}

/// Let `time` pass.
#[track_caller]
fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.advance_to(until).unwrap();
}

/// Make the HSE the system clock, bypassed.
#[track_caller]
fn run_from_the_hse(mcu: &mut Standalone) {
    modify(mcu, RCC_CR, 0, HSEBYP | HSEON);
    modify(mcu, RCC_CFGR, 0b111, SW_HSE);
    wait(mcu, Time::from_us(10));
    assert_eq!(read(mcu, RCC_CFGR) & 0b11_1111, SW_HSE << 3 | SW_HSE);
}

/// RM0444 rev 6 section 5.2.1: "This mode is selected by setting the HSEBYP and
/// HSEON bits", and an external clock "must drive the OSC_IN pin". RM0490 rev 6
/// section 6.2.1 says the same.
///
/// The clock's edges are HCLK's. It has 12.5 MHz here, a period of 80 ns, and
/// its edges are 7 ns after those of the 16 MHz and 12 MHz that the chips start
/// with.
#[test]
fn the_chip_runs_at_the_edges_of_the_clock_on_osc_in() {
    for device in [stm32g071::device(), stm32c031::device()] {
        let (mut mcu, driver) = on(device, "PF0");
        mcu.sim.advance_to(ns(1_000)).unwrap();
        mcu.sim.drive(driver, clock(12_500_000, ns(7)));
        run_from_the_hse(&mut mcu);
        assert_eq!(mcu.chip.clock().hz(), 12_500_000, "{}", device.name);
        let cycle = mcu.chip.clock().edge_at_or_after(mcu.now());
        for edge in cycle..cycle + 10 {
            assert_eq!(mcu.time_of_cycle(edge).as_ps() % 80_000, 7_000, "{}", device.name);
        }
    }
}

/// A clock of the frequency that HCLK has already still brings its own edges.
#[test]
fn a_clock_of_hclks_frequency_brings_its_edges() {
    let (mut mcu, driver) = on(stm32g071::device(), "PF0");
    mcu.sim.drive(driver, clock(16 * MHZ, Time::ZERO));
    mcu.sim.advance_to(ns(1_000)).unwrap();
    mcu.sim.drive(driver, clock(16 * MHZ, ns(1_000) - Time::from_ps(9_000)));
    run_from_the_hse(&mut mcu);
    let cycle = mcu.chip.clock().edge_at_or_after(mcu.now());
    // The period is 62.5 ns, and 1 µs is 16 of them.
    assert_eq!(mcu.time_of_cycle(cycle).as_ps() % 62_500, 62_500 - 9_000);
}

/// RM0444 rev 6 section 5.4.3: HPRE divides SYSCLK for HCLK. HCLK's edges stay
/// on the clock's.
#[test]
fn a_divided_hclk_has_every_other_edge_of_the_clock() {
    let (mut mcu, _) = g071(10 * MHZ);
    run_from_the_hse(&mut mcu);
    modify(&mut mcu, RCC_CFGR, 0, 0b1000 << 8);
    assert_eq!(mcu.chip.clock().hz(), 5 * MHZ);
    let cycle = mcu.chip.clock().edge_at_or_after(mcu.now()) + 2;
    let edges = [mcu.time_of_cycle(cycle), mcu.time_of_cycle(cycle + 1)];
    assert_eq!(edges[0].as_ps() % 100_000, 0);
    assert_eq!(edges[1] - edges[0], ns(200));
}

/// HSERDY needs no crystal's start-up, and is set by the clock's next edge.
///
/// RM0444 rev 6 section 5.4.1: "Once the HSEON bit is cleared, HSERDY goes low
/// after 6 HSE clock cycles."
#[test]
fn hserdy_rises_with_the_clock_and_drops_six_cycles_after_hseon_clears() {
    let (mut mcu, _) = g071(MHZ);
    wait(&mut mcu, ns(100));
    modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
    // The clock rises at 1 µs. An instruction of the loop may end after the
    // time that a run is up to.
    mcu.advance_to(ns(700)).unwrap();
    assert_eq!(read(&mut mcu, RCC_CR) & HSERDY, 0);
    mcu.advance_to(ns(1_000)).unwrap();
    assert_eq!(read(&mut mcu, RCC_CR) & HSERDY, HSERDY);
    modify(&mut mcu, RCC_CR, HSEON, 0);
    wait(&mut mcu, ns(5_700));
    assert_eq!(read(&mut mcu, RCC_CR) & HSERDY, HSERDY);
    wait(&mut mcu, ns(600));
    assert_eq!(read(&mut mcu, RCC_CR) & (HSERDY | HSEON | HSEBYP), HSEBYP);
}

/// RM0444 rev 6 section 5.4.4: PLLSRC 11 selects the HSE. M = 1, N = 16 and
/// R = 2 make 64 MHz of 8 MHz, which needs two wait states (section 3.3.4,
/// table 16).
#[test]
fn the_pll_runs_from_a_bypassed_hse() {
    let (mut mcu, _) = g071(8 * MHZ);
    modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
    modify(&mut mcu, FLASH_ACR, 0b111, 2);
    mcu.write(RCC_PLLCFGR, Size::Word, 0b11 | 16 << 8 | 1 << 29 | 1 << 28).unwrap();
    modify(&mut mcu, RCC_CR, 0, PLLON);
    wait(&mut mcu, Time::from_us(100));
    assert_eq!(read(&mut mcu, RCC_CR) & PLLRDY, PLLRDY);
    modify(&mut mcu, RCC_CFGR, 0b111, 0b010);
    assert_eq!(mcu.chip.clock().hz(), 64 * MHZ);
}

/// RM0444 rev 6 section 7.3.14: "When the oscillator is configured in a user
/// external clock mode, only the pin is reserved for clock input and the
/// OSC_OUT or OSC32_OUT pin can still be used as normal GPIO." RM0490 rev 6
/// section 8.3.13 says the same.
#[test]
fn osc_out_stays_a_gpio_pin_while_the_hse_is_bypassed() {
    for device in [stm32g071::device(), stm32c031::device()] {
        let (mut mcu, driver) = on(device, "PF0");
        mcu.sim.drive(driver, clock(8 * MHZ, Time::ZERO));
        modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
        modify(&mut mcu, GPIOF_MODER, 0b11 << 2, 0b01 << 2);
        let fault = try_modify(&mut mcu, GPIOF_MODER, 0b11, 0).unwrap_err().to_string();
        assert!(fault.contains("a change of a GPIO pin that the HSE has"), "{fault}");
        modify(&mut mcu, RCC_CR, HSEON, 0);
        modify(&mut mcu, GPIOF_MODER, 0b11, 0);
    }
}

/// DS12232 rev 5 table 12: the 28-pin and 32-pin packages of the G071 have
/// OSC_IN and no OSC_OUT, so they take a clock and no crystal.
#[test]
fn a_part_with_osc_in_alone_takes_a_clock() {
    for name in ["STM32G071GBU", "STM32G071KBTN"] {
        let part: &'static Description = Box::leak(Box::new(stm32g071::part(name).unwrap()));
        assert_eq!((&part.hse_pins, &part.hse_input), (&None, &Some("PF0".into())), "{name}");
        let (mut mcu, driver) = on(part, "PF0");
        mcu.sim.drive(driver, clock(8 * MHZ, Time::ZERO));
        run_from_the_hse(&mut mcu);
    }
}

/// RM0490 rev 6 section 8.3.13: in the C0's packages with fewer than 48 pins
/// the "HSE and LSE oscillators have one common input pin OSCX_IN". DS13867 rev
/// 4 table 12: that is PC14.
#[test]
fn a_small_c0_takes_the_clock_on_oscx_in() {
    let part = stm32c031::part("STM32C031K6T").unwrap();
    let (mut mcu, driver) = on(Box::leak(Box::new(part)), "PC14");
    mcu.sim.drive(driver, clock(8 * MHZ, Time::ZERO));
    run_from_the_hse(&mut mcu);
}

/// RM0444 rev 6 section 5.2.1: "In this mode, an external clock source must be
/// provided." A crystal is none, and neither is a level.
#[test]
fn a_bypassed_hse_without_a_clock_is_a_fault() {
    let missing = "the HSE bypass without a clock on its pin (RCC_CR HSEBYP and HSEON)";
    let (mut mcu, driver) = on(stm32g071::device(), "PF0");
    mcu.sim.drive(driver, Drive::High);
    assert!(refusal(&mut mcu, HSEBYP | HSEON).contains(missing));
    let (mut mcu, _) = on(stm32g071::device(), "PF0");
    place_crystal(&mut mcu, ["PF0", "PF1"], 8 * MHZ, Time::from_ms(1));
    assert!(refusal(&mut mcu, HSEBYP | HSEON).contains(missing));
}

/// DS12232 rev 5 and DS13867 rev 4, table 37: fHSE_ext is 48 MHz at most.
#[test]
fn a_clock_above_48_mhz_is_a_fault() {
    let takes = |hz| {
        let (mut mcu, _) = g071(hz);
        try_modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON).map_err(|fault| fault.to_string())
    };
    assert_eq!(takes(48 * MHZ), Ok(()));
    assert_eq!(takes(100_000), Ok(()));
    let fault = takes(48 * MHZ + 1).unwrap_err();
    assert!(fault.contains("a clock on the HSE's pin outside the datasheet's range"), "{fault}");
}

/// RM0444 rev 6 table 36 limits the HSE to 16 MHz in voltage range 2.
// DS12232 rev 5 table 37 allows a clock on OSC_IN of up to 26 MHz there. The
// model goes by the lower.
#[test]
fn a_clock_above_16_mhz_is_refused_in_voltage_range_2() {
    for (hz, takes) in [(16 * MHZ, true), (16 * MHZ + 1, false)] {
        let (mut mcu, _) = g071(hz);
        // PWREN, and VOS at 10.
        modify(&mut mcu, 0x4002_103C, 0, 1 << 28);
        modify(&mut mcu, FLASH_ACR, 0b111, 2);
        modify(&mut mcu, PWR_CR1, 0b11 << 9, 0b10 << 9);
        wait(&mut mcu, Time::from_us(100));
        let result = try_modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
        assert_eq!(result.is_ok(), takes, "{hz} Hz: {result:?}");
    }
}

/// DS12232 rev 5 table 37: VHSEH is 0.7 VDDIO1 at least, which is 2.31 V at
/// 3.3 V.
#[test]
fn a_clock_that_does_not_reach_vhseh_is_a_finding() {
    let findings = |volts| {
        let (mut mcu, _) = on(stm32g071::device(), "PF0");
        mcu.set_volts(3.3);
        let (net, gnd) = (mcu.pin("PF0").unwrap(), mcu.rails.gnd);
        let vcc = mcu.sim.add_net("VX");
        mcu.sim.add_source(vcc, gnd, volts);
        let mut u3 = mcu.sim.build_component("U3", None).on(Rails { vcc, gnd });
        let driver = u3.add_driver(net, Electrical::PLACEHOLDER);
        mcu.sim.drive(driver, clock(8 * MHZ, Time::ZERO));
        mcu.sim.allow(FindingKind::UnknownInput);
        modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
        mcu.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect::<Vec<_>>()
    };
    assert_eq!(findings(2.4), []);
    assert_eq!(findings(2.2), [(FindingKind::UnknownInput, "the HSE")]);
}

/// The chip's own port may not drive or pull the pin that the clock comes in
/// on.
#[test]
fn a_port_that_pulls_osc_in_is_a_fault() {
    let (mut mcu, _) = g071(8 * MHZ);
    // An input with its pull-up on.
    modify(&mut mcu, GPIOF_MODER, 0b11, 0);
    modify(&mut mcu, GPIOF_PUPDR, 0b11, 0b01);
    let fault = refusal(&mut mcu, HSEBYP | HSEON);
    assert!(fault.contains("while a GPIO port drives or pulls its pin"), "{fault}");
}

/// The manuals do not say what becomes of the chip when the clock stops, but
/// for the clock security system, which has no model.
#[test]
fn a_clock_that_changes_while_hseon_is_set_is_a_fault() {
    let changed = "a change of the clock on the HSE's pin while HSEON is set";
    for drive in [Drive::Low, clock(9 * MHZ, Time::ZERO), clock(8 * MHZ, ns(3))] {
        let (mut mcu, driver) = g071(8 * MHZ);
        modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
        wait(&mut mcu, Time::from_us(10));
        mcu.sim.drive(driver, drive);
        let until = mcu.now() + Time::from_us(1);
        let fault = mcu.advance_to(until).unwrap_err().to_string();
        assert!(fault.contains(changed), "{drive:?}: {fault}");
    }
    let (mut mcu, driver) = g071(8 * MHZ);
    modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
    modify(&mut mcu, RCC_CR, HSEON, 0);
    mcu.sim.drive(driver, Drive::Low);
    wait(&mut mcu, Time::from_us(10));
}

/// RM0444 rev 6 section 5.4.1: HSEBYP "can be written only if the HSE
/// oscillator is disabled". It does not say what another write does, so the
/// model refuses it.
#[test]
fn a_g0_does_not_change_hsebyp_while_hseon_is_set() {
    let (mut mcu, _) = g071(8 * MHZ);
    modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
    let fault = try_modify(&mut mcu, RCC_CR, HSEBYP, 0).unwrap_err().to_string();
    assert!(fault.contains("a change of RCC_CR's HSEBYP while HSEON is set"), "{fault}");
}

/// RM0490 rev 6 section 6.4.1, HSEBYP: "Write access to the bit is only
/// effective when the HSE oscillator is disabled."
#[test]
fn a_c0_ignores_writes_to_hsebyp_while_hseon_is_set() {
    let (mut mcu, driver) = on(stm32c031::device(), "PF0");
    mcu.sim.drive(driver, clock(8 * MHZ, Time::ZERO));
    modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
    modify(&mut mcu, RCC_CR, HSEBYP, 0);
    assert_eq!(read(&mut mcu, RCC_CR) & (HSEBYP | HSEON), HSEBYP | HSEON);
    // HSEON is still set as this write is made.
    modify(&mut mcu, RCC_CR, HSEBYP | HSEON, 0);
    assert_eq!(read(&mut mcu, RCC_CR) & (HSEBYP | HSEON), HSEBYP);
    modify(&mut mcu, RCC_CR, HSEBYP, 0);
    assert_eq!(read(&mut mcu, RCC_CR) & HSEBYP, 0);
}

/// RM0444 rev 6 section 5.4.1 and RM0490 rev 6 section 6.4.1: "Other types of
/// reset: same as power-on reset, except" the "HSEBYP bit that keeps its
/// previous value."
#[test]
fn only_a_power_on_reset_clears_hsebyp() {
    for device in [stm32g071::device(), stm32c031::device()] {
        let (mut mcu, driver) = on(device, "PF0");
        mcu.sim.drive(driver, clock(8 * MHZ, Time::ZERO));
        run_from_the_hse(&mut mcu);
        mcu.reset(Reset::Software).unwrap();
        wait(&mut mcu, Time::from_ms(1));
        assert_eq!(read(&mut mcu, RCC_CR) & (HSEBYP | HSEON), HSEBYP, "{}", device.name);
        // The clock is not used now.
        mcu.sim.drive(driver, Drive::Low);
        wait(&mut mcu, Time::from_us(1));
        mcu.reset(Reset::PowerOn).unwrap();
        wait(&mut mcu, Time::from_ms(1));
        assert_eq!(read(&mut mcu, RCC_CR) & (HSEBYP | HSEON), 0, "{}", device.name);
    }
}
