//! Tests of the HSE on the STM32U545, on the whole chip: RM0456 rev 7 sections
//! 11.4.1 and 11.8.1 and DS14216 rev 5.

use microsim_core::Fault;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Square};
use microsim_core::units::Frequency;

use super::pll::REN;
use super::tests::{assert_khz, chip, pass, read, refusal, write};
use super::*;
use crate::stm32u545::Standalone;
use crate::testing::crystal_place;

const FLASH_ACR: u32 = 0x4002_2000;
const PWR_VOSR: u32 = 0x4602_080C;
/// GPIOH's MODER.
const GPIOH_MODER: u32 = 0x4202_1C00;
/// RCC_CR after reset, with MSIS and MSIK on.
pub const CR: u32 = 0x35;
pub const MHZ: u64 = 1_000_000;

/// The chip with a crystal of `hz` on PH0 and PH1 that starts in 1 ms, and with
/// the clocks of PWR and GPIOH.
pub fn with_crystal(hz: u64) -> Standalone {
    let mut mcu = powered();
    crystal_place(&mut mcu, ["PH0", "PH1"], hz, Time::from_ms(1));
    mcu
}

fn powered() -> Standalone {
    let mut mcu = chip();
    write(&mut mcu, reg::AHB3ENR, 1 << 31 | 1 << 2).unwrap();
    write(&mut mcu, reg::AHB2ENR1, 1 << 30 | 1 << 7).unwrap();
    mcu
}

/// The chip with a clock of `hz` on PH0.
pub fn with_clock(hz: u64) -> (Standalone, DriverId) {
    let mut mcu = powered();
    let (rails, net) = (mcu.rails, mcu.pad("PH0").unwrap());
    let mut u2 = mcu.sim.component_build("U2", None).on(rails);
    let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
    mcu.sim.drive(driver, clock(hz));
    (mcu, driver)
}

pub fn clock(hz: u64) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), Time::from_ns(7)))
}

/// Set the voltage range, and wait until it is there.
pub fn range_set(mcu: &mut Standalone, range: u32) {
    mcu.write(PWR_VOSR, Size::Word, (4 - range) << 16).unwrap();
    pass(mcu, Time::from_us(100));
}

/// The text of the fault of setting `bits` in RCC_CR.
#[track_caller]
fn fault(mcu: &mut Standalone, bits: u32) -> String {
    write(mcu, reg::CR, CR | bits).unwrap_err().to_string()
}

/// RM0456 rev 7 section 11.8.1: HSERDY indicates "that the HSE oscillator is
/// stable", and "Once the HSEON bit is cleared, HSERDY goes low after six HSE
/// clock cycles".
#[test]
fn hserdy_follows_the_crystal_and_drops_six_cycles_after_hseon() {
    let mut mcu = with_crystal(4 * MHZ);
    write(&mut mcu, reg::CIER, HSERDYF).unwrap();
    write(&mut mcu, reg::CR, CR | HSEON).unwrap();
    pass(&mut mcu, Time::from_us(990));
    assert_eq!((read(&mut mcu, reg::CR), read(&mut mcu, reg::CIFR)), (CR | HSEON, 0));
    pass(&mut mcu, Time::from_us(20));
    assert_eq!(read(&mut mcu, reg::CR), CR | HSEON | HSERDY);
    assert_eq!(read(&mut mcu, reg::CIFR), HSERDYF);
    write(&mut mcu, reg::CR, CR).unwrap();
    // Six cycles are 1.5 µs.
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, reg::CR), CR | HSERDY);
    let what = "switching a clock on again before its ready flag in RCC_CR drops";
    assert_eq!(write(&mut mcu, reg::CR, CR | HSEON), refusal(what));
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, reg::CR), CR);
}

/// RM0456 rev 7 section 11.4.9: the switch occurs "only if the target clock
/// source is ready", and a clock that is SYSCLK may not stop.
#[test]
fn sysclk_runs_from_the_hse_once_it_is_ready() {
    let mut mcu = with_crystal(12 * MHZ);
    write(&mut mcu, reg::CR, CR | HSEON).unwrap();
    write(&mut mcu, reg::CFGR1, HSE).unwrap();
    pass(&mut mcu, Time::from_us(900));
    assert_eq!(read(&mut mcu, reg::CFGR1), HSE, "still MSIS");
    pass(&mut mcu, Time::from_us(200));
    assert_eq!(read(&mut mcu, reg::CFGR1), HSE << 2 | HSE);
    assert_khz(&mut mcu, 12_000);
    let what = "switching a clock off that is SYSCLK or is asked to be";
    assert_eq!(write(&mut mcu, reg::CR, CR), refusal(what));
}

/// RM0456 rev 7 section 11.8.9: PLL1SRC 11 selects the HSE. 16 MHz / 2 × 27 / 4
/// is 54 MHz, for which voltage range 3 is enough.
#[test]
fn pll1_runs_from_the_hse() {
    let mut mcu = with_crystal(16 * MHZ);
    range_set(&mut mcu, 3);
    mcu.write(FLASH_ACR, Size::Word, 2).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_HSE | 1 << 8 | REN).unwrap();
    write(&mut mcu, reg::PLL1DIVR, 3 << 24 | 1 << 16 | 1 << 9 | 26).unwrap();
    write(&mut mcu, reg::CR, CR | HSEON).unwrap();
    let what = "PLL1 on a source that is not ready (RM0456 rev 7 section 11.4.6)";
    assert_eq!(write(&mut mcu, reg::CR, CR | HSEON | PLL1ON), refusal(what));
    pass(&mut mcu, Time::from_us(1100));
    write(&mut mcu, reg::CR, CR | HSEON | PLL1ON).unwrap();
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    pass(&mut mcu, Time::from_us(60));
    assert_khz(&mut mcu, 54_000);
    // Section 11.8.1: HSEON "cannot be reset if the HSE oscillator is used
    // directly or indirectly as the system clock".
    let what = "switching off the source of a PLL or the booster while it runs";
    assert_eq!(write(&mut mcu, reg::CR, CR | PLL1ON), refusal(what));
}

#[test]
fn pll1_from_the_hse_needs_it_to_have_run() {
    let mut mcu = powered();
    range_set(&mut mcu, 3);
    write(&mut mcu, reg::PLL1CFGR, FROM_HSE | REN).unwrap();
    let what = "PLL1 without a source (RCC_PLLxCFGR PLLxSRC)";
    assert_eq!(write(&mut mcu, reg::CR, CR | PLL1ON), refusal(what));
}

/// DS14216 rev 5 table 80: fOSC_IN is 4 to 50 MHz.
#[test]
fn a_crystal_is_4_to_50_mhz() {
    for (hz, ok) in [(4 * MHZ, true), (50 * MHZ, true), (4 * MHZ - 1, false), (50 * MHZ + 1, false)]
    {
        let mut mcu = with_crystal(hz);
        range_set(&mut mcu, 3);
        let result = write(&mut mcu, reg::CR, CR | HSEON).map_err(|fault| fault.to_string());
        let what = "a crystal outside the HSE's 4 to 50 MHz (RCC_CR HSEON)";
        assert_eq!(result.is_ok(), ok, "{hz}");
        assert!(ok || result.unwrap_err().contains(what), "{hz}");
    }
    let what = "the HSE on a board without an HSE crystal (RCC_CR HSEON)";
    assert_eq!(write(&mut powered(), reg::CR, CR | HSEON), refusal(what));
}

/// RM0456 rev 7 table 115: the HSE runs at up to 25 MHz in voltage range 4.
#[test]
fn the_hse_has_25_mhz_in_voltage_range_4() {
    let what = "the HSE above 25 MHz in voltage range 4 (RM0456 rev 7 table 115)";
    let mut mcu = with_crystal(25 * MHZ);
    write(&mut mcu, reg::CR, CR | HSEON).unwrap();
    let mut mcu = with_crystal(26 * MHZ);
    assert_eq!(write(&mut mcu, reg::CR, CR | HSEON), refusal(what));
    // Nor may the range go down while it runs.
    range_set(&mut mcu, 3);
    write(&mut mcu, reg::CR, CR | HSEON).unwrap();
    let result: Result<(), Fault> = mcu.write(PWR_VOSR, Size::Word, 0);
    assert!(result.unwrap_err().to_string().contains(what));
}

/// RM0456 rev 7 section 11.4.1: with HSEBYP, a clock on OSC_IN drives the HSE.
/// Its edges are HCLK's.
#[test]
fn sysclk_runs_from_a_clock_on_osc_in() {
    let (mut mcu, driver) = with_clock(8 * MHZ);
    write(&mut mcu, reg::CR, CR | HSEBYP | HSEON).unwrap();
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, reg::CR), CR | HSEBYP | HSEON | HSERDY);
    write(&mut mcu, reg::CFGR1, HSE).unwrap();
    assert_khz(&mut mcu, 8_000);
    // The clock's edges are 7 ns after whole periods of 125 ns.
    let cycle = mcu.chip.clock().edge_at_or_after(mcu.now());
    for edge in cycle..cycle + 10 {
        assert_eq!(mcu.time_of_cycle(edge).as_ps() % 125_000, 7_000);
    }
    // The clock has to stay as it is while HSEON is set.
    mcu.sim.drive(driver, clock(9 * MHZ));
    let until = mcu.sim.now() + Time::from_us(1);
    let what = "a change of the clock on the HSE's pin while HSEON is set";
    assert!(mcu.advance_to(until).unwrap_err().to_string().contains(what));
}

/// DS14216 rev 5 table 78: a clock on OSC_IN has 4 to 50 MHz in the analog
/// mode, and up to 55 MHz without a minimum in the digital mode, HSEEXT.
#[test]
fn a_clock_on_osc_in_has_the_limits_of_its_mode() {
    let out = "a clock on the HSE's pin outside the datasheet's range (RCC_CR HSEBYP)";
    for (hz, mode, ok) in [
        (4 * MHZ, 0, true),
        (3 * MHZ, 0, false),
        (50 * MHZ, 0, true),
        (51 * MHZ, 0, false),
        (MHZ, HSEEXT, true),
        (55 * MHZ, HSEEXT, true),
        (56 * MHZ, HSEEXT, false),
    ] {
        let (mut mcu, _) = with_clock(hz);
        range_set(&mut mcu, 3);
        if ok {
            write(&mut mcu, reg::CR, CR | HSEBYP | mode | HSEON).unwrap();
        } else {
            assert!(fault(&mut mcu, HSEBYP | mode | HSEON).contains(out), "{hz}");
        }
    }
    let missing = "the HSE bypass without a clock on its pin (RCC_CR HSEBYP and HSEON)";
    assert!(fault(&mut powered(), HSEBYP | HSEON).contains(missing));
}

/// RM0456 rev 7 section 13.3.13: the oscillator "takes control of its
/// associated pins", but with a user external clock "only the pin is reserved
/// for clock input, and the OSC_OUT or OSC32_OUT pin can still be used as
/// normal GPIO".
#[test]
fn the_hse_has_osc_out_only_with_a_crystal() {
    let taken = "a change of a GPIO pin that the HSE has while it runs";
    let output = |mcu: &mut Standalone, pin: u32| {
        let moder = mcu.read(GPIOH_MODER, Size::Word).unwrap();
        let moder = moder & !(0b11 << (2 * pin)) | 1 << (2 * pin);
        mcu.write(GPIOH_MODER, Size::Word, moder).map_err(|fault| fault.to_string())
    };
    let mut mcu = with_crystal(8 * MHZ);
    write(&mut mcu, reg::CR, CR | HSEON).unwrap();
    assert!(output(&mut mcu, 1).unwrap_err().contains(taken));
    write(&mut mcu, reg::CR, CR).unwrap();
    output(&mut mcu, 1).unwrap();
    let (mut mcu, _) = with_clock(8 * MHZ);
    write(&mut mcu, reg::CR, CR | HSEBYP | HSEON).unwrap();
    assert!(output(&mut mcu, 0).unwrap_err().contains(taken));
    output(&mut mcu, 1).unwrap();
}

/// RM0456 rev 7 section 11.8.1: HSEBYP and HSEEXT "can be written only if the
/// HSE oscillator is disabled".
#[test]
fn hsebyp_and_hseext_stay_while_hseon_is_set() {
    let (mut mcu, _) = with_clock(8 * MHZ);
    write(&mut mcu, reg::CR, CR | HSEBYP | HSEON).unwrap();
    let what = "a change of RCC_CR's HSEBYP or HSEEXT while HSEON is set";
    assert_eq!(write(&mut mcu, reg::CR, CR | HSEON), refusal(what));
    assert_eq!(write(&mut mcu, reg::CR, CR | HSEBYP | HSEEXT | HSEON), refusal(what));
}

/// RM0456 rev 7 section 11.8.1: "HSEBYP and HSEEXT are cleared upon power-on
/// reset. They are not affected upon other types of reset."
#[test]
fn hsebyp_and_hseext_are_kept_until_a_power_on_reset() {
    let (mut mcu, _) = with_clock(8 * MHZ);
    write(&mut mcu, reg::CR, CR | HSEBYP | HSEEXT | HSEON).unwrap();
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), CR | HSEBYP | HSEEXT);
    mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), CR);
}
