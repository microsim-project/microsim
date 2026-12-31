//! Tests of the clock output MCO, the HSE's bypass and the trimming of the HSI
//! against the CH32V003 Reference Manual V1.9 ("RM") and the Datasheet V1.8
//! ("DS").

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Level, Square};
use microsim_core::units::Frequency;

use crate::ch32v003::Standalone;
use crate::testing::*;

const CTLR: u32 = RCC_CTLR;
const CFGR0: u32 = RCC_CFGR0;

/// RCC_CTLR after a reset, without HSITRIM.
const HSI_ON: u32 = 0b11;
const TRIM_16: u32 = 16 << 3;
const CTLR_RESET: u32 = TRIM_16 | HSI_ON;
const HSION: u32 = 1;
const HSEON: u32 = 1 << 16;
const HSERDY: u32 = 1 << 17;
const HSEBYP: u32 = 1 << 18;
const PLLON: u32 = 1 << 24;
const PA1PA2_RM: u32 = 1 << 15;
/// HPRE after a reset, SYSCLK divided by 3.
const HPRE_3: u32 = 0b0010 << 4;
const HPRE_2: u32 = 0b0001 << 4;

/// MODE and CNF of an output of a peripheral, push-pull at 50 MHz and at that
/// speed open-drain, and of the port.
const MULTIPLEXED: u32 = 0b1011;
const OPEN_DRAIN: u32 = 0b1111;
const PUSH_PULL: u32 = 0b0011;

const fn mco(select: u32) -> u32 {
    select << 24
}

/// The chip with PC4 as a multiplexed output.
fn on_pc4() -> Standalone {
    let mut mcu = chip();
    pins_set_up(&mut mcu, GPIOC, &[4], MULTIPLEXED);
    mcu
}

/// The clock on PC4, if it carries one.
fn clock(mcu: &Standalone) -> Option<Square> {
    mcu.nets().wave(mcu.pad("PC4").unwrap()).clock()
}

fn hz(mcu: &Standalone) -> Option<u64> {
    clock(mcu)?.hz()
}

/// The chip with a clock of `hz` on PA1, whose first rising edge is at `from`.
fn clocked(mut mcu: Standalone, hz: u64, from: Time) -> (Standalone, DriverId) {
    let driver = bench(&mut mcu, "PA1");
    mcu.drive(driver, Drive::Clock(Square::new(Frequency::from_hz(hz), from)));
    set(&mut mcu, AFIO_PCFR1, PA1PA2_RM);
    (mcu, driver)
}

/// Run past the next poll of RCC and the end of a high half.
#[track_caller]
fn settle(mcu: &mut Standalone) {
    wait(mcu, Time::from_us(1));
}

/// RM section 3.4.2: MCO is 100 for SYSCLK, 101 for the HSI, 110 for the HSE
/// and 111 for the PLL, and SYSCLK is before HPRE (figure 3-2).
#[test]
fn mco_selects_the_clock_on_pc4() {
    let mut mcu = on_pc4();
    crystal_add(&mut mcu, 8 * MHZ);
    set(&mut mcu, AFIO_PCFR1, PA1PA2_RM);
    set(&mut mcu, FLASH_ACTLR, 1);
    set(&mut mcu, CTLR, CTLR_RESET | HSEON | PLLON);
    wait(&mut mcu, Time::from_us(2_100));
    for (select, sw, expected) in [
        (0b100, 0b00, 24 * MHZ),
        (0b100, 0b01, 8 * MHZ),
        (0b100, 0b10, 48 * MHZ),
        (0b101, 0b01, 24 * MHZ),
        (0b110, 0b00, 8 * MHZ),
        (0b111, 0b00, 48 * MHZ),
    ] {
        set(&mut mcu, CFGR0, mco(select) | HPRE_2 | sw);
        settle(&mut mcu);
        assert_eq!(hz(&mcu), Some(expected), "MCO {select:03b}, SW {sw:02b}");
        assert_eq!(read(&mut mcu, CFGR0) & 0b111 << 24, mco(select));
    }
}

/// RM section 3.4.2: "0xx: no clock output." Nothing drives a multiplexed
/// output then, whose level no document gives.
#[test]
fn no_clock_is_on_pc4_with_mco_below_100() {
    let mut mcu = on_pc4();
    for select in 0b000..=0b011 {
        set(&mut mcu, CFGR0, mco(0b100) | HPRE_3);
        settle(&mut mcu);
        assert!(clock(&mcu).is_some());
        set(&mut mcu, CFGR0, mco(select) | HPRE_3);
        settle(&mut mcu);
        assert_eq!((clock(&mcu), level(&mcu, "PC4")), (None, Level::Unknown), "{select:03b}");
    }
}

/// RM section 3.3.5.4: the pin is in the "multiplexed push-pull output mode".
#[test]
fn mco_needs_pc4_as_a_multiplexed_push_pull_output() {
    let mut mcu = on_pc4();
    set(&mut mcu, CFGR0, mco(0b101) | HPRE_3);
    pins_set_up(&mut mcu, GPIOC, &[4], PUSH_PULL);
    settle(&mut mcu);
    assert_eq!(level(&mcu, "PC4"), Level::Low);
    let mut mcu = chip();
    pins_set_up(&mut mcu, GPIOC, &[4], OPEN_DRAIN);
    set(&mut mcu, CFGR0, mco(0b101) | HPRE_3);
    let until = mcu.now() + Time::from_us(1);
    let fault = mcu.advance_to(until).unwrap_err().to_string();
    assert!(fault.contains("a clock output on an open-drain GPIO pin"), "{fault}");
}

/// The manual does not say what MCO has then.
#[test]
fn mco_of_a_clock_that_is_off_is_refused() {
    let mut mcu = on_pc4();
    for select in [0b110, 0b111] {
        let mut mcu = on_pc4();
        refused(&mut mcu, CFGR0, mco(select) | HPRE_3, "a clock that is off");
    }
    set(&mut mcu, CTLR, CTLR_RESET | PLLON);
    set(&mut mcu, CFGR0, mco(0b111) | HPRE_3);
    refused(&mut mcu, CTLR, CTLR_RESET, "a clock that is off");
}

/// RM section 3.2.2: a system reset resets RCC_CFGR0.
#[test]
fn a_reset_stops_mco() {
    let mut mcu = on_pc4();
    set(&mut mcu, CFGR0, mco(0b100) | HPRE_3);
    settle(&mut mcu);
    mcu.reset(Reset::Software).unwrap();
    wait(&mut mcu, Time::from_ms(1));
    ports_enable(&mut mcu);
    pins_set_up(&mut mcu, GPIOC, &[4], MULTIPLEXED);
    settle(&mut mcu);
    assert_eq!(clock(&mcu), None);
}

/// RM section 3.3.2, "HSE Bypass": the clock on OSC_IN is the HSE. Its edges
/// are SYSCLK's and so HCLK's, here 80 ns apart. RM section 3.4.1: HSEBYP reads
/// back.
#[test]
fn the_chip_runs_at_the_edges_of_the_clock_on_pa1() {
    let (mut mcu, _) = clocked(chip(), 12_500_000, Time::from_ps(12_345));
    set(&mut mcu, CTLR, CTLR_RESET | HSEBYP);
    set(&mut mcu, CTLR, CTLR_RESET | HSEBYP | HSEON);
    settle(&mut mcu);
    assert_eq!(read(&mut mcu, CTLR), CTLR_RESET | HSEBYP | HSEON | HSERDY);
    set(&mut mcu, CFGR0, 0b01);
    settle(&mut mcu);
    assert_eq!(mcu.chip.clock().hz(), 12_500_000);
    let next = mcu.chip.clock().edge_at_or_after(mcu.now());
    for edge in next..next + 10 {
        assert_eq!(mcu.chip.clock().time_of_edge(edge).as_ps() % 80_000, 12_345);
    }
}

/// RM section 3.4.2: PLLSRC 1 is the HSE. MCO has the edges of the clock on
/// PA1.
#[test]
fn a_bypassed_hse_feeds_the_pll_and_mco() {
    let (mut mcu, _) = clocked(on_pc4(), 20 * MHZ, Time::from_ps(12_345));
    set(&mut mcu, FLASH_ACTLR, 1);
    set(&mut mcu, CTLR, CTLR_RESET | HSEBYP | HSEON);
    set(&mut mcu, CFGR0, 1 << 16 | mco(0b110) | HPRE_3);
    set(&mut mcu, CTLR, CTLR_RESET | HSEBYP | HSEON | PLLON);
    wait(&mut mcu, Time::from_us(101));
    let clock = clock(&mcu).unwrap();
    assert_eq!(clock.hz(), Some(20 * MHZ));
    assert_eq!(clock.rise_at_or_after(mcu.now()).unwrap().as_ps() % 50_000, 12_345);
    set(&mut mcu, CFGR0, 1 << 16 | 0b10);
    settle(&mut mcu);
    assert_eq!(mcu.chip.clock().hz(), 40 * MHZ);
}

/// DS table 3-9: fHSE_ext is 4 to 25 MHz.
#[test]
fn the_bypass_takes_4_to_25_mhz() {
    for (hz, taken) in [(4 * MHZ - 1, false), (4 * MHZ, true), (25 * MHZ, true), (26 * MHZ, false)]
    {
        let (mut mcu, _) = clocked(chip(), hz, Time::ZERO);
        let on = CTLR_RESET | HSEBYP | HSEON;
        if taken {
            set(&mut mcu, CTLR, on);
        } else {
            refused(&mut mcu, CTLR, on, "outside the datasheet's range");
        }
    }
}

/// RM section 3.4.1: HSEBYP "needs to be written with HSEON at 0".
#[test]
fn hsebyp_cannot_change_while_hseon_is_set() {
    let (mut mcu, _) = clocked(chip(), 8 * MHZ, Time::ZERO);
    set(&mut mcu, CTLR, CTLR_RESET | HSEBYP | HSEON);
    refused(&mut mcu, CTLR, CTLR_RESET | HSEON, "HSEBYP while HSEON");
    set(&mut mcu, CTLR, CTLR_RESET | HSEBYP);
    set(&mut mcu, CTLR, CTLR_RESET);
}

/// RM section 3.3.2: the bypass is of "an external clock source".
#[test]
fn a_clock_that_is_missing_or_stops_is_a_fault() {
    let mut mcu = chip();
    refused(&mut mcu, CTLR, CTLR_RESET | HSEBYP | HSEON, "PA1PA2_RM");
    set(&mut mcu, AFIO_PCFR1, PA1PA2_RM);
    refused(&mut mcu, CTLR, CTLR_RESET | HSEBYP | HSEON, "without a clock");
    let (mut mcu, driver) = clocked(chip(), 8 * MHZ, Time::ZERO);
    set(&mut mcu, CTLR, CTLR_RESET | HSEBYP | HSEON);
    settle(&mut mcu);
    mcu.drive(driver, Drive::Low);
    let until = mcu.now() + Time::from_us(1);
    let fault = mcu.advance_to(until).unwrap_err().to_string();
    assert!(fault.contains("a change of the clock on the HSE's pin"), "{fault}");
}

/// After HSEON is clear, the clock may stop. RM section 3.3.2: HSEON switches
/// it on.
#[test]
fn a_clock_may_stop_once_hseon_is_clear() {
    let (mut mcu, driver) = clocked(chip(), 8 * MHZ, Time::ZERO);
    set(&mut mcu, CTLR, CTLR_RESET | HSEBYP | HSEON);
    settle(&mut mcu);
    set(&mut mcu, CTLR, CTLR_RESET | HSEBYP);
    settle(&mut mcu);
    mcu.drive(driver, Drive::HighZ);
    settle(&mut mcu);
    assert_eq!(read(&mut mcu, CTLR), CTLR_RESET | HSEBYP);
}

/// RM section 3.4.1: HSITRIM is 16 by default, and a step is "about 60kHz". The
/// HSI is the chip's own, here the typical one of 24 MHz.
#[test]
fn hsitrim_moves_the_hsi_by_60_khz_a_step() {
    let mut mcu = chip();
    set(&mut mcu, CFGR0, 0);
    for (trim, hz) in [(0, 23_040_000), (15, 23_940_000), (16, 24_000_000), (31, 24_900_000)] {
        set(&mut mcu, CTLR, trim << 3 | HSION);
        assert_eq!(mcu.chip.clock().hz(), hz, "{trim}");
        assert_eq!(read(&mut mcu, CTLR), trim << 3 | HSI_ON);
    }
}

/// RM section 3.4.1: the PLL doubles the HSI as HSITRIM has it, and the nominal
/// 48 MHz stay within the flash's limit.
#[test]
fn the_pll_and_mco_follow_the_trimmed_hsi() {
    let mut mcu = on_pc4();
    set(&mut mcu, FLASH_ACTLR, 1);
    set(&mut mcu, CTLR, CTLR_RESET | PLLON);
    wait(&mut mcu, Time::from_us(101));
    set(&mut mcu, CFGR0, mco(0b101) | 0b10);
    set(&mut mcu, CTLR, 17 << 3 | HSION | PLLON);
    settle(&mut mcu);
    assert_eq!((mcu.chip.clock().hz(), hz(&mcu)), (48_120_000, Some(24_060_000)));
    mcu.reset(Reset::Software).unwrap();
    assert_eq!((read(&mut mcu, CTLR), mcu.chip.clock().hz()), (CTLR_RESET, 8 * MHZ));
}
