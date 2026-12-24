//! Tests of the clock outputs on whole chips, whose registers the test reads
//! and writes, as a debugger would.
//!
//! PA8 carries MCO, and PA10 MCO2 on the C0: table 13 of DS13867 rev 4 and
//! DS12232 rev 5.

use microsim_arm::mcu::Standalone;
use microsim_core::param::Param;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::Wave;
use microsim_core::{Fault, FindingKind};
use microsim_loader::Segment;

use super::*;
use crate::stm32c031::Mcu;
use crate::testing::place_crystal;
use crate::{Config, Description, stm32c031, stm32g071};

const RCC_CR: u32 = 0x4002_1000;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_PLLCFGR: u32 = 0x4002_100C;
const RCC_IOPENR: u32 = 0x4002_1034;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_CSR1: u32 = 0x4002_105C;
const RCC_CSR2: u32 = 0x4002_1060;
const PWR_CR1: u32 = 0x4000_7000;
const GPIOA_MODER: u32 = 0x5000_0000;
const GPIOA_OTYPER: u32 = GPIOA_MODER + 0x04;
const GPIOA_AFRH: u32 = GPIOA_MODER + 0x24;

const HSION: u32 = 1 << 8;
const HSIDIV: u32 = 0b111 << 11;
const HSEON: u32 = 1 << 16;
const HSEBYP: u32 = 1 << 18;
const PLLON: u32 = 1 << 24;
const HPRE: u32 = 0b1111 << 8;

/// MCOSEL's and MCO2SEL's values.
const SYSCLK: u32 = 0b0001;
const HSI: u32 = 0b0011;
const HSE: u32 = 0b0100;
const PLLR: u32 = 0b0101;
const LSI: u32 = 0b0110;
const LSE: u32 = 0b0111;

const MHZ: u64 = 1_000_000;

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// RCC_CFGR's MCOSEL and MCOPRE.
fn mco(select: u32, pre: u32) -> u32 {
    pre << 28 | select << 24
}

/// `device` running the instructions of `code`, two to a word, with PA8 on AF0
/// and PA10 on AF3.
fn running(device: &'static Description, code: &[u32]) -> Standalone {
    running_as(Config::new(device).params(Param::Typical), code)
}

/// [`running`], on a chip from `config`.
fn running_as(config: Config, code: &[u32]) -> Standalone {
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    // The stack's top and the reset vector.
    let words = [&[0x2000_0400, 0x0800_0009], code].concat();
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    modify(&mut mcu, RCC_IOPENR, 0, 1);
    modify(&mut mcu, GPIOA_AFRH, 0, 3 << 8);
    modify(&mut mcu, GPIOA_MODER, 0b11_0011 << 16, 0b10_0010 << 16);
    mcu
}

/// `device` in an endless loop, `b .`.
fn chip(device: &'static Description) -> Standalone {
    running(device, &[0xE7FE_E7FE])
}

/// The STM32C031, whose SYSCLK is 12 MHz after reset.
fn c031() -> Standalone {
    chip(stm32c031::device())
}

/// `device` with an HSE of 8 MHz and an LSE, and every clock on and ready.
fn with_all_clocks(device: &'static Description) -> Standalone {
    let mut mcu = chip(device);
    place_crystal(&mut mcu, ["PF0", "PF1"], 8 * MHZ, us(100));
    place_crystal(&mut mcu, ["PC14", "PC15"], 32_768, us(100));
    // PWREN and DBP, for the G0's LSEON.
    modify(&mut mcu, RCC_APBENR1, 0, 1 << 28);
    if device.name == stm32g071::device().name {
        modify(&mut mcu, PWR_CR1, 0, 1 << 8);
    }
    modify(&mut mcu, RCC_CR, 0, HSEON);
    modify(&mut mcu, RCC_CSR1, 0, 1);
    modify(&mut mcu, RCC_CSR2, 0, 1);
    wait(&mut mcu, us(1_000));
    mcu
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

/// The text of the fault that the change raises.
#[track_caller]
fn refusal(mcu: &mut Standalone, address: u32, clear: u32, set: u32) -> String {
    try_modify(mcu, address, clear, set).unwrap_err().to_string()
}

/// Let `time` pass.
#[track_caller]
fn wait(mcu: &mut Standalone, time: Time) {
    let until = mcu.now() + time;
    mcu.advance_to(until).unwrap();
}

/// The clock on `pad`, if it carries one, as its frequency over its divider.
fn clock_on(mcu: &Standalone, pad: &str) -> Option<(u64, u32)> {
    let clock = mcu.nets().wave(mcu.pin(pad).unwrap()).clock()?;
    Some((clock.frequency().as_hz(), clock.divider()))
}

/// The stretches of PA8 from `from` to `to`, but the first: when each begins,
/// and its level.
fn changes(mcu: &Standalone, from: Time, to: Time) -> Vec<(Time, Level)> {
    let changes = mcu.nets().changes_in(mcu.pin("PA8").unwrap(), from..to);
    changes.map(|change| (change.time, change.to)).collect()
}

fn rises(mcu: &Standalone, from: Time, to: Time) -> Vec<Time> {
    let highs = changes(mcu, from, to).into_iter().filter(|&(_, level)| level == Level::High);
    highs.map(|(time, _)| time).collect()
}

/// The outputs of the HSI48 and of SYSCLK, which comes from it, are off by as
/// much as it is. Firmware may measure the one with the other.
///
/// DS13867 rev 4 table 41 has the HSI48 from 47.92 to 48.40 MHz at 30 °C.
/// SYSCLK is a quarter of it after reset (RM0490 rev 6 section 6.4.1).
#[test]
fn an_hsi48_that_is_off_is_output_as_it_is() {
    let config = Config::new(stm32c031::device()).param("fHSI48", "48.4 MHz").unwrap();
    let mut mcu = running_as(config, &[0xE7FE_E7FE]);
    assert_eq!(mcu.chip.clock().hz(), 12_100_000);
    for (select, divider) in [(HSI, 1), (SYSCLK, 4)] {
        modify(&mut mcu, RCC_CFGR, 0xF << 24, mco(select, 0));
        wait(&mut mcu, us(10));
        assert_eq!(clock_on(&mcu, "PA8"), Some((48_400_000, divider)), "{select:#06b}");
    }
}

/// RM0490 rev 6 section 6.4.3 lists the C0's MCOSEL: SYSCLK, HSI48, HSE, LSI
/// and LSE. RM0444 rev 6 section 5.4.3 has the G0's: SYSCLK, HSI16, HSE,
/// PLLRCLK, LSI and LSE.
#[test]
fn mcosel_selects_the_clock_on_the_pin() {
    let c0 = [(SYSCLK, 12 * MHZ), (HSI, 48 * MHZ), (HSE, 8 * MHZ), (LSI, 32_000), (LSE, 32_768)];
    let g0 = [(SYSCLK, 16 * MHZ), (HSI, 16 * MHZ), (HSE, 8 * MHZ), (LSI, 32_000), (LSE, 32_768)];
    for (device, clocks) in [(stm32c031::device(), c0), (stm32g071::device(), g0)] {
        for (select, hz) in clocks {
            let mut mcu = with_all_clocks(device);
            modify(&mut mcu, RCC_CFGR, 0, mco(select, 0));
            wait(&mut mcu, us(100));
            let from = mcu.now();
            wait(&mut mcu, us(10_000));
            let count = rises(&mcu, from, from + us(10_000)).len() as u64;
            // The LSI differs from chip to chip.
            let tolerance = if select == LSI { hz / 100 / 10 } else { 1 };
            let expected = hz / 100;
            assert!(
                count.abs_diff(expected) <= tolerance,
                "{} {select:#06b}: {count}",
                device.name
            );
        }
    }
}

/// RM0444 rev 6 section 5.4.3: MCOSEL 0101 is PLLRCLK. The PLL makes 64 MHz of
/// HSI16 here, with M 1, N 8 and R 2.
#[test]
fn the_g0_puts_out_its_pll() {
    let mut mcu = chip(stm32g071::device());
    let pllren = 1 << 28;
    modify(&mut mcu, RCC_PLLCFGR, u32::MAX, 0b10 | 8 << 8 | 1 << 29 | pllren);
    modify(&mut mcu, RCC_CR, 0, PLLON);
    modify(&mut mcu, RCC_CFGR, 0, mco(PLLR, 0b011));
    wait(&mut mcu, us(100));
    let from = mcu.now();
    wait(&mut mcu, us(10));
    assert_eq!(rises(&mcu, from, from + us(10)).len(), 80, "64 MHz over 8");
    modify(&mut mcu, RCC_PLLCFGR, pllren, 0);
    wait(&mut mcu, us(1));
    assert_eq!(mcu.nets().wave(mcu.pin("PA8").unwrap()), Wave::Steady(Level::Low));
}

/// RM0490 rev 6 section 6.4.3: MCOPRE divides by 1 to 128, a power of two.
#[test]
fn mcopre_divides_the_clock() {
    for pre in 0..8 {
        let mut mcu = c031();
        wait(&mut mcu, us(1));
        modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, pre));
        wait(&mut mcu, us(1));
        assert_eq!(clock_on(&mcu, "PA8"), Some((48 * MHZ, 4 << pre)), "MCOPRE {pre}");
        let edges = rises(&mcu, us(0), mcu.now());
        let cycle = mcu.chip.clock().edge_at_or_after(edges[0]);
        assert_eq!(mcu.time_of_cycle(cycle), edges[0], "it starts with an edge of SYSCLK");
    }
}

/// RM0490 rev 6 section 6.2.13: "The MCO and MCO2 pins output, independently of
/// each other, the clock selected".
#[test]
fn mco2_is_independent_of_mco() {
    let mut mcu = c031();
    modify(&mut mcu, RCC_CFGR, 0, 0b010 << 20 | HSI << 16);
    wait(&mut mcu, us(1));
    assert_eq!((clock_on(&mcu, "PA8"), clock_on(&mcu, "PA10")), (None, Some((48 * MHZ, 4))));
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0));
    wait(&mut mcu, us(1));
    modify(&mut mcu, RCC_CFGR, 0xFF << 16, 0);
    wait(&mut mcu, us(1));
    assert_eq!((clock_on(&mcu, "PA8"), clock_on(&mcu, "PA10")), (Some((48 * MHZ, 4)), None));
    assert_eq!(read(&mut mcu, RCC_CFGR), mco(SYSCLK, 0));
}

/// RM0490 rev 6 section 6.4.3: 0010 and 0101 are reserved, and on the C031
/// MCOSEL[3], MCOPRE[3], MCO2SEL[3] and MCO2PRE[3]. RM0444 rev 6 section 5.4.3:
/// 0010 and 1000 to 1011 are on the G0B1 and G0C1 only, and the values above
/// are "no clock".
#[test]
fn reserved_clocks_are_refused() {
    let reserved = "a reserved clock of a clock output (RCC_CFGR MCOSEL or MCO2SEL)";
    let mut mcu = c031();
    for value in [mco(0b0010, 0), mco(0b0101, 0), 0b0010 << 16, 0b0101 << 16] {
        assert!(refusal(&mut mcu, RCC_CFGR, 0, value).contains(reserved), "{value:#x}");
    }
    for bit in [19, 23, 27, 31] {
        let fault = refusal(&mut mcu, RCC_CFGR, 0, 1 << bit);
        assert!(fault.contains("setting a reserved bit in an RCC register"), "{bit}: {fault}");
    }
    let mut mcu = chip(stm32g071::device());
    for select in [0b0010, 0b1000, 0b1001, 0b1010, 0b1011] {
        assert!(refusal(&mut mcu, RCC_CFGR, 0, mco(select, 0)).contains(reserved), "{select:#b}");
    }
    for select in 0b1100..=0b1111 {
        modify(&mut mcu, RCC_CFGR, 0xF << 24, mco(select, 0));
        wait(&mut mcu, us(1));
        assert_eq!(clock_on(&mcu, "PA8"), None, "{select:#b}");
    }
}

/// RM0490 does not say that an output starts its clock, nor what it carries
/// while that is off.
#[test]
fn an_output_of_a_clock_that_is_off_is_refused_on_the_c0() {
    let off = "a clock output (RCC_CFGR MCOSEL) of a clock that is off";
    let mut mcu = c031();
    for select in [HSE, LSI, LSE] {
        assert!(refusal(&mut mcu, RCC_CFGR, 0, mco(select, 0)).contains(off), "{select:#b}");
        assert_eq!(read(&mut mcu, RCC_CFGR), 0, "nothing changed");
    }
    // Switched off while it is output.
    for (select, address, bit) in [(HSE, RCC_CR, HSEON), (LSI, RCC_CSR2, 1), (LSE, RCC_CSR1, 1)] {
        let mut mcu = with_all_clocks(stm32c031::device());
        modify(&mut mcu, RCC_CFGR, 0, mco(select, 0));
        assert!(refusal(&mut mcu, address, bit, 0).contains(off), "{select:#b}");
    }
    // The HSI, with the HSE as SYSCLK.
    let mut mcu = with_all_clocks(stm32c031::device());
    modify(&mut mcu, RCC_CFGR, 0, mco(HSI, 0) | 0b001);
    wait(&mut mcu, us(10));
    assert!(refusal(&mut mcu, RCC_CR, HSION, 0).contains(off));
}

/// RM0444 rev 6 section 5.4.3 does not say what MCO carries with no clock.
/// A revision B STM32G071 on a NUCLEO-G071RB drives it low with MCOSEL at 0
/// and as a reset clears MCOSEL, with the pull up or down.
#[test]
fn the_g0s_output_is_low_with_no_clock() {
    let mut mcu = chip(stm32g071::device());
    let pin = mcu.pin("PA8").unwrap();
    assert_eq!(mcu.nets().wave(pin), Wave::Steady(Level::Low));
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0b111));
    wait(&mut mcu, us(100));
    modify(&mut mcu, RCC_CFGR, 0xFF << 24, 0);
    wait(&mut mcu, us(100));
    assert_eq!(mcu.nets().wave(pin), Wave::Steady(Level::Low));
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0));
    wait(&mut mcu, us(1));
    mcu.reset(Reset::External).unwrap();
    wait(&mut mcu, us(100));
    modify(&mut mcu, RCC_IOPENR, 0, 1);
    modify(&mut mcu, GPIOA_MODER, 0b11 << 16, 0b10 << 16);
    assert_eq!(mcu.nets().wave(pin), Wave::Steady(Level::Low));
}

/// A revision B STM32G071 on a NUCLEO-G071RB drives MCO low with HSI16, the
/// HSE, the PLL, the LSI or the LSE that MCOSEL selects off, and with PLLREN
/// clear. MCOSEL starts none of them: RCC_CR and RCC_CSR stay at their reset
/// values. An oscillator that then starts is output.
#[test]
fn the_g0s_output_of_a_clock_that_is_off_is_low() {
    let low = Wave::Steady(Level::Low);
    for select in [HSE, PLLR, LSI, LSE] {
        let mut mcu = chip(stm32g071::device());
        modify(&mut mcu, RCC_CFGR, 0, mco(select, 0));
        wait(&mut mcu, us(1_000));
        assert_eq!(mcu.nets().wave(mcu.pin("PA8").unwrap()), low, "{select:#06b}");
        let ready = (read(&mut mcu, RCC_CR), read(&mut mcu, RCC_CSR2) & 0b11);
        assert_eq!(ready, (0x0000_0500, 0), "{select:#06b}");
        if select == LSI {
            modify(&mut mcu, RCC_CSR2, 0, 1);
            wait(&mut mcu, us(1_000));
            assert_eq!(clock_on(&mcu, "PA8"), Some((32_000, 1)));
        }
    }
    // Switched off while it is output, HSI16 with the HSE as SYSCLK.
    let clocks =
        [(HSE, RCC_CR, HSEON), (HSI, RCC_CR, HSION), (LSI, RCC_CSR2, 1), (LSE, RCC_CSR1, 1)];
    for (select, address, bit) in clocks {
        let mut mcu = with_all_clocks(stm32g071::device());
        let sw = if select == HSI { 0b001 } else { 0 };
        modify(&mut mcu, RCC_CFGR, 0, mco(select, 0) | sw);
        wait(&mut mcu, us(10));
        assert!(clock_on(&mcu, "PA8").is_some(), "{select:#06b}");
        modify(&mut mcu, address, bit, 0);
        wait(&mut mcu, us(100));
        assert_eq!(mcu.nets().wave(mcu.pin("PA8").unwrap()), low, "{select:#06b}");
    }
}

/// An oscillator that starts is output from when it is ready.
#[test]
fn an_oscillator_that_starts_is_output_once_it_is_ready() {
    let mut mcu = c031();
    place_crystal(&mut mcu, ["PF0", "PF1"], 8 * MHZ, us(100));
    modify(&mut mcu, RCC_CR, 0, HSEON);
    let on = mcu.now();
    modify(&mut mcu, RCC_CFGR, 0, mco(HSE, 0));
    wait(&mut mcu, us(200));
    let edges = rises(&mcu, on, mcu.now());
    let start = edges[0] - on;
    assert!((us(100)..us(101)).contains(&start), "{start:?}");
    assert_eq!(edges[1] - edges[0], Time::from_ns(125));
}

/// SYSCLK has the edges of the chip's clock. RM0490 rev 6 figure 9: MCO takes
/// it before HPRE, whose changes do not disturb it.
#[test]
fn sysclk_is_output_before_hpre_and_with_the_chips_edges() {
    let mut mcu = c031();
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0b001));
    wait(&mut mcu, us(1));
    let from = mcu.now();
    wait(&mut mcu, us(1));
    modify(&mut mcu, RCC_CFGR, HPRE, 0b1010 << 8);
    wait(&mut mcu, us(5));
    assert_eq!(mcu.chip.clock().hz(), 12 * MHZ / 8);
    let edges = rises(&mcu, from, from + us(5));
    assert_eq!(edges.len(), 30, "12 MHz over 2");
    for pair in edges.windows(2) {
        let period = (pair[1] - pair[0]).as_ps();
        assert!((166_666..=166_667).contains(&period), "{period}");
    }
    // Every fourth is one of HCLK's.
    let cycles = edges.iter().filter(|&&edge| {
        let cycle = mcu.chip.clock().edge_at_or_after(edge);
        mcu.time_of_cycle(cycle).as_ps().abs_diff(edge.as_ps()) <= 1
    });
    assert!(cycles.count() >= 6);
}

/// An output of SYSCLK follows it from one clock to another.
#[test]
fn an_output_of_sysclk_follows_it() {
    let mut mcu = with_all_clocks(stm32c031::device());
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0));
    wait(&mut mcu, us(1));
    let from = mcu.now();
    modify(&mut mcu, RCC_CFGR, 0b111, 0b001);
    wait(&mut mcu, us(3));
    assert_eq!(clock_on(&mcu, "PA8"), Some((8 * MHZ, 1)));
    // HSISYS at 6 MHz, once SW is back, and then the undivided HSI48.
    modify(&mut mcu, RCC_CR, HSIDIV, 0b011 << 11);
    modify(&mut mcu, RCC_CFGR, 0b111, 0);
    wait(&mut mcu, us(3));
    assert_eq!(clock_on(&mcu, "PA8"), Some((48 * MHZ, 8)));
    modify(&mut mcu, RCC_CFGR, 0b1111 << 24, mco(HSI, 0b010));
    wait(&mut mcu, us(3));
    assert_eq!(clock_on(&mcu, "PA8"), Some((48 * MHZ, 4)));
    modify(&mut mcu, RCC_CFGR, 0b111 << 28, mco(0, 0b101));
    wait(&mut mcu, us(3));
    assert_eq!(clock_on(&mcu, "PA8"), Some((48 * MHZ, 32)));
    assert!(changes(&mcu, from, mcu.now()).len() > 100);
}

/// RM0490 rev 6 section 6.4.3 and RM0444 rev 6 section 5.4.3: "This clock
/// output may have some truncated cycles at startup or during MCO clock source
/// switching." A revision B STM32G071 on a NUCLEO-G071RB changes at once, in
/// the middle of a high half of SYSCLK over 128: to no clock, to the LSI, and
/// to SYSCLK over 64.
#[test]
fn a_change_of_the_clock_cuts_the_half_it_is_in_short() {
    let to =
        [(0, None), (mco(LSI, 0), Some((32_000, 1))), (mco(SYSCLK, 0b110), Some((16 * MHZ, 64)))];
    for (value, clock) in to {
        let mut mcu = with_all_clocks(stm32g071::device());
        let pin = mcu.pin("PA8").unwrap();
        modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0b111));
        wait(&mut mcu, us(20));
        while mcu.nets().level(pin) != Level::High {
            wait(&mut mcu, Time::from_ns(250));
        }
        // A high half is 4 µs.
        wait(&mut mcu, us(1));
        modify(&mut mcu, RCC_CFGR, 0xFF << 24, value);
        wait(&mut mcu, Time::from_ns(250));
        assert_eq!(clock_on(&mcu, "PA8"), clock, "{value:#x}");
        if clock.is_none() {
            assert_eq!(mcu.nets().wave(pin), Wave::Steady(Level::Low));
        }
    }
}

/// With the bypassed HSE as SYSCLK, the output has the edges of the clock on
/// OSC_IN.
#[test]
fn a_bypassed_hse_passes_through_with_its_edges() {
    for select in [SYSCLK, HSE] {
        let mut mcu = c031();
        let (rails, net) = (mcu.rails, mcu.pin("PF0").unwrap());
        let mut u2 = mcu.sim.build_component("U2", None).on(rails);
        let driver = u2.add_driver(net, Electrical::PLACEHOLDER);
        let clock = Square::new(Frequency::from_hz(12_500_000), Time::from_ns(7));
        mcu.sim.drive(driver, Drive::Clock(clock));
        modify(&mut mcu, RCC_IOPENR, 0, 1 << 5);
        modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
        modify(&mut mcu, RCC_CFGR, 0, mco(select, 0) | 0b001);
        wait(&mut mcu, us(10));
        let from = mcu.now();
        wait(&mut mcu, us(1));
        let edges = rises(&mcu, from, from + us(1));
        assert!(edges.len() >= 12);
        assert!(edges.iter().all(|edge| edge.as_ps() % 80_000 == 7_000), "{edges:?}");
    }
}

/// With MCOSEL at 0, "no clock" (RM0490 rev 6 section 6.4.3), the manual does
/// not say what the pin does, and reading it is a finding.
#[test]
fn a_pin_without_a_clock_is_at_a_level_nobody_knows() {
    let mut mcu = c031();
    let pin = mcu.pin("PA8").unwrap();
    assert_eq!(mcu.nets().wave(pin), Wave::Steady(Level::Unknown));
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0b111));
    wait(&mut mcu, us(100));
    let from = mcu.now();
    modify(&mut mcu, RCC_CFGR, 0xFF << 24, 0);
    wait(&mut mcu, us(100));
    assert_eq!(mcu.nets().wave(pin), Wave::Steady(Level::Unknown));
    let last = mcu.nets().changes_in(pin, ..mcu.now()).filter(|change| change.time >= from);
    assert!(last.count() <= 3, "it stops within the period it is in");
    mcu.sim.allow(FindingKind::UnknownInput);
    modify(&mut mcu, GPIOA_OTYPER, 0, 0);
    mcu.read(GPIOA_MODER + 0x10, Size::Word).unwrap();
    assert_eq!(mcu.sim.findings()[0].kind, FindingKind::UnknownInput);
}

/// A clock on an open-drain pin is pulled low and let go, which has no model.
#[test]
fn a_clock_on_an_open_drain_pin_is_a_fault() {
    let mut mcu = c031();
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0));
    wait(&mut mcu, us(1));
    let result = try_modify(&mut mcu, GPIOA_OTYPER, 0, 1 << 8);
    let until = mcu.now() + us(1);
    let fault = result.and_then(|()| mcu.advance_to(until)).unwrap_err().to_string();
    assert!(fault.contains("a clock output on an open-drain pin (GPIO OTYPER)"), "{fault}");
}

/// A revision B STM32G071 on a NUCLEO-G071RB has MCO on the LSI go on in Stop
/// 0 and Stop 1, waking the core with an EXTI event at each rising edge, and
/// MCO of SYSCLK not. RM0444 rev 6 section 5.2.15 does not say. Stop mode is
/// refused with MCO of a clock that it stops, whose level is not known then.
#[test]
fn the_g0s_output_of_the_lsi_goes_on_in_stop_mode() {
    // As for the C0's Stop mode below.
    let code = [0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];
    let mut mcu = running(stm32g071::device(), &code);
    modify(&mut mcu, RCC_CSR2, 0, 1);
    wait(&mut mcu, us(200));
    modify(&mut mcu, RCC_CFGR, 0, mco(LSI, 0));
    wait(&mut mcu, us(100));
    let from = mcu.now();
    wait(&mut mcu, us(1_000));
    let gated = mcu.chip.shared::<crate::Shared>().stopped.unwrap();
    assert!(!mcu.chip.domains().running(gated), "the chip is in Stop mode");
    assert_eq!(clock_on(&mcu, "PA8"), Some((32_000, 1)));
    assert!((31..=33).contains(&rises(&mcu, from, mcu.now()).len()), "32 periods in 1 ms");
    let mut mcu = running(stm32g071::device(), &code);
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0));
    let until = mcu.now() + us(10);
    let fault = mcu.advance_to(until).unwrap_err().to_string();
    assert!(fault.contains("Stop mode with a clock output on (RCC_CFGR MCOSEL)"), "{fault}");
}

/// RM0490 rev 6 section 6.2.13 has it that LSCO "remains available in Stop
/// mode", and says nothing of MCO.
#[test]
fn stop_mode_with_an_output_on_is_refused() {
    for (value, refused) in [(mco(SYSCLK, 0), true), (HSI << 16, true), (0, false)] {
        // Sets SLEEPDEEP in the SCR and sleeps: `ldr r0, =0xE000ED10`,
        // `movs r1, #4`, `str r1, [r0]`, `wfi`, `b .`.
        let code = [0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];
        let mut mcu = running(stm32c031::device(), &code);
        modify(&mut mcu, RCC_CFGR, 0, value);
        let until = mcu.now() + us(10);
        let result = mcu.advance_to(until).map_err(|fault| fault.to_string());
        let stop = "Stop mode with a clock output on (RCC_CFGR MCOSEL)";
        assert_eq!(result.is_err_and(|fault| fault.contains(stop)), refused, "{value:#x}");
    }
}

/// RM0490 rev 6 table 39: in Standby the pins are in analog mode, so the clock
/// is off them.
#[test]
fn standby_takes_the_clock_off_the_pin() {
    // As for Stop mode.
    let code = [0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];
    let mut mcu = running(stm32c031::device(), &code);
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0));
    // PWREN, and LPMS at 3.
    modify(&mut mcu, RCC_APBENR1, 0, 1 << 28);
    modify(&mut mcu, PWR_CR1, 0b111, 0b011);
    assert_eq!(clock_on(&mcu, "PA8"), Some((48 * MHZ, 4)));
    wait(&mut mcu, us(100));
    assert_eq!(mcu.nets().wave(mcu.pin("PA8").unwrap()), Wave::Steady(Level::Floating));
}

/// RM0490 rev 6 section 6.4.3: RCC_CFGR resets to 0, "no clock".
#[test]
fn a_reset_stops_the_output() {
    let mut mcu = c031();
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0));
    wait(&mut mcu, us(1));
    mcu.reset(Reset::External).unwrap();
    wait(&mut mcu, us(100));
    assert_eq!((clock_on(&mcu, "PA8"), read(&mut mcu, RCC_CFGR)), (None, 0));
    // It starts again as after power-on.
    modify(&mut mcu, RCC_IOPENR, 0, 1);
    modify(&mut mcu, GPIOA_MODER, 0b11 << 16, 0b10 << 16);
    assert_eq!(mcu.nets().wave(mcu.pin("PA8").unwrap()), Wave::Steady(Level::Unknown));
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0));
    wait(&mut mcu, us(1));
    assert_eq!(clock_on(&mcu, "PA8"), Some((48 * MHZ, 4)));
}

/// U1's MCO is on U2's OSC_IN, which runs from it as a bypassed HSE.
#[test]
fn one_chip_runs_from_the_clock_output_of_another() {
    let mut mcu = c031();
    modify(&mut mcu, RCC_CFGR, 0, mco(SYSCLK, 0b001));
    wait(&mut mcu, us(10));
    let (u1, wire, rails) = (mcu.id, mcu.pin("PA8").unwrap(), mcu.rails);
    let words = [0x2000_0400_u32, 0x0800_0009, 0xE7FE_E7FE];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    let config = Config::new(stm32c031::device()).params(Param::Typical).skip_start_up();
    let u2 = Mcu::builder("U2", config).connect("PF0", wire).rails(rails);
    let u2 = u2.load(&[Segment { addr: 0x0800_0000, data }]);
    mcu.id = u2.build(&mut mcu.sim).unwrap();
    wait(&mut mcu, us(1));
    modify(&mut mcu, RCC_IOPENR, 0, 1 << 5);
    modify(&mut mcu, RCC_CR, 0, HSEBYP | HSEON);
    modify(&mut mcu, RCC_CFGR, 0b111, 0b001);
    wait(&mut mcu, us(10));
    assert_eq!(mcu.chip.clock().hz(), 6 * MHZ);
    let time = mcu.time_of_cycle(mcu.cycles());
    mcu.id = u1;
    let cycle = mcu.chip.clock().edge_at_or_after(time - Time::from_ps(1));
    assert!(mcu.time_of_cycle(cycle).as_ps().abs_diff(time.as_ps()) <= 1);
}

/// RM0490 rev 6 section 9.1.1: I2C_PA10_FMP, bit 23 of SYSCFG_CFGR1, changes
/// what PA10 drives through, not what it carries.
#[test]
fn a_clock_goes_on_while_its_pin_enters_and_leaves_fast_mode_plus() {
    let mut mcu = c031();
    modify(&mut mcu, 0x4002_1040, 0, 1); // SYSCFG in RCC_APBENR2
    modify(&mut mcu, RCC_CFGR, 0, SYSCLK << 16);
    wait(&mut mcu, us(5));
    let from = mcu.now();
    assert_eq!(clock_on(&mcu, "PA10"), Some((48 * MHZ, 4)));
    for (clear, set) in [(0, 1 << 23), (1 << 23, 0)] {
        modify(&mut mcu, 0x4001_0000, clear, set);
        wait(&mut mcu, us(5));
        assert_eq!(clock_on(&mcu, "PA10"), Some((48 * MHZ, 4)));
    }
    let changes = mcu.nets().changes_in(mcu.pin("PA10").unwrap(), from..mcu.now());
    let changes: Vec<_> = changes.skip(1).map(|change| (change.time, change.to)).collect();
    assert!(changes.iter().all(|(_, level)| matches!(level, Level::High | Level::Low)));
    // Two edges in each of 12 cycles per microsecond.
    let expected = (mcu.now() - from).as_ps() * 24 / 1_000_000;
    assert!(changes.len().abs_diff(expected as usize) <= 1, "{} edges", changes.len());
    assert!(changes.windows(2).all(|pair| pair[0].1 != pair[1].1));
    assert!(mcu.sim.findings().is_empty());
}
