//! Tests of the clock output MCO, on whole chips. PA1 carries it with AF15:
//! PY32F030 Datasheet V1.8 section 3.1.
//!
//! RM is the PY32F030 Reference Manual V1.6.

use microsim_core::sim::net::{Level, Wave};
use microsim_loader::Segment;

use super::*;
use crate::py32f030::Config;
use crate::testing::{Bench, HSE_PADS, LSE_PADS, add_crystal};
use crate::{py32f002a, py32f003};

const BASE: u32 = 0x4002_1000;
const GPIOA_MODER: u32 = 0x5000_0000;
const GPIOA_AFRL: u32 = GPIOA_MODER + 0x20;

const MHZ: u64 = 1_000_000;

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// RCC_CFGR's MCOSEL and MCOPRE.
fn select(select: u32, pre: u32) -> u32 {
    pre << 28 | select << 24
}

/// `b` with PA1 on AF15.
fn on_pa1(mut b: Bench) -> Bench {
    b.set(0x34, 1 << 5 | 1).or(GPIOA_AFRL, 0xF << 4);
    let moder = b.mcu.read(GPIOA_MODER, Size::Word).unwrap();
    b.mcu.write(GPIOA_MODER, Size::Word, moder & !(0b11 << 2) | 0b10 << 2).unwrap();
    b
}

fn bench() -> Bench {
    on_pa1(Bench::new(BASE))
}

/// The PY32F030 with an HSE of 24 MHz and an LSE, and every clock but the PLL
/// on and ready.
fn with_all_clocks() -> Bench {
    let mut b = bench();
    for (pads, hz) in [(HSE_PADS, 24 * MHZ), (LSE_PADS, 32_768)] {
        let ends = pads.map(|pad| b.mcu.pin(pad).unwrap());
        add_crystal(&mut b.mcu.sim, ends, b.mcu.rails.gnd, hz, Some(us(100)));
    }
    // PWREN and DBP.
    b.or(BASE + 0x3C, 1 << 28).or(0x4000_7000, 1 << 8);
    b.set(ECSCR, ECSCR_RESET | 0b11 << 2).set(CR, HSION | HSEON).set(BDCR, LSEON).set(CSR, LSION);
    wait(&mut b, us(1_000));
    b
}

#[track_caller]
fn wait(b: &mut Bench, time: Time) {
    let until = b.mcu.now() + time;
    b.mcu.advance_to(until).unwrap();
}

/// The clock on PA1, if it carries one, as its frequency over its divider.
fn clock(b: &Bench) -> Option<(u64, u32)> {
    let clock = b.mcu.nets().wave(b.mcu.pin("PA1").unwrap()).clock()?;
    Some((clock.frequency().as_hz(), clock.divider()))
}

/// The rising edges of PA1 in the last `time`.
fn rises(b: &Bench, time: Time) -> Vec<Time> {
    let now = b.mcu.now();
    let changes = b.mcu.nets().changes_in(b.mcu.pin("PA1").unwrap(), now - time..now);
    changes.filter(|change| change.to == Level::High).map(|change| change.time).collect()
}

/// RM section 8.6.3 lists MCOSEL: SYSCLK, HSI, HSE, LSI and LSE. The HSI and
/// SYSCLK are 8 MHz after reset, and the LSI is 32.768 kHz.
#[test]
fn mcosel_selects_the_clock_on_the_pin() {
    let clocks =
        [(0b001, 8 * MHZ), (0b011, 8 * MHZ), (0b100, 24 * MHZ), (0b110, 32_768), (0b111, 32_768)];
    for (value, hz) in clocks {
        let mut b = with_all_clocks();
        b.set(CFGR, select(value, 0));
        wait(&mut b, us(10_100));
        let count = rises(&b, us(10_000)).len() as u64;
        assert!(count.abs_diff(hz / 100) <= 1, "{value:#05b}: {count}");
    }
}

/// RM section 8.6.3: MCOSEL 101 is the PLL, which doubles its input (section
/// 8.1.5).
#[test]
fn the_pll_is_output() {
    let mut b = with_all_clocks();
    b.set(PLLCFGR, PLLSRC).set(CR, HSION | HSEON | PLLON).set(CFGR, select(0b101, 0b010));
    wait(&mut b, us(100));
    assert_eq!((clock(&b), rises(&b, us(10)).len()), (Some((48 * MHZ, 4)), 120));
    let fault = b.refused(CR, HSION | HSEON);
    assert!(fault.contains("a clock output (RCC_CFGR MCOSEL) of a clock that is off"), "{fault}");
}

/// PY32F040 Reference Manual V0.2 section 8.5.3: MCOSEL 1000 is HCLK and 1001
/// PCLK. PY32F040 Datasheet V1.1 table 3-3: MCO is AF0 of PA8.
#[test]
fn hclk_and_pclk_are_output_by_the_py32f040() {
    let config = Config::new(crate::py32f040::device());
    let mut b = Bench::with(config, BASE).enable(BASE + 0x34, 1);
    let moder = b.mcu.read(GPIOA_MODER, Size::Word).unwrap();
    b.mcu.write(GPIOA_MODER, Size::Word, moder & !(0b11 << 16) | 0b10 << 16).unwrap();
    // HPRE divides by 2 and PPRE by 4.
    for (value, hz) in [(0b1000, 4 * MHZ), (0b1001, MHZ), (0b0001, 8 * MHZ)] {
        b.set(CFGR, value << 24 | 0b101 << 12 | 0b1000 << 8);
        wait(&mut b, us(20));
        let wave = b.mcu.nets().wave(b.mcu.pin("PA8").unwrap()).clock().unwrap();
        assert_eq!(wave.frequency().as_hz() / u64::from(wave.divider()), hz, "{value:#06b}");
    }
}

/// RM section 8.6.3: MCOPRE divides by 1 to 128, a power of two.
#[test]
fn mcopre_divides_the_clock() {
    for pre in 0..8 {
        let mut b = bench();
        b.set(CFGR, select(0b001, pre));
        wait(&mut b, us(20));
        assert_eq!(clock(&b), Some((8 * MHZ, 1 << pre)), "MCOPRE {pre}");
        assert_eq!(b.read(CFGR), select(0b001, pre));
    }
}

/// SYSCLK has the chip's edges. RM figure 8-1: MCO takes it before HPRE, and
/// the HSI before HSIDIV.
#[test]
fn mco_takes_its_clocks_before_hpre_and_hsidiv() {
    let mut b = bench();
    b.set(CR, HSION | 0b010 << 11).set(CFGR, select(0b001, 0) | 0b1000 << 8);
    wait(&mut b, us(20));
    assert_eq!((clock(&b), b.mcu.chip.clock().hz()), (Some((8 * MHZ, 4)), MHZ));
    for edge in rises(&b, us(10)).iter().step_by(2) {
        let cycle = b.mcu.chip.clock().edge_at_or_after(*edge);
        let time = b.mcu.time_of_cycle(cycle);
        assert!(time == *edge || time == *edge + Time::from_ns(500), "{edge:?}");
    }
    b.set(CFGR, select(0b011, 0));
    wait(&mut b, us(20));
    assert_eq!(clock(&b), Some((8 * MHZ, 1)));
}

/// A change of the HSI's frequency (RM section 8.6.2) reaches the output, which
/// ends the high half that it is in.
#[test]
fn the_output_follows_a_change_of_the_hsi() {
    for value in [0b001, 0b011] {
        let mut b = bench();
        b.set(CFGR, select(value, 0));
        wait(&mut b, us(20));
        // The factory's trim for 16 MHz.
        b.set(ICSCR, LSI_TRIM_RESET | FACTORY[2].1);
        wait(&mut b, us(2));
        assert_eq!(clock(&b), Some((16 * MHZ, 1)));
        let now = b.mcu.now();
        let pin = b.mcu.pin("PA1").unwrap();
        let changes: Vec<_> = b.mcu.nets().changes_in(pin, now - us(4)..now).collect();
        let shortest = changes.windows(2).map(|pair| pair[1].time - pair[0].time).min();
        assert!(shortest >= Some(Time::from_ns(31)), "{shortest:?}");
    }
}

/// The HSI_10M has no model. RM of the PY32F003 V1.5 section 8.6.3: 101 and 111
/// are reserved there, and in that of the PY32F002A V1.4 010 is
/// too.
#[test]
fn clocks_that_the_chip_or_the_model_lacks_are_refused() {
    let fault = bench().refused(CFGR, select(0b010, 0));
    assert!(fault.contains("the clock output MCO of the HSI_10M (RCC_CFGR MCOSEL)"), "{fault}");
    let f003 = || Bench::with(Config::new(py32f003::device()), BASE);
    let f002a = || Bench::with(Config::new(py32f002a::device()), BASE);
    let lacks = "a clock in an RCC register that the PY32F030 has and this chip not";
    for value in [0b101, 0b111] {
        assert!(on_pa1(f003()).refused(CFGR, select(value, 0)).contains(lacks));
    }
    for value in [0b010, 0b101, 0b111] {
        assert!(on_pa1(f002a()).refused(CFGR, select(value, 0)).contains(lacks));
    }
    for chip in [f003(), f002a()] {
        let mut b = on_pa1(chip);
        b.set(CFGR, select(0b011, 0b001));
        wait(&mut b, us(20));
        let count = rises(&b, us(10)).len();
        assert_eq!(count, 40, "8 MHz over 2");
    }
}

/// The manual does not say that MCO starts its clock, nor what it carries while
/// that is off.
#[test]
fn mco_of_a_clock_that_is_off_is_refused() {
    let off = "a clock output (RCC_CFGR MCOSEL) of a clock that is off";
    for value in 0b100..=0b111 {
        let mut b = bench();
        assert!(b.refused(CFGR, select(value, 0)).contains(off), "{value:#05b}");
        assert_eq!(b.read(CFGR), 0, "nothing changed");
    }
    for (value, offset, rest) in [(0b100, CR, HSION), (0b110, CSR, 0), (0b111, BDCR, 0)] {
        let mut b = with_all_clocks();
        b.set(CFGR, select(value, 0));
        assert!(b.refused(offset, rest).contains(off), "{value:#05b}");
    }
}

/// RM section 8.6.3: with MCOSEL at 000, "No clock, MCO output disabled". It
/// does not say what the pin does. A reset has that too.
#[test]
fn a_pin_without_a_clock_is_at_a_level_nobody_knows() {
    let mut b = bench();
    let unknown = Wave::Steady(Level::Unknown);
    let pin = b.mcu.pin("PA1").unwrap();
    assert_eq!(b.mcu.nets().wave(pin), unknown);
    b.set(CFGR, select(0b001, 0));
    wait(&mut b, us(20));
    b.set(CFGR, 0);
    wait(&mut b, us(20));
    assert_eq!(b.mcu.nets().wave(pin), unknown);
    b.set(CFGR, select(0b001, 0));
    wait(&mut b, us(20));
    b.system_reset();
    assert_eq!((clock(&b), b.read(CFGR)), (None, 0));
    let mut b = on_pa1(b);
    assert_eq!(b.mcu.nets().wave(pin), unknown);
    b.set(CFGR, select(0b001, 0));
    wait(&mut b, us(20));
    assert_eq!(clock(&b), Some((8 * MHZ, 1)));
}

/// RM says nothing of MCO in Stop mode.
#[test]
fn stop_mode_with_mco_on_is_refused() {
    for (value, refused) in [(select(0b001, 0), true), (0, false)] {
        let mut b = bench();
        // Sets SLEEPDEEP in the SCR and sleeps: `ldr r0, =0xE000ED10`,
        // `movs r1, #4`, `str r1, [r0]`, `wfi`, `b .`.
        let words =
            [0x2000_1000_u32, 0x0800_0009, 0x2104_4802, 0xBF30_6001, 0xBF00_E7FE, 0xE000_ED10];
        let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
        b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
        b.set(CFGR, value);
        let until = b.mcu.now() + us(50);
        let result = b.mcu.advance_to(until).map_err(|fault| fault.to_string());
        let stop = "Stop mode with a clock output on (RCC_CFGR MCOSEL)";
        assert_eq!(result.is_err_and(|fault| fault.contains(stop)), refused, "{value:#x}");
    }
}
