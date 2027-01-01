//! The random number generator of the LPC55S69 against the user manual, UM11126
//! rev 2.8 sections 47.15 and 47.16, and NXP's `fsl_rng.c`.

use microsim_core::sim::{Sim, Time};
use microsim_lpc::lpc55s69::Standalone;

use crate::bench::{Bench, SYSCON, config};

const PRESETCTRLSET2: u32 = SYSCON + 0x128;
const PRESETCTRLCLR2: u32 = SYSCON + 0x148;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const RNG_BIT: u32 = 1 << 13;

const RNG: u32 = 0x4003_A000;
const RANDOM_NUMBER: u32 = RNG;
const COUNTER_VAL: u32 = RNG + 0x8;
const COUNTER_CFG: u32 = RNG + 0xC;
const ONLINE_TEST_CFG: u32 = RNG + 0x10;
const ONLINE_TEST_VAL: u32 = RNG + 0x14;
const MODULEID: u32 = RNG + 0xFFC;

/// COUNTER_CFG (table 1012).
const ONCE: u32 = 1;
const FREE_RUNNING: u32 = 2;
const FOURTH_CLOCK: u32 = 4 << 2;
const SHIFT4X_AT: u32 = 5;

fn on(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET2, RNG_BIT);
    b
}

fn rng() -> Bench {
    on(Bench::new())
}

fn refreshes(b: &mut Bench) -> u32 {
    b.read(COUNTER_VAL) >> 8 & 0x1F
}

/// MIN_CHI_SQUARED and MAX_CHI_SQUARED.
fn chi_squared(b: &mut Bench) -> (u32, u32) {
    let value = b.read(ONLINE_TEST_VAL);
    (value >> 4 & 0xF, value >> 8 & 0xF)
}

/// Tables 1012 to 1015.
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = rng();
    let registers = [COUNTER_CFG, ONLINE_TEST_CFG, ONLINE_TEST_VAL, MODULEID];
    let reset = [0, 0, 0x0F0, 0xA0B8_3200];
    assert_eq!(registers.map(|register| b.read(register)), reset);
    b.write(COUNTER_CFG, FREE_RUNNING | FOURTH_CLOCK | 3 << SHIFT4X_AT);
    b.write(ONLINE_TEST_CFG, 1);
    b.write(PRESETCTRLSET2, RNG_BIT);
    b.write(PRESETCTRLCLR2, RNG_BIT);
    assert_eq!(registers.map(|register| b.read(register)), reset);
}

/// Table 1009: a number "is computed on demand, at each time it is read".
#[test]
fn each_read_gives_another_number() {
    let mut b = rng();
    let mut numbers: Vec<_> = (0..1000).map(|_| b.read(RANDOM_NUMBER)).collect();
    let ones: u32 = numbers.iter().map(|number| number.count_ones()).sum();
    // 16000, give or take four standard deviations.
    assert!((15_640..16_360).contains(&ones), "{ones}");
    numbers.sort();
    numbers.dedup();
    assert!(numbers.len() > 995);
}

/// The numbers follow from the simulation's seed.
#[test]
fn a_run_with_the_same_seed_repeats_the_numbers() {
    let numbers = |seed| {
        let chip = Standalone::within(Sim::with_seed(seed), config(), |_, _, chip| chip).unwrap();
        let mut b = on(Bench::idling(chip));
        [(); 4].map(|()| b.read(RANDOM_NUMBER))
    };
    assert_eq!(numbers(1), numbers(1));
    assert_ne!(numbers(1), numbers(2));
}

/// A chip does not give the same numbers after each reset.
#[test]
fn a_reset_does_not_repeat_the_numbers() {
    let mut b = rng();
    let first = [(); 4].map(|()| b.read(RANDOM_NUMBER));
    b.write(PRESETCTRLSET2, RNG_BIT);
    b.write(PRESETCTRLCLR2, RNG_BIT);
    assert_ne!([(); 4].map(|()| b.read(RANDOM_NUMBER)), first);
}

/// Table 1011: REFRESH_CNT is "incremented (till max possible value)" and "any
/// access to RANDOM_NUMBER register will reset this counter". `lpc55-hal` waits
/// for it having only turned the clock on, where table 1012 has the counter
/// disabled.
#[test]
fn the_refreshes_since_the_last_number_are_counted() {
    for mode in [0, FREE_RUNNING] {
        let mut b = rng();
        b.write(COUNTER_CFG, mode);
        b.read(RANDOM_NUMBER);
        assert_eq!(refreshes(&mut b), 0);
        b.wait(Time::from_us(50)).unwrap();
        assert!((1..31).contains(&refreshes(&mut b)));
        b.wait(Time::from_ms(10)).unwrap();
        assert_eq!(refreshes(&mut b), 31);
        b.read(RANDOM_NUMBER);
        assert_eq!(refreshes(&mut b), 0);
    }
}

/// Table 1012: SHIFT4X is "to be used to add precision". That an update takes
/// four times as long with each step is an assumption from its name.
#[test]
fn more_precision_makes_the_refreshes_rarer() {
    let mut counts = [0, 1].map(|shift| {
        let mut b = rng();
        b.write(COUNTER_CFG, shift << SHIFT4X_AT);
        b.read(RANDOM_NUMBER);
        b.wait(Time::from_us(120)).unwrap();
        refreshes(&mut b)
    });
    counts[1] *= 4;
    assert!(counts[0].abs_diff(counts[1]) < 4, "{counts:?}");
}

/// Table 1012: "Counter update once. Will return to 00 once done."
#[test]
fn a_single_update_turns_the_counter_off() {
    let mut b = rng();
    b.write(COUNTER_CFG, ONCE | FOURTH_CLOCK);
    assert_eq!(b.read(COUNTER_CFG), ONCE | FOURTH_CLOCK);
    b.wait(Time::from_ms(1)).unwrap();
    assert_eq!(b.read(COUNTER_CFG), FOURTH_CLOCK);
}

/// Section 47.15.5: the lowest value of the test is above the highest until it
/// has a result, and no more than 4 is a good one. Table 1014: "This field is
/// reset when ONLINE_TEST_CFG.ACTIVATE = 0".
#[test]
fn the_chi_squared_test_passes() {
    let mut b = rng();
    b.write(COUNTER_CFG, FOURTH_CLOCK);
    b.write(ONLINE_TEST_CFG, 1);
    assert_eq!(chi_squared(&mut b), (0xF, 0));
    b.wait(Time::from_ms(1)).unwrap();
    let (lowest, highest) = chi_squared(&mut b);
    assert!(lowest < highest && highest < 4);
    b.write(ONLINE_TEST_CFG, 0);
    assert_eq!(chi_squared(&mut b), (0xF, 0));
}

/// Tables 1012 and 1013, and the registers that only read.
#[test]
fn what_is_reserved_is_refused() {
    let mut b = rng();
    for (register, value) in
        [(COUNTER_CFG, 5 << 2), (COUNTER_CFG, 3), (ONLINE_TEST_CFG, 1 << 1), (RANDOM_NUMBER, 0)]
    {
        let refusal = b.refusal(register, value);
        assert!(refusal.contains("RNG"), "{refusal}");
    }
}
