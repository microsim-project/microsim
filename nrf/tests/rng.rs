//! The RNG. 4413_417 v1.11 section 6.21.

use microsim_core::peripheral::Reset;
use microsim_core::sim::{Sim, Time};
use microsim_loader::Segment;
use microsim_nrf::nrf52840::{Config, Standalone, device};

use crate::chip::{Bus, idle, wait};

const RNG: u32 = 0x4000_D000;
const START: u32 = RNG;
const STOP: u32 = RNG + 0x004;
const VALRDY: u32 = RNG + 0x100;
const SHORTS: u32 = RNG + 0x200;
const INTENSET: u32 = RNG + 0x304;
const CONFIG: u32 = RNG + 0x504;
const VALUE: u32 = RNG + 0x508;

/// The next `count` numbers of an RNG that was started.
fn numbers(mcu: &mut Standalone, count: usize) -> Vec<u32> {
    let mut next = || {
        while mcu.get(VALRDY) == 0 {
            wait(mcu, Time::from_us(1));
        }
        mcu.set(VALRDY, 0);
        mcu.get(VALUE)
    };
    (0..count).map(|_| next()).collect()
}

/// A chip in a simulation with `seed`, whose firmware only sleeps.
fn seeded(seed: u64) -> Standalone {
    let config = Config::new(device()).part("nRF52840-QIAA-F");
    let mut mcu = Standalone::within(Sim::with_seed(seed), config, |_, _, chip| chip).unwrap();
    // WFI, and a branch back to it.
    let words = [0x2004_0000_u32, 9, 0xE7FD_BF30];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: 0, data }]).unwrap();
    mcu
}

/// Section 6.21.4.1: tRNG,START is 128 µs, and a number takes 30 µs, or 120 µs
/// with the bias correction.
#[test]
fn numbers_come_at_their_pace() {
    for (config, us) in [(0, 30), (1, 120)] {
        let mut mcu = idle();
        mcu.set(CONFIG, config);
        mcu.set(INTENSET, 1);
        mcu.set(START, 1);
        let start = mcu.now();
        for n in 1..4 {
            let ready = start + Time::from_us(128 + n * us);
            mcu.advance_to(ready - Time::from_ns(100)).unwrap();
            assert_eq!(mcu.get(VALRDY), 0);
            mcu.advance_to(ready + Time::from_ns(100)).unwrap();
            assert_eq!(mcu.get(VALRDY), 1);
            assert!(mcu.requested(13));
            mcu.set(VALRDY, 0);
        }
    }
}

/// Section 6.21.3.8: VALUE is 0 to 255.
#[test]
fn the_numbers_are_spread_over_a_byte() {
    let mut mcu = idle();
    mcu.set(START, 1);
    let numbers = numbers(&mut mcu, 4000);
    let ones = (0..8).map(|bit| numbers.iter().filter(|&n| n >> bit & 1 != 0).count());
    for ones in ones {
        assert!((1850..2150).contains(&ones), "{ones}");
    }
    assert_eq!(numbers.iter().max(), Some(&255));
    assert_eq!(numbers.iter().min(), Some(&0));
}

/// The numbers follow from the simulation's seed, and a reset does not start
/// them over.
#[test]
fn a_seed_gives_the_same_numbers_again() {
    let draw = |seed| {
        let mut mcu = seeded(seed);
        mcu.set(START, 1);
        let before = numbers(&mut mcu, 8);
        mcu.reset(Reset::Software).unwrap();
        assert_eq!([mcu.get(VALUE), mcu.get(VALRDY)], [0, 0]);
        mcu.set(START, 1);
        let after = numbers(&mut mcu, 8);
        assert_ne!(before, after);
        (before, after)
    };
    assert_eq!(draw(1), draw(1));
    assert_ne!(draw(1), draw(2));
}

/// Section 6.21.3.4: the shortcut VALRDY_STOP.
#[test]
fn the_shortcut_stops_after_a_number() {
    let mut mcu = idle();
    mcu.set(SHORTS, 1);
    mcu.set(START, 1);
    numbers(&mut mcu, 1);
    wait(&mut mcu, Time::from_us(1000));
    assert_eq!(mcu.get(VALRDY), 0);
    mcu.set(SHORTS, 0);
    mcu.set(START, 1);
    numbers(&mut mcu, 2);
    mcu.set(STOP, 1);
    wait(&mut mcu, Time::from_us(1000));
    assert_eq!(mcu.get(VALRDY), 0);
}

/// The document does not define it. On an nRF52840-QIAA-D the next number came
/// as if there had been no second START.
#[test]
fn a_second_start_does_nothing() {
    let mut mcu = idle();
    mcu.set(START, 1);
    numbers(&mut mcu, 1);
    wait(&mut mcu, Time::from_us(20));
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(11));
    assert_eq!(mcu.get(VALRDY), 1);
}

/// What the document does not define.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    for (register, value) in [(CONFIG, 1), (CONFIG, 2), (VALUE, 0)] {
        let mut mcu = idle();
        mcu.set(START, 1);
        assert!(mcu.try_set(register, value).is_err(), "{register:#x}");
    }
}
