//! STM8S103F3 firmware blinking an LED on PB5 from a busy loop. Rebuild the
//! firmware with `tests/firmware/build.sh`.

use microsim_core::param::Param;
use microsim_core::sim::net::{Drive, Electrical, Level};
use microsim_core::sim::{Stop, Time};
use microsim_loader::parse_ihex;
use microsim_stm8::chip::Config;
use microsim_stm8::stm8s103::{Standalone, device};

/// The STM8S103's tTEMP, at most: DS6120 rev 15 table 20.
const MAXIMUM: Time = Time::from_us(1700);

/// The times PB5 changed after power-on, and the levels, during the first
/// `run` of simulated time of the firmware `name`, with the LED and its
/// resistor pulling PB5 up. The HSI has its typical frequency.
fn blink(name: &str, run: Time) -> Vec<(Time, Level)> {
    let path = format!("{}/tests/firmware/{name}", env!("CARGO_MANIFEST_DIR"));
    let mut mcu = Standalone::new(Config::new(device()).params(Param::Typical)).unwrap();
    mcu.load(&parse_ihex(&std::fs::read_to_string(path).unwrap()).unwrap()).unwrap();
    let pb5 = mcu.pin("PB5").unwrap();
    let led = mcu
        .sim
        .build_component("bench", None)
        .on(mcu.rails)
        .add_driver(pb5, Electrical::PLACEHOLDER);
    mcu.drive(led, Drive::PullUp);
    assert_eq!(mcu.run_until(run).unwrap(), Stop::Deadline);
    let history = mcu.nets().history(pb5).iter();
    history.copied().filter(|&(time, _)| time > Time::ZERO).collect()
}

/// The time between each change of `changes` and the next, which has to be
/// the same throughout, as the levels alternate.
fn period(changes: &[(Time, Level)]) -> u64 {
    let intervals: Vec<u64> =
        changes.windows(2).map(|pair| pair[1].0.as_ps() - pair[0].0.as_ps()).collect();
    for (pair, interval) in changes.windows(2).zip(&intervals) {
        assert_ne!(pair[0].1, pair[1].1, "{changes:?}");
        assert_eq!(*interval, intervals[0], "{changes:?}");
    }
    intervals[0]
}

/// The firmware starts after tTEMP, DS6120 rev 15 table 20, lights the LED
/// within microseconds, by pulling PB5 low, and toggles it every 100 ms or
/// so. PB5 is true open drain, table 6, so the LED's resistor pulls it up
/// when it lets go.
#[test]
fn the_led_blinks_every_100_ms() {
    let changes = blink("blink.ihx", Time::from_ms(1050));
    assert_eq!(changes.len(), 11, "{changes:?}");
    let (start, level) = changes[0];
    assert_eq!(level, Level::Low);
    assert!(start > MAXIMUM && start < MAXIMUM + Time::from_us(50), "the LED lit at {start}");
    let period = period(&changes[1..]);
    assert!(
        period > Time::from_ms(99).as_ps() && period < Time::from_ms(101).as_ps(),
        "the LED toggled every {period} ps"
    );
}

/// RM0016 rev 14 section 9.1.2: after reset the master clock is HSI/8, and
/// the firmware's write to CLK_CKDIVR makes it HSI, section 9.9.6. The same
/// loop at the clock of reset takes 8 times as long.
#[test]
fn the_led_blinks_8_times_slower_at_the_clock_of_reset() {
    let fast = period(&blink("blink.ihx", Time::from_ms(1050))[1..]);
    let slow = period(&blink("blink-2mhz.ihx", Time::from_ms(3300))[1..]);
    assert_eq!(slow, 8 * fast);
}
