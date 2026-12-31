//! Timers that put a PWM on a pin, and timers that only count.
//!
//! The PWM is high for a quarter of its period, of about 1000 cycles of the
//! timer's clock where the timer counts that far. The core sets the timer up
//! before the measurement starts, and then sleeps. An idle timer counts with
//! nothing on its output and without an interrupt.

mod avr;
mod msp430g2553;
mod nrf52840;
mod rp2040;
mod stm32;
mod stm8s103;

use microsim_core::chip::{Core, Standalone};
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};

use crate::benchmark::{Benchmark, Run, Work};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32c031/tim3-pwm", prepare: stm32::tim3_pwm },
    Benchmark { name: "stm32c031/tim3-idle", prepare: stm32::tim3_idle },
    Benchmark { name: "stm32u545/lptim1-pwm", prepare: stm32::lptim1_pwm },
    Benchmark { name: "rp2040/pwm", prepare: rp2040::pwm },
    Benchmark { name: "rp2040/pwm-idle", prepare: rp2040::idle },
    Benchmark { name: "nrf52840/pwm", prepare: nrf52840::pwm },
    Benchmark { name: "nrf52840/timer-idle", prepare: nrf52840::timer_idle },
    Benchmark { name: "atmega328p/timer0-pwm", prepare: avr::timer0_pwm },
    Benchmark { name: "atmega328p/timer1-pwm", prepare: avr::timer1_pwm },
    Benchmark { name: "atmega328p/timer1-idle", prepare: avr::timer1_idle },
    Benchmark { name: "atmega32u4/timer4-pwm", prepare: avr::timer4_pwm },
    Benchmark { name: "stm8s103/tim2-pwm", prepare: stm8s103::pwm },
    Benchmark { name: "stm8s103/tim2-idle", prepare: stm8s103::idle },
    Benchmark { name: "msp430g2553/ta0-pwm", prepare: msp430g2553::pwm },
    Benchmark { name: "msp430g2553/ta0-idle", prepare: msp430g2553::idle },
];

/// The periods of a PWM that are measured.
const PERIODS: u64 = 1000;

/// How long an idle timer counts.
const IDLE: Time = Time::from_ms(100);

/// When every chip has started, and its timer runs.
const SET_UP: Time = Time::from_ms(5);

/// Runs `mcu`, whose timer puts a PWM on `pin` with a period of `cycles` of its
/// clock of `hz`.
fn pwm<C: Core + 'static>(mut mcu: Standalone<C>, pin: &str, hz: u64, cycles: u64) -> Run {
    let pin = mcu.pad(pin).unwrap();
    assert_eq!(mcu.advance_to(SET_UP), Ok(Stop::Deadline));
    let before = mcu.nets().history(pin).len();
    let time = move |cycles| Time::from_ps(cycles * 1_000_000_000 / (hz / 1_000));
    Box::new(move || {
        assert_eq!(mcu.advance_to(SET_UP + time(PERIODS * cycles)), Ok(Stop::Deadline));
        let changes = &mcu.nets().history(pin)[before..];
        assert!(changes.len().abs_diff(2 * PERIODS as usize) <= 1, "{} changes", changes.len());
        for pulse in changes.windows(2).filter(|pulse| pulse[0].1 == Level::High) {
            let high = (pulse[1].0 - pulse[0].0).as_ps();
            let quarter = time(cycles / 4).as_ps();
            assert!(high.abs_diff(quarter) <= quarter / 1000, "high for {high} ps");
        }
        Work::periods(PERIODS)
    })
}

/// Runs `mcu`, whose timer only counts, for [`IDLE`]. `count` reads its
/// counter.
fn idle<C: Core + 'static>(
    mut mcu: Standalone<C>,
    count: impl Fn(&mut Standalone<C>) -> u32 + 'static,
) -> Run {
    assert_eq!(mcu.advance_to(SET_UP), Ok(Stop::Deadline));
    let (start, before) = (mcu.cycles(), count(&mut mcu));
    Box::new(move || {
        assert_eq!(mcu.advance_to(SET_UP + IDLE), Ok(Stop::Deadline));
        assert_ne!(count(&mut mcu), before, "the timer does not count");
        Work::cycles(mcu.cycles() - start)
    })
}
