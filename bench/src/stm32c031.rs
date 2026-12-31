//! The STM32C031, a Cortex-M0+ with its peripherals.

mod spi;

use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::stm32c031::{Config, Standalone, device};

use crate::benchmark::{Benchmark, Run, Work, firmware};

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32c031/toggle", prepare: toggle },
    Benchmark { name: "stm32c031/blink", prepare: blink },
    Benchmark { name: "stm32c031/spi", prepare: spi::polled },
    Benchmark { name: "stm32c031/spi-dma", prepare: spi::dma },
];

/// The chip with the firmware `name`, from power-on: what is measured is the
/// firmware, not the wait for tRSTTEMPO.
fn chip(name: &str) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = firmware(&format!("stm32/tests/firmware/{name}"));
    mcu.load(&elf_parse(&elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// Runs `mcu` for `time`, in which PA5 changes at least `changes` times.
fn pa5_run(mut mcu: Standalone, time: Time, changes: usize) -> Run {
    Box::new(move || {
        assert_eq!(mcu.run_until(time).unwrap(), Stop::Deadline);
        let changed = mcu.nets().history(mcu.pad("PA5").unwrap()).len();
        assert!(changed >= changes, "PA5 changed only {changed} times");
        Work::cycles(mcu.cycles())
    })
}

/// PA5 toggled in a busy loop, with a peripheral access every few
/// instructions.
fn toggle() -> Run {
    pa5_run(chip("toggle.elf"), Time::from_ms(20), 1000)
}

/// PA5 blinked from SysTick, asleep in WFI almost all the time.
fn blink() -> Run {
    pa5_run(chip("blink.elf"), Time::from_secs(1), 2)
}
