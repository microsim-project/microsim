//! The STM32F411, a Cortex-M4 whose flash has wait states, with the arithmetic
//! program of the bare cores.
//!
//! The clock is the HSI's 16 MHz in each, which needs no wait states. RM0383
//! rev 4 table 5 has 3 of them for 100 MHz at 2.7 V and more.

use microsim_core::peripheral::Size;
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::stm32f411::{Config, Standalone, device};

use crate::benchmark::{Benchmark, Run, Work, firmware};
use crate::cores::{GROUPS, arith_check};

/// FLASH_ACR, RM0383 rev 4 section 3.8.1.
const ACR: u32 = 0x4002_3C00;

pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "stm32f411/arith", prepare: || arith(0) },
    // 3 wait states, with PRFTEN, ICEN and DCEN, and without.
    Benchmark { name: "stm32f411/arith-cached", prepare: || arith(0x703) },
    Benchmark { name: "stm32f411/arith-uncached", prepare: || arith(0x003) },
];

/// The arithmetic program, run to its end with `acr` in FLASH_ACR.
fn arith(acr: u32) -> Run {
    let config = Config::new(device()).skip_start_up();
    let mcu = Standalone::wired(config, |_, rails, chip| chip.pad("BOOT0", rails.gnd));
    let mut mcu = mcu.unwrap();
    let elf = firmware("arm/tests/firmware/arith-m4f-O2.elf");
    mcu.load(&elf_parse(&elf, EM_ARM).unwrap()).unwrap();
    mcu.write(ACR, Size::Word, acr).unwrap();
    Box::new(move || {
        // It ends in a branch to itself, with no interrupt to come.
        assert_eq!(mcu.run_until(Time::from_secs(1)), Ok(Stop::Halted));
        arith_check(GROUPS, |n| {
            let byte = mcu.read(0x2000_0000 + n as u32, Size::Byte).ok()?;
            Some(byte as u8)
        });
        Work::cycles(mcu.cycles())
    })
}
