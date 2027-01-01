//! The CH32V003's pins.

use microsim_core::sim::{Stop, Time};

use crate::benchmark::{Benchmark, Run, Work};
use crate::boards::{self, ch32v003_asm};

pub const BENCHMARKS: &[Benchmark] = &[Benchmark { name: "ch32v003/toggle", prepare: toggle }];

/// PC0 toggled in a busy loop, with a peripheral access every few
/// instructions.
fn toggle() -> Run {
    let mut mcu = boards::ch32v003(TOGGLE);
    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Deadline));
        let changes = mcu.nets().history(mcu.pad("PC0").unwrap()).len();
        assert!(changes > 1000, "PC0 changed only {changes} times");
        Work::cycles(mcu.cycles())
    })
}

const TOGGLE: &[u8] = ch32v003_asm!(
    "
        li a0, 0x40021000       # RCC
        sw zero, 0x04(a0)       # CFGR0: HCLK is the HSI, 24 MHz
        li a1, 0x10
        sw a1, 0x18(a0)         # APB2PCENR: port C
        li a0, 0x40011000       # GPIOC
        li a1, 0x44444443
        sw a1, 0(a0)            # CFGLR: PC0 a push-pull output
    1:  lw a1, 0x0C(a0)         # OUTDR
        xori a1, a1, 1
        sw a1, 0x0C(a0)
        j 1b
    "
);
