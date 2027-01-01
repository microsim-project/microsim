//! The ATtiny1614's pins.

use microsim_asm::avr_asm;
use microsim_core::sim::{Stop, Time};

use crate::benchmark::{Benchmark, Run, Work};
use crate::boards;

pub const BENCHMARKS: &[Benchmark] = &[Benchmark { name: "attiny1614/toggle", prepare: toggle }];

/// PA4 toggled in a busy loop, with a peripheral access every other
/// instruction.
fn toggle() -> Run {
    let mut mcu = boards::attiny1614(TOGGLE);
    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(10)), Ok(Stop::Deadline));
        let changes = mcu.nets().history(mcu.pad("PA4").unwrap()).len();
        assert!(changes > 1000, "PA4 changed only {changes} times");
        Work::cycles(mcu.cycles())
    })
}

const TOGGLE: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "
        ldi r16, 0xD8           ; the key for protected registers
        ldi r17, 0x01           ; 20 MHz / 2
        out CPU_CCP, r16
        sts CLKCTRL_MCLKCTRLB, r17
        ldi r16, 0x10
        sts PORTA_DIRSET, r16
    1:  sts PORTA_OUTTGL, r16
        rjmp 1b
    "
);
