//! The nRF52840's PWM0 and TIMER0, which count 16 MHz.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;

use super::{idle, pwm as run_pwm};
use crate::benchmark::Run;
use crate::boards;

/// `OUT[0]`, on P0.13. The PWM plays one value, and goes on with it.
pub fn pwm() -> Run {
    run_pwm(boards::nrf52840(PWM), "P0.13", 16_000_000, 1000)
}

pub fn timer_idle() -> Run {
    idle(boards::nrf52840(TIMER_IDLE), |mcu| {
        // TASKS_CAPTURE[0] and CC[0]
        mcu.write(0x4000_8040, Size::Word, 1).unwrap();
        mcu.read(0x4000_8540, Size::Word).unwrap()
    })
}

const PWM: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .p2align 2
        .word 0x20040000, reset
        .thumb_func
    reset:
        ldr r0, =0x50000734     @ PIN_CNF[13]: output
        movs r1, #3
        str r1, [r0]
        ldr r0, =0x20000100     @ high for the first 250 of the period
        movw r1, #0x80FA
        str r1, [r0]
        ldr r3, =0x4001C500     @ PWM0
        movs r1, #13
        str r1, [r3, #0x60]     @ PSEL.OUT[0]
        movs r1, #1
        str r1, [r3]            @ ENABLE
        movw r1, #1000
        str r1, [r3, #0x08]     @ COUNTERTOP
        str r0, [r3, #0x20]     @ SEQ[0].PTR
        movs r1, #1
        str r1, [r3, #0x24]     @ SEQ[0].CNT
        ldr r3, =0x4001C000
        str r1, [r3, #0x08]     @ TASKS_SEQSTART[0]
    1:  wfi
        b 1b
    "
);

const TIMER_IDLE: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .p2align 2
        .word 0x20040000, reset
        .thumb_func
    reset:
        ldr r3, =0x40008000     @ TIMER0
        movs r1, #3
        str r1, [r3, #0x508]    @ BITMODE: 32 bits
        movs r1, #0
        str r1, [r3, #0x510]    @ PRESCALER
        movs r1, #1
        str r1, [r3]            @ TASKS_START
    1:  wfi
        b 1b
    "
);
