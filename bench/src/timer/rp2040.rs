//! Slice 0 of the RP2040's PWM, which counts clk_sys, the ROSC's 6.5 MHz.

use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_rp::rp2040::{Config, Standalone, device};

use super::{idle as run_idle, pwm as run_pwm};
use crate::benchmark::Run;
use crate::rp2040::rom;

fn chip(elf: &[u8]) -> Standalone {
    Standalone::new(Config::new(device(), &rom(elf)).params(Param::Typical)).unwrap()
}

/// Channel A, on GPIO0.
pub fn pwm() -> Run {
    run_pwm(chip(PWM), "GPIO0", 6_500_000, 1000)
}

pub fn idle() -> Run {
    // CH0_CTR
    run_idle(chip(IDLE), |mcu| mcu.read(0x4005_0008, Size::Word).unwrap())
}

const PWM: &[u8] = thumb_asm!(
    "
        ldr r0, =0x4000F000     @ RESETS, clearing
        ldr r1, =0x4120         @ PWM, IO_BANK0 and PADS_BANK0
        str r1, [r0]
        ldr r0, =0x40014000     @ IO_BANK0
        movs r1, #4             @ the PWM
        str r1, [r0, #0x04]     @ GPIO0_CTRL
        ldr r0, =0x40050000     @ PWM
        movs r1, #250
        str r1, [r0, #0x0C]     @ CH0_CC
        ldr r1, =999
        str r1, [r0, #0x10]     @ CH0_TOP
        movs r1, #1
        str r1, [r0]            @ CH0_CSR: EN
    1:  wfi
        b 1b
    "
);

const IDLE: &[u8] = thumb_asm!(
    "
        ldr r0, =0x4000F000     @ RESETS, clearing
        ldr r1, =0x4000         @ PWM
        str r1, [r0]
        ldr r0, =0x40050000     @ PWM
        movs r1, #1
        str r1, [r0]            @ CH0_CSR: EN
    1:  wfi
        b 1b
    "
);
