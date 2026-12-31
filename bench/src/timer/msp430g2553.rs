//! The MSP430G2553's Timer0_A, which counts SMCLK, 16 MHz.

use microsim_asm::msp430_asm;
use microsim_core::peripheral::Size;

use super::{idle as run_idle, pwm as run_pwm};
use crate::benchmark::Run;
use crate::boards;

/// TA0.1, on P1.2.
pub fn pwm() -> Run {
    run_pwm(boards::msp430g2553(PWM), "P1.2", 16_000_000, 1000)
}

pub fn idle() -> Run {
    // TA0R
    run_idle(boards::msp430g2553(IDLE), |mcu| mcu.read(0x0170, Size::Half).unwrap())
}

const PWM: &[u8] = msp430_asm!(
    "
        mov #0x5A80, &0x0120    ; WDTCTL: hold
        clr.b &0x0056           ; DCOCTL
        mov.b &0x10F9, &0x0057  ; BCSCTL1 = CALBC1_16MHZ
        mov.b &0x10F8, &0x0056  ; DCOCTL = CALDCO_16MHZ
        mov.b #0x04, &0x0022    ; P1DIR: P1.2
        mov.b #0x04, &0x0026    ; P1SEL
        mov #999, &0x0172       ; TA0CCR0
        mov #249, &0x0174       ; TA0CCR1, high up to it
        mov #0x00E0, &0x0164    ; TA0CCTL1: reset/set
        mov #0x0210, &0x0160    ; TA0CTL: SMCLK, up
        bis #0x10, sr           ; LPM0
    "
);

const IDLE: &[u8] = msp430_asm!(
    "
        mov #0x5A80, &0x0120    ; WDTCTL: hold
        clr.b &0x0056           ; DCOCTL
        mov.b &0x10F9, &0x0057  ; BCSCTL1 = CALBC1_16MHZ
        mov.b &0x10F8, &0x0056  ; DCOCTL = CALDCO_16MHZ
        mov #0x0220, &0x0160    ; TA0CTL: SMCLK, continuous
        bis #0x10, sr           ; LPM0
    "
);
