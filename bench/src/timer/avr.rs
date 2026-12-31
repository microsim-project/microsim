//! The timers of the AVR: timer 0, with 8 bits, timer 1, with 16, and timer 4
//! of the ATmega32U4, with 10. Each counts the CPU's clock of 16 MHz.

use microsim_asm::avr_asm;
use microsim_core::peripheral::Size;

use super::{idle, pwm};
use crate::benchmark::Run;
use crate::boards;

/// OC0A, on PD6. The period is all of the 8 bits.
pub fn timer0_pwm() -> Run {
    pwm(boards::atmega328p(TIMER0_PWM), "PD6", 16_000_000, 256)
}

/// OC1A, on PB1.
pub fn timer1_pwm() -> Run {
    pwm(boards::atmega328p(TIMER1_PWM), "PB1", 16_000_000, 1000)
}

pub fn timer1_idle() -> Run {
    // TCNT1, whose low byte latches the high one.
    idle(boards::atmega328p(TIMER1_IDLE), |mcu| {
        let [low, high] = [0x84, 0x85].map(|address| mcu.read(address, Size::Byte).unwrap());
        high << 8 | low
    })
}

/// OC4A, on PC7.
pub fn timer4_pwm() -> Run {
    pwm(boards::atmega32u4(TIMER4_PWM), "PC7", 16_000_000, 200)
}

const TIMER0_PWM: &[u8] = avr_asm!(
    "
        ldi r16, 0x40           ; PD6
        out DDRD, r16
        ldi r16, 63
        out OCR0A, r16
        ldi r16, 0x83           ; COM0A1, fast PWM
        out TCCR0A, r16
        ldi r16, 0x01           ; the CPU's clock
        out TCCR0B, r16
        out SMCR, r16           ; SE, idle
    1:  sleep
        rjmp 1b
    "
);

const TIMER1_PWM: &[u8] = avr_asm!(
    "
        ldi r16, 0x02           ; PB1
        out DDRB, r16
        ldi r16, 0x82           ; TCCR1A: COM1A1, fast PWM up to ICR1
        sts 0x80, r16
        ldi r16, 0x18           ; TCCR1B: stopped
        sts 0x81, r16
        ldi r16, 0x03           ; ICR1 = 999, the high byte first
        sts 0x87, r16
        ldi r16, 0xE7
        sts 0x86, r16
        ldi r16, 0x00           ; OCR1A = 249
        sts 0x89, r16
        ldi r16, 0xF9
        sts 0x88, r16
        ldi r16, 0x19           ; TCCR1B: the CPU's clock
        sts 0x81, r16
        ldi r16, 0x01           ; SE, idle
        out SMCR, r16
    1:  sleep
        rjmp 1b
    "
);

const TIMER1_IDLE: &[u8] = avr_asm!(
    "
        ldi r16, 0x01           ; TCCR1B: the CPU's clock
        sts 0x81, r16
        out SMCR, r16           ; SE, idle
    1:  sleep
        rjmp 1b
    "
);

const TIMER4_PWM: &[u8] = avr_asm!(
    mcu = "atmega32u4",
    "
        ldi r16, 0x80           ; PC7
        out DDRC, r16
        ldi r16, 199
        sts 0xD1, r16           ; OCR4C
        ldi r16, 49
        sts 0xCF, r16           ; OCR4A
        ldi r16, 0x82           ; TCCR4A: COM4A1, PWM4A
        sts 0xC0, r16
        ldi r16, 0x01           ; TCCR4B: the CPU's clock
        sts 0xC1, r16
        out SMCR, r16           ; SE, idle
    1:  sleep
        rjmp 1b
    "
);
