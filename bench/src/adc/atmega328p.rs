//! The ATmega328P's ADC, on PC0, ADC0, with AVCC as its reference. Its clock is
//! the CPU's / 128, 125 kHz.

use microsim_asm::avr_asm;

use super::{Memory, convert};
use crate::benchmark::Run;
use crate::boards;

const MEMORY: Memory = Memory { word: 0x01FC, buffer: 0x0200, results: 1024 / 2 };

pub fn polled() -> Run {
    convert(boards::atmega328p(POLLED), "PC0", MEMORY, 256)
}

const POLLED: &[u8] = avr_asm!(
    "
        ldi r16, 0x40           ; ADMUX: AVCC, ADC0
        sts 0x7C, r16
        ldi r16, 0x87           ; ADCSRA: ADEN, / 128
        sts 0x7A, r16
        ldi r17, 0
        sts 0x01FC, r17
    1:  lds r17, 0x01FC
        tst r17
        breq 1b

        ldi r16, 0xC7           ; the same with ADSC
        ldi r20, 2
    2:  ldi r26, 0x00           ; X
        ldi r27, 0x02
    3:  sts 0x7A, r16           ; ADCSRA
    4:  lds r17, 0x7A
        sbrc r17, 6             ; ADSC
        rjmp 4b
        lds r17, 0x78           ; ADCL, which has to come first
        st X+, r17
        lds r17, 0x79           ; ADCH
        st X+, r17
        cpi r27, 0x06
        brne 3b
        dec r20
        brne 2b
    5:  rjmp 5b
    "
);
