//! The MSP430G2553's ADC10, on P1.0, A0. Its clock is ADC10OSC.

use microsim_asm::msp430_asm;

use super::{Memory, convert};
use crate::benchmark::Run;
use crate::boards;

const MEMORY: Memory = Memory { word: 0x027C, buffer: 0x0280, results: 64 };

pub fn polled() -> Run {
    convert(boards::msp430g2553(POLLED), "P1.0", MEMORY, 256)
}

const POLLED: &[u8] = msp430_asm!(
    "
        mov #0x5A80, &0x0120    ; WDTCTL: hold
        clr.b &0x0056           ; DCOCTL
        mov.b &0x10F9, &0x0057  ; BCSCTL1 = CALBC1_16MHZ
        mov.b &0x10F8, &0x0056  ; DCOCTL = CALDCO_16MHZ
        mov.b #0x01, &0x004A    ; ADC10AE0: A0
        mov #0x0000, &0x01B2    ; ADC10CTL1: A0, ADC10OSC
        mov #0x0810, &0x01B0    ; ADC10CTL0: ADC10SHT for 8 cycles, ADC10ON
        clr.b &0x027C
    1:  tst.b &0x027C
        jz 1b

        mov #16, r14
    2:  mov #0x0280, r13
    3:  bic #0x0004, &0x01B0    ; ADC10IFG
        bis #0x0003, &0x01B0    ; ENC, ADC10SC
    4:  bit #0x0004, &0x01B0
        jz 4b
        mov &0x01B4, 0(r13)     ; ADC10MEM
        incd r13
        cmp #0x0300, r13
        jne 3b
        dec r14
        jnz 2b
        jmp .
    "
);
