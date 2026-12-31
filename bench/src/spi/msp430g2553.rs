//! The MSP430G2553's USCI_B0 as an SPI master, polled.
//!
//! It is on P1.5 (CLK), P1.6 (SOMI) and P1.7 (SIMO), and P1.4 is the flash's
//! /CS. The clock is SMCLK / 4, 4 MHz.

use microsim_asm::msp430_asm;

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards;
use crate::memory::Buffer;

const PINS: Pins = Pins { cs: "P1.4", clk: "P1.5", di: "P1.7", r#do: "P1.6" };
/// Filled four times, as the chip has 512 bytes of RAM.
const BUFFER: Buffer = Buffer { address: 0x0200, size: 256 };

pub fn polled() -> Run {
    read(boards::msp430g2553(POLLED), PINS, BUFFER)
}

const POLLED: &[u8] = msp430_asm!(
    "
        mov #0x0400, sp
        mov #0x5A80, &0x0120    ; WDTCTL: hold
        clr.b &0x0056           ; DCOCTL
        mov.b &0x10F9, &0x0057  ; BCSCTL1 = CALBC1_16MHZ
        mov.b &0x10F8, &0x0056  ; DCOCTL = CALDCO_16MHZ
        mov.b #0x10, &0x0021    ; P1OUT: P1.4 high
        mov.b #0x10, &0x0022    ; P1DIR
        mov.b #0xE0, &0x0026    ; P1SEL: P1.5 to P1.7
        mov.b #0xE0, &0x0041    ; P1SEL2
        mov.b #0x81, &0x0069    ; UCB0CTL1: SMCLK, UCSWRST
        mov.b #0xA9, &0x0068    ; UCB0CTL0: UCCKPH, UCMSB, UCMST, UCSYNC
        mov.b #4, &0x006A       ; UCB0BR0
        clr.b &0x006B           ; UCB0BR1
        mov.b #0x80, &0x0069    ; UCB0CTL1: out of reset

        clr.b &0x0021           ; P1.4 low
        mov.b #0x03, r12        ; Read Data, from address 0
        call #exchange
        clr.b r12
        call #exchange
        clr.b r12
        call #exchange
        clr.b r12
        call #exchange

        mov #4, r14
    1:  mov #0x0200, r13
    2:  clr.b r12
        call #exchange
        mov.b r12, 0(r13)
        inc r13
        cmp #0x0300, r13
        jne 2b
        dec r14
        jnz 1b
        mov.b #0x10, &0x0021    ; P1.4 high
        jmp .

    exchange:                   ; sends r12 and returns what came
        mov.b r12, &0x006F      ; UCB0TXBUF
    3:  bit.b #0x04, &0x0003    ; IFG2: UCB0RXIFG
        jz 3b
        mov.b &0x006E, r12      ; UCB0RXBUF
        ret
    "
);
