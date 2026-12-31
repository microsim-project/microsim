//! The MSP430G2553's USCI_B0 as an I2C master, polled.
//!
//! It is on P1.6 (SCL) and P1.7 (SDA). SCL is low and high for 22 periods of
//! SMCLK, 16 MHz, each, 364 kHz, as the EEPROM needs it low for 1.3 µs.

use microsim_asm::msp430_asm;

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards;
use crate::memory::Buffer;

const PINS: Pins = Pins { scl: "P1.6", sda: "P1.7" };
/// Filled four times, as the chip has 512 bytes of RAM.
const BUFFER: Buffer = Buffer { address: 0x0200, size: 256 };

pub fn polled() -> Run {
    read(boards::msp430g2553(POLLED), PINS, BUFFER)
}

const POLLED: &[u8] = msp430_asm!(
    "
        mov #0x5A80, &0x0120    ; WDTCTL: hold
        clr.b &0x0056           ; DCOCTL
        mov.b &0x10F9, &0x0057  ; BCSCTL1 = CALBC1_16MHZ
        mov.b &0x10F8, &0x0056  ; DCOCTL = CALDCO_16MHZ
        mov.b #0xC0, &0x0026    ; P1SEL: P1.6 and P1.7
        mov.b #0xC0, &0x0041    ; P1SEL2
        mov.b #0x81, &0x0069    ; UCB0CTL1: SMCLK, UCSWRST
        mov.b #0x0F, &0x0068    ; UCB0CTL0: UCMST, I2C, UCSYNC
        mov.b #44, &0x006A      ; UCB0BR0
        clr.b &0x006B           ; UCB0BR1
        mov #0x50, &0x011A      ; UCB0I2CSA
        mov.b #0x80, &0x0069    ; UCB0CTL1: out of reset

        bis.b #0x12, &0x0069    ; UCB0CTL1: UCTR, UCTXSTT
    1:  bit.b #0x08, &0x0003    ; IFG2: UCB0TXIFG
        jz 1b
        clr.b &0x006F           ; UCB0TXBUF: address 0
    2:  bit.b #0x08, &0x0003
        jz 2b
        clr.b &0x006F
    3:  bit.b #0x08, &0x0003
        jz 3b
        bic.b #0x10, &0x0069    ; UCB0CTL1: to read
        bis.b #0x02, &0x0069    ; UCTXSTT
    4:  bit.b #0x02, &0x0069
        jnz 4b

        mov #1024, r14
        mov #0x0200, r13
    5:  cmp #1, r14
        jne 6f
        bis.b #0x04, &0x0069    ; the last: UCB0CTL1: UCTXSTP
    6:  bit.b #0x04, &0x0003    ; IFG2: UCB0RXIFG
        jz 6b
        mov.b &0x006E, 0(r13)   ; UCB0RXBUF
        inc r13
        cmp #0x0300, r13
        jne 7f
        mov #0x0200, r13
    7:  dec r14
        jnz 5b
        jmp .
    "
);
