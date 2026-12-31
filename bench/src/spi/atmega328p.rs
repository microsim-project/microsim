//! The ATmega328P's SPI, polled.
//!
//! It is on PB5 (SCK), PB4 (MISO) and PB3 (MOSI), and PB2 is the flash's /CS.
//! SCK is the CPU's clock / 4, 4 MHz.

use microsim_asm::avr_asm;

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards;
use crate::memory::Buffer;

const PINS: Pins = Pins { cs: "PB2", clk: "PB5", di: "PB3", r#do: "PB4" };
const BUFFER: Buffer = Buffer { address: 0x0100, size: 1024 };

pub fn polled() -> Run {
    read(boards::atmega328p(POLLED), PINS, BUFFER)
}

const POLLED: &[u8] = avr_asm!(
    "
        ldi r16, 0x08           ; the stack is at the end of the RAM
        out SPH, r16
        ldi r16, 0xFF
        out SPL, r16
        sbi PORTB, 2
        ldi r16, 0x2C           ; PB2, PB3 and PB5
        out DDRB, r16
        ldi r16, 0x50           ; SPE and MSTR
        out SPCR, r16

        cbi PORTB, 2
        ldi r16, 0x03           ; Read Data, from address 0
        rcall exchange
        ldi r16, 0
        rcall exchange
        ldi r16, 0
        rcall exchange
        ldi r16, 0
        rcall exchange

        ldi r26, 0x00           ; X
        ldi r27, 0x01
    1:  ldi r16, 0
        rcall exchange
        st X+, r16
        cpi r27, 0x05
        brne 1b
        sbi PORTB, 2
    done:
        rjmp done

    exchange:                   ; sends r16 and returns what came
        out SPDR, r16
    2:  in r17, SPSR
        sbrs r17, SPIF
        rjmp 2b
        in r16, SPDR
        ret
    "
);
