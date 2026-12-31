//! The ATmega328P's TWI, polled.
//!
//! It is on PC5 (SCL) and PC4 (SDA). SCL is low and high for 22 cycles of
//! 16 MHz each, 364 kHz, as the EEPROM needs it low for 1.3 µs.

use microsim_asm::avr_asm;

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards;
use crate::memory::Buffer;

const PINS: Pins = Pins { scl: "PC5", sda: "PC4" };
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
        ldi r16, 14
        sts TWBR, r16

        ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
        rcall twi
        ldi r17, 0xA0           ; the EEPROM at 0x50, to write
        rcall send
        ldi r17, 0              ; address 0
        rcall send
        ldi r17, 0
        rcall send
        ldi r16, (1 << TWINT) | (1 << TWSTA) | (1 << TWEN)
        rcall twi
        ldi r17, 0xA1           ; and to read
        rcall send

        ldi r26, 0x00           ; X
        ldi r27, 0x01
        ldi r24, 0xFF           ; 1023 bytes with an ACK
        ldi r25, 0x03
    1:  ldi r16, (1 << TWINT) | (1 << TWEA) | (1 << TWEN)
        rcall twi
        lds r17, TWDR
        st X+, r17
        sbiw r24, 1
        brne 1b
        ldi r16, (1 << TWINT) | (1 << TWEN)
        rcall twi
        lds r17, TWDR
        st X+, r17
        ldi r16, (1 << TWINT) | (1 << TWSTO) | (1 << TWEN)
        sts TWCR, r16
    done:
        rjmp done

    send:                       ; sends r17
        sts TWDR, r17
        ldi r16, (1 << TWINT) | (1 << TWEN)
    twi:                        ; starts what r16 says, and waits for it
        sts TWCR, r16
    2:  lds r16, TWCR
        sbrs r16, TWINT
        rjmp 2b
        ret
    "
);
