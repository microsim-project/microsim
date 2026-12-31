//! The STM8S103's I2C, polled.
//!
//! It is on PB4 (SCL) and PB5 (SDA). SCL is low for 28 and high for 14 cycles
//! of fMASTER, 16 MHz.

use microsim_asm::stm8_asm;
use microsim_loader::ihex_parse;
use microsim_stm8::chip::Config;
use microsim_stm8::stm8s103::{Standalone, device};

use super::{Pins, read};
use crate::benchmark::Run;
use crate::memory::Buffer;

const PINS: Pins = Pins { scl: "PB4", sda: "PB5" };
/// Filled four times, as the chip has 1 KiB of RAM.
const BUFFER: Buffer = Buffer { address: 0x0100, size: 256 };

pub fn polled() -> Run {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&ihex_parse(POLLED).unwrap()).unwrap();
    read(mcu, PINS, BUFFER)
}

const POLLED: &str = stm8_asm!(
    "
        int start
    start:
        clr 0x50C6              ; CLK_CKDIVR: 16 MHz
        mov 0x5212, #16         ; I2C_FREQR
        mov 0x521B, #14         ; I2C_CCRL
        mov 0x521C, #0x80       ; I2C_CCRH: FS
        mov 0x521D, #5          ; I2C_TRISER: 300 ns
        mov 0x5210, #0x01       ; I2C_CR1: PE

        ld a, #0xA0             ; the EEPROM at 0x50, to write
        call address
        clr 0x5216              ; I2C_DR: address 0
    first:
        btjf 0x5217, #7, first  ; I2C_SR1: TXE
        clr 0x5216
    second:
        btjf 0x5217, #2, second ; I2C_SR1: BTF
        ld a, #0xA1             ; and to read
        call address

        ldw y, #1024
        clrw x
    next:
        cpw y, #1
        jrne wait
        mov 0x5211, #0x02       ; the last: I2C_CR2: STOP, without ACK
    wait:
        btjf 0x5217, #6, wait   ; I2C_SR1: RXNE
        ld a, 0x5216
        ld (0x100, x), a
        incw x
        cpw x, #0x100
        jrne on
        clrw x
    on:
        decw y
        jrne next
        jra .

    address:                    ; START, and then a
        mov 0x5211, #0x05       ; I2C_CR2: ACK, START
    started:
        btjf 0x5217, #0, started ; I2C_SR1: SB
        ld 0x5216, a
    sent:
        btjf 0x5217, #1, sent   ; I2C_SR1: ADDR
        ld a, 0x5219            ; I2C_SR3, which clears it
        ret
    "
);
