//! The STM8S103's SPI, polled.
//!
//! It is on PC5 (SCK), PC6 (MOSI) and PC7 (MISO), and PC4 is the flash's /CS.
//! SCK is fMASTER / 4, 4 MHz.

use microsim_asm::stm8_asm;
use microsim_loader::ihex_parse;
use microsim_stm8::chip::Config;
use microsim_stm8::stm8s103::{Standalone, device};

use super::{Pins, read};
use crate::benchmark::Run;
use crate::memory::Buffer;

const PINS: Pins = Pins { cs: "PC4", clk: "PC5", di: "PC6", r#do: "PC7" };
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
        mov 0x500A, #0x10       ; PC_ODR: PC4 high
        mov 0x500C, #0x10       ; PC_DDR: an output
        mov 0x500D, #0x70       ; PC_CR1: PC4 to PC6 push-pull
        mov 0x5201, #0x03       ; SPI_CR2: SSM, SSI
        mov 0x5200, #0x4C       ; SPI_CR1: SPE, fMASTER / 4, MSTR

        clr 0x500A              ; PC4 low
        ld a, #0x03             ; Read Data, from address 0
        call exchange
        clr a
        call exchange
        clr a
        call exchange
        clr a
        call exchange

        ldw y, #4
    again:
        clrw x
    next:
        clr a
        call exchange
        ld (0x100, x), a
        incw x
        cpw x, #0x100
        jrne next
        decw y
        jrne again
        mov 0x500A, #0x10       ; PC4 high
        jra .

    exchange:                   ; sends a and returns what came
        ld 0x5204, a            ; SPI_DR
    wait:
        btjf 0x5203, #0, wait   ; SPI_SR: RXNE
        ld a, 0x5204
        ret
    "
);
