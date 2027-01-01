//! The ATtiny1614's SPI0, polled.
//!
//! It is on PA3 (SCK), PA2 (MISO) and PA1 (MOSI), and PA4 is the flash's /CS.
//! SCK is the CPU's clock / 4, 2.5 MHz.

use microsim_asm::avr_asm;

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards;
use crate::memory::Buffer;

const PINS: Pins = Pins { cs: "PA4", clk: "PA3", di: "PA1", r#do: "PA2" };
const BUFFER: Buffer = Buffer { address: 0x3800, size: 1024 };

pub fn polled() -> Run {
    read(boards::attiny1614(POLLED), PINS, BUFFER)
}

const POLLED: &[u8] = avr_asm!(
    mcu = "attiny1614",
    "
        ldi r16, 0xD8           ; the key for protected registers
        ldi r17, 0x01           ; 20 MHz / 2
        out CPU_CCP, r16
        sts CLKCTRL_MCLKCTRLB, r17
        sbi VPORTA_OUT, 4
        ldi r16, 0x1A           ; PA1, PA3 and PA4
        out VPORTA_DIR, r16
        ldi r16, 0x04           ; SSD
        sts SPI0_CTRLB, r16
        ldi r16, 0x21           ; MASTER, a prescaler of 4 and ENABLE
        sts SPI0_CTRLA, r16

        cbi VPORTA_OUT, 4
        ldi r16, 0x03           ; Read Data, from address 0
        rcall exchange
        ldi r16, 0
        rcall exchange
        ldi r16, 0
        rcall exchange
        ldi r16, 0
        rcall exchange

        ldi r26, 0x00           ; X
        ldi r27, 0x38
    1:  ldi r16, 0
        rcall exchange
        st X+, r16
        cpi r27, 0x3C
        brne 1b
        sbi VPORTA_OUT, 4
    done:
        rjmp done

    exchange:                   ; sends r16 and returns what came
        sts SPI0_DATA, r16
    2:  lds r17, SPI0_INTFLAGS
        sbrs r17, 7             ; IF
        rjmp 2b
        lds r16, SPI0_DATA
        ret
    "
);
