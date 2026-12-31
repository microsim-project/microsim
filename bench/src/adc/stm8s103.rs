//! The STM8S103's ADC1, on PD2, AIN3. Its clock is fMASTER / 8, 2 MHz.

use microsim_asm::stm8_asm;
use microsim_loader::ihex_parse;
use microsim_stm8::chip::Config;
use microsim_stm8::stm8s103::{Standalone, device};

use super::{Memory, convert};
use crate::benchmark::Run;

const MEMORY: Memory = Memory { word: 0x00FC, buffer: 0x0100, results: 64 };

pub fn polled() -> Run {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&ihex_parse(POLLED).unwrap()).unwrap();
    convert(mcu, "PD2", MEMORY, 256)
}

const POLLED: &str = stm8_asm!(
    "
        int start
    start:
        clr 0x50C6              ; CLK_CKDIVR: 16 MHz
        mov 0x5402, #0x08       ; ADC_CR2: ALIGN, to the right
        mov 0x5400, #0x03       ; ADC_CSR: AIN3
        mov 0x5401, #0x41       ; ADC_CR1: fMASTER / 8, ADON, which powers up
        clr 0x00FC
    go:
        tnz 0x00FC
        jreq go

        ldw y, #1024
        clrw x
    next:
        mov 0x5400, #0x03       ; ADC_CSR: clears EOC
        mov 0x5401, #0x41       ; ADC_CR1: ADON again, which starts
    wait:
        btjf 0x5400, #7, wait   ; EOC
        ld a, 0x5405            ; ADC_DRL, which has to come first
        ld (0x100, x), a
        ld a, 0x5404            ; ADC_DRH
        ld (0x101, x), a
        addw x, #2
        ld a, xl
        and a, #0x7F
        ld xl, a
        decw y
        jrne next
        jra .
    "
);
