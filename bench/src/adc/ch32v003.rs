//! The CH32V003's ADC, on PD2, channel 3. Its clock is HCLK / 2, 12 MHz.

use super::{Memory, convert};
use crate::benchmark::Run;
use crate::boards::{self, ch32v003_asm};

const MEMORY: Memory = Memory { word: 0x2000_03FC, buffer: 0x2000_0400, results: 512 };

pub fn polled() -> Run {
    convert(boards::ch32v003(POLLED), "PD2", MEMORY, 256)
}

const POLLED: &[u8] = ch32v003_asm!(
    "
        li a0, 0x40021000       # RCC
        sw zero, 0x04(a0)       # CFGR0: HCLK is the HSI, 24 MHz
        li a1, 0x0220
        sw a1, 0x18(a0)         # APB2PCENR: ADC1 and port D
        li a0, 0x40011400       # GPIOD
        li a1, 0x44444044
        sw a1, 0(a0)            # CFGLR: PD2 analog
        li s0, 0x40012400       # ADC1
        li a1, 3
        sw a1, 0x34(s0)         # RSQR3: channel 3
        li a1, 0x000E0001
        sw a1, 0x08(s0)         # CTLR2: EXTSEL for SWSTART, ADON
        li a2, 0x20000400
        sw zero, -4(a2)
    1:  lw a1, -4(a2)           # takes longer than tSTAB
        beqz a1, 1b

        li a4, 1024
        li a5, 0x20000800
        li a3, 0x004E0001       # SWSTART too
        mv a1, a2
    2:  sw a3, 0x08(s0)
    3:  lw a0, 0(s0)            # STATR
        andi a0, a0, 2          # EOC
        beqz a0, 3b
        lw a0, 0x4C(s0)         # RDATAR, which clears it
        sh a0, 0(a1)
        addi a1, a1, 2
        bne a1, a5, 4f
        mv a1, a2
    4:  addi a4, a4, -1
        bnez a4, 2b
        j .
    "
);
