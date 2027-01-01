//! The CH32V003's SPI1, polled.
//!
//! It is on PC5 (SCK), PC6 (MOSI) and PC7 (MISO), and PC4 is the flash's /CS.
//! SCK is HCLK / 4, 6 MHz.

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards::{self, ch32v003_asm};
use crate::memory::Buffer;

const PINS: Pins = Pins { cs: "PC4", clk: "PC5", di: "PC6", r#do: "PC7" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

pub fn polled() -> Run {
    read(boards::ch32v003(POLLED), PINS, BUFFER)
}

const POLLED: &[u8] = ch32v003_asm!(
    "
        li a0, 0x40021000       # RCC
        sw zero, 0x04(a0)       # CFGR0: HCLK is the HSI, 24 MHz
        li a1, 0x1010
        sw a1, 0x18(a0)         # APB2PCENR: SPI1 and port C
        li s0, 0x40011000       # GPIOC
        li a1, 0x10
        sw a1, 0x10(s0)         # BSHR: PC4 high
        li a1, 0x4BB34444
        sw a1, 0(s0)            # CFGLR: PC4 an output, PC5 and PC6 multiplexed
        li s1, 0x40013000       # SPI1
        li a1, 0x034C
        sw a1, 0(s1)            # CTLR1: SSM, SSI, SPE, HCLK / 4, MSTR

        li a1, 0x00100000
        sw a1, 0x10(s0)         # BSHR: PC4 low
        li a0, 0x03             # Read Data, from address 0
        jal exchange
        li a0, 0
        jal exchange
        li a0, 0
        jal exchange
        li a0, 0
        jal exchange

        li a4, 0x20000400
        li a5, 0x20000800
    1:  li a0, 0
        jal exchange
        sb a0, 0(a4)
        addi a4, a4, 1
        bne a4, a5, 1b
        li a1, 0x10
        sw a1, 0x10(s0)         # BSHR: PC4 high
        j .

    exchange:                   # sends a0 and returns what came
        sw a0, 0x0C(s1)         # DATAR
    2:  lw a1, 0x08(s1)         # STATR
        andi a1, a1, 1          # RXNE
        beqz a1, 2b
        lw a0, 0x0C(s1)
        ret
    "
);
