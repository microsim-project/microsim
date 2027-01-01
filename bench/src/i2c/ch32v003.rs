//! The CH32V003's I2C1, polled.
//!
//! It is on PC2 (SCL) and PC1 (SDA). SCL is low for 40 and high for 20 cycles
//! of HCLK, 24 MHz.

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards::{self, ch32v003_asm};
use crate::memory::Buffer;

const PINS: Pins = Pins { scl: "PC2", sda: "PC1" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

pub fn polled() -> Run {
    read(boards::ch32v003(POLLED), PINS, BUFFER)
}

const POLLED: &[u8] = ch32v003_asm!(
    "
        li a0, 0x40021000       # RCC
        sw zero, 0x04(a0)       # CFGR0: HCLK is the HSI, 24 MHz
        li a1, 0x10
        sw a1, 0x18(a0)         # APB2PCENR: port C
        li a1, 0x00200000
        sw a1, 0x1C(a0)         # APB1PCENR: I2C1
        li a0, 0x40011000       # GPIOC
        li a1, 0x44444DD4
        sw a1, 0(a0)            # CFGLR: PC1 and PC2 multiplexed, open-drain
        li s0, 0x40005400       # I2C1
        li a1, 24
        sw a1, 0x04(s0)         # CTLR2: FREQ
        li a1, 0x8014
        sw a1, 0x1C(s0)         # CKCFGR: F/S, CCR = 20
        li a1, 0x0001
        sw a1, 0(s0)            # CTLR1: PE

        li a0, 0xA0             # the EEPROM at 0x50, to write
        jal address
        sw zero, 0x10(s0)       # DATAR: address 0
        li a0, 0x80             # TXE
        jal wait
        sw zero, 0x10(s0)
        li a0, 0x04             # BTF
        jal wait
        li a0, 0xA1             # and to read
        jal address

        li a4, 0x20000400
        li a5, 0x20000800
    1:  addi a1, a4, 1
        bne a1, a5, 2f
        li a1, 0x0201           # the last: CTLR1: STOP, PE, without ACK
        sw a1, 0(s0)
    2:  li a0, 0x40             # RXNE
        jal wait
        lw a1, 0x10(s0)
        sb a1, 0(a4)
        addi a4, a4, 1
        bne a4, a5, 1b
        j .

    address:                    # START, and then a0
        mv t0, ra
        mv t1, a0
        li a1, 0x0501
        sw a1, 0(s0)            # CTLR1: ACK, START, PE
        li a0, 0x01             # SB
        jal wait
        sw t1, 0x10(s0)
        li a0, 0x02             # ADDR
        jal wait
        lw a1, 0x18(s0)         # STAR2, which clears it
        jr t0

    wait:                       # until one of the bits a0 is set in STAR1
        lw a1, 0x14(s0)
        and a1, a1, a0
        beqz a1, wait
        ret
    "
);
