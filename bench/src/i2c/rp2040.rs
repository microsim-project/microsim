//! The RP2040's I2C0, polled.
//!
//! It is on GPIO1 (SCL) and GPIO0 (SDA). clk_sys is the ROSC at 6.5 MHz, of
//! which SCL is low for 10 and high for 15 periods, 260 kHz.

use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_rp::rp2040::{Config, Standalone, device};

use super::{Pins, read};
use crate::benchmark::Run;
use crate::memory::Buffer;
use crate::rp2040::rom;

const PINS: Pins = Pins { scl: "GPIO1", sda: "GPIO0" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

pub fn polled() -> Run {
    let config = Config::new(device(), &rom(POLLED)).params(Param::Typical);
    read(Standalone::new(config).unwrap(), PINS, BUFFER)
}

const POLLED: &[u8] = thumb_asm!(
    "
        ldr r0, =0x4000F000     @ RESETS, clearing
        ldr r1, =0x128          @ I2C0, IO_BANK0 and PADS_BANK0
        str r1, [r0]
        ldr r0, =0x4001C000     @ PADS_BANK0
        movs r1, #0x5A          @ the pull-up in place of the pull-down
        str r1, [r0, #0x04]     @ GPIO0
        str r1, [r0, #0x08]     @ GPIO1
        ldr r3, =0x40044000     @ I2C0
        movs r1, #0x65
        str r1, [r3, #0x00]     @ IC_CON: a master, fast, with restarts
        movs r1, #0x50
        str r1, [r3, #0x04]     @ IC_TAR
        movs r1, #7
        str r1, [r3, #0x1C]     @ IC_FS_SCL_HCNT
        movs r1, #9
        str r1, [r3, #0x20]     @ IC_FS_SCL_LCNT
        ldr r0, =0x400440A0
        movs r1, #1
        str r1, [r0]            @ IC_FS_SPKLEN
        ldr r0, =0x40014000     @ IO_BANK0
        movs r2, #3             @ an I2C
        str r2, [r0, #0x04]     @ GPIO0_CTRL
        str r2, [r0, #0x0C]     @ GPIO1_CTRL
        str r1, [r3, #0x6C]     @ IC_ENABLE

        movs r1, #0             @ address 0
        str r1, [r3, #0x10]     @ IC_DATA_CMD
        str r1, [r3, #0x10]
        ldr r5, =0x20000400
        ldr r6, =0x200007FF
        ldr r4, =0x500          @ RESTART and a read
        movs r2, #0x08          @ RFNE
    1:  str r4, [r3, #0x10]
    2:  ldr r0, [r3, #0x70]     @ IC_STATUS
        tst r0, r2
        beq 2b
        ldr r0, [r3, #0x10]
        strb r0, [r5]
        adds r5, r5, #1
        ldr r4, =0x100          @ a read
        cmp r5, r6
        blo 1b
        ldr r4, =0x300          @ STOP and a read
        beq 1b
        b .
    "
);
