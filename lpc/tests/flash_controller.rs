//! The flash controller, against the user manual, UM11126 rev 2.8 chapter 5.

use microsim_asm::thumb_asm;
use microsim_core::sim::Time;

use crate::bench::Bench;

const FMCCR: u32 = 0x4000_0400;
const FLASH: u32 = 0x4003_4000;
const CMD: u32 = FLASH;
const DATAW0: u32 = FLASH + 0x80;
const INT_CLR_ENABLE: u32 = FLASH + 0xFD8;
const INT_SET_ENABLE: u32 = FLASH + 0xFDC;
const INT_STATUS: u32 = FLASH + 0xFE0;
const INT_ENABLE: u32 = FLASH + 0xFE4;
const INT_CLR_STATUS: u32 = FLASH + 0xFE8;
const INT_SET_STATUS: u32 = FLASH + 0xFEC;
const DONE: u32 = 1 << 2;

/// Section 5.6.2: "When any command completes execution, it sets the DONE bit",
/// and table 171: CMD_SET_READ_MODE is 2, with the wait states in DATAW0.
#[test]
fn setting_the_read_mode_sets_done() {
    let mut b = Bench::new();
    // CMD_INIT is "automatically triggered when exiting from Reset".
    assert_eq!(b.read(INT_STATUS), DONE);
    b.write(INT_CLR_STATUS, 0x1F);
    assert_eq!(b.read(INT_STATUS), 0);
    b.write(DATAW0, 8);
    b.write(CMD, 2);
    assert_eq!((b.read(INT_STATUS), b.read(DATAW0)), (DONE, 8));
}

/// Table 171: the commands that erase, program and check have no model. Section
/// 5.6.1.1: prefetching should be off for a command.
#[test]
fn another_command_or_one_while_prefetching_is_a_fault() {
    for command in [0, 1, 3, 4, 5, 6, 7, 8, 10, 12, 13, 14] {
        let fault = Bench::new().refusal(CMD, command);
        assert!(fault.contains("other than CMD_SET_READ_MODE"), "{command}: {fault}");
    }
    let mut b = Bench::new();
    b.write(FMCCR, 0x3A);
    let fault = b.refusal(CMD, 2);
    assert!(fault.contains("PREFEN"), "{fault}");
}

/// Tables 164 to 169: the interrupts and their enables are set and cleared by
/// registers of their own.
#[test]
fn flags_and_enables_are_set_and_cleared_by_ones() {
    let mut b = Bench::new();
    b.write(INT_CLR_STATUS, 0xF);
    for (set, clear, register) in
        [(INT_SET_STATUS, INT_CLR_STATUS, INT_STATUS), (INT_SET_ENABLE, INT_CLR_ENABLE, INT_ENABLE)]
    {
        assert_eq!(b.read(register), 0);
        b.write(set, 0b0101);
        b.write(set, 0b1000);
        assert_eq!(b.read(register), 0b1101);
        b.write(clear, 0b0100);
        assert_eq!(b.read(register), 0b1001);
        Bench::new().refusal(set, 1 << 4);
    }
}

/// Section 5.6.1.3.1: "The interrupt line output is asserted when the bit-wise
/// AND of INT_STATUS and INT_ENABLE is nonzero." It is number 0 (table 8). The
/// handler counts and clears FAIL.
#[test]
fn an_enabled_flag_requests_the_interrupt() {
    let mut b = Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 0x38, 1, 0
            .word handler
            .thumb_func
        main:
            ldr r0, =0xE000E100
            movs r1, #1
            str r1, [r0]
            b .
            .thumb_func
        handler:
            ldr r0, =0x20000000
            ldr r1, [r0]
            adds r1, #1
            str r1, [r0]
            ldr r0, =0x40034FE8
            movs r1, #1
            str r1, [r0]
            dsb
            bx lr
        "
    ));
    let count = |b: &mut Bench| {
        b.wait(Time::from_us(10)).unwrap();
        b.read(0x2000_0000)
    };
    b.write(INT_CLR_STATUS, 0xF);
    b.write(INT_SET_ENABLE, 1);
    assert_eq!(count(&mut b), 0);
    b.write(INT_SET_STATUS, 0b1110);
    assert_eq!(count(&mut b), 0);
    b.write(INT_SET_STATUS, 1);
    assert_eq!(count(&mut b), 1);
    b.write(INT_CLR_ENABLE, 1);
    b.write(INT_SET_STATUS, 1);
    assert_eq!(count(&mut b), 1);
}

/// Table 170.
#[test]
fn the_module_has_an_identification() {
    assert_eq!(Bench::new().read(FLASH + 0xFFC), 0xC40F_0800);
}
