//! Interrupts from a peripheral to the CPU, through the interrupt matrix. TRM
//! 1.4 chapter 8 and section 1.5.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_esp::esp32c3::Stop;

use crate::chip::{bench, chip, iram, level};

/// Each falling edge on GPIO9, a board's BOOT button, toggles GPIO8. The GPIO
/// is source 16 (table 8.3-1), mapped to the CPU's interrupt 5 here.
#[test]
fn a_pins_interrupt_toggles_another() {
    let mut mcu = chip(iram!(
        "
        la a0, vectors
        csrw mtvec, a0
        # GPIO8 is an output, and GPIO9 an input with its pull-up.
        lui s0, 0x60004
        lui s1, 0x60009
        li a2, 1 << 12 | 2 << 10
        sw a2, 0x24(s1)
        li a2, 1 << 12 | 2 << 10 | 1 << 9 | 1 << 8
        sw a2, 0x28(s1)
        li s2, 1 << 8
        sw s2, 0x24(s0)
        # A falling edge, for the CPU.
        li a2, 1 << 13 | 2 << 7
        sw a2, 0x74 + 4 * 9(s0)
        # Source 16 is interrupt 5, enabled with priority 1.
        lui s3, 0x600C2
        li a2, 5
        sw a2, 4 * 16(s3)
        li a2, 1 << 5
        sw a2, 0x104(s3)
        li a2, 1
        sw a2, 0x118 + 4 * 4(s3)
        csrsi mstatus, 8
        1:
        wfi
        j 1b
        .balign 256
        vectors:
        .org vectors + 4 * 5
        j handler
        .org vectors + 4 * 32
        handler:
        li a2, 1 << 9
        sw a2, 0x4C(s0)
        lw a3, 0x04(s0)
        xor a3, a3, s2
        sw a3, 0x04(s0)
        mret
        "
    ));
    let button = bench(&mut mcu, "GPIO9");
    mcu.advance_to(Time::from_us(100)).unwrap();
    assert_eq!(level(&mcu, "GPIO8"), Level::Low);
    let mut expected = Level::Low;
    for press in 1..=4 {
        mcu.drive(button, Drive::Low);
        mcu.advance_to(Time::from_us(200 * press)).unwrap();
        mcu.drive(button, Drive::HighZ);
        let stop = mcu.advance_to(Time::from_us(200 * press + 100)).unwrap();
        assert_ne!(stop, Stop::Halted);
        expected = if expected == Level::Low { Level::High } else { Level::Low };
        assert_eq!(level(&mcu, "GPIO8"), expected, "press {press}");
    }
}
