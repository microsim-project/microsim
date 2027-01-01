//! The debug assistant (ASSIST_DEBUG). TRM 1.4 chapter 17.

use crate::chip::{Bus, assert_refuses, chip, idle, iram};

/// "SYSTEM_CLK_EN_ASSIST_DEBUG" and "SYSTEM_RST_EN_ASSIST_DEBUG", which are off
/// and on after a reset (registers 16.1 and 16.2).
#[test]
fn the_monitor_of_the_sp_needs_its_clock_and_no_reset() {
    let what = "while its clock is off or it is held in reset";
    let program = iram!("lui a0, 0x600CE\nlw a1, 0(a0)\nj .");
    for (clock, reset, works) in [(0, 0x80, false), (0x40, 0xC0, false), (0x40, 0x80, true)] {
        let mut mcu = chip(program);
        mcu.set(0x600C_0000, clock);
        mcu.set(0x600C_0004, reset);
        let result = mcu.run(20);
        if works {
            result.unwrap();
        } else {
            assert_refuses(result, what);
        }
    }
}

/// Section 17.3.2, by way of the interrupt matrix, whose source 54 it is (table
/// 8.3-1).
#[test]
fn a_reset_by_the_system_registers_ends_the_monitor_of_the_sp() {
    let mut mcu = chip(iram!(
        "
        lui s0, 0x600CE
        lui s1, 0x600C0
        lui s2, 0x600C2
        li t0, 0x40
        sw t0, 0(s1)
        sw zero, 4(s1)
        li t0, 0x300
        sw t0, 0x38(s0)
        sw t0, 0x08(s0)
        sw t0, 0x00(s0)
        li sp, 0x200
        lw a1, 0xFC(s2)
        sw t0, 4(s1)
        li t0, 0x40
        sw t0, 4(s1)
        sw zero, 4(s1)
        lw a2, 0xFC(s2)
        lw a3, 0x00(s0)
        lw a4, 0x3C(s0)
        j .
        "
    ));
    mcu.run(100).unwrap();
    assert_eq!([11, 12, 13, 14].map(|n| mcu.cpu.x(n)), [1 << (54 - 32), 0, 0, u32::MAX]);
}

/// The monitors of memory regions, and the log of the bus.
#[test]
fn the_rest_of_the_debug_assistant_is_a_fault() {
    for (register, name) in [(0x10, "CORE_0_AREA_DRAM0_0_MIN"), (0x70, "LOG_SETTING")] {
        assert_refuses(idle().try_get(0x600C_E000 + register), name);
    }
}
