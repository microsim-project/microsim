//! The permission control (PMS). TRM 1.4 chapter 14.

use crate::chip::{Bus, assert_refuses, chip, idle, iram};

const SENSITIVE: u32 = 0x600C_1000;
const USAGE_0: u32 = SENSITIVE + 0x18;
const USAGE_1: u32 = SENSITIVE + 0x1C;
const SRAM0: u32 = 0x4037_C000;

/// Section 14.4.2.1: with PMS_INTERNAL_SRAM_USAGE_CPU_CACHE clear the cache has
/// SRAM 0, and the CPU has no access to it.
#[test]
fn the_cpu_has_sram_0_until_the_cache_gets_it() {
    let mut mcu = idle();
    // Register 14.6.
    assert_eq!(mcu.get(USAGE_1), 0xF);
    mcu.set(SRAM0, 1);
    mcu.set(USAGE_1, 0xE);
    let mut mcu = chip(iram!(
        "
        lui a0, 0x4037C
        lw a1, 0(a0)
        lui a2, 0x600C1
        sw zero, 0x1C(a2)
        nop
        nop
        lw a1, 0(a0)
        j .
        "
    ));
    assert_refuses(mcu.run(100), "an access of the CPU's to SRAM 0 while the cache has it");
}

/// Register 14.5: the lock keeps PMS_INTERNAL_SRAM_USAGE_1_REG as it is, and
/// only a reset clears it.
#[test]
fn the_lock_keeps_the_usage_of_the_sram() {
    let mut mcu = idle();
    mcu.set(USAGE_0, 1);
    mcu.set(USAGE_0, 0);
    mcu.set(USAGE_1, 0);
    assert_eq!((mcu.get(USAGE_0), mcu.get(USAGE_1)), (1, 0xF));
}

#[test]
fn a_change_of_a_permission_is_a_fault() {
    let mut mcu = idle();
    let register = SENSITIVE + 0xD8;
    let reset = mcu.get(register);
    mcu.set(register, reset);
    assert_refuses(mcu.try_set(register, reset ^ 1), "the permission control (PMS)");
}
