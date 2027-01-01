//! The power and the clocks of the memories. TRM 1.4 section 16.3.1.1.

use crate::chip::{Bus, assert_refuses, idle};

const APB_CTRL: u32 = 0x6002_6000;
const FRONT_END_MEM_PD: u32 = APB_CTRL + 0x9C;
const CLKGATE_FORCE_ON: u32 = APB_CTRL + 0xA4;
const MEM_POWER_DOWN: u32 = APB_CTRL + 0xA8;
const MEM_POWER_UP: u32 = APB_CTRL + 0xAC;

/// Registers 16.21 and 16.23. ESP-IDF and esp-hal clear all three.
#[test]
fn the_bits_that_keep_the_memories_on_can_be_cleared() {
    let mut mcu = idle();
    for (register, reset) in
        [(FRONT_END_MEM_PD, 0x15), (CLKGATE_FORCE_ON, 0x3F), (MEM_POWER_UP, 0x3F)]
    {
        assert_eq!(mcu.get(register), reset);
        mcu.set(register, 0);
        assert_eq!(mcu.get(register), 0);
    }
}

/// Register 16.22: "send the internal SRAM into retention state".
#[test]
fn memory_in_the_retention_state_is_a_fault() {
    let mut mcu = idle();
    mcu.set(MEM_POWER_DOWN, 0);
    for bit in 0..6 {
        assert_refuses(mcu.try_set(MEM_POWER_DOWN, 1 << bit), "memory in the retention state");
    }
}

/// The manual does not have it. esp-hal writes 0, and the clock of the CPU is
/// then still that of SYSTEM_SYSCLK_CONF_REG.
#[test]
fn the_divider_that_is_in_no_manual_can_only_be_off() {
    let mut mcu = idle();
    assert_eq!(mcu.get(APB_CTRL), 1);
    mcu.set(APB_CTRL, 0);
    assert_refuses(mcu.try_set(APB_CTRL, 2), "a divider in APB_CTRL's SYSCLK_CONF");
}

/// The manual does not have them, or only with the permission control.
#[test]
fn the_other_registers_of_apb_ctrl_are_a_fault() {
    assert_refuses(idle().try_get(APB_CTRL + 0x04), "TICK_CONF");
    assert_refuses(idle().try_set(APB_CTRL + 0x20, 1), "EXT_MEM_PMS_LOCK");
}

/// Only ESP-IDF has their bits, such as `SYSTEM_WIFI_CLK_RNG_EN`, and sets and
/// clears them as it starts.
#[test]
fn the_clocks_and_resets_of_the_radio_keep_what_is_written() {
    let mut mcu = idle();
    for register in [APB_CTRL + 0x14, APB_CTRL + 0x18] {
        mcu.set(register, 0x1234_5678);
        assert_eq!(mcu.get(register), 0x1234_5678);
    }
}

#[test]
fn the_random_number_generator_needs_its_clock() {
    const WIFI_CLK_EN: u32 = APB_CTRL + 0x14;
    let mut mcu = idle();
    let enables = mcu.get(WIFI_CLK_EN);
    assert_eq!(enables >> 15 & 1, 1);
    mcu.set(WIFI_CLK_EN, enables & !(1 << 15));
    let what = "the random number generator without its clock";
    assert_refuses(mcu.try_get(APB_CTRL + 0xB0), what);
}
