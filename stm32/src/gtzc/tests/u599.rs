//! What the GTZCs have more on the STM32U599 and STM32U5A9.

use super::*;
use crate::stm32u599;

/// RM sections 5.6.3, 5.6.4, 5.7.2 and 5.7.3: LTDC and DSI have bits 9 and 10
/// of the second register. GPU2D, GFXMMU_REG, HSPI1_REG and DCACHE2_REG have
/// bits 23 and 25 to 27 of the third.
#[test]
fn the_peripherals_for_graphics_are_securable() {
    for (offset, register, bit, name) in [
        (0x14, 1, 9, "LTDC"),
        (0x14, 1, 10, "DSI"),
        (0x18, 2, 23, "GPU2D"),
        (0x18, 2, 25, "GFXMMU"),
        (0x18, 2, 26, "HSPI1"),
        (0x18, 2, 27, "DCACHE2"),
    ] {
        let mut b = Bench::protected_of(Config::new(stm32u599::device()).option("TZEN", 1));
        b.poke(TZSC1 + offset, 1 << bit);
        assert_eq!(b.peek(TZSC1 + offset), 1 << bit, "{name}");
        let base = stm32u599::device().peripheral(name).unwrap().base;
        assert_eq!(b.try_load(base), Ok(0), "{name}");
        b.assert_event(source(register, bit));
    }
}

/// RM section 5.6.9 and table 31: MPCWM6 has two parts of the HSPI's memory.
#[test]
fn mpcwm6_has_the_memory_of_the_hspi() {
    let mut b = Bench::protected_of(Config::new(stm32u599::device()).option("TZEN", 1));
    for offset in [0x90, 0x98] {
        for (register, value) in [(4, 0x0400_0400), (0, 0x301)] {
            b.poke(TZSC1 + offset + register, value);
            assert_eq!(b.peek(TZSC1 + offset + register), value, "{offset:#x}");
        }
    }
    // The first 128 Kbytes, for Non-secure code alone.
    let mut b = Bench::protected_of(Config::new(stm32u599::device()).option("TZEN", 1));
    b.poke(TZSC1 + 0x94, 1 << 16);
    b.poke(TZSC1 + 0x90, tzsc::SREN);
    for address in [0xA000_0000, 0xA001_FFFC] {
        assert_eq!(b.try_load(address), Ok(0), "{address:#x}");
        b.assert_event(HSPI1_MEMORY);
    }
    // The next word gets to the HSPI, which has no clock.
    assert!(b.try_load(0xA002_0000).is_err());
}
