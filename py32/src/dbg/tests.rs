//! DBG tests against the PY32F030 Reference Manual V1.6 ("RM"). What DBG shares
//! with the STM32C0's is tested there.

use microsim_core::peripheral::{Reset, Size};
use microsim_stm32::dbg::reg;

use super::*;
use crate::testing::{Bench, RCC_APBENR1};
use crate::{Config, py32f071, py32f071_e, py32f072, py32f072_e};

const DBG: u32 = 0x4001_5800;
/// RCC_APBENR1's DBGEN: RM section 8.6.15.
const DBGEN: u32 = 1 << 27;

fn bench() -> Bench {
    Bench::new(DBG).enable(RCC_APBENR1, DBGEN)
}

/// RM section 28.9.1 gives every bit of DBG_IDCODE as "TBD".
#[test]
fn reading_idcode_is_a_fault() {
    assert!(bench().unreadable(reg::IDCODE).contains("DBG_IDCODE"));
}

/// RM sections 28.9.2 to 28.9.4: DBG_STOP, the freeze bits of the LPTIM, IWDG,
/// WWDG, RTC and TIM3, and those of TIM17, TIM16, TIM14 and TIM1. The others
/// are reserved.
#[test]
fn the_registers_keep_the_bits_of_the_chips_peripherals_and_no_others() {
    let mut b = bench();
    let registers = [
        (reg::CR, 1 << 1),
        (reg::APB_FZ1, 1 << 31 | 1 << 12 | 1 << 11 | 1 << 10 | 1 << 1),
        (reg::APB_FZ2, 1 << 18 | 1 << 17 | 1 << 15 | 1 << 11),
    ];
    for (offset, bits) in registers {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
        assert_eq!(b.set(offset, bits).read(offset), bits, "{offset:#x}");
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
            assert!(b.refused(offset, 1 << bit).contains("reserved"), "{offset:#x} bit {bit}");
        }
    }
}

/// PY32F07X Reference Manual V0.2 section 35.9.3: DBG_CAN_STOP, besides the
/// bits of the PY32F040. The PY32F07X-E's V0.2 has the same.
#[test]
fn the_py32f072_has_the_bit_of_its_can_controller() {
    for (device, takes) in [
        (py32f071::device(), false),
        (py32f072::device(), true),
        (py32f071_e::device(), false),
        (py32f072_e::device(), true),
    ] {
        let mut b = Bench::with(Config::new(device), DBG).enable(RCC_APBENR1 + 4, 1 << 10);
        assert_eq!(b.mcu.write(DBG + reg::APB_FZ1, Size::Word, 1 << 19).is_ok(), takes);
    }
}

/// PY32F040 Reference Manual V0.2 sections 31.9.1 to 31.9.4: no value for
/// DBG_IDCODE, DBG_STOP and DBG_SLEEP, the freeze bits of the LPTIM, the I2C1,
/// the IWDG, the WWDG, the RTC, TIM7, TIM6, TIM3 and TIM2, and those of TIM17
/// to TIM14 and TIM1. Section 8.5.15 has DBG's clock in RCC_APBENR2.
#[test]
fn the_py32f040_has_the_bits_of_its_peripherals() {
    let config = Config::new(crate::py32f040::device());
    let mut b = Bench::with(config, DBG).enable(RCC_APBENR1 + 4, 1 << 10);
    assert!(b.unreadable(reg::IDCODE).contains("DBG_IDCODE"));
    for (offset, bits) in
        [(reg::CR, 0b11), (reg::APB_FZ1, 0x8020_1C33), (reg::APB_FZ2, 0x0007_8800)]
    {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
        assert_eq!(b.set(offset, bits).read(offset), bits, "{offset:#x}");
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
            assert!(b.refused(offset, 1 << bit).contains("reserved"), "{offset:#x} bit {bit}");
        }
    }
}

/// RM section 28.9.2: DBG_CR "is asynchronously reset by a power-on reset (not
/// a system reset)".
#[test]
fn only_a_power_on_reset_clears_dbg_stop() {
    let mut b = bench();
    b.set(reg::CR, DBG_STOP);
    b.mcu.reset(Reset::Software).unwrap();
    assert_eq!(b.or(RCC_APBENR1, DBGEN).read(reg::CR), DBG_STOP);
    b.mcu.reset(Reset::PowerOn).unwrap();
    assert_eq!(b.or(RCC_APBENR1, DBGEN).read(reg::CR), 0);
}

/// PY32F031 Reference Manual V0.6 sections 32.9.1 to 32.9.4: no value for
/// DBG_IDCODE, DBG_STOP and DBG_SLEEP, the freeze bits of the LPTIM, the IWDG,
/// the WWDG, the RTC and TIM2, and those of TIM17, TIM16, TIM14 and TIM1.
/// Section 8.6.15 has DBG's clock in RCC_APBENR1.
#[test]
fn the_py32f031_has_the_bits_of_its_peripherals() {
    let config = Config::new(crate::py32f031::device());
    let mut b = Bench::with(config, DBG).enable(RCC_APBENR1, DBGEN);
    assert!(b.unreadable(reg::IDCODE).contains("DBG_IDCODE"));
    for (offset, bits) in
        [(reg::CR, 0b11), (reg::APB_FZ1, 0x8000_1C01), (reg::APB_FZ2, 0x0006_8800)]
    {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
        assert_eq!(b.set(offset, bits).read(offset), bits, "{offset:#x}");
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
            assert!(b.refused(offset, 1 << bit).contains("reserved"), "{offset:#x} bit {bit}");
        }
    }
}

/// PY32F032 Reference Manual (Chinese) V0.3 sections 32.9.1 to 32.9.4: no value
/// for DBG_IDCODE, DBG_STOP and DBG_SLEEP, the freeze bits of the LPTIM, the
/// I2C, the IWDG, the WWDG, the RTC, TIM3 and TIM1, and those of TIM17, TIM16
/// and TIM14. Section 8.7.15 has DBG's clock in RCC_APBENR1.
#[test]
fn the_py32f032_has_the_bits_of_its_peripherals() {
    let config = Config::new(crate::py32f032::device());
    let mut b = Bench::with(config, DBG).enable(RCC_APBENR1, DBGEN);
    assert!(b.unreadable(reg::IDCODE).contains("DBG_IDCODE"));
    for (offset, bits) in
        [(reg::CR, 0b11), (reg::APB_FZ1, 0x8020_1C03), (reg::APB_FZ2, 0x0006_8000)]
    {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
        assert_eq!(b.set(offset, bits).read(offset), bits, "{offset:#x}");
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
            assert!(b.refused(offset, 1 << bit).contains("reserved"), "{offset:#x} bit {bit}");
        }
    }
}

/// PY32L090 Reference Manual (Chinese) V0.2 sections 35.9.1 to 35.9.4: no value
/// for DBG_IDCODE, DBG_STOP and DBG_SLEEP, the freeze bits of both LPTIMs, both
/// I2Cs, the IWDG, the WWDG, the RTC, TIM7, TIM6, TIM3 and TIM2, and those of
/// the PWM timer, TIM17 to TIM15 and TIM1.
#[test]
fn the_py32l090_has_the_bits_of_its_peripherals() {
    let config = Config::new(crate::py32l090::device());
    let mut b = Bench::with(config, DBG).enable(RCC_APBENR1, DBGEN);
    assert!(b.unreadable(reg::IDCODE).contains("DBG_IDCODE"));
    for (offset, bits) in
        [(reg::CR, 0b11), (reg::APB_FZ1, 0xC060_1C33), (reg::APB_FZ2, 0x000F_0800)]
    {
        assert_eq!(b.set(offset, bits).read(offset), bits, "{offset:#x}");
        for bit in (0..32).filter(|bit| bits >> bit & 1 == 0) {
            assert!(b.refused(offset, 1 << bit).contains("reserved"), "{offset:#x} bit {bit}");
        }
    }
}
