//! DBG tests against the PY32F030 Reference Manual V1.6 ("RM"). What DBG shares
//! with the STM32C0's is tested there.

use microsim_core::peripheral::Reset;
use microsim_stm32::dbg::reg;

use super::*;
use crate::testing::{Bench, RCC_APBENR1};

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
