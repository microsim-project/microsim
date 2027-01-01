//! Tests of SAI1 over Stop mode.

use super::*;
use crate::rcc::u5::kernels::tests::hsi16_start;
use crate::sai::{MCKEN, reg as sai};

/// RM0456 rev 7 table 6.
const SAI1: u32 = 0x4001_5400;

/// A bench with SAI1 on the HSI16, block A idle.
fn sai_bench() -> Bench {
    let mut b = bench();
    hsi16_start(&mut b.mcu);
    b.modify(RCC + rcc::CCIPR2, 0, 0b100 << 5).modify(RCC + APB2ENR, 0, 1 << 21);
    b.modify(SAI1 + sai::CR1, 0, 16 << 20);
    b
}

/// An SAI works in Run and Sleep mode only, and keeps its registers in Stop 1
/// (RM0456 rev 7 table 100).
#[test]
fn sai1_has_to_be_idle_in_stop_mode() {
    let mut b = sai_bench();
    let cr1 = b.read(SAI1 + sai::CR1);
    b.stop(1).press();
    assert_eq!(b.read(SAI1 + sai::CR1), cr1);
    let mut b = sai_bench();
    b.modify(SAI1 + sai::CR1, 0, MCKEN).after(Time::from_us(1));
    let what = "Stop mode with a block of an SAI enabled, or while it makes MCLK";
    assert_eq!(b.sleep(1), refusal_of("SAI1", what));
}
