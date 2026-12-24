//! Tests of the WWDG of the STM32U545, on the whole chip: RM0456 rev 7 chapter
//! 62. HCLK is the MSIS of 4 MHz.

use microsim_core::Lines;
use microsim_core::sim::Time;

use super::*;
use crate::rcc::u5::tests::{chip, pass};

/// RM0456 rev 7 table 6.
const WWDG: u32 = 0x4000_2C00;
const RCC: u32 = 0x4602_0C00;
const RCC_CFGR2: u32 = RCC + 0x20;
const RCC_APB1ENR1: u32 = RCC + 0x9C;
const RCC_CSR: u32 = RCC + 0xF4;
const WWDGRSTF: u32 = 1 << 30;

/// Whether the watchdog, with T at 0x7F and `wdgtb`, resets the chip after
/// `timeout`, with PPRE1 at `ppre1`. The reset sets WWDGRSTF: RM0456 rev 7
/// section 11.8.50.
#[track_caller]
fn resets_after(ppre1: u32, wdgtb: u32, timeout: Time) {
    let mut mcu = chip();
    mcu.write(RCC_CFGR2, Size::Word, ppre1 << 4).unwrap();
    // WWDGEN, section 11.8.33. The prescaler runs from here on.
    mcu.write(RCC_APB1ENR1, Size::Word, 1 << 11).unwrap();
    mcu.write(WWDG + reg::CFR, Size::Word, wdgtb << 11 | EWI | COUNTER).unwrap();
    mcu.write(WWDG + reg::CR, Size::Word, WDGA | COUNTER).unwrap();
    let margin = Time::from_us(5);
    pass(&mut mcu, timeout - margin);
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & WWDGRSTF, 0);
    assert_eq!(mcu.read(WWDG + reg::SR, Size::Word), Ok(EWIF));
    // RM0456 rev 7 table 186: position 0.
    assert_eq!(*mcu.chip.io.interrupts(mcu.cycles()), Lines::line(0));
    pass(&mut mcu, margin * 2);
    assert_eq!(mcu.read(RCC_CSR, Size::Word).unwrap() & WWDGRSTF, WWDGRSTF);
}

/// RM0456 rev 7 section 62.4.5: tPCLK × 4096 × 2^WDGTB × (T[5:0] + 1), 64 steps
/// of 1.024 ms at 4 MHz.
#[test]
fn the_wwdg_of_the_u545_counts_pclk1() {
    resets_after(0, 0, Time::from_us(65_536));
    resets_after(0b100, 0, Time::from_us(2 * 65_536));
}

/// RM0456 rev 7 section 62.6.2: WDGTB is in bits 13:11, and 111 divides by 128.
#[test]
fn the_wwdg_of_the_u545_has_three_bits_of_wdgtb() {
    resets_after(0, 0b111, Time::from_us(128 * 65_536));
}
