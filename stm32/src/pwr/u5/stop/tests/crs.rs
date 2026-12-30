//! Tests of the CRS in Stop mode: RM0456 rev 7 table 124.

use super::*;
use crate::crs::{CEN, SWSYNC, reg};

const CRS: u32 = 0x4000_6000;

/// "CRS registers are frozen. The CRS stops operating until the Stop mode is
/// exited and the HSI48 oscillator is restarted."
#[test]
fn the_crs_stands_still_in_stop_mode_and_until_the_hsi48_runs() {
    for lpms in 0..3 {
        let mut b = bench();
        b.modify(RCC + APB1ENR1, 0, 1 << 24).modify(RCC + rcc::CR, 0, HSI48ON);
        b.after(Time::from_us(10)).set(CRS + reg::CR, 70 << 8 | CEN);
        b.stop(lpms).after(Time::from_ms(5)).press();
        assert_eq!(b.read(CRS + reg::ISR), 0, "Stop {lpms}");
        assert_eq!(b.read(CRS + reg::CR), 70 << 8 | CEN);
        b.modify(RCC + rcc::CR, 0, HSI48ON).after(Time::from_us(5));
        b.set(CRS + reg::CR, 70 << 8 | CEN | SWSYNC);
        let passed = 48_000 - (b.read(CRS + reg::ISR) >> 16);
        assert!(passed < 1_000, "{passed} cycles in Stop {lpms}");
    }
}
