//! WWDG tests against the PY32F030 Reference Manual V1.6 ("RM"). What the WWDG
//! shares with the STM32C0's is tested there.

use microsim_stm32::wwdg::{EWI, WDGA, reg};

use crate::py32f030::{Config, Standalone, device};
use crate::testing::{Bench, RCC_APBENR1};

const WWDG: u32 = 0x4000_2C00;
/// RCC_CSR's WWDGRSTF: RM section 8.6.19.
const WWDGRSTF: u32 = 1 << 30;

/// A bench with the WWDG's clock enabled at cycle 100: RM section 8.6.15.
fn bench() -> Bench {
    let mut b = Bench::new(WWDG);
    b.at(100).or(RCC_APBENR1, 1 << 11);
    b
}

/// RM section 23.3.5: tWWDG = tPCLK × 4096 × 2^WDGTB × (T[5:0] + 1). Section
/// 23.4.2: WDGTB is bits 8:7. Section 7.1.3: a reset inside the chip does not
/// show on NRST, so only WWDGRSTF is set.
#[test]
fn the_timeout_is_4096_pclk_cycles_times_the_prescaler_for_each_count() {
    for wdgtb in 0..4 {
        let mut b = bench();
        b.set(reg::CFR, wdgtb << 7 | 0x7F).set(reg::CR, WDGA | 0x42);
        assert_eq!(b.resets_at(100 + (4096 << wdgtb) * 3), WWDGRSTF, "WDGTB {wdgtb}");
    }
}

/// RM section 23.4.2: bits 31:10 of WWDG_CFR are reserved. The STM32C0 has
/// WDGTB in bits 13:11.
#[test]
fn the_stm32s_prescaler_bits_are_reserved() {
    let mut b = bench();
    for bit in 10..14 {
        assert!(b.refused(reg::CFR, 1 << bit | 0x7F).contains("reserved bit of WWDG_CFR"), "{bit}");
    }
}

/// RM section 23.4.2: with EWI "an interrupt occurs whenever the counter
/// reaches the value 0x40". Section 12.1.3: the WWDG's interrupt is number 0.
/// Section 23.4.3: EWIF is "cleared by software by writing '0'".
#[test]
fn the_early_wakeup_interrupt_comes_at_0x40() {
    let mut b = bench();
    b.set(reg::CFR, EWI | 0x7F).set(reg::CR, WDGA | 0x42);
    assert!(!b.at(100 + 2 * 4096 - 1).requests(0));
    assert_eq!(b.at(100 + 2 * 4096).read(reg::SR), 1);
    assert!(b.requests(0));
    assert_eq!(b.set(reg::SR, 0).read(reg::SR), 0);
}

/// RM section 23.4.1: WWDG_CR resets to 0x7F. Puya's LL driver sets the counter
/// with a read and a write, right after RCC has enabled the clock.
#[test]
fn the_counter_can_be_read_before_it_is_written() {
    let mut b = bench();
    assert_eq!(b.read(reg::CR), 0x7F);
    assert_eq!(b.at(100 + 4096).read(reg::CR), 0x7E);
}

/// RM sections 23.3.2 and 8.6.15 leave open what a hardware watchdog counts
/// from.
#[test]
fn a_hardware_window_watchdog_is_refused() {
    let error = Standalone::new(Config::new(device()).option("WWDG_SW", 0)).err().unwrap();
    assert!(error.to_string().contains("option WWDG_SW"), "{error}");
}

/// PY32L090 Reference Manual (Chinese) V0.2 sections 10.1.3, 26.3.5 and 26.4:
/// the same watchdog, whose interrupt is number 0.
#[test]
fn the_py32l090s_is_the_same() {
    for wdgtb in 0..4 {
        let mut b = Bench::with(Config::new(crate::py32l090::device()), WWDG);
        b.at(100).or(RCC_APBENR1, 1 << 11);
        b.set(reg::CFR, EWI | wdgtb << 7 | 0x7F).set(reg::CR, WDGA | 0x42);
        let step = 4096 << wdgtb;
        assert!(!b.at(100 + 2 * step - 1).requests(0), "WDGTB {wdgtb}");
        assert!(b.at(100 + 2 * step).requests(0), "WDGTB {wdgtb}");
        assert_eq!(b.resets_at(100 + 3 * step), WWDGRSTF, "WDGTB {wdgtb}");
    }
}
