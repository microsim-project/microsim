//! Tests of the LPUART's clock against the PY32F032 Reference Manual (Chinese)
//! V0.3 section 8.7.17, on a whole PY32F032.

use microsim_core::peripheral::Size;

use crate::py32f032::{Config, device};
use crate::testing::{Bench, LSE_PADS, RCC_APBENR1, RCC_CCIPR, RCC_CSR, crystal_add};

const RCC_BDCR: u32 = 0x5C;
const CSR: u32 = 0x60;
const CCIPR: u32 = 0x54;
const APBENR1: u32 = 0x3C;
const RCC: u32 = 0x4002_1000;
const LPUART1EN: u32 = 1 << 20;
const LPUART1_BRR: u32 = 0x4000_800C;

fn bench() -> Bench {
    let mut b = Bench::with(Config::new(device()), RCC);
    let ends = LSE_PADS.map(|pad| b.mcu.pad(pad).unwrap());
    crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 32_768, None);
    b
}

/// LPUART1SEL has a value for each of four clocks.
#[test]
fn lpuart1sel_reads_back() {
    let mut b = bench();
    for value in 0..4 {
        b.set(CCIPR, value << 11);
        assert_eq!(b.read(CCIPR), value << 11);
    }
}

/// "Before the clock source is switched, the clock enable has to be cleared."
#[test]
fn lpuart1sel_changes_only_with_lpuart1en_clear() {
    let mut b = bench();
    b.set(APBENR1, LPUART1EN);
    assert!(b.refused(CCIPR, 0b01 << 11).contains("LPUART1SEL"));
    b.set(APBENR1, 0).set(CCIPR, 0b01 << 11);
}

/// The LPUART gets no clock from an oscillator that does not run.
#[test]
fn lpuart1en_needs_the_selected_clock() {
    for (select, oscillator) in [(0b10 << 11, CSR), (0b11 << 11, RCC_BDCR)] {
        let mut b = bench();
        b.set(CCIPR, select);
        assert!(b.refused(APBENR1, LPUART1EN).contains("off or not ready"));
        b.mcu.write(0x4000_7000, Size::Word, 0).unwrap_err();
        b.or(RCC_APBENR1, 1 << 28); // PWR
        b.or(0x4000_7000, 1 << 8); // PWR_CR1: DBP
        b.or(RCC + oscillator, 1);
        assert!(b.refused(APBENR1, 1 << 28 | LPUART1EN).contains("off or not ready"));
        let ready = b.mcu.cycles() + 8_000_000 * 3;
        b.at(ready).set(APBENR1, 1 << 28 | LPUART1EN);
        assert!(b.refused(oscillator, 0).contains("clocks the LPUART"));
        b.set(APBENR1, 1 << 28).set(oscillator, 0);
    }
}

/// A system reset closes the gate and clears the selection.
#[test]
fn a_system_reset_puts_the_lpuart_back_on_pclk() {
    let mut b = bench();
    b.or(RCC_CSR, 1).at(10_000).set(CCIPR, 0b10 << 11).set(APBENR1, LPUART1EN);
    b.system_reset();
    assert_eq!(b.mcu.read(RCC_CCIPR, Size::Word), Ok(0));
    b.set(APBENR1, LPUART1EN);
    assert_eq!(b.mcu.read(LPUART1_BRR, Size::Word), Ok(0x300));
}
