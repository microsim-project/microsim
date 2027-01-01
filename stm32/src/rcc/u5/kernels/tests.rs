//! Tests of the kernel clock selections of the STM32U545, on the whole chip:
//! RM0456 rev 7 sections 11.8.46 and 11.8.48.
//!
//! What the peripherals make of their clocks is in their own tests.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::{Clock, Sim, Time};

use super::super::backup::{LSEON, LSESYSEN, LSION};
use super::super::hse_tests::{range_set, with_crystal};
use super::super::pll::{FROM_MSIS, PEN, QEN, REN};
use super::super::tests::{chip, pass, read, refusal, write};
use super::super::{HSEON, HSION, MSIKON, MSIRGSEL, PLL1ON, PLL2ON, PLL3ON, reg};
use super::*;
use crate::stm32u545::{Standalone, device};
use crate::testing::crystal_place;

const NOT_READY: &str =
    "the clock of a peripheral whose kernel clock (RCC_CCIPR) is off or not ready";
const CLOCKED: &str = "a change of a kernel clock in RCC_CCIPR while the peripheral's clock is \
                       enabled in RCC";

/// RCC_APB1ENR2 with FDCAN1's enable (section 11.8.34).
pub const APB1ENR2: u32 = 0xA0;
pub const FDCAN1EN: u32 = 1 << 9;
/// RCC_APB2ENR, with USART1's enable, and SPI3's in RCC_APB3ENR (sections
/// 11.8.35 and 11.8.36).
const APB2ENR: u32 = 0xA4;
const USART1EN: u32 = 1 << 14;
const APB3ENR: u32 = 0xA8;
const SPI3EN: u32 = 1 << 5;

/// Switch the HSI16 on, and wait until it is ready.
pub fn hsi16_start(mcu: &mut Standalone) {
    let cr = read(mcu, reg::CR);
    write(mcu, reg::CR, cr | HSION).unwrap();
    pass(mcu, Time::from_us(10));
}

/// Start PLL2 on MSIS at 4 MHz, with an output R of 160 MHz divided by `r`, and
/// wait until it is ready.
pub fn pll2_start(mcu: &mut Standalone, r: u32) {
    let ahb3enr = read(mcu, reg::AHB3ENR);
    write(mcu, reg::AHB3ENR, ahb3enr | 1 << 2).unwrap();
    range_set(mcu, 3);
    write(mcu, reg::PLL2CFGR, FROM_MSIS | REN).unwrap();
    write(mcu, reg::PLL2DIVR, (r - 1) << 24 | 1 << 16 | 1 << 9 | 39).unwrap();
    let cr = read(mcu, reg::CR);
    write(mcu, reg::CR, cr | PLL2ON).unwrap();
    pass(mcu, Time::from_us(100));
}

/// Start the HSE, and wait until it is ready.
pub fn hse_start(mcu: &mut Standalone) {
    let cr = read(mcu, reg::CR);
    write(mcu, reg::CR, cr | HSEON).unwrap();
    pass(mcu, Time::from_ms(2));
}

/// Start the LSE, from a crystal, for the peripherals, and wait until it is
/// ready.
pub fn lse_start(mcu: &mut Standalone) {
    write(mcu, reg::AHB3ENR, 1 << 31 | 1 << 2).unwrap();
    let ports = read(mcu, reg::AHB2ENR1);
    write(mcu, reg::AHB2ENR1, ports | 1 << 2).unwrap();
    // PWR_DBPR's DBP.
    mcu.write(0x4602_0828, Size::Word, 1).unwrap();
    crystal_place(mcu, ["PC14", "PC15"], 32_768, Time::from_ms(1));
    write(mcu, reg::BDCR, LSEON).unwrap();
    pass(mcu, Time::from_ms(2));
    write(mcu, reg::BDCR, LSEON | LSESYSEN).unwrap();
    pass(mcu, Time::from_us(100));
}

/// Switch the LSI on, in the backup domain that [`lse_start`] opened, and wait
/// until it is ready.
pub fn lsi_start(mcu: &mut Standalone) {
    let bdcr = read(mcu, reg::BDCR);
    write(mcu, reg::BDCR, bdcr | LSION).unwrap();
    pass(mcu, Time::from_ms(1));
}

/// Set `field` of the register at `offset`, at its lowest bit, to `value`,
/// with the peripheral at `enable`, a register and a bit, not clocked
/// meanwhile.
pub fn select(mcu: &mut Standalone, enable: (u32, u32), offset: u32, field: u32, value: u32) {
    let enables = read(mcu, enable.0);
    write(mcu, enable.0, enables & !enable.1).unwrap();
    let old = read(mcu, offset);
    write(mcu, offset, old & !field | value << field.trailing_zeros()).unwrap();
    write(mcu, enable.0, enables | enable.1).unwrap();
}

/// Every value of every field reads back, but for LPUART1SEL's, SAI1SEL's,
/// MDF1SEL's and ADF1SEL's 101 to 111 and FDCAN1SEL's 11, which are reserved.
#[test]
fn the_selections_read_back() {
    let mut mcu = chip();
    let on_chip = |peripheral: &str| device().peripheral(peripheral).is_some();
    let selections = SELECTIONS.iter().chain(LPTIMS);
    for selection in selections.filter(|selection| on_chip(selection.peripheral)) {
        let offset = [reg::CCIPR1, reg::CCIPR2, reg::CCIPR3][selection.register];
        let values = (selection.field >> selection.field.trailing_zeros()) + 1;
        for value in 0..values {
            let bits = value << selection.field.trailing_zeros();
            if value < selection.clocks.len() as u32 {
                write(&mut mcu, offset, bits).unwrap();
                assert_eq!(read(&mut mcu, offset), bits, "{}", selection.peripheral);
            } else {
                assert!(matches!(
                    selection.peripheral,
                    "FDCAN1" | "LPUART1" | "SAI1" | "ADF1" | "MDF1"
                ));
                assert_eq!(write(&mut mcu, offset, bits), refusal(RESERVED));
            }
        }
    }
}

/// A peripheral gets its clock only while its kernel clock is ready, and keeps
/// both that and the selection as they are from then on.
#[test]
fn hsi16_has_to_run_while_it_clocks_a_peripheral() {
    let mut mcu = chip();
    write(&mut mcu, reg::CCIPR1, 0b10).unwrap();
    assert_eq!(write(&mut mcu, APB2ENR, USART1EN), refusal(NOT_READY));
    let cr = read(&mut mcu, reg::CR);
    write(&mut mcu, reg::CR, cr | HSION).unwrap();
    assert_eq!(write(&mut mcu, APB2ENR, USART1EN), refusal(NOT_READY), "not ready yet");
    assert_eq!(read(&mut mcu, APB2ENR), 0);
    pass(&mut mcu, Time::from_us(10));
    write(&mut mcu, APB2ENR, USART1EN).unwrap();
    assert_eq!(write(&mut mcu, reg::CCIPR1, 0b01), refusal(CLOCKED));
    write(&mut mcu, reg::CCIPR1, 0b10 | 0b01 << 4).unwrap();
    let what = "switching off the HSI16 while a peripheral with it as kernel clock is clocked in \
                RCC";
    assert_eq!(write(&mut mcu, reg::CR, cr), refusal(what));
    write(&mut mcu, APB2ENR, 0).unwrap();
    write(&mut mcu, reg::CR, cr).unwrap();
}

/// The same for MSIK, whose range may not change either.
#[test]
fn msik_keeps_its_range_while_it_clocks_a_peripheral() {
    let mut mcu = chip();
    write(&mut mcu, reg::CCIPR3, 0b11 << 3).unwrap();
    write(&mut mcu, APB3ENR, SPI3EN).unwrap();
    let cr = read(&mut mcu, reg::CR);
    let slower = 0x4500_0000 | MSIRGSEL;
    assert_eq!(write(&mut mcu, reg::CR, cr & !MSIKON), refusal(super::super::MSIK_USED));
    assert_eq!(write(&mut mcu, reg::ICSCR1, slower), refusal(super::super::MSIK_USED));
    write(&mut mcu, APB3ENR, 0).unwrap();
    write(&mut mcu, reg::ICSCR1, slower).unwrap();
    write(&mut mcu, reg::CR, cr & !MSIKON).unwrap();
    pass(&mut mcu, Time::from_us(10));
    assert_eq!(write(&mut mcu, APB3ENR, SPI3EN), refusal(NOT_READY));
}

/// The same for the LSE, which reaches peripherals with LSESYSEN.
///
/// RM0456 rev 7 section 11.4.7.
#[test]
fn a_peripheral_on_the_lse_needs_lsesysen() {
    let mut mcu = chip();
    lse_start(&mut mcu);
    write(&mut mcu, reg::BDCR, LSEON).unwrap();
    write(&mut mcu, reg::CCIPR1, 0b11).unwrap();
    assert_eq!(write(&mut mcu, APB2ENR, USART1EN), refusal(NOT_READY));
    write(&mut mcu, reg::BDCR, LSEON | LSESYSEN).unwrap();
    pass(&mut mcu, Time::from_us(100));
    write(&mut mcu, APB2ENR, USART1EN).unwrap();
    let what = "switching off the LSE while a peripheral with it as kernel clock is clocked in \
                RCC, or MCO carries it";
    for value in [LSEON, 0] {
        assert_eq!(write(&mut mcu, reg::BDCR, value), refusal(what));
    }
    write(&mut mcu, APB2ENR, 0).unwrap();
    write(&mut mcu, reg::BDCR, 0).unwrap();
}

/// RM0456 rev 7 section 11.8.46: FDCAN1SEL selects the "HSE clock", the
/// output Q of PLL1 or the output P of PLL2, each of which has to run while
/// FDCAN1 has it.
#[test]
fn the_fdcan_runs_from_the_hse_or_a_pll() {
    let mut mcu = with_crystal(16_000_000);
    let enable = |mcu: &mut Standalone| write(mcu, APB1ENR2, FDCAN1EN);
    let cr = read(&mut mcu, reg::CR);
    assert_eq!(enable(&mut mcu), refusal(NOT_READY));
    hse_start(&mut mcu);
    enable(&mut mcu).unwrap();
    let what = "switching off the HSE while the FDCAN with it as kernel clock is clocked in RCC";
    assert_eq!(write(&mut mcu, reg::CR, cr), refusal(what));
    write(&mut mcu, APB1ENR2, 0).unwrap();
    write(&mut mcu, reg::CR, cr).unwrap();

    range_set(&mut mcu, 3);
    let what = "an output of a PLL stopping or changing its frequency while a peripheral with it \
                as kernel clock is clocked in RCC";
    let plls = [
        (0b01, reg::PLL1CFGR, reg::PLL1DIVR, PLL1ON, [QEN, PEN]),
        (0b10, reg::PLL2CFGR, reg::PLL2DIVR, PLL2ON, [PEN, QEN]),
    ];
    for (source, cfgr, divr, on, [output, other]) in plls {
        write(&mut mcu, reg::CCIPR1, source << 24).unwrap();
        write(&mut mcu, divr, 3 << 24 | 3 << 16 | 3 << 9 | 39).unwrap();
        // The other output does not do.
        for (outputs, runs) in [(other, false), (output, true)] {
            write(&mut mcu, cfgr, FROM_MSIS | outputs).unwrap();
            write(&mut mcu, reg::CR, cr | on).unwrap();
            pass(&mut mcu, Time::from_us(100));
            let result = enable(&mut mcu);
            assert_eq!(result, if runs { Ok(()) } else { refusal(NOT_READY) });
            if runs {
                assert_eq!(write(&mut mcu, reg::CR, cr), refusal(what));
                write(&mut mcu, APB1ENR2, 0).unwrap();
            }
            write(&mut mcu, reg::CR, cr).unwrap();
            pass(&mut mcu, Time::from_us(10));
        }
    }
}

/// Section 11.8.46: "Reset value: 0x0000 0000", which selects PCLK.
#[test]
fn a_reset_puts_the_selections_back() {
    let mut mcu = chip();
    hsi16_start(&mut mcu);
    write(&mut mcu, reg::CCIPR1, 0b10).unwrap();
    write(&mut mcu, APB2ENR, USART1EN).unwrap();
    mcu.reset(Reset::Software).unwrap();
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(read(&mut mcu, reg::CCIPR1), 0);
    write(&mut mcu, APB2ENR, USART1EN).unwrap();
}

/// With HPRE at 4, SYSCLK has four edges for each of HCLK, whose are the same
/// as every fourth of them.
#[test]
fn sysclk_has_edges_between_those_of_hclk() {
    let (sim, clock, mut effects) = (Sim::new(), Clock::new(1_000_000), vec![]);
    let cx = BusCx::new(1, sim.nets(), &clock, &mut effects);
    let sysclk = AdcDac::Sysclk(4);
    assert_eq!(sysclk.hz(&cx), 4_000_000);
    for edge in [0, 1, 4, 7, 9] {
        assert_eq!(sysclk.edge(edge, &cx), Time::from_ns(250 * edge));
    }
    for (ns, edge) in [(0, 0), (1, 1), (250, 1), (251, 2), (999, 4), (1000, 4), (1751, 8)] {
        assert_eq!(sysclk.edge_at_or_after(Time::from_ns(ns), &cx), edge, "{ns}");
    }
}

/// RM0456 rev 7 section 11.8.47: SAI1SEL selects the output P of PLL2, PLL3 or
/// PLL1, the clock on AUDIOCLK, or the HSI16.
#[test]
fn the_sai_runs_from_a_pll_or_the_hsi16() {
    const SAI1EN: u32 = 1 << 21;
    for (value, cfgr, divr, on) in [
        (0b000, reg::PLL2CFGR, reg::PLL2DIVR, PLL2ON),
        (0b001, reg::PLL3CFGR, reg::PLL3DIVR, PLL3ON),
        (0b010, reg::PLL1CFGR, reg::PLL1DIVR, PLL1ON),
    ] {
        let mut mcu = chip();
        write(&mut mcu, reg::AHB3ENR, 1 << 31 | 1 << 2).unwrap();
        range_set(&mut mcu, 1);
        write(&mut mcu, reg::CCIPR2, value << 5).unwrap();
        write(&mut mcu, cfgr, FROM_MSIS | PEN).unwrap();
        // 4 MHz times 43 over 14: 12.286 MHz.
        write(&mut mcu, divr, 13 << 9 | 42).unwrap();
        assert_eq!(write(&mut mcu, APB2ENR, SAI1EN), refusal(NOT_READY));
        let cr = read(&mut mcu, reg::CR);
        write(&mut mcu, reg::CR, cr | on).unwrap();
        pass(&mut mcu, Time::from_us(100));
        write(&mut mcu, APB2ENR, SAI1EN).unwrap();
        // The output cannot go while it clocks the SAI.
        assert!(write(&mut mcu, cfgr, FROM_MSIS).is_err());
        write(&mut mcu, APB2ENR, 0).unwrap();
        write(&mut mcu, cfgr, FROM_MSIS).unwrap();
    }
    let mut mcu = chip();
    write(&mut mcu, reg::CCIPR2, 0b011 << 5).unwrap();
    assert_eq!(write(&mut mcu, APB2ENR, SAI1EN), refusal(NOT_READY));
    hsi16_start(&mut mcu);
    write(&mut mcu, reg::CCIPR2, 0b100 << 5).unwrap();
    write(&mut mcu, APB2ENR, SAI1EN).unwrap();
}

/// RM0456 rev 7 section 11.8.48: ADF1SEL selects HCLK, the output P of PLL1,
/// the output Q of PLL3, the clock on AUDIOCLK, or MSIK.
#[test]
fn the_adf_runs_from_hclk_a_pll_or_msik() {
    const ADF1EN: u32 = 1 << 10;
    for (value, cfgr, divr, on, output) in [
        (0b001, reg::PLL1CFGR, reg::PLL1DIVR, PLL1ON, PEN),
        (0b010, reg::PLL3CFGR, reg::PLL3DIVR, PLL3ON, QEN),
    ] {
        let mut mcu = chip();
        write(&mut mcu, reg::AHB3ENR, 1 << 31 | 1 << 2).unwrap();
        range_set(&mut mcu, 1);
        write(&mut mcu, reg::CCIPR3, value << 16).unwrap();
        write(&mut mcu, cfgr, FROM_MSIS | output).unwrap();
        write(&mut mcu, divr, 13 << 16 | 13 << 9 | 42).unwrap();
        let enable = 1 << 31 | 1 << 2 | ADF1EN;
        assert_eq!(write(&mut mcu, reg::AHB3ENR, enable), refusal(NOT_READY));
        let cr = read(&mut mcu, reg::CR);
        write(&mut mcu, reg::CR, cr | on).unwrap();
        pass(&mut mcu, Time::from_us(100));
        write(&mut mcu, reg::AHB3ENR, enable).unwrap();
        assert!(write(&mut mcu, cfgr, FROM_MSIS).is_err());
    }
    let mut mcu = chip();
    write(&mut mcu, reg::CCIPR3, 0b011 << 16).unwrap();
    assert_eq!(write(&mut mcu, reg::AHB3ENR, 1 << 31 | ADF1EN), refusal(NOT_READY));
    for value in [0b000, 0b100] {
        write(&mut mcu, reg::CCIPR3, value << 16).unwrap();
        write(&mut mcu, reg::AHB3ENR, 1 << 31 | ADF1EN).unwrap();
        write(&mut mcu, reg::AHB3ENR, 1 << 31).unwrap();
    }
}

/// RM0456 rev 7 section 11.8.47: MDF1SEL in RCC_CCIPR2 selects among the same
/// clocks for MDF1.
#[test]
fn the_mdf_runs_from_hclk_a_pll_or_msik() {
    const MDF1EN: u32 = 1 << 3;
    for (value, cfgr, divr, on, output) in [
        (0b001, reg::PLL1CFGR, reg::PLL1DIVR, PLL1ON, PEN),
        (0b010, reg::PLL3CFGR, reg::PLL3DIVR, PLL3ON, QEN),
    ] {
        let mut mcu = chip();
        write(&mut mcu, reg::AHB3ENR, 1 << 31 | 1 << 2).unwrap();
        range_set(&mut mcu, 1);
        write(&mut mcu, reg::CCIPR2, value).unwrap();
        write(&mut mcu, cfgr, FROM_MSIS | output).unwrap();
        write(&mut mcu, divr, 13 << 16 | 13 << 9 | 42).unwrap();
        let enable = read(&mut mcu, reg::AHB1ENR) | MDF1EN;
        assert_eq!(write(&mut mcu, reg::AHB1ENR, enable), refusal(NOT_READY));
        let cr = read(&mut mcu, reg::CR);
        write(&mut mcu, reg::CR, cr | on).unwrap();
        pass(&mut mcu, Time::from_us(100));
        write(&mut mcu, reg::AHB1ENR, enable).unwrap();
        assert!(write(&mut mcu, cfgr, FROM_MSIS).is_err());
    }
    let mut mcu = chip();
    let enable = read(&mut mcu, reg::AHB1ENR);
    write(&mut mcu, reg::CCIPR2, 0b011).unwrap();
    assert_eq!(write(&mut mcu, reg::AHB1ENR, enable | MDF1EN), refusal(NOT_READY));
    for value in [0b000, 0b100] {
        write(&mut mcu, reg::CCIPR2, value).unwrap();
        write(&mut mcu, reg::AHB1ENR, enable | MDF1EN).unwrap();
        write(&mut mcu, reg::AHB1ENR, enable).unwrap();
    }
}
