//! Tests of the trimming of the MSI and the HSI16 on the whole STM32U545:
//! RM0456 rev 7 sections 11.4.2, 11.4.3, 11.8.3 and 11.8.4, and the steps of
//! DS14216 rev 5 tables 82 and 83.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::units::Frequency;

use super::kernels::tests::hsi16_start;
use super::msi_tests::{msi_hz, spi3_bits_7_ps, spi3_set_up, with_lse};
use super::outputs::tests::{clock_on, mco, set_up};
use super::pll::{FROM_HSI16, REN};
use super::tests::{assert_khz, chip, of, one_wait_state, pass, read, refusal, with, write};
use super::*;
use crate::Param;
use crate::stm32u545::{Config, Standalone, device};

const PWR_VOSR: u32 = 0x4602_080C;
/// RCC_CR after a reset, with MSIS and MSIK on and ready.
const CR: u32 = 0x35;
const LPTIM1: u32 = 0x4600_4400;

/// RCC_ICSCR1 with MSIRGSEL and the ranges `msis` and `msik`.
fn ranges(msis: u32, msik: u32) -> u32 {
    msis << 28 | msik << 24 | MSIRGSEL
}

/// `mcu` in voltage range 3, with the HSI16 ready and MCO on PA8.
fn with_hsi16(mcu: Standalone) -> Standalone {
    let mut mcu = set_up(mcu);
    one_wait_state(&mut mcu);
    mcu.write(PWR_VOSR, Size::Word, 1 << 16).unwrap();
    pass(&mut mcu, Time::from_us(100));
    hsi16_start(&mut mcu);
    mcu
}

fn hsi16_hz(mcu: &mut Standalone) -> u64 {
    write(mcu, reg::CFGR1, mco(outputs::HSI16, 0)).unwrap();
    pass(mcu, Time::from_us(10));
    clock_on(mcu, "PA8").unwrap().0
}

/// Table 83: a step is 0.4 %, and each field trims the oscillator of its four
/// ranges.
#[test]
fn msitrim_trims_its_oscillator_by_steps() {
    let mut mcu = with_hsi16(chip());
    let hz = [48_000_000, 4_000_000, 3_080_000, 400_000];
    for (field, hz) in (0..4).zip(hz) {
        let shift = 15 - 5 * field;
        // MSIK is on the next oscillator.
        write(&mut mcu, reg::ICSCR1, ranges(4 * field, 4 * ((field + 1) % 4))).unwrap();
        let other = msi_hz(&mut mcu)[1];
        for (trim, per_mille) in [(0x10, 1_000), (0x11, 1_004), (0x1F, 1_060), (0, 936)] {
            let value = ICSCR2_RESET & !(0x1F << shift) | trim << shift;
            write(&mut mcu, reg::ICSCR2, value).unwrap();
            assert_eq!(read(&mut mcu, reg::ICSCR2), value);
            assert_eq!(msi_hz(&mut mcu), [hz * per_mille / 1_000, other], "{field} {trim:#x}");
        }
        write(&mut mcu, reg::ICSCR2, ICSCR2_RESET).unwrap();
    }
}

/// Table 82: a step of the HSI16 is 18 to 40 kHz, and 29 kHz typically.
#[test]
fn hsitrim_trims_the_hsi16_by_steps() {
    for (param, hz, step) in [
        (Param::Minimum, 15_920_000_i64, 18_000),
        (Param::Typical, 16_000_000, 29_000),
        (Param::Maximum, 16_080_000, 40_000),
    ] {
        let mut mcu = with_hsi16(with(param));
        for (trim, steps) in [(0x10, 0), (0x11, 1), (0x1F, 15), (0, -16)] {
            write(&mut mcu, reg::ICSCR3, trim << 16).unwrap();
            assert_eq!(read(&mut mcu, reg::ICSCR3), trim << 16);
            assert_eq!(hsi16_hz(&mut mcu).cast_signed(), hz + step * steps, "{trim:#x}");
        }
    }
}

/// A chip may have a step of its own.
#[test]
fn the_step_is_a_parameter() {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let config = config.param("TRIM(HSI16)", Frequency::from_hz(20_000)).unwrap();
    let mut mcu = with_hsi16(of(config));
    write(&mut mcu, reg::ICSCR3, 0x12 << 16).unwrap();
    assert_eq!(hsi16_hz(&mut mcu), 16_040_000);
}

/// SYSCLK follows MSIS, the HSI16 and PLL1 on the HSI16: 16.435 MHz / 2 × 10 /
/// 4.
#[test]
fn sysclk_follows_the_trimming() {
    let mut mcu = with_hsi16(chip());
    write(&mut mcu, reg::ICSCR2, 0x1F << 10).unwrap();
    assert_khz(&mut mcu, 4_240);
    write(&mut mcu, reg::CFGR1, HSI16).unwrap();
    pass(&mut mcu, Time::from_us(10));
    write(&mut mcu, reg::ICSCR3, 0x1F << 16).unwrap();
    assert_khz(&mut mcu, 16_435);
    write(&mut mcu, reg::PLL1CFGR, FROM_HSI16 | REN | 1 << 8 | 0b01 << 2).unwrap();
    write(&mut mcu, reg::PLL1DIVR, 7 << 24 | 1 << 16 | 1 << 9 | 19).unwrap();
    write(&mut mcu, reg::CR, CR | HSION | PLL1ON).unwrap();
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_khz(&mut mcu, 20_544);
    write(&mut mcu, reg::ICSCR3, ICSCR3_RESET).unwrap();
    assert_khz(&mut mcu, 20_000);
}

/// An oscillator that starts later is trimmed too, and one that is starting is
/// ready when it would have been.
#[test]
fn an_oscillator_starts_trimmed() {
    let mut mcu = set_up(chip());
    write(&mut mcu, reg::ICSCR3, 0x11 << 16).unwrap();
    hsi16_start(&mut mcu);
    assert_eq!(hsi16_hz(&mut mcu), 16_029_000);
    let mut mcu = set_up(chip());
    write(&mut mcu, reg::ICSCR3, 0x11 << 16).unwrap();
    write(&mut mcu, reg::CR, CR | HSION).unwrap();
    pass(&mut mcu, Time::from_us(1));
    write(&mut mcu, reg::ICSCR3, 0x12 << 16).unwrap();
    assert_eq!(read(&mut mcu, reg::CR) & HSIRDY, 0);
    pass(&mut mcu, Time::from_us(2));
    assert_eq!(read(&mut mcu, reg::CR) & HSIRDY, HSIRDY);
    assert_eq!(hsi16_hz(&mut mcu), 16_058_000);
}

/// SPI3 on the HSI16 follows it: seven bits of the HSI16 / 256.
#[test]
fn a_peripheral_on_the_hsi16_follows_it() {
    let mut mcu = with_hsi16(chip());
    spi3_set_up(&mut mcu, 0b10);
    for (trim, hz) in [(0x10, 16_000_000), (0x1F, 16_435_000), (0, 15_536_000)] {
        write(&mut mcu, reg::ICSCR3, trim << 16).unwrap();
        let took = spi3_bits_7_ps(&mut mcu);
        let expected = 7 * 256 * 1_000_000_000_000 / hz;
        assert!(took.abs_diff(expected) < 1_000, "{took} ps, not {expected}");
    }
}

/// Section 11.8.2: "When MSITRIM0 is written, MSICAL0 is updated with the sum
/// of MSITRIM0[4:0] and the factory-programmed calibration trim value". The
/// model has 0 for that.
#[test]
fn msical_has_the_sum() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, reg::ICSCR1), ICSCR1_RESET);
    write(&mut mcu, reg::ICSCR2, 0x1234).unwrap();
    assert_eq!(read(&mut mcu, reg::ICSCR1), ICSCR1_RESET | 0x1234);
    // It is read-only, as HSICAL is.
    write(&mut mcu, reg::ICSCR1, ranges(5, 4) | 0x4321).unwrap();
    assert_eq!(read(&mut mcu, reg::ICSCR1), ranges(5, 4) | 0x1234);
    write(&mut mcu, reg::ICSCR3, ICSCR3_RESET | 0xFFF).unwrap();
    assert_eq!(read(&mut mcu, reg::ICSCR3), ICSCR3_RESET);
}

/// Section 11.8.3: "The hardware auto calibration with LSE must not be used in
/// conjunction with software calibration."
#[test]
fn the_msi_is_not_trimmed_in_pll_mode() {
    let mut mcu = with_lse();
    write(&mut mcu, reg::CR, CR | MSIPLLEN).unwrap();
    assert_eq!(write(&mut mcu, reg::ICSCR2, 0), refusal(TRIMMED_PLL_MODE));
    // The HAL writes the reset value.
    write(&mut mcu, reg::ICSCR2, ICSCR2_RESET).unwrap();
    write(&mut mcu, reg::CR, CR).unwrap();
    write(&mut mcu, reg::ICSCR2, 0).unwrap();
    assert_eq!(write(&mut mcu, reg::CR, CR | MSIPLLEN), refusal(TRIMMED_PLL_MODE));
}

/// An LPTIM counts the edges of the HSI16 and MSIK from when they were ready,
/// so these may not change their frequency meanwhile.
#[test]
fn an_lptim_refuses_the_trimming_of_its_clock() {
    let msik = "a change of MSIK's frequency while an LPTIM counts its edges";
    let hsi16 = "trimming the HSI16 while an LPTIM counts its edges";
    let (trimmed_msi, trimmed_hsi16) = ((reg::ICSCR2, 0), (reg::ICSCR3, 0));
    for (lptim1sel, own, other, what) in
        [(0b00, trimmed_msi, trimmed_hsi16, msik), (0b10, trimmed_hsi16, trimmed_msi, hsi16)]
    {
        let mut mcu = with_hsi16(chip());
        write(&mut mcu, reg::CCIPR3, lptim1sel << 10).unwrap();
        write(&mut mcu, 0xA8, 1 << 11).unwrap();
        pass(&mut mcu, Time::from_us(10));
        mcu.write(LPTIM1 + 0x10, Size::Word, 1).unwrap();
        assert_eq!(write(&mut mcu, own.0, own.1), refusal(what));
        // The value that it has changes nothing.
        let same = read(&mut mcu, own.0);
        write(&mut mcu, own.0, same).unwrap();
        write(&mut mcu, other.0, other.1).unwrap();
    }
}

/// An LPTIM that starts later counts the trimmed clock.
#[test]
fn an_lptim_counts_the_trimmed_clock() {
    let mut mcu = with_hsi16(chip());
    write(&mut mcu, reg::CCIPR3, 0b10 << 10).unwrap();
    write(&mut mcu, 0xA8, 1 << 11).unwrap();
    write(&mut mcu, reg::ICSCR3, 0x1F << 16).unwrap();
    // ENABLE, ARR and CNTSTRT.
    for (offset, value) in [(0x10, 1), (0x18, 0xFFFF), (0x10, 0b101)] {
        mcu.write(LPTIM1 + offset, Size::Word, value).unwrap();
        pass(&mut mcu, Time::from_us(10));
    }
    let from = mcu.read(LPTIM1 + 0x1C, Size::Word).unwrap();
    pass(&mut mcu, Time::from_ms(1));
    let count = mcu.read(LPTIM1 + 0x1C, Size::Word).unwrap() - from;
    assert!((16_430..=16_440).contains(&count), "{count}");
}

#[test]
fn a_reset_ends_the_trimming() {
    let mut mcu = with_hsi16(chip());
    write(&mut mcu, reg::ICSCR2, 0).unwrap();
    write(&mut mcu, reg::ICSCR3, 0).unwrap();
    mcu.reset(Reset::Software).unwrap();
    let registers = [reg::ICSCR1, reg::ICSCR2, reg::ICSCR3].map(|offset| read(&mut mcu, offset));
    assert_eq!(registers, [ICSCR1_RESET, ICSCR2_RESET, ICSCR3_RESET]);
    let mut mcu = with_hsi16(mcu);
    assert_eq!((msi_hz(&mut mcu), hsi16_hz(&mut mcu)), ([4_000_000; 2], 16_000_000));
}
