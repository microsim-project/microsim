//! Tests of the MSI's PLL mode on the STM32U545, on the whole chip: RM0456 rev
//! 7 sections 11.4.3 and 11.8.1 and DS14216 rev 5 table 83.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Level;

use super::backup::{LSEON, LSERDY};
use super::kernels::tests::lse_start;
use super::outputs::tests::{clock_on, mco, set_up};
use super::pll::{FROM_MSIS, REN};
use super::tests::{assert_khz, chip, one_wait_state, pass, read, refusal, write};
use super::*;
use crate::stm32u545::Standalone;

const PWR_VOSR: u32 = 0x4602_080C;
/// RCC_CR after a reset, with MSIS and MSIK on and ready.
const CR: u32 = 0x35;
const FOR_MSIS: u32 = CR | MSIPLLEN | MSIPLLSEL;
const FOR_MSIK: u32 = CR | MSIPLLEN;

/// The chip in voltage range 3, with the LSE ready and MCO on PA8.
pub fn with_lse() -> Standalone {
    let mut mcu = set_up(chip());
    one_wait_state(&mut mcu);
    mcu.write(PWR_VOSR, Size::Word, 1 << 16).unwrap();
    lse_start(&mut mcu);
    mcu
}

/// The frequencies of MSIS and MSIK in hertz, on MCO.
pub fn msi_hz(mcu: &mut Standalone) -> [u64; 2] {
    [outputs::MSIS, outputs::MSIK].map(|select| {
        write(mcu, reg::CFGR1, mco(select, 0)).unwrap();
        pass(mcu, Time::from_us(50));
        clock_on(mcu, "PA8").unwrap().0
    })
}

fn ranges(msis: u32, msik: u32) -> u32 {
    msis << 28 | msik << 24 | MSIRGSEL
}

/// DS14216 rev 5 table 83: the frequencies in PLL mode, with an LSE of 32.768
/// kHz, in kilohertz. Range 0 is 48.005 MHz, in place of 48 MHz.
#[test]
fn pll_mode_has_the_frequencies_of_the_datasheet() {
    let khz = [
        48_005.0, 24_003.0, 16_002.0, 12_001.0, 3_998.0, 1_999.0, 1_333.0, 999.0, 3_080.0, 1_540.0,
        1_027.0, 770.0, 393.0, 196.6, 131.0, 98.3,
    ];
    let mut mcu = with_lse();
    write(&mut mcu, reg::CR, FOR_MSIK).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), FOR_MSIK);
    for (range, khz) in khz.into_iter().enumerate() {
        write(&mut mcu, reg::ICSCR1, ranges(4, range as u32)).unwrap();
        let [_, hz] = msi_hz(&mut mcu);
        assert!((hz as f64 / 1e3 - khz).abs() <= 0.7, "range {range}: {hz} Hz, not {khz} kHz");
    }
}

/// RM0456 rev 7 section 11.4.3: MSIPLLSEL selects MSIK at 0 and MSIS at 1, and
/// with both from one MSIRC, "the PLL-mode is applied on both".
#[test]
fn pll_mode_is_applied_to_the_oscillator_of_the_output_selected() {
    let mut mcu = with_lse();
    for (cr, [msis, msik]) in
        [(FOR_MSIS, [1_998_848, 16_000_000]), (FOR_MSIK, [2_000_000, 16_001_706])]
    {
        write(&mut mcu, reg::ICSCR1, ranges(5, 2)).unwrap();
        write(&mut mcu, reg::CR, cr).unwrap();
        assert_eq!(msi_hz(&mut mcu), [msis, msik]);
        // Ranges 5 and 7 are both of MSIRC1.
        write(&mut mcu, reg::ICSCR1, ranges(5, 7)).unwrap();
        assert_eq!(msi_hz(&mut mcu), [1_998_848, 999_424]);
        write(&mut mcu, reg::CR, CR).unwrap();
        assert_eq!(msi_hz(&mut mcu), [2_000_000, 1_000_000]);
    }
}

/// SYSCLK follows MSIS, also through PLL1: 4 MHz × 40 / 4, and 3.997696 MHz ×
/// 40 / 4.
#[test]
fn pll1_follows_msis_into_pll_mode() {
    let mut mcu = with_lse();
    mcu.write(0x4002_2000, Size::Word, 1).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    write(&mut mcu, reg::PLL1DIVR, 3 << 24 | 1 << 16 | 1 << 9 | 39).unwrap();
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_khz(&mut mcu, 40_000);
    write(&mut mcu, reg::CR, FOR_MSIS | PLL1ON).unwrap();
    assert_khz(&mut mcu, 39_977);
}

/// RM0456 rev 7 section 11.8.1: "A hardware protection prevents from enabling
/// MSIPLLEN if LSE is not ready". Section 11.4.7: PLL mode needs LSESYSEN too.
#[test]
fn msipllen_needs_the_lse() {
    let mut mcu = set_up(chip());
    write(&mut mcu, reg::CR, FOR_MSIK).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), CR);
    lse_start(&mut mcu);
    write(&mut mcu, reg::BDCR, LSEON).unwrap();
    let what = "the MSI's PLL mode (RCC_CR MSIPLLEN) before RCC_BDCR's LSESYSRDY is set (RM0456 \
                rev 7 section 11.4.7)";
    assert_eq!(write(&mut mcu, reg::CR, FOR_MSIK), refusal(what));
}

/// RM0456 rev 7 section 11.8.1: MSIPLLEN "is cleared by hardware when LSE is
/// disabled (LSEON = 0)".
#[test]
fn msipllen_goes_with_the_lse() {
    let mut mcu = with_lse();
    write(&mut mcu, reg::CR, FOR_MSIS).unwrap();
    assert_eq!(msi_hz(&mut mcu), [3_997_696; 2]);
    let what = "clearing RCC_BDCR's LSESYSEN while RCC_CR's MSIPLLEN is set";
    assert_eq!(write(&mut mcu, reg::BDCR, LSEON), refusal(what));
    write(&mut mcu, reg::BDCR, 0).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), CR | MSIPLLSEL);
    assert_eq!(read(&mut mcu, reg::BDCR), LSERDY);
    assert_eq!(msi_hz(&mut mcu), [4_000_000; 2]);
}

/// RM0456 rev 7 section 11.8.1: MSIPLLSEL "can be written only when the MSI PLL
/// mode is disabled (MSIPLLEN = 0)".
#[test]
fn msipllsel_stays_while_msipllen_is_set() {
    let mut mcu = with_lse();
    write(&mut mcu, reg::CR, FOR_MSIS).unwrap();
    write(&mut mcu, reg::CR, FOR_MSIS | MSIPLLFAST).unwrap();
    let what = "a change of RCC_CR's MSIPLLSEL while MSIPLLEN is set";
    assert_eq!(write(&mut mcu, reg::CR, FOR_MSIK), refusal(what));
    write(&mut mcu, reg::CR, CR).unwrap();
    write(&mut mcu, reg::CR, FOR_MSIK).unwrap();
}

/// The mode holds for an MSIK that starts in it too.
#[test]
fn msik_starts_in_pll_mode() {
    let mut mcu = with_lse();
    write(&mut mcu, reg::CR, FOR_MSIK & !MSIKON).unwrap();
    pass(&mut mcu, Time::from_us(10));
    write(&mut mcu, reg::CR, FOR_MSIK).unwrap();
    pass(&mut mcu, Time::from_us(10));
    assert_eq!(msi_hz(&mut mcu), [3_997_696; 2]);
}

const GPIOB: u32 = 0x4202_0400;
const SPI3: u32 = 0x4600_2000;

/// Set SPI3 up to send on the kernel clock that `spi3sel` selects over 256,
/// with its clock on PB3.
pub fn spi3_set_up(mcu: &mut Standalone, spi3sel: u32) {
    write(mcu, reg::CCIPR3, spi3sel << 3).unwrap();
    write(mcu, 0xA8, 1 << 5).unwrap();
    let ports = read(mcu, reg::AHB2ENR1);
    write(mcu, reg::AHB2ENR1, ports | 1 << 1).unwrap();
    // PB3 as SPI3_SCK, AF6.
    mcu.write(GPIOB + 0x20, Size::Word, 6 << 12).unwrap();
    let moder = mcu.read(GPIOB, Size::Word).unwrap();
    mcu.write(GPIOB, Size::Word, moder & !(0b11 << 6) | 0b10 << 6).unwrap();
    // SSI, then MBR at 256 and 8 bits, MASTER, SSM, AFCNTR and
    // a simplex transmitter.
    mcu.write(SPI3, Size::Word, 1 << 12).unwrap();
    mcu.write(SPI3 + 8, Size::Word, 0b111 << 28 | 7).unwrap();
    mcu.write(SPI3 + 12, Size::Word, 1 << 31 | 1 << 26 | 1 << 22 | 1 << 17).unwrap();
}

/// Have SPI3 send a byte, and return the picoseconds from its first bit to its
/// last.
pub fn spi3_bits_7_ps(mcu: &mut Standalone) -> u64 {
    // SPE and CSTART.
    for cr1 in [1 << 12 | 1, 1 << 12 | 1 | 1 << 9] {
        mcu.write(SPI3, Size::Word, cr1).unwrap();
    }
    let from = mcu.now();
    mcu.write(SPI3 + 0x20, Size::Byte, 0x55).unwrap();
    pass(mcu, Time::from_ms(1));
    let sck = mcu.pad("PB3").unwrap();
    let rises: Vec<_> = mcu.nets().changes_in(sck, from..mcu.now()).collect();
    let rises: Vec<_> = rises.iter().filter(|change| change.to == Level::High).collect();
    assert_eq!(rises.len(), 8);
    mcu.write(SPI3, Size::Word, 1 << 12).unwrap();
    (rises[7].time - rises[0].time).as_ps()
}

/// SPI3 on MSIK follows it into PLL mode and out of it: a bit of MSIK / 256 is
/// 64 µs, or 64.037 µs.
#[test]
fn a_peripheral_on_msik_follows_it() {
    let mut mcu = with_lse();
    spi3_set_up(&mut mcu, 0b11);
    let (free, locked) = (448_000_000_u64, 448_258_197);
    for (register, value, bits_7_ps) in [
        (reg::CR, CR, free),
        (reg::CR, FOR_MSIK, locked),
        (reg::CR, CR, free),
        (reg::CR, FOR_MSIK, locked),
        // The LSE goes off, and the mode with it.
        (reg::BDCR, 0, free),
    ] {
        write(&mut mcu, register, value).unwrap();
        let took = spi3_bits_7_ps(&mut mcu);
        assert!(took.abs_diff(bits_7_ps) < 1_000, "{took} ps, not {bits_7_ps}");
    }
}

/// An LPTIM counts MSIK's edges from when it was ready, so MSIK may not change
/// its frequency meanwhile.
#[test]
fn an_lptim_on_msik_refuses_a_change_of_the_mode() {
    const LPTIM1: u32 = 0x4600_4400;
    let mut mcu = with_lse();
    write(&mut mcu, 0xA8, 1 << 11).unwrap();
    pass(&mut mcu, Time::from_us(10));
    write(&mut mcu, reg::CR, FOR_MSIK).unwrap();
    mcu.write(LPTIM1 + 0x10, Size::Word, 1).unwrap();
    let what = "a change of MSIK's frequency while an LPTIM counts its edges";
    assert_eq!(write(&mut mcu, reg::CR, CR), refusal(what));
    assert_eq!(write(&mut mcu, reg::BDCR, 0), refusal(what));
    // MSIS going to MSIRC1 or from it leaves MSIK as it is.
    write(&mut mcu, reg::ICSCR1, ranges(5, 4)).unwrap();
    // In MSIS's PLL mode it does not.
    let mut mcu = with_lse();
    write(&mut mcu, reg::ICSCR1, ranges(4, 4)).unwrap();
    write(&mut mcu, reg::CR, FOR_MSIS).unwrap();
    write(&mut mcu, 0xA8, 1 << 11).unwrap();
    pass(&mut mcu, Time::from_us(10));
    mcu.write(LPTIM1 + 0x10, Size::Word, 1).unwrap();
    assert_eq!(write(&mut mcu, reg::ICSCR1, ranges(8, 4)), refusal(what));
}
