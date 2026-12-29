//! Tests of the PY32F040's RCC against its Reference Manual V0.2 ("RM") and its
//! Datasheet V1.1 ("DS").

use microsim_core::FindingKind;

use super::*;
use crate::{py32f040, py32f071, py32f072};

/// The bench of the PY32F030's tests with the PY32F040, on a board with an HSE
/// crystal of `hse` hertz.
fn bench_at(hse: u64) -> Bench {
    bench_with(F040, py32f040::device(), hse)
}

fn bench() -> Bench {
    bench_at(24 * MHZ)
}

/// Set HSI_FS to `fs` with the factory's trim.
fn hsi(b: &mut Bench, fs: usize) {
    b.write(ICSCR, LSI_TRIM_RESET | F040_FACTORY[fs].1);
}

/// RM sections 8.5.1 to 8.5.19. HSIRDY is set as the HSI runs, and RCC_CSR has
/// the flag of the power-on reset.
#[test]
fn registers_start_with_their_reset_values() {
    let mut b = bench();
    assert_eq!(b.read(CR), HSION | HSIRDY);
    for offset in [CFGR, PLLCFGR, CIER, CIFR, CICR, 0x34, 0x3C, 0x40, CCIPR, BDCR] {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
    assert_eq!((b.read(ECSCR), b.read(AHBENR)), (0x0003_0003, 0x0000_0300));
    assert_eq!(b.read(CSR), PWRRSTF);
}

/// DS section 2.4: "the internal RC 8 MHz oscillator is selected as default CPU
/// clock on reset". RM section 8.5.2 gives RCC_ICSCR 0x00FF_1080, which has
/// HSI_FS for 4 MHz.
#[test]
fn the_chip_starts_at_8_mhz_with_the_factorys_trim() {
    let mut b = bench();
    assert_eq!((b.read(ICSCR), b.hclk()), (0x00FF_3080, 8 * MHZ));
}

/// RM table 4-4: a word each for 4, 8, 16, 22.12 and 24 MHz from 0x1FFF_3200
/// on, 8 bytes apart. Section 8.5.2: HSI_FS 101 and above are 4 MHz.
#[test]
fn the_factorys_words_give_the_hsis_frequencies() {
    let mut b = bench();
    let hz = [4_000_000, 8_000_000, 16_000_000, 22_120_000, 24_000_000];
    for (address, (&(at, word), hz)) in
        (0x1FFF_3200..).step_by(8).zip(std::iter::zip(&F040_FACTORY[..5], hz))
    {
        assert_eq!(at, address);
        b.write(ICSCR, LSI_TRIM_RESET | word);
        assert_eq!(b.hclk(), hz);
    }
    b.write(ICSCR, LSI_TRIM_RESET | 0b101 << 13 | 0x1080);
    assert_eq!(b.hclk(), 4 * MHZ);
}

/// RM section 8.5.2: a step of HSI_TRIM changes the HSI's frequency by "about
/// 0.2%".
#[test]
fn a_step_of_hsi_trim_changes_the_hsi_by_two_thousandths() {
    let mut b = bench();
    b.write(ICSCR, LSI_TRIM_RESET | 0x3081);
    assert_eq!(b.hclk(), 8_016_000);
    b.write(ICSCR, LSI_TRIM_RESET | 0x306C);
    assert_eq!(b.hclk(), 7_680_000);
    assert!(b.refuses(ICSCR, LSI_TRIM_RESET | 0x306B), "far from the factory's trim");
}

/// RM section 8.5.2: bits 31 to 25 are reserved, where the PY32F030 has
/// LSI_STARTUP.
#[test]
fn icscr_has_no_start_up_time_of_the_lsi() {
    assert!(bench().refuses(ICSCR, 0x04FF_3080));
}

/// RM section 8.1.2: "This register will be reset when the system is reset."
#[test]
fn a_system_reset_puts_the_hsi_back_to_8_mhz() {
    let mut b = bench();
    hsi(&mut b, 4);
    b.reset(Reset::Software);
    assert_eq!((b.read(ICSCR), b.hclk()), (0x00FF_3080, 8 * MHZ));
}

/// RM section 8.5.4: PLLMUL 00 is x2 and 01 x3, and PLLSRC 10 the HSI. DS table
/// 5-18: the PLL locks after 15 µs, typical.
#[test]
fn the_pll_doubles_or_triples_the_hsi() {
    for (mul, hz) in [(0b00, 48 * MHZ), (0b01, 72 * MHZ)] {
        let mut b = bench();
        hsi(&mut b, 4);
        b.shared.clocks.flash_latency_set(2).unwrap();
        b.write(PLLCFGR, mul << 2 | 0b10);
        b.write(CR, HSION | PLLON);
        b.write(CFGR, PLL);
        b.wait(Time::from_us(14));
        assert_eq!((b.read(CR) & PLLRDY, b.hclk()), (0, 24 * MHZ));
        b.wait(Time::from_us(1));
        assert_eq!((b.read(CR) & PLLRDY, b.hclk()), (PLLRDY, hz));
    }
}

/// RM section 8.5.4: PLLSRC 11 is the HSE.
#[test]
fn the_pll_triples_the_hse() {
    let mut b = bench();
    b.shared.clocks.flash_latency_set(2).unwrap();
    b.write(PLLCFGR, 0b0111);
    assert!(b.refuses(CR, HSION | PLLON), "without the HSE");
    b.write(CR, HSION | HSEON | PLLON);
    b.write(CFGR, PLL);
    b.wait(Time::from_us(2_015));
    assert_eq!(b.hclk(), 72 * MHZ);
}

/// RM section 8.5.4: PLLSRC 00 is no clock and 01 reserved, and so is PLLMUL
/// 11. The section does not list PLLMUL 10.
#[test]
fn the_pll_needs_a_clock_and_a_factor() {
    let mut b = bench();
    hsi(&mut b, 4);
    assert!(b.refuses(CR, HSION | PLLON), "PLLSRC at 00");
    for value in [0b01, 0b1010, 0b1110, 1 << 4] {
        assert!(b.refuses(PLLCFGR, value), "{value:#07b}");
    }
}

/// DS table 5-18: the PLL takes 16 to 24 MHz to double, and 22.12 to 24 MHz to
/// triple. It has no erratum about other inputs than 24 MHz.
#[test]
fn the_pll_takes_the_inputs_of_its_factor() {
    for (mul, takes) in
        [(0b00, [false, false, true, true, true]), (0b01, [false, false, false, true, true])]
    {
        for (fs, takes) in takes.into_iter().enumerate() {
            let mut b = bench();
            hsi(&mut b, fs);
            b.write(PLLCFGR, mul << 2 | 0b10);
            assert_eq!(b.try_write(CR, HSION | PLLON).is_ok(), takes, "PLLMUL {mul}, HSI_FS {fs}");
        }
    }
}

/// PY32F07X Reference Manual V0.2 section 8.1.5: "in the USB module work, you
/// need to select the HSI reference frequency of 16 MHz, PLL multiplication
/// factor of 3, resulting in 48 MHz frequency". PY32F072 Datasheet V1.3 table
/// 5-17 has the PLL take 22.12 MHz at least to triple. The model follows the
/// manual, as the USB device needs it.
#[test]
fn the_pll_of_the_py32f07x_triples_16_mhz_for_the_usb_device() {
    for chip in [py32f071::device(), py32f072::device()] {
        let mut b = bench_with(F040, chip, 24 * MHZ);
        hsi(&mut b, 2);
        b.shared.clocks.flash_latency_set(1).unwrap();
        b.write(PLLCFGR, 0b01 << 2 | 0b10);
        b.write(CR, HSION | PLLON);
        b.write(CFGR, PLL);
        b.wait(Time::from_us(15));
        assert_eq!(b.hclk(), 48 * MHZ);
        b = bench_with(F040, chip, 24 * MHZ);
        b.write(PLLCFGR, 0b01 << 2 | 0b10);
        assert!(b.refuses(CR, HSION | PLLON), "8 MHz");
    }
}

/// RM section 8.5.5: the reset value of HSE_DRV is 11, and 00 is reserved. DS
/// table 5-14: fOSC_IN is 4 to 32 MHz.
#[test]
fn the_hse_takes_a_crystal_of_4_to_32_mhz_without_a_range() {
    for (hz, runs) in [(4 * MHZ, true), (32 * MHZ, true), (3 * MHZ, false), (33 * MHZ, false)] {
        assert_eq!(bench_at(hz).try_write(CR, HSION | HSEON).is_ok(), runs, "{hz} Hz");
    }
    let mut b = bench();
    b.write(ECSCR, 0x0003_0000);
    assert!(b.refuses(CR, HSION | HSEON), "HSE_DRV at 00");
}

/// DS table 5-14: tSU(HSE) is 1.8 ms at 4 MHz and 2 ms at 32 MHz, typical, with
/// HSE_STARTUP at 00.
#[test]
fn a_crystal_starts_in_the_datasheets_time() {
    assert_eq!((F040.hse_start_up)(4 * MHZ), Time::from_us(1_800));
    assert_eq!((F040.hse_start_up)(32 * MHZ), Time::from_us(2_000));
    let mut b = bench();
    b.write(ECSCR, 0x0003_0003 | 0b01 << 3);
    assert!(b.refuses(CR, HSION | HSEON), "HSE_STARTUP at 01");
}

/// RM section 8.5.1: "When HSEON is cleared, HSERDY is cleared after 6 HSE
/// clock cycles", which are 250 ns at 24 MHz.
#[test]
fn hserdy_falls_six_cycles_of_the_hse_after_hseon() {
    let mut b = bench();
    b.write(CR, HSION | HSEON);
    b.wait(Time::from_ms(2));
    assert_eq!(b.read(CR) & HSERDY, HSERDY);
    b.write(CR, HSION);
    b.wait(Time::from_ns(125));
    assert_eq!(b.read(CR) & HSERDY, HSERDY);
    b.wait(Time::from_ns(125));
    assert_eq!(b.read(CR) & HSERDY, 0);
}

/// RM section 8.5.1: ADC_DIV, bits 22 and 21. The PY32F030 has them reserved.
#[test]
fn rcc_cr_has_the_adcs_divider() {
    let mut b = bench();
    b.write(CR, HSION | 0b11 << 21);
    assert_eq!(b.read(CR), HSION | HSIRDY | 0b11 << 21);
    assert!(super::bench().refuses(CR, HSION | 0b11 << 21));
}

/// The Chinese Reference Manual V0.4 section 8.5.3: MCOSEL 1000 is HCLK, 1001
/// PCLK, and the others above no clock. V0.2 lists only those up to 0111.
#[test]
fn mco_can_carry_hclk_and_pclk() {
    let b = bench();
    let output = |cfgr| b.rcc.output(cfgr, &b.shared).unwrap();
    // SYSCLK over MCOPRE.
    let sysclk = |pre: u32| output(pre << 28 | 0b0001 << 24);
    // HPRE by 4 and PPRE by 2.
    let of = |mcosel: u32| output(0b1001 << 8 | 0b100 << 12 | mcosel << 24);
    assert_eq!([0b1000, 0b1001].map(of), [2, 3].map(sysclk));
    assert_eq!([0b1010, 0b1111].map(of), [None, None]);
}

/// RM section 8.5.3: MCOSEL's bit 27, which the PY32F030 has reserved.
#[test]
fn the_py32f030_has_three_bits_of_mcosel() {
    assert!(super::bench().refuses(CFGR, 0b1000 << 24));
}

/// AN1034E V1.7 section 11: "The HCLK division HPRE register bits cannot be
/// switched from 8 to 1-7, otherwise the clock will hang."
#[test]
fn hpre_from_8_to_1_to_7_is_refused() {
    let mut b = bench();
    b.write(CFGR, 0b1000 << 8);
    for hpre in 1..8 {
        assert!(b.refuses(CFGR, hpre << 8), "{hpre}");
    }
    b.write(CFGR, 0);
    b.write(CFGR, 0b0111 << 8);
}

/// What the errata found on a whole PY32F040 say, after `act`.
fn errata(act: impl FnOnce(&mut crate::testing::Bench)) -> Vec<&'static str> {
    let config = Config::new(py32f040::device());
    let mut b = crate::testing::Bench::with(config, 0x4002_1000);
    b.mcu.sim.allow(FindingKind::Erratum);
    act(&mut b);
    b.mcu.sim.findings().iter().map(|finding| finding.by).collect()
}

/// AN1034E V1.7 section 11: "Division through RCC_CR->HSIDIV is not supported."
#[test]
fn a_division_by_hsidiv_is_a_finding() {
    let found = errata(|b| {
        b.set(CR, HSION | 0b001 << 11);
    });
    assert_eq!(found, ["a division of the HSI (RCC_CR HSIDIV)"]);
}

/// AN1034E V1.7 section 11: with an APB prescaler of n above 1, n + 2 NOPs are
/// "required to be added before performing read and write operations on the
/// module registers" after its reset.
#[test]
fn an_early_access_after_a_reset_with_an_apb_prescaler_is_a_finding() {
    for (cycles, found) in [(4, 1), (5, 0)] {
        let found_errata = errata(|b| {
            b.set(CFGR, 0b100 << 12).set(0x3C, 1).at(100).set(APBRSTR1, 1).set(APBRSTR1, 0);
            b.at(100 + cycles).mcu.read(0x4000_0000, Size::Word).unwrap(); // TIM2_CR1
        });
        assert_eq!(found_errata.len(), found, "{cycles} cycles");
    }
}
