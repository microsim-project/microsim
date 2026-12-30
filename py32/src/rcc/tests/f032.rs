//! Tests of the PY32F032's RCC against its Reference Manual (Chinese) V0.3
//! ("RM") and its Datasheet V0.11 ("DS"), for what differs from the PY32F031's.

use super::*;
use crate::py32f032;

/// A part of version B.
fn version_b() -> &'static Description {
    Box::leak(Box::new(py32f032::part("PY32F032K28T7-B").unwrap()))
}

fn bench_at(hse: u64) -> Bench {
    bench_with(F032, version_b(), hse)
}

fn bench() -> Bench {
    bench_at(24 * MHZ)
}

/// A whole chip, seen from RCC.
fn chip_of(chip: &'static Description) -> crate::testing::Bench {
    crate::testing::Bench::with(Config::new(chip), 0x4002_1000)
}

/// Set the HSI to the frequency at `index` of [`F032_HSI`].
fn hsi(b: &mut Bench, index: usize) {
    b.shared.clocks.flash_latency_set(3).unwrap();
    b.write(ICSCR, 0x0800_0000 | F032_FACTORY[index].1);
}

/// RM sections 8.7.1 to 8.7.19. HSIRDY is set as the HSI runs, and RCC_CSR has
/// the flag of the power-on reset.
#[test]
fn registers_start_with_their_reset_values() {
    let mut b = bench();
    assert_eq!((b.read(CR), b.read(ICSCR)), (HSION | HSIRDY, 0x0800_8200));
    for offset in [CFGR, PLLCFGR, ECSCR, CIER, CIFR, CICR, 0x34, APBENR1, 0x40, CCIPR, BDCR] {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
    assert_eq!((b.read(AHBENR), b.read(CSR)), (0x0000_0300, PWRRSTF));
}

/// RM section 8.7.2: HSI_FS 000 is 8 MHz, 010 24, 011 32, 100 48, 110 64 and
/// 111 72, and 001 and 101 are reserved. The factory's trims are at 0x1FFF_1100
/// to 0x1FFF_1118.
#[test]
fn hsi_fs_selects_the_hsis_frequency_on_version_b() {
    let mut whole = chip_of(version_b());
    for (index, (address, mhz)) in [
        (0x1FFF_1100, 8),
        (0x1FFF_110C, 24),
        (0x1FFF_1108, 32),
        (0x1FFF_1110, 48),
        (0x1FFF_1114, 64),
        (0x1FFF_1118, 72),
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(whole.mcu.read(address, Size::Word), Ok(F032_FACTORY[index].1));
        let mut b = bench();
        hsi(&mut b, index);
        assert_eq!(b.hclk(), mhz * MHZ);
    }
    for reserved in [0b001, 0b101] {
        assert!(bench().refuses(ICSCR, 0x0800_8200 | reserved << 16));
    }
}

/// RM section 8.7.2: version A has 8 MHz alone.
#[test]
fn version_a_has_the_hsi_at_8_mhz_alone() {
    let mut b = chip_of(py32f032::device());
    assert_eq!(b.read(ICSCR), 0x0800_8200);
    for hsi_fs in 1..8 {
        b.refused(ICSCR, 0x0800_8200 | hsi_fs << 16);
    }
    chip_of(version_b()).set(ICSCR, 0x0800_8200 | 0b010 << 16);
}

/// RM section 8.7.2: HSI_ABS_TRIMCR trims the HSI's frequency. HSI_TC_TRIMCR,
/// above it, is for the temperature, of which the model has no effect.
#[test]
fn hsi_abs_trimcr_trims_the_hsi() {
    let mut b = bench();
    b.write(ICSCR, 0x0800_8201);
    assert!(b.hclk() > 8 * MHZ);
    b.write(ICSCR, 0x0800_81FF);
    assert!(b.hclk() < 8 * MHZ);
    assert!(b.refuses(ICSCR, 0x0800_9200));
}

/// RM section 8.7.2: a power reset alone resets RCC_ICSCR.
#[test]
fn a_system_reset_keeps_the_hsis_frequency() {
    let mut b = bench();
    hsi(&mut b, 1);
    b.reset(Reset::Software);
    assert_eq!((b.read(ICSCR), b.hclk()), (0x0802_8200, 24 * MHZ));
}

/// RM section 8.7.4: PLLMUL is the factor less 2, up to x18. DS table 5-20: the
/// PLL takes 8 to 24 MHz, gives 48 to 144 MHz, and locks after 50 us. RM
/// section 8.7.1: PLLDIV halves it for SYSCLK, which is up to 72 MHz.
#[test]
fn the_pll_multiplies_by_its_factor_and_plldiv_halves_it() {
    for (index, factor, halved) in [
        (0, 6, false),
        (0, 9, false),
        (0, 12, true),
        (0, 18, true),
        (1, 2, false),
        (1, 3, false),
        (1, 6, true),
    ] {
        let mut b = bench();
        hsi(&mut b, index);
        let input = F032_HSI[index];
        b.write(PLLCFGR, (factor - 2) << 2);
        let cr = HSION | PLLON | if halved { PLLDIV } else { 0 };
        b.write(CR, cr);
        b.write(CFGR, PLL);
        b.wait(Time::from_us(49));
        assert_eq!((b.read(CR) & PLLRDY, b.hclk()), (0, input));
        b.wait(Time::from_us(1));
        let hz = input * u64::from(factor) / if halved { 2 } else { 1 };
        assert_eq!((b.read(CR) & PLLRDY, b.hclk()), (PLLRDY, hz), "x{factor}");
    }
}

/// DS table 5-20, and RM section 8.7.4 for the factors above x18.
#[test]
fn the_pll_is_refused_outside_its_ranges() {
    for (index, factor) in [(0, 2), (0, 5), (1, 7), (2, 2)] {
        let mut b = bench();
        hsi(&mut b, index);
        b.write(PLLCFGR, (factor - 2) << 2);
        assert!(b.refuses(CR, HSION | PLLON | PLLDIV), "x{factor}");
    }
    for value in [17 << 2, 31 << 2, 1 << 1, 1 << 7] {
        assert!(bench().refuses(PLLCFGR, value), "{value:#x}");
    }
}

/// RM section 8.7.4: PLLSRC 1 is the HSE.
#[test]
fn the_pll_multiplies_the_hse() {
    let mut b = bench_at(8 * MHZ);
    b.shared.clocks.flash_latency_set(3).unwrap();
    b.write(PLLCFGR, 7 << 2 | PLLSRC);
    b.write(CR, HSION | HSEON);
    b.wait(Time::from_ms(2));
    b.write(CR, HSION | HSEON | PLLON);
    b.write(CFGR, PLL);
    b.wait(Time::from_us(50));
    assert_eq!(b.hclk(), 72 * MHZ);
}

/// RM section 8.7.3: MCOPRE is four bits, 0xxx for 1 and 1000 to 1111 for 2 to
/// 256, and HPRE 0xxx for 1. The model takes 0 alone of those for 1.
#[test]
fn hpre_and_mcopre_from_1_to_7_are_refused() {
    let mut b = bench();
    for value in 1..8 {
        assert!(b.refuses(CFGR, value << 8), "HPRE {value}");
        assert!(b.refuses(CFGR, value << 28), "MCOPRE {value}");
    }
    for (code, divisor) in (8..16).zip([2, 4, 8, 16, 64, 128, 256, 512]) {
        b.write(CFGR, code << 8);
        assert_eq!(b.hclk(), 8 * MHZ / divisor);
    }
    b.write(CFGR, 0b1111 << 28);
}

/// DS table 5-16: tSU(HSE) is 1.8 ms at 4 MHz, 1.9 ms at 8 MHz, 0.4 ms at 16
/// MHz, 0.55 ms at 24 MHz and 0.45 ms at 32 MHz, typical. DS table 5-17:
/// tSU(LSE) is 600, 500, 700 or 500 ms by LSE_DRIVER.
#[test]
fn a_crystal_starts_in_the_datasheets_time() {
    for (mhz, us) in [(4, 1_800), (8, 1_900), (16, 400), (24, 550), (32, 450)] {
        assert_eq!((F032.hse_start_up)(mhz * MHZ), Time::from_us(us), "{mhz} MHz");
    }
    let lse = F032.lse_start_up.map(|start_up| start_up(LSE_HZ));
    assert_eq!(lse, [600, 500, 700, 500].map(Time::from_ms));
}

/// RM section 8.7.5: HSE_DRV and LSE_DRIVER at 00 are the weakest drives.
#[test]
fn the_crystals_run_with_their_drives_at_00() {
    let mut b = chip_of(py32f032::device());
    b.or(0x4002_103C, 1 << 28).or(0x4000_7000, 1 << 8); // PWR_CR1: DBP
    let ends = ["PF0", "PF1"].map(|pad| b.mcu.pad(pad).unwrap());
    crystal_add(&mut b.mcu.sim, ends, b.mcu.rails.gnd, 24 * MHZ, Some(Time::from_ms(1)));
    b.set(CR, HSION | HSEON);
    b.at(8_000 * 4);
    assert_ne!(b.read(CR) & HSERDY, 0);
    let mut b = bench();
    b.shared.dbp = true;
    b.write(BDCR, LSEON);
    assert!(b.refuses(ECSCR, LSE_DRIVER), "while the LSE is on");
    b.wait(Time::from_ms(600));
    assert_ne!(b.read(BDCR) & LSERDY, 0);
}

/// RM sections 8.7.1, 8.7.17 and 8.7.18: what the model does not have.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    b.shared.dbp = true;
    assert!(b.refuses(CR, HSION | HSIKERON));
    assert!(b.refuses(BDCR, IWDGSEL));
    for hsediv in [0b00, 0b10] {
        assert!(b.refuses(BDCR, hsediv << 10 | RTCSEL_HSE));
    }
    for shift in [30, 22, 11] {
        assert!(b.refuses(CCIPR, 0b01 << shift), "bit {shift}");
    }
}

/// RM section 8.7.17: LPTIM1SEL is bits 17 and 16: 00 PCLK, 01 the LSI, 11 the
/// LSE, and 10 is reserved.
#[test]
fn lptim1sel_is_in_bits_17_and_16() {
    let mut b = bench();
    for value in [0b01 << 16, 0b11 << 16, 0] {
        b.write(CCIPR, value);
        assert_eq!(b.read(CCIPR), value);
    }
    assert!(b.refuses(CCIPR, 0b10 << 16));
    assert!(b.refuses(CCIPR, 0b01 << 18), "the PY32F031's");
}

/// RM section 8.7.19: "hardware sets LSION" as LSECSSON is set.
#[test]
fn lsecsson_switches_the_lsi_on() {
    let mut b = bench();
    b.shared.dbp = true;
    b.write(BDCR, LSEON);
    b.wait(Time::from_ms(600));
    assert_eq!(b.read(CSR) & LSION, 0);
    let security = b.try_write(BDCR, LSEON | LSECSSON);
    assert_eq!(security, Ok(()));
    assert_eq!(b.read(CSR) & LSION, LSION);
}
