//! Tests of the PY32F031's RCC against its Reference Manual V0.6 ("RM") and its
//! Datasheet V1.1 ("DS"), for what differs from the PY32F040's.

use microsim_core::FindingKind;
use microsim_stm32::clocks::Apb;

use super::*;
use crate::py32f031;

fn bench_at(hse: u64) -> Bench {
    bench_with(F031, py32f031::device(), hse)
}

fn bench() -> Bench {
    bench_at(24 * MHZ)
}

/// The whole chip, seen from RCC.
fn chip() -> crate::testing::Bench {
    crate::testing::Bench::with(Config::new(py32f031::device()), 0x4002_1000)
}

/// Set HSI_FS to `fs` with the factory's trim.
fn hsi(b: &mut Bench, fs: usize) {
    b.write(ICSCR, 0x0100_0000 | F031_FACTORY[fs].1);
}

/// RM sections 8.6.1 to 8.6.19. HSIRDY is set as the HSI runs, and RCC_CSR has
/// the flag of the power-on reset.
#[test]
fn registers_start_with_their_reset_values() {
    let mut b = bench();
    assert_eq!(b.read(CR), HSION | HSIRDY);
    for offset in [CFGR, PLLCFGR, CIER, CIFR, CICR, 0x34, APBENR1, 0x40, CCIPR, BDCR] {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
    assert_eq!((b.read(ECSCR), b.read(AHBENR)), (0x0003_0003, 0x0000_0300));
    assert_eq!(b.read(CSR), PWRRSTF);
}

/// RM section 8.6.2: HSI_FS is 001, 8 MHz, after a reset, and HSI_TRIM and
/// LSI_TRIM have the factory's values.
#[test]
fn a_system_reset_puts_the_hsi_back_to_8_mhz() {
    let mut b = bench();
    assert_eq!((b.read(ICSCR), b.hclk()), (0x0100_3100, 8 * MHZ));
    hsi(&mut b, 4);
    assert_eq!(b.hclk(), 24 * MHZ);
    b.reset(Reset::Software);
    assert_eq!((b.read(ICSCR), b.hclk()), (0x0100_3100, 8 * MHZ));
}

/// RM table 4-4: a word each for 4, 8, 16, 22.12 and 24 MHz from 0x1FFF_0F00
/// on, and the LSI's at 0x1FFF_0FB0.
#[test]
fn the_factorys_words_give_the_hsis_frequencies() {
    let mut chip = chip();
    let hz = [4_000_000, 8_000_000, 16_000_000, 22_120_000, 24_000_000];
    for (index, hz) in hz.into_iter().enumerate() {
        let word = chip.mcu.read(0x1FFF_0F00 + 4 * index as u32, Size::Word).unwrap();
        let mut b = bench();
        b.write(ICSCR, 0x0100_0000 | word);
        assert_eq!(b.hclk(), hz);
    }
    assert_eq!(chip.mcu.read(0x1FFF_0FB0, Size::Word), Ok(0x100));
}

/// RM section 8.6.2: a step of HSI_TRIM changes the HSI's frequency by "about
/// 0.1%".
#[test]
fn a_step_of_hsi_trim_changes_the_hsi_by_a_thousandth() {
    let mut b = bench();
    b.write(ICSCR, 0x0100_3101);
    assert_eq!(b.hclk(), 8_008_000);
    b.write(ICSCR, 0x0100_30FF);
    assert_eq!(b.hclk(), 7_992_000);
}

/// RM section 8.6.4: PLLSRC 0 is the HSI and 1 the HSE, and PLLMUL 00 x2 and 01
/// x3. DS table 5-19: the PLL locks after 15 µs, typical.
#[test]
fn the_pll_doubles_or_triples_the_hsi_or_the_hse() {
    for (source, mul, hz) in
        [(0, 0b00, 48 * MHZ), (0, 0b01, 72 * MHZ), (1, 0b00, 48 * MHZ), (1, 0b01, 72 * MHZ)]
    {
        let mut b = bench();
        hsi(&mut b, 4);
        b.shared.clocks.flash_latency_set(2).unwrap();
        b.write(PLLCFGR, mul << 2 | source);
        if source == 1 {
            b.write(CR, HSION | HSEON);
            b.wait(Time::from_ms(2));
        }
        b.write(CR, HSION | PLLON | if source == 1 { HSEON } else { 0 });
        b.write(CFGR, PLL);
        b.wait(Time::from_us(14));
        assert_eq!((b.read(CR) & PLLRDY, b.hclk()), (0, 24 * MHZ));
        b.wait(Time::from_us(1));
        assert_eq!((b.read(CR) & PLLRDY, b.hclk()), (PLLRDY, hz));
    }
}

/// RM section 8.6.4: PLLMUL 10 is "x4 (for test)" and "also used as reserved",
/// and 11 is reserved, as are the other bits.
#[test]
fn the_plls_other_factors_are_reserved() {
    for value in [0b10 << 2, 0b11 << 2, 1 << 1, 1 << 4] {
        assert!(bench().refuses(PLLCFGR, value), "{value:#07b}");
    }
}

/// DS table 5-19: the PLL takes 16 to 24 MHz to double, and 22 to 24 MHz to
/// triple.
#[test]
fn the_pll_takes_the_inputs_of_its_factor() {
    for (mul, takes) in
        [(0b00, [false, false, true, true, true]), (0b01, [false, false, false, true, true])]
    {
        for (fs, takes) in takes.into_iter().enumerate() {
            let mut b = bench();
            hsi(&mut b, fs);
            b.write(PLLCFGR, mul << 2);
            assert_eq!(b.try_write(CR, HSION | PLLON).is_ok(), takes, "PLLMUL {mul}, HSI_FS {fs}");
        }
    }
}

/// DS table 5-15: tSU(HSE) is 1.23 ms at 8 MHz, 1.67 ms at 16 MHz, 0.35 ms at
/// 24 MHz and 0.33 ms at 32 MHz, typical. DS table 5-16: tSU(LSE) is 218.3,
/// 234.2 or 184.7 ms by LSE_DRIVER.
#[test]
fn a_crystal_starts_in_the_datasheets_time() {
    for (mhz, us) in [(8, 1_230), (16, 1_670), (24, 350), (32, 330), (12, 1_450)] {
        assert_eq!((F031.hse_start_up)(mhz * MHZ), Time::from_us(us), "{mhz} MHz");
    }
    let lse = F031.lse_start_up.map(|start_up| start_up(LSE_HZ));
    assert_eq!(lse, [218_300, 218_300, 234_200, 184_700].map(Time::from_us));
}

/// RM section 8.6.17, TIMCLKCTRL: the timers' clock is PCLK with it, and
/// without it twice PCLK if PCLK is divided.
#[test]
fn timclkctrl_has_the_timers_run_on_pclk() {
    const APB_BY_4: u32 = 0b101 << 12;
    let mut b = bench();
    for (cfgr, twice, once) in [(0, 1, 1), (APB_BY_4, 2, 4)] {
        b.write(CFGR, cfgr);
        for (value, divider) in [(0, twice), (TIMCLKCTRL, once), (0, twice)] {
            b.write(CCIPR, value);
            assert_eq!(b.read(CCIPR), value);
            assert_eq!(b.shared.clocks.timer_divider(Apb::One), divider);
        }
    }
}

/// RM sections 8.6.1, 8.6.2 and 8.6.18: the PY32F040's ADC_DIV and the
/// PY32F030's LSI_STARTUP are reserved. LSCOEN is in the drawing of RCC_BDCR
/// alone.
#[test]
fn bits_of_other_chips_are_refused() {
    assert!(bench().refuses(CR, HSION | 0b01 << 21));
    assert!(bench().refuses(ICSCR, 0x0100_3100 | 1 << 26));
    let mut b = chip();
    b.or(0x4002_103C, 1 << 28).or(0x4000_7000, 1 << 8); // PWR_CR1: DBP
    assert!(b.refused(BDCR, LSCOEN).contains("reserved on this chip"));
}

/// AN1038 V1.6: HPRE from 8 to 1 to 7 hangs the clock.
#[test]
fn hpre_from_8_to_1_to_7_is_refused() {
    let mut b = bench();
    b.write(CFGR, 0b1000 << 8);
    assert!((1..8).all(|hpre| b.refuses(CFGR, hpre << 8)));
    b.write(CFGR, 0);
}

/// RM section 6.3.2 and AN1038 V1.6: before Stop mode, firmware switches the
/// system clock to the HSI and the PLL off.
#[test]
fn stop_mode_with_the_pll_on_is_a_finding() {
    let mut b = chip();
    // `ldr r0, =0xE000ED10`, `movs r1, #4`, `str r1, [r0]`, `wfi`, `b .`, after
    // `ldr r2, =2000`, `1: subs r2, #1`, `bne 1b`.
    let words = [
        0x2000_1000_u32,
        0x0800_0009,
        0x3A01_4A03,
        0x4803_D1FD,
        0x6001_2104,
        0xE7FE_BF30,
        2_000,
        0xE000_ED10,
    ];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    b.mcu.sim.allow(FindingKind::Erratum);
    b.set(ICSCR, 0x0100_0000 | F031_FACTORY[4].1);
    b.set(CR, HSION | PLLON);
    b.mcu.advance_to(b.mcu.now() + Time::from_ms(1)).unwrap();
    let found: Vec<_> = b.mcu.sim.findings().iter().map(|finding| finding.by).collect();
    assert_eq!(found, ["Stop mode with the PLL on (RCC_CR PLLON)"]);
}
