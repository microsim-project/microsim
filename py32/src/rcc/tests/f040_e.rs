//! Tests of the PY32F040-E's RCC against its Reference Manual V0.2 ("RM"), for
//! what differs from the PY32F040's.

use microsim_core::FindingKind;
use microsim_stm32::clocks::Apb;

use super::*;
use crate::py32f040_e;

const APB_BY_4: u32 = 0b101 << 12;

fn bench() -> Bench {
    bench_with(F040_E, py32f040_e::device(), 24 * MHZ)
}

/// The whole chip, seen from RCC.
fn chip() -> crate::testing::Bench {
    crate::testing::Bench::with(Config::new(py32f040_e::device()), 0x4002_1000)
}

/// RM sections 8.5.1 to 8.5.19. Section 8.5.16 has SYSCFGEN set in RCC_APBENR2,
/// where Puya's SVD has 0. No hardware test has settled it.
#[test]
fn registers_start_with_their_reset_values() {
    let mut b = bench();
    assert_eq!(b.read(CR), HSION | HSIRDY);
    for offset in [CFGR, PLLCFGR, CIER, CIFR, CICR, 0x34, APBENR1, 0x40, CCIPR, BDCR] {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
    assert_eq!((b.read(ECSCR), b.read(AHBENR)), (0x0003_0003, 0x0000_0300));
    // Section 8.5.19: 0x0800_0000.
    assert_eq!(b.read(CSR), PWRRSTF);
}

/// RM section 8.5.15, TIMDIV_EN: the timers' clock is PCLK with it, and without
/// it twice PCLK if PCLK is divided.
#[test]
fn timdiv_en_has_the_timers_run_on_pclk() {
    let mut b = bench();
    for (cfgr, twice, once) in [(0, 1, 1), (APB_BY_4, 2, 4)] {
        b.write(CFGR, cfgr);
        for (value, divider) in [(0, twice), (TIMDIV_EN, once), (0, twice)] {
            b.write(APBENR1, value);
            assert_eq!(b.read(APBENR1), value);
            assert_eq!(b.shared.clocks.timer_divider(Apb::One), divider);
        }
    }
}

/// RM section 8.5.15 has TIMDIV_EN where the PY32F040 has RTCAPBEN, and no bit
/// for the RTC. Section 28.4.2: RTC_CRL is 0x0020 after reset.
#[test]
fn the_rtcs_registers_need_no_clock_enabled() {
    assert_eq!(chip().mcu.read(0x4000_2804, Size::Word), Ok(0x20));
}

/// RM sections 8.5.1 and 8.5.18 have these, and Puya's header for the chip does
/// not. No hardware test has settled it.
#[test]
fn what_puyas_header_does_not_have_is_refused() {
    for (offset, value) in [(CR, HSION | 0b001 << 11), (CR, HSION | HSEON | CSSON)] {
        let Err(PeripheralFault::Unmodelled { what }) = bench().try_write(offset, value) else {
            panic!("{value:#x} is not refused");
        };
        assert!(what.contains("Puya's header"), "{what}");
    }
    let mut b = chip();
    b.or(0x4002_103C, 1 << 28).or(0x4000_7000, 1 << 8); // PWR_CR1: DBP
    assert!(b.refused(BDCR, LSECSSON).contains("Puya's header"));
}

/// RM section 6.3.1: before Stop mode, "software needs to switch the system
/// clock" from the PLL or the HSE to the HSI.
#[test]
fn stop_mode_on_the_pll_is_a_finding() {
    let mut b = chip();
    // Waits for SWS in RCC_CFGR, then sets SLEEPDEEP and sleeps:
    // `ldr r0, =0x40021008`, `1: ldr r1, [r0]`, `lsrs r1, #3`, `beq 1b`,
    // `ldr r0, =0xE000ED10`, `movs r1, #4`, `str r1, [r0]`, `wfi`, `b .`.
    let words = [
        0x2000_1000_u32,
        0x0800_0009,
        0x6801_4804,
        0xD0FC_08C9,
        0x2104_4803,
        0xBF30_6001,
        0xBF00_E7FE,
        0x4002_1008,
        0xE000_ED10,
    ];
    let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
    b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    b.mcu.sim.allow(FindingKind::Erratum);
    b.set(ICSCR, LSI_TRIM_RESET | F040_FACTORY[4].1).set(PLLCFGR, 0b10);
    b.mcu.write(0x4002_2000, Size::Word, 0x701).unwrap(); // FLASH_ACR
    b.set(CR, HSION | PLLON).set(CFGR, PLL);
    b.mcu.advance_to(b.mcu.now() + Time::from_us(100)).unwrap();
    let found: Vec<_> = b.mcu.sim.findings().iter().map(|finding| finding.by).collect();
    assert_eq!(found, ["Stop mode with the PLL or the HSE as the system clock (RCC_CFGR SWS)"]);
}
