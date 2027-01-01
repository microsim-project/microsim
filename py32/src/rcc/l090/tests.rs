//! Tests of the PY32L090's RCC against its Reference Manual (Chinese) V0.2
//! ("RM") and its Datasheet V1.4 ("DS"), on whole chips.

use microsim_arm::mcu::NMI_LINE;
use microsim_core::FindingKind;
use microsim_core::sim::Stop;
use microsim_core::sim::net::{Drive, DriverId, Electrical};
use microsim_loader::Segment;

use super::*;
use crate::testing::{Bench, crystal_add};
use crate::{Config, py32l090};

const BASE: u32 = 0x4002_1000;
const GPIOA: u32 = 0x5000_0000;
const PWR_CR1: u32 = 0x4000_7000;
const FLASH_ACR: u32 = 0x4002_2000;
const IOPENR: u32 = 0x34;
const APBENR1: u32 = 0x3C;
const MHZ: u64 = 1_000_000;
const LSE_HZ: u64 = 32_768;
/// RCC's interrupt line: RM table 10-2.
const RCC_IRQ: u32 = 4;

/// OSC_IN and OSC_OUT, and OSC32_IN and OSC32_OUT: DS table 3-2.
const HSE_PADS: [&str; 2] = ["PA9", "PA10"];
const LSE_PADS: [&str; 2] = ["PA6", "PA7"];

const fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// RCC_BDCR as it is after power-on, for writes that leave the trim alone.
const BDCR_RESET: u32 = 0x0200_2800;

/// The stack's top, the reset vector and the NMI's, both of which run `wfi` and
/// `b` back to it.
const SLEEPS: [u32; 4] = [0x2000_1000, 0x0800_000D, 0x0800_000D, 0xE7FD_BF30];

/// The chip with PWR's clock on and DBP set, and two wait states.
fn bench() -> Bench {
    let mut b = Bench::with(Config::new(py32l090::device()), BASE);
    let data = SLEEPS.iter().flat_map(|word| word.to_le_bytes()).collect();
    b.mcu.load(&[Segment { addr: 0x0800_0000, data }]).unwrap();
    b.set(APBENR1, 1 << 28).or(PWR_CR1, 1 << 8).or(FLASH_ACR, 2);
    b
}

/// Put a crystal on `pads` that starts in `start_up`, or in the datasheet's
/// time. U2, whose output this returns, can short its input to ground.
fn crystal(b: &mut Bench, pads: [&str; 2], hz: u64, start_up: Option<Time>) -> DriverId {
    let ends = pads.map(|pad| b.mcu.pad(pad).unwrap());
    let rails = b.mcu.rails;
    crystal_add(&mut b.mcu.sim, ends, rails.gnd, hz, start_up);
    let mut u2 = b.mcu.sim.component_build("U2", None).on(rails);
    u2.driver_add(ends[0], Electrical::PLACEHOLDER)
}

/// The same with an HSE of `hz`, on and ready after 100 us.
fn with_hse(hz: u64, cr: u32) -> (Bench, DriverId) {
    let mut b = bench();
    let short = crystal(&mut b, HSE_PADS, hz, Some(us(100)));
    b.set(CR, HSION | HSEON | cr);
    wait(&mut b, us(110));
    assert_ne!(b.read(CR) & HSERDY, 0);
    (b, short)
}

/// The same with an LSE, on and ready after 100 us, and `bdcr` set after that.
fn with_lse(bdcr: u32) -> (Bench, DriverId) {
    let mut b = bench();
    let short = crystal(&mut b, LSE_PADS, LSE_HZ, Some(us(100)));
    let on = BDCR_RESET & !LSEEN | LSEEN_ON;
    b.set(BDCR, on);
    wait(&mut b, us(110));
    assert_ne!(b.read(BDCR) & LSERDY, 0);
    b.set(BDCR, on | bdcr);
    (b, short)
}

#[track_caller]
fn wait(b: &mut Bench, time: Time) {
    let until = b.mcu.now() + time;
    assert_eq!(b.mcu.advance_to(until), Ok(Stop::Deadline));
}

fn hz(b: &Bench) -> u64 {
    b.mcu.chip.clock().hz()
}

/// The system clock that SWS says, and HCLK's frequency.
fn clock(b: &mut Bench) -> (u32, u64) {
    ((b.read(CFGR) & SWS) >> SWS.trailing_zeros(), hz(b))
}

/// RM sections 6.4.1 to 6.4.19. HSIRDY is set as the HSI runs, and RCC_CSR has
/// the flag of the power-on reset. Section 6.4.16 has SYSCFGEN set in
/// RCC_APBENR2 and Puya's SVD does not.
#[test]
fn registers_start_with_their_reset_values() {
    let mut b = Bench::with(Config::new(py32l090::device()), BASE);
    assert_eq!((b.read(CR), b.read(ICSCR)), (HSION | HSIRDY, 0x0100_1100));
    for offset in [CFGR, PLLCFGR, ECSCR, CIER, CIFR, CICR, IOPENR, APBENR1, 0x40, CCIPR] {
        assert_eq!(b.read(offset), 0, "{offset:#x}");
    }
    assert_eq!(b.read(BDCR), BDCR_RESET);
    assert_eq!((b.read(AHBENR), b.read(CSR)), (SLEEP_ENABLES, 1 << 27));
}

/// RM section 6.4.2: HSI_FS 000, 001 and 111 are 8 MHz, 010 16, 011 22.12, 100
/// 24, 101 48 and 110 64. The factory's trims are at 0x1FFF_1E04 to
/// 0x1FFF_1E18.
#[test]
fn hsi_fs_selects_the_hsis_frequency() {
    let khz = [8_000, 8_000, 16_000, 22_120, 24_000, 48_000, 64_000, 8_000];
    for (hsi_fs, khz) in (0..).zip(khz) {
        let mut b = bench();
        let trim = b.mcu.read(0x1FFF_1E04, Size::Word).unwrap();
        b.set(ICSCR, hsi_fs << 13 | trim);
        assert_eq!(hz(&b), khz * 1000, "{hsi_fs:03b}");
        assert_eq!(b.read(ICSCR), ICSCR_ONE | hsi_fs << 13 | trim);
    }
}

/// RM section 6.4.2: a step of HSI_TRIMCR changes the HSI's frequency by about
/// 0.1 %. Bits 12 to 9 are the coarse trim, which has no model.
#[test]
fn hsi_trimcr_trims_the_hsi_in_steps_of_a_thousandth() {
    let mut b = bench();
    b.set(ICSCR, 0x1101);
    assert_eq!(hz(&b), 8_008_000);
    b.set(ICSCR, 0x10FF);
    assert_eq!(hz(&b), 7_992_000);
    assert!(b.refused(ICSCR, 0x1300).contains("coarse trim"));
}

/// RM section 6.4.2: after a system reset, the hardware switches the HSI to 8
/// MHz.
#[test]
fn a_system_reset_puts_the_hsi_back_at_8_mhz() {
    let mut b = bench();
    b.set(ICSCR, 0b100 << 13 | 0x1100);
    assert_eq!(hz(&b), 24 * MHZ);
    b.system_reset();
    assert_eq!((b.read(ICSCR), hz(&b)), (0x0100_1100, 8 * MHZ));
}

/// RM section 6.4.1: HSIDIV divides the HSI by 1 to 128 for HSISYS. Section
/// 6.4.3: HPRE divides by 1 to 512, without 32.
#[test]
fn hsidiv_and_hpre_divide_the_system_clock() {
    let mut b = bench();
    for shift in 0..8 {
        b.set(CR, HSION | shift << 11);
        assert_eq!(hz(&b), (8 * MHZ) >> shift);
    }
    b.set(CR, HSION);
    for (code, divider) in (8..).zip([2, 4, 8, 16, 64, 128, 256, 512]) {
        b.set(CFGR, code << 8);
        assert_eq!(hz(&b), 8 * MHZ / divider);
    }
    for reserved in 1..8 {
        assert!(b.refused(CFGR, reserved << 8).contains("HPRE"));
        assert!(b.refused(CFGR, reserved << 28).contains("MCOPRE"));
    }
}

/// RM section 6.4.3: SW 101 is the MSI, and sections 6.3.2 and 6.4.1 have
/// MSIDIV divide it by 1 to 128. DS table 5-23: it has 2 MHz, and tStab(MSI) is
/// 6 us.
#[test]
fn the_msi_is_a_system_clock_of_2_mhz() {
    let mut b = bench();
    b.set(CR, HSION | MSION).set(CFGR, MSI);
    wait(&mut b, us(5));
    assert_eq!((b.read(CR) & MSIRDY, clock(&mut b)), (0, (HSISYS, 8 * MHZ)));
    wait(&mut b, us(2));
    assert_eq!((b.read(CR) & MSIRDY, clock(&mut b)), (MSIRDY, (MSI, 2 * MHZ)));
    for shift in 0..8 {
        b.set(CR, HSION | MSION | shift);
        assert_eq!(hz(&b), (2 * MHZ) >> shift);
    }
    b.set(CR, MSION);
    wait(&mut b, us(10));
    assert_eq!(b.read(CR), MSION | MSIRDY, "the HSI can be off");
    assert!(b.refused(CR, 0).contains("MSION"));
}

/// RM section 6.4.1: HSIRDY goes low 3 cycles of the HSI after HSION is
/// cleared, and MSIRDY 3 cycles after MSION.
#[test]
fn a_stopped_oscillator_is_ready_for_3_more_of_its_cycles() {
    let mut b = bench();
    b.set(CR, HSION | MSION);
    wait(&mut b, us(10));
    b.set(CR, HSION);
    assert_ne!(b.read(CR) & MSIRDY, 0);
    wait(&mut b, us(2));
    assert_eq!(b.read(CR) & MSIRDY, 0);
    // On HSE/4, whose cycles are of 1 us, at which the HSI has made 8.
    let (mut b, _) = with_hse(4 * MHZ, 0);
    b.set(CFGR, HSE | 0b1001 << 8);
    wait(&mut b, us(3));
    b.set(CR, HSEON);
    assert_ne!(b.read(CR) & HSIRDY, 0);
    wait(&mut b, us(1));
    assert_eq!(b.read(CR) & HSIRDY, 0);
}

/// RM section 6.4.4: PLLMUL is the factor less 2, up to x18. DS table 5-25: the
/// PLL takes 8 to 24 MHz, gives 48 to 72 MHz, and locks in 20 us.
#[test]
fn the_pll_multiplies_the_hsi_by_its_factor() {
    for (hsi_fs, mhz, factor) in [(0, 8, 6), (0, 8, 9), (2, 16, 4), (4, 24, 2), (4, 24, 3)] {
        let mut b = bench();
        b.set(ICSCR, hsi_fs << 13 | 0x1100).set(PLLCFGR, (factor - 2) << 2);
        b.set(CR, HSION | PLLON).set(CFGR, PLL);
        wait(&mut b, us(19));
        assert_eq!((b.read(CR) & PLLRDY, hz(&b)), (0, mhz * MHZ));
        wait(&mut b, us(2));
        let hz = mhz * u64::from(factor) * MHZ;
        assert_eq!((b.read(CR) & PLLRDY, clock(&mut b)), (PLLRDY, (PLL, hz)), "x{factor}");
    }
}

/// DS table 5-25, and RM section 6.4.4 for the factors above x18 and for a
/// change while the PLL is on.
#[test]
fn the_pll_is_refused_outside_its_ranges() {
    for (hsi_fs, factor, what) in
        [(0, 5, "PLL output outside"), (0, 10, "PLL output outside"), (5, 2, "PLL input outside")]
    {
        let mut b = bench();
        b.set(ICSCR, hsi_fs << 13 | 0x1100).set(PLLCFGR, (factor - 2) << 2);
        let text = b.refused(CR, HSION | PLLON);
        assert!(text.contains(what), "{text}");
    }
    let mut b = bench();
    for value in [17 << 2, 31 << 2, 1 << 1, 1 << 7] {
        assert!(b.refused(PLLCFGR, value).contains("RCC_PLLCFGR"), "{value:#x}");
    }
    b.set(PLLCFGR, 7 << 2).set(CR, HSION | PLLON);
    assert!(b.refused(PLLCFGR, 6 << 2).contains("while PLLON is set"));
}

/// RM section 6.4.4: PLLSRC 1 is the HSE.
#[test]
fn the_pll_multiplies_the_hse() {
    let (mut b, _) = with_hse(24 * MHZ, 0);
    b.set(PLLCFGR, 1 << 2 | PLLSRC).set(CR, HSION | HSEON | PLLON).set(CFGR, PLL);
    wait(&mut b, us(25));
    assert_eq!(clock(&mut b), (PLL, 72 * MHZ));
    b.set(CR, HSEON | PLLON);
    assert!(b.refused(CR, HSEON).contains("PLLON"));
}

/// DS table 5-20: tSU(HSE) is 2.6 ms at 4 MHz and 6.04 ms at 8 MHz with HSE_DRV
/// at 00, 1.54 ms at 8 MHz and 1.8 ms at 16 MHz with 01, and 0.7 ms at 24 MHz
/// and 0.4 ms at 32 MHz with 10.
#[test]
fn an_hse_crystal_starts_in_the_datasheets_time() {
    for (drv, mhz, time) in [
        (0b00, 4, 2_600),
        (0b00, 8, 6_040),
        (0b01, 8, 1_540),
        (0b01, 16, 1_800),
        (0b10, 24, 700),
        (0b10, 32, 400),
    ] {
        let mut b = bench();
        crystal(&mut b, HSE_PADS, mhz * MHZ, None);
        b.set(ECSCR, drv).set(CR, HSION | HSEON);
        wait(&mut b, us(time - 1));
        assert_eq!(b.read(CR) & HSERDY, 0, "{mhz} MHz");
        wait(&mut b, us(2));
        assert_ne!(b.read(CR) & HSERDY, 0, "{mhz} MHz");
    }
}

/// DS table 5-21: tSU(LSE) is 1.3, 0.6, 0.9 or 0.5 s by LSEDRV. RM section
/// 6.4.18: LSEEN starts the LSE with 0101.
#[test]
fn an_lse_crystal_starts_in_the_datasheets_time() {
    for (drv, ms) in (0..).zip([1_300, 600, 900, 500]) {
        let mut b = bench();
        crystal(&mut b, LSE_PADS, LSE_HZ, None);
        b.set(BDCR, BDCR_RESET & !LSEEN | LSEEN_ON | drv << 3);
        wait(&mut b, Time::from_ms(ms - 1));
        assert_eq!(b.read(BDCR) & LSERDY, 0, "{drv:02b}");
        wait(&mut b, Time::from_ms(2));
        assert_ne!(b.read(BDCR) & LSERDY, 0, "{drv:02b}");
    }
}

/// RM section 6.4.18: LSEEN is 1010 for off and 0101 for on. The model refuses
/// other values.
#[test]
fn lseen_takes_its_two_values_alone() {
    for value in (0..16).filter(|value| ![0b0101, 0b1010].contains(value)) {
        let text = bench().refused(BDCR, BDCR_RESET & !LSEEN | value << 10);
        assert!(text.contains("LSEEN"), "{text}");
    }
}

/// RM section 6.4.18: without PWR_CR1's DBP, RCC_BDCR cannot be written.
#[test]
fn rcc_bdcr_ignores_writes_without_dbp() {
    let mut b = Bench::with(Config::new(py32l090::device()), BASE);
    b.set(BDCR, BDCR_RESET | LSION);
    assert_eq!(b.read(BDCR), BDCR_RESET);
}

/// RM section 6.4.18: LSION is in RCC_BDCR. DS table 5-24: tStab(LSI) is 150
/// us. Section 6.4.3: SW 011 is the LSI.
#[test]
fn the_lsi_starts_in_150_us_and_is_a_system_clock() {
    let mut b = bench();
    b.set(BDCR, BDCR_RESET | LSION).set(CFGR, LSI);
    wait(&mut b, us(149));
    assert_eq!((b.read(BDCR) & LSIRDY, hz(&b)), (0, 8 * MHZ));
    wait(&mut b, us(100));
    assert_ne!(b.read(BDCR) & LSIRDY, 0);
    assert_eq!(clock(&mut b), (LSI, LSE_HZ));
    assert!(b.refused(BDCR, BDCR_RESET).contains("SYSCLK"));
}

/// RM section 6.4.3: SW 001 is the HSE and 100 the LSE. Section 6.4.1: HSEON
/// cannot be cleared while the HSE is the system clock.
#[test]
fn the_crystals_are_system_clocks() {
    let (mut b, _) = with_hse(24 * MHZ, 0);
    b.set(CFGR, HSE);
    wait(&mut b, us(1));
    assert_eq!(clock(&mut b), (HSE, 24 * MHZ));
    assert!(b.refused(CR, HSION).contains("HSEON"));
    let (mut b, _) = with_lse(0);
    b.set(CFGR, LSE);
    wait(&mut b, us(100));
    assert_eq!(clock(&mut b), (LSE, LSE_HZ));
    assert!(b.refused(BDCR, BDCR_RESET).contains("SYSCLK"));
}

/// RM section 6.4.18 has the factory's trim of the LSI at 0x1FFF_1F30. The
/// PY32T090's Reference Manual V0.3 has it at 0x1FFF_1F24, from where Puya's
/// firmware package 0.5.9 writes it to LSI_TRIMCR.
#[test]
fn the_lsis_trim_is_at_both_of_its_documented_addresses() {
    let mut b = bench();
    for address in [0x1FFF_1F24, 0x1FFF_1F30] {
        let trim = b.mcu.read(address, Size::Word).unwrap();
        assert_eq!(trim << 17, BDCR_RESET & 0x1FF << 17, "{address:#x}");
    }
}

/// RM section 6.4.18: a system reset leaves RCC_BDCR. BDRST resets all but
/// LSE_RDYSEL, LSEDRV and LSI_TRIMCR, which only a power-on resets.
#[test]
fn bdrst_resets_the_rtc_domain_but_for_the_trims_and_the_drive() {
    let mut b = bench();
    crystal(&mut b, LSE_PADS, LSE_HZ, Some(us(100)));
    let on = BDCR_RESET & !LSEEN | LSEEN_ON | LSEDRV | LSION;
    b.set(BDCR, on);
    wait(&mut b, us(300));
    b.set(BDCR, on | RTCEN | RTCSEL_LSE | LSCSEL);
    let full = on | RTCEN | RTCSEL_LSE | LSCSEL | LSERDY | LSIRDY;
    b.system_reset();
    assert_eq!(b.read(BDCR), full);
    b.set(APBENR1, 1 << 28).or(PWR_CR1, 1 << 8).set(BDCR, full | BDRST);
    wait(&mut b, us(100));
    assert_eq!(b.read(BDCR), BDCR_RESET | LSEDRV | BDRST);
}

/// RM section 6.4.18: once selected, the RTC's clock cannot be changed but by
/// BDRST.
#[test]
fn rtcsel_is_kept_once_set() {
    let (mut b, _) = with_lse(RTCEN | RTCSEL_LSE);
    let value = b.read(BDCR);
    assert!(b.refused(BDCR, value | RTCSEL_HSE).contains("RTCSEL"));
}

/// RM section 6.4.6 to 6.4.8: a flag for each of the six clocks is set as it
/// becomes ready while its bit in RCC_CIER is, requests RCC's interrupt, and is
/// cleared through RCC_CICR.
#[test]
fn a_ready_clock_sets_its_flag_and_requests_the_interrupt() {
    let mut b = bench();
    crystal(&mut b, HSE_PADS, 24 * MHZ, Some(us(100)));
    crystal(&mut b, LSE_PADS, LSE_HZ, Some(us(100)));
    wait(&mut b, us(1));
    b.set(CIER, READY_FLAGS).set(CFGR, MSI).set(CR, HSION | MSION);
    wait(&mut b, us(10));
    b.set(CR, MSION);
    wait(&mut b, us(10));
    assert_eq!((b.read(CIFR), b.requests(RCC_IRQ)), (MSIRDYF, true));
    b.set(CICR, READY_FLAGS);
    wait(&mut b, us(2));
    assert_eq!((b.read(CIFR), b.requests(RCC_IRQ)), (0, false));
    b.set(PLLCFGR, 1 << 2 | PLLSRC).set(CR, MSION | HSION | HSEON | PLLON);
    b.set(BDCR, BDCR_RESET & !LSEEN | LSEEN_ON | LSION);
    wait(&mut b, us(5));
    assert_eq!(b.read(CIFR), HSIRDYF);
    wait(&mut b, us(300));
    assert_eq!(b.read(CIFR), READY_FLAGS & !MSIRDYF);
    assert!(b.requests(RCC_IRQ));
}

/// RM section 6.3.3.1: a failed HSE is switched off, with the PLL that runs
/// from it, and the HSI is the system clock if it was. CSSF is set and requests
/// the NMI until CSSC.
#[test]
fn a_failed_hse_leaves_the_chip_on_the_hsi() {
    for (sw, mhz) in [(HSE, 24), (PLL, 72)] {
        let (mut b, short) = with_hse(24 * MHZ, CSSON);
        b.set(PLLCFGR, 1 << 2 | PLLSRC).or(BASE + CR, PLLON).set(CFGR, sw);
        wait(&mut b, us(25));
        assert_eq!(clock(&mut b), (sw, mhz * MHZ));
        b.mcu.sim.drive(short, Drive::Low);
        wait(&mut b, us(5));
        assert_eq!(clock(&mut b), (HSISYS, 8 * MHZ));
        assert_eq!(b.read(CR), HSION | HSIRDY | CSSON);
        assert_eq!((b.read(CIFR), b.requests(NMI_LINE)), (CSSC, true));
        b.set(CICR, CSSC);
        wait(&mut b, us(1));
        assert_eq!((b.read(CIFR), b.requests(NMI_LINE)), (0, false));
    }
}

/// RM section 6.3.3.2: a failed LSE is switched off, and the system clock and
/// the RTC's go to the LSI. LSECSSF is set and requests the NMI. Section
/// 6.4.18: LSECSSON has the hardware set LSION, and LSECSSD is set.
#[test]
fn a_failed_lse_leaves_the_system_clock_and_the_rtc_to_the_lsi() {
    let (mut b, short) = with_lse(LSECSSON | RTCEN | RTCSEL_LSE);
    wait(&mut b, us(200));
    assert_ne!(b.read(BDCR) & LSION, 0);
    b.set(CFGR, LSE);
    wait(&mut b, us(100));
    assert_eq!(clock(&mut b), (LSE, LSE_HZ));
    b.mcu.sim.drive(short, Drive::Low);
    wait(&mut b, us(200));
    assert_eq!(clock(&mut b), (LSI, LSE_HZ));
    let rtc = RTCEN | RTCSEL_LSI;
    assert_eq!(b.read(BDCR), BDCR_RESET | LSION | LSIRDY | LSECSSON | LSECSSD | rtc);
    assert_eq!((b.read(CIFR), b.requests(NMI_LINE)), (LSECSSC, true));
}

/// RM section 6.3.3.2 has the LPTIM go on from the LSI too, which the model
/// refuses. Section 6.4.18: LSECSSON needs LSERDY.
#[test]
fn lsecsson_needs_a_ready_lse_and_stays_set() {
    let text = bench().refused(BDCR, BDCR_RESET | LSECSSON);
    assert!(text.contains("before LSERDY"), "{text}");
    let (mut b, _) = with_lse(LSECSSON);
    let on = b.read(BDCR);
    b.set(BDCR, on & !LSECSSON);
    assert_ne!(b.read(BDCR) & LSECSSON, 0);
}

/// RM section 6.4.3 lists MCOSEL, and DS table 3-3 has MCO on AF0 of PA14: 0001
/// is SYSCLK, 0011 the HSI, 0100 the HSE, 0110 the LSI, 1000 HCLK, 1001 PCLK
/// and 1010 the MSI. MCOPRE 1011 divides by 16.
#[test]
fn mco_puts_out_the_clock_that_mcosel_selects() {
    for (select, khz) in [
        (0b0001, 24_000),
        (0b0011, 8_000),
        (0b0100, 24_000),
        (0b1000, 12_000),
        (0b1001, 3_000),
        (0b1010, 2_000),
    ] {
        let (mut b, _) = with_hse(24 * MHZ, MSION);
        b.set(IOPENR, 1);
        let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
        b.mcu.write(GPIOA, Size::Word, moder & !(0b11 << 28) | 0b10 << 28).unwrap();
        b.set(CFGR, 0b1011 << 28 | select << 24 | 0b101 << 12 | 0b1000 << 8 | HSE);
        wait(&mut b, us(50));
        let wave = b.mcu.nets().wave(b.mcu.pad("PA14").unwrap()).clock().unwrap();
        let khz_out = wave.frequency().as_hz() / 1000 / u64::from(wave.divider());
        assert_eq!(khz_out, khz / 16, "{select:04b}");
    }
}

/// RM section 6.4.19: RMVF clears the reset flags, and SFTRSTF is that of a
/// software reset.
#[test]
fn rmvf_clears_the_reset_flags() {
    let mut b = bench();
    b.set(CSR, RMVF).set(CSR, 0);
    assert_eq!(b.read(CSR), 0);
    b.system_reset();
    assert_eq!(b.read(CSR), 1 << 28);
}

/// RM section 6.4.17: LPTIM1SEL is bits 17 and 16 and LPTIM2SEL bits 19 and 18,
/// of which 10 is reserved.
#[test]
fn lptimxsel_has_a_reserved_value() {
    let mut b = bench();
    for value in [0b0101 << 16, 0b1111 << 16, 0] {
        b.set(CCIPR, value);
        assert_eq!(b.read(CCIPR), value);
    }
    for value in [0b10 << 16, 0b10 << 18, 1 << 1, 1 << 10, 1 << 15, 1 << 20] {
        assert!(b.refused(CCIPR, value).contains("reserved"), "{value:#x}");
    }
}

/// RM sections 6.4.1, 6.4.3, 6.4.17 to 6.4.19: what the model does not have is
/// refused by name.
#[test]
fn what_is_not_modelled_is_refused() {
    for (offset, value, what) in [
        (CR, HSION | HSIKERON, "HSIKERON"),
        (CR, 0, ""),
        (CFGR, 0b0010 << 24, "HSI10M"),
        (CFGR, 0b1011 << 24, "HSI10M"),
        (CFGR, 0b110, "a reserved SW"),
        (CCIPR, 0b01 << 30, "ADCSEL"),
        (CCIPR, 0b10 << 30, "ADCSEL"),
        (BDCR, BDCR_RESET | IWDGSEL, "IWDGSEL"),
        (BDCR, BDCR_RESET ^ 1 << 17, "LSI_TRIMCR"),
        (CSR, NRST_FLTDIS, "NRST_FLTDIS"),
    ] {
        let mut b = bench();
        if what.is_empty() {
            // The HSI is the system clock, so HSION stays set.
            b.set(offset, value);
            assert_eq!(b.read(CR), HSION | HSIRDY);
            continue;
        }
        let text = b.refused(offset, value);
        assert!(text.contains(what), "{text}");
    }
    let mut b = bench();
    crystal(&mut b, HSE_PADS, 24 * MHZ, None);
    b.set(ECSCR, 0b01 << 2);
    assert!(b.refused(CR, HSION | HSEON).contains("HSE_RDYSEL"));
}

/// AN1112 V1.1 section 13: PA0 must not change its level while the PLL is the
/// system clock.
#[test]
fn pa0_changing_while_the_pll_is_the_system_clock_is_a_finding() {
    for (pad, runs_from_pll) in [("PA0", true), ("PA0", false), ("PA1", true)] {
        let mut b = bench();
        b.mcu.sim.allow(FindingKind::Erratum);
        let net = b.mcu.pad(pad).unwrap();
        let outside = b.mcu.sim.component_add("bench", None);
        b.mcu.sim.rails_set(outside, b.mcu.rails);
        let driver = b.mcu.nets_mut().driver_add(net, outside, Electrical::PLACEHOLDER);
        b.mcu.drive(driver, Drive::Low);
        b.set(PLLCFGR, 4 << 2).set(CR, HSION | PLLON);
        wait(&mut b, us(25));
        b.mcu.drive(driver, Drive::High);
        wait(&mut b, us(1));
        assert_eq!(b.mcu.sim.findings().len(), 0, "the PLL is not the system clock yet");
        b.set(CFGR, if runs_from_pll { PLL } else { HSISYS });
        wait(&mut b, us(1));
        for drive in [Drive::Low, Drive::High] {
            b.mcu.drive(driver, drive);
            wait(&mut b, us(1));
        }
        let found: Vec<_> = b.mcu.sim.findings().iter().map(|finding| finding.net).collect();
        let expected = if pad == "PA0" && runs_from_pll { vec![Some(net)] } else { vec![] };
        assert_eq!(found, expected, "{pad}");
    }
}
