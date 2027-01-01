//! What the STM32U575 and STM32U585 have more in Stop mode: SRAM3, and the
//! errata of their silicon revisions (ES0499 rev 12).

use super::nrst::nrst_press;
use super::*;
use crate::stm32u585;

/// The bench of [`running_on`] with a U585 of `revision`.
fn of_revision(revision: &str) -> Bench {
    running_on(Config::new(stm32u585::device()).revision(revision).unwrap())
}

/// The section of ES0499 that the finding `result` names, if it is one.
fn section(result: Result<Stop, Fault>) -> Option<String> {
    let text = result.err()?.to_string();
    let (_, section) = text.split_once("ES0499 rev 12 section ").expect("an erratum");
    Some(section.chars().take_while(|&digit| digit == '.' || digit.is_ascii_digit()).collect())
}

/// RM0456 rev 7 section 10.10.2: SRAM3PDS1 to SRAM3PDS8 are bits 16 to 23 of
/// PWR_CR2, and each is for 64 Kbytes. The pages "1 to 8" are content that is
/// kept else, in Stop 3 too.
#[test]
fn pwr_cr2_switches_the_pages_of_sram3_off_in_stop_mode() {
    let ends = |page: u32| [0x2004_0000, 0x2004_FFFC].map(|addr| addr + (page << 16));
    for (lpms, off) in [(0, 0), (1, 3), (2, 7), (3, 1), (3, 4)] {
        let mut b = of_revision("U");
        b.set(PWR + pwr::WUCR1, 1).set(ISER2, S3WU_IRQ);
        (0..8).flat_map(ends).for_each(|addr| _ = b.set(addr, 7));
        b.set(PWR + pwr::CR2, 1 << (16 + off)).stop(lpms).press();
        assert_eq!(b.read(PWR + pwr::CR2), 1 << (16 + off));
        for page in 0..8 {
            let expected = if page == off { 0 } else { 7 };
            assert_eq!(ends(page).map(|addr| b.read(addr)), [expected; 2], "{page} of Stop {lpms}");
        }
    }
}

/// RM0456 rev 7 section 10.10.2: with DMA2DRAMPDS, bit 10 of PWR_CR2, the SRAM
/// of the DMA2D is off in Stop modes. Its CLUTs are unknown after that.
#[test]
fn dma2drampds_has_the_dma2d_lose_its_cluts_in_stop_mode() {
    const CLUT: u32 = 0x4002_B400;
    for (cr2, is_kept) in [(0, true), (1 << 11, true), (1 << 10, false)] {
        let mut b = of_revision("U");
        b.modify(RCC + rcc::AHB1ENR, 0, 1 << 18).set(CLUT, 5);
        b.set(PWR + pwr::CR2, cr2).stop(1).press();
        assert_eq!(b.mcu.read(CLUT, Size::Word).is_ok(), is_kept, "{cr2:#x}");
        b.set(CLUT, 6);
        assert_eq!(b.read(CLUT), 6);
    }
}

/// Stop mode during a transfer is not covered by the manual.
#[test]
fn stop_mode_during_a_transfer_of_the_dma2d_is_refused() {
    const DMA2D: u32 = 0x4002_B000;
    let mut b = of_revision("U");
    b.modify(RCC + rcc::AHB1ENR, 0, 1 << 18);
    // DMA2D_OMAR, DMA2D_NLR with many pixels, DMA2D_AMTCR, and DMA2D_CR.
    b.set(DMA2D + 0x3C, 0x2001_0000).set(DMA2D + 0x44, 100 << 16 | 1);
    b.set(DMA2D + 0x4C, 0xFF01).set(DMA2D, 0b011 << 16 | 1);
    let fault = b.sleep(1).unwrap_err().to_string();
    assert!(fault.contains("the DMA2D"), "{fault}");
}

/// ES0499 rev 12 section 2.2.22, on revision W only. SRAM3's pages are RAMs
/// too.
#[test]
fn a_reset_in_stop_2_with_a_ram_off_is_a_finding_on_revision_w() {
    for (revision, cr2, strikes) in [
        ("X", 1 << 16, false),
        ("W", 1 << 16, true),
        ("W", 1 << 10, true),
        ("W", 0, false),
        ("U", 1 << 16, false),
    ] {
        let mut b = of_revision(revision);
        b.set(PWR + pwr::CR2, cr2).stop(2);
        let found = section(nrst_press(&mut b));
        assert_eq!(found.as_deref(), strikes.then_some("2.2.22"), "{revision} {cr2:#x}");
    }
}

/// ES0499 rev 12 section 2.2.5: "If PLL2, PLL3, HSI48, or SHSI is activated
/// when entering Stop 2 or Stop 3 mode". Table 3: on revisions X and W.
#[test]
fn stop_2_with_a_clock_that_may_hang_the_chip_is_a_finding() {
    for (revision, clock, lpms, strikes) in [
        ("X", HSI48ON, 2, true),
        ("W", HSI48ON, 2, true),
        ("W", SHSION, 2, true),
        ("U", HSI48ON, 2, false),
        ("W", HSI48ON, 1, false),
        ("W", HSION, 2, false),
    ] {
        let mut b = of_revision(revision);
        b.modify(RCC + rcc::CR, 0, clock).after(Time::from_us(20));
        let found = section(b.sleep(lpms));
        assert_eq!(found.as_deref(), strikes.then_some("2.2.5"), "{revision} {clock:#x} {lpms}");
    }
    for pll in [PLL2ON, PLL3ON] {
        let mut b = of_revision("W");
        b.mcu = to_160_mhz(b.mcu);
        b.set(RCC + rcc::PLL2DIVR, 39).set(RCC + rcc::PLL2CFGR, FROM_MSIS);
        b.set(RCC + rcc::PLL3DIVR, 39).set(RCC + rcc::PLL3CFGR, FROM_MSIS);
        b.modify(RCC + rcc::CR, 0, pll).after(Time::from_us(60));
        assert_eq!(section(b.sleep(2)).as_deref(), Some("2.2.5"), "{pll:#x}");
    }
}

/// ES0499 rev 12 section 2.2.11, on revision X only: "After exiting Stop 2 or
/// Stop 3 mode, the first instruction fetch or data read from a 128-bit ICACHE
/// or DCACHE line is corrupted if that same ICACHE or DCACHE line was the last
/// to access".
#[test]
fn stop_2_with_the_icache_on_is_a_finding_on_revision_x() {
    const ICACHE_CR: u32 = 0x4003_0400;
    for (revision, lpms, strikes) in
        [("X", 2, true), ("X", 1, false), ("W", 2, false), ("U", 2, false)]
    {
        let mut b = of_revision(revision);
        b.modify(ICACHE_CR, 0, 1);
        let found = section(b.sleep(lpms));
        assert_eq!(found.as_deref(), strikes.then_some("2.2.11"), "{revision} Stop {lpms}");
    }
}

/// ES0499 rev 12 section 2.2.26: with the prefetch on, and "Flash latency ≥ 5
/// wait-states", "there is no other workaround than disabling Flash prefetch or
/// reducing Flash latency". Table 3: on revisions X and W.
#[test]
fn a_low_power_mode_with_the_prefetch_is_a_finding() {
    const PRFTEN: u32 = 1 << 8;
    for (revision, acr, strikes) in [
        ("X", PRFTEN | 5, true),
        ("W", PRFTEN | 5, true),
        ("W", PRFTEN | 1, false),
        ("W", 5, false),
        ("U", PRFTEN | 5, false),
    ] {
        let mut b = of_revision(revision);
        b.set(FLASH_ACR, acr);
        let found = section(b.sleep(1));
        assert_eq!(found.as_deref(), strikes.then_some("2.2.26"), "{revision} {acr:#x}");
    }
}
