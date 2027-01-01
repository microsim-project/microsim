//! What the STM32U595 and STM32U5A5 have more in Stop mode: the larger SRAMs,
//! and the errata of their silicon revisions (ES0553 rev 6).

use super::nrst::nrst_press;
use super::*;
use crate::stm32u595;

/// The bench of [`running_on`] with a U595 of `revision`.
fn of_revision(revision: &str) -> Bench {
    running_on(Config::new(stm32u595::device()).revision(revision).unwrap())
}

/// Whether `result` is a finding that names the section `section` of ES0553.
fn is_finding(result: Result<Stop, Fault>, section: &str) -> bool {
    match result {
        Ok(_) => false,
        Err(fault) => {
            let text = fault.to_string();
            assert!(text.contains(&format!("ES0553 rev 6 section {section}")), "{text}");
            true
        }
    }
}

/// RM0456 rev 7 sections 10.10.2 and 10.10.41: SRAM1PDS1 to SRAM1PDS3 and
/// SRAM3PDS1 to SRAM3PDS8 are in PWR_CR2, and the others in PWR_CR4. Each is
/// for 64 Kbytes.
#[test]
fn pwr_cr4_switches_the_pages_of_the_larger_srams_off_in_stop_mode() {
    let ends = |page: u32| [0x2000_8000, 0x2000_FFFC].map(|addr| addr + (page << 16));
    for (lpms, [cr2, cr4], off) in [
        // SRAM1PDS2, SRAM1PDS4 and SRAM1PDS12.
        (1, [1 << 1, 0], 1),
        (2, [0, 1 << 0], 3),
        (3, [0, 1 << 8], 11),
        // SRAM3PDS1, SRAM3PDS8, SRAM3PDS9 and SRAM3PDS13.
        (0, [1 << 16, 0], 13),
        (1, [1 << 23, 0], 20),
        (2, [0, 1 << 10], 21),
        (3, [0, 1 << 14], 25),
        // SRAM5PDS1 and SRAM5PDS13.
        (2, [0, 1 << 16], 26),
        (3, [0, 1 << 28], 38),
    ] {
        let mut b = of_revision("W");
        b.set(PWR + pwr::WUCR1, 1).set(ISER2, S3WU_IRQ);
        (0..39).flat_map(ends).for_each(|addr| _ = b.set(addr, 7));
        b.set(PWR + pwr::CR2, cr2).set(PWR + pwr::CR4, cr4).stop(lpms).press();
        // Page 12 is SRAM2, whose content Stop 3 keeps with RRSB1 and RRSB2
        // only.
        for page in (0..39).filter(|&page| page != 12) {
            let expected = if page == off { 0 } else { 7 };
            assert_eq!(ends(page).map(|addr| b.read(addr)), [expected; 2], "{page} of Stop {lpms}");
        }
    }
}

/// ES0553 rev 6 section 2.2.10, on revision X only.
#[test]
fn a_reset_in_stop_2_with_a_ram_off_is_a_finding_on_revision_x() {
    for (revision, cr4, strikes) in
        [("X", 1 << 16, true), ("X", 1, true), ("X", 0, false), ("W", 1 << 16, false)]
    {
        let mut b = of_revision(revision);
        b.set(PWR + pwr::CR4, cr4).stop(2);
        assert_eq!(is_finding(nrst_press(&mut b), "2.2.10"), strikes, "{revision} {cr4:#x}");
    }
}

/// ES0553 rev 6 section 2.2.13, on both revisions.
#[test]
fn a_low_power_mode_with_the_prefetch_is_a_finding() {
    const PRFTEN: u32 = 1 << 8;
    for (revision, acr, strikes) in [
        ("X", PRFTEN | 5, true),
        ("W", PRFTEN | 5, true),
        ("W", PRFTEN | 1, false),
        ("W", 5, false),
    ] {
        let mut b = of_revision(revision);
        b.set(FLASH_ACR, acr);
        let result = b.sleep(1);
        if strikes {
            let text = result.unwrap_err().to_string();
            assert!(text.contains("ES0553 rev 6 section 2.2.13"), "{text}");
        } else {
            result.unwrap();
        }
    }
}

/// ES0553 rev 6 does not have what ES0499 rev 12 has for the STM32U575 and
/// STM32U585 of the same revisions in its sections 2.2.5 and 2.2.11.
#[test]
fn stop_2_has_no_erratum_of_the_u585() {
    const ICACHE_CR: u32 = 0x4003_0400;
    for revision in ["X", "W"] {
        let mut b = of_revision(revision);
        b.modify(RCC + rcc::CR, 0, HSI48ON).after(Time::from_us(20)).modify(ICACHE_CR, 0, 1);
        b.sleep(2).unwrap();
    }
}

/// RM0456 rev 7 section 10.7.12: in Stop 2 and Stop 3 mode "the OTG_HS PHY
/// power is switched off by hardware and PA11 [...] and PA12 [...] are strongly
/// pulled-down", unless FORCE_USBPWR is set.
#[test]
fn pa11_and_pa12_are_low_in_stop_2_and_3_without_force_usbpwr() {
    const FORCE_USBPWR: u32 = 1 << 15;
    for (lpms, force, is_low) in [
        (0, 0, false),
        (1, 0, false),
        (2, 0, true),
        (3, 0, true),
        (2, FORCE_USBPWR, false),
        (3, FORCE_USBPWR, false),
    ] {
        let mut b = of_revision("W");
        b.set(PWR + pwr::WUCR1, 1).set(ISER2, S3WU_IRQ).stop(lpms | force);
        let levels = |b: &Bench| ["PA11", "PA12"].map(|pad| b.level(pad));
        let expected = if is_low { Level::Low } else { Level::Floating };
        assert_eq!(levels(&b), [expected; 2], "{lpms} {force:#x}");
        b.press();
        assert_eq!(levels(&b), [Level::Floating; 2], "{lpms} {force:#x}");
    }
}

/// The same in Standby mode. The manual does not say so of Shutdown mode.
#[test]
fn pa11_and_pa12_are_low_in_standby_without_force_usbpwr() {
    for (lpms, is_low) in [(4, true), (4 | 1 << 15, false), (6, false)] {
        let mut b = of_revision("W");
        b.set(PWR + pwr::WUCR1, 1).stop(lpms);
        let levels = |b: &Bench| ["PA11", "PA12"].map(|pad| b.level(pad));
        let expected = if is_low { Level::Low } else { Level::Floating };
        assert_eq!(levels(&b), [expected; 2], "{lpms:#x}");
        b.mcu.drive(b.pa0, Drive::High);
        b.after(Time::from_ms(2));
        assert_eq!(levels(&b), [Level::Floating; 2], "{lpms:#x}");
    }
}
