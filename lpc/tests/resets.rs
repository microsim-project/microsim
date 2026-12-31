//! The causes of a reset and the silicon revision of the LPC55S69, against the
//! user manual, UM11126 rev 2.8, the data sheet, LPC55S6x rev 2.5, and the
//! errata sheet, ES_LPC55S6x rev 2.9.

use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_lpc::lpc55s69::Standalone;

use crate::bench::{Bench, PMC, SYSCON, config};

const SWR_RESET: u32 = SYSCON + 0x160;
const DEVICE_ID0: u32 = SYSCON + 0xFF8;
const DIEID: u32 = SYSCON + 0xFFC;
const RESETCTRL: u32 = PMC + 0x08;
const AOREG1: u32 = PMC + 0x84;

const SWRRESETENABLE: u32 = 1 << 3;
/// Something that a reset undoes.
const AHBCLKDIV: u32 = SYSCON + 0x380;

/// Section 13.4.13: POR, PADRESET, BODRESET, SYSTEMRESET, WDTRESET and
/// SWRRESET, one for the last reset.
#[test]
fn aoreg1_has_the_cause_of_the_last_reset() {
    let mut b = Bench::new();
    assert_eq!(b.read(AOREG1), 1 << 4);
    for (cause, bit) in [
        (Reset::External, 5),
        (Reset::BrownOut, 6),
        (Reset::Watchdog, 8),
        (Reset::Software, 9),
        (Reset::PowerOn, 4),
    ] {
        b.0.reset(cause).unwrap();
        assert_eq!(b.read(AOREG1), 1 << bit, "{cause:?}");
    }
    assert!(b.refusal(AOREG1, 0).contains("AOREG1"));
    b.0.reset(Reset::WindowWatchdog).unwrap();
    let fault = b.0.read(AOREG1, Size::Word).unwrap_err().to_string();
    assert!(fault.contains("a reset the LPC55S69 cannot have"), "{fault}");
}

/// Table 54: "Write 0x5A00_0001 to generate a software reset. All other values
/// have no effect". Table 297: SWRRESETENABLE.
#[test]
fn swr_reset_resets_the_chip_with_its_key() {
    let mut b = Bench::new();
    b.write(AHBCLKDIV, 1);
    b.write(RESETCTRL, SWRRESETENABLE);
    b.write(SWR_RESET, 0x5A00_0000);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!((b.read(AHBCLKDIV), b.read(RESETCTRL), b.read(AOREG1)), (1, 8, 1 << 4));
    b.write(SWR_RESET, 0x5A00_0001);
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!((b.read(AHBCLKDIV), b.read(RESETCTRL), b.read(AOREG1)), (0, 0, 1 << 9));
    assert!(b.refusal(SWR_RESET, 0x5A00_0001).contains("SWRRESETENABLE"));
}

/// Table 297: the resets by the brown-out detectors and from deep power-down
/// have no model.
#[test]
fn enabling_a_reset_without_a_model_is_a_fault() {
    for bit in [0, 1, 2, 4] {
        assert!(Bench::new().refusal(RESETCTRL, 1 << bit).contains("PMC"), "{bit}");
    }
}

/// Tables 153 and 154.
#[test]
fn syscon_shows_the_silicon_revision() {
    for (name, id, revision) in [("0A", 0x0500_0000, 0), ("1B", 0x5010_00C5, 1)] {
        let mut b = Bench::with(config().revision(name).unwrap());
        assert_eq!((b.read(DEVICE_ID0), b.read(DIEID) & 0xF), (id, revision));
    }
    let mut b = Bench::new();
    assert_eq!(b.read(DIEID) & 0xF, 1, "it is 1B by itself");
    assert!(b.refusal(DIEID, 0).contains("only read"));
    let error = config().revision("1A").unwrap_err().to_string();
    assert!(error.contains("0A") && error.contains("1B"), "{error}");
}

/// Errata sheet section 1: the HLQFP100 is "Device revision 0A or Device
/// revision 1B", and the other packages 1B.
#[test]
fn only_the_hlqfp100_came_as_revision_0a() {
    for (part, builds) in [
        ("LPC55S69JBD100", true),
        ("LPC55S69JBD64", false),
        ("LPC55S69JEV59", false),
        ("LPC55S69JEV98", false),
    ] {
        let config = config().part(part).revision("0A").unwrap();
        assert_eq!(Standalone::new(config).is_ok(), builds, "{part}");
    }
}

/// Data sheet section 3: "Device revision 0A operates at a maximum CPU
/// frequency of up to 100 MHz", and 1B of up to 150 MHz.
#[test]
fn revision_0a_runs_at_up_to_100_mhz() {
    let findings = |name, m, seli: u32, selp: u32| {
        let mut b = Bench::with(config().revision(name).unwrap());
        // FLASHTIM for 150 MHz, and PLL1 on the 12 MHz FRO: M / 2N x 12 MHz.
        b.write(SYSCON + 0x400, 11 << 12 | 0x1A);
        b.write(SYSCON + 0x294, 0);
        b.write(SYSCON + 0x560, 1 << 21 | seli << 4 | selp << 10);
        b.write(SYSCON + 0x568, 3);
        b.write(SYSCON + 0x56C, m);
        b.write(SYSCON + 0x570, 2);
        b.write(PMC + 0xC8, 1 << 10);
        b.wait(Time::from_us(700)).unwrap();
        b.0.sim.allow(FindingKind::SpeedGrade);
        b.write(SYSCON + 0x284, 2);
        b.findings()
    };
    let too_fast = [(FindingKind::SpeedGrade, "a system clock above the chip's highest frequency")];
    // 100 MHz and 101 MHz.
    assert_eq!(findings("0A", 100, 53, 26), []);
    assert_eq!(findings("0A", 101, 53, 26), too_fast);
    assert_eq!(findings("1B", 101, 53, 26), []);
}
