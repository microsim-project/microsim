//! The causes of a reset and the silicon revision of the LPC55S69, against the
//! user manual, UM11126 rev 2.8, the data sheet, LPC55S6x rev 2.5, and the
//! errata sheet, ES_LPC55S6x rev 2.9.

use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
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

/// Have PLL1 give `m` MHz, and FLASHTIM be that for 150 MHz.
fn pll1_start(b: &mut Bench, m: u32, seli: u32, selp: u32) {
    b.write(SYSCON + 0x400, 11 << 12 | 0x1A);
    // On the 12 MHz FRO: M / 2N x 12 MHz.
    b.write(SYSCON + 0x294, 0);
    b.write(SYSCON + 0x560, 1 << 21 | seli << 4 | selp << 10);
    b.write(SYSCON + 0x568, 3);
    b.write(SYSCON + 0x56C, m);
    b.write(SYSCON + 0x570, 2);
    b.write(PMC + 0xC8, 1 << 10);
    b.wait(Time::from_us(700)).unwrap();
}

/// Table 316: at least 1.0 V for up to 100 MHz, 1.025 V for up to 130 MHz and
/// 1.05 V above that. Table 298: VOUT of DCDC0 is 0.95 V and steps of 25 mV,
/// 1.1 V after reset.
#[test]
fn a_clock_too_fast_for_the_dcdc_voltage_is_a_finding() {
    let findings = |m, seli: u32, selp: u32, vout: u32| {
        let mut b = Bench::new();
        pll1_start(&mut b, m, seli, selp);
        b.0.sim.allow(FindingKind::SpeedGrade);
        b.write(PMC + 0x10, 0x0100_4E68 | vout << 17);
        b.write(SYSCON + 0x284, 2);
        b.findings()
    };
    let by = "a system clock too fast for the voltage of the DC-DC converter";
    let too_fast = [(FindingKind::SpeedGrade, by)];
    // 100, 101, 130 and 131 MHz.
    for (m, seli, selp, enough) in
        [(100, 53, 26, 2), (101, 53, 26, 3), (130, 61, 31, 3), (131, 61, 31, 4)]
    {
        assert_eq!(findings(m, seli, selp, enough), [], "{m} MHz");
        if enough > 2 {
            assert_eq!(findings(m, seli, selp, enough - 1), too_fast, "{m} MHz");
        }
    }
    // Lowering the voltage at the same clock.
    let mut b = Bench::new();
    b.write(PMC + 0x10, 0x0100_4E68 | 2 << 17);
    let fault = b.refusal(PMC + 0x10, 0x0100_4E68 | 1 << 17);
    assert!(fault.contains(by), "{fault}");
}

/// Tables 298 and 300. "The values written to this register should not be
/// changed", but for the voltages that the SDK's power library sets.
#[test]
fn only_the_voltages_of_the_regulators_change() {
    let mut b = Bench::new();
    let [dcdc0, ldopmu] = [PMC + 0x10, PMC + 0x1C];
    assert_eq!([dcdc0, ldopmu].map(|addr| b.read(addr)), [0x010C_4E68, 0x010E_F718]);
    b.write(dcdc0, 0x0114_4E68);
    b.write(ldopmu, 0x010E_FF1E);
    assert_eq!([dcdc0, ldopmu].map(|addr| b.read(addr)), [0x0114_4E68, 0x010E_FF1E]);
    for (addr, value) in
        [(dcdc0, 0x010C_4E69), (dcdc0, 0x0116_4E68), (ldopmu, 0x010E_F738), (ldopmu, 0x000E_F718)]
    {
        Bench::new().refusal(addr, value);
    }
}

/// Data sheet section 3: "Device revision 0A operates at a maximum CPU
/// frequency of up to 100 MHz", and 1B of up to 150 MHz.
#[test]
fn revision_0a_runs_at_up_to_100_mhz() {
    let findings = |name, m, seli: u32, selp: u32| {
        let mut b = Bench::with(config().revision(name).unwrap());
        pll1_start(&mut b, m, seli, selp);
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

const PADRESET: u32 = 1 << 5;

/// Data sheet table 3: "A LOW on this pin resets the device". UM11126 section
/// 4.6.1: "The reset remains asserted until the external reset is released".
#[test]
fn a_low_resetn_holds_the_chip_in_reset() {
    let mut b = Bench::new();
    let pin = b.driver_add("RESETN");
    b.write(AHBCLKDIV, 1);
    b.drive(pin, Drive::Low);
    b.wait(Time::from_us(10)).unwrap();
    assert!(b.0.chip.held_in_reset());
    b.wait(Time::from_ms(1)).unwrap();
    assert!(b.0.chip.held_in_reset());
    b.drive(pin, Drive::HighZ);
    b.wait(Time::from_us(10)).unwrap();
    assert!(!b.0.chip.held_in_reset());
    assert_eq!((b.read(AHBCLKDIV), b.read(AOREG1)), (0, PADRESET));
    assert_eq!(b.findings(), []);
}

/// Data sheet table 4: RESETN is an input with a pull-up after reset, and "can
/// be left unconnected".
#[test]
fn resetn_pulls_itself_up() {
    let mut b = Bench::new();
    b.wait(Time::from_us(10)).unwrap();
    assert_eq!(b.level("RESETN"), Level::High);
    assert!(!b.0.chip.held_in_reset());
}

/// UM11126 section 4.6.1. Section 13.4.13: POR of AOREG1.
#[test]
fn a_resetn_low_from_power_on_extends_the_power_on_reset() {
    let mut b = Bench::new();
    let pin = b.driver_add("RESETN");
    b.drive(pin, Drive::Low);
    b.wait(Time::from_ms(1)).unwrap();
    assert!(b.0.chip.held_in_reset());
    b.drive(pin, Drive::HighZ);
    b.wait(Time::from_us(10)).unwrap();
    assert!(!b.0.chip.held_in_reset());
    assert_eq!(b.read(AOREG1), 1 << 4);
}

/// Data sheet table 3, note 7: "Pulse width of spikes or glitches suppressed by
/// input filter is from 3 ns to 20 ns (simulated value)".
#[test]
fn resetn_filters_short_pulses() {
    let short = (FindingKind::PulseDuration, "the RESETN pin");
    for (ns, resets, finding) in [
        (2, false, None),
        (3, false, None),
        (4, false, Some(short)),
        (19, false, Some(short)),
        (20, true, None),
        (200, true, None),
    ] {
        // Within a cycle of 83 ns, and across an edge.
        for offset in [10, 75] {
            let mut b = Bench::new();
            b.0.sim.allow(FindingKind::PulseDuration);
            let pin = b.driver_add("RESETN");
            b.wait(Time::from_us(10)).unwrap();
            b.write(AHBCLKDIV, 1);
            let start = b.0.time_of_cycle(b.0.cycles() + 20) + Time::from_ns(offset);
            b.drive_at(pin, vec![(start, Drive::Low), (start + Time::from_ns(ns), Drive::HighZ)]);
            b.wait(Time::from_us(10)).unwrap();
            assert!(!b.0.chip.held_in_reset());
            assert_eq!(b.read(AHBCLKDIV), u32::from(!resets), "{ns} ns at {offset}");
            assert_eq!(b.findings(), Vec::from_iter(finding), "{ns} ns at {offset}");
        }
    }
}

#[test]
fn a_resetn_whose_level_nobody_knows_is_a_finding() {
    let mut b = Bench::new();
    let pin = b.driver_add("RESETN");
    b.wait(Time::from_us(10)).unwrap();
    b.drive(pin, Drive::Unknown);
    let fault = b.wait(Time::from_us(10)).unwrap_err().to_string();
    assert!(fault.contains("RESETN"), "{fault}");
}
