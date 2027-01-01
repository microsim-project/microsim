//! Tests of a clock that is driven into XIN, on a whole chip whose registers
//! the test reads and writes, as a debugger would. Quotes, sections and tables
//! are of RP2040-datasheet build 4c5ccacb2c2f.

use microsim_arm::mcu::Standalone;
use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Rails, Square};
use microsim_core::units::Frequency;

use crate::tests::{config, release, rom_with};

const CTRL: u32 = 0x4002_4000;
const STATUS: u32 = 0x4002_4004;
const STARTUP: u32 = 0x4002_400C;
const CLK_REF_CTRL: u32 = 0x4000_8030;
const CLK_SYS_CTRL: u32 = 0x4000_803C;
const PLL_SYS: u32 = 0x4002_8000;

const ENABLE: u32 = 0xFAB_AA0;
const DISABLE: u32 = 0xD1E_AA0;
const STABLE: u32 = 1 << 31;
const ENABLED: u32 = 1 << 12;
/// What FREQ_RANGE of STATUS always reads on an RP2040 B1.
const RANGE: u32 = 1;
/// SRC of CLK_REF_CTRL for xosc_clksrc (table 221).
const REF_FROM_XOSC: u32 = 2;

const MHZ: u64 = 1_000_000;

fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

fn clock(hz: u64, from: Time) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), from))
}

/// A chip whose ROM runs a loop, on a board with an oscillator U2 on XIN, whose
/// supply has `volts`, that has not driven yet.
fn chip_and_u2(volts: f64) -> (Standalone, DriverId) {
    // nop, and a branch back to it.
    let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
    let mut chip = Standalone::new(config(&rom)).unwrap();
    let (net, gnd) = (chip.pad("XIN").unwrap(), chip.rails.gnd);
    let vcc = chip.sim.net_add("VX");
    chip.sim.source_add(vcc, gnd, volts);
    let mut u2 = chip.sim.component_build("U2", None).on(Rails { vcc, gnd });
    let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
    (chip, driver)
}

/// [`chip_and_u2`], with a clock of `hz` on XIN whose first rising edge is at
/// `from`.
fn chip(hz: u64, from: Time) -> (Standalone, DriverId) {
    let (mut chip, driver) = chip_and_u2(3.3);
    chip.sim.drive(driver, clock(hz, from));
    (chip, driver)
}

#[track_caller]
fn write(chip: &mut Standalone, address: u32, value: u32) {
    chip.write(address, Size::Word, value).unwrap();
}

/// The text of the fault that the write raises.
#[track_caller]
fn refusal(chip: &mut Standalone, address: u32, value: u32) -> String {
    chip.write(address, Size::Word, value).unwrap_err().to_string()
}

fn wait(chip: &mut Standalone, time: Time) -> Result<(), String> {
    let until = chip.now() + time;
    chip.advance_to(until).map(|_| ()).map_err(|fault| fault.to_string())
}

/// Start the system PLL at 1500 MHz from 12 MHz, with post dividers of 6 and 2
/// (section 2.18.3).
fn pll_start(chip: &mut Standalone) {
    release(chip, "PLL_SYS");
    write(chip, PLL_SYS + 0x8, 125);
    write(chip, PLL_SYS + 0xC, 6 << 16 | 2 << 12);
    write(chip, PLL_SYS + 0x4, 0x04);
    crate::tests::pll_lock(chip);
}

/// Section 2.16.1: "it is possible to drive an external clock directly into XIN
/// (aka XI), and disable the oscillator circuit. In this mode XIN can be driven
/// at up to 50 MHz". The oscillator is "disabled on chip startup" (section
/// 2.16.2).
///
/// The clock has a period of 20 ns, and its edges are 7 ns after those of a
/// clock from 0 s on.
#[test]
fn the_chip_runs_at_the_edges_of_the_clock_on_xin_with_the_oscillator_disabled() {
    for disable in [false, true] {
        let (mut chip, _) = chip(50 * MHZ, ns(7));
        if disable {
            write(&mut chip, CTRL, DISABLE);
        }
        write(&mut chip, CLK_REF_CTRL, REF_FROM_XOSC);
        assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
        wait(&mut chip, ns(1_000)).unwrap();
        assert_eq!(chip.chip.clock().hz(), 50 * MHZ);
        let cycle = chip.cycles() + 1;
        for edge in cycle..cycle + 10 {
            assert_eq!(chip.time_of_cycle(edge).as_ps() % 20_000, 7_000);
        }
    }
}

/// Section 2.15.2.3: "the on-chip PLLs can be used to synthesise higher
/// frequencies from the XIN input if required".
#[test]
fn a_pll_runs_from_the_clock_on_xin() {
    let (mut chip, driver) = chip(12 * MHZ, ns(0));
    pll_start(&mut chip);
    write(&mut chip, CLK_SYS_CTRL, 1);
    wait(&mut chip, ns(1_000)).unwrap();
    assert_eq!(chip.chip.clock().hz(), 125 * MHZ);
    let running = refusal(&mut chip, CTRL, DISABLE);
    assert!(running.contains("while a PLL runs from it"), "{running}");
    chip.sim.drive(driver, Drive::Low);
    let fault = wait(&mut chip, ns(1_000)).unwrap_err();
    assert!(fault.contains("a change of the clock on XIN while the chip runs from it"), "{fault}");
}

/// Section 1.4.2: "The USB bootloader requires a 12 MHz crystal or 12 MHz clock
/// input". Section 2.16.3: STARTUP "specifies how many clock cycles must be
/// seen from the crystal before it can be used", in multiples of 256.
///
/// The first edge of the clock comes 1 ms after the oscillator is enabled, and
/// the 12,032nd 1,002,583 ns after that.
#[test]
fn an_enabled_oscillator_is_stable_once_the_clock_on_xin_has_made_its_periods() {
    let (mut chip, driver) = chip_and_u2(3.3);
    write(&mut chip, STARTUP, 47);
    let start = chip.now();
    chip.sim.drive(driver, clock(12 * MHZ, start + Time::from_ms(1)));
    write(&mut chip, CTRL, ENABLE);
    assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
    let unstable = refusal(&mut chip, CLK_REF_CTRL, REF_FROM_XOSC);
    assert!(unstable.contains("a crystal oscillator that is not stable"), "{unstable}");
    chip.advance_to(start + ns(2_002_300)).unwrap();
    assert_eq!(chip.read(STATUS, Size::Word), Ok(RANGE));
    chip.advance_to(start + ns(2_002_900)).unwrap();
    assert_eq!(chip.read(STATUS, Size::Word), Ok(STABLE | ENABLED | RANGE));
    pll_start(&mut chip);
    write(&mut chip, CLK_REF_CTRL, REF_FROM_XOSC);
    wait(&mut chip, ns(1_000)).unwrap();
    assert_eq!(chip.chip.clock().hz(), 12 * MHZ);
}

/// Section 2.16.1 has the 50 MHz for a disabled oscillator, and "1 MHz to 15
/// MHz" for a crystal, which is the range that CTRL selects (table 260).
#[test]
fn the_clock_on_xin_is_limited_to_50_mhz_and_with_the_oscillator_enabled_to_15_mhz() {
    let (mut fast, _) = chip(50 * MHZ + 1, ns(0));
    let fault = refusal(&mut fast, CLK_REF_CTRL, REF_FROM_XOSC);
    assert!(fault.contains("a clock on XIN of more than 50 MHz"), "{fault}");
    for (hz, takes) in [(MHZ - 1, false), (MHZ, true), (15 * MHZ, true), (15 * MHZ + 1, false)] {
        let (mut chip, _) = chip(hz, ns(0));
        write(&mut chip, STARTUP, 1);
        assert_eq!(chip.write(CTRL, Size::Word, ENABLE).is_ok(), takes, "{hz} Hz");
    }
}

/// The datasheet does not say what the oscillator's output does as it is
/// enabled or disabled with a clock on XIN, but that "DISABLE may lock-up the
/// chip" (table 260).
#[test]
fn enabling_or_disabling_the_oscillator_under_a_clock_is_a_fault() {
    let (mut chip, _) = chip(12 * MHZ, ns(0));
    write(&mut chip, STARTUP, 1);
    write(&mut chip, CLK_REF_CTRL, REF_FROM_XOSC);
    let enabled = refusal(&mut chip, CTRL, ENABLE);
    assert!(enabled.contains("enabling the crystal oscillator while"), "{enabled}");
    write(&mut chip, CLK_REF_CTRL, 0);
    write(&mut chip, CTRL, ENABLE);
    wait(&mut chip, Time::from_us(30)).unwrap();
    write(&mut chip, CLK_REF_CTRL, REF_FROM_XOSC);
    let disabled = refusal(&mut chip, CTRL, DISABLE);
    assert!(disabled.contains("disabling the crystal oscillator while"), "{disabled}");
}

/// Table 649: with a square wave on XIN, "XOUT floating".
#[test]
fn xout_has_to_be_left_open() {
    let (mut chip, _) = chip(12 * MHZ, ns(0));
    let (rails, xout) = (chip.rails, chip.pad("XOUT").unwrap());
    let driver = {
        let mut u3 = chip.sim.component_build("U3", None).on(rails);
        u3.driver_add(xout, Electrical::PLACEHOLDER)
    };
    chip.sim.drive(driver, Drive::Low);
    let fault = refusal(&mut chip, CLK_REF_CTRL, REF_FROM_XOSC);
    assert!(fault.contains("while XOUT is not left open"), "{fault}");
}

/// Table 649: VIH of XIN is 0.65 IOVDD at least, which is 2.145 V at 3.3 V.
#[test]
fn a_clock_that_does_not_reach_xins_vih_is_a_finding() {
    let findings = |volts| {
        let (mut chip, driver) = chip_and_u2(volts);
        chip.sim.allow(FindingKind::UnknownInput);
        chip.sim.drive(driver, clock(12 * MHZ, ns(0)));
        write(&mut chip, CLK_REF_CTRL, REF_FROM_XOSC);
        chip.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect::<Vec<_>>()
    };
    assert_eq!(findings(2.2), []);
    assert_eq!(findings(2.1), [(FindingKind::UnknownInput, "XIN")]);
}
