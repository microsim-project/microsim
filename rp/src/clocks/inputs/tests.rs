//! Tests of the clock inputs on a whole chip, whose registers the test reads
//! and writes, as a debugger would. Quotes, sections and tables are of
//! RP2040-datasheet build 4c5ccacb2c2f.

use microsim_arm::mcu::Standalone;
use microsim_core::FindingKind;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails, Square};
use microsim_core::units::Frequency;

use crate::tests::{chip_with_xosc, release};

const CLOCKS: u32 = 0x4000_8000;
const CLK_GPOUT0_CTRL: u32 = CLOCKS;
const CLK_GPOUT0_DIV: u32 = CLOCKS + 0x04;
const CLK_REF_CTRL: u32 = CLOCKS + 0x30;
const CLK_REF_DIV: u32 = CLOCKS + 0x34;
const CLK_REF_SELECTED: u32 = CLOCKS + 0x38;
const CLK_SYS_CTRL: u32 = CLOCKS + 0x3C;
const CLK_PERI_CTRL: u32 = CLOCKS + 0x48;
const CLK_USB_CTRL: u32 = CLOCKS + 0x54;
const CLK_ADC_CTRL: u32 = CLOCKS + 0x60;
const CLK_RTC_CTRL: u32 = CLOCKS + 0x6C;
const PLL_USB: u32 = 0x4002_C000;
const UART0: u32 = 0x4003_4000;

/// The control registers of the pins in IO_BANK0 (table 284), and of their
/// pads (table 345).
const GPIO0_CTRL: u32 = 0x4001_4004;
const GPIO20_CTRL: u32 = GPIO0_CTRL + 8 * 20;
const GPIO21_CTRL: u32 = GPIO0_CTRL + 8 * 21;
const GPIO22_CTRL: u32 = GPIO0_CTRL + 8 * 22;
const GPIO20_PAD: u32 = 0x4001_C004 + 4 * 20;

/// ENABLE of a generator without a glitchless multiplexer.
const ENABLE: u32 = 1 << 11;
/// SRC of CLK_REF_CTRL and CLK_SYS_CTRL for the auxiliary source.
const AUX: u32 = 1;
/// AUXSRC of CLK_REF_CTRL and CLK_SYS_CTRL for GPIN0, in place.
const REF_FROM_GPIN0: u32 = 1 << 5;
const SYS_FROM_GPIN0: u32 = 4 << 5;

const MHZ: u64 = 1_000_000;
const CHANGED: &str = "a change of the clock on a pin that a clock generator runs from";

fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

fn clock(hz: u64, from: Time) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), from))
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

/// A chip with its crystal oscillator at 12 MHz, whose clk_sys runs from the
/// ring oscillator, with its pads out of reset, GPIO20 and GPIO22 as clock
/// inputs, and an oscillator U2 on GPIO20, whose supply has `volts`, that has
/// not driven yet.
fn chip_and_u2(volts: f64) -> (Standalone, DriverId) {
    let mut chip = chip_with_xosc();
    release(&mut chip, "IO_BANK0");
    release(&mut chip, "PADS_BANK0");
    write(&mut chip, GPIO20_CTRL, 8);
    write(&mut chip, GPIO22_CTRL, 8);
    let (net, gnd) = (chip.pad("GPIO20").unwrap(), chip.rails.gnd);
    let vcc = chip.sim.net_add("VX");
    chip.sim.source_add(vcc, gnd, volts);
    let mut u2 = chip.sim.component_build("U2", None).on(Rails { vcc, gnd });
    let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
    (chip, driver)
}

/// [`chip_and_u2`], with a clock of `hz` on GPIO20 whose first rising edge is
/// at `from`.
fn chip(hz: u64, from: Time) -> (Standalone, DriverId) {
    let (mut chip, driver) = chip_and_u2(3.3);
    chip.sim.drive(driver, clock(hz, from));
    (chip, driver)
}

/// The rises of `net` from now until `time` later.
fn rises(chip: &mut Standalone, net: NetId, time: Time) -> Vec<Time> {
    let from = chip.now();
    wait(chip, time).unwrap();
    let changes = chip.nets().changes_in(net, from..chip.now());
    changes.filter(|change| change.to == Level::High).map(|change| change.time).collect()
}

/// Section 2.15.2.3: "the reference clock (clk_ref) and the system clock
/// (clk_sys) can be switched to run from the external clocks". Table 224: 4 and
/// 5 in AUXSRC of CLK_SYS_CTRL are clksrc_gpin0 and clksrc_gpin1. Table 280:
/// GPIO20 and GPIO22 have them as their function 8.
///
/// The clock has a period of 80 ns, and its edges are 7 ns after those of a
/// clock from 0 s on.
#[test]
fn the_system_clock_runs_at_the_edges_of_the_clock_on_either_input() {
    for (index, pin) in ["GPIO20", "GPIO22"].into_iter().enumerate() {
        let (mut chip, _) = chip_and_u2(3.3);
        let (rails, net) = (chip.rails, chip.pad(pin).unwrap());
        let mut u3 = chip.sim.component_build("U3", None).on(rails);
        let driver = u3.driver_add(net, Electrical::PLACEHOLDER);
        chip.sim.drive(driver, clock(12_500_000, ns(7)));
        write(&mut chip, CLK_SYS_CTRL, (4 + index as u32) << 5);
        write(&mut chip, CLK_SYS_CTRL, (4 + index as u32) << 5 | AUX);
        wait(&mut chip, ns(1_000)).unwrap();
        assert_eq!(chip.chip.clock().hz(), 12_500_000, "{pin}");
        let cycle = chip.cycles() + 1;
        for edge in cycle..cycle + 10 {
            assert_eq!(chip.time_of_cycle(edge).as_ps() % 80_000, 7_000, "{pin}");
        }
        wait(&mut chip, Time::from_us(10)).unwrap();
    }
}

/// Table 221: 1 in SRC of CLK_REF_CTRL is clksrc_clk_ref_aux, and 1 in AUXSRC
/// is clksrc_gpin0. Table 223: SELECTED has "one decoded bit for each of the
/// clock sources". Table 222: INT, bits 9 and 8 of CLK_REF_DIV, divides it.
#[test]
fn the_reference_clock_runs_from_a_pin_through_its_auxiliary_source() {
    let (mut chip, _) = chip(10 * MHZ, ns(7));
    write(&mut chip, CLK_REF_CTRL, REF_FROM_GPIN0);
    write(&mut chip, CLK_REF_CTRL, REF_FROM_GPIN0 | AUX);
    assert_eq!(chip.read(CLK_REF_SELECTED, Size::Word), Ok(1 << AUX));
    // clk_sys runs from clk_ref.
    wait(&mut chip, ns(500)).unwrap();
    assert_eq!(chip.chip.clock().hz(), 10 * MHZ);
    assert_eq!(chip.time_of_cycle(chip.cycles() + 1).as_ps() % 100_000, 7_000);
    write(&mut chip, CLK_REF_DIV, 2 << 8);
    wait(&mut chip, ns(500)).unwrap();
    assert_eq!(chip.chip.clock().hz(), 5 * MHZ);
}

/// Table 221: 0 in AUXSRC of CLK_REF_CTRL is clksrc_pll_usb, AUXSRC "will
/// glitch when switching", and it has no 3. The USB PLL has 48 MHz (section
/// 2.18.3).
#[test]
fn the_reference_clock_runs_from_the_usb_pll_through_its_auxiliary_source() {
    let (mut chip, _) = chip(10 * MHZ, ns(0));
    let none = refusal(&mut chip, CLK_REF_CTRL, AUX);
    assert!(none.contains("a clock from a PLL that has no output"), "{none}");
    write(&mut chip, PLL_USB + 0x8, 100);
    write(&mut chip, PLL_USB + 0xC, 5 << 16 | 5 << 12);
    write(&mut chip, PLL_USB + 0x4, 0x04);
    crate::tests::pll_lock(&mut chip);
    write(&mut chip, CLK_REF_CTRL, AUX);
    wait(&mut chip, ns(500)).unwrap();
    assert_eq!(chip.chip.clock().hz(), 48 * MHZ);
    let glitch = refusal(&mut chip, CLK_REF_CTRL, REF_FROM_GPIN0 | AUX);
    assert!(glitch.contains("the auxiliary source of clk_ref while it is selected"), "{glitch}");
    // clk_sys would stop with the PLL.
    let stopped = refusal(&mut chip, PLL_USB + 0x4, 0x2D);
    assert!(stopped.contains("a change of the PLL that clk_sys runs from"), "{stopped}");
    write(&mut chip, CLK_REF_CTRL, 0);
    let missing = refusal(&mut chip, CLK_REF_CTRL, 3 << 5 | AUX);
    assert!(missing.contains("an AUXSRC that the generator does not have"), "{missing}");
}

/// Tables 227, 229, 232 and 235: the auxiliary sources of clk_peri have
/// clksrc_gpin0 as 5, and those of clk_usb, clk_adc and clk_rtc as 4.
#[test]
fn the_clocks_of_the_peripherals_run_from_a_pin() {
    let sources = [(CLK_PERI_CTRL, 5), (CLK_USB_CTRL, 4), (CLK_ADC_CTRL, 4), (CLK_RTC_CTRL, 4)];
    for (ctrl, gpin0) in sources {
        let (mut chip, driver) = chip(48 * MHZ, ns(0));
        write(&mut chip, ctrl, ENABLE | gpin0 << 5);
        wait(&mut chip, ns(500)).unwrap();
        // The generator needs the clock, and the other pin has none.
        chip.sim.drive(driver, Drive::Low);
        let fault = wait(&mut chip, ns(500)).unwrap_err();
        assert!(fault.contains(CHANGED), "{ctrl:#x}: {fault}");
        let (mut chip, _) = self::chip(48 * MHZ, ns(0));
        let fault = refusal(&mut chip, ctrl, ENABLE | (gpin0 + 1) << 5);
        assert!(fault.contains(super::NO_CLOCK), "{ctrl:#x}: {fault}");
    }
}

/// Section 4.2.3.1: the UART's bits are timed by UARTCLK, which is clk_peri.
/// At 5 MHz, whose edges are 37 ns after those of a clock from 0 s on, so are
/// the bits.
#[test]
fn a_uart_shifts_at_the_edges_of_the_clock_on_the_pin() {
    let (mut chip, _) = chip(5 * MHZ, ns(37));
    write(&mut chip, CLK_PERI_CTRL, ENABLE | 5 << 5);
    release(&mut chip, "UART0");
    write(&mut chip, GPIO0_CTRL, 2);
    // UARTIBRD, UARTLCR_H for 8 bits and the FIFOs, and UARTCR.
    for (register, value) in [(0x24, 1), (0x2C, 7 << 4), (0x30, 0x301)] {
        write(&mut chip, UART0 + register, value);
    }
    // The line goes high before the first character.
    wait(&mut chip, ns(1_000)).unwrap();
    write(&mut chip, UART0, 0x55);
    let tx = chip.pad("GPIO0").unwrap();
    let rises = rises(&mut chip, tx, Time::from_us(40));
    assert_eq!(rises.len(), 5);
    assert!(rises.iter().all(|time| time.as_ps() % 200_000 == 37_000), "{rises:?}");
}

/// Table 209: 1 in AUXSRC of CLK_GPOUT0_CTRL is clksrc_gpin0. Section 2.15.2.4
/// has it sent there from the pin. Section 2.15.3.2: the generator needs "2
/// cycles of the new source to restart the output".
#[test]
fn a_clock_output_has_the_edges_of_the_clock_on_the_pin() {
    let (mut chip, _) = chip(10 * MHZ, ns(7));
    let out = chip.pad("GPIO21").unwrap();
    write(&mut chip, GPIO21_CTRL, 8);
    write(&mut chip, CLK_GPOUT0_CTRL, ENABLE | 1 << 5);
    let times = rises(&mut chip, out, ns(2_000));
    assert!(times.len() > 10);
    assert!(times.iter().all(|time| time.as_ps() % 100_000 == 7_000), "{times:?}");
    write(&mut chip, CLK_GPOUT0_DIV, 4 << 8);
    wait(&mut chip, ns(1_000)).unwrap();
    let times = rises(&mut chip, out, ns(2_000));
    assert_eq!(times.len(), 5);
    assert!(times.iter().all(|time| time.as_ps() % 100_000 == 7_000), "{times:?}");
}

/// Section 2.15.2.3: "All 3 inputs are limited to 50 MHz".
#[test]
fn a_clock_on_a_pin_of_more_than_50_mhz_is_a_fault() {
    let (mut chip, _) = chip(50 * MHZ, ns(0));
    write(&mut chip, CLK_SYS_CTRL, SYS_FROM_GPIN0 | AUX);
    let (mut chip, _) = self::chip(50 * MHZ + 1, ns(0));
    let fault = refusal(&mut chip, CLK_SYS_CTRL, SYS_FROM_GPIN0 | AUX);
    assert!(fault.contains("of more than 50 MHz"), "{fault}");
}

/// A generator has no clock to run from while the pin has none, has another
/// function or has its pad's input disabled. Section 2.15.6.4 has the function
/// set first. Table 346: IE, bit 6, is "Input enable".
#[test]
fn a_generator_does_not_run_from_a_pin_that_gives_it_no_clock() {
    let run = |chip: &mut Standalone| refusal(chip, CLK_SYS_CTRL, SYS_FROM_GPIN0 | AUX);
    let (mut none, _) = chip_and_u2(3.3);
    assert!(run(&mut none).contains(super::NO_CLOCK));
    let (mut other, _) = chip(10 * MHZ, ns(0));
    write(&mut other, GPIO20_CTRL, 5);
    assert!(run(&mut other).contains("while its pin has another function"));
    let (mut disabled, _) = chip(10 * MHZ, ns(0));
    write(&mut disabled, GPIO20_PAD, 0x12);
    assert!(run(&mut disabled).contains("whose pad has its input disabled"));
    let (mut third, driver) = chip_and_u2(3.3);
    let clock = Square::new(Frequency::from_mhz(10), ns(0)).divided_by(3);
    third.sim.drive(driver, Drive::Clock(clock));
    assert!(run(&mut third).contains(super::NOT_WHOLE));
}

/// The datasheet does not say what becomes of a generator whose clock stops,
/// but for the resus circuit of clk_sys, which has no model.
#[test]
fn a_clock_that_changes_while_a_generator_runs_from_it_is_a_fault() {
    for drive in [Drive::Low, clock(9 * MHZ, ns(0)), clock(10 * MHZ, ns(3))] {
        let (mut chip, driver) = chip(10 * MHZ, ns(0));
        write(&mut chip, CLK_SYS_CTRL, SYS_FROM_GPIN0 | AUX);
        wait(&mut chip, ns(1_000)).unwrap();
        chip.sim.drive(driver, drive);
        let fault = wait(&mut chip, ns(1_000)).unwrap_err();
        assert!(fault.contains(CHANGED), "{drive:?}: {fault}");
    }
    // A write that takes the pin away.
    for (register, value) in [(GPIO20_CTRL, 5), (GPIO20_PAD, 0x12)] {
        let (mut chip, _) = chip(10 * MHZ, ns(0));
        write(&mut chip, CLK_SYS_CTRL, SYS_FROM_GPIN0 | AUX);
        let written = chip.write(register, Size::Word, value).map_err(|fault| fault.to_string());
        let fault = written.and_then(|()| wait(&mut chip, ns(1_000))).unwrap_err();
        assert!(fault.contains(CHANGED), "{register:#x}: {fault}");
    }
}

/// Table 224: SRC of CLK_SYS_CTRL "Selects the clock source glitchlessly, can
/// be changed on-the-fly".
#[test]
fn a_clock_that_nothing_runs_from_may_change() {
    let (mut chip, driver) = chip(10 * MHZ, ns(0));
    write(&mut chip, CLK_SYS_CTRL, SYS_FROM_GPIN0 | AUX);
    wait(&mut chip, ns(1_000)).unwrap();
    write(&mut chip, CLK_SYS_CTRL, SYS_FROM_GPIN0);
    chip.sim.drive(driver, clock(20 * MHZ, ns(0)));
    wait(&mut chip, ns(1_000)).unwrap();
    assert_eq!(chip.chip.clock().hz(), 6_500_000);
    write(&mut chip, CLK_SYS_CTRL, SYS_FROM_GPIN0 | AUX);
    wait(&mut chip, ns(1_000)).unwrap();
    assert_eq!(chip.chip.clock().hz(), 20 * MHZ);
    // Section 2.13.2: after a reset of the chip, "clk_sys is running from
    // clk_ref".
    chip.reset(Reset::External).unwrap();
    chip.sim.drive(driver, Drive::Low);
    wait(&mut chip, ns(1_000)).unwrap();
    assert_eq!(chip.chip.clock().hz(), 6_500_000);
}

/// Table 646: VIH is 2 V at least at an IOVDD of 3.3 V.
#[test]
fn a_clock_that_does_not_reach_vih_is_a_finding() {
    let findings = |volts| {
        let (mut chip, driver) = chip_and_u2(volts);
        chip.sim.allow(FindingKind::UnknownInput);
        chip.sim.drive(driver, clock(10 * MHZ, ns(0)));
        write(&mut chip, CLK_SYS_CTRL, SYS_FROM_GPIN0 | AUX);
        chip.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect::<Vec<_>>()
    };
    assert_eq!(findings(2.1), []);
    assert_eq!(findings(1.9), [(FindingKind::UnknownInput, "GPIN0")]);
}
