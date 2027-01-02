//! The RP2350's pins: the pads with their isolation latches, the function
//! select, the SIO's registers for them, and their interrupts.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8.

use microsim_core::chip::BuildError;
use microsim_core::peripheral::Reset;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Element, Level};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Config, GPIOS, Mcu, Param, QSPI, Standalone, Stop, USB};

use crate::rp2350::{CLR, SET, XOR, asm, config, fault, in_peripheral, run, unmodelled, with, x};

const RESETS: u32 = 0x4002_0000;
/// The bits of IO_BANK0, IO_QSPI, PADS_BANK0 and PADS_QSPI (table 545).
const IO_BANK0_BIT: u32 = 1 << 6;
const PADS_BANK0_BIT: u32 = 1 << 9;
const BANKS: u32 = IO_BANK0_BIT | 1 << 7 | PADS_BANK0_BIT | 1 << 10;

const IO_BANK0: u32 = 0x4002_8000;
const IO_QSPI: u32 = 0x4003_0000;
const PADS_BANK0: u32 = 0x4003_8000;
const PADS_QSPI: u32 = 0x4004_0000;

const SIO: u32 = 0xD000_0000;
const GPIO_IN: u32 = SIO + 0x04;
const GPIO_HI_IN: u32 = SIO + 0x08;
const GPIO_OUT: u32 = SIO + 0x10;
const GPIO_HI_OUT: u32 = SIO + 0x14;
const GPIO_OE: u32 = SIO + 0x30;
const GPIO_HI_OE: u32 = SIO + 0x34;

/// The bits of a pad's control (table 885), and what it is after reset.
const ISO: u32 = 1 << 8;
const IE: u32 = 1 << 6;
const PUE: u32 = 1 << 3;
const PDE: u32 = 1 << 2;
const AFTER_RESET: u32 = 0x116;
/// The same with the input enabled, and not isolated.
const IN_USE: u32 = 0x56;

/// Functions of a pin (table 677).
const FUNC_SPI: u32 = 1;
const FUNC_UART: u32 = 2;
const FUNC_I2C: u32 = 3;
const FUNC_PWM: u32 = 4;
const FUNC_SIO: u32 = 5;
const NULL: u32 = 31;

/// Bits of a pin's control register (table 683).
const OUTOVER: u32 = 12;
const OEOVER: u32 = 14;

const NOT_IN_PACKAGE: &str = "a pin that the chip's package does not have";

/// The control register of GPIO `pin` in IO_BANK0, and its pad's.
fn ctrl(pin: u32) -> u32 {
    IO_BANK0 + 8 * pin + 4
}

fn pad(pin: u32) -> u32 {
    PADS_BANK0 + 4 * pin + 4
}

/// A chip in a loop, with both banks out of reset.
fn chip_of(config: Config) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(asm!("1: addi a0, a0, 1\nj 1b"), EM_RISCV).unwrap()).unwrap();
    mcu.write(RESETS + CLR, Word, BANKS).unwrap();
    mcu
}

fn chip() -> Standalone {
    chip_of(config())
}

fn rp2350b() -> Standalone {
    chip_of(config().part("RP2350B"))
}

fn write_all(mcu: &mut Standalone, writes: &[(u32, u32)]) {
    for &(addr, value) in writes {
        mcu.write(addr, Word, value).unwrap_or_else(|fault| panic!("{addr:#x}: {fault}"));
    }
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn level(mcu: &Standalone, pin: &str) -> Level {
    mcu.nets().level(mcu.pad(pin).unwrap())
}

/// Give GPIO `pin` the function `function` in the order of the Pico SDK's
/// `gpio_set_function`: the pad's input, the function, and then the isolation.
pub(crate) fn pin_use(mcu: &mut Standalone, pin: u32, function: u32) {
    write_all(mcu, &[(pad(pin), ISO | IN_USE), (ctrl(pin), function), (pad(pin), IN_USE)]);
}

/// Something on the board that is on `pin`.
pub(crate) fn host_add(mcu: &mut Standalone, pin: &str) -> DriverId {
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    let mut bench = mcu.sim.component_build("bench", None).on(rails);
    bench.driver_add(net, Electrical::PLACEHOLDER)
}

/// Have the board drive a pin, and let it take effect.
fn drive(mcu: &mut Standalone, host: DriverId, drive: Drive) -> Result<Stop, Fault> {
    let now = mcu.now();
    mcu.driver_schedule(host, drive, now + Time::from_us(1));
    mcu.advance_to(now + Time::from_us(2))
}

/// Make GPIO1 an output of the SIO that is driven high, and not isolated.
fn gpio1_drive(mcu: &mut Standalone) {
    let writes = [(ctrl(1), FUNC_SIO), (pad(1), IN_USE), (GPIO_OUT, 2), (GPIO_OE, 2)];
    write_all(mcu, &writes);
    assert_eq!(level(mcu, "GPIO1"), Level::High);
}

/// Section 9.8: the pin follows the SIO once it "must be selected on each GPIO
/// (function 5)" and, by section 9.7, its pad is not isolated.
#[test]
fn a_program_blinks_a_pin() {
    let mcu = run(asm!(
        "
        # Take IO_BANK0 and PADS_BANK0 out of reset.
        li a0, 0x40023000
        li a1, 0x240
        sw a1, 0(a0)
        # GPIO25 as the SIO's, with its input enabled, and not isolated.
        li a0, 0x400280cc
        li a1, 5
        sw a1, 0(a0)
        li a0, 0x40038068
        li a1, 0x56
        sw a1, 0(a0)
        # An output.
        li a0, 0xd0000000
        li a1, 1 << 25
        sw a1, 0x38(a0)
        li a2, 6
    1:
        # GPIO_OUT_XOR
        sw a1, 0x28(a0)
        li a3, 100
    2:
        addi a3, a3, -1
        bnez a3, 2b
        addi a2, a2, -1
        bnez a2, 1b
        lw a4, 4(a0)
        j .
        "
    ));
    let levels: Vec<Level> =
        mcu.nets().history(mcu.pad("GPIO25").unwrap()).iter().map(|&(_, level)| level).collect();
    let (low, high) = (Level::Low, Level::High);
    assert_eq!(levels, [low, high, low, high, low, high, low]);
}

/// Section 9.3: "Output buffer is high-impedance", "Input buffer is disabled",
/// "Pulled low" and "Isolation latches are set to latched". "Bank 1 IOs have
/// the same reset state as Bank 0 GPIOs, except for the input enable (IE)
/// resetting to 1, and different pull-up/pull-down states: SCK, SD0 and SD1 are
/// pull-down, but SD2, SD3 and CSn are pull-up."
#[test]
fn after_reset_every_pin_is_isolated_and_only_pulls() {
    let mut mcu = rp2350b();
    for (pin, name) in (0..).zip(GPIOS) {
        assert_eq!(read(&mut mcu, pad(pin)), AFTER_RESET, "{name}");
        assert_eq!(read(&mut mcu, ctrl(pin)), NULL, "{name}");
        assert_eq!(level(&mcu, name), Level::Low, "{name}");
    }
    for (offset, name, control, pulled) in [
        (0x04, "QSPI_SCLK", 0x156, Level::Low),
        (0x08, "QSPI_SD0", 0x156, Level::Low),
        (0x0C, "QSPI_SD1", 0x156, Level::Low),
        (0x10, "QSPI_SD2", 0x15A, Level::High),
        (0x14, "QSPI_SD3", 0x15A, Level::High),
        (0x18, "QSPI_SS", 0x15A, Level::High),
    ] {
        assert_eq!(read(&mut mcu, PADS_QSPI + offset), control, "{name}");
        assert_eq!(level(&mcu, name), pulled, "{name}");
    }
}

/// Table 1683: RPU is 32 to 86 kohm and RPD 36 to 113 kohm, at 3.3 V.
#[test]
fn a_pin_pulls_through_the_resistance_of_the_datasheet() {
    for (param, down, up) in [(Param::Minimum, 36e3, 32e3), (Param::Maximum, 113e3, 86e3)] {
        for (pin, ohms, is_up) in [("GPIO1", down, false), ("QSPI_SS", up, true)] {
            let mut mcu = Standalone::new(config().params(param)).unwrap();
            let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
            let (to, other) = if is_up { (rails.vcc, rails.gnd) } else { (rails.gnd, rails.vcc) };
            let resistance = Resistance::from_ohms(40_000);
            let mut r1 = mcu.sim.component_build("R1", None).on(rails);
            r1.element_add(Element::Resistor { ends: [net, other], resistance });
            let across = |a, b| mcu.sim.voltage(a, b).unwrap().abs();
            let measured = 40_000.0 * across(to, net) / across(net, other);
            assert_eq!(measured.round(), ohms, "{pin}");
        }
    }
}

/// Section 9.7: "when the ISO bit for each pad is set", "the control signals
/// currently presented to that pad are latched until the isolation is
/// disabled".
#[test]
fn an_isolated_pin_does_not_follow_the_sio() {
    let mut mcu = chip();
    // As after reset, but for the function.
    write_all(&mut mcu, &[(ctrl(1), FUNC_SIO), (GPIO_OUT, 2), (GPIO_OE, 2)]);
    assert_eq!(level(&mcu, "GPIO1"), Level::Low, "still pulled down");
    // "At this point the isolation latches will become transparent again".
    write_all(&mut mcu, &[(pad(1) + CLR, ISO)]);
    assert_eq!(level(&mcu, "GPIO1"), Level::High);
    write_all(&mut mcu, &[(pad(1) + SET, ISO), (GPIO_OUT, 0)]);
    assert_eq!(level(&mcu, "GPIO1"), Level::High, "holds its level");
    write_all(&mut mcu, &[(GPIO_OE, 0), (ctrl(1), NULL)]);
    assert_eq!(level(&mcu, "GPIO1"), Level::High, "holds its output enable");
    write_all(&mut mcu, &[(pad(1) + CLR, ISO)]);
    assert_eq!(level(&mcu, "GPIO1"), Level::Low, "pulled down");
}

/// Section 9.7: what is latched "includes the output enable state, output
/// high/low level, and pull-up/pull-down resistor enable", and of the input
/// enable that "the isolation latches for these signals also take a reset value
/// of 0". "The input signal from the pad back into the switched core domain is
/// not isolated."
#[test]
fn an_isolated_pad_keeps_its_pulls_and_its_input_enable() {
    let mut mcu = chip();
    let host = host_add(&mut mcu, "GPIO1");
    write_all(&mut mcu, &[(pad(1), ISO | IE | PUE)]);
    assert_eq!(level(&mcu, "GPIO1"), Level::Low, "still pulled down");
    drive(&mut mcu, host, Drive::High).unwrap();
    assert_eq!(read(&mut mcu, GPIO_IN), 0, "still disabled");
    write_all(&mut mcu, &[(pad(1), IE | PUE)]);
    assert_eq!(read(&mut mcu, GPIO_IN), 2);
    // Isolated with the input enabled, it still shows what the pin does.
    write_all(&mut mcu, &[(pad(1) + SET, ISO), (pad(1) + CLR, IE | PUE)]);
    drive(&mut mcu, host, Drive::Low).unwrap();
    assert_eq!(read(&mut mcu, GPIO_IN), 0);
    drive(&mut mcu, host, Drive::HighZ).unwrap();
    assert_eq!(read(&mut mcu, GPIO_IN), 2, "still pulled up");
}

/// Section 9.7 does not say which signals are latched if they change as ISO is
/// set.
#[test]
fn isolating_a_pad_and_changing_it_at_once_stops_the_run() {
    let mut mcu = chip();
    write_all(&mut mcu, &[(pad(1), IN_USE)]);
    let what = "a write that isolates a pad and changes the rest of its control";
    let written = mcu.write(pad(1), Word, ISO | IE | PUE);
    assert_eq!(unmodelled(written), ("PADS_BANK0".into(), what));
}

/// Section 9.7: "The ISO control bits are not reset by the PADS register block
/// reset driven by the RESETS control registers: resetting the PADS register
/// block returns non-isolated pads to their reset state, but has no effect on
/// isolated pads." Section 9.3: "resetting the PADS and IO registers does not
/// physically return the pad to its reset state" if it is isolated.
#[test]
fn a_reset_of_the_registers_has_no_effect_on_an_isolated_pad() {
    for (isolated, after) in [(true, Level::High), (false, Level::Low)] {
        let mut mcu = chip();
        gpio1_drive(&mut mcu);
        if isolated {
            write_all(&mut mcu, &[(pad(1) + SET, ISO)]);
        }
        let both = IO_BANK0_BIT | PADS_BANK0_BIT;
        write_all(&mut mcu, &[(RESETS + SET, both), (RESETS + CLR, both)]);
        assert_eq!(level(&mcu, "GPIO1"), after);
        assert_eq!(read(&mut mcu, ctrl(1)), NULL);
        let iso = if isolated { ISO } else { 0 };
        assert_eq!(read(&mut mcu, pad(1)), AFTER_RESET & !ISO | iso);
    }
}

/// Section 9.7: the latches are reset by the "RUN pin being asserted low".
/// "Resetting the isolation latch forces the pad to assume its reset state even
/// if it is currently isolated."
#[test]
fn a_reset_of_the_chip_resets_the_latches() {
    let mut mcu = chip();
    gpio1_drive(&mut mcu);
    write_all(&mut mcu, &[(pad(1) + SET, ISO)]);
    mcu.reset(Reset::External).unwrap();
    assert_eq!(level(&mcu, "GPIO1"), Level::Low);
}

/// Table 683: OUTOVER is bits 13 and 12, and OEOVER bits 15 and 14. Each is 0
/// to pass the function's signal on, 1 for its inverse, and 2 and 3 to force it
/// low and high, or off and on.
#[test]
fn the_output_and_its_enable_can_be_overridden() {
    let mut mcu = chip();
    write_all(&mut mcu, &[(pad(1), IE)]);
    for (out, oe, outover, oeover, expected) in [
        (0, 2, 0, 0, Level::Low),
        (0, 2, 1, 0, Level::High),
        (2, 2, 2, 0, Level::Low),
        (0, 2, 3, 0, Level::High),
        (2, 0, 0, 0, Level::Floating),
        (2, 0, 0, 1, Level::High),
        (2, 2, 0, 2, Level::Floating),
        (2, 0, 0, 3, Level::High),
    ] {
        let control = oeover << OEOVER | outover << OUTOVER | FUNC_SIO;
        write_all(&mut mcu, &[(GPIO_OUT, out), (GPIO_OE, oe), (ctrl(1), control)]);
        assert_eq!(level(&mcu, "GPIO1"), expected, "{out} {oe} {outover} {oeover}");
    }
}

/// Table 683: bits 31, 30, 27 to 18 and 11 to 5 are reserved, and by table 885
/// bits 31 to 9 of a pad's control.
#[test]
fn the_reserved_bits_of_a_pins_registers_stay_clear() {
    let mut mcu = chip();
    write_all(&mut mcu, &[(ctrl(1), 0xCFFC_FFFF), (pad(1), 0xFFFF_FFF7)]);
    assert_eq!(read(&mut mcu, ctrl(1)), 0xF01F);
    assert_eq!(read(&mut mcu, pad(1)), 0x1F7);
}

/// Section 9.6.1 describes bus keeper mode, and section 9.6 VOLTAGE_SELECT.
#[test]
fn a_setting_of_a_pad_without_a_model_stops_the_run() {
    let mut mcu = chip();
    let what = "a pad's bus keeper mode, with both pulls enabled";
    let written = mcu.write(pad(1), Word, PUE | PDE);
    assert_eq!(unmodelled(written), ("PADS_BANK0".into(), what));
}

/// Table 677 has the other functions of GPIO0, and table 679 those of
/// QSPI_SCLK, of which 0 is the QMI's. Neither lists 12. Functions 6 to 8 are
/// PIO0 to PIO2.
#[test]
fn a_function_without_a_model_stops_the_run() {
    for (bank, address, what, modelled) in [
        (
            "IO_BANK0",
            ctrl(0),
            "a function of a pin other than the SIO, an SPI, a UART, an I2C, PWM and PIO",
            &[FUNC_SPI, FUNC_UART, FUNC_I2C, FUNC_PWM, 6, 7, 8][..],
        ),
        ("IO_QSPI", IO_QSPI + 0x14, "a function of a pin other than XIP and the SIO", &[0]),
    ] {
        let known =
            |function: &u32| [FUNC_SIO, NULL].contains(function) || modelled.contains(function);
        for function in (0..32).filter(|function| !known(function)) {
            let written = chip().write(address, Word, function);
            assert_eq!(unmodelled(written), (bank.into(), what), "{function}");
        }
    }
    let mut mcu = chip();
    let inverted = mcu.write(ctrl(0), Word, 1 << 16 | FUNC_SIO);
    assert_eq!(unmodelled(inverted).1, "an override of a pin's input");
    for address in [ctrl(0), IO_QSPI + 0x14] {
        let forced = mcu.write(address, Word, 3 << 28 | FUNC_SIO);
        assert_eq!(unmodelled(forced).1, "an override of a pin's interrupt");
    }
}

/// Tables 21, 22 and 29 to 31: bit n of GPIO_OUT and GPIO_OE is GPIOn, and
/// GPIO_HI_OUT and GPIO_HI_OE have GPIO32 to GPIO47 in bits 0 to 15, and
/// QSPI_SCK, QSPI_CSN and QSPI_SD from bit 26 on. Tables 19 and 20: GPIO_IN and
/// GPIO_HI_IN have them in the same bits.
#[test]
fn every_pin_has_its_own_bit_in_the_sio() {
    let mut mcu = rp2350b();
    let gpios = (0..).zip(GPIOS).map(|(pin, name)| (name, ctrl(pin), pad(pin), pin));
    let qspi = [
        ("QSPI_SCLK", 0x14, 0x04, 58),
        ("QSPI_SS", 0x1C, 0x18, 59),
        ("QSPI_SD0", 0x24, 0x08, 60),
        ("QSPI_SD1", 0x2C, 0x0C, 61),
        ("QSPI_SD2", 0x34, 0x10, 62),
        ("QSPI_SD3", 0x3C, 0x14, 63),
    ];
    let qspi = qspi.map(|(name, ctrl, pad, bit)| (name, IO_QSPI + ctrl, PADS_QSPI + pad, bit));
    let pins: Vec<(&str, u32, u32, u32)> = gpios.chain(qspi).collect();
    for &(_, ctrl, pad, _) in &pins {
        write_all(&mut mcu, &[(ctrl, FUNC_SIO), (pad, IN_USE)]);
    }
    write_all(&mut mcu, &[(GPIO_OE, !0), (GPIO_HI_OE, 0xFC00_FFFF)]);
    for &(name, .., bit) in &pins {
        let out = 1_u64 << bit;
        write_all(&mut mcu, &[(GPIO_OUT, out as u32), (GPIO_HI_OUT, (out >> 32) as u32)]);
        for &(other, .., other_bit) in &pins {
            let expected = if other_bit == bit { Level::High } else { Level::Low };
            assert_eq!(level(&mcu, other), expected, "{other} with {name} high");
        }
        assert_eq!(read(&mut mcu, GPIO_IN), out as u32, "{name}");
        assert_eq!(read(&mut mcu, GPIO_HI_IN), (out >> 32) as u32, "{name}");
    }
}

/// Table 17: for each of the outputs' registers there is one that sets bits,
/// one that clears them and one that toggles them. Tables 23 to 28: they are
/// write only.
#[test]
fn the_outputs_can_be_set_cleared_and_toggled() {
    for (register, unused) in [(0x10, 0), (0x14, 0x3FF_0000), (0x30, 0), (0x34, 0x3FF_0000)] {
        let mut mcu = rp2350b();
        let register = SIO + register;
        for (alias, value, expected) in [
            (0x00, 0xF000_00F0 | 0xC0_0000, 0xF000_00F0 | 0xC0_0000 & !unused),
            (0x08, 0x0000_000F, 0xF000_00FF | 0xC0_0000 & !unused),
            (0x10, 0x3000_0030, 0xC000_00CF | 0xC0_0000 & !unused),
            (0x18, 0xF000_000F, 0x3000_00C0 | 0xC0_0000 & !unused),
        ] {
            write_all(&mut mcu, &[(register + alias, value)]);
            assert_eq!(read(&mut mcu, register), expected, "{register:#x} {alias:#x}");
        }
        let written_only = mcu.read(register + 0x08, Word);
        assert_eq!(unmodelled(written_only), ("SIO".into(), "a read of a write-only register"));
    }
}

/// Table 19 has GPIO_IN as 0 after reset, when no pad of the user bank has its
/// input enabled.
#[test]
fn a_pin_whose_input_is_disabled_reads_as_0() {
    let mut mcu = chip();
    let host = host_add(&mut mcu, "GPIO1");
    drive(&mut mcu, host, Drive::High).unwrap();
    assert_eq!(read(&mut mcu, GPIO_IN), 0);
    write_all(&mut mcu, &[(pad(1), IN_USE)]);
    assert_eq!(read(&mut mcu, GPIO_IN), 2);
    write_all(&mut mcu, &[(pad(1) + CLR, IE)]);
    assert_eq!(read(&mut mcu, GPIO_IN), 0);
}

/// Table 1683: VIL is 0.8 V and VIH 2 V at 3.3 V.
#[test]
fn a_pin_between_its_thresholds_is_a_finding() {
    for (volts, expected) in [(0.8, Some(0)), (1.4, None), (2.0, Some(1))] {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", 3.3);
        let net = sim.net_add("HELD");
        sim.source_add(net, rails.gnd, volts);
        let id = Mcu::builder("U1", config()).pad("GPIO0", net).rails(rails).build(&mut sim);
        let mut mcu = Standalone { sim, id: id.unwrap(), rails };
        write_all(&mut mcu, &[(RESETS + CLR, BANKS), (pad(0), IN_USE)]);
        assert_eq!(mcu.read(GPIO_IN, Word).ok(), expected, "{volts} V");
    }
}

/// Assert that `result` is a finding of the kind `expected`.
#[track_caller]
fn assert_finding<T: std::fmt::Debug>(result: Result<T, Fault>, expected: FindingKind) {
    match fault(result) {
        ComponentFault::Finding { kind, .. } => assert_eq!(kind, expected),
        other => panic!("no finding: {other:?}"),
    }
}

/// Table 1683 at an IOVDD of 1.8 V: VIL is 0.35 and VIH 0.65 of IOVDD. Tables
/// 884 and 936: a 1 in VOLTAGE_SELECT selects them. Section 9.6: "Pad input
/// threshold are adjusted on a per bank basis", and "Using IOVDD voltages
/// greater than 1.8 V, with the input thresholds set for 1.8 V may result in
/// damage to the chip."
#[test]
fn voltage_select_selects_the_thresholds_for_1v8() {
    let at = |supply: f64, pin: &str, volts: f64| {
        let mut sim = Sim::new();
        let rails = sim.supply_add("VCC", "GND", supply);
        let net = sim.net_add(pin);
        sim.source_add(net, rails.gnd, volts);
        let mut chip = Mcu::builder("U1", config()).pad(pin, net);
        // VREG_AVDD, VREG_VIN and USB_OTP_VDD need more than 1.8 V.
        let supply = sim.net_add("3V3");
        sim.source_add(supply, rails.gnd, 3.3);
        for pin in ["46", "49", "53"] {
            chip = chip.supply(pin, supply);
        }
        let id = chip.rails(rails).build(&mut sim).unwrap();
        let mut mcu = Standalone { sim, id, rails };
        mcu.write(RESETS + CLR, Word, BANKS).unwrap();
        mcu
    };
    for (pin, control, bank, other, data, bit) in [
        ("GPIO0", pad(0), PADS_BANK0, PADS_QSPI, GPIO_IN, 1),
        ("QSPI_SD1", PADS_QSPI + 0x0C, PADS_QSPI, PADS_BANK0, GPIO_HI_IN, 1 << 29),
    ] {
        for (volts, level) in [(0.63, 0), (1.17, bit)] {
            let mut mcu = at(1.8, pin, volts);
            write_all(&mut mcu, &[(control, IN_USE), (bank, 1)]);
            assert_eq!((read(&mut mcu, bank), read(&mut mcu, data) & bit), (1, level), "{pin}");
            // A 0 selects the default ones again, by which it is neither.
            write_all(&mut mcu, &[(bank, 0), (other, 1)]);
            assert_finding(mcu.read(data, Word), FindingKind::UnknownInput);
        }
        assert_finding(at(3.3, pin, 0.0).write(bank, Word, 1), FindingKind::SupplyRange);
    }
}

/// Table 1: the RP2350A has 30 GPIOs, and the RP2350B 48.
#[test]
fn the_rp2350a_has_no_gpio_30() {
    let mut mcu = chip();
    let stopped = [
        ("IO_BANK0", mcu.write(ctrl(30), Word, FUNC_SIO)),
        ("PADS_BANK0", mcu.write(pad(30), Word, IN_USE)),
        ("SIO", mcu.write(GPIO_OUT + 8, Word, 1 << 30)),
        ("SIO", mcu.write(GPIO_HI_OE, Word, 1)),
    ];
    for (peripheral, stopped) in stopped {
        assert_eq!(unmodelled(stopped), (peripheral.into(), NOT_IN_PACKAGE));
    }
    // The boot ROM sets ISO of the pads of all 48, which is set after reset.
    write_all(&mut mcu, &[(pad(30) + SET, 1 << 8)]);
    assert_eq!(mcu.read(pad(30), Word), Ok(0x116));
    // PROC0_INTE3, for GPIO24 to GPIO31: GPIO29 is there, and GPIO30 is not.
    write_all(&mut mcu, &[(IO_BANK0 + 0x260 + 0xC, 1 << 20)]);
    let what = "an interrupt of a pin that has no model, or that the package does not have";
    let stopped = mcu.write(IO_BANK0 + 0x248 + 0xC, Word, 1 << 24);
    assert_eq!(unmodelled(stopped), ("IO_BANK0".into(), what));

    for (part, pin, is_there) in [
        ("RP2350A", "GPIO29", true),
        ("RP2350A", "GPIO30", false),
        ("RP2350B", "GPIO47", true),
        ("RP2350B", "GPIO48", false),
    ] {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let net = sim.net_add("LED");
        let config = config().part(part);
        match Mcu::builder("U1", config).rails(rails).pad(pin, net).build(&mut sim) {
            Ok(_) => assert!(is_there, "{part} {pin}"),
            Err(BuildError::NoSuchPad(pad)) => {
                assert!(!is_there, "{part} {pin}");
                let gpios = if part == "RP2350A" { 30 } else { 48 };
                assert_eq!(pad.pads.len(), 3 + USB.len() + QSPI.len() + gpios);
            }
            Err(other) => panic!("{other}"),
        }
    }
}

/// Table 1322: USBPHY_AS_GPIO of USB_MUXING, which is to "use the usb DP and DM
/// pins as GPIO pins", is 0 after reset. Table 22: they are bits 24 and 25.
#[test]
fn the_usb_pins_are_no_gpios() {
    let mut mcu = chip();
    assert_eq!(read(&mut mcu, GPIO_HI_IN) >> 24 & 3, 0);
    let output = mcu.write(GPIO_HI_OUT, Word, 1 << 24);
    let what = "the USB controller's DP or DM as a GPIO";
    assert_eq!(unmodelled(output), ("SIO".into(), what));
    let fault = PeripheralFault::NoModel { register: Some("USBPHY_DP_CTRL".into()), offset: 4 };
    assert_eq!(in_peripheral(mcu.write(IO_QSPI + 4, Word, 5)), ("IO_QSPI".into(), fault));
    // INTR of IO_QSPI has their levels.
    let what = "an interrupt of a pin that has no model, or that the package does not have";
    assert_eq!(unmodelled(mcu.read(IO_QSPI + 0x218, Word)), ("IO_QSPI".into(), what));
}

const PROC0_INTE0: u32 = IO_BANK0 + 0x248;
const PROC0_INTF0: u32 = IO_BANK0 + 0x260;
const PROC0_INTS0: u32 = IO_BANK0 + 0x278;
const INTR0: u32 = IO_BANK0 + 0x230;
const SUMMARY_SECURE0: u32 = IO_BANK0 + 0x200;

/// GPIO1's bits in INTR0 (table 790).
const LEVEL_LOW: u32 = 1 << 4;
const LEVEL_HIGH: u32 = 1 << 5;
const EDGE_LOW: u32 = 1 << 6;
const EDGE_HIGH: u32 = 1 << 7;

/// Section 9.5: an edge "can be cleared by writing to the INTR register".
/// Section 3.2: IO_IRQ_BANK0 is interrupt 21.
#[test]
fn an_edge_on_a_pin_interrupts_the_core() {
    let mut mcu = with(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        li a0, 0x40023000
        li a1, 0x240
        sw a1, 0(a0)
        # GPIO1's input, not isolated.
        li a0, 0x40038008
        li a1, 0x56
        sw a1, 0(a0)
        # PROC0_INTE0: a rising edge of GPIO1.
        li s0, 0x40028000
        li a1, 0x80
        sw a1, 0x248(s0)
        # MEIEA: interrupts 16 to 31, the window 1, of which 21 is bit 5.
        li a1, 0x200001
        csrs 0xbe0, a1
        li a1, 0x800
        csrw mie, a1
        csrsi mstatus, 8
    1:  addi a5, a5, 1
        j 1b
        .p2align 2
    trap:
        csrr a2, 0xbe4 # MEINEXT
        lw a3, 0x278(s0)
        lw a4, 0x200(s0)
        # Clear the edge in INTR0.
        li a1, 0x80
        sw a1, 0x230(s0)
        lw s1, 0x278(s0)
        j .
        "
    ));
    let host = host_add(&mut mcu, "GPIO1");
    drive(&mut mcu, host, Drive::Low).unwrap();
    mcu.advance_to(Time::from_us(50)).unwrap();
    assert_eq!(x(&mcu, 12), 0, "no interrupt yet");
    drive(&mut mcu, host, Drive::High).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(x(&mcu, 12), 21 << 2);
    assert_eq!(x(&mcu, 13), EDGE_HIGH, "PROC0_INTS0");
    assert_eq!(x(&mcu, 14), 1 << 1, "the summary has GPIO1");
    assert_eq!(x(&mcu, 9), 0, "cleared");
}

/// Section 9.5: "The level interrupts are not latched", "The edge interrupts
/// are stored in the INTR register".
#[test]
fn a_pins_levels_and_edges_are_raw_interrupts() {
    let mut mcu = chip();
    write_all(&mut mcu, &(0..8).map(|pin| (pad(pin), IN_USE)).collect::<Vec<_>>());
    let host = host_add(&mut mcu, "GPIO1");
    let gpio1 = |mcu: &mut Standalone| read(mcu, INTR0) & 0xF0;
    assert_eq!(gpio1(&mut mcu), LEVEL_LOW);
    drive(&mut mcu, host, Drive::High).unwrap();
    assert_eq!(gpio1(&mut mcu), LEVEL_HIGH | EDGE_HIGH);
    drive(&mut mcu, host, Drive::Low).unwrap();
    assert_eq!(gpio1(&mut mcu), LEVEL_LOW | EDGE_HIGH | EDGE_LOW);
    write_all(&mut mcu, &[(INTR0, EDGE_HIGH)]);
    assert_eq!(gpio1(&mut mcu), LEVEL_LOW | EDGE_LOW);
}

/// Tables 778 to 781 and 790 to 813: GPIO47 is in bits 31 to 28 of the sixth
/// register of each kind, and in bit 15 of the second summary. Section 10.6.1:
/// unless ACCESSCTRL says otherwise, an interrupt is a Secure one.
#[test]
fn the_interrupts_of_gpio47_are_in_the_sixth_registers() {
    let mut mcu = rp2350b();
    write_all(&mut mcu, &[(PROC0_INTF0 + 0x14, 1 << 29)]);
    assert_eq!(read(&mut mcu, PROC0_INTS0 + 0x14), 1 << 29);
    let summaries = [0, 4, 8, 12].map(|offset| read(&mut mcu, SUMMARY_SECURE0 + offset));
    assert_eq!(summaries, [0, 1 << 15, 0, 0]);
    write_all(&mut mcu, &[(PROC0_INTF0 + 0x14, 0), (pad(47), IN_USE)]);
    write_all(&mut mcu, &[(PROC0_INTE0 + 0x14, 1 << 28)]);
    assert_eq!(read(&mut mcu, PROC0_INTS0 + 0x14), 1 << 28, "low, as it is pulled down");
}

/// Tables 867 and 873 to 876: the pins of the QSPI bank follow the USB
/// controller's in the registers of IO_QSPI. Section 3.2: IO_IRQ_QSPI is
/// interrupt 23.
#[test]
fn a_pin_of_the_qspi_bank_interrupts_the_core() {
    let mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        li a0, 0x40023000
        li a1, 0x480
        sw a1, 0(a0)
        # QSPI_SS is not isolated. It is pulled up, with its input enabled.
        li a0, 0x40040018
        li a1, 0x5a
        sw a1, 0(a0)
        # PROC0_INTE: QSPI_SS is high.
        li s0, 0x40030000
        li a1, 0x2000
        sw a1, 0x21c(s0)
        li a1, 0x800001
        csrs 0xbe0, a1
        li a1, 0x800
        csrw mie, a1
        csrsi mstatus, 8
        c.nop
        j .
        .p2align 2
    trap:
        csrr a2, 0xbe4 # MEINEXT
        lw a3, 0x224(s0)
        lw a4, 0x200(s0)
        lw a5, 0x204(s0)
        j .
        "
    ));
    assert_eq!(x(&mcu, 12), 23 << 2);
    assert_eq!(x(&mcu, 13), 0x2000, "PROC0_INTS");
    assert_eq!(x(&mcu, 14), 1 << 3, "the summary has QSPI_SS");
    assert_eq!(x(&mcu, 15), 0, "and that of the Non-secure ones nothing");
}

/// The datasheet does not say what the interrupts of a pin are whose input is
/// disabled.
#[test]
fn an_interrupt_of_a_pin_whose_input_is_disabled_stops_the_run() {
    let mut mcu = chip();
    let read = mcu.read(INTR0, Word);
    assert_eq!(unmodelled(read).1, "a read of INTR for a pad with its input disabled");
    write_all(&mut mcu, &[(PROC0_INTE0, EDGE_HIGH)]);
    mcu.advance_to(mcu.now() + Time::from_us(1)).unwrap();
    let read = mcu.read(PROC0_INTS0, Word);
    assert_eq!(unmodelled(read).1, "an interrupt of a pad with its input disabled");
}

/// The wake from dormant mode and the status registers have no model.
#[test]
fn a_register_of_io_bank0_without_a_model_stops_the_run() {
    let mut mcu = chip();
    for (offset, name) in [
        (0x000, "GPIO0_STATUS"),
        (0x220, "IRQSUMMARY_DORMANT_WAKE_SECURE0"),
        (0x2D8, "DORMANT_WAKE_INTE0"),
    ] {
        let fault = PeripheralFault::NoModel { register: Some(name.into()), offset };
        assert_eq!(in_peripheral(mcu.read(IO_BANK0 + offset, Word)), ("IO_BANK0".into(), fault));
    }
}

/// The chip of `revision`, with GPIO1 as an input that is pulled down, which
/// the board drove high and has let go of.
fn released(revision: &str) -> (Standalone, DriverId) {
    let mut mcu = chip_of(config().revision(revision).unwrap());
    let host = host_add(&mut mcu, "GPIO1");
    write_all(&mut mcu, &[(pad(1), IN_USE)]);
    assert_eq!(read(&mut mcu, GPIO_IN), 0, "it was never high");
    drive(&mut mcu, host, Drive::High).unwrap();
    assert_eq!(read(&mut mcu, GPIO_IN), 2);
    drive(&mut mcu, host, Drive::HighZ).unwrap();
    (mcu, host)
}

/// Erratum RP2350-E9, section D.5.1: "The pad pull-down (if enabled) is
/// significantly weaker than the leakage current in this state and therefore
/// isn't strong enough to pull the pad voltage low." It "Affects RP2350 A2",
/// and is "Fixed by RP2350 A3".
#[test]
fn a_pull_down_does_not_get_a_pin_low_again_on_revision_a2() {
    let (mut mcu, _) = released("A3");
    assert_eq!(read(&mut mcu, GPIO_IN), 0);
    let (mut mcu, _) = released("A2");
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
        mcu.read(GPIO_IN, Word)
    else {
        panic!("no finding")
    };
    assert_eq!((kind, by), (FindingKind::UnknownInput, "the SIO's GPIO_IN"));
}

/// Section D.5.1: "disabling the input enable will reset (remove) the leakage",
/// and "driving / pulling the pad input low with a low impedance source of 8.2
/// kohm or less will overcome the erroneous leakage".
#[test]
fn the_leakage_ends_when_the_input_is_disabled_or_the_pin_is_driven_low() {
    let (mut mcu, _) = released("A2");
    write_all(&mut mcu, &[(pad(1) + CLR, IE)]);
    mcu.advance_to(mcu.now() + Time::from_us(1)).unwrap();
    write_all(&mut mcu, &[(pad(1) + SET, IE)]);
    assert_eq!(read(&mut mcu, GPIO_IN), 0);
    let (mut mcu, host) = released("A2");
    drive(&mut mcu, host, Drive::Low).unwrap();
    assert_eq!(read(&mut mcu, GPIO_IN), 0);
}

/// Table 13 has the four aliases for atomic access of the banks' registers.
#[test]
fn a_pins_registers_have_atomic_access() {
    let mut mcu = chip();
    write_all(&mut mcu, &[(ctrl(1) + XOR, NULL ^ FUNC_SIO), (pad(1) + XOR, ISO | IE)]);
    assert_eq!(read(&mut mcu, ctrl(1)), FUNC_SIO);
    assert_eq!(read(&mut mcu, pad(1)), IN_USE);
}
