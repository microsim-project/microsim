//! What the pins drive through, measured from outside.

use microsim_arm::mcu::Standalone;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;

use crate::rp2040::{Config, standalone};
use crate::tests::{release, rom, rom_with};

// RP2040-datasheet build 4c5ccacb2c2f tables 344, 283, 287 and 17.
const PAD_GPIO4: u32 = 0x4001_C014;
const GPIO4_CTRL: u32 = 0x4001_4024;
const INTR0: u32 = 0x4001_40F0;
const GPIO_OUT: u32 = 0xD000_0010;
const GPIO_OE: u32 = 0xD000_0020;

/// The control of a pad with the drive strength `strength`, and its input
/// enabled: table 346.
fn control(strength: u32) -> u32 {
    1 << 6 | strength << 4
}

/// Have `chip` drive GPIO4 high, or low, from the SIO.
fn drive(chip: &mut Standalone, high: bool) {
    release(chip, "PADS_BANK0");
    release(chip, "IO_BANK0");
    chip.write(GPIO4_CTRL, Size::Word, 5).unwrap();
    chip.write(GPIO_OUT, Size::Word, u32::from(high) << 4).unwrap();
    chip.write(GPIO_OE, Size::Word, 1 << 4).unwrap();
}

/// The resistance in ohms, rounded, that GPIO4 drives high, or low, through
/// with each strength in turn, while it drives.
fn measured(config: Config, volts: f64, high: bool) -> [f64; 4] {
    let mut chip = standalone(config).unwrap();
    drive(&mut chip, high);
    chip.set_volts(volts);
    let (net, rails) = (chip.pin("GPIO4").unwrap(), chip.rails);
    let ends = [net, if high { rails.gnd } else { rails.vcc }];
    let resistance = Resistance::from_ohms(1_000);
    let mut r1 = chip.sim.build_component("R1", None).on(rails);
    r1.add_element(Element::Resistor { ends, resistance });
    [0, 1, 2, 3].map(|strength| {
        chip.write(PAD_GPIO4, Size::Word, control(strength)).unwrap();
        let [at, vcc] = [net, rails.vcc].map(|net| chip.sim.voltage(net, rails.gnd).unwrap());
        let across_pin = if high { vcc - at } else { at };
        (1_000.0 * across_pin / (vcc - across_pin)).round()
    })
}

/// VOL and VOH over 2, 4, 8 and 12 mA, "depending on setting": RP2040-datasheet
/// build 4c5ccacb2c2f table 646. DRIVE in the pad's register is the setting:
/// table 346.
#[test]
fn a_pin_drives_through_the_resistance_of_its_drive_strength() {
    let config = || Config::new(&rom());
    assert_eq!(measured(config(), 3.3, false), [250.0, 125.0, 63.0, 42.0]);
    assert_eq!(measured(config(), 3.3, true), [340.0, 170.0, 85.0, 57.0]);
}

/// RP2040-datasheet build 4c5ccacb2c2f table 346: DRIVE resets to 1, 4 mA.
#[test]
fn a_test_sets_the_resistance_at_every_strength() {
    let config = Config::new(&rom()).param("ROL(GPIO4)", "40 ohm").unwrap();
    assert_eq!(measured(config, 3.3, false), [40.0; 4]);
}

/// A change of the strength is no edge on the pin. RP2040-datasheet build
/// 4c5ccacb2c2f table 287: bits 16 to 19 of INTR0 are GPIO4's LEVEL_LOW,
/// LEVEL_HIGH, EDGE_LOW and EDGE_HIGH, and writing a 1 clears an edge.
#[test]
fn a_change_of_the_strength_leaves_the_pin_at_its_level() {
    // nop, and a branch back to it.
    let rom = rom_with(&[0xC0, 0x46, 0xFD, 0xE7]);
    let mut chip = standalone(Config::new(&rom)).unwrap();
    // Past the power-on reset, which resets the pads.
    chip.run_to(Time::from_us(10)).unwrap();
    drive(&mut chip, true);
    chip.write(INTR0, Size::Word, 0b1100 << 16).unwrap();
    for strength in [3, 0, 2, 1] {
        chip.write(PAD_GPIO4, Size::Word, control(strength)).unwrap();
        chip.run_to(chip.now() + Time::from_us(1)).unwrap();
        assert_eq!(chip.read(INTR0, Size::Word).unwrap() >> 16 & 0xF, 0b0010, "{strength}");
    }
}
