//! What the pins pull through, measured from outside.

use microsim_arm::mcu::Standalone;
use microsim_core::param::{Limits, Param};
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Element, NetId};
use microsim_core::units::Resistance;
use microsim_desc::Parameter;

use crate::rp2040::{Config, device};
use crate::tests::rom;

/// RESETS_RESET, with an alias that clears bits: RP2040-datasheet build
/// 4c5ccacb2c2f sections 2.14.3 and 2.1.2.
const RESET_CLR: u32 = 0x4000_C000 + 0x3000;

/// GPIO4's register in PADS_BANK0: RP2040-datasheet build 4c5ccacb2c2f table
/// 344.
const PAD_GPIO4: u32 = 0x4001_C014;

fn config() -> Config {
    Config::new(device(), &rom()).core_1_held()
}

/// The resistance in ohms, rounded, that `pin` of `chip` has to the rail that
/// it pulls to: a resistor to the other rail makes a divider with it.
fn measured(chip: &mut Standalone, pin: &str, up: bool) -> f64 {
    let (net, rails) = (chip.pad(pin).unwrap(), chip.rails);
    let (to, other) = if up { (rails.vcc, rails.gnd) } else { (rails.gnd, rails.vcc) };
    let resistance = Resistance::from_ohms(40_000);
    let mut r1 = chip.sim.component_build("R1", None).on(rails);
    r1.element_add(Element::Resistor { ends: [net, other], resistance });
    let across = |a: NetId, b: NetId| chip.sim.voltage(a, b).unwrap().abs();
    (40_000.0 * across(to, net) / across(net, other)).round()
}

/// What `pin` pulls up or down through right after reset.
fn after_reset(config: Config, pin: &str, up: bool) -> f64 {
    measured(&mut Standalone::new(config).unwrap(), pin, up)
}

/// RP2040-datasheet build 4c5ccacb2c2f table 646. Tables 636, 637, 639 and 640
/// give which pull each pin has in reset.
#[test]
fn a_pin_pulls_through_the_resistance_of_the_datasheet() {
    for (param, ohms) in [(Param::Minimum, 50e3), (Param::Maximum, 80e3)] {
        for (pin, up) in [
            ("GPIO4", false),
            ("QSPI_SCLK", false),
            ("QSPI_SS", true),
            ("SWCLK", true),
            ("SWD", true),
            ("RUN", true),
            ("TESTEN", false),
        ] {
            assert_eq!(after_reset(config().params(param), pin, up), ohms, "{pin}");
        }
    }
}

/// RP2040-datasheet build 4c5ccacb2c2f table 346: bit 3 of a pad's register
/// enables its pull-up, bit 2 its pull-down, and bit 6 its input.
#[test]
fn a_pad_pulls_up_and_down_through_resistances_of_their_own() {
    let config = config().param("RPU", "51 kohm").unwrap().param("RPD", "79 kohm").unwrap();
    assert_eq!(after_reset(config.clone(), "GPIO4", false), 79e3);
    let mut chip = Standalone::new(config).unwrap();
    // PADS_BANK0 is bit 8 of RESET.
    chip.write(RESET_CLR, Size::Word, 1 << 8).unwrap();
    chip.write(PAD_GPIO4, Size::Word, 1 << 6 | 1 << 3).unwrap();
    assert_eq!(measured(&mut chip, "GPIO4", true), 51e3);
}

/// The pads of one die are alike, so a chip has weak pulls or strong ones, not
/// some of each. The seed chooses which.
#[test]
fn the_pins_of_one_chip_pull_alike() {
    let pull = after_reset(config().params(Param::Random), "GPIO4", false);
    assert!((50e3..=80e3).contains(&pull), "{pull}");
    assert_eq!(after_reset(config().params(Param::Random), "GPIO29", false), pull);
    let corner = after_reset(config().params(Param::Corner), "GPIO4", false);
    assert_eq!(corner, if pull < 65e3 { 50e3 } else { 80e3 });
}

#[test]
fn a_test_sets_the_pull_of_a_single_pin() {
    let config = config().params(Param::Minimum).param("RPD(GPIO4)", "60 kohm").unwrap();
    assert_eq!(after_reset(config.clone(), "GPIO4", false), 60e3);
    assert_eq!(after_reset(config, "GPIO5", false), 50e3);
}

#[test]
fn a_pull_outside_the_datasheets_limits_has_to_be_forced() {
    assert!(config().param("RPU", "10 kohm").is_err());
    let forced = config().param_force("RPU", "10 kohm").unwrap();
    assert_eq!(after_reset(forced, "RUN", true), 10e3);
}

/// RP2040-datasheet build 4c5ccacb2c2f table 646, which has no typical value.
#[test]
fn the_description_has_the_pulls_of_the_datasheet() {
    let chip = device();
    let kohm = |kohm: u64| Some(Resistance::from_ohms(1_000 * kohm));
    for symbol in ["RPU", "RPD"] {
        let parameter = chip.parameters.iter().find(|parameter| parameter.symbol == symbol);
        let limits = Limits { minimum: kohm(50), typical: None, maximum: kohm(80) };
        assert_eq!(parameter.and_then(Parameter::resistance), Some(limits), "{symbol}");
    }
}
