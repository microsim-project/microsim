//! What the pads pull up through, measured at the pins.

use microsim_core::param::{Limits, Param};
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;
use microsim_desc::Parameter;

use crate::chip::{Config, Standalone};
use crate::{stm8s003, stm8s103, stm8s105, stm8s207};

/// PC_CR1 of the STM8S103: DS6120 rev 15 table 7.
const PC_CR1: u32 = 0x500D;

/// The resistance in ohms, rounded, that `pin` of `mcu` has to VCC: a resistor
/// to GND makes a divider with it.
fn measured(mcu: &mut Standalone, pin: &str) -> f64 {
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    let resistance = Resistance::from_ohms(40_000);
    let ends = [net, rails.gnd];
    let mut r1 = mcu.sim.build_component("R1", None).on(rails);
    r1.add_element(Element::Resistor { ends, resistance });
    let [across_r1, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
    (40_000.0 * (vcc - across_r1) / across_r1).round()
}

/// What PC3 of the STM8S103 that `config` builds pulls up through, as an input
/// with its bit in CR1 set.
fn pc3(config: Config) -> f64 {
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    mcu.write(PC_CR1, Size::Byte, 1 << 3).unwrap();
    measured(&mut mcu, "PC3")
}

/// DS6120 rev 15 table 38.
#[test]
fn a_pad_pulls_up_through_the_resistance_of_the_datasheet() {
    let config = || Config::new(stm8s103::device());
    assert_eq!(pc3(config().params(Param::Minimum)), 30e3);
    assert_eq!(pc3(config().params(Param::Typical)), 55e3);
    assert_eq!(pc3(config().params(Param::Maximum)), 80e3);
}

#[test]
fn a_test_sets_the_pull_up_of_every_pad_or_of_one() {
    let config = || Config::new(stm8s103::device()).param("Rpu", "31 kohm").unwrap();
    assert_eq!(pc3(config()), 31e3);
    assert_eq!(pc3(config().param("Rpu(PC3)", "50 kohm").unwrap()), 50e3);
    assert_eq!(pc3(config().param("Rpu(PC4)", "50 kohm").unwrap()), 31e3);
}

/// DS6120 rev 15 table 42 gives the pull-up of NRST as RPU(NRST).
#[test]
fn nrst_has_a_pull_up_of_its_own() {
    let config = Config::new(stm8s103::device()).params(Param::Typical).skip_start_up();
    let config = config.param("Rpu", "31 kohm").unwrap();
    let nrst = |config| measured(&mut Standalone::new(config).unwrap(), "NRST");
    assert_eq!(nrst(config.clone()), 55e3);
    assert_eq!(nrst(config.param("RPU(NRST)", "80 kohm").unwrap()), 80e3);
}

/// DS7147 rev 10 and DS6120 rev 15 tables 38 and 42, DS5855 rev 16 and DS5839
/// rev 13 tables 37 and 41.
#[test]
fn every_chip_has_the_pull_ups_of_its_datasheet() {
    let kohm = |kohm: u64| Some(Resistance::from_ohms(1_000 * kohm));
    let limits = |minimum, typical: Option<u64>, maximum| {
        let typical = typical.and_then(kohm);
        Some(Limits { minimum: kohm(minimum), typical, maximum: kohm(maximum) })
    };
    for device in [stm8s003::device(), stm8s103::device(), stm8s105::device(), stm8s207::device()] {
        let given = |symbol| {
            let parameter = device.parameters.iter().find(|other| other.symbol == symbol);
            parameter.and_then(Parameter::resistance)
        };
        for symbol in ["Rpu", "RPU(NRST)"] {
            assert_eq!(given(symbol), limits(30, Some(55), 80), "{} {symbol}", device.chip);
        }
    }
}
