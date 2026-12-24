//! What the pads pull through, measured at the pins.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;

use crate::chip::tests::{config, standalone};
use crate::chip::{Config, Standalone};

/// P1OUT and P1REN: SLAS735J table 15.
const P1OUT: u32 = 0x21;
const P1REN: u32 = 0x27;

/// The resistance in ohms, rounded, that `pin` of `mcu` has to VCC, if `up`, or
/// to GND: a resistor against it makes a divider.
fn measured(mcu: &mut Standalone, pin: &str, up: bool) -> f64 {
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    let resistance = Resistance::from_ohms(40_000);
    let ends = [net, if up { rails.gnd } else { rails.vcc }];
    let mut r1 = mcu.sim.build_component("R1", None).on(rails);
    r1.add_element(Element::Resistor { ends, resistance });
    let [across_r1, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
    let across_r1 = if up { across_r1 } else { vcc - across_r1 };
    (40_000.0 * (vcc - across_r1) / across_r1).round()
}

/// What P1.0 of the chip that `config` builds pulls through to VCC, if `up`, or
/// to GND: SLAU144K section 8.2.4.
fn p1_0(config: Config, up: bool) -> f64 {
    let mut mcu = standalone(config).unwrap();
    mcu.write(P1OUT, Size::Byte, up.into()).unwrap();
    mcu.write(P1REN, Size::Byte, 1).unwrap();
    measured(&mut mcu, "P1.0", up)
}

/// SLAS735J "Schmitt-Trigger Inputs, Ports Px": RPull is from 20 to 50 kΩ, and
/// 35 kΩ typically, for the pull-up and the pull-down.
#[test]
fn a_pad_pulls_through_the_resistance_of_the_datasheet() {
    for up in [true, false] {
        assert_eq!(p1_0(config().params(Param::Minimum), up), 20e3);
        assert_eq!(p1_0(config().params(Param::Typical), up), 35e3);
        assert_eq!(p1_0(config().params(Param::Maximum), up), 50e3);
    }
}

#[test]
fn a_test_sets_the_pull_of_every_pad_or_of_one() {
    let config = || config().param("RPull", "25 kohm").unwrap();
    assert_eq!(p1_0(config(), true), 25e3);
    assert_eq!(p1_0(config().param("RPull(P1.0)", "45 kohm").unwrap(), true), 45e3);
    assert_eq!(p1_0(config().param("RPull(P1.1)", "45 kohm").unwrap(), true), 25e3);
}
