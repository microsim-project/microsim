//! What the I/O pins and RESET pull up through, measured at the pins.

use microsim_core::param::{Limits, Param};
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;
use microsim_desc::Parameter;

use crate::atmega328p::Standalone;
use crate::testing::{Board, build_for, crystal, run_to_halt};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega328p, atmega2560};

/// The resistance in ohms, rounded, that `pin` of `mcu` has to VCC: a resistor to GND
/// makes a divider with it.
fn measured(mcu: &mut Standalone, pin: &str) -> f64 {
    let (net, rails) = (mcu.pin(pin).unwrap(), mcu.rails);
    let resistance = Resistance::from_ohms(40_000);
    let ends = [net, rails.gnd];
    let mut r1 = mcu.sim.build_component("R1", None).on(rails);
    r1.add_element(Element::Resistor { ends, resistance });
    let [across_r1, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
    (40_000.0 * (vcc - across_r1) / across_r1).round()
}

/// What PD2 of the ATmega328P on `board` pulls up through, as an input with its
/// bit in PORTD, at I/O address 0x0B, set.
fn pd2(board: Board) -> f64 {
    let mut mcu = build_for(board, |a| {
        a.sbi(0x0B, 2).halt();
    });
    run_to_halt(&mut mcu);
    measured(&mut mcu, "PD2")
}

/// DS40002061B table 30-1: RPU is from 20 to 50 kΩ, and has no typical value.
#[test]
fn a_pin_pulls_up_through_the_resistance_of_the_datasheet() {
    let board = || crystal(16_000_000);
    assert_eq!(pd2(board().params(Param::Minimum)), 20e3);
    assert_eq!(pd2(board().params(Param::Maximum)), 50e3);
}

#[test]
fn a_test_sets_the_pull_up_of_every_pin_or_of_one() {
    let board = || crystal(16_000_000).param("RPU", "25 kohm").unwrap();
    assert_eq!(pd2(board()), 25e3);
    assert_eq!(pd2(board().param("RPU(PD2)", "45 kohm").unwrap()), 45e3);
    assert_eq!(pd2(board().param("RPU(PD3)", "45 kohm").unwrap()), 25e3);
}

/// DS40002061B table 30-1: RRST is from 30 to 60 kΩ.
#[test]
fn reset_has_a_pull_up_of_its_own() {
    let reset = |param| {
        let board = crystal(16_000_000).params(param).param("RPU", "25 kohm").unwrap();
        measured(&mut board.build().unwrap(), "PC6")
    };
    assert_eq!(reset(Param::Minimum), 30e3);
    assert_eq!(reset(Param::Maximum), 60e3);
}

/// DS40002061B table 30-1, Atmel-7799E and Atmel-7766J's DC characteristics,
/// DS40002211A section 31.1 and DS40002065A section 29.2.
#[test]
fn every_chip_has_the_pull_ups_of_its_datasheet() {
    let kohm = |kohm: u64| Some(Resistance::from_ohms(1_000 * kohm));
    let limits = |minimum, typical: Option<u64>, maximum| {
        let typical = typical.and_then(kohm);
        Some(Limits { minimum: kohm(minimum), typical, maximum: kohm(maximum) })
    };
    for device in [
        atmega168p::device(),
        atmega328p::device(),
        atmega2560::device(),
        atmega16u2::device(),
        atmega32u4::device(),
    ] {
        let given = |symbol| {
            let parameter = device.parameters.iter().find(|other| other.symbol == symbol);
            parameter.and_then(Parameter::resistance)
        };
        assert_eq!(given("RPU"), limits(20, None, 50), "{}", device.name);
        assert_eq!(given("RRST"), limits(30, None, 60), "{}", device.name);
    }
}
