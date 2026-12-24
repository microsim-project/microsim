//! What the I/O pins drive through and may carry, measured at the pins.

use microsim_core::FindingKind;
use microsim_core::param::Param;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;

use crate::atmega328p::{self, Standalone};
use crate::device::Device;
use crate::testing::{Board, build_for, crystal, run_to_halt};
use crate::{atmega16u2, atmega32u4, atmega168p, atmega2560};

/// The chip on `board` with a supply of `volts`, once its program has PD2 drive
/// high, or low, with a resistor of `load` ohms to the other rail. DDRD and
/// PORTD are at I/O addresses 0x0A and 0x0B on every chip here.
fn loaded(board: Board, volts: f64, high: bool, load: u64) -> Standalone {
    let mut mcu = build_for(board, |a| {
        if high {
            a.sbi(0x0B, 2);
        }
        a.sbi(0x0A, 2).halt();
    });
    mcu.set_volts(volts);
    // The ATmega2560-16AU is for 4.5 V and up, but the datasheet gives VOL and
    // VOH at 3 V for all its parts together.
    mcu.sim.allow(FindingKind::SupplyRange);
    let (net, rails) = (mcu.pad("PD2").unwrap(), mcu.rails);
    let ends = [net, if high { rails.gnd } else { rails.vcc }];
    let resistance = Resistance::from_ohms(load);
    let mut r1 = mcu.sim.build_component("R1", None).on(rails);
    r1.add_element(Element::Resistor { ends, resistance });
    mcu
}

/// The resistance in ohms, rounded, that PD2 drives low and high through.
fn measured(board: &Board, volts: f64) -> [f64; 2] {
    [false, true].map(|high| {
        let mut mcu = loaded(board.clone(), volts, high, 1_000);
        run_to_halt(&mut mcu);
        let rails = mcu.rails;
        let above = |net| mcu.sim.voltage(net, rails.gnd).unwrap();
        let (pin, vcc) = (above(mcu.pad("PD2").unwrap()), above(rails.vcc));
        let across_pin = if high { vcc - pin } else { pin };
        (1_000.0 * across_pin / (vcc - across_pin)).round()
    })
}

/// VOL and VOH over their currents, at 3 V and at 5 V: DS40002061B table 30-1
/// for 105 °C, DS40002065A section 29.2, DS40002211A section 31.1, Atmel-7799E
/// section 26.2 and Atmel-7766J table 29-1.
#[test]
fn every_chip_drives_its_pins_through_the_resistance_of_vol_and_voh() {
    let same = [60.0, 70.0, 45.0, 40.0];
    let usb = [100.0, 140.0, 70.0, 80.0];
    let chips: [(&'static Device, _); 5] = [
        (atmega328p::device(), [70.0, 90.0, 50.0, 45.0]),
        (atmega168p::device(), same),
        (atmega2560::device(), same),
        (atmega16u2::device(), usb),
        (atmega32u4::device(), usb),
    ];
    for (device, [low_at_3, high_at_3, low_at_5, high_at_5]) in chips {
        // The low power crystal oscillator, which every chip here has.
        let board = Board::new(device).crystal(8_000_000).fuse("CKSEL", 0b1111);
        let board = board.unprogram("CKDIV8").skip_start_up();
        // The ATmega16U2 as shipped resets itself at 3 V.
        let board = board.fuse("BODLEVEL", 0b111);
        assert_eq!(measured(&board, 3.0), [low_at_3, high_at_3], "{}", device.name);
        assert_eq!(measured(&board, 5.0), [low_at_5, high_at_5], "{}", device.name);
    }
}

/// VOL is a maximum and VOH a minimum, so nothing says how much less the
/// resistance of a chip is.
#[test]
fn an_output_has_the_same_resistance_under_every_choice_of_parameters() {
    for param in [Param::Minimum, Param::Typical, Param::Maximum, Param::Random] {
        assert_eq!(measured(&crystal(8_000_000).params(param), 5.0), [50.0, 45.0], "{param:?}");
    }
}

#[test]
fn a_test_sets_the_resistance_of_every_output_or_of_one() {
    let board = crystal(8_000_000).param("ROL", "25 ohm").unwrap();
    assert_eq!(measured(&board, 5.0), [25.0, 45.0]);
    assert_eq!(measured(&board, 3.0), [25.0, 90.0], "a measured value holds at every supply");
    let own = board.param("ROL(PD2)", "30 ohm").unwrap().param("ROH(PD2)", "35 ohm").unwrap();
    assert_eq!(measured(&own, 5.0), [30.0, 35.0]);
}

/// No output of the ATmega328P is weaker than 70 Ω, from its VOL at 3 V.
#[test]
fn a_resistance_above_that_of_vol_has_to_be_forced() {
    let error = crystal(8_000_000).param("ROL", "80 ohm").unwrap_err();
    assert_eq!(
        error.to_string(),
        "parameter ROL: 80 Ω is outside the datasheet's limits, at most 70 Ω"
    );
}

/// DS40002061B section 30.1: 40 mA for each I/O pin. 5 V over the 50 Ω of the
/// pin and a load of 70 Ω is 42 mA, and with 80 Ω 38 mA.
#[test]
fn a_pin_that_sinks_more_than_40_ma_is_an_overcurrent() {
    for (load, over) in [(70, true), (80, false)] {
        let mut mcu = loaded(crystal(8_000_000), 5.0, false, load);
        mcu.sim.allow(FindingKind::Overcurrent);
        run_to_halt(&mut mcu);
        let found = mcu.sim.findings().iter().map(|finding| finding.kind);
        assert_eq!(found.collect::<Vec<_>>(), vec![FindingKind::Overcurrent; usize::from(over)]);
    }
}
