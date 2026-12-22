//! What the pins drive through and may carry, measured at the pins.

use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;

use crate::Description;
use crate::chip::{Config, Standalone};
use crate::{stm8s003, stm8s103, stm8s105, stm8s207};

/// PA_ODR, the first register of the ports, which are five registers each:
/// DS6120 rev 15 table 7. ODR, DDR and CR1 are the first, the third and the
/// fourth.
const PORTS: u32 = 0x5000;

/// `device` with a supply of `volts` and `pin`, such as `"PA1"`, driven high,
/// or low, with a resistor of `load` ohms to the other rail.
fn loaded(
    device: &'static Description,
    volts: f64,
    pin: &str,
    high: bool,
    load: u64,
) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device).skip_start_up()).unwrap();
    mcu.set_volts(volts);
    mcu.sim.allow(FindingKind::Overcurrent);
    let (net, rails) = (mcu.pin(pin).unwrap(), mcu.rails);
    let ends = [net, if high { rails.gnd } else { rails.vcc }];
    let resistance = Resistance::from_ohms(load);
    let mut r1 = mcu.sim.build_component("R1", None).on(rails);
    r1.add_element(Element::Resistor { ends, resistance });
    if let Some(bit) = pin.strip_prefix('P') {
        let port = PORTS + 5 * (u32::from(bit.as_bytes()[0]) - u32::from(b'A'));
        let bit = 1 << bit[1..].parse::<u32>().unwrap();
        mcu.write(port, Size::Byte, if high { bit } else { 0 }).unwrap();
        mcu.write(port + 3, Size::Byte, bit).unwrap();
        mcu.write(port + 2, Size::Byte, bit).unwrap();
    }
    mcu
}

/// The resistance in ohms, rounded, that `pin` drives low, or high, through.
fn measured(device: &'static Description, volts: f64, pin: &str, high: bool) -> f64 {
    let mcu = loaded(device, volts, pin, high, 1_000);
    let above = |net| mcu.sim.voltage(net, mcu.rails.gnd).unwrap();
    let (at, vdd) = (above(mcu.pin(pin).unwrap()), above(mcu.rails.vcc));
    let across_pin = if high { vdd - at } else { at };
    (1_000.0 * across_pin / (vdd - across_pin)).round()
}

/// VOL and VOH over their currents, at 3.3 V and at 5 V: DS7147 rev 10 and
/// DS6120 rev 15 tables 39 and 41, DS5855 rev 16 and DS5839 rev 13 tables 38
/// and
/// 40. PA1 is a standard port of every chip, and PC3 a high sink one.
#[test]
fn every_chip_drives_its_pins_through_the_resistance_of_vol_and_voh() {
    let standard = [250.0, 300.0, 200.0, 220.0];
    let high_sink = [100.0, 120.0, 80.0, 100.0];
    let chips = [
        (stm8s003::device(), standard, high_sink),
        (stm8s103::device(), standard, high_sink),
        (stm8s105::device(), [250.0, 325.0, 200.0, 260.0], [110.0, 140.0, 90.0, 120.0]),
        (stm8s207::device(), standard, high_sink),
    ];
    for (device, standard, high_sink) in chips {
        for (pin, expected) in [("PA1", standard), ("PC3", high_sink)] {
            let [at_3, at_5] = [3.3, 5.0]
                .map(|volts| [false, true].map(|high| measured(device, volts, pin, high)));
            assert_eq!([at_3, at_5].concat(), expected, "{} {pin}", device.name);
        }
    }
}

/// DS6120 rev 15 and DS7147 rev 10 table 40, DS5855 rev 16 and DS5839 rev 13
/// table 39: 1.5 V at 3.3 V and 1.0 V at 5 V, with 10 mA.
#[test]
fn a_true_open_drain_pin_drives_low_through_the_resistance_of_its_own_vol() {
    let chips = [
        (stm8s003::device(), "PB4"),
        (stm8s103::device(), "PB5"),
        (stm8s105::device(), "PE1"),
        (stm8s207::device(), "PE2"),
    ];
    for (device, pin) in chips {
        assert_eq!(measured(device, 3.3, pin, false), 150.0, "{}", device.name);
        assert_eq!(measured(device, 5.0, pin, false), 100.0, "{}", device.name);
    }
}

/// VOL(NRST) is 0.5 V: with 2 mA in DS7147 rev 10 table 42 and DS5839 rev 13
/// table 41, and with 3 mA in DS6120 rev 15 table 42 and DS5855 rev 16 table
/// 41.
#[test]
fn nrst_drives_low_through_the_resistance_of_its_own_vol() {
    let chips = [
        (stm8s003::device(), 250.0),
        (stm8s103::device(), 167.0),
        (stm8s105::device(), 167.0),
        (stm8s207::device(), 250.0),
    ];
    for (device, expected) in chips {
        let nrst = device.outputs.of("NRST").unwrap().levels[0];
        assert_eq!(nrst.low_ohms().round(), expected, "{}", device.name);
        assert_eq!(nrst.high_ohms(), None, "{}", device.name);
    }
}

/// DS6120 rev 15 table 17: 20 mA for any I/O and control pin. 5 V over the 80 Ω
/// of PC3 and a load of 150 Ω is 21.7 mA, and with 180 Ω 19.2 mA.
#[test]
fn a_pin_that_sinks_more_than_20_ma_is_an_overcurrent() {
    for (load, over) in [(150, true), (180, false)] {
        let mcu = loaded(stm8s103::device(), 5.0, "PC3", false, load);
        let found = mcu.sim.findings().iter().map(|finding| finding.kind);
        assert_eq!(found.collect::<Vec<_>>(), vec![FindingKind::Overcurrent; usize::from(over)]);
    }
}
