//! The Raspberry Pi Pico W that Microsim has, against Raspberry Pi's schematic,
//! which is appendix B of the Pico W datasheet, build d9d02bdfeecd.

use std::collections::BTreeSet;

use microsim_board::file::File;
use microsim_board::{boards, load};
use microsim_core::sim::Sim;

/// The nets of RPI-PicoW Rev 3, as far as something of the board file is on
/// them, with the pins of the connector J0 and the test point by their names in
/// the file.
const NETS: &[&str] = &[
    "U1.2 GP0",
    "U1.3 GP1",
    "U1.4 GP2",
    "U1.5 GP3",
    "U1.6 GP4",
    "U1.7 GP5",
    "U1.8 GP6",
    "U1.9 GP7",
    "U1.11 GP8",
    "U1.12 GP9",
    "U1.13 GP10",
    "U1.14 GP11",
    "U1.15 GP12",
    "U1.16 GP13",
    "U1.17 GP14",
    "U1.18 GP15",
    "U1.27 GP16",
    "U1.28 GP17",
    "U1.29 GP18",
    "U1.30 GP19",
    "U1.31 GP20",
    "U1.32 GP21",
    "U1.34 GP22",
    "U1.35",
    "U1.36",
    "U1.37",
    "U1.38 GP26",
    "U1.39 GP27",
    "U1.40 GP28",
    "U1.41 R6.1",
    "U1.26 RUN",
    "U1.24 SWCLK",
    "U1.25 SWDIO",
    "U1.46",
    "U1.47",
    "VBUS",
    "U1.1 U1.10 U1.22 U1.33 U1.42 U1.44 U1.48 U1.49 U3.8 R7.1 3V3",
    "U1.23 U1.45 U1.50",
    "R7.2 R9.1 ADC_VREF",
    "R9.2 U1.43",
    "U1.19 U1.57 U3.4 C16.2 C17.2 R6.2 GND AGND",
    "U1.20 X1.1 C16.1",
    "U1.21 R14.1",
    "R14.2 X1.2 C17.1",
    "U1.56 U3.1 R11.2",
    "R11.1 TP6",
    "U1.52 U3.6",
    "U1.53 U3.5",
    "U1.55 U3.2",
    "U1.54 U3.3",
    "U1.51 U3.7",
];

#[test]
fn the_pico_w_is_connected_as_in_raspberry_pis_schematic() {
    let mut sim = Sim::new();
    let board = load(boards::RASPBERRY_PI_PICO_W)
        .unwrap()
        .memory("U1", "rom", vec![0; 0x4000])
        .firmware(":00000001FF\n")
        .build(&mut sim)
        .unwrap_or_else(|error| panic!("{error}"));
    let net = |pin: &str| board.net(pin).unwrap_or_else(|| panic!("the board has no {pin}"));
    let mut nets = BTreeSet::new();
    let mut compared = BTreeSet::new();
    for line in NETS {
        let pins: Vec<_> = line.split(' ').collect();
        assert!(nets.insert(net(pins[0])), "{} is on the net of another line", pins[0]);
        assert!(pins.iter().all(|pin| net(pin) == net(pins[0])), "{line}");
        assert!(pins.iter().all(|&pin| compared.insert(pin)), "{line}");
    }
    let file = File::parse(boards::RASPBERRY_PI_PICO_W).unwrap();
    for pin in file.pins.keys() {
        assert!(compared.contains(&pin[..]), "the schematic has no {pin}");
    }
    let count = |reference: &str| {
        let of = format!("{reference}.");
        compared.iter().filter(|pin| pin.starts_with(&of)).count()
    };
    assert_eq!((count("U1"), count("U3")), (57, 8));
    for reference in file.components.keys().filter(|reference| !reference.starts_with('U')) {
        assert_eq!(count(reference), 2, "{reference}");
    }
}
