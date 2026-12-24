//! The Arduino Uno R3 that Microsim has, against Arduino's own files.

use std::collections::BTreeMap;

use microsim_board::file::{Board, File, Kind};
use microsim_board::{boards, load};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Sim, Stop, Time};

/// The nets of UNO-TH_Rev3e: see `arduino/README.md`.
const NETS: &str = include_str!("arduino/uno-th-rev3e.nets");

/// The pins of the headers that the board file has, by the pads that the
/// schematic gives them.
const HEADERS: [(&str, &[&str]); 4] = [
    ("IOL", &["D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7"]),
    ("IOH", &["D8", "D9", "D10", "D11", "D12", "D13", "GND", "AREF", "SDA", "SCL"]),
    ("AD", &["A0", "A1", "A2", "A3", "A4", "A5"]),
    // Pin 1 is on nothing, and pin 8 is VIN, which the file leaves out.
    ("POWER", &["", "IOREF", "RESET", "3V3", "5V", "GND", "GND", ""]),
];

fn uno(firmware: &str) -> (Sim, Board) {
    let path = format!("{}/../avr/tests/firmware/{firmware}", env!("CARGO_MANIFEST_DIR"));
    let mut sim = Sim::new();
    let loader = load(boards::ARDUINO_UNO_R3_SANS_USB).unwrap();
    let board = loader.firmware(std::fs::read(path).unwrap()).build(&mut sim);
    (sim, board.unwrap_or_else(|error| panic!("{error}")))
}

/// What the board file calls the pad `pad` of the schematic, if it has it.
fn ours(pad: &str) -> Option<String> {
    let (reference, number) = pad.split_once('.').unwrap();
    if let Some((_, pins)) = HEADERS.iter().find(|(header, _)| *header == reference) {
        let pin = pins[number.parse::<usize>().unwrap() - 1];
        return (!pin.is_empty()).then(|| pin.to_owned());
    }
    match (reference, number) {
        // The array's fourth resistor is between its pads 4 and 5.
        ("RN1", "4") => Some("RN1D.1".into()),
        ("RN1", "5") => Some("RN1D.2".into()),
        ("ZU4" | "Y2" | "R2" | "C4", _) => Some(pad.to_owned()),
        _ => None,
    }
}

#[test]
fn the_uno_is_connected_as_in_arduinos_schematic() {
    let (_, board) = uno("blink.elf");
    let mut nets: BTreeMap<NetId, &str> = BTreeMap::new();
    let mut compared = Vec::new();
    for line in NETS.lines() {
        let (name, pads) = line.split_once(' ').unwrap();
        // L2, which is left out, connects the two.
        let name = if name == "AVCC" { "+5V" } else { name };
        let pads = pads.split(' ').map(|pad| pad.split_once('=').unwrap().0);
        let pins: Vec<_> = pads.filter_map(ours).collect();
        for pin in &pins {
            let net = board.net(pin).unwrap_or_else(|| panic!("the board has no {pin}"));
            // Pins are on one net exactly if they are on one of the
            // schematic's.
            assert_eq!(*nets.entry(net).or_insert(name), name, "{pin}");
            assert_eq!(board.net(&pins[0]), Some(net), "{pin} and {}", pins[0]);
        }
        compared.extend(pins);
    }
    assert_eq!(board.net("ZU4.AVCC"), board.net("5V"));

    let chip = compared.iter().filter(|pin| pin.starts_with("ZU4."));
    assert_eq!(chip.count(), 28);
    let file = File::parse(boards::ARDUINO_UNO_R3_SANS_USB).unwrap();
    for pin in file.pins.keys() {
        assert!(compared.contains(pin), "the schematic has no {pin}");
    }
    for reference in file.components.keys() {
        let prefix = format!("{reference}.");
        assert!(compared.iter().any(|pin| pin.starts_with(&prefix)), "{reference}");
    }
}

/// DS40002061B section 28.2: the fields of the fuse bytes, and the bytes of a
/// chip as it is shipped, 0x62, 0xD9 and 0xFF. ArduinoCore-avr 1.8.6 gives the
/// Uno 0xFF, 0xDE and 0xFD in `boards.txt`, of which BOOTRST is bit 0 of the
/// high byte.
#[test]
fn the_unos_fuses_are_arduinos_but_for_bootrst() {
    let file = File::parse(boards::ARDUINO_UNO_R3_SANS_USB).unwrap();
    let Kind::Part(part) = &file.components["ZU4"].kind else { panic!("ZU4 is a part") };
    let mut bytes = [0x62, 0xD9, 0xFF];
    for (name, &value) in &part.fuses {
        let (byte, shift, width) = match &name[..] {
            "CKDIV8" => (0, 7, 1),
            "SUT" => (0, 4, 2),
            "CKSEL" => (0, 0, 4),
            "BOOTSZ" => (1, 1, 2),
            "BODLEVEL" => (2, 0, 3),
            _ => panic!("{name} is not expected"),
        };
        bytes[byte] = bytes[byte] & !(((1 << width) - 1) << shift) | value << shift;
    }
    assert_eq!(bytes, [0xFF, 0xDE | 1, 0xFD]);
}

/// `blink.c` toggles PB5 every 15990784 cycles, which at 16 MHz take 0.999424
/// s.
#[test]
fn the_uno_blinks_d13_at_16_mhz() {
    let (mut sim, board) = uno("blink-sleep.elf");
    let d13 = board.net("D13").unwrap();
    let toggled = |sim: &mut Sim| {
        let level = sim.nets().level(d13);
        while sim.nets().level(d13) == level {
            let end = sim.now() + Time::from_us(100);
            assert_eq!(sim.run_until(end), Ok(Stop::Deadline));
        }
        sim.now()
    };
    // Past the start, which leaves D13 low.
    assert_eq!(sim.run_until(Time::from_ms(500)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(d13), Level::Low);
    let first = toggled(&mut sim);
    let period = toggled(&mut sim) - first;
    let expected = Time::from_us(999_424);
    assert!(period.as_ps().abs_diff(expected.as_ps()) <= Time::from_us(100).as_ps(), "{period}");
}

#[test]
fn the_uno_is_a_component_by_its_name() {
    let text = "name = \"bench\"
         [component.UNO]\nboard = \"arduino-uno-r3-sans-usb\"
         [component.R1]\nresistor = \"1 kohm\"\npins = { 1 = \"UNO.D7\", 2 = \"UNO.GND\" }";
    let board = load(text).unwrap().build(&mut Sim::new()).unwrap();
    assert_eq!(board.net("R1.1"), board.net("UNO.ZU4.PD7"));
}
