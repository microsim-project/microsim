//! Boards built from board files, and run.

use std::collections::BTreeMap;

use microsim_board::file::{Board, Error, Loader};
use microsim_board::load;
use microsim_core::FindingKind;
use microsim_core::sim::net::{Crystal, Element, Level};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::{Capacitance, Frequency};

/// An ATmega328P on its RC oscillator, with PB5 on the board's pin D13 and PD7
/// on D7.
const MCU: &str = r#"
name = "mcu"

[firmware]
component = "U1"

[power.5V]
voltage = "5 V"
reference = "GND"

[pin]
5V = "5V"
GND = "GND"
D7 = "U1.PD7"
D13 = "LED"

[component.U1]
part = "ATmega328P-PU"
fuse = { CKDIV8 = 1 }
param = { fRC = "typical" }
pin = { VCC = "5V", AVCC = "5V", GND = "GND", PB5 = "LED" }
"#;

/// A program for the ATmega328P that drives PB5 high: `sbi DDRB, 5`,
/// `sbi PORTB, 5` and `rjmp .`, by the AVR Instruction Set Manual DS40002198B.
const LED_ON: &[u8] = &[0x25, 0x9A, 0x2D, 0x9A, 0xFF, 0xCF];

/// A program that makes PB5 an output, which is low, and does nothing more:
/// `sbi DDRB, 5` and `rjmp .`.
const LED_OFF: &[u8] = &[0x25, 0x9A, 0xFF, 0xCF];

/// Intel HEX that has `data` at `address`.
fn hex(address: u32, data: &[u8]) -> Vec<u8> {
    let record = |address: u16, kind: u8, data: &[u8]| {
        let [high, low] = address.to_be_bytes();
        let mut bytes = vec![u8::try_from(data.len()).unwrap(), high, low, kind];
        bytes.extend(data);
        bytes.push(bytes.iter().fold(0, |sum: u8, byte| sum.wrapping_sub(*byte)));
        bytes.iter().fold(":".to_owned(), |line, byte| line + &format!("{byte:02X}")) + "\n"
    };
    let [high, low] = [address >> 16, address & 0xFFFF].map(|half| u16::try_from(half).unwrap());
    let upper = record(0, 4, &high.to_be_bytes());
    (upper + &record(low, 0, data) + &record(0, 1, &[])).into_bytes()
}

/// `text` to build with `files`, each a path and its contents.
fn with_files<'a>(text: &str, files: &[(&str, &[u8])]) -> Loader<'a> {
    let files: BTreeMap<String, Vec<u8>> =
        files.iter().map(|&(path, data)| (path.to_owned(), data.to_vec())).collect();
    let read = move |path: &str| files.get(path).cloned().ok_or_else(|| "no such file".to_owned());
    load(text).unwrap_or_else(|error| panic!("{error}")).files(read)
}

fn build(loader: Loader<'_>) -> (Sim, Board) {
    let mut sim = Sim::new();
    let board = loader.build(&mut sim).unwrap_or_else(|error| panic!("{error}"));
    (sim, board)
}

/// DS12232 rev 5 table 12: pin 1 of the STM32G071's UFQFPN28 has PC14 and PF0,
/// and pin 3 VDD and VDDA.
#[test]
fn a_pin_that_carries_several_pads_is_connected_whole() {
    let (_, board) = build(
        load(
            "name = \"bonded\"
             [power.3V3]\nvoltage = \"3.3 V\"\nreference = \"GND\"
             [pin]\nA = \"U1.PF0\"
             [component.U1]\npart = \"STM32G071GBU\"
             pin = { VDDA = \"3V3\", VSS = \"GND\" }",
        )
        .unwrap(),
    );
    assert!(board.net("A").is_some());
    for name in ["U1.PC14", "U1.PF0", "U1.1"] {
        assert_eq!(board.net(name), board.net("A"), "{name}");
    }
    assert_eq!(board.net("U1.VDD"), board.net("3V3"));
}

/// Two drivers on one net would be contention.
#[test]
fn supplies_may_share_their_reference() {
    let text = "name = \"two\"
        [power.5V]\nvoltage = \"5 V\"\nreference = \"GND\"
        [power.3V3]\nvoltage = \"3.3 V\"\nreference = \"GND\"
        [pin]\n5V = \"5V\"\n3V3 = \"3V3\"\nGND = \"GND\"";
    let (mut sim, board) = build(load(text).unwrap());
    let nets = ["5V", "3V3", "GND"];
    assert_eq!(levels(&mut sim, &board, nets), [Level::High, Level::High, Level::Low]);
}

/// The error of a board that must not build.
fn refused(loader: Loader<'_>) -> Error {
    loader.build(&mut Sim::new()).expect_err("the board does not build")
}

/// Run `sim` for longer than any start-up time of the boards here, and give the
/// level of each net of `names`.
fn levels<const N: usize>(sim: &mut Sim, board: &Board, names: [&str; N]) -> [Level; N] {
    let end = sim.now() + Time::from_ms(100);
    // A chip at `rjmp .` has nothing more to do.
    let stop = sim.run_until(end).unwrap_or_else(|fault| panic!("{fault}"));
    assert!(matches!(stop, Stop::Deadline | Stop::Halted), "{stop:?}");
    names.map(|name| sim.nets().level(board.net(name).unwrap_or_else(|| panic!("no {name}"))))
}

/// A file with the board of `mcu.toml` as UNO, and `rest`.
fn with_mcu(rest: &str) -> String {
    format!("name = \"bench\"\n[component.UNO]\nboard = \"mcu.toml\"\n{rest}")
}

#[test]
fn a_chip_runs_the_firmware_that_is_given_for_the_board() {
    let (mut sim, board) = build(load(MCU).unwrap().firmware(hex(0, LED_ON)));
    assert_eq!(
        levels(&mut sim, &board, ["D13", "5V", "GND"]),
        [Level::High, Level::High, Level::Low]
    );
    let u1 = board.part("U1").unwrap();
    assert!(sim.cpu(u1.cpu().unwrap()).cycles() > 0);
    assert_eq!(sim.component(u1.component()).reference, "U1");
}

/// `blink.c` makes PB5 an output, low, and toggles it just under 2 s later.
#[test]
fn firmware_may_be_an_elf_file() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../avr/tests/firmware/blink-sleep.elf");
    let (mut sim, board) = build(load(MCU).unwrap().firmware(std::fs::read(path).unwrap()));
    let led = board.net("D13").unwrap();
    assert_eq!(sim.run_until(Time::from_ms(1500)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(led), Level::Low);
    assert_eq!(sim.run_until(Time::from_ms(2100)), Ok(Stop::Deadline));
    assert_eq!(sim.nets().level(led), Level::High);
}

#[test]
fn a_component_has_the_firmware_that_its_file_names_unless_the_board_is_given_some() {
    let text = MCU.replace("fuse", "firmware = \"off.hex\"\nfuse");
    let files: &[(&str, &[u8])] = &[("off.hex", &hex(0, LED_OFF))];
    let (mut sim, board) = build(with_files(&text, files));
    assert_eq!(levels(&mut sim, &board, ["D13"]), [Level::Low]);
    let (mut sim, board) = build(with_files(&text, files).firmware(hex(0, LED_ON)));
    assert_eq!(levels(&mut sim, &board, ["D13"]), [Level::High]);
}

#[test]
fn a_pin_is_found_by_its_pad_its_supply_and_its_number() {
    let (_, board) = build(load(MCU).unwrap().firmware(hex(0, LED_ON)));
    // DS40002061B figure 1-1: PB5 is pin 19 of the 28-pin SPDIP, PD7 13, VCC
    // 7, GND 8 and 22, and PB0, which the file leaves unconnected, 14.
    for (name, same) in [
        ("U1.PB5", "U1.19"),
        ("U1.PB5", "D13"),
        ("U1.PB5", "LED"),
        ("U1.PD7", "D7"),
        ("U1.PD7", "U1.13"),
        ("U1.VCC", "U1.7"),
        ("U1.GND", "U1.8"),
        ("U1.GND", "U1.22"),
        ("U1.PB0", "U1.14"),
    ] {
        assert!(board.net(name).is_some(), "{name}");
        assert_eq!(board.net(name), board.net(same), "{name} and {same}");
    }
    assert_ne!(board.net("U1.PB0"), board.net("U1.PB1"));
    assert_eq!(board.net("U1.PB9"), None);
}

#[test]
fn a_board_inside_another_runs_and_powers_what_is_around_it() {
    let text = with_mcu(
        "firmware = \"on.hex\"
         [pin]\nY = \"U2.1Y\"
         [component.U2]\npart = \"SN74HC04N\"
         pin = { VCC = \"UNO.5V\", GND = \"UNO.GND\", 1A = \"UNO.D13\", 2A = \"UNO.GND\", \
         3A = \"UNO.GND\", 4A = \"UNO.GND\", 5A = \"UNO.GND\", 6A = \"UNO.GND\" }",
    );
    let files: &[(&str, &[u8])] = &[("mcu.toml", MCU.as_bytes()), ("on.hex", &hex(0, LED_ON))];
    // While the ATmega328P is in reset, the inverter's input floats.
    let (mut sim, board) = build(with_files(&text, files));
    sim.allow(FindingKind::FloatingInput);
    assert_eq!(levels(&mut sim, &board, ["UNO.D13", "Y"]), [Level::High, Level::Low]);
    assert_eq!(board.net("U2.1A"), board.net("UNO.U1.PB5"));
    let u1 = board.part("UNO.U1").unwrap();
    assert_eq!(sim.component(u1.component()).reference, "UNO.U1");
}

#[test]
fn a_component_inside_a_board_can_be_wired_to() {
    let text = with_mcu("[component.R1]\nresistor = \"1 kohm\"\npin = { 1 = \"UNO.U1.PB0\" }");
    let (_, board) = build(with_files(&text, &[("mcu.toml", MCU.as_bytes())]));
    assert_eq!(board.net("R1.1"), board.net("UNO.U1.PB0"));
    assert_eq!(board.net("R1.1"), board.net("UNO.U1.14"));
}

#[test]
fn nets_of_one_name_on_two_boards_are_not_connected() {
    let text =
        "name = \"two\"\n[component.A]\nboard = \"mcu.toml\"\n[component.B]\nboard = \"mcu.toml\"";
    let (_, board) = build(with_files(text, &[("mcu.toml", MCU.as_bytes())]));
    assert!(board.net("A.GND").is_some());
    assert_ne!(board.net("A.GND"), board.net("B.GND"));
    assert_ne!(board.net("A.LED"), board.net("B.LED"));
}

/// The paths of a file start from its folder.
#[test]
fn a_board_in_a_folder_names_its_files_from_there() {
    let inner = MCU.replace("fuse", "firmware = \"fw/on.hex\"\nfuse");
    let text = with_mcu("").replace("mcu.toml", "boards/mcu.toml");
    let files: &[(&str, &[u8])] =
        &[("boards/mcu.toml", inner.as_bytes()), ("boards/fw/on.hex", &hex(0, LED_ON))];
    let (mut sim, board) = build(with_files(&text, files));
    assert_eq!(levels(&mut sim, &board, ["UNO.D13"]), [Level::High]);
}

#[test]
fn a_net_is_named_as_the_outermost_board_names_it() {
    let text = with_mcu(
        "[pin]\nOUT = \"OUT\"\n[component.R1]\nresistor = \"1 kohm\"\npin = { 1 = \"UNO.D13\", 2 = \"UNO.D7\" }",
    );
    let text =
        text.replace("board = \"mcu.toml\"", "board = \"mcu.toml\"\npin = { D13 = \"OUT\" }");
    let (sim, board) = build(with_files(&text, &[("mcu.toml", MCU.as_bytes())]));
    let name = |net| sim.nets().name(board.net(net).unwrap()).to_owned();
    assert_eq!(name("UNO.U1.PB5"), "OUT");
    assert_eq!(name("UNO.U1.VCC"), "UNO.5V");
    assert_eq!(name("UNO.U1.PD7"), "UNO.D7");
}

/// Two resistors in series from 5 V to ground, with their middle on OUT.
const DIVIDER: &str = r#"
name = "divider"

[power.5V]
voltage = "5 V"
reference = "GND"

[pin]
OUT = "OUT"
5V = "5V"
GND = "GND"

[component.R1]
resistor = "10 kohm"
pin = { 1 = "5V", 2 = "OUT" }

[component.R2]
resistor = "30 kohm"
pin = { 1 = "OUT", 2 = "GND" }
"#;

#[test]
fn resistors_divide_the_voltage_of_a_supply() {
    let (sim, board) = build(load(DIVIDER).unwrap());
    let [out, gnd] = ["OUT", "GND"].map(|name| board.net(name).unwrap());
    let volts = sim.voltage(out, gnd).unwrap();
    assert!((volts - 3.75).abs() < 1e-9, "{volts}");
}

#[test]
fn the_voltage_of_a_supply_can_change() {
    let (mut sim, board) = build(load(DIVIDER).unwrap());
    sim.source_set(board.supply("5V").unwrap(), 4.0);
    let [out, gnd] = ["OUT", "GND"].map(|name| board.net(name).unwrap());
    let volts = sim.voltage(out, gnd).unwrap();
    assert!((volts - 3.0).abs() < 1e-9, "{volts}");
}

/// Two cells in series: the inverter's input is on their middle, which is the
/// inverter's VCC.
#[test]
fn a_supply_can_be_above_another() {
    let text = r#"
        name = "stacked"
        [power.CELL]
        voltage = "4.5 V"
        reference = "GND"
        [power.TOP]
        voltage = "4.5 V"
        reference = "CELL"
        [pin]
        TOP = "TOP"
        Y = "U1.1Y"
        [component.U1]
        part = "SN74HC04N"
        pin = { VCC = "CELL", GND = "GND", 1A = "CELL", 2A = "GND", 3A = "GND", 4A = "GND", 5A = "GND", 6A = "GND" }
    "#;
    let (mut sim, board) = build(load(text).unwrap());
    assert_eq!(levels(&mut sim, &board, ["Y"]), [Level::Low]);
    let volts = sim.voltage(board.net("TOP").unwrap(), board.net("GND").unwrap()).unwrap();
    assert!((volts - 9.0).abs() < 1e-9, "{volts}");
}

#[test]
fn a_disabled_supply_leaves_its_net_to_something_else() {
    for loader in
        [load(DIVIDER).unwrap().power_disable("5V"), load(DIVIDER).unwrap().power_disable_all()]
    {
        let (mut sim, board) = build(loader);
        let [out, vcc, gnd] = ["OUT", "5V", "GND"].map(|name| board.net(name).unwrap());
        assert_eq!(board.supply("5V"), None);
        assert_eq!(sim.voltage(vcc, gnd), None);
        sim.source_add(vcc, gnd, 2.0);
        let volts = sim.voltage(out, gnd).unwrap();
        assert!((volts - 1.5).abs() < 1e-9, "{volts}");
    }
}

#[test]
fn the_supply_of_a_board_inside_another_is_disabled_by_itself_or_with_all() {
    let text =
        "name = \"two\"\n[component.A]\nboard = \"a.toml\"\n[component.B]\nboard = \"a.toml\"";
    let files: &[(&str, &[u8])] = &[("a.toml", DIVIDER.as_bytes())];
    let (_, board) = build(with_files(text, files).power_disable("A.5V"));
    assert_eq!(board.supply("A.5V"), None);
    assert!(board.supply("B.5V").is_some());
    let (_, board) = build(with_files(text, files).power_disable_all());
    assert_eq!((board.supply("A.5V"), board.supply("B.5V")), (None, None));
}

#[test]
fn a_supply_to_disable_has_to_exist() {
    let error = refused(load(DIVIDER).unwrap().power_disable("3V3"));
    assert_eq!(error.to_string(), "power.3V3: there is no such supply to disable");
}

/// The supplies of two boards, side by side from one ground to one net.
#[test]
fn supplies_that_two_boards_put_in_a_loop_are_refused() {
    let text = "name = \"two\"
        [component.A]\nboard = \"a.toml\"\npin = { 5V = \"B.5V\", GND = \"B.GND\" }
        [component.B]\nboard = \"a.toml\"";
    let files: &[(&str, &[u8])] = &[("a.toml", DIVIDER.as_bytes())];
    let error = refused(with_files(text, files));
    assert_eq!(error.to_string(), "B: power.5V: the supply is in a loop of supplies");
    build(with_files(text, files).power_disable("B.5V"));
    build(with_files(&text.replace(", GND = \"B.GND\"", ""), files));
}

#[test]
fn a_capacitor_and_a_crystal_are_on_their_nets() {
    let (sim, board) = build(
        load(
            "name = \"parts\"
             [component.C1]\ncapacitor = \"22 pF\"\npin = { 1 = \"X\" }
             [component.Y1]\ncrystal = \"16 MHz\"\npin = { 1 = \"X\" }",
        )
        .unwrap(),
    );
    let elements = sim.nets().elements_on(board.net("X").unwrap());
    let elements: Vec<_> = elements.map(|element| sim.nets().element(element)).collect();
    let x = board.net("X").unwrap();
    assert!(elements.iter().any(|element| matches!(element,
        Element::Capacitor { ends, capacitance }
            if ends[0] == x && *capacitance == Capacitance::from_pf(22))));
    assert!(elements.iter().any(|element| matches!(element,
        Element::Crystal { ends, crystal }
            if ends[0] == x && crystal.frequency == Frequency::from_mhz(16))));
    assert_ne!(board.net("C1.2"), board.net("Y1.2"));
}

#[test]
fn a_resonator_has_a_capacitor_from_either_end_to_its_pin_2() {
    let text = "name = \"y\"\n[component.Y1]\nresonator = \"16 MHz\"\ncapacitors = \"15 pF\"";
    let (sim, board) = build(load(text).unwrap());
    let [one, two, three] = ["Y1.1", "Y1.2", "Y1.3"].map(|pin| board.net(pin).unwrap());
    let elements: Vec<_> =
        sim.nets().elements_on(one).chain(sim.nets().elements_on(three)).collect();
    let elements: Vec<_> = elements.iter().map(|&element| sim.nets().element(element)).collect();
    let capacitance = Capacitance::from_pf(15);
    for end in [one, three] {
        assert!(elements.contains(&Element::Capacitor { ends: [end, two], capacitance }));
    }
    let crystal = Crystal::new(Frequency::from_mhz(16));
    assert!(elements.contains(&Element::Crystal { ends: [one, three], crystal }));
}

/// SSM3J372R datasheet, revision 8.0, section 3: 1 is the gate, 2 the source
/// and 3 the drain.
#[test]
fn a_transistor_switches_its_drain_to_its_source_while_its_gate_is_low() {
    for (gate, level) in [("GND", Level::High), ("5V", Level::Low)] {
        let text = format!(
            "name = \"switch\"
             [power.5V]\nvoltage = \"5 V\"\nreference = \"GND\"
             [pin]\nOUT = \"Q1.3\"
             [component.Q1]\npart = \"SSM3J372R\"\npin = {{ GATE = \"{gate}\", 2 = \"5V\" }}
             [component.R1]\nresistor = \"1 kohm\"\npin = {{ 1 = \"Q1.3\", 2 = \"GND\" }}"
        );
        let (mut sim, board) = build(load(&text).unwrap());
        assert_eq!(levels(&mut sim, &board, ["OUT"]), [level], "gate on {gate}");
    }
}

#[test]
fn a_resistor_is_within_its_tolerance() {
    let text = DIVIDER.replacen("pin = {", "tolerance = \"10 %\"\npin = {", 1);
    let volts: Vec<f64> = (0..20)
        .map(|seed| {
            let mut sim = Sim::with_seed(seed);
            let board = load(&text).unwrap().build(&mut sim).unwrap();
            sim.voltage(board.net("OUT").unwrap(), board.net("GND").unwrap()).unwrap()
        })
        .collect();
    let limits = [11.0, 9.0].map(|r1| 5.0 * 30.0 / (r1 + 30.0));
    assert!(volts.iter().all(|volts| (limits[0]..=limits[1]).contains(volts)), "{volts:?}");
    assert!(volts.iter().any(|&other| (other - volts[0]).abs() > 1e-6), "{volts:?}");
}

/// An AT28C16 with every address pin low, being read: its data pins show the
/// byte at address 0.
const ROM: &str = r#"
name = "rom"

[firmware]
component = "U1"
address = 0x1000_0000

[power.5V]
voltage = "5 V"
reference = "GND"

[component.U1]
part = "AT28C16-15PC"
pin = { VCC = "5V", GND = "GND", WE = "5V", CE = "GND", OE = "GND", A0 = "GND", A1 = "GND", A2 = "GND", A3 = "GND", A4 = "GND", A5 = "GND", A6 = "GND", A7 = "GND", A8 = "GND", A9 = "GND", A10 = "GND" }
"#;

/// The byte that the memory of [`ROM`] shows.
fn byte(sim: &mut Sim, board: &Board) -> u8 {
    let pins = [7, 6, 5, 4, 3, 2, 1, 0].map(|bit| format!("U1.I/O{bit}"));
    let levels = levels(sim, board, pins.each_ref().map(|pin| &pin[..]));
    levels.iter().fold(0, |byte, level| byte << 1 | u8::from(*level == Level::High))
}

#[test]
fn firmware_for_a_memory_goes_to_where_the_chip_sees_it() {
    let (mut sim, board) = build(load(ROM).unwrap().firmware(hex(0x1000_0000, &[0xA5])));
    assert_eq!(byte(&mut sim, &board), 0xA5);
    // What the firmware leaves is erased.
    let (mut sim, board) = build(load(ROM).unwrap().firmware(hex(0x1000_0001, &[0xA5])));
    assert_eq!(byte(&mut sim, &board), 0xFF);
}

#[test]
fn a_memory_holds_its_contents_and_the_firmware_over_them() {
    let text = ROM.replace("pin =", "contents = \"rom.bin\"\npin =");
    let files: &[(&str, &[u8])] = &[("rom.bin", &[0x3C; 2048])];
    let (mut sim, board) = build(with_files(&text, files));
    assert_eq!(byte(&mut sim, &board), 0x3C);
    let (mut sim, board) = build(with_files(&text, files).firmware(hex(0x1000_0001, &[0xA5])));
    assert_eq!(byte(&mut sim, &board), 0x3C);
}

#[test]
fn firmware_outside_the_memory_is_refused() {
    for address in [0x0FFF_FFFF, 0x1000_07FF, 0x1000_0800] {
        let error = refused(load(ROM).unwrap().firmware(hex(address, &[1, 2])));
        assert_eq!(error.key, "component.U1.firmware");
        let why = format!(
            "2 bytes at 0x{address:08X} are outside the AT28C16-15PC, which is at 0x10000000"
        );
        assert_eq!(error.message, why);
    }
    build(load(ROM).unwrap().firmware(hex(0x1000_07FE, &[1, 2])));
}

#[test]
fn a_memory_that_is_given_goes_in_place_of_the_files() {
    let text = MCU.replace("fuse", "memory = { eeprom = \"a.bin\" }\nfuse");
    let files: &[(&str, &[u8])] = &[("a.bin", &[0; 2000]), ("mcu.toml", text.as_bytes())];
    // The EEPROM has 1 kB, so what the file names does not fit.
    assert_eq!(refused(with_files(&text, files)).key, "component.U1");
    build(with_files(&text, files).memory("U1", "eeprom", [0; 1024]));
    build(with_files(&with_mcu(""), files).memory("UNO.U1", "eeprom", [0; 1024]));

    for component in ["U2", "R1", "UNO.U1"] {
        let error = refused(with_files(&text, files).memory(component, "eeprom", [0]));
        assert_eq!(error.message, format!("the board has no part {component}"));
    }
    let error = refused(with_files(&text, files).memory("U1", "rom", [0]));
    assert_eq!(error.key, "component.U1.memory.rom");
}

/// The program reads PINB while PB5 is on a resistor that leads nowhere:
/// `in r16, 0x03` and `rjmp .`, by the AVR Instruction Set Manual DS40002198B.
#[test]
fn a_board_allows_the_inputs_that_float_by_design() {
    const READ_PINB: &[u8] = &[0x03, 0xB1, 0xFF, 0xCF];
    let text = format!("{MCU}[component.R1]\nresistor = \"1 kohm\"\npin = {{ 1 = \"LED\" }}\n");
    let with = |on: &str| format!("{text}[allow]\nfloating-inputs = [{on:?}]");
    let run = |text: &str| {
        let (mut sim, _) = build(load(text).unwrap().firmware(hex(0, READ_PINB)));
        let stop = sim.run_until(Time::from_ms(100));
        let floats = sim.findings().iter().any(|found| found.kind == FindingKind::FloatingInput);
        (stop.is_ok(), floats)
    };
    assert_eq!(run(&text), (false, true));
    for on in ["LED", "R1.1", "U1.PB5"] {
        assert_eq!(run(&with(on)), (true, true), "{on}");
    }
    assert_eq!(run(&with("U1.PD7")), (false, true));
    let error = refused(load(&with("LEB")).unwrap());
    assert_eq!(error.to_string(), "allow.floating-inputs: LEB is on nothing");
}

#[test]
fn a_chip_has_no_address_for_its_firmware() {
    let text = MCU.replace("component = \"U1\"", "component = \"U1\"\naddress = 0");
    let error = refused(load(&text).unwrap().firmware(hex(0, LED_ON)));
    assert_eq!(error.message, "the ATmega328P-PU is no memory, so it has no address for firmware");
}

#[test]
fn a_board_without_a_place_for_firmware_takes_none() {
    let error = refused(load(DIVIDER).unwrap().firmware(hex(0, LED_ON)));
    assert_eq!(error.key, "firmware");
    let text = "name = \"b\"\n[component.A]\nboard = \"a.toml\"\nfirmware = \"on.hex\"";
    let files: &[(&str, &[u8])] = &[("a.toml", DIVIDER.as_bytes()), ("on.hex", b"")];
    assert_eq!(refused(with_files(text, files)).key, "A: firmware");
}

#[test]
fn a_file_that_cannot_be_read_is_an_error_at_what_names_it() {
    let text = with_mcu("");
    let error = refused(load(&text).unwrap());
    let why = "component.UNO.board: nothing reads mcu.toml: give the loader its files";
    assert_eq!(error.to_string(), why);
    let error = refused(with_files(&text, &[]));
    assert_eq!(error.to_string(), "component.UNO.board: cannot read mcu.toml: no such file");
}

#[test]
fn a_board_inside_itself_is_refused() {
    let (a, b) = (
        "name = \"a\"\n[component.B]\nboard = \"b.toml\"",
        "name = \"b\"\n[component.A]\nboard = \"a.toml\"",
    );
    let files: &[(&str, &[u8])] = &[("a.toml", a.as_bytes()), ("b.toml", b.as_bytes())];
    let error = refused(with_files(a, files));
    assert_eq!(error.to_string(), "B: component.A.board: the board a.toml contains itself");
}

#[test]
fn an_error_in_a_board_inside_another_says_in_which() {
    let inner = MCU.replace("CKDIV8", "CKDIV9");
    let error = refused(with_files(&with_mcu(""), &[("mcu.toml", inner.as_bytes())]));
    assert_eq!(error.key, "UNO: component.U1.fuse.CKDIV9");
    let inner = MCU.replace("name = \"mcu\"", "name = \"\"");
    let error = refused(with_files(&with_mcu(""), &[("mcu.toml", inner.as_bytes())]));
    assert_eq!(error.to_string(), "UNO: name: it is empty");
}

#[test]
fn what_a_part_does_not_have_is_refused_at_its_key() {
    for (from, to, key) in [
        ("ATmega328P-PU", "ATmega328P", "component.U1.part"),
        ("PB5 =", "PB9 =", "component.U1.pin.PB9"),
        ("PB5 =", "29 =", "component.U1.pin.29"),
        ("U1.PD7", "U1.PD9", "pin.D7"),
        ("fuse = {", "revision = \"Q\"\nfuse = {", "component.U1.revision"),
        ("CKDIV8 = 1", "CKDIV8 = 1, LOW = 0xFF", "component.U1.fuse.LOW"),
        ("fRC = \"typical\"", "fQ = \"typical\"", "component.U1.param.fQ"),
        ("fRC = \"typical\"", "fRC = \"5 V\"", "component.U1.param.fRC"),
    ] {
        assert_eq!(refused(load(&MCU.replace(from, to)).unwrap()).key, key, "{to}");
    }
}

#[test]
fn a_pin_given_by_its_pad_and_its_number_is_refused() {
    let error = refused(load(&MCU.replace("PB5 =", "19 = \"LED\", PB5 =")).unwrap());
    assert_eq!(error.key, "component.U1.pin.PB5");
    assert_eq!(error.message, "the pin is given as 19 already");
}

#[test]
fn a_pin_that_a_board_inside_another_does_not_have_is_refused() {
    let files: &[(&str, &[u8])] = &[("mcu.toml", MCU.as_bytes())];
    for (pin, why) in [("UNO.D8", "UNO has no pin D8"), ("UNO.U2.PD7", "UNO has no component U2")] {
        let error = refused(with_files(&with_mcu(&format!("[pin]\nA = \"{pin}\"")), files));
        assert_eq!((&error.key[..], &error.message[..]), ("pin.A", why));
    }
}

#[test]
fn a_pin_with_the_name_of_a_net_that_it_is_not_on_is_refused() {
    let error = refused(load(&DIVIDER.replace("OUT = \"OUT\"", "OUT = \"GND\"")).unwrap());
    assert_eq!(error.key, "pin.OUT");
}

#[test]
fn a_board_by_a_name_that_microsim_does_not_have_is_refused() {
    let text = "name = \"b\"\n[component.A]\nboard = \"uno\"";
    assert_eq!(
        refused(load(text).unwrap()).message,
        "Microsim has no board uno. It has arduino-uno-r3-sans-usb, esp32-c3-super-mini, \
         galactic-unicorn, nucleo-g071rb, raspberry-pi-pico, raspberry-pi-pico-w, xiao-nrf52840"
    );
}
