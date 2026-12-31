//! Tests build boards from small netlists of their own, written as KiCad
//! exports them, with parts from the standard catalogue.

use microsim_core::param::{Limits, Param};
use microsim_core::part::SetupError;
use microsim_core::sim::net::{Drive, Electrical, Element, Level, NetId, Rails};
use microsim_core::sim::{Sim, Stop, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentId, FindingKind};
use microsim_netlist::{Netlist, kicad_read};
use microsim_parts::description::{Description, Supply};
use microsim_parts::io::um245r;
use microsim_parts::memory::{at27c1024, at28c16};
use microsim_parts::testing::supply_pins;

use crate::catalogue::{self, standard};
use crate::{Board, Builder, Catalogue, Error, Model, Part};

/// Longer than any part's delay.
const SETTLE: Time = Time::from_us(1);

/// A netlist of `components`, each a reference and a value, and of `nets`,
/// each a name and the pins on it.
fn netlist(components: &[(&str, &str)], nets: &[(&str, &[(&str, u8)])]) -> Netlist {
    let components: String = components
        .iter()
        .map(|(reference, value)| format!("(comp (ref {reference}) (value {value}))"))
        .collect();
    let nets: String = nets
        .iter()
        .enumerate()
        .map(|(code, (name, nodes))| {
            let nodes: String = nodes
                .iter()
                .map(|(reference, pin)| format!("(node (ref {reference}) (pin {pin}))"))
                .collect();
            format!("(net (code {}) (name \"{name}\") {nodes})", code + 1)
        })
        .collect();
    kicad_read(&format!("(export (version D) (components {components}) (nets {nets}))")).unwrap()
}

/// A 74LS00 whose first gate has its inputs on /A and /B and its output on
/// /Y, with the rest of its pins unconnected.
fn nand() -> Netlist {
    netlist(
        &[("U1", "74LS00")],
        &[
            ("VCC", &[("U1", 14)]),
            ("GND", &[("U1", 7)]),
            ("/A", &[("U1", 1)]),
            ("/B", &[("U1", 2)]),
            ("/Y", &[("U1", 3)]),
        ],
    )
}

/// Drive `net` from a new driver of `bench`'s.
fn drive(sim: &mut Sim, bench: ComponentId, net: NetId, drive: Drive) {
    let driver = sim.build(bench).driver_add(net, Electrical::PLACEHOLDER);
    sim.drive(driver, drive);
}

/// Build `netlist` with the standard catalogue on a simulation of its own.
fn build(netlist: &Netlist) -> Result<(Sim, Board), Error> {
    let mut sim = Sim::new();
    let catalogue = standard();
    let board = Builder::new(netlist, &catalogue, "VCC", "GND").volts(5.0).build(&mut sim)?;
    Ok((sim, board))
}

/// Why `netlist` does not build with the standard catalogue.
fn build_error(netlist: &Netlist) -> Error {
    match build(netlist) {
        Ok(_) => panic!("the board built"),
        Err(error) => error,
    }
}

/// The level of `net` once the board has settled.
fn settled(mut sim: Sim, net: NetId) -> Level {
    assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
    sim.nets().level_at(net, SETTLE)
}

#[test]
fn parts_run_on_the_nets_of_the_netlist() {
    for (a, b, y) in
        [(Drive::High, Drive::High, Level::Low), (Drive::High, Drive::Low, Level::High)]
    {
        let (mut sim, board) = build(&nand()).unwrap();
        let bench = sim.component_add("bench", None);
        sim.rails_set(bench, board.rails().unwrap());
        drive(&mut sim, bench, board.net("/A").unwrap(), a);
        drive(&mut sim, bench, board.net("/B").unwrap(), b);
        assert_eq!(settled(sim, board.net("/Y").unwrap()), y);
    }
}

/// A placed part's outputs connect their nets to the board's supply
/// nets, so their voltages follow from a source between those.
#[test]
fn a_placed_parts_outputs_are_at_the_voltages_of_the_boards_supply_nets() {
    let (netlist, catalogue, mut sim) = (nand(), standard(), Sim::new());
    sim.allow(FindingKind::UnknownVoltage);
    let board = Builder::new(&netlist, &catalogue, "VCC", "GND").build(&mut sim).unwrap();
    let [vcc, gnd, y] = ["VCC", "GND", "/Y"].map(|name| board.net(name).unwrap());
    assert_eq!(board.rails(), Some(Rails { vcc, gnd }));
    assert_eq!(sim.rails(board.component("U1").unwrap()), board.rails());
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, board.rails().unwrap());
    drive(&mut sim, bench, board.net("/A").unwrap(), Drive::High);
    drive(&mut sim, bench, board.net("/B").unwrap(), Drive::Low);
    assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
    assert_eq!(sim.voltage(y, vcc), Some(0.0));
    assert_eq!(sim.voltage(y, gnd), None, "nothing says what the supply's voltage is");
    sim.source_add(vcc, gnd, 5.0);
    assert_eq!(sim.voltage(y, gnd), Some(5.0));
}

#[test]
fn a_board_with_a_voltage_holds_it_between_its_supply_nets() {
    let (netlist, catalogue) = (nand(), standard());
    let mut sim = Sim::new();
    let board = Builder::new(&netlist, &catalogue, "VCC", "GND").volts(3.3).build(&mut sim);
    let Rails { vcc, gnd } = board.unwrap().rails().unwrap();
    assert_eq!(sim.voltage(vcc, gnd), Some(3.3));
}

#[test]
fn nets_keep_the_netlists_names() {
    let netlist = netlist(
        &[("U1", "74LS00")],
        &[("VCC", &[("U1", 14)]), ("GND", &[("U1", 7)]), ("", &[("U1", 3)])],
    );
    let (sim, board) = build(&netlist).unwrap();
    assert_eq!(sim.nets().name(board.net("VCC").unwrap()), "VCC");
    assert_eq!(sim.nets().name(board.pin("U1", "3").unwrap()), "net 3");
    assert_eq!(board.net(""), None);
}

#[test]
fn inputs_tied_to_the_supply_read_as_its_levels() {
    let netlist = netlist(
        &[("U1", "74LS04")],
        &[
            ("VCC", &[("U1", 14), ("U1", 1)]),
            ("GND", &[("U1", 7), ("U1", 3)]),
            ("/1Y", &[("U1", 2)]),
            ("/2Y", &[("U1", 4)]),
        ],
    );
    let (sim, board) = build(&netlist).unwrap();
    let (y1, y2) = (board.net("/1Y").unwrap(), board.net("/2Y").unwrap());
    assert_eq!(sim.nets().level(board.net("VCC").unwrap()), Level::High);
    assert_eq!(sim.nets().level(board.net("GND").unwrap()), Level::Low);
    let mut sim = sim;
    assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
    assert_eq!([y1, y2].map(|net| sim.nets().level_at(net, SETTLE)), [Level::Low, Level::High]);
}

#[test]
fn an_unconnected_pin_floats_on_a_net_of_its_own() {
    let netlist = netlist(
        &[("U1", "74LS04")],
        &[("VCC", &[("U1", 14)]), ("GND", &[("U1", 7)]), ("/1Y", &[("U1", 2)])],
    );
    let (sim, board) = build(&netlist).unwrap();
    let a = board.pin("U1", "1").unwrap();
    assert_eq!(sim.nets().name(a), "U1 pin 1");
    assert_eq!(sim.nets().level(a), Level::Floating);
    assert_eq!(settled(sim, board.net("/1Y").unwrap()), Level::Unknown);
}

#[test]
fn a_component_the_catalogue_does_not_have_is_an_error() {
    let netlist = netlist(
        &[("U1", "74LS00"), ("D1", "RED")],
        &[("VCC", &[("U1", 14)]), ("GND", &[("U1", 7)])],
    );
    let error = build_error(&netlist);
    assert_eq!(error, Error::Unknown { reference: "D1".into(), value: "RED".into() });
    assert_eq!(error.to_string(), "D1 is a RED, which the catalogue does not have");
}

#[test]
fn a_left_out_component_keeps_its_reason_and_its_nets() {
    let netlist = netlist(
        &[("U1", "74LS00"), ("D1", "RED"), ("D2", "RED"), ("R1", "220")],
        &[
            ("VCC", &[("U1", 14)]),
            ("GND", &[("U1", 7), ("D1", 1)]),
            ("/Y", &[("U1", 3), ("R1", 1)]),
            ("", &[("R1", 2), ("D1", 2)]),
        ],
    );
    let catalogue = standard();
    let mut sim = Sim::new();
    let board = Builder::new(&netlist, &catalogue, "VCC", "GND")
        .leave_out("R1", "the LED's resistor")
        .leave_out_value("RED", "an LED")
        .build(&mut sim)
        .unwrap();
    let left_out = [("D1", "an LED"), ("D2", "an LED"), ("R1", "the LED's resistor")];
    let left_out = left_out.map(|(reference, reason)| (reference.to_owned(), reason.to_owned()));
    assert_eq!(board.left_out(), left_out);
    assert_eq!(board.pin("R1", "1"), board.net("/Y"));
    assert_eq!(board.pin("R1", "2"), board.pin("D1", "2"));
    assert_eq!(board.pin("D2", "1"), None);
}

#[test]
fn a_placed_component_takes_its_own_part() {
    let netlist = netlist(
        &[("U1", "NAND")],
        &[
            ("VCC", &[("U1", 14)]),
            ("GND", &[("U1", 7)]),
            ("/A", &[("U1", 1)]),
            ("/B", &[("U1", 2)]),
            ("/Y", &[("U1", 3)]),
        ],
    );
    let catalogue = standard();
    let mut sim = Sim::new();
    let nand = catalogue.get("74LS00").unwrap().clone();
    let board = Builder::new(&netlist, &catalogue, "VCC", "GND")
        .volts(5.0)
        .place("U1", nand)
        .build(&mut sim)
        .unwrap();
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, board.rails().unwrap());
    drive(&mut sim, bench, board.net("/A").unwrap(), Drive::High);
    drive(&mut sim, bench, board.net("/B").unwrap(), Drive::High);
    assert_eq!(settled(sim, board.net("/Y").unwrap()), Level::Low);
}

/// A finding names the component whose model made it, by its reference
/// and value: of two 74HC74s clocked together, the one whose 1D floats.
#[test]
fn a_finding_names_its_component() {
    let netlist = netlist(
        &[("U1", "74HC74"), ("U2", "74HC74")],
        &[
            (
                "VCC",
                &[1, 4, 10, 13, 14]
                    .iter()
                    .flat_map(|&pin| [("U1", pin), ("U2", pin)])
                    .collect::<Vec<_>>(),
            ),
            ("GND", &[("U1", 7), ("U1", 2), ("U1", 12), ("U2", 7), ("U2", 12)]),
            ("/CLK", &[("U1", 3), ("U1", 11), ("U2", 3), ("U2", 11)]),
        ],
    );
    let (mut sim, board) = build(&netlist).unwrap();
    let clock = sim
        .component_build("bench", None)
        .on(board.rails().unwrap())
        .driver_add(board.net("/CLK").unwrap(), Electrical::PLACEHOLDER);
    sim.drive(clock, Drive::Low);
    sim.driver_schedule(clock, Drive::High, SETTLE);
    sim.allow(FindingKind::FloatingInput);
    assert_eq!(sim.run_until(Time::from_us(2)), Ok(Stop::Deadline));
    let u2 = board.component("U2").unwrap();
    let found: Vec<_> =
        sim.findings().iter().map(|finding| (finding.kind, finding.component)).collect();
    assert_eq!(found, [(FindingKind::FloatingInput, u2)]);
    assert_eq!(sim.component(u2).reference, "U2");
    assert_eq!(sim.component(u2).value.as_deref(), Some("74HC74"));
}

#[test]
fn an_alias_places_a_value_as_another() {
    let netlist = netlist(
        &[("U1", "7400")],
        &[("VCC", &[("U1", 14)]), ("GND", &[("U1", 7)]), ("/Y", &[("U1", 3)])],
    );
    let mut catalogue = standard();
    assert!(catalogue.get("7400").is_none());
    catalogue.alias("7400", "74LS00");
    let mut sim = Sim::new();
    let board =
        Builder::new(&netlist, &catalogue, "VCC", "GND").volts(5.0).build(&mut sim).unwrap();
    // The gate's inputs float, so the gate drives Y unknown: the 74LS00 is
    // there.
    assert_eq!(settled(sim, board.net("/Y").unwrap()), Level::Unknown);
}

#[test]
fn a_supply_pin_off_its_supply_is_an_error() {
    let netlist = netlist(&[("U1", "74LS00")], &[("VCC", &[("U1", 7)]), ("GND", &[("U1", 14)])]);
    let error = build_error(&netlist);
    let expected = Error::Supply {
        reference: "U1".into(),
        pin: "14".into(),
        supply: "VCC".into(),
        net: Some("GND".into()),
    };
    assert_eq!(error, expected);
    assert_eq!(error.to_string(), "pin 14 of U1 is on GND, not on VCC");
}

#[test]
fn an_unconnected_supply_pin_is_an_error() {
    let netlist = netlist(&[("U1", "74LS00")], &[("VCC", &[("U1", 14)]), ("GND", &[])]);
    let error = build_error(&netlist);
    let expected =
        Error::Supply { reference: "U1".into(), pin: "7".into(), supply: "GND".into(), net: None };
    assert_eq!(error, expected);
}

#[test]
fn a_second_gnd_pin_off_gnd_is_an_error() {
    let netlist = netlist(
        &[("U1", "27C1024")],
        &[("VCC", &[("U1", 40)]), ("GND", &[("U1", 11)]), ("/X", &[("U1", 30)])],
    );
    let catalogue = standard();
    let mut sim = Sim::new();
    let eprom = Part::with_contents(&at27c1024::AT27C1024_45, vec![0; 2 * at27c1024::WORDS]);
    let error = Builder::new(&netlist, &catalogue, "VCC", "GND")
        .place("U1", eprom)
        .build(&mut sim)
        .map(|_| ())
        .unwrap_err();
    let expected = Error::Supply {
        reference: "U1".into(),
        pin: "30".into(),
        supply: "GND".into(),
        net: Some("/X".into()),
    };
    assert_eq!(error, expected);
}

#[test]
fn a_second_vcc_pin_off_vcc_is_an_error() {
    let netlist = netlist(
        &[("U1", "UM245R")],
        &[("VCC", &[("U1", 15)]), ("GND", &[("U1", 7), ("U1", 24)]), ("/X", &[("U1", 21)])],
    );
    let catalogue = standard();
    let mut sim = Sim::new();
    let module = Part::described(&um245r::UM245R);
    let error = Builder::new(&netlist, &catalogue, "VCC", "GND")
        .place("U1", module)
        .build(&mut sim)
        .map(|_| ())
        .unwrap_err();
    let expected = Error::Supply {
        reference: "U1".into(),
        pin: "21".into(),
        supply: "VCC".into(),
        net: Some("/X".into()),
    };
    assert_eq!(error, expected);
}

#[test]
fn a_netlist_without_a_supply_net_is_an_error() {
    let netlist = netlist(&[("U1", "74LS00")], &[("+5V", &[("U1", 14)]), ("GND", &[("U1", 7)])]);
    assert_eq!(build_error(&netlist), Error::NoSupply { name: "VCC".into() });
}

#[test]
fn a_pin_that_the_package_does_not_have_is_an_error() {
    for pin in [0, 15] {
        let netlist = netlist(
            &[("U1", "74LS00")],
            &[("VCC", &[("U1", 14)]), ("GND", &[("U1", 7)]), ("/X", &[("U1", pin)])],
        );
        let expected = Error::NoSuchPin { reference: "U1".into(), pin: pin.to_string() };
        assert_eq!(build_error(&netlist), expected);
    }
}

#[test]
fn a_name_that_the_netlist_does_not_have_is_an_error() {
    let netlist = nand();
    let catalogue = standard();
    let builder = || Builder::new(&netlist, &catalogue, "VCC", "GND");
    let part = catalogue.get("74LS00").unwrap().clone();
    let errors = [
        builder().leave_out("U2", "not there").build(&mut Sim::new()).unwrap_err(),
        builder().place("U2", part).build(&mut Sim::new()).unwrap_err(),
        builder().leave_out_value("RED", "not there").build(&mut Sim::new()).unwrap_err(),
    ];
    assert_eq!(
        errors,
        [
            Error::NotInNetlist { reference: "U2".into() },
            Error::NotInNetlist { reference: "U2".into() },
            Error::NoSuchValue { value: "RED".into() },
        ]
    );
}

#[test]
fn a_component_both_placed_and_left_out_is_an_error() {
    let netlist = nand();
    let catalogue = standard();
    let part = catalogue.get("74LS00").unwrap().clone();
    let error = Builder::new(&netlist, &catalogue, "VCC", "GND")
        .place("U1", part)
        .leave_out("U1", "both")
        .build(&mut Sim::new())
        .unwrap_err();
    assert_eq!(error, Error::PlacedAndLeftOut { reference: "U1".into() });
}

#[test]
fn two_nets_of_one_name_are_an_error() {
    let netlist = netlist(
        &[("U1", "74LS00")],
        &[
            ("VCC", &[("U1", 14)]),
            ("GND", &[("U1", 7)]),
            ("/A", &[("U1", 1)]),
            ("/A", &[("U1", 2)]),
        ],
    );
    assert_eq!(build_error(&netlist), Error::TwoNets { name: "/A".into() });
}

#[test]
fn the_standard_catalogue_has_each_part_with_a_package() {
    let values: Vec<_> = standard().values().map(str::to_owned).collect();
    assert_eq!(
        values,
        [
            "74F189",
            "74HC00",
            "74HC04",
            "74HC08",
            "74HC10",
            "74HC138",
            "74HC153",
            "74HC154",
            "74HC161",
            "74HC165",
            "74HC244",
            "74HC245",
            "74HC283",
            "74HC32",
            "74HC540",
            "74HC573",
            "74HC595",
            "74HC74",
            "74HC86",
            "74HCS138",
            "74HCT04",
            "74HCT138",
            "74HCT139",
            "74HCT151",
            "74HCT161",
            "74HCT574",
            "74LS00",
            "74LS02",
            "74LS04",
            "74LS08",
            "74LS107",
            "74LS138",
            "74LS139",
            "74LS157",
            "74LS161",
            "74LS173",
            "74LS245",
            "74LS273",
            "74LS283",
            "74LS32",
            "74LS593",
            "74LS76",
            "74LS86",
            "AS6C62256",
            "CD4017B",
        ]
    );
}

#[test]
fn each_part_of_the_standard_catalogue_goes_on_a_board_by_its_supply_pins() {
    let catalogue = standard();
    for value in catalogue.values() {
        let part = catalogue.get(value).unwrap();
        let Model::Described(description, _) = part.model else { panic!("{value}") };
        let [vcc, gnd] = supply_pins(description)
            .map(|pins| pins.into_iter().map(|pin| ("U1", pin)).collect::<Vec<_>>());
        let netlist = netlist(&[("U1", value)], &[("VCC", &vcc), ("GND", &gnd)]);
        let board = build(&netlist).unwrap_or_else(|error| panic!("{value}: {error}")).1;
        assert!(board.pin("U1", &part.pins().to_string()).is_some(), "{value}");
    }
}

/// An AT28C16 placed with its contents reads them back. Its pins are as
/// in Atmel's datasheet 0540B: A0 on 8, A1 to A10 on 7 to 1, 23, 22 and 19,
/// D0 on 9, CE on 18, OE on 20 and WE on 21.
#[test]
fn an_at28c16_is_placed_with_its_contents() {
    let grounded = [12, 7, 6, 5, 4, 3, 2, 1, 23, 22, 19].map(|pin| ("U1", pin));
    let netlist = netlist(
        &[("U1", "28C16")],
        &[
            ("VCC", &[("U1", 24)]),
            ("GND", &grounded),
            ("/A0", &[("U1", 8)]),
            ("/CE", &[("U1", 18)]),
            ("/OE", &[("U1", 20)]),
            ("/WE", &[("U1", 21)]),
            ("/D0", &[("U1", 9)]),
        ],
    );
    let catalogue = standard();
    let mut contents = vec![0; 2048];
    contents[1] = 1;
    let part = Part::with_contents(&at28c16::AT28C16_15, contents);
    let mut sim = Sim::new();
    let board = Builder::new(&netlist, &catalogue, "VCC", "GND")
        .volts(5.0)
        .place("U1", part)
        .build(&mut sim)
        .unwrap();
    let eeprom = board.part("U1").unwrap().handle::<at28c16::Eeprom>().unwrap().clone();
    assert_eq!(eeprom.memory(&mut sim)[..3], [0, 1, 0]);
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, board.rails().unwrap());
    let drives =
        [("/A0", Drive::High), ("/CE", Drive::Low), ("/OE", Drive::Low), ("/WE", Drive::High)];
    for (name, level) in drives {
        drive(&mut sim, bench, board.net(name).unwrap(), level);
    }
    assert_eq!(settled(sim, board.net("/D0").unwrap()), Level::High);
}

/// SSM3J372R datasheet, revision 8.0, section 3: 1 is the gate, 2 the source
/// and 3 the drain.
#[test]
fn an_ssm3j372r_from_the_catalogue_switches_its_drain_to_its_source() {
    let netlist = netlist(
        &[("Q1", "SSM3J372R")],
        &[("VCC", &[("Q1", 2)]), ("GND", &[("Q1", 1)]), ("/OUT", &[("Q1", 3)])],
    );
    let mut catalogue = Catalogue::new();
    catalogue.insert("SSM3J372R", catalogue::ssm3j372r());
    let mut sim = Sim::new();
    let board =
        Builder::new(&netlist, &catalogue, "VCC", "GND").volts(5.0).build(&mut sim).unwrap();
    assert_eq!(settled(sim, board.net("/OUT").unwrap()), Level::High);
}

/// A resistor goes on a board without supply pins, and one from VCC pulls
/// its other end up.
#[test]
fn a_resistor_from_vcc_pulls_its_net_up() {
    let nets: [(&str, &[(&str, u8)]); 3] =
        [("VCC", &[("R1", 1)]), ("GND", &[]), ("/A", &[("R1", 2)])];
    let netlist = netlist(&[("R1", "10K")], &nets);
    let mut catalogue = standard();
    catalogue.insert("10K", catalogue::resistor(Resistance::from_ohms(10_000)));
    let mut sim = Sim::new();
    let board = Builder::new(&netlist, &catalogue, "VCC", "GND").build(&mut sim).unwrap();
    let (rails, net) = (board.rails().unwrap(), board.net("/A").unwrap());
    sim.source_add(rails.vcc, rails.gnd, 5.0);
    assert_eq!(sim.voltage(net, rails.gnd), Some(5.0));
    assert_eq!(settled(sim, net), Level::High);
}

/// R1 of `value`, drawn as `symbol` of KiCad's library `Device`, from VCC to
/// /A.
fn pull_up(symbol: &str, value: &str) -> Netlist {
    kicad_read(&format!(
        "(export (version D)
           (components (comp (ref R1) (value \"{value}\") (libsource (lib Device) (part {symbol}))))
           (nets
             (net (code 1) (name VCC) (node (ref R1) (pin 1)))
             (net (code 2) (name GND))
             (net (code 3) (name /A) (node (ref R1) (pin 2)))))"
    ))
    .unwrap()
}

/// The resistance of R1 on the board of `netlist`, with resistors read with
/// `tolerance`, on a simulation with `seed`.
fn resistance_read(
    netlist: &Netlist,
    tolerance: Option<f64>,
    seed: u64,
    choose: impl FnOnce(Builder) -> Builder,
) -> Result<f64, Error> {
    let mut catalogue = standard();
    catalogue.resistors_read(tolerance);
    let mut sim = Sim::with_seed(seed);
    let board = choose(Builder::new(netlist, &catalogue, "VCC", "GND")).build(&mut sim)?;
    let net = board.net("/A").unwrap();
    let element = sim.nets().elements_on(net).next().unwrap();
    let Element::Resistor { resistance, .. } = sim.nets().element(element) else {
        panic!("R1 is a resistor");
    };
    Ok(resistance.as_ohms())
}

#[test]
fn a_resistor_of_a_netlist_has_the_resistance_that_its_value_says() {
    for (symbol, value, ohms) in [
        ("R", "10K", 10_000.0),
        ("R_Small", "4k7", 4_700.0),
        ("R_US", "330R", 330.0),
        ("R_Small_US", "2.2 Mohm", 2_200_000.0),
    ] {
        for seed in 0..5 {
            let read = resistance_read(&pull_up(symbol, value), None, seed, |board| board);
            assert_eq!(read, Ok(ohms), "{symbol} {value}");
        }
    }
}

#[test]
fn a_resistor_with_a_tolerance_is_anywhere_in_it() {
    let netlist = pull_up("R", "10K");
    let read = |seed| resistance_read(&netlist, Some(5.0), seed, |board| board).unwrap();
    let values: Vec<_> = (0..100).map(read).collect();
    assert!(values.iter().all(|value| (9_500.0..=10_500.0).contains(value)), "{values:?}");
    assert!(values.iter().any(|&value| value < 9_600.0), "{values:?}");
    assert!(values.iter().any(|&value| value > 10_400.0), "{values:?}");
    let highest = resistance_read(&netlist, Some(5.0), 0, |b| b.params("R1", Param::Maximum));
    assert_eq!(highest, Ok(10_500.0));
}

#[test]
fn a_board_sets_the_resistance_of_one_resistor() {
    let netlist = pull_up("R", "10K");
    let set = |tolerance| {
        resistance_read(&netlist, tolerance, 0, |board| board.param("R1", "R", "9.8 kohm"))
    };
    // One of unknown tolerance can be any.
    assert_eq!(set(None), Ok(9_800.0));
    assert_eq!(set(Some(5.0)), Ok(9_800.0));
    assert_eq!(
        set(Some(1.0)).unwrap_err().to_string(),
        "R1: parameter R: 9.8 kΩ is outside the datasheet's limits, 9.9 kΩ to 10.1 kΩ"
    );
}

#[test]
fn a_resistor_whose_value_cannot_be_read_is_an_error() {
    let error = |symbol, value| {
        resistance_read(&pull_up(symbol, value), None, 0, |board| board).unwrap_err().to_string()
    };
    assert_eq!(error("R", "330"), "R1: \"330\" needs a unit: uΩ, mΩ, Ω, kΩ, MΩ, GΩ");
    assert_eq!(error("R", "0R"), "R1: a resistor of zero, which joins two nets, is not modelled");
    assert_eq!(error("R_Potentiometer", "10K"), "R1 is a 10K, which the catalogue does not have");
}

#[test]
fn resistors_are_read_only_when_the_catalogue_is_told_to() {
    assert_eq!(
        build_error(&pull_up("R", "10K")).to_string(),
        "R1 is a 10K, which the catalogue does not have"
    );
}

#[test]
fn a_part_of_the_catalogue_goes_before_a_resistor_read_from_the_netlist() {
    let netlist = pull_up("R", "10K");
    let mut catalogue = standard();
    catalogue.resistors_read(None);
    catalogue.insert("10K", catalogue::resistor(Resistance::from_ohms(12_000)));
    let mut sim = Sim::new();
    let board = Builder::new(&netlist, &catalogue, "VCC", "GND").build(&mut sim).unwrap();
    let r1 = sim.build(board.component("R1").unwrap());
    let resistance = board.parameters("R1").unwrap().resistance("R", &r1);
    assert_eq!(resistance, Resistance::from_ohms(12_000));
}

/// A 74HC595 whose inputs are on nets of their own, and a red LED.
fn shift_register() -> Netlist {
    netlist(
        &[("U1", "74HC595"), ("D1", "RED")],
        &[
            ("VCC", &[("U1", 16), ("U1", 10)]),
            ("GND", &[("U1", 8), ("U1", 13), ("U1", 14), ("U1", 11)]),
            ("/RCLK", &[("U1", 12)]),
            ("/SRCLR", &[]),
            ("/QA", &[("U1", 15), ("D1", 2)]),
        ],
    )
}

/// What `choose` makes of the parameter tpd(RCLK-Q) of the shift register's
/// U1, on a simulation with `seed` that `params` chooses for.
fn storage_delay(
    seed: u64,
    params: Param,
    choose: impl FnOnce(Builder) -> Builder,
) -> Result<Time, Error> {
    let (netlist, catalogue) = (shift_register(), standard());
    let mut sim = Sim::with_seed(seed);
    sim.params_set(params);
    let builder =
        Builder::new(&netlist, &catalogue, "VCC", "GND").volts(4.5).leave_out("D1", "an LED");
    let board = choose(builder).build(&mut sim)?;
    let u1 = board.component("U1").unwrap();
    let delay = board.parameters("U1").unwrap().time("tpd(RCLK-Q)", &sim.build(u1));
    Ok(delay)
}

const NS: fn(u64) -> Time = Time::from_ns;

/// SCLS041 rev J section 6.7: 17 ns typical and 37 ns at most.
#[test]
fn a_parameter_is_chosen_by_itself_or_for_its_component_or_by_the_simulation() {
    let delay = |params, choose: fn(Builder) -> Builder| storage_delay(1, params, choose).unwrap();
    assert_eq!(delay(Param::Maximum, |board| board), NS(37));
    assert_eq!(delay(Param::Maximum, |board| board.params("U1", Param::Typical)), NS(17));
    assert_eq!(delay(Param::Maximum, |board| board.param("U1", "tpd(RCLK-Q)", "30 ns")), NS(30));
    let both = delay(Param::Maximum, |board| {
        board.param("U1", "tpd(RCLK-Q)", "30 ns").params("U1", Param::Typical)
    });
    assert_eq!(both, NS(30));
    let forced = delay(Param::Maximum, |board| board.param_force("U1", "tpd(RCLK-Q)", NS(50)));
    assert_eq!(forced, NS(50));
}

#[test]
fn a_parameter_that_nothing_chooses_follows_from_the_seed() {
    let delays: Vec<_> =
        (0..8).map(|seed| storage_delay(seed, Param::Random, |board| board).unwrap()).collect();
    assert!(delays.iter().all(|delay| (NS(17)..=NS(37)).contains(delay)), "{delays:?}");
    assert!(delays.iter().any(|&delay| delay != delays[0]), "{delays:?}");
}

#[test]
fn a_parameter_that_a_component_cannot_have_is_an_error() {
    let error = |choose: fn(Builder) -> Builder| {
        storage_delay(0, Param::Random, choose).unwrap_err().to_string()
    };
    assert_eq!(
        error(|board| board.param("U1", "tpd", "30 ns")),
        "U1: no parameter tpd, only tpd(SRCLK-QH'), tpd(RCLK-Q), tPHL, ten, tdis, ROL, ROH"
    );
    assert_eq!(
        error(|board| board.param("U1", "ten", "38 ns")),
        "U1: parameter ten: 38 ns is outside the datasheet's limits, at most 37 ns"
    );
    assert_eq!(error(|board| board.param("U2", "ten", "30 ns")), "the netlist has no U2");
    assert_eq!(error(|board| board.params("U2", Param::Typical)), "the netlist has no U2");
    assert_eq!(
        error(|board| board.params("D1", Param::Typical)),
        "D1: it is left out, so it has no parameters"
    );
    let absent = storage_delay(0, Param::Random, |board| board.param("U1", "tpd", "30 ns"));
    let absent = absent.unwrap_err();
    assert!(std::error::Error::source(&absent).unwrap().is::<SetupError>());
}

/// SCLS041 rev J section 6.7: QA follows RCLK by tpd, here as the board sets
/// it. What the registers hold after power-up is not known, so SRCLR clears
/// the shift register first.
#[test]
fn a_parameter_that_the_board_sets_moves_the_edge_at_the_pin() {
    let mut netlist = shift_register();
    // SRCLR, on pin 10, goes from VCC to a net that the bench drives.
    let srclr = netlist.nets[0].nodes.pop().unwrap();
    netlist.nets[3].nodes.push(srclr);
    let catalogue = standard();
    let mut sim = Sim::new();
    let board = Builder::new(&netlist, &catalogue, "VCC", "GND")
        .volts(4.5)
        .leave_out("D1", "an LED")
        .param("U1", "tpd(RCLK-Q)", "30 ns")
        .build(&mut sim)
        .unwrap();
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, board.rails().unwrap());
    drive(&mut sim, bench, board.net("/SRCLR").unwrap(), Drive::Low);
    let rclk = sim.build(bench).driver_add(board.net("/RCLK").unwrap(), Electrical::PLACEHOLDER);
    sim.drive(rclk, Drive::Low);
    sim.build(bench).spawn(move |cx| async move {
        cx.delay(NS(100)).await;
        cx.drive(rclk, Drive::High);
    });
    assert_eq!(sim.run_until(SETTLE), Ok(Stop::Deadline));
    let qa = sim.nets().history(board.net("/QA").unwrap());
    assert_eq!(qa.last(), Some(&(NS(130), Level::Low)));
}

/// The board of a 74HC595, without a voltage or with one outside the 2 V to 6 V
/// of SCLS041 rev J section 6.3.
#[test]
fn a_board_whose_voltage_does_not_suit_a_part_is_a_finding() {
    let (netlist, catalogue) = (shift_register(), standard());
    let fault = |choose: fn(Builder) -> Builder| {
        let mut sim = Sim::new();
        let builder = Builder::new(&netlist, &catalogue, "VCC", "GND").leave_out("D1", "an LED");
        choose(builder).build(&mut sim).unwrap();
        sim.run_until(SETTLE).unwrap_err().to_string()
    };
    assert_eq!(
        fault(|board| board),
        "U1 (74HC595): VCC had no known voltage on VCC at 0 s \
         (allow UnknownVoltage findings if intended)"
    );
    assert_eq!(
        fault(|board| board.volts(7.0)),
        "U1 (74HC595): VCC (2 V to 6 V) was outside its operating range on VCC at 0 s \
         (allow SupplyRange findings if intended)"
    );
}

/// A package with more than two ground pins has each of them checked.
#[test]
fn a_third_gnd_pin_off_gnd_is_an_error() {
    static PART: Description = Description {
        names: &[],
        pins: &["VCC", "GND", "GND", "GND"],
        supply: Supply {
            vcc: "VCC",
            gnd: "GND",
            range: Limits { minimum: None, typical: None, maximum: None },
            io: None,
            backup: None,
        },
        outputs: &[],
        contents: None,
        columns: &[],
    };
    let netlist = netlist(
        &[("U1", "X")],
        &[("VCC", &[("U1", 1)]), ("GND", &[("U1", 2), ("U1", 3)]), ("/X", &[("U1", 4)])],
    );
    let error = Builder::new(&netlist, &Catalogue::new(), "VCC", "GND")
        .place("U1", Part::described(&PART))
        .build(&mut Sim::new())
        .unwrap_err();
    assert_eq!(error.to_string(), "pin 4 of U1 is on /X, not on GND");
}
