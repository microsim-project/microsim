//! What each part drives through, against its datasheet, and what a loaded pin
//! does.

use microsim_core::param::{Param, Parameters};
use microsim_core::sim::net::{Element, NetId, Rails};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Resistance;
use microsim_core::{ComponentFault, Fault, FindingKind};

use crate::DESCRIBED;
use crate::description::Description;
use crate::description::testing::Bench;

/// The part that is sold as `name`.
fn part(name: &str) -> &'static Description {
    let mut parts =
        DESCRIBED.iter().filter(|part| part.names.iter().any(|(sold, _)| *sold == name));
    parts.next().unwrap_or_else(|| panic!("no {name}"))
}

/// What each kind of output of the part `name` drives low and high through at
/// `volts`, in ohms to three digits or so, and the most that it may sink, in
/// milliamperes.
fn ohms(name: &str, param: Param, volts: f64) -> Vec<[f64; 3]> {
    let part = part(name);
    let mut sim = Sim::new();
    let u1 = sim.component_add("U1", None);
    let parameters = Parameters::new(part.parameters(&part.columns[0])).params(param);
    let builder = sim.build(u1).choosing(&parameters);
    let outputs = part.outputs.iter().map(|output| {
        let electrical = output.of(&builder).at(volts);
        [electrical.low.round(), electrical.high.round(), electrical.max_sink * 1000.0]
    });
    outputs.collect()
}

/// What [`ohms`] is expected to return.
type Ohms<'a> = &'a [[f64; 3]];

/// No datasheet value: an output that never drives high, or is a 74LS output,
/// drives high through the placeholder's resistance.
const NONE: f64 = 25.0;
/// No maximum current.
const ANY: f64 = f64::INFINITY;

/// VOL and VOH over their currents, at 5 V and the limits.
///
/// - SN74HC: 0.33 V and 3.84 V at 4.5 V, over −40 °C to 85 °C. At 4 mA in the
///   table of electrical characteristics of SCLS181H, SCLS078H, SCLS081J,
///   SCLS083E, SCLS200F, SCLS094F, SCLS100F, SCLS107G, SCLS297D and SCLS116H,
///   and for the SN74HCT04 in SCLS042F. At 6 mA in that of SCLS112E, SCLS130I,
///   SCLS131F, SCLS007F, SCLS147G and SCLS041J, whose QH′ is at 4 mA. IO is ±25
///   mA, or ±35 mA for those at 6 mA.
/// - SN74HCS138, SCLS832B section 6.5: 0.30 V and 4.0 V at 6 mA, with ±35 mA.
/// - CD74HC and CD74HCT: the same at 4 mA in SCHS152D, SCHS176E, SCHS147J,
///   SCHS148D, SCHS150D and SCHS154D, and at 6 mA in SCHS183E, with ±25 mA.
/// - SN74LS: 0.5 V at 8 mA in SDLS025D, SDLS027, SDLS029C, SDLS033, SDLS100,
///   SDLS124, SDLS036, SDLS121, SDLS014, SDLS013A, SDLS058, SDLS060, SDLS090
///   and SDLS095A. At 24 mA in SDLS067A, SDLS146B and SDLS004, whose RCO is at
///   16 mA.
/// - CD4017B, SCHS027C page 3-53: 0.36 mA at 0.4 V and 4.6 V.
#[test]
fn each_logic_chip_is_at_worst_as_weak_as_its_datasheet_allows() {
    let hc = [83.0, 165.0, 25.0];
    let bus = [55.0, 110.0, 35.0];
    let ls = [63.0, NONE, ANY];
    let parts: &[(&[&str], Ohms<'_>)] = &[
        (&["SN74HC00N", "SN74HC04N", "SN74HC08N", "SN74HC10N", "SN74HC32N"], &[hc]),
        (&["SN74HC74N", "SN74HC86N", "SN74HC138N", "SN74HC161N", "SN74HC165N"], &[hc]),
        (&["SN74HCT04N", "CD74HC154M", "CD74HC283E", "CD74HCT138E"], &[hc]),
        (&["CD74HCT139E", "CD74HCT151E", "CD74HCT161E"], &[hc]),
        (&["SN74HC153N", "SN74HC244N", "SN74HC245N", "SN74HC540N", "SN74HC573AN"], &[bus]),
        (&["SN74HCS138PW"], &[[50.0, 83.0, 35.0]]),
        (&["SN74HC595N"], &[bus, [83.0, 165.0, 35.0]]),
        (&["CD74HCT574E"], &[[55.0, 110.0, 25.0]]),
        (&["SN74LS00N", "SN74LS02N", "SN74LS04N", "SN74LS08N", "SN74LS32N"], &[ls]),
        (&["SN74LS86AN", "SN74LS107AN", "SN74LS76AN", "SN74LS138N", "SN74LS139AN"], &[ls]),
        (&["SN74LS157N", "SN74LS161AN", "SN74LS273N", "SN74LS283N"], &[ls]),
        (&["SN74LS173AN", "SN74LS245N"], &[[21.0, NONE, ANY]]),
        (&["SN74LS593N"], &[[21.0, NONE, ANY], [31.0, NONE, ANY]]),
        (&["CD4017BE"], &[[1111.0, 1111.0, ANY]]),
    ];
    let mut tested = 0;
    for (names, expected) in parts {
        for name in *names {
            assert_eq!(ohms(name, Param::Maximum, 5.0), *expected, "{name}");
            tested += 1;
        }
    }
    let logic = |part: &&&Description| {
        let name = part.names[0].0;
        ["SN74", "CD74", "CD40"].iter().any(|family| name.starts_with(family))
    };
    assert_eq!(tested, DESCRIBED.iter().filter(logic).count(), "every logic chip is here");
}

/// VOL and VOH over their currents, by supply.
///
/// - AT28C16, 0540B, AT27C1024, 0019N table 5-3, and M27C322, revision 3 table
///   7: 0.4 V at 2.1 mA and 2.4 V at 0.4 mA, at 4.5 V. AT28C256, DS20006386B
///   table 4-2: 0.45 V.
/// - AS6C62256, revision 1.2: 0.4 V at 2 mA and 2.4 V at 1 mA, at 2.7 V, and
///   IOUT of 50 mA.
/// - 74F189, DS009493: 0.5 V at 24 mA.
/// - W25Q16JV, revision H section 10.4: 0.2 V below and above the rails at 0.1
///   mA.
/// - P25Q16H, version 2.1 table 5-2: 0.2 V below and above the rails at 0.1 mA,
///   and 5 mA from section 5.1.
/// - 24XX, table 1-1 of the data sheets: 0.4 V at 3 mA with 2.5 V up to 16
///   Kbit. Above, that is at 4.5 V, and it is 2.1 mA at 2.5 V.
/// - MCP23017 and MCP23S17, DS20001952D section 1.1: D080 and D090.
/// - PCF8574, revision 5 table 9: P0 to P7 1 V at 10 mA, SDA 0.4 V at 3 mA and
///   INT 0.4 V at 1.6 mA.
/// - PCA9685, revision 4 table 14: LEDn 0.5 V at 12 mA, and 1.6 V, 2.3 V and
///   4.0 V at 10 mA. SDA 0.4 V at 20 mA, and at 30 mA with 5 V.
/// - FM6047, S&CIC1879 version 1.0: OUTn 0.25 V at 20 mA from page 1 and 45 mA
///   from page 6, SDO 0.4 V from the rails at 1 mA from page 8.
/// - UM245R, FT_000052 version 2.15 tables 5.3 and 5.4.
/// - DS3231, 19-5170 revision 10: 0.4 V at 3 mA, and RST at 1 mA.
/// - DS18B20, 19-7487 revision 6: 0.4 V at 4 mA.
#[test]
fn each_other_part_is_at_worst_as_weak_as_its_datasheet_allows() {
    let rom = [190.0, 5250.0, ANY];
    let parts: &[(&[&str], f64, Ohms<'_>)] = &[
        (&["AT28C16-15PC", "AT27C1024-45PU", "M27C322-100F1"], 5.0, &[rom]),
        (&["AT28C256-15PU"], 5.0, &[[214.0, 5250.0, ANY]]),
        (&["AS6C62256-55PCN"], 3.3, &[[200.0, 300.0, 50.0]]),
        (&["74F189PC"], 5.0, &[[21.0, NONE, ANY]]),
        (&["W25Q16JVSNIQ"], 3.3, &[[2000.0, 2000.0, ANY]]),
        (&["P25Q16H-UXH-IR"], 3.3, &[[2000.0, 2000.0, 5.0]]),
        (&["24AA01-I/P", "24LC16B-I/P"], 3.3, &[[133.0, NONE, ANY]]),
        (&["24AA32A-I/P", "24LC256-I/P"], 3.3, &[[190.0, NONE, ANY]]),
        (&["24AA32A-I/P", "24LC256-I/P"], 5.0, &[[133.0, NONE, ANY]]),
        (
            &["MCP23017-E/SP"],
            3.3,
            &[[75.0, 1750.0, 25.0], [375.0, 1750.0, 25.0], [200.0, NONE, 25.0]],
        ),
        (
            &["MCP23017-E/SP"],
            5.0,
            &[[75.0, 233.0, 25.0], [375.0, 233.0, 25.0], [267.0, NONE, 25.0]],
        ),
        (
            &["MCP23S17-E/SP"],
            5.0,
            &[[75.0, 233.0, 25.0], [375.0, 233.0, 25.0], [200.0, 233.0, 25.0]],
        ),
        (
            &["PCF8574P", "PCF8574AP"],
            5.0,
            &[[100.0, NONE, 25.0], [133.0, NONE, 25.0], [250.0, NONE, 25.0]],
        ),
        (&["PCA9685PW"], 2.5, &[[42.0, 70.0, 25.0], [20.0, NONE, ANY]]),
        (&["PCA9685PW"], 3.3, &[[42.0, 70.0, 25.0], [20.0, NONE, ANY]]),
        (&["PCA9685PW"], 5.0, &[[42.0, 50.0, 25.0], [13.0, NONE, ANY]]),
        (&["FM6047"], 5.0, &[[13.0, NONE, 45.0], [400.0, 400.0, ANY]]),
        (&["UM245R"], 3.3, &[[250.0, 1100.0, 24.0]]),
        (&["UM245R"], 5.0, &[[300.0, 900.0, 24.0]]),
        (&["DS3231S#"], 3.3, &[[133.0, NONE, ANY], [400.0, NONE, ANY]]),
        (&["DS18B20"], 5.0, &[[100.0, NONE, ANY]]),
    ];
    for (names, volts, expected) in parts {
        for name in *names {
            assert_eq!(ohms(name, Param::Maximum, *volts), *expected, "{name} at {volts} V");
        }
    }
}

/// The typical values of the same tables: 0.17 V and 4.3 V for an SN74HC, 0.35
/// V for an SN74LS, but 0.25 V for the SN74LS04, and 1 mA for the CD4017B. The
/// CD74HC154's datasheet has none, so it has the limit.
#[test]
fn a_typical_part_has_the_typical_resistances_where_its_datasheet_has_them() {
    let typical = |name| ohms(name, Param::Typical, 5.0)[0];
    assert_eq!(typical("SN74HC00N"), [43.0, 50.0, 25.0]);
    assert_eq!(typical("SN74HC595N"), [28.0, 33.0, 35.0]);
    assert_eq!(typical("SN74LS00N"), [44.0, NONE, ANY]);
    assert_eq!(typical("SN74LS04N"), [31.0, NONE, ANY]);
    assert_eq!(typical("CD4017BE"), [400.0, 400.0, ANY]);
    assert_eq!(typical("CD74HC154M"), [83.0, 165.0, 25.0]);
}

/// SCHS027C page 3-53: 0.9 mA at 0.5 V with 10 V, and 2.4 mA at 1.5 V with 15
/// V.
#[test]
fn a_cd4017b_is_stronger_at_a_higher_supply() {
    let low = [5.0, 10.0, 15.0].map(|volts| ohms("CD4017BE", Param::Maximum, volts)[0][0]);
    assert_eq!(low, [1111.0, 556.0, 625.0]);
}

/// An SN74HC00 at 5 V with `parameters`, whose 1Y drives low, or high, with a
/// resistor of `load` ohms to the other rail.
fn loaded(parameters: &Parameters, high: bool, load: u64) -> (Sim, Rails, NetId) {
    let mut bench = Bench::with(part("SN74HC00N"), 5.0, None, parameters);
    bench.set(&["1A", "1B", "2A", "2B", "3A", "3B", "4A", "4B"], !high);
    let y = bench.pin("1Y");
    let rails = bench.sim.rails(bench.part.component()).unwrap();
    let mut r1 = bench.sim.component_build("R1", None).on(rails);
    let ends = [y, if high { rails.gnd } else { rails.vcc }];
    r1.element_add(Element::Resistor { ends, resistance: Resistance::from_ohms(load) });
    (bench.sim, rails, y)
}

fn parameters() -> Parameters {
    let hc00 = part("SN74HC00N");
    Parameters::new(hc00.parameters(&hc00.columns[1]))
}

/// The volts of 1Y above GND with a load of 1 kΩ to the other rail.
fn volts(parameters: &Parameters, high: bool) -> f64 {
    let (mut sim, rails, y) = loaded(parameters, high, 1_000);
    sim.run_until(Time::from_us(1)).unwrap();
    sim.voltage(y, rails.gnd).unwrap()
}

/// SCLS181H section 6.5: 0.33 V over 4 mA is 82.5 Ω, and 0.66 V is 165 Ω.
#[test]
fn a_loaded_output_is_off_its_rail_by_the_voltage_across_its_resistance() {
    let maximum = || parameters().params(Param::Maximum);
    assert!((volts(&maximum(), false) - 5.0 * 82.5 / 1082.5).abs() < 1e-6);
    assert!((volts(&maximum(), true) - 5.0 * 1000.0 / 1165.0).abs() < 1e-6);
}

#[test]
fn a_measured_resistance_is_set_as_a_parameter() {
    let measured = parameters().param("ROL", "40 ohm").unwrap().param("ROH", "60 ohm").unwrap();
    assert!((volts(&measured, false) - 5.0 * 40.0 / 1040.0).abs() < 1e-6);
    assert!((volts(&measured, true) - 5.0 * 1000.0 / 1060.0).abs() < 1e-6);
    let refused = parameters().param("ROL", "100 ohm").unwrap_err();
    assert_eq!(
        refused.to_string(),
        "parameter ROL: 100 Ω is outside the datasheet's limits, at most 82.5 Ω"
    );
}

/// SCLS181H section 6.1: a continuous output current of at most ±25 mA.
#[test]
fn an_output_that_carries_more_than_its_maximum_is_a_finding() {
    let typical = || parameters().params(Param::Typical);
    for high in [false, true] {
        let (mut sim, ..) = loaded(&typical(), high, 200);
        sim.run_until(Time::from_us(1)).unwrap();
        // 5 V over 142 Ω.
        let (mut sim, ..) = loaded(&typical(), high, 100);
        let stopped = sim.run_until(Time::from_us(1)).unwrap_err();
        let Fault::Component { fault: ComponentFault::Finding { kind, .. }, .. } = stopped else {
            panic!("{stopped}");
        };
        assert_eq!(kind, FindingKind::Overcurrent);
    }
}

/// The volts of `pin` of the part `name` at `supply` volts, which it pulls up,
/// with 100 kΩ to GND.
fn pulled(name: &str, supply: f64, pin: &str, setup: impl FnOnce(&mut Bench)) -> f64 {
    let mut bench = Bench::at(part(name), supply, None);
    setup(&mut bench);
    let net = bench.pin(pin);
    let rails = bench.sim.rails(bench.part.component()).unwrap();
    let mut r1 = bench.sim.component_build("R1", None).on(rails);
    let resistance = Resistance::from_ohms(100_000);
    r1.element_add(Element::Resistor { ends: [net, rails.gnd], resistance });
    bench.run(Time::from_us(10));
    bench.sim.voltage(net, rails.gnd).unwrap()
}

/// PCF8574 revision 5 table 9: at least 30 µA into P0 at VSS, which is 167 kΩ
/// from 5 V.
#[test]
fn the_pull_up_of_a_pcf8574_is_as_weak_as_its_datasheet_allows() {
    let volts = pulled("PCF8574P", 5.0, "P0", |_| ());
    assert!((volts - 5.0 * 100.0 / 266.667).abs() < 1e-3, "{volts}");
}

/// SDLS004 page 2: a pull-up of 25 kΩ nominal on each of A to H.
#[test]
fn the_pull_up_of_an_sn74ls593_is_25_kilohms() {
    let pins = part("SN74LS593N").signals().find(|pin| pin.starts_with('A')).unwrap();
    let volts = pulled("SN74LS593N", 5.0, pins, |bench| {
        bench.set(&["G"], false);
        bench.set(&["G_BAR"], true);
    });
    assert!((volts - 4.0).abs() < 1e-6, "{volts}");
}

#[test]
fn every_part_with_a_supply_has_outputs() {
    // The outputs of a DAC have a voltage, and no VOL and VOH. A panel has
    // none.
    let others = ["PCM5102A", "NHD-4.3-480272EF-ASXP"];
    let supplied = DESCRIBED.iter().filter(|part| part.supply.is_some());
    for part in supplied.filter(|part| !others.contains(&part.names[0].0)) {
        assert!(!part.outputs.is_empty(), "{}", part.names[0].0);
        assert!(part.outputs.iter().all(|output| !output.voltages.is_empty()));
    }
}
