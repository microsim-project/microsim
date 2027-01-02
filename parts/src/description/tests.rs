//! Tests place a 74HC595, and cite its datasheet, SCLS041 rev J.

use std::collections::BTreeSet;

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameters};
use microsim_core::part::{Document, Part};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Voltage;
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{Column, Contents, Description};
use crate::blueprint::blueprint;
use crate::logic::hc595::SN74HC595;

const NS: fn(u64) -> Time = Time::from_ns;

/// A 74HC595 with typical delays, SRCLR high, OE low and SER high, on a supply
/// of its own.
struct Bench {
    sim: Sim,
    supply: SourceId,
    u1: Part,
    clocks: [DriverId; 2],
}

/// Contents for a part that has some.
fn contents(description: &Description) -> Option<Vec<u8>> {
    description.contents.map(|contents| vec![0; contents.bytes])
}

impl Bench {
    /// A bench whose supply is at `volts`.
    fn new(volts: f64) -> Bench {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let supply = sim.source_add(rails.vcc, rails.gnd, volts);
        let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
        let column = SN74HC595.column("U1", &wiring, &sim).unwrap();
        let parameters = Parameters::new(SN74HC595.parameters(column)).params(Param::Typical);
        let u1 = SN74HC595.place(&mut sim, "U1", "74HC595", &wiring, &parameters, None).unwrap();
        // What drives the inputs has a supply that stays on.
        let on = sim.supply_add("+5V", "0V", 5.0);
        let mut bench = sim.component_build("bench", None).on(on);
        let mut hold = |pin, drive| {
            let driver = bench.driver_add(u1.pad(pin).unwrap(), Electrical::PLACEHOLDER);
            bench.drive(driver, drive);
            driver
        };
        hold("SER", Drive::High);
        hold("SRCLR", Drive::High);
        hold("OE", Drive::Low);
        let clocks = ["SRCLK", "RCLK"].map(|clock| hold(clock, Drive::Low));
        Bench { sim, supply, u1, clocks }
    }

    fn run(&mut self, span: Time) {
        self.sim.run_until(self.sim.now() + span).unwrap();
    }

    /// Shift SER into stage A, then take it to QA.
    fn clock(&mut self) {
        for clock in self.clocks {
            for drive in [Drive::High, Drive::Low] {
                self.run(NS(200));
                self.sim.drive(clock, drive);
            }
        }
        self.run(NS(200));
    }

    fn level(&self, pin: &str) -> Level {
        self.sim.nets().level(self.u1.pad(pin).unwrap())
    }

    /// The findings so far: of which kind, when and about what.
    fn findings(&self) -> Vec<(FindingKind, Time, &'static str)> {
        self.sim.findings().iter().map(|found| (found.kind, found.time, found.by)).collect()
    }

    /// Run a bench with this supply and return the fault that stops it.
    fn stopped(volts: f64) -> ComponentFault {
        let mut bench = Bench::new(volts);
        match bench.sim.run_until(NS(10)) {
            Err(Fault::Component { component, fault }) => {
                assert_eq!(component.reference, "U1");
                fault
            }
            other => panic!("{other:?}"),
        }
    }
}

/// Section 6.3: VCC is 2 V to 6 V.
#[test]
fn a_part_runs_on_every_supply_in_its_range() {
    for volts in [2.0, 3.3, 4.5, 5.0, 6.0] {
        let mut bench = Bench::new(volts);
        bench.clock();
        assert_eq!((bench.level("QA"), bench.level("QB")), (Level::High, Level::Unknown));
        assert_eq!(bench.findings(), []);
    }
}

/// Section 6.3: VCC is 2 V to 6 V.
#[test]
fn a_supply_that_is_off_or_out_of_range_is_a_finding() {
    let kind = |volts| match Bench::stopped(volts) {
        ComponentFault::Finding { kind, by, .. } => (kind, by),
        fault => panic!("{fault}"),
    };
    assert_eq!(kind(0.0), (FindingKind::Unpowered, "VCC"));
    for volts in [1.9, 6.1, -5.0] {
        assert_eq!(kind(volts), (FindingKind::SupplyRange, "VCC (2 V to 6 V)"));
    }
}

#[test]
fn a_supply_whose_voltage_nobody_knows_is_a_finding() {
    let mut sim = Sim::new();
    let wiring = Wiring { rails: Some(sim.rails_add("VCC", "GND")), ..Wiring::default() };
    let column = SN74HC595.column("U1", &wiring, &sim).unwrap();
    let parameters = Parameters::new(SN74HC595.parameters(column));
    SN74HC595.place(&mut sim, "U1", "74HC595", &wiring, &parameters, None).unwrap();
    sim.allow(FindingKind::UnknownVoltage);
    sim.run_until(NS(10)).unwrap();
    let kinds: Vec<_> = sim.findings().iter().map(|found| found.kind).collect();
    assert_eq!(kinds, [FindingKind::UnknownVoltage]);
}

/// How long after its clock QA rises, with typical delays.
fn storage_delay(volts: f64) -> Time {
    let mut bench = Bench::new(volts);
    bench.clock();
    // The clocks move at 200, 400, 600 and 800 ns, RCLK up at 600 ns.
    let qa = bench.u1.pad("QA").unwrap();
    let rose = bench.sim.nets().history(qa).iter().find(|(_, level)| *level == Level::High);
    rose.unwrap().0 - NS(600)
}

/// Section 6.7: tpd from RCLK to QA – QH is typically 50 ns at 2 V and 17 ns at
/// 4.5 V. The datasheet has nothing between them.
#[test]
fn a_part_is_as_fast_as_at_the_nearest_lower_supply_of_its_datasheet() {
    assert_eq!([2.0, 3.3, 4.4].map(storage_delay), [NS(50); 3]);
    assert_eq!([4.5, 5.0, 6.0].map(storage_delay), [NS(17); 3]);
}

/// Section 6.6: SRCLK has to be high for 100 ns at 2 V, and for 20 ns at 4.5 V.
#[test]
fn a_part_asks_of_its_inputs_what_its_datasheet_does_at_its_supply() {
    let pulse = |volts| {
        let mut bench = Bench::new(volts);
        bench.sim.allow(FindingKind::PulseDuration);
        bench.run(NS(200));
        bench.sim.drive(bench.clocks[0], Drive::High);
        bench.run(NS(50));
        bench.sim.drive(bench.clocks[0], Drive::Low);
        bench.run(NS(50));
        bench.findings()
    };
    assert_eq!(pulse(3.3), [(FindingKind::PulseDuration, NS(250), "SRCLK high")]);
    assert_eq!(pulse(5.0), []);
}

/// A part keeps the timing of the supply it was built with. One that is built
/// without power has that of its typical supply, 5 V.
#[test]
fn a_supply_that_falls_below_that_of_the_timing_stops_the_run() {
    for built in [5.0, 0.0] {
        let mut bench = Bench::new(built);
        bench.sim.allow(FindingKind::Unpowered);
        bench.run(NS(100));
        bench.sim.source_set(bench.supply, 3.3);
        let stopped = bench.sim.run_until(NS(200)).unwrap_err();
        let Fault::Component { fault: ComponentFault::Unmodelled { what }, .. } = stopped else {
            panic!("{stopped}");
        };
        assert_eq!(what, "a supply lower than the part's timing is for");
    }
    let mut bench = Bench::new(3.3);
    bench.sim.source_set(bench.supply, 5.0);
    bench.run(NS(100));
}

#[test]
fn every_description_has_columns_in_its_supply_range_with_the_same_parameters() {
    for description in crate::DESCRIBED {
        let (name, columns) = (description.names[0].0, description.columns);
        let Some(supply) = description.supply else {
            assert_eq!(columns.len(), 1, "{name}");
            assert_eq!(columns[0].from, Voltage::from_uv(0), "{name}");
            continue;
        };
        let range = supply.range;
        assert!(Some(columns[0].from) >= range.minimum, "{name}");
        assert!(range.maximum >= columns.last().map(|column| column.from), "{name}");
        assert!(columns.is_sorted_by(|one, next| one.from < next.from), "{name}");
        let symbols = |column: &Column| -> Vec<_> {
            column.parameters.rows.iter().map(|row| row.symbol).collect()
        };
        let first = symbols(&columns[0]);
        assert!(columns.iter().all(|column| symbols(column) == first), "{name}");
        let once: BTreeSet<_> = first.iter().collect();
        assert_eq!(once.len(), first.len(), "{name} has a symbol twice");
    }
}

#[test]
fn every_description_says_what_its_parameters_stand_for() {
    for part in crate::DESCRIBED {
        let name = part.names[0].0;
        let rows = || part.columns.iter().flat_map(|column| part.parameters(column));
        let unknown: BTreeSet<_> =
            rows().map(|row| row.symbol).filter(|symbol| part.meaning(symbol).is_none()).collect();
        assert!(unknown.is_empty(), "{name} does not say what {unknown:?} are");
        let own: BTreeSet<_> = part
            .columns
            .iter()
            .flat_map(|column| column.parameters.rows)
            .map(|row| row.symbol)
            .collect();
        let symbols: Vec<_> = part.symbols.iter().map(|(symbol, _)| *symbol).collect();
        assert_eq!(symbols.len(), own.len(), "{name} has {own:?}, and describes {symbols:?}");
        assert_eq!(BTreeSet::from_iter(symbols), own, "{name}");
        assert!(part.symbols.iter().all(|(_, meaning)| !meaning.is_empty()), "{name}");
    }
}

#[test]
fn the_resistances_of_a_parts_outputs_have_a_meaning() {
    assert_eq!(SN74HC595.meaning("ROL"), Some("Resistance of an output that drives low"));
    assert_eq!(SN74HC595.meaning("ROH"), Some("Resistance of an output that drives high"));
    assert_eq!(SN74HC595.meaning("RPU"), None, "it has no pull-up");
    assert_eq!(SN74HC595.meaning("tpd(RCLK-Q)"), Some("Delay from RCLK to the outputs QA to QH"));
}

#[test]
fn every_description_has_documents_with_a_revision_a_title_and_a_url() {
    for part in crate::DESCRIBED {
        let name = part.names[0].0;
        assert!(!part.documents.is_empty(), "{name} names no document");
        for Document { id, revision, title, url } in part.documents {
            let given = [id, revision, title].iter().all(|text| !text.is_empty());
            assert!(given && url.starts_with("http"), "{name} has {id} {revision} {title} {url}");
        }
    }
}

/// Section 6.7: tpd from RCLK is at most 187 ns at 2 V, and 37 ns at 4.5 V.
#[test]
fn a_parameter_has_to_be_within_the_limits_at_the_supply() {
    let build = |volts, value: &str| {
        let mut sim = Sim::new();
        let rails = Some(sim.supply_add("VCC", "GND", volts));
        let mut part = blueprint(&SN74HC595, "SN74HC595N");
        part.param("tpd(RCLK-Q)", &value, false).map_err(|why| why.to_string())?;
        let built = part.build("U1", Wiring { rails, ..Wiring::default() }, &[], &mut sim);
        built.map(|_| ()).map_err(|error| error.to_string())
    };
    assert_eq!(build(3.3, "100 ns"), Ok(()));
    assert_eq!(
        build(5.0, "100 ns").unwrap_err(),
        "cannot build the SN74HC595N: at its supply, parameter tpd(RCLK-Q): 100 ns is outside \
         the datasheet's limits, at most 37 ns"
    );
    assert_eq!(
        build(3.3, "188 ns").unwrap_err(),
        "parameter tpd(RCLK-Q): 188 ns is outside the datasheet's limits, at most 187 ns"
    );
}

/// QA is high when the power is lost at 1100 ns. What the registers hold after
/// power-up is not known, so QA is not either when it returns.
#[test]
fn a_part_without_power_releases_its_outputs_and_forgets_what_it_held() {
    let mut bench = Bench::new(5.0);
    bench.sim.allow(FindingKind::Unpowered);
    bench.clock();
    bench.run(NS(100));
    assert_eq!(bench.level("QA"), Level::High);

    bench.sim.source_set(bench.supply, 0.0);
    bench.clock();
    assert_eq!((bench.level("QA"), bench.level("QH'")), (Level::Floating, Level::Floating));

    bench.sim.source_set(bench.supply, 5.0);
    bench.run(NS(100));
    assert_eq!((bench.level("QA"), bench.level("QH'")), (Level::Unknown, Level::Unknown));
    bench.clock();
    assert_eq!(bench.level("QA"), Level::High);
    assert_eq!(bench.findings(), [(FindingKind::Unpowered, NS(1100), "VCC")]);
}

#[test]
fn a_part_is_refused_a_pin_it_does_not_have_and_a_supply_it_does_not_get() {
    let mut sim = Sim::new();
    let Rails { vcc, gnd } = sim.supply_add("VCC", "GND", 5.0);
    let mut place = |pins: &[&str], supplies: &[(&str, _)]| {
        let pins = pins.iter().map(|&pin| (pin.to_owned(), vcc)).collect();
        let supplies = supplies.iter().map(|&(pin, net)| (pin.to_owned(), net)).collect();
        let wiring = Wiring { pads: pins, supplies, rails: None };
        let parameters = Parameters::new(SN74HC595.parameters(&SN74HC595.columns[1]));
        SN74HC595.place(&mut sim, "U1", "74HC595", &wiring, &parameters, None)
    };
    let powered = [("16", vcc), ("8", gnd)];
    assert!(place(&["OE"], &powered).is_ok());
    assert!(matches!(place(&["PB5"], &powered), Err(BuildError::NoSuchPad(_))));
    assert!(matches!(place(&["VCC"], &powered), Err(BuildError::NoSuchPad(_))));
    assert_eq!(
        place(&[], &powered[..1]).unwrap_err().to_string(),
        "cannot build U1: its pin 8, GND, is not connected"
    );
}

/// Each part of [`DESCRIBED`](crate::DESCRIBED) with a supply, at each voltage it has a
/// column for, drives its outputs, unless it has none or is a memory on a bus.
/// Without its power, it drives nothing, and a supply that it makes is at 0 V.
#[test]
fn every_description_places_a_part_that_stops_without_power() {
    for description in crate::DESCRIBED.iter().filter(|part| part.supply.is_some()) {
        for column in description.columns {
            let name = description.names[0].0;
            let mut sim = Sim::new();
            let rails = sim.rails_add("VCC", "GND");
            let supply = sim.source_add(rails.vcc, rails.gnd, column.from);
            let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
            let parameters = Parameters::new(description.parameters(column));
            let part = description
                .place(&mut sim, "U1", name, &wiring, &parameters, contents(description).as_deref())
                .unwrap();
            for kind in [FindingKind::Unpowered, FindingKind::FloatingInput] {
                sim.allow(kind);
            }
            let driven = |sim: &Sim| {
                let nets = description.signals().map(|pin| part.pad(pin).unwrap());
                nets.filter(|&net| sim.nets().level(net) != Level::Floating).count()
            };
            sim.run_until(Time::from_us(1)).unwrap();
            let on_a_bus =
                ["SDA", "DO", "SO", "DQ", "DQS1"].iter().any(|pin| description.pins.contains(pin));
            // A PSRAM has nothing to begin with, and one on 16 lines no RESET#.
            let is_memory = description.contents.is_some() || description.pins.contains(&"DQS1");
            // A panel only has inputs.
            let is_panel = name == "NHD-4.3-480272EF-ASXP";
            let idle = on_a_bus && is_memory || is_panel;
            assert_eq!(driven(&sim) == 0, idle, "{name}");
            sim.source_set(supply, 0.0);
            sim.run_until(Time::from_us(2)).unwrap();
            let at_0_v = |&net: &NetId| sim.nets().level(net) == Level::Low;
            let made = part.pad("3V3").into_iter().filter(at_0_v).count();
            assert_eq!(driven(&sim), made, "{name}");
        }
    }
}

/// No document says how long outputs take after the power returns. The models
/// take it for a change of every input.
#[test]
fn a_part_without_registers_shows_its_outputs_a_delay_after_power_returns() {
    use crate::logic::{hc153, hc283, hct151, ls157};

    let parts = [&hc153::SN74HC153, &hc283::CD74HC283, &hct151::CD74HCT151, &ls157::SN74LS157];
    for description in parts {
        let name = description.names[0].0;
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let supply = sim.source_add(rails.vcc, rails.gnd, 0.0);
        let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
        let column = description.column("U1", &wiring, &sim).unwrap();
        let parameters = Parameters::new(description.parameters(column));
        let part = description
            .place(&mut sim, "U1", name, &wiring, &parameters, contents(description).as_deref())
            .unwrap();
        for kind in [FindingKind::Unpowered, FindingKind::FloatingInput] {
            sim.allow(kind);
        }
        sim.run_until(NS(1000)).unwrap();
        sim.source_set(supply, 5.0);
        sim.run_until(NS(2000)).unwrap();
        let shown: Vec<Time> = description
            .signals()
            .filter_map(|pin| sim.nets().history(part.pad(pin).unwrap()).last())
            .filter(|(_, level)| *level != Level::Floating)
            .map(|&(at, _)| at)
            .collect();
        assert!(!shown.is_empty(), "{name}");
        assert!(shown.iter().all(|&at| at > NS(1000)), "{name}: {shown:?}");
    }
}

/// SCHS027 page 3-51: the CD4017B runs on 3 V to 18 V. Its timing is given for
/// 5 V, 10 V and 15 V.
#[test]
fn a_supply_that_the_datasheet_has_no_timing_for_stops_the_run() {
    use crate::logic::cd4017::CD4017B;

    let run = |volts| {
        let mut sim = Sim::new();
        let wiring =
            Wiring { rails: Some(sim.supply_add("VDD", "VSS", volts)), ..Wiring::default() };
        let column = CD4017B.column("U1", &wiring, &sim).unwrap();
        let parameters = Parameters::new(CD4017B.parameters(column));
        CD4017B.place(&mut sim, "U1", "CD4017B", &wiring, &parameters, None).unwrap();
        (column.from.as_volts(), sim.run_until(NS(10)))
    };
    for (volts, column) in [(5.0, 5.0), (9.9, 5.0), (10.0, 10.0), (12.0, 10.0), (18.0, 15.0)] {
        let (from, result) = run(volts);
        assert_eq!(from, column);
        result.unwrap();
    }
    for volts in [3.0, 4.9] {
        let Err(Fault::Component { fault: ComponentFault::Unmodelled { what }, .. }) = run(volts).1
        else {
            panic!("{volts} V");
        };
        assert_eq!(what, "a supply lower than the part's timing is for");
    }
}

/// The CD4017B has no typical supply. Its slowest timing holds for every supply
/// that may come.
#[test]
fn a_part_built_without_power_or_a_typical_supply_has_its_slowest_timing() {
    use crate::logic::cd4017::CD4017B;

    let mut sim = Sim::new();
    let wiring = Wiring { rails: Some(sim.supply_add("VDD", "VSS", 0.0)), ..Wiring::default() };
    assert_eq!(CD4017B.column("U1", &wiring, &sim).unwrap().from.as_volts(), 5.0);
}

/// A part without contents, one of 2 bytes that are FF when it is new, and one
/// whose datasheet does not say what they are.
#[test]
fn a_part_holds_what_it_is_given_or_what_a_new_one_does() {
    let holding = |contents, given: Option<&[u8]>| {
        let part = Description { contents, columns: &[], names: &[], pins: &[], ..SN74HC595 };
        part.contents(given).map(|held| held.to_vec()).map_err(|why| why.to_string())
    };
    let new = |new| Some(Contents { bytes: 2, new });
    assert_eq!(holding(None, None), Ok(vec![]));
    assert_eq!(holding(None, Some(&[])).unwrap_err(), "it has no contents");
    assert_eq!(holding(new(Some(0xff)), None), Ok(vec![0xff; 2]));
    assert_eq!(holding(new(Some(0xff)), Some(&[1, 2])), Ok(vec![1, 2]));
    assert_eq!(holding(new(None), Some(&[1])).unwrap_err(), "it holds 2 bytes, not 1");
    assert_eq!(
        holding(new(None), None).unwrap_err(),
        "it needs contents: its datasheet does not say what a new one holds"
    );
}
