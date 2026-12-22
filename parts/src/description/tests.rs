//! Tests place a 74HC595, and cite its datasheet, SCLS041 rev J.

use std::collections::BTreeSet;

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameters};
use microsim_core::part::Part;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Rails, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::Column;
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

impl Bench {
    /// A bench whose supply is at `volts`.
    fn new(volts: f64) -> Bench {
        let mut sim = Sim::new();
        let rails = sim.add_rails("VCC", "GND");
        let supply = sim.add_source(rails.vcc, rails.gnd, volts);
        let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
        let column = SN74HC595.column("U1", &wiring, &sim).unwrap();
        let parameters = Parameters::new(column.parameters).params(Param::Typical);
        let u1 = SN74HC595.place(&mut sim, "U1", "74HC595", &wiring, &parameters).unwrap();
        // What drives the inputs has a supply that stays on.
        let on = sim.add_supply("+5V", "0V", 5.0);
        let mut bench = sim.build_component("bench", None).on(on);
        let mut hold = |pin, drive| {
            let driver = bench.add_driver(u1.pin(pin).unwrap(), Electrical::PLACEHOLDER);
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
        self.sim.nets().level(self.u1.pin(pin).unwrap())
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
    let wiring = Wiring { rails: Some(sim.add_rails("VCC", "GND")), ..Wiring::default() };
    let column = SN74HC595.column("U1", &wiring, &sim).unwrap();
    let parameters = Parameters::new(column.parameters);
    SN74HC595.place(&mut sim, "U1", "74HC595", &wiring, &parameters).unwrap();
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
    let qa = bench.u1.pin("QA").unwrap();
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
        bench.sim.set_source(bench.supply, 3.3);
        let stopped = bench.sim.run_until(NS(200)).unwrap_err();
        let Fault::Component { fault: ComponentFault::Unmodelled { what }, .. } = stopped else {
            panic!("{stopped}");
        };
        assert_eq!(what, "a supply that became lower than the part's timing is for");
    }
    let mut bench = Bench::new(3.3);
    bench.sim.set_source(bench.supply, 5.0);
    bench.run(NS(100));
}

#[test]
fn every_description_has_columns_from_its_lowest_supply_on_with_the_same_parameters() {
    for description in crate::DESCRIBED {
        let (name, columns) = (description.names[0].0, description.columns);
        assert_eq!(Some(columns[0].from), description.supply.range.minimum, "{name}");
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

/// Section 6.7: tpd from RCLK is at most 187 ns at 2 V, and 37 ns at 4.5 V.
#[test]
fn a_parameter_has_to_be_within_the_limits_at_the_supply() {
    let build = |volts, value: &str| {
        let mut sim = Sim::new();
        let rails = Some(sim.add_supply("VCC", "GND", volts));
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

    bench.sim.set_source(bench.supply, 0.0);
    bench.clock();
    assert_eq!((bench.level("QA"), bench.level("QH'")), (Level::Floating, Level::Floating));

    bench.sim.set_source(bench.supply, 5.0);
    bench.run(NS(100));
    assert_eq!((bench.level("QA"), bench.level("QH'")), (Level::Unknown, Level::Unknown));
    bench.clock();
    assert_eq!(bench.level("QA"), Level::High);
    assert_eq!(bench.findings(), [(FindingKind::Unpowered, NS(1100), "VCC")]);
}

#[test]
fn a_part_is_refused_a_pin_it_does_not_have_and_a_supply_it_does_not_get() {
    let mut sim = Sim::new();
    let Rails { vcc, gnd } = sim.add_supply("VCC", "GND", 5.0);
    let mut place = |pins: &[&str], supplies: &[(&str, _)]| {
        let pins = pins.iter().map(|&pin| (pin.to_owned(), vcc)).collect();
        let supplies = supplies.iter().map(|&(pin, net)| (pin.to_owned(), net)).collect();
        let wiring = Wiring { pins, supplies, rails: None };
        let parameters = Parameters::new(SN74HC595.columns[1].parameters);
        SN74HC595.place(&mut sim, "U1", "74HC595", &wiring, &parameters)
    };
    let powered = [("16", vcc), ("8", gnd)];
    assert!(place(&["OE"], &powered).is_ok());
    assert!(matches!(place(&["PB5"], &powered), Err(BuildError::NoSuchPin(_))));
    assert!(matches!(place(&["VCC"], &powered), Err(BuildError::NoSuchPin(_))));
    assert_eq!(
        place(&[], &powered[..1]).unwrap_err().to_string(),
        "cannot build U1: its pin 8, GND, is not connected"
    );
}

/// Each part of [`DESCRIBED`](crate::DESCRIBED), at each voltage it has a
/// column for, drives its outputs. Without its power, it drives
/// nothing.
#[test]
fn every_description_places_a_part_that_stops_without_power() {
    for description in crate::DESCRIBED {
        for column in description.columns {
            let name = description.names[0].0;
            let mut sim = Sim::new();
            let rails = sim.add_rails("VCC", "GND");
            let supply = sim.add_source(rails.vcc, rails.gnd, column.from.as_volts());
            let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
            let parameters = Parameters::new(column.parameters);
            let part = description.place(&mut sim, "U1", name, &wiring, &parameters).unwrap();
            for kind in [FindingKind::Unpowered, FindingKind::FloatingInput] {
                sim.allow(kind);
            }
            let driven = |sim: &Sim| {
                let nets = description.signals().map(|pin| part.pin(pin).unwrap());
                nets.filter(|&net| sim.nets().level(net) != Level::Floating).count()
            };
            sim.run_until(Time::from_us(1)).unwrap();
            assert_ne!(driven(&sim), 0, "{name}");
            sim.set_source(supply, 0.0);
            sim.run_until(Time::from_us(2)).unwrap();
            assert_eq!(driven(&sim), 0, "{name}");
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
        let rails = sim.add_rails("VCC", "GND");
        let supply = sim.add_source(rails.vcc, rails.gnd, 0.0);
        let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
        let column = description.column("U1", &wiring, &sim).unwrap();
        let parameters = Parameters::new(column.parameters);
        let part = description.place(&mut sim, "U1", name, &wiring, &parameters).unwrap();
        for kind in [FindingKind::Unpowered, FindingKind::FloatingInput] {
            sim.allow(kind);
        }
        sim.run_until(NS(1000)).unwrap();
        sim.set_source(supply, 5.0);
        sim.run_until(NS(2000)).unwrap();
        let shown: Vec<Time> = description
            .signals()
            .filter_map(|pin| sim.nets().history(part.pin(pin).unwrap()).last())
            .filter(|(_, level)| *level != Level::Floating)
            .map(|&(at, _)| at)
            .collect();
        assert!(!shown.is_empty(), "{name}");
        assert!(shown.iter().all(|&at| at > NS(1000)), "{name}: {shown:?}");
    }
}
