//! Tests place a 74HC595, and cite its datasheet, SCLS041 rev J.

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameters};
use microsim_core::part::Part;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, Rails, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};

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
        let parameters = Parameters::new(SN74HC595.parameters).params(Param::Typical);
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
                self.run(NS(100));
                self.sim.drive(clock, drive);
            }
        }
        self.run(NS(100));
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

/// Section 6.3: VCC is 2 V to 6 V. The timing is that at 4.5 V, of sections 6.6
/// and 6.7.
#[test]
fn a_part_runs_on_a_supply_that_it_and_its_timing_allow() {
    for volts in [4.5, 5.0, 6.0] {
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
    let parameters = Parameters::new(SN74HC595.parameters);
    SN74HC595.place(&mut sim, "U1", "74HC595", &wiring, &parameters).unwrap();
    sim.allow(FindingKind::UnknownVoltage);
    sim.run_until(NS(10)).unwrap();
    let kinds: Vec<_> = sim.findings().iter().map(|found| found.kind).collect();
    assert_eq!(kinds, [FindingKind::UnknownVoltage]);
}

/// Sections 6.6 and 6.7 have columns of their own for 2 V, which nothing
/// models.
#[test]
fn a_supply_in_range_but_below_that_of_the_timing_stops_the_run() {
    for volts in [2.0, 3.3, 4.4] {
        assert!(matches!(Bench::stopped(volts), ComponentFault::Unmodelled { .. }));
    }
}

/// QA is high when the power is lost at 600 ns. What the registers hold after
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
    assert_eq!(bench.findings(), [(FindingKind::Unpowered, NS(600), "VCC")]);
}

#[test]
fn a_part_is_refused_a_pin_it_does_not_have_and_a_supply_it_does_not_get() {
    let mut sim = Sim::new();
    let Rails { vcc, gnd } = sim.add_supply("VCC", "GND", 5.0);
    let mut place = |pins: &[&str], supplies: &[(&str, _)]| {
        let pins = pins.iter().map(|&pin| (pin.to_owned(), vcc)).collect();
        let supplies = supplies.iter().map(|&(pin, net)| (pin.to_owned(), net)).collect();
        let wiring = Wiring { pins, supplies, rails: None };
        let parameters = Parameters::new(SN74HC595.parameters);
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
