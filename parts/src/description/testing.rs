//! A bench for the tests of parts, which places one from its description.

#![cfg_attr(
    not(all(
        feature = "audio",
        feature = "clock",
        feature = "display",
        feature = "io",
        feature = "logic",
        feature = "memory",
        feature = "passive",
        feature = "rtc",
        feature = "sensor"
    )),
    allow(dead_code, reason = "each kind of part uses only some of it")
)]

use std::collections::BTreeMap;

use microsim_core::chip::Wiring;
use microsim_core::param::{Param, Parameters};
use microsim_core::part::Part;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, SourceId};
use microsim_core::sim::{Sim, Task, Time};
use microsim_core::{ComponentId, FindingKind};
use microsim_proto::i2c;

use super::{Column, Description};

/// A part on a supply that can be switched, with a driver on each of its pins.
/// The drivers have a supply that stays on.
pub(crate) struct Bench {
    pub sim: Sim,
    pub part: Part,
    /// What drives the part's pins.
    pub component: ComponentId,
    supply: SourceId,
    volts: f64,
    pins: BTreeMap<&'static str, DriverId>,
}

impl Bench {
    /// The part that `description` describes, at its typical supply, or else
    /// its highest, with the longest times and `contents`. The drivers drive
    /// nothing yet.
    pub fn new(description: &'static Description, contents: Option<&[u8]>) -> Bench {
        let range = description.supply.expect("a part with a supply").range;
        let volts = range.typical.or(range.maximum).expect("a supply").as_volts();
        Bench::at(description, volts, contents)
    }

    /// The part as [`Bench::new`] has it, at a supply of `volts`.
    pub fn at(description: &'static Description, volts: f64, contents: Option<&[u8]>) -> Bench {
        let reached = |column: &&Column| column.from.as_volts() <= volts;
        let column = description.columns.iter().rfind(reached).unwrap_or(&description.columns[0]);
        let parameters = Parameters::new(description.parameters(column)).params(Param::Maximum);
        Bench::with(description, volts, contents, &parameters)
    }

    /// The part as [`Bench::at`] has it, but with `parameters`.
    pub fn with(
        description: &'static Description,
        volts: f64,
        contents: Option<&[u8]>,
        parameters: &Parameters,
    ) -> Bench {
        let mut sim = Sim::new();
        sim.allow(FindingKind::Unpowered);
        let rails = sim.rails_add("VCC", "GND");
        let supply = sim.source_add(rails.vcc, rails.gnd, volts);
        let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
        let name = description.names[0].0;
        let part = description.place(&mut sim, "U1", name, &wiring, parameters, contents).unwrap();
        let on = sim.supply_add("bench VCC", "bench GND", volts);
        let component = sim.component_add("bench", None);
        let mut bench = sim.build(component).on(on);
        let pins = description
            .signals()
            .map(|pin| (pin, bench.driver_add(part.pad(pin).unwrap(), Electrical::PLACEHOLDER)))
            .collect();
        Bench { sim, part, component, supply, volts, pins }
    }

    /// The controller of the I²C bus that the part is on.
    pub fn i2c(&mut self) -> i2c::testing::Controller {
        let pins = i2c::Pins { scl: self.pin("SCL"), sda: self.pin("SDA") };
        i2c::testing::Controller::on(&mut self.sim.build(self.component), pins)
    }

    /// Run until `task` is done, and return its result.
    pub fn finish<T: 'static>(&mut self, task: &Task<T>) -> T {
        self.run(Time::from_ms(50));
        self.sim.result_take(task).expect("the bench is done")
    }

    /// The findings so far, but for the loss of power: of which kind, and about
    /// what.
    pub fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        let findings = self.sim.findings().iter().map(|found| (found.kind, found.by));
        findings.filter(|(kind, _)| *kind != FindingKind::Unpowered).collect()
    }

    /// The net of a pin.
    pub fn pin(&self, pin: &str) -> NetId {
        self.part.pad(pin).unwrap()
    }

    /// Drive each of `pins` low or high.
    pub fn set(&mut self, pins: &[&str], high: bool) {
        for &pin in pins {
            self.drive(pin, if high { Drive::High } else { Drive::Low });
        }
    }

    /// Drive `pin` in any way, such as with a clock.
    pub fn drive(&mut self, pin: &str, drive: Drive) {
        self.sim.drive(self.pins[pin], drive);
    }

    /// Stop driving each of `pins`.
    pub fn release(&mut self, pins: &[&str]) {
        for &pin in pins {
            self.drive(pin, Drive::HighZ);
        }
    }

    /// Switch the part's supply on or off.
    pub fn power(&mut self, on: bool) {
        self.sim.source_set(self.supply, if on { self.volts } else { 0.0 });
    }

    pub fn run(&mut self, span: Time) {
        self.sim.run_until(self.sim.now() + span).unwrap();
    }

    pub fn level(&self, pin: &str) -> Level {
        self.sim.nets().level(self.pin(pin))
    }

    /// The number that `pins` show, the first the least significant, if every
    /// one is a plain 0 or 1.
    pub fn shown(&self, pins: &[&str]) -> Option<u32> {
        pins.iter().enumerate().try_fold(0, |number, (bit, pin)| {
            Some(number | u32::from(self.level(pin).bit()?) << bit)
        })
    }
}
