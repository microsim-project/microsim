//! A bench for the tests of parts, which places one from its description.

use std::collections::BTreeMap;

use microsim_core::FindingKind;
use microsim_core::chip::Wiring;
use microsim_core::param::{Param, Parameters};
use microsim_core::part::Part;
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, SourceId};
use microsim_core::sim::{Sim, Time};

use super::Description;

/// A part on a supply that can be switched, with a driver on each of its pins.
/// The drivers have a supply that stays on.
pub(crate) struct Bench {
    pub sim: Sim,
    pub part: Part,
    supply: SourceId,
    volts: f64,
    pins: BTreeMap<&'static str, DriverId>,
}

impl Bench {
    /// The part that `description` describes, at its typical supply, or else its
    /// highest, with the longest times and `contents`. The drivers drive nothing yet.
    pub fn new(description: &'static Description, contents: Option<&[u8]>) -> Bench {
        let mut sim = Sim::new();
        sim.allow(FindingKind::Unpowered);
        let rails = sim.add_rails("VCC", "GND");
        let range = description.supply.range;
        let volts = range.typical.or(range.maximum).expect("a supply").as_volts();
        let supply = sim.add_source(rails.vcc, rails.gnd, volts);
        let wiring = Wiring { rails: Some(rails), ..Wiring::default() };
        let column = description.column("U1", &wiring, &sim).unwrap();
        let parameters = Parameters::new(column.parameters).params(Param::Maximum);
        let name = description.names[0].0;
        let part = description.place(&mut sim, "U1", name, &wiring, &parameters, contents).unwrap();
        let on = sim.add_supply("bench VCC", "bench GND", volts);
        let mut bench = sim.build_component("bench", None).on(on);
        let pins = description
            .signals()
            .map(|pin| (pin, bench.add_driver(part.pin(pin).unwrap(), Electrical::PLACEHOLDER)))
            .collect();
        Bench { sim, part, supply, volts, pins }
    }

    /// Drive each of `pins` low or high.
    pub fn set(&mut self, pins: &[&str], high: bool) {
        for &pin in pins {
            self.sim.drive(self.pins[pin], if high { Drive::High } else { Drive::Low });
        }
    }

    /// Stop driving each of `pins`.
    pub fn release(&mut self, pins: &[&str]) {
        for &pin in pins {
            self.sim.drive(self.pins[pin], Drive::HighZ);
        }
    }

    /// Switch the part's supply on or off.
    pub fn power(&mut self, on: bool) {
        self.sim.set_source(self.supply, if on { self.volts } else { 0.0 });
    }

    pub fn run(&mut self, span: Time) {
        self.sim.run_until(self.sim.now() + span).unwrap();
    }

    pub fn level(&self, pin: &str) -> Level {
        self.sim.nets().level(self.part.pin(pin).unwrap())
    }

    /// The number that `pins` show, the first the least significant, if every
    /// one is a plain 0 or 1.
    pub fn shown(&self, pins: &[&str]) -> Option<u32> {
        pins.iter().enumerate().try_fold(0, |number, (bit, pin)| {
            Some(number | u32::from(self.level(pin).bit()?) << bit)
        })
    }
}
