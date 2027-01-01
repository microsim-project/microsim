//! Tests cite Winbond's W29N01HV datasheet, revision C, January 11, 2018, by
//! section, table and figure.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{Cycles, Flash, PAGE, PAGES, Pins, SIZE, Timing, W29N01HV, add};
use crate::description::testing::Bench;

mod blocks;
mod commands;
mod timing;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// One W29N01HV and a controller, whose cycles take 40 ns.
struct Rig {
    sim: Sim,
    flash: Flash,
    pins: Pins,
    supply: SourceId,
    io: [DriverId; 8],
    cle: DriverId,
    ale: DriverId,
    ce: DriverId,
    we: DriverId,
    re: DriverId,
    wp: DriverId,
}

impl Rig {
    /// The chip as its power comes.
    fn cold(image: &[u8]) -> Rig {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "VSS");
        let supply = sim.source_add(rails.vcc, rails.gnd, 3.3);
        let mut net = |name: &str| sim.net_add(name);
        let pins = Pins {
            io: std::array::from_fn(|bit| net(&format!("IO{bit}"))),
            cle: net("CLE"),
            ale: net("ALE"),
            ce: net("#CE"),
            we: net("#WE"),
            re: net("#RE"),
            wp: net("#WP"),
            ready: net("RY/#BY"),
        };
        let u1 = sim.component_add("U1", Some("W29N01HV"));
        sim.rails_set(u1, rails);
        let mut chip = sim.build(u1);
        chip.power_from(rails.vcc, rails.gnd);
        let flash = add(&mut chip, pins, Timing::MAX, image);
        let on = sim.supply_add("bench VCC", "bench GND", 3.3);
        let bench = sim.component_add("bench", None);
        let mut builder = sim.build(bench).on(on);
        let pull_up = Electrical { pull_up: 4_700.0, ..Electrical::PLACEHOLDER };
        let ready = builder.driver_add(pins.ready, pull_up);
        let mut driver = |net: NetId| builder.driver_add(net, Electrical::PLACEHOLDER);
        let io = pins.io.map(&mut driver);
        let [cle, ale, ce, we, re, wp] =
            [pins.cle, pins.ale, pins.ce, pins.we, pins.re, pins.wp].map(driver);
        sim.drive(ready, Drive::PullUp);
        for (driver, high) in
            [(cle, false), (ale, false), (ce, true), (we, true), (re, true), (wp, true)]
        {
            sim.drive(driver, level(high));
        }
        Rig { sim, flash, pins, supply, io, cle, ale, ce, we, re, wp }
    }

    /// The chip with `image`, after its power-up and with #CE low.
    fn with(image: &[u8]) -> Rig {
        let mut rig = Rig::cold(image);
        rig.wait(Time::from_ms(5) + ns(100));
        rig.set(rig.ce, false);
        rig
    }

    fn new() -> Rig {
        Rig::with(&[])
    }

    /// This rig, whose run goes on after a finding.
    fn lenient(mut self) -> Rig {
        for kind in [
            FindingKind::SetupTime,
            FindingKind::HoldTime,
            FindingKind::PulseDuration,
            FindingKind::Protocol,
            FindingKind::Busy,
        ] {
            self.sim.allow(kind);
        }
        self
    }

    fn wait(&mut self, span: Time) {
        self.sim.run_until(self.sim.now() + span).unwrap();
    }

    fn set(&mut self, driver: DriverId, high: bool) {
        self.sim.drive(driver, level(high));
    }

    fn io_set(&mut self, byte: Option<u8>) {
        for (bit, driver) in self.io.into_iter().enumerate() {
            self.sim.drive(driver, byte.map_or(Drive::HighZ, |byte| level(byte >> bit & 1 != 0)));
        }
    }

    /// A cycle of #WE: low for 20 ns, and high for 20 ns.
    fn cycle(&mut self, cle: bool, ale: bool, byte: u8) {
        self.set(self.cle, cle);
        self.set(self.ale, ale);
        self.set(self.we, false);
        self.io_set(Some(byte));
        self.wait(ns(20));
        self.set(self.we, true);
        self.wait(ns(20));
    }

    fn command(&mut self, command: u8) {
        self.cycle(true, false, command);
    }

    fn addresses(&mut self, addresses: &[u8]) {
        for &address in addresses {
            self.cycle(false, true, address);
        }
    }

    /// The address cycles of a byte: table 6.1.
    fn place(&mut self, page: usize, column: usize) {
        let [low, high, ..] = column.to_le_bytes();
        let [row_low, row_high, ..] = page.to_le_bytes();
        self.addresses(&[low, high, row_low, row_high]);
    }

    fn place_column(&mut self, column: usize) {
        let [low, high, ..] = column.to_le_bytes();
        self.addresses(&[low, high]);
    }

    /// The bus turned around for data, with CLE and ALE low for longer than
    /// tADL and tWHR.
    fn turn(&mut self) {
        self.set(self.cle, false);
        self.set(self.ale, false);
        self.io_set(None);
        self.wait(ns(60));
    }

    fn data(&mut self, data: &[u8]) {
        self.turn();
        for &byte in data {
            self.cycle(false, false, byte);
        }
    }

    /// A cycle of #RE: what is there 20 ns after it falls.
    fn read_cycle(&mut self) -> Option<u8> {
        self.set(self.re, false);
        self.wait(ns(20));
        let byte = self.shown();
        self.set(self.re, true);
        self.wait(ns(20));
        byte
    }

    /// Read `count` bytes, and wait for tRHW after it.
    fn read(&mut self, count: usize) -> Vec<Option<u8>> {
        self.turn();
        let bytes = (0..count).map(|_| self.read_cycle()).collect();
        self.wait(ns(100));
        bytes
    }

    fn status(&mut self) -> u8 {
        self.command(0x70);
        self.read(1)[0].expect("a status")
    }

    /// The byte on the data lines, if each is at a plain 0 or 1.
    fn shown(&self) -> Option<u8> {
        self.pins
            .io
            .iter()
            .rev()
            .try_fold(0, |byte, &net| Some(byte << 1 | u8::from(self.level(net).bit()?)))
    }

    fn level(&self, net: NetId) -> Level {
        self.sim.nets().level(net)
    }

    /// Wait for RY/#BY to rise, and for tRR, and say how long it took from now.
    fn busy(&mut self) -> Time {
        let began = self.sim.now();
        self.wait(ns(100));
        assert_eq!(self.level(self.pins.ready), Level::Low);
        while self.level(self.pins.ready) != Level::High {
            self.wait(Time::from_us(1));
        }
        let (rose, _) = *self.sim.nets().history(self.pins.ready).last().unwrap();
        self.wait(ns(20));
        rose - began
    }

    /// Read a page to the data register.
    fn load(&mut self, page: usize, column: usize) {
        self.command(0x00);
        self.place(page, column);
        self.command(0x30);
        self.busy();
    }

    /// Program `data` from `column` on, and return the status.
    fn program(&mut self, page: usize, column: usize, data: &[u8]) -> u8 {
        self.command(0x80);
        self.place(page, column);
        self.data(data);
        self.command(0x10);
        self.busy();
        self.status()
    }

    /// Erase the block of `page`, and return the status.
    fn erase(&mut self, page: usize) -> u8 {
        self.command(0x60);
        let [low, high, ..] = page.to_le_bytes();
        self.addresses(&[low, high]);
        self.command(0xD0);
        self.busy();
        self.status()
    }

    fn page(&mut self, page: usize) -> Vec<Option<u8>> {
        self.flash.page(&mut self.sim, page)
    }

    /// The findings so far: of which kind, and about what.
    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.sim.findings().iter().map(|found| (found.kind, found.by)).collect()
    }

    /// What `act` stops the run with.
    /// This has to be due as `act` returns.
    fn fault(mut self, act: impl FnOnce(&mut Rig)) -> ComponentFault {
        act(&mut self);
        match self.sim.run_until(self.sim.now() + ns(1)) {
            Err(Fault::Component { component, fault }) => {
                assert_eq!(component.reference, "U1");
                fault
            }
            other => panic!("{other:?}"),
        }
    }

    /// A cycle of #WE whose rising edge has not been run yet.
    fn cycle_begin(&mut self, cle: bool, ale: bool, byte: u8) {
        self.set(self.cle, cle);
        self.set(self.ale, ale);
        self.set(self.we, false);
        self.io_set(Some(byte));
        self.wait(ns(20));
        self.set(self.we, true);
    }
}

fn undefined(what: &'static str) -> ComponentFault {
    ComponentFault::Undefined { what }
}

/// `count` bytes, each of them another than the one before.
fn pattern(count: usize) -> Vec<u8> {
    (0..count).map(|index| (index * 7 + index / 256) as u8).collect()
}

fn known(bytes: &[u8]) -> Vec<Option<u8>> {
    bytes.iter().copied().map(Some).collect()
}

/// Table 10.6 and figure 11-6: a new one comes to be from its description, and
/// shows its status.
#[test]
fn the_description_makes_a_chip_that_answers() {
    let mut bench = Bench::new(&W29N01HV, None);
    bench.set(&["#WE", "#RE", "#WP", "#CE"], true);
    bench.set(&["ALE"], false);
    bench.run(Time::from_ms(6));
    bench.set(&["#CE", "#WE"], false);
    bench.set(&["CLE", "IO4", "IO5", "IO6"], true);
    bench.set(&["IO0", "IO1", "IO2", "IO3", "IO7"], false);
    bench.run(ns(20));
    bench.set(&["#WE"], true);
    bench.run(ns(20));
    bench.release(&super::IO);
    bench.set(&["CLE"], false);
    bench.run(ns(60));
    bench.set(&["#RE"], false);
    bench.run(ns(25));
    assert_eq!(bench.shown(&super::IO), Some(0xE0));
    assert_eq!(bench.findings(), []);
}

/// Figure 3-1.
#[test]
fn the_pinout_is_that_of_the_tsop() {
    use super::described::pinout;
    use crate::testing::{package_nets, pin_number};

    let wiring = W29N01HV.wiring(package_nets(&W29N01HV));
    let pins = pinout(&|pin| wiring.pads[pin]);
    assert_eq!(pins.io.map(pin_number), [29, 30, 31, 32, 41, 42, 43, 44]);
    let others = [pins.ready, pins.re, pins.ce, pins.cle, pins.ale, pins.we, pins.wp];
    assert_eq!(others.map(pin_number), [7, 8, 9, 16, 17, 18, 19]);
}
