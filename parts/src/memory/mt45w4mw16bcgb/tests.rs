//! Tests cite Micron's MT45W4MW16BCGB datasheet, revision F, September 2007, by
//! page, table and figure.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{
    MT45W4MW16BCGB_701, MT45W4MW16BCGB_708, MT45W4MW16BCGB_7013, Pins, Psram, Refresh, Timing,
    WORDS, add,
};
use crate::description::testing::Bench;

mod asynchronous;
mod bursts;
mod power;
mod registers;

const LAST: usize = WORDS - 1;

/// The BCR for bursts: a variable latency of 2, WAIT active low and during the
/// delay, continuous. Figure 18.
const VARIABLE_2: u16 = 0b010 << 11 | 0b01 << 4 | 1 << 3 | 0b111;
/// The same with WAIT one clock early.
const EARLY: u16 = VARIABLE_2 | 1 << 8;
const FIXED: u16 = 1 << 14;
/// The A\[19:18\] of the BCR, the RCR and the DIDR.
const BCR: usize = 0b10 << 18;
const RCR: usize = 0b00 << 18;
const DIDR: usize = 0b01 << 18;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

fn level(high: bool) -> Drive {
    if high { Drive::High } else { Drive::Low }
}

/// What a controller sees at a rising edge of CLK.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Seen {
    wait: Level,
    data: Option<u16>,
}

/// One MT45W4MW16BCGB-7013 and a controller.
struct Rig {
    sim: Sim,
    ram: Psram,
    pins: Pins,
    supply: SourceId,
    address: [DriverId; 22],
    data: [DriverId; 16],
    clk: DriverId,
    adv: DriverId,
    cre: DriverId,
    ce: DriverId,
    oe: DriverId,
    we: DriverId,
    bytes: [DriverId; 2],
    /// Half a period of CLK.
    half: Time,
}

impl Rig {
    /// The chip before its power-up is over.
    fn cold(timing: Timing) -> Rig {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "VSS");
        let supply = sim.source_add(rails.vcc, rails.gnd, 1.8);
        let mut net = |name: &str| sim.net_add(name);
        let pins = Pins {
            address: std::array::from_fn(|bit| net(&format!("A{bit}"))),
            data: std::array::from_fn(|bit| net(&format!("DQ{bit}"))),
            clk: net("CLK"),
            adv: net("ADV#"),
            cre: net("CRE"),
            ce: net("CE#"),
            oe: net("OE#"),
            we: net("WE#"),
            bytes: [net("LB#"), net("UB#")],
            wait: net("WAIT"),
        };
        let u1 = sim.component_add("U1", Some("MT45W4MW16BCGB-7013"));
        sim.rails_set(u1, rails);
        let mut chip = sim.build(u1);
        chip.power_from(rails.vcc, rails.gnd);
        let ram = add(&mut chip, pins, timing);
        let on = sim.supply_add("bench VCC", "bench GND", 1.8);
        let bench = sim.component_add("bench", None);
        let mut builder = sim.build(bench).on(on);
        let mut driver = |net: NetId| builder.driver_add(net, Electrical::PLACEHOLDER);
        let (address, data) = (pins.address.map(&mut driver), pins.data.map(&mut driver));
        let [clk, adv, cre, ce, oe, we] =
            [pins.clk, pins.adv, pins.cre, pins.ce, pins.oe, pins.we].map(&mut driver);
        let bytes = pins.bytes.map(&mut driver);
        for net in [adv, ce, oe, we].into_iter().chain(bytes) {
            sim.drive(net, Drive::High);
        }
        for net in [clk, cre].into_iter().chain(address) {
            sim.drive(net, Drive::Low);
        }
        Rig {
            sim,
            ram,
            pins,
            supply,
            address,
            data,
            clk,
            adv,
            cre,
            ce,
            oe,
            we,
            bytes,
            half: ns(10),
        }
    }

    /// The chip with `timing`, after its power-up, with 20 ns more.
    fn with(timing: Timing) -> Rig {
        let mut rig = Rig::cold(timing);
        rig.wait(Time::from_us(150) + ns(20));
        rig
    }

    fn new() -> Rig {
        Rig::with(Timing::MT45W4MW16BCGB_7013)
    }

    /// The chip with the BCR at `bus`.
    fn burst(bus: u16) -> Rig {
        let mut rig = Rig::new();
        rig.register_write(BCR, bus);
        rig
    }

    /// This rig, whose run goes on after a finding.
    fn lenient(mut self) -> Rig {
        for kind in [
            FindingKind::SetupTime,
            FindingKind::HoldTime,
            FindingKind::PulseDuration,
            FindingKind::ClockFrequency,
            FindingKind::Protocol,
        ] {
            self.sim.allow(kind);
        }
        self
    }

    fn wait(&mut self, span: Time) {
        self.sim.run_until(self.sim.now() + span).unwrap();
    }

    /// Run on until the run stops, and say what the chip stops it with.
    fn fault(&mut self, span: Time) -> ComponentFault {
        match self.sim.run_until(self.sim.now() + span) {
            Err(Fault::Component { component, fault }) => {
                assert_eq!(component.reference, "U1");
                fault
            }
            other => panic!("{other:?}"),
        }
    }

    fn set(&mut self, driver: DriverId, high: bool) {
        self.sim.drive(driver, level(high));
    }

    fn address_set(&mut self, address: usize) {
        for (bit, driver) in self.address.into_iter().enumerate() {
            self.sim.drive(driver, level(address >> bit & 1 != 0));
        }
    }

    fn data_set(&mut self, data: Option<u16>) {
        for (bit, driver) in self.data.into_iter().enumerate() {
            self.sim.drive(driver, data.map_or(Drive::HighZ, |data| level(data >> bit & 1 != 0)));
        }
    }

    /// LB# and UB# low for the bytes that are in `enabled`.
    fn bytes_set(&mut self, enabled: [bool; 2]) {
        for (driver, enabled) in self.bytes.into_iter().zip(enabled) {
            self.sim.drive(driver, level(!enabled));
        }
    }

    /// The word on the data lines, if each is at a plain 0 or 1.
    fn data(&self) -> Option<u16> {
        self.pins.data.iter().rev().try_fold(0, |word, &net| {
            Some(word << 1 | u16::from(self.sim.nets().level(net).bit()?))
        })
    }

    /// The level that all of the data lines have.
    fn all(&self) -> Level {
        let levels = self.pins.data.map(|net| self.sim.nets().level(net));
        assert!(levels.iter().all(|&level| level == levels[0]), "{levels:?}");
        levels[0]
    }

    fn level(&self, net: NetId) -> Level {
        self.sim.nets().level(net)
    }

    /// Every input as between accesses.
    fn idle(&mut self) {
        for driver in [self.ce, self.adv, self.oe, self.we] {
            self.set(driver, true);
        }
        for driver in [self.cre, self.clk] {
            self.set(driver, false);
        }
        self.bytes_set([false; 2]);
        self.data_set(None);
        self.wait(ns(20));
    }

    /// Read a word with ADV# low throughout, after tAA.
    fn read(&mut self, address: usize) -> Option<u16> {
        self.address_set(address);
        self.bytes_set([true; 2]);
        for driver in [self.adv, self.ce, self.oe] {
            self.set(driver, false);
        }
        self.wait(ns(70));
        let data = self.data();
        self.idle();
        data
    }

    /// Start a write with ADV# low throughout, with its data 50 ns later.
    fn write_start(&mut self, address: usize, data: u16, bytes: [bool; 2]) {
        self.address_set(address);
        self.bytes_set(bytes);
        for driver in [self.adv, self.ce, self.we] {
            self.set(driver, false);
        }
        self.wait(ns(50));
        self.data_set(Some(data));
        self.wait(ns(20));
    }

    fn write(&mut self, address: usize, data: u16) {
        self.write_start(address, data, [true; 2]);
        self.write_end();
    }

    /// End a write with WE#, and hold the data for a nanosecond.
    fn write_end(&mut self) {
        self.set(self.we, true);
        self.wait(ns(1));
        self.idle();
    }

    /// Write a register through CRE without a clock: figure 12.
    fn register_write(&mut self, register: usize, value: u16) {
        self.set(self.cre, true);
        self.write_start(register | usize::from(value), 0, [false; 2]);
        self.write_end();
    }

    fn register_read(&mut self, register: usize) -> Option<u16> {
        self.set(self.cre, true);
        self.read(register)
    }

    /// One period of CLK: what the controller sees at its rising edge, with the
    /// inputs changed half a period before it.
    fn clock(&mut self) -> Seen {
        self.wait(self.half);
        let seen = Seen { wait: self.level(self.pins.wait), data: self.data() };
        self.set(self.clk, true);
        self.wait(self.half);
        self.set(self.clk, false);
        seen
    }

    /// The first clock of a burst, which takes the address.
    fn burst_start(&mut self, address: usize, is_write: bool) {
        self.address_set(address);
        for (driver, high) in [(self.ce, false), (self.adv, false), (self.we, !is_write)] {
            self.set(driver, high);
        }
        self.bytes_set([!is_write; 2]);
        self.clock();
        self.set(self.adv, true);
        self.set(self.oe, is_write);
    }

    /// Read in a burst: what the controller sees at each of the `clocks` after
    /// the first.
    fn burst_read(&mut self, address: usize, clocks: usize) -> Vec<Seen> {
        self.burst_start(address, false);
        let seen = (0..clocks).map(|_| self.clock()).collect();
        self.idle();
        seen
    }

    /// Write `data` in a burst, the first word at clock `latency` after the
    /// first, each with the bytes that are enabled.
    fn burst_write(&mut self, address: usize, latency: usize, data: &[(u16, [bool; 2])]) {
        self.burst_start(address, true);
        for _ in 1..latency {
            self.clock();
        }
        for &(data, bytes) in data {
            self.data_set(Some(data));
            self.bytes_set(bytes);
            self.clock();
        }
        self.idle();
    }

    fn memory(&mut self, address: usize, count: usize) -> Vec<Option<u16>> {
        self.ram.memory(&mut self.sim, address, count)
    }

    /// The findings so far: of which kind, and about what.
    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.sim.findings().iter().map(|found| (found.kind, found.by)).collect()
    }
}

fn undefined(what: &'static str) -> ComponentFault {
    ComponentFault::Undefined { what }
}

/// Table 11 and figure 1: each grade comes to be from its description, and
/// drives WAIT high, as the BCR's default has it, tCEW after CE# falls.
#[test]
fn each_grade_comes_to_be_from_its_description() {
    for description in [&MT45W4MW16BCGB_7013, &MT45W4MW16BCGB_701, &MT45W4MW16BCGB_708] {
        let mut bench = Bench::new(description, None);
        bench.set(&["CE#", "OE#", "WE#", "LB#", "UB#"], true);
        bench.set(&["CLK", "ADV#", "CRE"], false);
        bench.run(Time::from_us(150));
        assert_eq!(bench.level("WAIT"), Level::Floating);
        bench.set(&["CE#"], false);
        bench.run(ns(8));
        assert_eq!(bench.level("WAIT"), Level::High, "{:?}", description.names);
        assert_eq!(bench.findings(), []);
    }
}

/// Figure 1, by the numbers of the balls from A1 to A6, B1 to B6 and so on.
#[test]
fn the_pinout_is_that_of_the_ball_assignment() {
    use super::pinout;
    use crate::testing::{package_nets, pin_number};

    let wiring = MT45W4MW16BCGB_7013.wiring(package_nets(&MT45W4MW16BCGB_7013));
    let pins = pinout(&|pin| wiring.pads[pin]);
    assert_eq!(
        pins.address.map(pin_number),
        [3, 4, 5, 9, 10, 15, 16, 22, 44, 45, 46, 47, 39, 40, 33, 34, 28, 21, 43, 38, 48, 27]
    );
    assert_eq!(
        pins.data.map(pin_number),
        [12, 17, 18, 23, 29, 35, 36, 42, 7, 13, 14, 20, 26, 32, 31, 37]
    );
    let others = [pins.clk, pins.adv, pins.cre, pins.ce, pins.oe, pins.we, pins.wait];
    assert_eq!(others.map(pin_number), [50, 51, 6, 11, 2, 41, 49]);
    assert_eq!(pins.bytes.map(pin_number), [1, 8]);
}
