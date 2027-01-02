//! Tests cite AP Memory's APS6408L-3OBMx datasheet, revision 4.0, by section,
//! table and figure.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{APS6408L_3OBM, APS6408L_3OBMX, Pins, Psram, Refresh, SIZE, STANDARD, Timing, add};
use crate::description::testing::Bench;

mod commands;
mod registers;
mod resets;
mod timing;

const READ: u8 = 0x00;
const READ_LINEAR: u8 = 0x20;
const WRITE: u8 = 0x80;
const WRITE_LINEAR: u8 = 0xA0;
const REGISTER_READ: u8 = 0x40;
const REGISTER_WRITE: u8 = 0xC0;
const GLOBAL_RESET: u8 = 0xFF;

/// The clocks of a read or a write up to its latency.
const ADDRESS_CLOCKS: usize = 3;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// What the controller drives before an edge of CLK: the data lines, and
/// DQS/DM.
#[derive(Clone, Copy, Debug, Default)]
struct Driven {
    byte: Option<u8>,
    mask: Option<bool>,
}

/// One APS6408L and a controller, which keeps to its timing at 100 MHz.
struct Rig {
    sim: Sim,
    psram: Psram,
    pins: Pins,
    supply: SourceId,
    ce: DriverId,
    clk: DriverId,
    adq: [DriverId; 8],
    dqs: DriverId,
    reset: DriverId,
    /// Half a period of CLK.
    half: Time,
    /// From the change of the data lines to the edge that takes them.
    setup: Time,
    /// CE# high after a transfer.
    gap: Time,
    /// When CLK rose in the last transfer.
    rises: Vec<Time>,
    /// When the last transfer ended.
    ended: Time,
}

impl Rig {
    /// The chip without a push-out by the refresh, before its power-up is over.
    fn cold(timing: Timing) -> Rig {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VDD", "VSS");
        let supply = sim.source_add(rails.vcc, rails.gnd, 3.0);
        let mut net = |name: &str| sim.net_add(name);
        let pins = Pins {
            ce: net("CE"),
            clk: net("CLK"),
            adq: std::array::from_fn(|n| net(&format!("ADQ{n}"))),
            dqs: net("DQS"),
            reset: net("RST"),
        };
        let u1 = sim.component_add("U1", Some("APS6408L"));
        sim.rails_set(u1, rails);
        let mut chip = sim.build(u1);
        chip.power_from(rails.vcc, rails.gnd);
        let psram = add(&mut chip, pins, timing);
        let on = sim.supply_add("bench VCC", "bench GND", 3.0);
        let bench = sim.component_add("bench", None);
        let mut builder = sim.build(bench).on(on);
        let mut driver = |net: NetId| builder.driver_add(net, Electrical::PLACEHOLDER);
        let (ce, clk, dqs) = (driver(pins.ce), driver(pins.clk), driver(pins.dqs));
        let (adq, reset) = (pins.adq.map(&mut driver), driver(pins.reset));
        sim.drive(ce, Drive::High);
        sim.drive(clk, Drive::Low);
        Rig {
            sim,
            psram,
            pins,
            supply,
            ce,
            clk,
            adq,
            dqs,
            reset,
            half: ns(5),
            setup: ns(2),
            gap: ns(60),
            rises: Vec::new(),
            ended: Time::ZERO,
        }
    }

    /// The chip with `timing`, after its power-up.
    fn with(timing: Timing) -> Rig {
        let mut rig = Rig::cold(timing);
        rig.wait(Time::from_us(150));
        rig.reset_pulse(Time::from_us(1));
        rig.wait(Time::from_us(2));
        rig
    }

    /// The chip that no refresh puts off, after its power-up.
    fn new() -> Rig {
        Rig::with(Timing { refresh: Refresh::Never, ..STANDARD })
    }

    /// This rig, whose run goes on after a finding about timing.
    fn lenient(mut self) -> Rig {
        for kind in [
            FindingKind::SetupTime,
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

    fn reset_pulse(&mut self, span: Time) {
        self.sim.drive(self.reset, Drive::Low);
        self.wait(span);
        self.sim.drive(self.reset, Drive::High);
    }

    fn drive(&mut self, Driven { byte, mask }: Driven) {
        let level = |bit: Option<bool>| match bit {
            Some(true) => Drive::High,
            Some(false) => Drive::Low,
            None => Drive::HighZ,
        };
        for (n, driver) in self.adq.into_iter().enumerate() {
            self.sim.drive(driver, level(byte.map(|byte| byte >> n & 1 != 0)));
        }
        self.sim.drive(self.dqs, level(mask));
    }

    /// A transfer with an edge of CLK for each of `edges`, the first a rising
    /// one, and CE# high for a while after it. Fails with the fault that
    /// stops the run.
    fn try_transfer(&mut self, edges: &[Driven]) -> Result<(), ComponentFault> {
        self.rises.clear();
        self.sim.drive(self.ce, Drive::Low);
        for (n, &driven) in edges.iter().enumerate() {
            self.step(self.half - self.setup)?;
            self.drive(driven);
            self.step(self.setup)?;
            let is_rising = n % 2 == 0;
            self.sim.drive(self.clk, if is_rising { Drive::High } else { Drive::Low });
            if is_rising {
                self.rises.push(self.sim.now());
            }
        }
        self.step(self.half)?;
        self.sim.drive(self.clk, Drive::Low);
        self.drive(Driven::default());
        self.sim.drive(self.ce, Drive::High);
        self.ended = self.sim.now();
        self.step(self.gap)
    }

    fn step(&mut self, span: Time) -> Result<(), ComponentFault> {
        match self.sim.run_until(self.sim.now() + span) {
            Ok(_) => Ok(()),
            Err(Fault::Component { component, fault }) => {
                assert_eq!(component.reference, "U1");
                Err(fault)
            }
            Err(fault) => panic!("{fault}"),
        }
    }

    fn transfer(&mut self, edges: &[Driven]) {
        self.try_transfer(edges).unwrap();
    }

    /// The level of `net` at `time`.
    fn level_at(&self, net: NetId, time: Time) -> Level {
        let history = self.sim.nets().history(net);
        history[history.partition_point(|&(at, _)| at <= time) - 1].1
    }

    /// The byte on the data lines at `time`, if each is at a clear level.
    fn byte_at(&self, time: Time) -> Option<u8> {
        self.pins
            .adq
            .iter()
            .rev()
            .try_fold(0, |byte, &net| Some(byte << 1 | u8::from(self.level_at(net, time).bit()?)))
    }

    /// The bytes of the last transfer, by the strobe: each edge of DQS/DM from
    /// its first rise on, and the byte 1 ns after it.
    fn strobed(&self) -> Vec<(Time, Option<u8>)> {
        let history = self.sim.nets().history(self.pins.dqs);
        history
            .iter()
            .filter(|&&(at, _)| at > self.rises[ADDRESS_CLOCKS] && at <= self.ended)
            .skip_while(|&&(_, level)| level != Level::High)
            .map(|&(at, _)| (at, self.byte_at(at + ns(1))))
            .collect()
    }

    /// Read `count` bytes with `code`, at the latency of MR0 after a reset.
    fn read(&mut self, code: u8, address: u32, count: usize) -> Vec<Option<u8>> {
        self.read_after(5, code, address, count)
    }

    fn read_after(
        &mut self,
        latency: usize,
        code: u8,
        address: u32,
        count: usize,
    ) -> Vec<Option<u8>> {
        // The last byte needs half a clock to come.
        let mut edges = command(code, address);
        edges.resize(2 * (ADDRESS_CLOCKS - 1 + latency) + count + 1, Driven::default());
        self.transfer(&edges);
        self.strobed().into_iter().map(|(_, byte)| byte).take(count).collect()
    }

    /// Write `bytes` with `code`, at the latency of MR4 after a reset.
    fn write(&mut self, code: u8, address: u32, bytes: &[u8]) {
        let bytes: Vec<_> = bytes.iter().map(|&byte| (byte, false)).collect();
        self.transfer(&write_edges(5, code, address, &bytes));
    }

    fn register_write(&mut self, address: u32, value: u8) {
        self.transfer(&register_write_edges(address, value));
    }

    /// What the memory holds.
    fn memory(&mut self, address: usize, count: usize) -> Vec<Option<u8>> {
        self.psram.memory(&mut self.sim, address, count)
    }

    /// The findings so far: of which kind, and about what.
    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.sim.findings().iter().map(|found| (found.kind, found.by)).collect()
    }
}

/// The edges with an instruction and an address: figures 5 and 10.
fn command(code: u8, address: u32) -> Vec<Driven> {
    [[code, code].as_slice(), &address.to_be_bytes()]
        .concat()
        .into_iter()
        .map(|byte| Driven { byte: Some(byte), mask: None })
        .collect()
}

/// The edges of a write of `bytes`, each with the level of DQS/DM.
fn write_edges(latency: usize, code: u8, address: u32, bytes: &[(u8, bool)]) -> Vec<Driven> {
    let mut edges = command(code, address);
    edges.resize(2 * (ADDRESS_CLOCKS - 1 + latency), Driven { byte: None, mask: Some(false) });
    edges.extend(bytes.iter().map(|&(byte, mask)| Driven { byte: Some(byte), mask: Some(mask) }));
    edges
}

fn register_write_edges(address: u32, value: u8) -> Vec<Driven> {
    let mut edges = command(REGISTER_WRITE, address);
    edges.extend([Driven { byte: Some(value), mask: None }; 2]);
    edges
}

/// Count up from `first`.
fn counted(first: u8, count: usize) -> Vec<u8> {
    (0..count).map(|n| first.wrapping_add(n as u8)).collect()
}

fn known(bytes: &[u8]) -> Vec<Option<u8>> {
    bytes.iter().copied().map(Some).collect()
}

/// The two parts of table 1 come to be from their descriptions. Table 28:
/// tCEM is 3 µs for the extended temperature, 8 µs for the standard one.
#[test]
fn the_extended_part_may_be_selected_for_less_time() {
    for (description, found) in [(&APS6408L_3OBM, false), (&APS6408L_3OBMX, true)] {
        let mut bench = Bench::new(description, None);
        bench.sim.allow(FindingKind::Protocol);
        bench.set(&["CE"], true);
        bench.set(&["CLK"], false);
        bench.run(Time::from_us(150));
        bench.set(&["CE"], false);
        for clk in [true, false].repeat(3) {
            bench.run(ns(10));
            bench.set(&["ADQ0", "ADQ1", "ADQ2", "ADQ3", "ADQ4", "ADQ5", "ADQ6", "ADQ7"], true);
            bench.run(ns(10));
            bench.set(&["CLK"], clk);
        }
        bench.run(ns(10));
        bench.set(&["CLK"], true);
        bench.run(Time::from_us(5));
        let findings = bench.findings();
        assert_eq!(!findings.is_empty(), found, "{findings:?}");
        assert!(findings.iter().all(|&(kind, _)| kind == FindingKind::Protocol));
    }
}
