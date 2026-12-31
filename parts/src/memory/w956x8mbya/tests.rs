//! Tests cite Winbond's W956D8MBYA / W956A8MBYA datasheet, revision A01-006, by
//! section, table and figure.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{HyperRam, Pins, Refresh, SIZE, Timing, W956A8MBYA, W956D8MBYA, add};
use crate::description::testing::Bench;

mod power;
mod registers;
mod timing;
mod transactions;

/// The registers by their addresses, table 5.
const ID0: u32 = 0;
const ID1: u32 = 1;
const CR0: u32 = 0x0100_0000;
const CR1: u32 = 0x0100_0001;

/// The registers after a reset, tables 8 and 11.
const CR0_RESET: u16 = 0x8F2F;
const CR1_RESET: u16 = 0xFFC1;
/// CR0's variable latency, with the default of 7 clocks.
const VARIABLE: u16 = 0x8F27;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// What the controller drives before an edge of CK.
#[derive(Clone, Copy, Debug, Default)]
struct Driven {
    byte: Option<u8>,
    mask: Option<bool>,
}

/// One W956A8MBYA and a controller, at 100 MHz.
struct Rig {
    sim: Sim,
    ram: HyperRam,
    pins: Pins,
    supply: SourceId,
    cs: DriverId,
    ck: DriverId,
    dq: [DriverId; 8],
    rwds: DriverId,
    reset: DriverId,
    /// Half a period of CK.
    half: Time,
    /// From the change of the data lines to the edge that takes them.
    setup: Time,
    /// CS# high after a transaction.
    gap: Time,
    /// The edges of CK in the last transaction.
    edges: Vec<Time>,
    /// When the last transaction began and ended.
    began: Time,
    ended: Time,
}

impl Rig {
    /// The chip before its power-up is over.
    fn cold(timing: Timing) -> Rig {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "VSS");
        let supply = sim.source_add(rails.vcc, rails.gnd, 3.0);
        let mut net = |name: &str| sim.net_add(name);
        let pins = Pins {
            cs: net("CS"),
            ck: net("CK"),
            dq: std::array::from_fn(|n| net(&format!("DQ{n}"))),
            rwds: net("RWDS"),
            reset: net("RESET"),
        };
        let u1 = sim.component_add("U1", Some("W956A8MBYA"));
        sim.rails_set(u1, rails);
        let mut chip = sim.build(u1);
        chip.power_from(rails.vcc, rails.gnd);
        let ram = add(&mut chip, pins, timing);
        let on = sim.supply_add("bench VCC", "bench GND", 3.0);
        let bench = sim.component_add("bench", None);
        let mut builder = sim.build(bench).on(on);
        let mut driver = |net: NetId| builder.driver_add(net, Electrical::PLACEHOLDER);
        let (cs, ck, rwds) = (driver(pins.cs), driver(pins.ck), driver(pins.rwds));
        let (dq, reset) = (pins.dq.map(&mut driver), driver(pins.reset));
        sim.drive(cs, Drive::High);
        sim.drive(ck, Drive::Low);
        Rig {
            sim,
            ram,
            pins,
            supply,
            cs,
            ck,
            dq,
            rwds,
            reset,
            half: ns(5),
            setup: ns(2),
            gap: ns(40),
            edges: Vec::new(),
            began: Time::ZERO,
            ended: Time::ZERO,
        }
    }

    /// The chip with `timing`, after its power-up.
    fn with(timing: Timing) -> Rig {
        let mut rig = Rig::cold(timing);
        rig.wait(Time::from_us(150));
        rig
    }

    /// The chip that no refresh gets in the way of, after its power-up.
    fn new() -> Rig {
        Rig::with(Timing { refresh: Refresh::Never, ..Timing::STANDARD })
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

    /// CS# low for `span`, without a clock.
    fn select_pulse(&mut self, span: Time) {
        self.sim.drive(self.cs, Drive::Low);
        self.wait(span);
        self.sim.drive(self.cs, Drive::High);
        self.ended = self.sim.now();
    }

    fn drive(&mut self, Driven { byte, mask }: Driven) {
        let level = |bit: Option<bool>| match bit {
            Some(true) => Drive::High,
            Some(false) => Drive::Low,
            None => Drive::HighZ,
        };
        for (n, driver) in self.dq.into_iter().enumerate() {
            self.sim.drive(driver, level(byte.map(|byte| byte >> n & 1 != 0)));
        }
        self.sim.drive(self.rwds, level(mask));
    }

    /// A transaction with an edge of CK for each of `edges`, the first a rising
    /// one, and CS# high for a while after it. Fails with the fault that stops
    /// the run.
    fn try_transfer(&mut self, edges: &[Driven]) -> Result<(), ComponentFault> {
        self.edges.clear();
        self.sim.drive(self.cs, Drive::Low);
        self.began = self.sim.now();
        for (n, &driven) in edges.iter().enumerate() {
            self.step(self.half - self.setup)?;
            self.drive(driven);
            self.step(self.setup)?;
            self.sim.drive(self.ck, if n % 2 == 0 { Drive::High } else { Drive::Low });
            self.edges.push(self.sim.now());
        }
        self.step(self.half)?;
        self.drive(Driven::default());
        self.sim.drive(self.cs, Drive::High);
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

    /// What the chip says that is undefined about a transaction of `edges`.
    fn undefined(&mut self, edges: &[Driven]) -> &'static str {
        match self.try_transfer(edges) {
            Err(ComponentFault::Undefined { what }) => what,
            other => panic!("{other:?}"),
        }
    }

    /// The level of `net` at `time`.
    fn level_at(&self, net: NetId, time: Time) -> Level {
        let history = self.sim.nets().history(net);
        history[history.partition_point(|&(at, _)| at <= time) - 1].1
    }

    /// The byte on the data lines at `time`, if each is at a clear level.
    fn byte_at(&self, time: Time) -> Option<u8> {
        self.pins
            .dq
            .iter()
            .rev()
            .try_fold(0, |byte, &net| Some(byte << 1 | u8::from(self.level_at(net, time).bit()?)))
    }

    /// The bytes of the last read, by the strobe: each edge of RWDS from its
    /// first rise after the command on, and the byte 1 ns after it.
    fn strobed(&self) -> Vec<(Time, Option<u8>)> {
        let after = self.edges[5] + ns(8);
        let history = self.sim.nets().history(self.pins.rwds);
        history
            .iter()
            .filter(|&&(at, _)| at > after && at <= self.ended)
            .skip_while(|&&(_, level)| level != Level::High)
            .map(|&(at, _)| (at, self.byte_at(at + ns(1))))
            .collect()
    }

    /// Read `count` bytes from the word at `address` on, after `latency` clocks
    /// in all.
    fn read_after(
        &mut self,
        latency: usize,
        kind: Kind,
        address: u32,
        count: usize,
    ) -> Vec<Option<u8>> {
        let mut edges = command(kind, address);
        // The last byte comes after the next edge.
        edges.resize(2 * (2 + latency) + count + 2, Driven::default());
        self.transfer(&edges);
        self.strobed().into_iter().map(|(_, byte)| byte).take(count).collect()
    }

    /// Read `count` bytes at the latency after a reset, twice 7 clocks.
    fn read(&mut self, kind: Kind, address: u32, count: usize) -> Vec<Option<u8>> {
        self.read_after(14, kind, address, count)
    }

    /// Write `bytes` from the word at `address` on, at the latency after a
    /// reset.
    fn write(&mut self, kind: Kind, address: u32, bytes: &[u8]) {
        let bytes: Vec<_> = bytes.iter().map(|&byte| (byte, false)).collect();
        self.transfer(&write_edges(14, kind, address, &bytes));
    }

    fn register_read(&mut self, latency: usize, register: u32) -> u16 {
        let bytes = self.read_after(latency, Kind::RegisterRead, register, 2);
        u16::from_be_bytes([bytes[0].unwrap(), bytes[1].unwrap()])
    }

    fn register_write(&mut self, register: u32, value: u16) {
        self.transfer(&register_write_edges(register, value));
    }

    /// What the memory holds from the word at `address` on.
    fn memory(&mut self, address: usize, count: usize) -> Vec<Option<u8>> {
        self.ram.memory(&mut self.sim, 2 * address, count)
    }

    /// The findings so far: of which kind, and about what.
    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.sim.findings().iter().map(|found| (found.kind, found.by)).collect()
    }
}

/// The first bits of a command and address, table 2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Read = 0xA0,
    ReadWrapped = 0x80,
    Write = 0x20,
    WriteWrapped = 0x00,
    RegisterRead = 0xE0,
    RegisterWrite = 0x60,
}

/// The six edges with a command and the address of a word: tables 1 and 2. The
/// address of a register is that of table 5, bytes 1, 2, 3 and 5 of it.
fn command(kind: Kind, address: u32) -> Vec<Driven> {
    let is_register = matches!(kind, Kind::RegisterRead | Kind::RegisterWrite);
    let bytes = if is_register {
        let [a, b, c, d] = address.to_be_bytes();
        [kind as u8, 0, a, b | c, 0, d]
    } else {
        let [a, b, c, d] = (address >> 3).to_be_bytes();
        [kind as u8 | a, b, c, d, 0, address as u8 & 0b111]
    };
    bytes.map(|byte| Driven { byte: Some(byte), mask: None }).to_vec()
}

/// The edges of a write of `bytes`, each with the level of RWDS.
fn write_edges(latency: usize, kind: Kind, address: u32, bytes: &[(u8, bool)]) -> Vec<Driven> {
    let mut edges = command(kind, address);
    edges.resize(2 * (2 + latency) - 1, Driven::default());
    // The preamble, in the last cycle of the latency.
    edges.push(Driven { byte: None, mask: Some(false) });
    edges.extend(bytes.iter().map(|&(byte, mask)| Driven { byte: Some(byte), mask: Some(mask) }));
    edges
}

fn register_write_edges(register: u32, value: u16) -> Vec<Driven> {
    let mut edges = command(Kind::RegisterWrite, register);
    edges.extend(value.to_be_bytes().map(|byte| Driven { byte: Some(byte), mask: None }));
    edges
}

/// Count up from `first`.
fn counted(first: u8, count: usize) -> Vec<u8> {
    (0..count).map(|n| first.wrapping_add(n as u8)).collect()
}

fn known(bytes: &[u8]) -> Vec<Option<u8>> {
    bytes.iter().copied().map(Some).collect()
}

/// Section 2: the W956D8MBYA is for 1.8 V, and the W956A8MBYA for 3 V. Both
/// come to be from their descriptions, and say with RWDS that the latency comes
/// twice, by the default of table 8.
#[test]
fn both_parts_come_to_be_from_their_descriptions() {
    for description in [&W956D8MBYA, &W956A8MBYA] {
        let mut bench = Bench::new(description, None);
        bench.set(&["CS"], true);
        bench.set(&["CK"], false);
        bench.run(Time::from_us(150));
        bench.set(&["CS"], false);
        bench.run(ns(12));
        assert_eq!(bench.level("RWDS"), Level::High, "{:?}", description.names);
        assert_eq!(bench.findings(), []);
    }
}
