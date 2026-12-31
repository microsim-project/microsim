//! Tests cite Macronix's MX25LM51245G datasheet, PM2357 revision 1.1, by
//! section, table and figure.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, SourceId};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::{
    BLOCK, Cycles, Flash, MX25LM51245G_M, MX25LM51245G_XD, Pins, SECTOR, SIZE, Timing, add,
};
use crate::description::testing::Bench;

mod ecc;
mod reads;
mod registers;
mod resets;
mod timing;
mod writes;

/// The last address of Configuration Register 2 and two others.
const MODES: u32 = 0;
const DUMMIES: u32 = 0x300;
const DEFAULTS: u32 = 0x4000_0000;
const CRC_STATUS: u32 = 0x8000_0000;

const WREN: u8 = 0x06;
const RDSR: u8 = 0x05;
const RDCR: u8 = 0x15;
const RDSCUR: u8 = 0x2B;
const RDID: u8 = 0x9F;

const fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// The three modes, each with DOPI and SOPI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Spi = 0b00,
    Str = 0b01,
    Dtr = 0b10,
}

const MODES_ALL: [Mode; 3] = [Mode::Spi, Mode::Str, Mode::Dtr];
const OCTAL: [Mode; 2] = [Mode::Str, Mode::Dtr];

/// One MX25LM51245G and a controller, whose clock runs at 62.5 MHz.
struct Rig {
    sim: Sim,
    flash: Flash,
    pins: Pins,
    supply: SourceId,
    cs: DriverId,
    sclk: DriverId,
    sio: [DriverId; 8],
    reset: DriverId,
    /// The mode that the controller uses.
    mode: Mode,
    /// Half a period of SCLK.
    half: Time,
    /// From the change of the data lines to the edge that takes them.
    setup: Time,
    /// CS# high after a transfer.
    gap: Time,
    /// The edges of SCLK in the last transfer, the first a rising one.
    edges: Vec<Time>,
    /// How many of them the bytes to the flash took, and the dummy cycles.
    sent: usize,
}

impl Rig {
    /// The chip before its power-up is over.
    fn cold(timing: Timing, image: &[u8]) -> Rig {
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let supply = sim.source_add(rails.vcc, rails.gnd, 3.0);
        let mut net = |name: &str| sim.net_add(name);
        let pins = Pins {
            cs: net("CS"),
            sclk: net("SCLK"),
            sio: std::array::from_fn(|n| net(&format!("SIO{n}"))),
            dqs: net("DQS"),
            reset: net("RESET"),
            ecs: Some(net("ECS")),
        };
        let u1 = sim.component_add("U1", Some("MX25LM51245G"));
        sim.rails_set(u1, rails);
        let mut chip = sim.build(u1);
        chip.power_from(rails.vcc, rails.gnd);
        let flash = add(&mut chip, pins, timing, image);
        let on = sim.supply_add("bench VCC", "bench GND", 3.0);
        let bench = sim.component_add("bench", None);
        let mut builder = sim.build(bench).on(on);
        let mut driver = |net: NetId| builder.driver_add(net, Electrical::PLACEHOLDER);
        let (cs, sclk, sio) = (driver(pins.cs), driver(pins.sclk), pins.sio.map(&mut driver));
        let (reset, ecs) = (driver(pins.reset), driver(pins.ecs.unwrap()));
        sim.drive(cs, Drive::High);
        sim.drive(sclk, Drive::Low);
        sim.drive(ecs, Drive::PullUp);
        Rig {
            sim,
            flash,
            pins,
            supply,
            cs,
            sclk,
            sio,
            reset,
            mode: Mode::Spi,
            half: ns(8),
            setup: ns(3),
            gap: ns(60),
            edges: Vec::new(),
            sent: 0,
        }
    }

    /// The chip with `image` after its power-up.
    fn with(image: &[u8]) -> Rig {
        let mut rig = Rig::cold(Timing::MAX, image);
        rig.wait(Time::from_ms(3));
        rig
    }

    fn new() -> Rig {
        Rig::with(&[])
    }

    /// The chip with `image`, switched to `mode`.
    fn of(mode: Mode, image: &[u8]) -> Rig {
        let mut rig = Rig::with(image);
        rig.mode_set(mode);
        rig
    }

    /// This rig, whose run goes on after a finding about timing.
    fn lenient(mut self) -> Rig {
        for kind in
            [FindingKind::SetupTime, FindingKind::PulseDuration, FindingKind::ClockFrequency]
        {
            self.sim.allow(kind);
        }
        self
    }

    fn mode_set(&mut self, mode: Mode) {
        if mode != Mode::Spi {
            self.cr2_write(MODES, mode as u8);
            self.mode = mode;
        }
    }

    fn wait(&mut self, span: Time) {
        self.step(span).unwrap();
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

    /// Drive `byte` on the lines, or one bit of it on SIO0 in the SPI mode, or
    /// nothing.
    fn lines(&mut self, byte: Option<u8>) {
        let count = if self.mode == Mode::Spi { 1 } else { 8 };
        for (n, driver) in self.sio.into_iter().enumerate().take(count) {
            self.sim.drive(
                driver,
                match byte.map(|byte| byte >> n & 1) {
                    Some(1) => Drive::High,
                    Some(_) => Drive::Low,
                    None => Drive::HighZ,
                },
            );
        }
    }

    /// A transfer with an edge of SCLK for each of `edges`, before which the
    /// controller drives the lines so.
    fn try_edges(&mut self, edges: &[Option<u8>]) -> Result<(), ComponentFault> {
        self.edges.clear();
        self.sim.drive(self.cs, Drive::Low);
        for (n, &byte) in edges.iter().enumerate() {
            self.step(self.half - self.setup)?;
            self.lines(byte);
            self.step(self.setup)?;
            self.sim.drive(self.sclk, if n % 2 == 0 { Drive::High } else { Drive::Low });
            self.edges.push(self.sim.now());
        }
        self.step(self.half)?;
        self.sim.drive(self.cs, Drive::High);
        self.lines(None);
        self.step(ns(5))?;
        self.sim.drive(self.sclk, Drive::Low);
        self.step(self.gap - ns(5))
    }

    /// Send `bytes`, let `dummies` cycles pass, and go on for the time of
    /// `count` bytes from the flash.
    fn try_send(
        &mut self,
        bytes: &[u8],
        dummies: usize,
        count: usize,
    ) -> Result<(), ComponentFault> {
        let mut edges: Vec<Option<u8>> = match self.mode {
            Mode::Spi => bytes
                .iter()
                .flat_map(|&byte| (0..16).map(move |n| Some(byte >> (7 - n / 2) & 1)))
                .collect(),
            Mode::Str => bytes.iter().flat_map(|&byte| [Some(byte); 2]).collect(),
            Mode::Dtr => bytes.iter().copied().map(Some).collect(),
        };
        self.sent = edges.len() + 2 * dummies;
        let each = match self.mode {
            Mode::Spi => 16,
            Mode::Str => 2,
            Mode::Dtr => 1,
        };
        edges.resize(self.sent + each * count, None);
        self.try_edges(&edges)
    }

    fn send(&mut self, bytes: &[u8]) {
        self.try_send(bytes, 0, 0).unwrap();
    }

    /// An instruction in the controller's mode.
    fn code(&self, code: u8) -> Vec<u8> {
        if self.mode == Mode::Spi { vec![code] } else { vec![code, !code] }
    }

    /// An instruction with an address of four bytes, and `data`.
    fn at(&self, code: u8, address: u32, data: &[u8]) -> Vec<u8> {
        [self.code(code).as_slice(), &address.to_be_bytes(), data].concat()
    }

    /// An instruction alone.
    fn command(&mut self, code: u8) {
        self.send(&self.code(code));
    }

    /// The level of `net` at `time`.
    fn level_at(&self, net: NetId, time: Time) -> Level {
        let history = self.sim.nets().history(net);
        history[history.partition_point(|&(at, _)| at <= time) - 1].1
    }

    /// The byte on the lines at `time`, if each is at a clear level.
    fn byte_at(&self, time: Time) -> Option<u8> {
        self.pins
            .sio
            .iter()
            .rev()
            .try_fold(0, |byte, &net| Some(byte << 1 | u8::from(self.level_at(net, time).bit()?)))
    }

    /// The `n`th byte of the last transfer, tCLQV after the edge it follows.
    /// Its data are held longer than that.
    fn taken(&self, n: usize, is_register: bool) -> Option<u8> {
        let valid = Timing::MAX.clock_to_output;
        match self.mode {
            Mode::Spi => (0..8).try_fold(0, |byte, bit| {
                let time = self.edges[self.sent - 1 + 16 * n + 2 * bit] + valid;
                Some(byte << 1 | u8::from(self.level_at(self.pins.sio[1], time).bit()?))
            }),
            Mode::Str => self.byte_at(self.edges[self.sent - 1 + 2 * n] + valid),
            Mode::Dtr if is_register => self.byte_at(self.edges[self.sent + 2 * n] + valid),
            Mode::Dtr => self.byte_at(self.edges[self.sent + n] + valid),
        }
    }

    /// Read `count` bytes from `address` with the instruction of the mode, at
    /// the dummy cycles after a reset.
    fn read(&mut self, address: u32, count: usize) -> Vec<Option<u8>> {
        let (code, dummies) = match self.mode {
            Mode::Spi => (0x13, 0),
            Mode::Str => (0xEC, 20),
            Mode::Dtr => (0xEE, 20),
        };
        self.read_with(code, dummies, address, count)
    }

    fn read_with(
        &mut self,
        code: u8,
        dummies: usize,
        address: u32,
        count: usize,
    ) -> Vec<Option<u8>> {
        self.try_send(&self.at(code, address, &[]), dummies, count).unwrap();
        (0..count).map(|n| self.taken(n, false)).collect()
    }

    /// Read `count` bytes with an instruction on a register, which has an
    /// address and four dummy cycles in the octal modes.
    fn registers(&mut self, code: u8, address: u32, count: usize) -> Vec<Option<u8>> {
        let (bytes, dummies) = match self.mode {
            Mode::Spi => (self.code(code), 0),
            _ => (self.at(code, address, &[]), 4),
        };
        self.registers_of(&bytes, dummies, count)
    }

    fn registers_of(&mut self, bytes: &[u8], dummies: usize, count: usize) -> Vec<Option<u8>> {
        let clocked = if self.mode == Mode::Dtr { 2 * count } else { count };
        self.try_send(bytes, dummies, clocked).unwrap();
        (0..count).map(|n| self.taken(n, true)).collect()
    }

    fn register(&mut self, code: u8) -> u8 {
        let address = u32::from(code == RDCR);
        self.registers(code, address, 1)[0].expect("a clear value")
    }

    fn cr2_read(&mut self, address: u32) -> Option<u8> {
        let dummies = if self.mode == Mode::Spi { 0 } else { 4 };
        self.registers_of(&self.at(0x71, address, &[]), dummies, 1)[0]
    }

    /// The value of a register as the mode has it: figures 24, 26 and 33.
    fn doubled(&self, value: u8) -> Vec<u8> {
        if self.mode == Mode::Dtr { vec![value; 2] } else { vec![value] }
    }

    fn try_cr2_write(&mut self, address: u32, value: u8) -> Result<(), ComponentFault> {
        self.command(WREN);
        self.try_send(&self.at(0x72, address, &self.doubled(value)), 0, 0)
    }

    fn cr2_write(&mut self, address: u32, value: u8) {
        self.try_cr2_write(address, value).unwrap();
    }

    /// Write Enable, then `bytes`, and `time` for the chip to carry it out.
    fn write(&mut self, bytes: &[u8], time: Time) {
        self.command(WREN);
        self.send(bytes);
        self.wait(time);
    }

    fn program(&mut self, address: u32, data: &[u8]) {
        self.write(&self.at(0x12, address, data), Cycles::MAX.program);
    }

    fn sector_erase(&mut self, address: u32) {
        self.write(&self.at(0x21, address, &[]), Cycles::MAX.sector);
    }

    /// Write the status register, and the configuration register.
    fn status_write(&mut self, status: u8, configuration: u8) {
        assert_eq!(self.mode, Mode::Spi);
        self.write(&[0x01, status, configuration], Cycles::MAX.status);
    }

    fn reset_pulse(&mut self, span: Time) {
        self.sim.drive(self.reset, Drive::Low);
        self.wait(span);
        self.sim.drive(self.reset, Drive::High);
    }

    /// What the memory holds.
    fn memory(&mut self, address: usize, count: usize) -> Vec<u8> {
        self.flash.memory(&mut self.sim, address, count)
    }

    /// The findings so far: of which kind, and about what.
    fn findings(&self) -> Vec<(FindingKind, &'static str)> {
        self.sim.findings().iter().map(|found| (found.kind, found.by)).collect()
    }
}

/// What the run stops with for something the datasheet leaves open.
fn undefined(result: Result<(), ComponentFault>) -> &'static str {
    match result {
        Err(ComponentFault::Undefined { what }) => what,
        other => panic!("{other:?}"),
    }
}

/// What the run stops with for something that has no model.
fn unmodelled(result: Result<(), ComponentFault>) -> &'static str {
    match result {
        Err(ComponentFault::Unmodelled { what }) => what,
        other => panic!("{other:?}"),
    }
}

/// Count up from `first`.
fn counted(first: u8, count: usize) -> Vec<u8> {
    (0..count).map(|n| first.wrapping_add(n as u8)).collect()
}

fn known(bytes: &[u8]) -> Vec<Option<u8>> {
    bytes.iter().copied().map(Some).collect()
}

/// The two packages of section 3 come to be from their descriptions, and answer
/// Read Identification: table 15.
#[test]
fn both_packages_identify_themselves() {
    for description in [&MX25LM51245G_XD, &MX25LM51245G_M] {
        let mut bench = Bench::new(description, None);
        bench.set(&["CS"], true);
        bench.set(&["SCLK"], false);
        bench.run(Time::from_ms(3));
        bench.set(&["CS"], false);
        let mut taken = 0_u32;
        for n in 0..32 {
            let bit = RDID.checked_shl(n).unwrap_or(0) & 0x80 != 0;
            bench.set(&["SIO0"], n < 8 && bit);
            bench.run(ns(20));
            if n >= 8 {
                taken = taken << 1 | u32::from(bench.level("SIO1") == Level::High);
            }
            bench.set(&["SCLK"], true);
            bench.run(ns(20));
            bench.set(&["SCLK"], false);
        }
        assert_eq!(taken, 0xC2_853A);
    }
}
