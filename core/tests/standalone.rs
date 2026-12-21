//! What a `Standalone` chip offers a test: its time, its nets, and the bus
//! as a debugger reaches it.

#[path = "support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;

use microsim_core::chip::{SharedState, Standalone};
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::{AddressMap, BusCx, MemoryMapped, Peripheral, Peripherals, Size};
use microsim_core::sim::net::Electrical;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::sim::{Builder, Time};
use std::collections::BTreeMap;
use toy::{Config, Op, Toy};

/// Where [`Latch`] is on the bus.
const LATCH: u32 = 0x4000_0000;

/// A peripheral with one register, which reads as what was last written.
struct Latch(u32);

impl MemoryMapped for Latch {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.0)
    }

    fn write(&mut self, _: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.0 = value;
        Ok(())
    }
}

impl Peripheral for Latch {
    fn poll(&mut self, _: &mut BusCx) {}
}

/// A chip at 2 MHz, so that cycle n starts at n / 2 µs, running `ops`, with
/// a [`Latch`].
fn chip(ops: &[Op]) -> Standalone<Toy> {
    let peripherals = Box::new(|_: &mut Builder| {
        let mut peripherals = Peripherals::new();
        let latch = peripherals.push("LATCH", Latch(0));
        let mut map = AddressMap::new();
        map.claim(LATCH, LATCH + 3, latch);
        (peripherals, map)
    });
    let shared = SharedState::default();
    let config = Config {
        hz: 2_000_000,
        ops: ops.to_vec(),
        peripherals,
        shared,
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup: toy::as_built(),
    };
    Standalone::new(config).expect("the chip builds")
}

#[test]
fn the_time_is_that_of_the_cycle_the_core_has_reached() {
    let mut chip = chip(&[Op::Run(3)]);
    assert_eq!(chip.step(), Ok(()));
    assert_eq!(chip.now(), Time::from_ns(1500));
    assert_eq!(chip.time_of_cycle(7), Time::from_ns(3500));
}

#[test]
fn a_debugger_reads_what_it_wrote_to_a_peripheral() {
    let mut chip = chip(&[]);
    assert_eq!(chip.write(LATCH, Size::Word, 0x5A5A), Ok(()));
    assert_eq!(chip.read(LATCH, Size::Word), Ok(0x5A5A));
}

/// The chip is on rails called VCC and GND, for a test to put what it adds
/// on too. No source holds a voltage between them.
#[test]
fn the_chip_is_on_rails_of_its_own() {
    let chip = chip(&[]);
    let rails = chip.rails;
    assert_eq!((chip.nets().name(rails.vcc), chip.nets().name(rails.gnd)), ("VCC", "GND"));
    assert_eq!(chip.sim.rails(chip.sim.component_of(chip.id.device())), Some(rails));
    assert_eq!(chip.sim.voltage(rails.vcc, rails.gnd), None);
}

#[test]
fn a_test_drives_a_net_of_the_chips_simulation() {
    let mut chip = chip(&[]);
    let bench = chip.sim.add_component("bench", None);
    chip.sim.set_rails(bench, chip.rails);
    let net = chip.sim.add_net("N");
    let driver = chip.nets_mut().add_driver(net, bench, Electrical::PLACEHOLDER);
    chip.drive(driver, Drive::High);
    assert_eq!(chip.nets().level(net), Level::High);
}
