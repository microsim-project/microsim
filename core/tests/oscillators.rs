//! What a chip does with a peripheral in an oscillator of its own: it
//! counts the oscillator's edges, and acts at their times, between the
//! chip's edges.

#[path = "support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

use microsim_core::chip::{SharedState, Standalone};
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{AddressMap, BusCx, MemoryMapped, PeripheralId, Peripherals, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Time, join};
use toy::{Config, Done, Op, Toy};

/// Where the peripheral is on the bus.
const TOGGLER: u32 = 0x4000_0000;

/// The oscillator's frequency: an edge every 2.5 µs, on the chip's edges
/// at every other one.
const HZ: u64 = 400_000;

/// A peripheral that toggles its output every third cycle of its clock,
/// from low, and notes each change of its input with the cycle and the
/// time. It requests interrupt 0 from its cycle `irq_from` on, and its
/// register reads as its cycle.
#[derive(Clone)]
struct Toggler {
    output: DriverId,
    input: NetId,
    irq_from: u64,
    heard: Vec<(u64, Time)>,
}

impl MemoryMapped for Toggler {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(cx.cycle as u32)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for Toggler {
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(cycle >= self.irq_from)
    }
}

async fn toggle(cx: Cx<Toggler>) {
    let toggles = async {
        let output = cx.regs(|regs| regs.output);
        cx.drive(output, Drive::Low);
        let mut high = false;
        loop {
            cx.clocks(3).await;
            high = !high;
            cx.drive(output, if high { Drive::High } else { Drive::Low });
        }
    };
    let heard = async {
        let input = cx.regs(|regs| regs.input);
        loop {
            cx.changed(input).await;
            let now = cx.access(|_, bus| (bus.cycle, bus.time()));
            cx.regs(|regs| regs.heard.push(now));
        }
    };
    join(toggles, heard).await;
}

/// The net of the toggler's output, and the bench's driver of its input.
#[derive(Clone, Copy)]
struct Pins {
    output: NetId,
    bench: DriverId,
}

/// A chip at 1 MHz, so that its cycle n is at n µs, running `ops`, with a
/// toggler in an oscillator of 400 kHz that requests its interrupt from its
/// cycle `irq_from` on.
fn chip(ops: &[Op], irq_from: u64) -> (Standalone<Toy>, Pins) {
    let pins = Arc::new(OnceLock::new());
    let built = pins.clone();
    let peripherals = Box::new(move |b: &mut Builder| {
        let output = b.add_net("OUTPUT");
        let input = b.add_net("INPUT");
        let pins = Pins { output, bench: b.add_driver(input, Electrical::PLACEHOLDER) };
        built.set(pins).unwrap_or_else(|_| unreachable!("built once"));
        let toggler = Toggler {
            output: b.add_driver(output, Electrical::PLACEHOLDER),
            input,
            irq_from,
            heard: Vec::new(),
        };
        let mut peripherals = Peripherals::new();
        let id = peripherals.push("TOGGLER", Async::new(toggler, toggle));
        let mut map = AddressMap::new();
        map.claim(TOGGLER, TOGGLER + 0xff, id);
        (peripherals, map)
    });
    let setup = Box::new(|chip: &mut microsim_core::chip::Chip| {
        let crystal = chip.add_oscillator(HZ);
        chip.place(PeripheralId::from_index(0), crystal);
    });
    let config = Config {
        hz: 1_000_000,
        ops: ops.to_vec(),
        peripherals,
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup,
    };
    let chip = Standalone::new(config).expect("the chip builds");
    let pins = *pins.get().expect("the chip is built");
    (chip, pins)
}

fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// What the toggler heard.
fn heard(chip: &Standalone<Toy>) -> Vec<(u64, Time)> {
    let id = PeripheralId::from_index(0);
    chip.chip.io.peripherals.typed::<Async<Toggler>>(id).regs(|regs| regs.heard.clone())
}

/// The output changes at the oscillator's edges 3, 6, 9 and 12, at 7.5, 15,
/// 22.5 and 30 µs: two of them between the chip's edges.
#[test]
fn a_peripheral_in_an_oscillator_drives_at_its_edges() {
    let (mut chip, pins) = chip(&[], u64::MAX);
    let _ = chip.run_until(ns(31_000));
    let history = chip.nets().history(pins.output);
    let changes: Vec<_> = history.iter().skip_while(|&&(_, level)| level != Level::Low).collect();
    let expected = [
        (ns(0), Level::Low),
        (ns(7_500), Level::High),
        (ns(15_000), Level::Low),
        (ns(22_500), Level::High),
        (ns(30_000), Level::Low),
    ];
    assert_eq!(changes.into_iter().copied().collect::<Vec<_>>(), expected);
}

/// A read at the chip's edge 42, 42 µs, sees the oscillator's last edge at
/// or before it, 16 at 40 µs. One at 45 µs, an edge of both, sees 18.
#[test]
fn a_register_read_sees_the_oscillators_last_edge() {
    let ops = [Op::Run(42), Op::Read(TOGGLER), Op::Run(2), Op::Read(TOGGLER)];
    let (mut chip, _) = chip(&ops, u64::MAX);
    let _ = chip.run_until(ns(60_000));
    assert_eq!(chip.cpu.done, [(42, Done::Read(16)), (45, Done::Read(18))]);
}

/// The toggler requests its interrupt from its cycle 7, at 17.5 µs, which
/// the chip sees at its next edge, 18.
#[test]
fn the_chip_sees_an_oscillators_request_at_its_next_edge() {
    let (mut chip, _) = chip(&[Op::Spin(1)], 7);
    let _ = chip.run_until(ns(30_000));
    assert_eq!(chip.cpu.done, [(18, Done::Spun(1))]);
}

/// A change of the input between the chip's edges reaches the toggler at
/// once, at its last edge before.
#[test]
fn a_peripheral_in_an_oscillator_hears_a_change_when_it_comes() {
    let (mut chip, pins) = chip(&[], u64::MAX);
    chip.schedule_drive(pins.bench, Drive::High, ns(41_300));
    let _ = chip.run_until(ns(50_000));
    assert_eq!(heard(&chip), [(16, ns(41_300))]);
}
