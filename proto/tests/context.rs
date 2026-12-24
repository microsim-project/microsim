//! Tests of [`Context`] inside a chip's peripheral.

#[path = "../../core/tests/support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;

use std::collections::BTreeMap;
use std::sync::{Arc, Mutex, OnceLock};

use microsim_core::PeripheralFault;
use microsim_core::chip::{Chip, DomainId, SharedState, Standalone};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{AddressMap, BusCx, MemoryMapped, PeripheralId, Peripherals, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Builder, Time};
use microsim_proto::Context;
use toy::{Config, Toy};

/// A peripheral without registers.
#[derive(Clone)]
struct NoRegisters;

impl MemoryMapped for NoRegisters {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for NoRegisters {}

/// The times that the peripheral saw.
type Times = Arc<Mutex<Vec<Time>>>;

/// Wait for `input` to change, then for the time it did, and then for 1 µs.
/// Note the time after each.
async fn follow(cx: Cx<NoRegisters>, input: NetId, times: Times) {
    let note = || times.lock().unwrap().push(Context::now(&cx));
    Context::changed(&cx, input).await;
    note();
    Context::until(&cx, Context::now(&cx)).await;
    note();
    Context::delay(&cx, Time::from_us(1)).await;
    note();
}

/// Close and open the gate of `domain` at the cycles of `gates`.
async fn gate(cx: Cx<NoRegisters>, domain: Arc<OnceLock<DomainId>>, gates: Vec<(u64, bool)>) {
    let domain = *domain.get().expect("the chip has the domain");
    for (at, open) in gates {
        cx.until(at).await;
        cx.access(|_, bus| bus.gate(domain, open));
    }
}

/// A chip at 1 MHz, so that its cycle n is at n µs, with a peripheral that
/// runs [`follow`] in the domain that `add` adds, and also between its edges.
/// The domain is gated as `gates` says. Also returns the driver of the
/// peripheral's input, and the times it saw.
fn chip(
    add: impl FnOnce(&mut Chip) -> DomainId + Send + 'static,
    gates: Vec<(u64, bool)>,
) -> (Standalone<Toy>, DriverId, Times) {
    let (bench, domain) = (Arc::new(OnceLock::new()), Arc::new(OnceLock::new()));
    let times = Times::default();
    let (built, gated, kept) = (bench.clone(), domain.clone(), times.clone());
    let peripherals = Box::new(move |b: &mut Builder| {
        let input = b.add_net("INPUT");
        built.set(b.add_driver(input, Electrical::PLACEHOLDER)).expect("built once");
        let mut peripherals = Peripherals::new();
        let follower = Async::new(NoRegisters, move |cx| follow(cx, input, kept.clone()));
        peripherals.push("FOLLOWER", follower.between_edges());
        let keeper = Async::new(NoRegisters, move |cx| gate(cx, gated.clone(), gates.clone()));
        peripherals.push("KEEPER", keeper);
        (peripherals, AddressMap::new())
    });
    let setup = Box::new(move |chip: &mut Chip| {
        let added = add(chip);
        chip.place(PeripheralId::from_index(0), added);
        domain.set(added).expect("set once");
    });
    let config = Config {
        rate: 1_000_000.into(),
        ops: Vec::new(),
        peripherals,
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup,
    };
    let chip = Standalone::new(config).expect("the chip builds");
    let bench = *bench.get().expect("the chip is built");
    (chip, bench, times)
}

fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// In an oscillator with an edge every 2.5 µs, a change at 4.1 µs is seen then.
/// The wait of 1 µs from it ends at the first edge after 5.1 µs.
#[test]
fn a_peripheral_in_an_oscillator_sees_a_net_change_when_it_does() {
    let (mut chip, bench, times) = chip(|chip| chip.add_oscillator(400_000, true), Vec::new());
    chip.schedule_drive(bench, Drive::High, ns(4_100));
    chip.advance_to(ns(12_000)).expect("nothing is wrong");
    assert_eq!(*times.lock().unwrap(), [ns(4_100), ns(4_100), ns(7_500)]);
}

/// On the chip's clock, one that runs between edges sees the change at 4.1 µs
/// too, and the wait ends at the edge after 5.1 µs, not in a poll before it.
#[test]
fn a_peripheral_that_runs_between_edges_waits_until_an_edge() {
    let (mut chip, bench, times) = chip(|chip| chip.add_domain(DomainId::CHIP, true), Vec::new());
    chip.schedule_drive(bench, Drive::High, ns(4_100));
    chip.schedule_drive(bench, Drive::Low, ns(5_300));
    chip.advance_to(ns(12_000)).expect("nothing is wrong");
    assert_eq!(*times.lock().unwrap(), [ns(4_100), ns(4_100), ns(6_000)]);
}

/// While its clock is stopped, from 3 to 20 µs, a peripheral still sees the
/// time of a change. A wait for a time ends at the first edge once the clock
/// runs again.
#[test]
fn a_wait_for_a_time_lasts_until_a_stopped_clock_runs_again() {
    let gates = vec![(3, false), (20, true)];
    let (mut chip, bench, times) = chip(|chip| chip.add_domain(DomainId::CHIP, true), gates);
    chip.schedule_drive(bench, Drive::High, ns(4_100));
    chip.advance_to(ns(40_000)).expect("nothing is wrong");
    let times = times.lock().unwrap();
    assert_eq!(times[..2], [ns(4_100), ns(4_100)]);
    assert!((ns(20_000)..=ns(21_000)).contains(&times[2]), "{times:?}");
}
