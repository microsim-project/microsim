//! What a chip does with a peripheral in an oscillator of its own: it
//! counts the oscillator's edges, and acts at their times, between the
//! chip's edges.

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

use microsim_core::chip::{Chip, DomainId, OscillatorSource, SharedState, Standalone};
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{
    AddressMap, BusCx, MemoryMapped, Peripheral, PeripheralId, Peripherals, Reset, Size,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Time, join};

use crate::toy::{Config, Done, Op, Toy};

/// Where the peripheral is on the bus.
const TOGGLER: u32 = 0x4000_0000;
const NEXT_EDGE: u32 = TOGGLER + 4;
const CHIP_EDGE: u32 = TOGGLER + 8;

/// The oscillator's frequency: an edge every 2.5 µs, on the chip's edges
/// at every other one.
const HZ: u64 = 400_000;

/// A peripheral that toggles its output every third cycle of its clock,
/// from low, and notes each change of its input with the cycle and the
/// time. It requests interrupt 0 from its cycle `irq_from` on. Its register
/// reads as its cycle, the one after it as its next edge, and the one after
/// that as the chip's edge at the time.
#[derive(Clone)]
struct Toggler {
    output: DriverId,
    input: NetId,
    irq_from: u64,
    heard: Vec<(u64, Time)>,
}

impl MemoryMapped for Toggler {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let chip_edge = || cx.chip_clock().edge_at_or_after(cx.time());
        Ok(match addr {
            NEXT_EDGE => cx.next_edge(),
            CHIP_EDGE => chip_edge(),
            _ => cx.cycle,
        } as u32)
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

/// A port on the chip's clock that passes the toggler's output on to a
/// pin, with no clock. It notes the time of each change it passes on, and the
/// cycle of the oscillator `domain` then.
#[derive(Clone)]
struct Port {
    input: NetId,
    pin: DriverId,
    domain: Arc<OnceLock<DomainId>>,
    passed: Vec<(Time, u64)>,
}

impl MemoryMapped for Port {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for Port {}

async fn pass(cx: Cx<Port>) {
    let (input, pin) = cx.regs(|regs| (regs.input, regs.pin));
    loop {
        let drive = match cx.level(input) {
            Level::High => Drive::High,
            Level::Low => Drive::Low,
            _ => Drive::HighZ,
        };
        cx.pass_on(pin, drive);
        let domain = *cx.regs(|regs| regs.domain.clone()).get().expect("the chip has it");
        let passed = cx.access(|_, bus| (bus.moment(), bus.cycle_of(domain)));
        cx.regs(|regs| regs.passed.push(passed));
        cx.changed(input).await;
    }
}

/// What the keeper does to the oscillator.
#[derive(Clone, Copy)]
enum Act {
    /// Start it, with its first edge then.
    Start(Time),
    Stop,
    Switch(OscillatorSource),
    /// Change the frequency of the chip's clock.
    Chip(u64),
    /// Start another oscillator, with nothing in it, with its first edge
    /// then.
    StartAnother(Time),
}

/// A peripheral on the chip's clock that does to the oscillator what its
/// plan has, each at a cycle of the chip. It does nothing after a reset.
#[derive(Clone)]
struct Keeper {
    domain: Arc<OnceLock<DomainId>>,
    another: Arc<OnceLock<DomainId>>,
    plan: Vec<(u64, Act)>,
}

impl MemoryMapped for Keeper {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for Keeper {}

async fn keep(cx: Cx<Keeper>) {
    if cx.last_reset().is_some() {
        return;
    }
    let (domain, another, plan) =
        cx.regs(|regs| (regs.domain.clone(), regs.another.clone(), regs.plan.clone()));
    let domain = *domain.get().expect("the chip has the oscillator");
    let another = *another.get().expect("the chip has the other oscillator");
    for (at, act) in plan {
        cx.until(at).await;
        cx.access(|_, bus| match act {
            Act::Start(first) => bus.oscillator_start(domain, first),
            Act::Stop => bus.oscillator_stop(domain),
            Act::Switch(source) => bus.oscillator_switch(domain, source),
            Act::Chip(hz) => bus.frequency_set(bus.cycle, hz),
            Act::StartAnother(first) => bus.oscillator_start(another, first),
        });
    }
}

/// A peripheral that notes the cycle and the time of each poll, and does
/// nothing else.
#[derive(Default)]
struct Listener {
    polls: Vec<(u64, Time)>,
}

impl MemoryMapped for Listener {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Listener {
    fn poll(&mut self, cx: &mut BusCx) {
        self.polls.push((cx.cycle, cx.time()));
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

/// The listener's id. It is in the oscillator too, and not the chip's first
/// peripheral, so that what the chip does for it by its index is seen to
/// reach it.
fn listener_id() -> PeripheralId {
    PeripheralId::from_index(3)
}

/// The nets of the toggler's output and of the port's pin, and the bench's
/// driver of the toggler's input.
#[derive(Clone, Copy)]
struct Pins {
    output: NetId,
    pin: NetId,
    bench: DriverId,
}

/// A chip at 1 MHz, so that its cycle n is at n µs, running `ops`, with a
/// toggler in an oscillator of 400 kHz that requests its interrupt from its
/// cycle `irq_from` on.
fn chip(ops: &[Op], irq_from: u64) -> (Standalone<Toy>, Pins) {
    chip_planned(ops, irq_from, true, Vec::new())
}

/// [`chip`], with the oscillator running at power-on or not, and started
/// and stopped as `plan` says.
fn chip_planned(
    ops: &[Op],
    irq_from: u64,
    running: bool,
    plan: Vec<(u64, Act)>,
) -> (Standalone<Toy>, Pins) {
    chip_with(ops, irq_from, move |chip| chip.oscillator_add(HZ, running), plan)
}

/// [`chip_planned`], with the domain of the toggler and of a [`Listener`]
/// from `add`, and another oscillator, stopped at power-on, for the keeper to
/// start.
fn chip_with(
    ops: &[Op],
    irq_from: u64,
    add: impl FnOnce(&mut Chip) -> DomainId + Send + 'static,
    plan: Vec<(u64, Act)>,
) -> (Standalone<Toy>, Pins) {
    let pins = Arc::new(OnceLock::new());
    let built = pins.clone();
    let domain = Arc::new(OnceLock::new());
    let (keeper_domain, port_domain) = (domain.clone(), domain.clone());
    let another = Arc::new(OnceLock::new());
    let keeper_another = another.clone();
    let peripherals = Box::new(move |b: &mut Builder| {
        let output = b.net_add("OUTPUT");
        let input = b.net_add("INPUT");
        let pin = b.net_add("PIN");
        let pins = Pins { output, pin, bench: b.driver_add(input, Electrical::PLACEHOLDER) };
        built.set(pins).unwrap_or_else(|_| unreachable!("built once"));
        let toggler = Toggler {
            output: b.driver_add(output, Electrical::PLACEHOLDER),
            input,
            irq_from,
            heard: Vec::new(),
        };
        let pin = b.driver_add(pin, Electrical::PLACEHOLDER);
        let port = Port { input: output, pin, domain: port_domain, passed: Vec::new() };
        let keeper = Keeper { domain: keeper_domain, another: keeper_another, plan };
        let mut peripherals = Peripherals::new();
        let id = peripherals.push("TOGGLER", Async::new(toggler, toggle));
        peripherals.push("PORT", Async::new(port, pass).between_edges());
        peripherals.push("KEEPER", Async::new(keeper, keep));
        peripherals.push("LISTENER", Listener::default());
        let mut map = AddressMap::new();
        map.claim(TOGGLER, TOGGLER + 0xff, id);
        (peripherals, map)
    });
    let setup = Box::new(move |chip: &mut Chip| {
        let crystal = add(chip);
        chip.place(PeripheralId::from_index(0), crystal);
        chip.place(listener_id(), crystal);
        domain.set(crystal).expect("set once");
        another.set(chip.oscillator_add(HZ, false)).expect("set once");
    });
    let config = Config {
        rate: 1_000_000.into(),
        ops: ops.to_vec(),
        second: None,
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

/// What the listener noted.
fn polls(chip: &Standalone<Toy>) -> Vec<(u64, Time)> {
    chip.chip.io.peripherals.typed::<Listener>(listener_id()).polls.clone()
}

/// A peripheral in an oscillator that starts is polled at its first edge, and
/// not as it is started: started at the chip's cycle 10 with its edge 1 at
/// 10.3 µs, it is polled at 10.3 µs.
#[test]
fn a_peripheral_in_an_oscillator_is_polled_at_its_first_edge() {
    let plan = vec![(10, Act::Start(ns(10_300)))];
    let (mut chip, _) = chip_planned(&[], u64::MAX, false, plan);
    let _ = chip.run_until(ns(12_000));
    assert_eq!(polls(&chip), [(0, ns(0)), (1, ns(10_300))]);
}

/// Starting another oscillator leaves the start of one under way: started at
/// the chip's cycle 10 with its edge 1 at 15 µs, it is polled then, after
/// another is started at 11.
#[test]
fn a_peripheral_in_an_oscillator_is_polled_at_its_first_edge_after_another_starts() {
    let plan = vec![(10, Act::Start(ns(15_000))), (11, Act::StartAnother(ns(12_000)))];
    let (mut chip, _) = chip_planned(&[], u64::MAX, false, plan);
    let _ = chip.run_until(ns(20_000));
    assert_eq!(polls(&chip), [(0, ns(0)), (1, ns(15_000))]);
}

/// One stopped again before its first edge is not polled then: started at
/// the chip's cycle 10 with its edge 1 at 15 µs, and stopped at 12. The
/// toggler's interrupt request, which it holds from power-on, stays.
#[test]
fn a_peripheral_in_an_oscillator_stopped_before_its_first_edge_is_not_polled_then() {
    let plan = vec![(10, Act::Start(ns(15_000))), (12, Act::Stop)];
    let (mut chip, _) = chip_planned(&[Op::Sleep(13), Op::Spin(1)], 0, false, plan);
    let _ = chip.run_until(ns(20_000));
    assert_eq!(polls(&chip), [(0, ns(0))]);
    assert_eq!(chip.cpu.done, [(13, Done::Woke), (13, Done::Spun(1))]);
}

/// A peripheral on the chip's clock polled between its edges sees the cycle
/// of an oscillator at the time: one of 4 MHz has the toggler drive at its
/// edges 3 and 6, at 0.75 and 1.5 µs, before the chip's edges 1 and 2. At
/// power-on the port passes on the floating output, and then the low the
/// toggler drives.
#[test]
fn a_peripheral_between_the_chips_edges_sees_an_oscillators_cycle_at_the_time() {
    let add = |chip: &mut Chip| chip.oscillator_add(4_000_000, true);
    let (mut chip, _) = chip_with(&[], u64::MAX, add, Vec::new());
    let _ = chip.run_until(ns(1_600));
    let port = chip.chip.io.peripherals.typed::<Async<Port>>(PeripheralId::from_index(1));
    let passed = port.regs(|regs| regs.passed.clone());
    assert_eq!(passed, [(ns(0), 0), (ns(0), 0), (ns(750), 3), (ns(1_500), 6)]);
}

/// Nor is one switched to follow the chip's clock from its next edge, and
/// stopped at once.
#[test]
fn a_peripheral_in_an_oscillator_stopped_as_it_follows_the_chip_is_not_polled() {
    let plan = vec![(8, Act::Switch(OscillatorSource::Chip)), (8, Act::Stop)];
    let (mut chip, _) = chip_planned(&[], u64::MAX, true, plan);
    let _ = chip.run_until(ns(20_000));
    assert_eq!(polls(&chip), [(0, ns(0))]);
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

/// A peripheral in an oscillator sees the chip's clock as well as its own:
/// at the chip's edge 42 it is at 42, and at the next, 43, its own is 17.
#[test]
fn a_peripheral_in_an_oscillator_sees_the_chips_clock() {
    let ops = [Op::Run(42), Op::Read(CHIP_EDGE), Op::Read(TOGGLER)];
    let (mut chip, _) = chip(&ops, u64::MAX);
    let _ = chip.run_until(ns(60_000));
    assert_eq!(chip.cpu.done, [(42, Done::Read(42)), (43, Done::Read(17))]);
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
    chip.driver_schedule(pins.bench, Drive::High, ns(41_300));
    let _ = chip.run_until(ns(50_000));
    assert_eq!(heard(&chip), [(16, ns(41_300))]);
}

/// The changes of `net` from its first low on.
fn changes(chip: &Standalone<Toy>, net: NetId) -> Vec<(Time, Level)> {
    let history = chip.nets().history(net);
    history.iter().copied().skip_while(|&(_, level)| level != Level::Low).collect()
}

/// A port on the chip's clock that passes the output on with no clock
/// changes its pin at the output's times, between the chip's edges.
#[test]
fn a_path_with_no_clock_passes_a_change_on_at_its_time() {
    let (mut chip, pins) = chip(&[], u64::MAX);
    let _ = chip.run_until(ns(31_000));
    let expected = [
        (ns(0), Level::Low),
        (ns(7_500), Level::High),
        (ns(15_000), Level::Low),
        (ns(22_500), Level::High),
        (ns(30_000), Level::Low),
    ];
    assert_eq!(changes(&chip, pins.pin), expected);
}

/// An oscillator stopped at power-on has the toggler wait for its edge 3.
/// Started at the chip's cycle 10 with its first edge at 10.3 µs, its edge
/// 1, the toggler toggles at its edges 3 and 6, at 15.3 and 22.8 µs.
#[test]
fn a_peripheral_in_an_oscillator_waits_for_it_to_start() {
    let plan = vec![(10, Act::Start(ns(10_300)))];
    let (mut chip, pins) = chip_planned(&[], u64::MAX, false, plan);
    let _ = chip.run_until(ns(26_000));
    let expected = [(ns(0), Level::Low), (ns(15_300), Level::High), (ns(22_800), Level::Low)];
    assert_eq!(changes(&chip, pins.output), expected);
}

/// Stopped at the chip's cycle 20, after its edge 4 at 17.8 µs, the
/// oscillator holds the toggler, which waits for its edge 6. Started again
/// at the chip's 30 with its edge 5 at 40.1 µs, the toggler toggles at its
/// edges 6 and 9, at 42.6 and 50.1 µs.
#[test]
fn a_peripheral_in_a_stopped_oscillator_carries_on_when_it_starts_again() {
    let plan = vec![(10, Act::Start(ns(10_300))), (20, Act::Stop), (30, Act::Start(ns(40_100)))];
    let (mut chip, pins) = chip_planned(&[], u64::MAX, false, plan);
    let _ = chip.run_until(ns(53_000));
    let expected = [
        (ns(0), Level::Low),
        (ns(15_300), Level::High),
        (ns(42_600), Level::Low),
        (ns(50_100), Level::High),
    ];
    assert_eq!(changes(&chip, pins.output), expected);
}

/// A register read while the oscillator is stopped sees the edge it
/// stopped at.
#[test]
fn a_register_read_sees_the_edge_a_stopped_oscillator_stopped_at() {
    let plan = vec![(10, Act::Start(ns(10_300))), (20, Act::Stop)];
    let ops = [Op::Run(25), Op::Read(TOGGLER)];
    let (mut chip, _) = chip_planned(&ops, u64::MAX, false, plan);
    let _ = chip.run_until(ns(40_000));
    assert_eq!(chip.cpu.done, [(25, Done::Read(4))]);
}

/// A reset stops an oscillator that is stopped at power-on: the toggler,
/// started at 10.3 µs, drives its output low with the reset at 20 µs, as at
/// power-on, and toggles it no more.
#[test]
fn a_reset_stops_an_oscillator_stopped_at_power_on() {
    let plan = vec![(10, Act::Start(ns(10_300)))];
    let (mut chip, pins) = chip_planned(&[Op::Sleep(1_000)], u64::MAX, false, plan);
    let _ = chip.run_until(ns(20_000));
    chip.reset(Reset::External).expect("the chip resets");
    let _ = chip.run_until(ns(60_000));
    let expected = [(ns(0), Level::Low), (ns(15_300), Level::High), (ns(20_000), Level::Low)];
    assert_eq!(changes(&chip, pins.output), expected);
}

/// A change of the input while the oscillator is stopped reaches the
/// toggler at once, at the edge the oscillator stopped at: only its count
/// and its waits for cycles hold.
#[test]
fn a_peripheral_in_a_stopped_oscillator_still_hears_a_change() {
    let plan = vec![(10, Act::Start(ns(10_300))), (20, Act::Stop)];
    let (mut chip, pins) = chip_planned(&[], u64::MAX, false, plan);
    chip.driver_schedule(pins.bench, Drive::High, ns(41_300));
    let _ = chip.run_until(ns(50_000));
    assert_eq!(heard(&chip), [(4, ns(41_300))]);
}

/// The toggler, polled at its cycle 3, requests its interrupt from its cycle
/// 4 on. The oscillator stops at the chip's cycle 17, before that edge, so it
/// comes only as the oscillator starts again, at 40.1 µs: the chip sees it at
/// 41.
#[test]
fn a_stopped_oscillator_holds_an_interrupt_request_back() {
    let plan = vec![(10, Act::Start(ns(10_300))), (17, Act::Stop), (30, Act::Start(ns(40_100)))];
    let (mut chip, _) = chip_planned(&[Op::Spin(1)], 4, false, plan);
    let _ = chip.run_until(ns(60_000));
    assert_eq!(chip.cpu.done, [(41, Done::Spun(1))]);
}

/// The toggler, polled at its cycle 3 at 15.3 µs, requests its interrupt
/// from its cycle 4 on, at 17.8 µs. The oscillator stops at the chip's cycle
/// 18, after that edge, so the request stays.
#[test]
fn an_oscillator_stopped_after_a_request_came_holds_it() {
    let plan = vec![(10, Act::Start(ns(10_300))), (18, Act::Stop)];
    let (mut chip, _) = chip_planned(&[Op::Sleep(20), Op::Spin(1)], 4, false, plan);
    let _ = chip.run_until(ns(30_000));
    assert_eq!(chip.cpu.done, [(20, Done::Woke), (20, Done::Spun(1))]);
}

/// Switched to 1 MHz at the chip's cycle 8, after its edge 3 at 7.5 µs, with
/// its edge 4 at 8.2 µs, the oscillator has its edges 6 and 9 at 10.2 and
/// 13.2 µs: the count of three cycles that was under way carries on.
#[test]
fn a_peripheral_counts_on_when_its_oscillator_switches_its_frequency() {
    let source = OscillatorSource::Own { hz: 1_000_000, first: ns(8_200) };
    let (mut chip, pins) = chip_planned(&[], u64::MAX, true, vec![(8, Act::Switch(source))]);
    let _ = chip.run_until(ns(14_000));
    let expected = [
        (ns(0), Level::Low),
        (ns(7_500), Level::High),
        (ns(10_200), Level::Low),
        (ns(13_200), Level::High),
    ];
    assert_eq!(changes(&chip, pins.output), expected);
}

/// Switched at the chip's cycle 8 to 400 kHz from 0.1 µs, the oscillator
/// has its edges 4, 6 and 9 at 10.1, 15.1 and 22.6 µs: those of that clock
/// after 8 µs.
#[test]
fn an_oscillator_switched_to_a_phase_has_the_edges_from_it() {
    let source = OscillatorSource::Phased { hz: HZ, phase: ns(100), lead: None };
    let (mut chip, pins) = chip_planned(&[], u64::MAX, true, vec![(8, Act::Switch(source))]);
    let _ = chip.run_until(ns(23_000));
    let expected = [
        (ns(0), Level::Low),
        (ns(7_500), Level::High),
        (ns(15_100), Level::Low),
        (ns(22_600), Level::High),
    ];
    assert_eq!(changes(&chip, pins.output), expected);
}

/// Switched at the chip's cycle 8, 8 µs, to 400 kHz from 0.5 µs, the
/// oscillator has its edge 4 at 10.5 µs, not at 8 µs: its edges from the new
/// source are those after the time of the switch. Its edge 6 is at 15.5 µs.
#[test]
fn an_oscillator_switched_to_a_phase_starts_after_an_edge_at_the_time_of_the_switch() {
    let source = OscillatorSource::Phased { hz: HZ, phase: ns(500), lead: None };
    let (mut chip, pins) = chip_planned(&[], u64::MAX, true, vec![(8, Act::Switch(source))]);
    let _ = chip.run_until(ns(16_000));
    let expected = [(ns(0), Level::Low), (ns(7_500), Level::High), (ns(15_500), Level::Low)];
    assert_eq!(changes(&chip, pins.output), expected);
}

/// Switched at the chip's cycle 8, 8 µs, to 400 kHz from 0.1 µs with a lead
/// at 9 µs, the oscillator has its edge 4 at 9 µs and its edges after it at
/// those of that clock: 5 at 10.1 µs, 6 at 12.6 µs and 7 at 15.1 µs.
#[test]
fn an_oscillator_switched_with_a_lead_has_its_first_edge_at_it() {
    let source = OscillatorSource::Phased { hz: HZ, phase: ns(100), lead: Some(ns(9_000)) };
    let (mut chip, pins) = chip_planned(&[], u64::MAX, true, vec![(8, Act::Switch(source))]);
    let _ = chip.run_until(ns(16_000));
    let expected = [(ns(0), Level::Low), (ns(7_500), Level::High), (ns(12_600), Level::Low)];
    assert_eq!(changes(&chip, pins.output), expected);
}

/// A lead at or before the time of the switch, or after the first edge of
/// the clock, is left out: here one at 11 µs, after the edge at 10.1 µs.
#[test]
fn an_oscillator_switched_with_a_late_lead_leaves_it_out() {
    let source = OscillatorSource::Phased { hz: HZ, phase: ns(100), lead: Some(ns(11_000)) };
    let (mut chip, pins) = chip_planned(&[], u64::MAX, true, vec![(8, Act::Switch(source))]);
    let _ = chip.run_until(ns(23_000));
    let expected = [
        (ns(0), Level::Low),
        (ns(7_500), Level::High),
        (ns(15_100), Level::Low),
        (ns(22_600), Level::High),
    ];
    assert_eq!(changes(&chip, pins.output), expected);
}

/// Following the chip's clock from its cycle 8, the oscillator has its
/// edges 4 and on at the chip's 9 and on, also as the chip slows down to
/// 500 kHz at its cycle 13, 13 µs. Back at 400 kHz from the chip's cycle 18,
/// at 23 µs and its edge 13, it has its edge 15 at 26.6 µs.
#[test]
fn a_peripheral_in_an_oscillator_that_follows_the_chip_counts_the_chips_edges() {
    let own = OscillatorSource::Own { hz: HZ, first: ns(24_100) };
    let plan = vec![
        (8, Act::Switch(OscillatorSource::Chip)),
        (13, Act::Chip(500_000)),
        (18, Act::Switch(own)),
    ];
    let (mut chip, pins) = chip_planned(&[], u64::MAX, true, plan);
    let _ = chip.run_until(ns(30_000));
    // Edges 3, 6, 9 and 12 of the oscillator are the chip's 11, 14 and 17
    // from the second on.
    let expected = [
        (ns(0), Level::Low),
        (ns(7_500), Level::High),
        (ns(11_000), Level::Low),
        (ns(15_000), Level::High),
        (ns(21_000), Level::Low),
        (ns(26_600), Level::High),
    ];
    assert_eq!(changes(&chip, pins.output), expected);
}

/// A peripheral on the chip's clock waits for the chip's edges, also when the
/// clock changes beside an oscillator: sped up to 2 MHz at its cycle 8, the
/// chip has its edge 20 at 14 µs. The keeper stops the oscillator then, after
/// its edge 5 at 12.5 µs, before the toggler's edge 6 at 15 µs.
#[test]
fn a_wait_for_the_chips_edge_follows_a_change_of_its_clock() {
    let plan = vec![(8, Act::Chip(2_000_000)), (20, Act::Stop)];
    let (mut chip, pins) = chip_planned(&[], u64::MAX, true, plan);
    let _ = chip.run_until(ns(25_000));
    assert_eq!(changes(&chip, pins.output), [(ns(0), Level::Low), (ns(7_500), Level::High)]);
}

/// The toggler, polled at its cycle 3, requests its interrupt from its cycle
/// 4 on. Switched at the chip's cycle 8, its edge 4 is the chip's 9, not 10.
#[test]
fn an_interrupt_request_comes_at_the_edge_of_the_new_source() {
    let plan = vec![(8, Act::Switch(OscillatorSource::Chip))];
    let (mut chip, _) = chip_planned(&[Op::Spin(1)], 4, true, plan);
    let _ = chip.run_until(ns(20_000));
    assert_eq!(chip.cpu.done, [(9, Done::Spun(1))]);
}

/// A register read sees the cycle that the oscillator has counted on the
/// chip's edges: 3 at 8 µs, and 7 at 12 µs.
#[test]
fn a_register_read_sees_the_edges_counted_from_the_chips_clock() {
    let plan = vec![(8, Act::Switch(OscillatorSource::Chip))];
    let (mut chip, _) = chip_planned(&[Op::Run(12), Op::Read(TOGGLER)], u64::MAX, true, plan);
    let _ = chip.run_until(ns(20_000));
    assert_eq!(chip.cpu.done, [(12, Done::Read(7))]);
}

/// The next edge is the current one at an edge of the oscillator, as at 45
/// µs, its 18, and else the one after its last, as at 42 µs. While the
/// oscillator is stopped, it is the one that it starts again with.
#[test]
fn the_next_edge_is_the_first_at_or_after_the_time() {
    let ops = [Op::Run(42), Op::Read(NEXT_EDGE), Op::Run(2), Op::Read(NEXT_EDGE)];
    let (mut running, _) = chip(&ops, u64::MAX);
    let _ = running.run_until(ns(60_000));
    assert_eq!(running.cpu.done, [(42, Done::Read(17)), (45, Done::Read(18))]);

    let plan = vec![(10, Act::Start(ns(10_300))), (20, Act::Stop)];
    let ops = [Op::Run(25), Op::Read(NEXT_EDGE)];
    let (mut stopped, _) = chip_planned(&ops, u64::MAX, false, plan);
    let _ = stopped.run_until(ns(40_000));
    assert_eq!(stopped.cpu.done, [(25, Done::Read(5))]);
}

/// An oscillator that follows the chip's clock from its start has the
/// toggler toggle at the chip's edges 3, 6 and 9. Switched to 400 kHz at the
/// chip's cycle 10, with its edge 11 at 10.5 µs, it has its edge 12 at 13
/// µs. A reset at 20 µs starts the toggler again, as at power-on, and has the
/// oscillator follow the chip's clock from the chip's next edge.
#[test]
fn an_oscillator_can_follow_the_chips_clock_from_its_start() {
    let own = OscillatorSource::Own { hz: HZ, first: ns(10_500) };
    let plan = vec![(10, Act::Switch(own))];
    let add = |chip: &mut Chip| chip.oscillator_add_following();
    let (mut chip, pins) = chip_with(&[Op::Sleep(1_000)], u64::MAX, add, plan);
    let _ = chip.run_until(ns(20_000));
    chip.reset(Reset::External).expect("the chip resets");
    let _ = chip.run_until(ns(28_000));
    let expected = [
        (ns(0), Level::Low),
        (ns(3_000), Level::High),
        (ns(6_000), Level::Low),
        (ns(9_000), Level::High),
        (ns(13_000), Level::Low),
        (ns(23_000), Level::High),
        (ns(26_000), Level::Low),
    ];
    assert_eq!(changes(&chip, pins.output), expected);
}
