//! A chip whose clock, or an oscillator of it, comes from its board: it looks
//! for it as it starts, and does not run without one. A clock on one of its
//! pins may come later.

#[path = "support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;

use std::collections::BTreeMap;

use microsim_core::chip::oscillator::{Pins, crystal_circuit, external_clock};
use microsim_core::chip::{
    BoardClock, Chip, DomainId, Io, Machine, SharedState, Standalone, StartCx,
};
use microsim_core::fault::{ComponentFault, PeripheralFault};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{
    AddressMap, BusCx, MemoryMapped, PeripheralId, Peripherals, Reset, Size,
};
use microsim_core::sim::net::{
    Crystal, Drive, DriverId, Electrical, Element, NetId, Square, Threshold, Thresholds,
};
use microsim_core::sim::{Builder, Sim, Stop, Time};
use microsim_core::units::Frequency;
use microsim_core::{Finding, FindingKind};
use toy::{Config, Done, Op, Toy};

/// Where [`Tuned`] is on the bus. A read reads its `hz`.
const TUNED: u32 = 0x4000_0000;
/// A read doubles the chip's clock from the next cycle.
const DOUBLE: u32 = 0x4000_0004;

/// A peripheral that has to know the frequency of the clock.
#[derive(Clone, Default)]
struct Tuned {
    hz: u64,
    /// The frequency as its function saw it when it last started, and when.
    seen: Option<(u64, Time)>,
    /// When its eighth cycle after that came.
    eighth: Option<Time>,
}

impl MemoryMapped for Tuned {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if addr == DOUBLE {
            cx.set_frequency(cx.cycle + 1, 2 * self.hz);
        }
        Ok(self.hz as u32)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("no test writes it")
    }
}

impl Registers for Tuned {}

async fn see(cx: Cx<Tuned>) {
    let time = || cx.nets(|_, clock| clock.time_of_edge(cx.now()));
    cx.regs(|tuned| tuned.seen = Some((tuned.hz, time())));
    cx.clocks(8).await;
    cx.regs(|tuned| tuned.eighth = Some(time()));
}

/// The frequency of the crystal between XTAL1 and XTAL2, which `tuned` has to
/// know. A crystal of 1 MHz is a finding.
fn find(cx: &mut StartCx, tuned: PeripheralId, pins: Pins) -> Result<BoardClock, ComponentFault> {
    let faulted = |fault| ComponentFault::Peripheral { peripheral: "CLOCK".into(), fault };
    let circuit = crystal_circuit(cx.nets, pins).map_err(|why| faulted(why.into()))?;
    let Some(circuit) = circuit else {
        return Err(faulted(PeripheralFault::Undefined { what: "no crystal" }));
    };
    let hz = circuit.crystal.frequency.as_hz();
    cx.io.peripherals.typed_mut::<Async<Tuned>>(tuned).rebuild(|regs| regs.hz = hz);
    if hz == 1_000_000 {
        cx.report(Finding::load_capacitor(pins.input, cx.time, "XTAL"));
    }
    Ok(BoardClock { hz, phase: None })
}

/// Where a chip has the crystal of its board.
#[derive(Clone, Copy)]
enum Crystals {
    /// On its own clock, with its peripheral in a clock domain.
    Chip,
    /// On an oscillator that its peripheral is in. Its own clock is 1 MHz.
    Oscillator,
}

/// A chip with the crystal between the nets `xtal`, running `ops`.
fn config(on: Crystals, xtal: [NetId; 2], ground: NetId, ops: &[Op]) -> Config {
    let peripherals = Box::new(|_: &mut Builder| {
        let mut peripherals = Peripherals::new();
        let tuned = peripherals.push("TUNED", Async::new(Tuned::default(), see));
        let mut map = AddressMap::new();
        map.claim(TUNED, DOUBLE + 3, tuned);
        (peripherals, map)
    });
    let setup = Box::new(move |chip: &mut Chip| {
        let tuned = chip.io.peripherals.find("TUNED").unwrap();
        let pins = Pins { input: xtal[0], output: xtal[1], ground };
        let find = move |cx: &mut StartCx| find(cx, tuned, pins);
        let domain = match on {
            Crystals::Chip => {
                let none = Io::new(Peripherals::new(), AddressMap::new());
                let io = std::mem::replace(&mut chip.io, none);
                *chip = Chip::clocked_by_board(io, find);
                chip.add_domain(DomainId::CHIP, true)
            }
            Crystals::Oscillator => chip.add_board_oscillator(find),
        };
        chip.place(tuned, domain);
    });
    Config {
        rate: 1_000_000.into(),
        ops: ops.to_vec(),
        peripherals,
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup,
    }
}

/// A chip on a board that has nets for its crystal, and none yet.
fn chip(ops: &[Op]) -> (Standalone<Toy>, [NetId; 2]) {
    chip_with(Crystals::Chip, ops)
}

fn chip_with(on: Crystals, ops: &[Op]) -> (Standalone<Toy>, [NetId; 2]) {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let xtal = ["XTAL1", "XTAL2"].map(|name| sim.add_net(name));
    let config = config(on, xtal, rails.gnd, ops);
    let id = Machine::builder("U1", config).rails(rails).build(&mut sim).unwrap();
    (Standalone { sim, id, rails }, xtal)
}

fn place(sim: &mut Sim, ends: [NetId; 2], mhz: u64) {
    let crystal = Crystal::new(Frequency::from_mhz(mhz));
    sim.build_component("Y1", None).add_element(Element::Crystal { ends, crystal });
}

/// Look at the chip's peripheral.
fn tuned<T>(chip: &Standalone<Toy>, read: impl FnOnce(&Tuned) -> T) -> T {
    let peripherals = &chip.chip.io.peripherals;
    peripherals.typed::<Async<Tuned>>(peripherals.find("TUNED").unwrap()).regs(read)
}

/// What [`Tuned`] saw as it started.
fn seen(chip: &Standalone<Toy>) -> Option<(u64, Time)> {
    tuned(chip, |tuned| tuned.seen)
}

/// The fault of a chip on a board without a crystal.
const NO_CRYSTAL: &str = "U1 (toy): CLOCK: no crystal, which the datasheet leaves undefined";

#[test]
fn the_crystal_may_be_placed_after_the_chip() {
    let (mut chip, xtal) = chip(&[Op::Run(8)]);
    place(&mut chip.sim, xtal, 4);
    assert_eq!(chip.run(100), Ok(Stop::Halted));
    assert_eq!(chip.now(), Time::from_us(2));
    assert_eq!(chip.chip.clock().hz(), 4_000_000);
}

/// A clock domain of the chip runs with the clock that was found.
#[test]
fn the_domains_of_the_chip_run_with_the_clock_it_found() {
    let (mut chip, xtal) = chip(&[Op::Run(100)]);
    place(&mut chip.sim, xtal, 4);
    assert_eq!(chip.start(), Ok(()));
    assert_eq!(chip.time_of_cycle(8), Time::from_us(2));
    assert_eq!(chip.run(1000), Ok(Stop::Halted));
    assert_eq!(tuned(&chip, |tuned| tuned.eighth), Some(Time::from_us(2)));
}

/// The peripherals hear of the frequency before they have run.
#[test]
fn a_peripheral_is_told_the_frequency_before_it_runs() {
    let (mut chip, xtal) = chip(&[Op::Read(TUNED)]);
    place(&mut chip.sim, xtal, 4);
    assert_eq!(chip.run(100), Ok(Stop::Halted));
    assert_eq!(seen(&chip), Some((4_000_000, Time::ZERO)));
    assert_eq!(chip.cpu.done, [(0, Done::Read(4_000_000))]);
}

#[test]
fn a_reset_returns_to_the_clock_the_chip_found() {
    let (mut chip, xtal) = chip(&[Op::Read(DOUBLE)]);
    place(&mut chip.sim, xtal, 4);
    assert_eq!(chip.run(100), Ok(Stop::Halted));
    assert_eq!(chip.chip.clock().hz(), 8_000_000);
    assert_eq!(chip.reset(Reset::External), Ok(()));
    assert_eq!(chip.chip.clock().hz(), 4_000_000);
    assert_eq!(seen(&chip).map(|(hz, _)| hz), Some(4_000_000));
}

/// Every run stops with the fault, and nothing on the chip runs, until the
/// board has a clock.
#[test]
fn a_chip_does_not_run_on_a_board_without_a_clock() {
    let (mut chip, _) = chip(&[Op::Run(8)]);
    for _ in 0..2 {
        assert_eq!(chip.run(100).unwrap_err().to_string(), NO_CRYSTAL);
        assert_eq!(chip.run_until(Time::from_us(1)).unwrap_err().to_string(), NO_CRYSTAL);
        assert_eq!(chip.step().unwrap_err().to_string(), NO_CRYSTAL);
        assert_eq!(chip.start().unwrap_err().to_string(), NO_CRYSTAL);
    }
    assert_eq!((chip.cycles(), chip.now(), seen(&chip)), (0, Time::ZERO, None));
}

/// Neither a debugger nor a reset gets past a chip that does not start.
#[test]
fn a_chip_without_a_clock_can_neither_be_read_nor_reset() {
    let (mut chip, _) = chip(&[]);
    assert_eq!(chip.read(TUNED, Size::Word).unwrap_err().to_string(), NO_CRYSTAL);
    assert_eq!(chip.reset(Reset::External).unwrap_err().to_string(), NO_CRYSTAL);
}

#[test]
#[should_panic(expected = "the chip finds its clock on the board as it starts")]
fn a_chip_that_has_not_started_has_no_clock_to_ask_for() {
    let (chip, _) = chip(&[]);
    chip.time_of_cycle(1);
}

/// Edge 0 of the clock is at the time the chip is added, also where its
/// frequency is found later.
#[test]
fn a_chip_added_later_starts_its_clock_then() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let xtal = ["XTAL1", "XTAL2"].map(|name| sim.add_net(name));
    sim.advance_to(Time::from_us(3)).unwrap();
    let config = config(Crystals::Chip, xtal, rails.gnd, &[Op::Run(8)]);
    let id = Machine::<Toy>::builder("U1", config).rails(rails).build(&mut sim).unwrap();
    place(&mut sim, xtal, 4);
    let mut chip = Standalone { sim, id, rails };
    assert_eq!(chip.now(), Time::from_us(3));
    assert_eq!(chip.run(100), Ok(Stop::Halted));
    assert_eq!((chip.now(), seen(&chip)), (Time::from_us(5), Some((4_000_000, Time::from_us(3)))));
}

/// A finding over the board stops the run as any does, once, and the chip runs
/// if it is allowed.
#[test]
fn what_finds_the_clock_may_report_a_finding() {
    for on in [Crystals::Chip, Crystals::Oscillator] {
        let (mut stopped, xtal) = chip_with(on, &[Op::Run(8)]);
        place(&mut stopped.sim, xtal, 1);
        let fault = stopped.run(100).unwrap_err().to_string();
        let what = "U1 (toy): XTAL started without a load capacitor on XTAL1 at 0 s";
        assert!(fault.starts_with(what), "{fault}");

        let (mut allowed, xtal) = chip_with(on, &[Op::Run(8)]);
        place(&mut allowed.sim, xtal, 1);
        allowed.sim.allow(FindingKind::LoadCapacitor);
        assert_eq!(allowed.run(100), Ok(Stop::Halted));
        assert_eq!(allowed.sim.findings().len(), 1);
    }
}

// ---- an oscillator on the board ----

/// Eight cycles of the 4 MHz crystal are 2 µs, while the chip runs at 1 MHz.
#[test]
fn an_oscillator_runs_at_the_frequency_of_its_crystal() {
    let (mut chip, xtal) = chip_with(Crystals::Oscillator, &[Op::Run(20)]);
    place(&mut chip.sim, xtal, 4);
    assert_eq!(chip.run(100), Ok(Stop::Halted));
    assert_eq!(chip.now(), Time::from_us(20));
    assert_eq!(seen(&chip), Some((4_000_000, Time::ZERO)));
    assert_eq!(tuned(&chip, |tuned| tuned.eighth), Some(Time::from_us(2)));
}

/// The chip's own clock does not come from the board, so it is known before the
/// chip starts.
#[test]
fn a_chip_without_its_oscillators_crystal_knows_its_own_clock_but_does_not_run() {
    let (mut chip, _) = chip_with(Crystals::Oscillator, &[Op::Run(8)]);
    assert_eq!(chip.time_of_cycle(8), Time::from_us(8));
    for _ in 0..2 {
        assert_eq!(chip.run(100).unwrap_err().to_string(), NO_CRYSTAL);
    }
    assert_eq!((chip.cycles(), chip.now(), seen(&chip)), (0, Time::ZERO, None));
}

#[test]
fn a_reset_keeps_the_frequency_that_an_oscillator_found() {
    let (mut chip, xtal) = chip_with(Crystals::Oscillator, &[Op::Run(20)]);
    place(&mut chip.sim, xtal, 4);
    assert_eq!(chip.run(100), Ok(Stop::Halted));
    assert_eq!(chip.reset(Reset::External), Ok(()));
    assert_eq!(seen(&chip), Some((4_000_000, Time::from_us(20))));
}

// ---- a clock that the board drives into a pin ----

/// The fault of a chip without the clock.
const NO_CLOCK: &str = "U1 (toy): CLOCK: no clock, which the datasheet leaves undefined";

/// A chip that runs `ops` from a clock on its pin XTAL1, and what drives that.
fn driven_chip(ops: &[Op]) -> (Standalone<Toy>, DriverId) {
    driven(Crystals::Chip, ops)
}

/// A chip that runs `ops` at 1 MHz, with an oscillator of its own on the clock
/// on XTAL1, which its peripheral is in.
fn oscillator_on_clock(ops: &[Op]) -> (Standalone<Toy>, DriverId) {
    driven(Crystals::Oscillator, ops)
}

fn driven(on: Crystals, ops: &[Op]) -> (Standalone<Toy>, DriverId) {
    driven_from(Time::ZERO, on, ops)
}

/// The same, with the chip added at `time`. If that is later than 0 s, a clock
/// of 4 MHz has been there from then on.
fn driven_from(time: Time, on: Crystals, ops: &[Op]) -> (Standalone<Toy>, DriverId) {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let net = sim.add_net("XTAL1");
    let driver = sim.build_component("X1", None).on(rails).add_driver(net, Electrical::PLACEHOLDER);
    if time > Time::ZERO {
        sim.drive(driver, square(4, Time::ZERO));
        sim.advance_to(time).unwrap();
    }
    let cmos = Thresholds { low: Threshold::of_supply(0.3), high: Threshold::of_supply(0.7) };
    let input = sim.nets_mut().add_input(net, rails, cmos.always().to_vec(), time);
    let find = move |cx: &mut StartCx| {
        let Some(external) = external_clock(cx.nets, input) else {
            match on {
                Crystals::Chip => cx.wait_for_clock(net, "XTAL1"),
                Crystals::Oscillator => cx.wait_an_instant_for_clock(net),
            }
            let fault = PeripheralFault::Undefined { what: "no clock" };
            return Err(ComponentFault::Peripheral { peripheral: "CLOCK".into(), fault });
        };
        let hz = external.clock.hz().unwrap();
        Ok(BoardClock { hz, phase: Some(external.clock.from()) })
    };
    let mut config = config(Crystals::Chip, [net, net], rails.gnd, ops);
    config.setup = Box::new(move |chip| match on {
        Crystals::Chip => {
            let none = Io::new(Peripherals::new(), AddressMap::new());
            let io = std::mem::replace(&mut chip.io, none);
            *chip = Chip::clocked_by_board(io, find);
        }
        Crystals::Oscillator => {
            let tuned = chip.io.peripherals.find("TUNED").unwrap();
            let domain = chip.add_board_oscillator(find);
            chip.place(tuned, domain);
        }
    });
    let id = Machine::builder("U1", config).rails(rails).build(&mut sim).unwrap();
    (Standalone { sim, id, rails }, driver)
}

fn square(mhz: u64, from: Time) -> Drive {
    Drive::Clock(Square::new(Frequency::from_mhz(mhz), from))
}

/// One that starts in the same instant as the chip is in time.
#[test]
fn a_chip_runs_at_the_edges_of_the_clock_on_its_pin() {
    let (mut chip, driver) = driven_chip(&[Op::Run(8)]);
    chip.sim.schedule_drive(driver, square(4, Time::ZERO), Time::ZERO);
    assert_eq!(chip.run_until(Time::from_us(10)), Ok(Stop::Halted));
    assert_eq!((chip.now(), chip.sim.findings().len()), (Time::from_us(2), 0));
}

#[test]
fn a_chip_whose_clock_does_not_come_with_its_power_is_a_finding() {
    let (mut chip, _) = driven_chip(&[Op::Run(8)]);
    let fault = chip.run_until(Time::from_us(10)).unwrap_err().to_string();
    assert!(fault.starts_with("U1 (toy): XTAL1 had no clock on XTAL1 at 1 ps"), "{fault}");
    assert!(!chip.chip.started());
}

/// Edge 0 is the clock's first rising edge once it is there: its period is
/// 250 ns, and it has one 100 ns before.
#[test]
fn a_chip_that_may_wait_starts_with_its_clock() {
    let ns = Time::from_ns;
    let (mut chip, driver) = driven_chip(&[Op::Run(8)]);
    chip.sim.allow(FindingKind::NoClock);
    assert_eq!(chip.advance_to(ns(1_000)), Ok(Stop::Deadline));
    assert!(!chip.chip.started());
    chip.sim.schedule_drive(driver, square(4, ns(1_900)), ns(2_000));
    assert_eq!(chip.run_until(ns(100_000)), Ok(Stop::Halted));
    assert_eq!(chip.time_of_cycle(0), ns(2_150));
    assert_eq!(chip.now(), ns(2_150 + 2_000));
    assert_eq!(chip.sim.findings().len(), 1, "reported once");
}

/// A peripheral that listens for what a net carries.
#[derive(Clone)]
struct Ear {
    net: NetId,
    heard: Vec<Time>,
}

impl MemoryMapped for Ear {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        unreachable!("no test reads it")
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        unreachable!("no test writes it")
    }
}

impl Registers for Ear {}

async fn listen(cx: Cx<Ear>) {
    let net = cx.regs(|ear| ear.net);
    loop {
        cx.wave_changed(net).await;
        let time = cx.nets(|_, clock| clock.time_of_edge(cx.now()));
        cx.regs(|ear| ear.heard.push(time));
    }
}

/// The clock starts after 3 µs and stops after 10 µs, with 112 edges between.
#[test]
fn a_peripheral_that_waits_for_the_wave_sleeps_through_the_edges_of_a_clock() {
    let us = Time::from_us;
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let net = sim.add_net("CLK");
    let driver = sim.build_component("X1", None).on(rails).add_driver(net, Electrical::PLACEHOLDER);
    let mut config = config(Crystals::Chip, [net, net], rails.gnd, &[Op::Run(20)]);
    config.peripherals = Box::new(move |_| {
        let mut peripherals = Peripherals::new();
        peripherals.push("EAR", Async::new(Ear { net, heard: Vec::new() }, listen));
        (peripherals, AddressMap::new())
    });
    config.setup = Box::new(|_| {});
    let id = Machine::<Toy>::builder("U1", config).rails(rails).build(&mut sim).unwrap();
    sim.schedule_drive(driver, square(8, us(3)), us(3));
    sim.schedule_drive(driver, Drive::Low, us(10));
    assert_eq!(sim.run_until(us(30)), Ok(Stop::Halted));
    let chip = Standalone { sim, id, rails };
    let peripherals = &chip.chip.io.peripherals;
    let ear = peripherals.typed::<Async<Ear>>(peripherals.find("EAR").unwrap());
    assert_eq!(ear.regs(|ear| ear.heard.clone()), [us(3), us(10)]);
}

/// Eight cycles of the clock on XTAL1 are 2 µs, while the chip runs at
/// 1 MHz.
#[test]
fn an_oscillator_runs_at_the_edges_of_a_clock_on_its_pin() {
    let (mut chip, driver) = oscillator_on_clock(&[Op::Run(20)]);
    chip.sim.schedule_drive(driver, square(4, Time::ZERO), Time::ZERO);
    assert_eq!(chip.run(100), Ok(Stop::Halted));
    assert_eq!(chip.now(), Time::from_us(20));
    assert_eq!(tuned(&chip, |tuned| tuned.eighth), Some(Time::from_us(2)));
}

/// The chip would run on hardware, so it does not wait, and the fault stands
/// for as long as there is no clock.
#[test]
fn an_oscillator_without_a_clock_on_its_pin_is_a_fault() {
    let (mut chip, driver) = oscillator_on_clock(&[Op::Run(20)]);
    chip.sim.allow(FindingKind::NoClock);
    for _ in 0..2 {
        assert_eq!(chip.run_until(Time::from_us(5)).unwrap_err().to_string(), NO_CLOCK);
        assert_eq!(chip.run(100).unwrap_err().to_string(), NO_CLOCK);
    }
    assert_eq!((chip.cycles(), seen(&chip), chip.sim.findings().len()), (0, None, 0));
    // One that comes later may still start it.
    let now = chip.now();
    chip.sim.drive(driver, square(4, now));
    assert_eq!(chip.run(100), Ok(Stop::Halted));
}

/// A clock that comes after the instant of the chip's power is too late, also
/// one within the chip's first cycle.
#[test]
fn an_oscillator_whose_clock_comes_late_is_a_fault() {
    let (mut chip, driver) = oscillator_on_clock(&[Op::Run(20)]);
    let late = Time::from_ns(100);
    chip.sim.schedule_drive(driver, square(4, late), late);
    assert_eq!(chip.run_until(Time::from_us(5)).unwrap_err().to_string(), NO_CLOCK);
    assert_eq!(chip.now(), Time::from_ps(1));
}

/// A clock of 4 MHz from 0 s on has its first edge after 3.1 µs at 3.25 µs.
#[test]
fn an_oscillator_added_later_starts_with_the_next_edge_of_a_clock() {
    let ns = Time::from_ns;
    let (mut chip, _) = driven_from(ns(3_100), Crystals::Oscillator, &[Op::Run(20)]);
    assert_eq!(chip.run(100), Ok(Stop::Halted));
    assert_eq!(chip.now(), ns(23_100));
    assert_eq!(tuned(&chip, |tuned| tuned.eighth), Some(ns(3_250 + 2_000)));
}

/// Turn the supply of `chip` off from 10 µs to 30 µs, with `drive` on XTAL1 as
/// it returns.
fn supply_returns(chip: &mut Standalone<Toy>, driver: DriverId, drive: Drive) {
    let source = chip.sim.nets().source_between(chip.rails.vcc, chip.rails.gnd).unwrap();
    chip.sim.allow(FindingKind::Unpowered);
    chip.sim.schedule_drive(driver, square(4, Time::ZERO), Time::ZERO);
    chip.advance_to(Time::from_us(10)).unwrap();
    chip.sim.set_source(source, 0.0);
    chip.advance_to(Time::from_us(20)).unwrap();
    chip.sim.drive(driver, drive);
    chip.advance_to(Time::from_us(30)).unwrap();
    chip.sim.set_source(source, 5.0);
}

/// Its peripheral counts on from the last edge before, so its eighth edge of
/// 2 MHz is the one 3.5 µs after that at 30.1 µs.
#[test]
fn an_oscillator_runs_from_another_clock_when_the_supply_returns() {
    let (mut chip, driver) = oscillator_on_clock(&[Op::Run(1); 50]);
    supply_returns(&mut chip, driver, square(2, Time::from_ns(100)));
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    assert_eq!(tuned(&chip, |tuned| tuned.eighth), Some(Time::from_ns(33_600)));
}

#[test]
fn an_oscillator_without_its_clock_when_the_supply_returns_is_a_fault() {
    let (mut chip, driver) = oscillator_on_clock(&[Op::Run(1); 50]);
    supply_returns(&mut chip, driver, Drive::Low);
    for _ in 0..2 {
        assert_eq!(chip.run_until(Time::from_ms(1)).unwrap_err().to_string(), NO_CLOCK);
    }
    assert_eq!(chip.now(), Time::from_ps(30_000_001));
}

/// Also one that comes within the chip's first cycle.
#[test]
fn an_oscillator_whose_clock_comes_after_the_supply_returns_is_a_fault() {
    let (mut chip, driver) = oscillator_on_clock(&[Op::Run(1); 50]);
    supply_returns(&mut chip, driver, Drive::Low);
    let late = Time::from_ns(30_100);
    chip.sim.schedule_drive(driver, square(4, late), late);
    assert_eq!(chip.run_until(Time::from_ms(1)).unwrap_err().to_string(), NO_CLOCK);
}

/// The clock is one of 4 MHz from 40.1 µs. The chip counts on from the next
/// edge of the old one, at 40.25 µs, and so runs from the edge at 40.35 µs.
#[test]
fn a_chip_waits_for_the_clock_on_its_pin_when_its_supply_returns() {
    let (mut chip, driver) = driven_chip(&[Op::Run(1); 100]);
    chip.sim.allow(FindingKind::NoClock);
    supply_returns(&mut chip, driver, Drive::Low);
    let from = Time::from_ns(40_100);
    chip.sim.schedule_drive(driver, square(4, from), from);
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    assert_eq!(chip.now(), Time::from_ns(40_350 + 25_000));
}
