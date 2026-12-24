//! How a chip resets: the core and every peripheral, at the cycle the core
//! has reached, whether the reset comes from outside, from a peripheral that
//! holds the chip in reset, or from the core.

#[path = "support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;

use std::collections::BTreeMap;

use microsim_core::FindingKind;
use microsim_core::chip::{SharedState, SpeedGrade, Standalone, Supply, SupplyPin};
use microsim_core::fault::PeripheralFault;
use microsim_core::param::Limits;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{
    AddressMap, BusCx, MemoryMapped, Peripheral, Peripherals, Reset, Size,
};
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Builder, Stop, Time};
use microsim_core::units::{Frequency, Voltage};
use toy::{Config, Done, Op, RESET_REQUEST, Toy};

/// Where the counter is on the bus.
const CNT: u32 = 0x4000_0000;
/// Counts its reads: each reads one more than the last.
const COUNT: u32 = CNT;
/// Reads as the cycle of the last reset, or [`NO_RESET`].
const LAST: u32 = CNT + 0x4;
/// A read of it sets the clock to [`FAST_HZ`] from the next cycle.
const FAST: u32 = CNT + 0x8;
/// Counts its reads, in the state that the peripherals share.
const SHARED: u32 = CNT + 0xC;

const NO_RESET: u32 = u32::MAX;
const HZ: u64 = 1_000_000;
const FAST_HZ: u64 = 2_000_000;

/// A peripheral whose reads count, and tell what a reset puts back. It does
/// nothing over time, so a reset leaves it nothing to be polled for.
#[derive(Clone, Default)]
struct Counter {
    reads: u32,
}

impl MemoryMapped for Counter {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr {
            COUNT => {
                self.reads += 1;
                Ok(self.reads)
            }
            LAST => Ok(cx.last_reset().map_or(NO_RESET, |(_, cycle)| cycle as u32)),
            FAST => {
                cx.set_frequency(cx.cycle + 1, FAST_HZ);
                Ok(0)
            }
            SHARED => {
                let shared = cx.shared_mut::<u32>();
                *shared += 1;
                Ok(*shared)
            }
            _ => Err(PeripheralFault::NoModel { register: None, offset: addr - CNT }),
        }
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr - CNT })
    }
}

impl Peripheral for Counter {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.reads = 0;
        Ok(())
    }
}

/// A reset pin: it holds the chip in reset while NRST is low, and lets it
/// go when NRST goes high.
#[derive(Clone)]
struct Rst {
    nrst: NetId,
    /// Where the core starts when the pin lets the chip go, if not from its
    /// reset vector.
    start_from: Option<u32>,
    /// Whether it takes the core's reset requests, holding the chip in
    /// reset until the next poll.
    takes_requests: bool,
    /// Whether NRST low while the pin holds the chip is a power-on reset,
    /// which resets it again.
    outranks: bool,
    /// Whether NRST low puts the chip in standby, which NRST high ends with
    /// a reset of its own, as a wakeup pin does.
    standby: bool,
}

impl MemoryMapped for Rst {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr })
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr })
    }
}

impl Registers for Rst {
    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        if self.takes_requests {
            cx.hold_in_reset(Reset::Software);
        }
        self.takes_requests
    }
}

async fn pin(cx: Cx<Rst>) {
    let (nrst, start_from, outranks, standby) =
        cx.regs(|rst| (rst.nrst, rst.start_from, rst.outranks, rst.standby));
    // A reset that the core asked for is over at once.
    if cx.last_reset().is_some_and(|(cause, _)| cause == Reset::Software) {
        cx.access(|_, bus| bus.release_reset());
    }
    loop {
        match cx.level(nrst) {
            Level::Low => cx.access(|_, bus| match bus.last_reset() {
                _ if standby => bus.hold_in_reset(Reset::Standby),
                Some((Reset::External, _)) if outranks => bus.hold_in_reset_again(Reset::PowerOn),
                _ => bus.hold_in_reset(Reset::External),
            }),
            Level::High => cx.access(|_, bus| match (bus.last_reset(), start_from) {
                (Some((Reset::Standby, _)), _) if standby => bus.hold_in_reset(Reset::External),
                (_, Some(address)) => bus.release_reset_from(address),
                (_, None) => bus.release_reset(),
            }),
            _ => {}
        }
        cx.changed(nrst).await;
    }
}

/// A chip at 1 MHz, so that cycle n starts at n µs, running `ops`, with a
/// counter.
fn chip(ops: &[Op]) -> Standalone<Toy> {
    build(ops, Vec::new(), None)
}

/// A chip with a counter and a reset pin on NRST.
fn chip_with_pin(ops: &[Op], rst: impl FnOnce(NetId) -> Rst + 'static) -> Standalone<Toy> {
    build(ops, Vec::new(), Some(Box::new(rst)))
}

type MakeRst = Box<dyn FnOnce(NetId) -> Rst>;

fn build(ops: &[Op], supplies: Vec<SupplyPin>, rst: Option<MakeRst>) -> Standalone<Toy> {
    let peripherals = Box::new(move |b: &mut Builder| {
        let nrst = b.add_net("NRST");
        let mut peripherals = Peripherals::new();
        let counter = peripherals.push("CNT", Counter::default());
        if let Some(rst) = rst {
            peripherals.push("RST", Async::new(rst(nrst), pin));
        }
        let mut map = AddressMap::new();
        map.claim(CNT, CNT + 0xff, counter);
        (peripherals, map)
    });
    let shared = SharedState::new(0u32);
    let config = Config {
        rate: HZ.into(),
        ops: ops.to_vec(),
        peripherals,
        shared,
        pins: BTreeMap::new(),
        supplies,
        setup: toy::as_built(),
    };
    Standalone::new(config).expect("the chip builds")
}

/// A reset pin that lets the chip go from its reset vector.
fn plain(nrst: NetId) -> Rst {
    Rst { nrst, start_from: None, takes_requests: false, outranks: false, standby: false }
}

/// Drive NRST from the bench, at each time to each level.
fn drive_nrst(chip: &mut Standalone<Toy>, drives: &[(u64, Drive)]) {
    let nrst = chip.nets().find("NRST").expect("the chip has NRST");
    let bench = chip.sim.add_component("bench", None);
    chip.sim.set_rails(bench, chip.rails);
    let driver = chip.sim.build(bench).add_driver(nrst, Electrical::PLACEHOLDER);
    for &(us, drive) in drives {
        chip.schedule_drive(driver, drive, Time::from_us(us));
    }
}

/// Run until the core has done everything and sleeps for good.
fn run_out(chip: &mut Standalone<Toy>) {
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
}

/// Supply pins of which VCC allows half of [`HZ`] from 2 V and [`FAST_HZ`]
/// from 3 V. That is [`HZ`] from 2.334 V.
fn graded() -> Vec<SupplyPin> {
    let volts = Voltage::from_volts;
    let points = [(volts(2), HZ / 2), (volts(3), FAST_HZ)];
    let points = points.map(|(volts, hz)| (volts, Frequency::from_hz(hz)));
    let range = Limits { minimum: Some(volts(2)), typical: None, maximum: None };
    let pin = |pin: &str, name: &str, kind| SupplyPin {
        pin: pin.into(),
        name: name.into(),
        kind,
        range: None,
        speed: None,
        from: None,
    };
    let speed = Some(SpeedGrade::new(points.to_vec()).unwrap());
    let vcc = SupplyPin { range: Some(range), speed, ..pin("1", "VCC", Supply::Positive) };
    vec![vcc, pin("2", "GND", Supply::Ground)]
}

/// When a clock was found too fast for the supply, in microseconds.
fn too_fast(chip: &Standalone<Toy>) -> Vec<u64> {
    let findings = chip.sim.findings().iter();
    let findings = findings.inspect(|finding| assert_eq!(finding.kind, FindingKind::SpeedGrade));
    findings.map(|finding| finding.time.as_ps() / 1_000_000).collect()
}

/// Firmware may start on a slow clock at a low voltage, and set a faster one
/// that needs more. A reset puts the slow one back.
#[test]
fn a_clock_that_becomes_too_fast_for_the_supply_is_a_finding() {
    let ops = [Op::Run(5), Op::Read(FAST), Op::Run(100)];
    let mut chip = build(&ops, graded(), None);
    chip.set_volts(2.5);
    chip.sim.allow(FindingKind::SpeedGrade);
    run_out(&mut chip);
    assert_eq!(too_fast(&chip), [5]);
    chip.reset(Reset::External).unwrap();
    let again = chip.now().as_ps() / 1_000_000 + 5;
    run_out(&mut chip);
    assert_eq!(too_fast(&chip), [5, again]);

    let mut chip = build(&ops, graded(), None);
    chip.set_volts(3.0);
    run_out(&mut chip);
    assert!(too_fast(&chip).is_empty(), "3 V is enough");
}

/// A supervisor may hold a chip in reset while its supply is too low.
#[test]
fn a_chip_held_in_reset_has_no_clock_that_is_too_fast() {
    let ops = [Op::Run(1); 100];
    let mut chip = build(&ops, graded(), Some(Box::new(plain)));
    chip.set_volts(3.0);
    chip.sim.allow(FindingKind::SpeedGrade);
    drive_nrst(&mut chip, &[(1, Drive::Low), (10, Drive::High)]);
    chip.advance_to(Time::from_us(5)).unwrap();
    chip.set_volts(2.0);
    run_out(&mut chip);
    assert_eq!(too_fast(&chip), [10]);
}

/// The core starts again and every peripheral is reset, at the cycle the
/// core has reached: the chip's cycles keep counting.
#[test]
fn a_reset_starts_the_core_again_and_resets_every_peripheral() {
    let mut chip = chip(&[Op::Read(COUNT), Op::Read(COUNT), Op::Read(LAST)]);
    run_out(&mut chip);
    chip.reset(Reset::External).unwrap();
    run_out(&mut chip);
    assert_eq!(
        chip.cpu.done,
        [
            (0, Done::Read(1)),
            (1, Done::Read(2)),
            (2, Done::Read(NO_RESET)),
            (3, Done::Read(1)),
            (4, Done::Read(2)),
            (5, Done::Read(3)),
        ]
    );
}

/// The clock goes back to its frequency at power-on, and what the
/// peripherals share to what it was then.
#[test]
fn a_reset_puts_the_clock_and_the_shared_state_back() {
    let mut chip = chip(&[Op::Read(FAST), Op::Read(SHARED), Op::Read(SHARED)]);
    run_out(&mut chip);
    assert_eq!(chip.chip.clock().hz(), FAST_HZ);
    chip.reset(Reset::External).unwrap();
    assert_eq!(chip.chip.clock().hz(), HZ);
    run_out(&mut chip);
    let shared: Vec<_> = chip.cpu.done.iter().map(|&(_, done)| done).skip(1).collect();
    let read = |value| Done::Read(value);
    assert_eq!(shared, [read(1), read(2), read(0), read(1), read(2)]);
}

/// The read asks for the clock to change from the next cycle, and the reset
/// comes before that.
#[test]
fn a_reset_drops_a_change_of_the_clock_that_has_yet_to_come() {
    let mut chip = chip(&[Op::Run(100)]);
    chip.read(FAST, Size::Word).unwrap();
    chip.reset(Reset::External).unwrap();
    let clock = chip.chip.clock();
    assert_eq!(clock.hz(), HZ);
    assert_eq!(clock.time_of_edge(2) - clock.time_of_edge(1), Time::from_us(1));
    run_out(&mut chip);
}

/// While a peripheral holds the chip in reset, its core does not run. Let
/// go, it starts again from the beginning. A release of a chip that is not
/// held changes nothing, and so does a hold of one that is: the reset
/// starts the pin's function again, which holds the chip again.
#[test]
fn a_chip_held_in_reset_does_not_run_until_let_go() {
    let mut chip = chip_with_pin(&[Op::Read(COUNT), Op::Read(LAST)], plain);
    drive_nrst(&mut chip, &[(1, Drive::High), (3, Drive::Low), (10, Drive::High)]);

    assert_eq!(chip.advance_to(Time::from_us(2)), Ok(Stop::Deadline));
    assert_eq!(chip.chip.running_since(), Some(0), "not held: the release changes nothing");
    assert_eq!(chip.advance_to(Time::from_us(8)), Ok(Stop::Deadline));
    assert!(chip.chip.held_in_reset());
    assert_eq!(chip.chip.running_since(), None);
    run_out(&mut chip);
    assert!(!chip.chip.held_in_reset());
    assert_eq!(chip.chip.running_since(), Some(10));
    assert_eq!(
        chip.cpu.done,
        [(0, Done::Read(1)), (1, Done::Read(NO_RESET)), (10, Done::Read(1)), (11, Done::Read(3))]
    );
}

/// A reset that outranks the one that holds the chip resets it again: NRST
/// low holds the chip in reset, which starts the pin's function again, which
/// then finds the pin low and makes it a power-on reset.
#[test]
fn a_reset_that_outranks_the_one_that_holds_the_chip_resets_it_again() {
    let rst = |nrst| Rst { outranks: true, ..plain(nrst) };
    let mut chip = chip_with_pin(&[Op::Read(COUNT), Op::Read(LAST)], rst);
    drive_nrst(&mut chip, &[(1, Drive::High), (3, Drive::Low), (10, Drive::High)]);
    assert_eq!(chip.advance_to(Time::from_us(8)), Ok(Stop::Deadline));
    assert!(chip.chip.held_in_reset());
    assert_eq!(chip.chip.last_reset(), Some((Reset::PowerOn, 3)));
    run_out(&mut chip);
    assert_eq!(chip.chip.running_since(), Some(10));
}

/// A chip held in standby is reset again by another cause, though it is held
/// already. Held in standby again, it is not: NRST low puts the chip in
/// standby, which starts the pin's function again, which finds the pin low.
#[test]
fn a_chip_held_in_standby_is_reset_again_by_another_cause() {
    let rst = |nrst| Rst { standby: true, ..plain(nrst) };
    let mut chip = chip_with_pin(&[Op::Read(COUNT), Op::Read(LAST)], rst);
    drive_nrst(&mut chip, &[(1, Drive::High), (3, Drive::Low), (10, Drive::High)]);
    assert_eq!(chip.advance_to(Time::from_us(8)), Ok(Stop::Deadline));
    assert!(chip.chip.held_in_reset());
    assert_eq!(chip.chip.last_reset(), Some((Reset::Standby, 3)));
    run_out(&mut chip);
    assert_eq!(chip.chip.last_reset(), Some((Reset::External, 10)));
    assert_eq!(chip.chip.running_since(), Some(10));
    assert_eq!(
        chip.cpu.done,
        [(0, Done::Read(1)), (1, Done::Read(NO_RESET)), (10, Done::Read(1)), (11, Done::Read(10))]
    );
}

/// A peripheral can let the chip go with its core starting from an address
/// of its own. Letting go of a chip that is not held does not start it
/// anew.
#[test]
fn a_chip_let_go_from_an_address_starts_its_core_there() {
    let rst = |nrst| Rst { start_from: Some(0x7E00), ..plain(nrst) };
    let mut chip = chip_with_pin(&[Op::Read(COUNT)], rst);
    drive_nrst(&mut chip, &[(1, Drive::High), (3, Drive::Low), (10, Drive::High)]);
    run_out(&mut chip);
    assert_eq!(
        chip.cpu.done,
        [(0, Done::Read(1)), (10, Done::Started(0x7E00)), (10, Done::Read(1))]
    );
}

/// A reset the core asks for is made by the peripheral that takes the
/// request: the core starts again at once.
#[test]
fn a_reset_the_core_asks_for_is_made_by_the_peripheral_that_takes_it() {
    let ops = [Op::Read(COUNT), Op::RequestReset, Op::Read(COUNT), Op::Read(LAST)];
    let mut chip = chip_with_pin(&ops, |nrst| Rst { takes_requests: true, ..plain(nrst) });
    run_out(&mut chip);
    assert_eq!(
        chip.cpu.done,
        [(0, Done::Read(1)), (1, Done::Read(1)), (2, Done::Read(2)), (3, Done::Read(1))]
    );
}

#[test]
fn a_reset_the_core_asks_for_that_no_peripheral_takes_is_a_fault() {
    let mut chip = chip_with_pin(&[Op::RequestReset], plain);
    let fault = chip.run_until(Time::from_ms(1)).expect_err("nobody takes the request");
    assert_eq!(fault.to_string(), format!("U1 (toy): {RESET_REQUEST} is not modelled yet"));
}

/// Loading firmware starts the core again, and leaves the peripherals as
/// they are.
#[test]
fn loading_firmware_starts_the_core_again() {
    let mut chip = chip(&[Op::Read(COUNT)]);
    run_out(&mut chip);
    chip.load(&[]).unwrap();
    chip.step().unwrap();
    assert_eq!(chip.cpu.done, [(0, Done::Read(1)), (1, Done::Read(2))]);
}
