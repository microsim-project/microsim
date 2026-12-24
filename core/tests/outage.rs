//! What a chip does while its supply is off and when it returns: nothing, and
//! a start as at power-on.

#[path = "support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;

use std::collections::BTreeMap;

use microsim_core::FindingKind;
use microsim_core::chip::{
    BoardClock, Chip, Io, Machine, SharedState, Standalone, StartCx, Supply, SupplyPin,
};
use microsim_core::fault::{ComponentFault, PeripheralFault};
use microsim_core::finding::ComponentId;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{
    AddressMap, BusCx, MemoryMapped, Peripheral, Peripherals, Reset, Size,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId, Rails, SourceId};
use microsim_core::sim::{Builder, Sim, Stop, Time};
use toy::{Config, Done, Op, Toy};

/// Where the [`Port`] is on the bus. Counts its reads.
const COUNT: u32 = 0x4000_0000;
/// Reads as when the chip got its supply, in microseconds.
const POWERED: u32 = COUNT + 0x4;
/// Reads as 7, but only 5 cycles later.
const SLOW: u32 = COUNT + 0x8;
/// Reads as 1 if the last reset was a power-on reset of a chip that had run.
const POWER_ON: u32 = COUNT + 0xC;

/// A peripheral with a pin, OUT, which is low as the chip is built and which it
/// drives high in its tenth cycle.
#[derive(Clone)]
struct Port {
    reads: u32,
    out: DriverId,
}

impl MemoryMapped for Port {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr {
            COUNT => {
                self.reads += 1;
                Ok(self.reads)
            }
            POWERED => Ok((cx.powered_at().as_ps() / 1_000_000) as u32),
            SLOW => {
                cx.defer()?;
                Ok(0)
            }
            POWER_ON => {
                Ok(cx.last_reset().is_some_and(|(cause, _)| cause == Reset::PowerOn).into())
            }
            _ => Err(PeripheralFault::NoModel { register: None, offset: addr - COUNT }),
        }
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr - COUNT })
    }
}

impl Registers for Port {}

async fn run(cx: Cx<Port>) {
    let out = cx.regs(|port| port.out);
    cx.drive(out, Drive::Low);
    let rise = async {
        cx.clocks(10).await;
        cx.drive(out, Drive::High);
    };
    let answer = async {
        loop {
            let deferred = cx.deferred().await;
            cx.clocks(5).await;
            cx.answer(deferred, Ok(7));
        }
    };
    microsim_core::sim::join(rise, answer).await;
}

/// A peripheral with a pin, LATCH, which is low as the chip is built and which
/// it drives high as it is first polled. A reset leaves it as it is.
struct Latch {
    out: DriverId,
    driven: bool,
}

impl MemoryMapped for Latch {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr })
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::NoModel { register: None, offset: addr })
    }
}

impl Peripheral for Latch {
    fn poll(&mut self, cx: &mut BusCx) {
        if !std::mem::replace(&mut self.driven, true) {
            cx.drive(self.out, Drive::High);
        }
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

fn pin(pin: &str, name: &str, kind: Supply) -> SupplyPin {
    SupplyPin { pin: pin.into(), name: name.into(), kind, range: None, speed: None, from: None }
}

/// A chip at 1 MHz on a supply that starts at some voltage.
struct Board {
    chip: Standalone<Toy>,
    out: NetId,
    latch: NetId,
    source: SourceId,
}

/// A chip that runs `ops` on `volts`, with the other supply `other` on
/// a source of 3 V.
fn board(ops: &[Op], volts: f64, other: Option<Supply>) -> (Board, Option<SourceId>) {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", volts);
    let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
    let aux = other.map(|kind| {
        let net = sim.add_net("VAUX");
        (kind, net, sim.add_source(net, rails.gnd, 3.0))
    });
    let other = aux.map(|(kind, net, _)| (kind, net));
    let board = build(sim, rails, source, ops, other, toy::as_built());
    (board, aux.map(|(_, _, source)| source))
}

/// A chip on `rails` of `sim`, of which `source` holds VCC, that runs `ops`,
/// with the other supply `other` on its net, and set up by `setup`.
fn build(
    mut sim: Sim,
    rails: Rails,
    source: SourceId,
    ops: &[Op],
    other: Option<(Supply, NetId)>,
    setup: toy::Setup,
) -> Board {
    let (out, latch) = (sim.add_net("OUT"), sim.add_net("LATCH"));
    let peripherals = Box::new(move |b: &mut Builder| {
        let now = b.now();
        let [port, latched] = [out, latch].map(|net| {
            let driver = b.add_driver(net, Electrical::PLACEHOLDER);
            b.nets_mut().drive(driver, Drive::Low, now);
            driver
        });
        let mut peripherals = Peripherals::new();
        let port = peripherals.push("PORT", Async::new(Port { reads: 0, out: port }, run));
        peripherals.push("LATCH", Latch { out: latched, driven: false });
        let mut map = AddressMap::new();
        map.claim(COUNT, COUNT + 0xff, port);
        (peripherals, map)
    });
    let mut supplies = vec![pin("1", "VCC", Supply::Positive), pin("2", "GND", Supply::Ground)];
    supplies.extend(other.map(|(kind, _)| pin("3", "VAUX", kind)));
    let config = Config {
        rate: 1_000_000.into(),
        ops: ops.to_vec(),
        peripherals,
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies,
        setup,
    };
    let mut builder = Machine::<Toy>::builder("U1", config).rails(rails);
    if let Some((_, net)) = other {
        builder = builder.supply("3", net);
    }
    let id = builder.build(&mut sim).expect("the chip builds");
    let chip = Standalone { sim, id, rails };
    Board { chip, out, latch, source }
}

/// A component of the bench in `sim` on a supply of its own, of 5 V above
/// `gnd`, with a driver that drives `net` high from the start.
fn bench(sim: &mut Sim, gnd: NetId, net: NetId) -> (ComponentId, DriverId) {
    let five = sim.add_net("5V");
    sim.add_source(five, gnd, 5.0);
    let bench = sim.add_component("bench", None);
    sim.set_rails(bench, Rails { vcc: five, gnd });
    let mut b = sim.build(bench);
    let driver = b.add_driver(net, Electrical::PLACEHOLDER);
    let now = b.now();
    b.nets_mut().drive(driver, Drive::High, now);
    (bench, driver)
}

/// [`board`] at 5 V, where a supply that is off is allowed.
fn allowed(ops: &[Op]) -> Board {
    let (mut board, _) = board(ops, 5.0, None);
    board.chip.sim.allow(FindingKind::Unpowered);
    board
}

impl Board {
    /// Run to `us`, and set the supply to `volts` then.
    fn supply_at(&mut self, us: u64, volts: f64) {
        assert_eq!(self.chip.advance_to(Time::from_us(us)), Ok(Stop::Deadline));
        self.chip.sim.set_source(self.source, volts);
    }

    fn run_out(&mut self) {
        assert_eq!(self.chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    }

    /// The level of OUT at `us`.
    fn out(&self, us: u64) -> Level {
        self.chip.nets().level_at(self.out, Time::from_us(us))
    }

    /// The level of LATCH at `us`.
    fn latch(&self, us: u64) -> Level {
        self.chip.nets().level_at(self.latch, Time::from_us(us))
    }
}

/// `first`, then `cycles` instructions of 1 cycle: a chip sees that its supply
/// is off only between two instructions.
fn then_run(first: &[Op], cycles: usize) -> Vec<Op> {
    [first, &vec![Op::Run(1); cycles]].concat()
}

/// `read` at the cycle `cycle`.
fn read(cycle: u64, read: u32) -> (u64, Done) {
    (cycle, Done::Read(read))
}

#[test]
fn a_chip_whose_supply_goes_off_is_a_finding() {
    let (mut board, _) = board(&[Op::Run(1); 100], 5.0, None);
    board.supply_at(20, 0.0);
    let error = board.chip.advance_to(Time::from_us(30)).unwrap_err().to_string();
    assert!(error.starts_with("U1 (toy): VCC was at 0 V on VCC at 20 µs"), "{error}");
}

/// Going on after the finding is no way around it.
#[test]
fn a_chip_whose_supply_is_off_runs_no_code_and_drives_no_pin() {
    let mut board = allowed(&then_run(&[Op::Run(5), Op::Read(COUNT)], 500));
    board.supply_at(20, 0.0);
    assert_eq!(board.chip.advance_to(Time::from_us(500)), Ok(Stop::Deadline));
    assert_eq!(board.chip.cpu.done, [read(5, 1)]);
    assert!(board.chip.chip.is_off());
    assert!(!board.chip.chip.started());
    let levels = [5, 15, 20, 499].map(|us| board.out(us));
    assert_eq!(levels, [Level::Low, Level::High, Level::Floating, Level::Floating]);
}

/// The core counts its cycles on. What the peripherals time starts anew. A
/// pin that the reset leaves is as the peripheral last drove it.
#[test]
fn a_chip_starts_as_at_power_on_when_its_supply_returns() {
    let ops = [Op::Read(COUNT), Op::Read(POWERED), Op::Read(POWER_ON)];
    let mut board = allowed(&then_run(&ops, 200));
    board.supply_at(20, 0.0);
    board.supply_at(100, 5.0);
    board.run_out();
    let first = [read(0, 1), read(1, 0), read(2, 0)];
    let second = [read(100, 1), read(101, 100), read(102, 1)];
    assert_eq!(board.chip.cpu.done, [first, second].concat());
    assert_eq!(board.chip.now(), Time::from_us(303));
    let levels = [99, 100, 109, 110].map(|us| board.out(us));
    assert_eq!(levels, [Level::Floating, Level::Low, Level::Low, Level::High]);
    let levels = [19, 99, 101].map(|us| board.latch(us));
    assert_eq!(levels, [Level::High, Level::Floating, Level::High]);
}

#[test]
fn a_chip_built_without_its_supply_first_starts_when_it_comes() {
    let (mut board, _) = board(&[Op::Read(COUNT), Op::Read(POWERED)], 0.0, None);
    board.chip.sim.allow(FindingKind::Unpowered);
    board.supply_at(50, 5.0);
    assert_eq!(board.out(49), Level::Floating);
    assert!(board.chip.cpu.done.is_empty());
    board.run_out();
    assert_eq!(board.chip.cpu.done, [read(0, 1), read(1, 50)], "its edge 0 is at 50 µs");
    assert_eq!(board.chip.time_of_cycle(0), Time::from_us(50));
}

#[test]
fn a_chip_can_lose_its_supply_again_and_again() {
    let mut board = allowed(&then_run(&[Op::Read(POWERED)], 200));
    for us in [10, 30, 50] {
        board.supply_at(us, 0.0);
        board.supply_at(us + 10, 5.0);
    }
    board.run_out();
    assert_eq!(board.chip.cpu.done, [read(0, 0), read(20, 20), read(40, 40), read(60, 60)]);
}

/// In the instant in which the supply returns, before the chip starts.
#[test]
fn a_supply_that_only_flickers_does_not_start_the_chip() {
    let mut board = allowed(&then_run(&[Op::Read(COUNT)], 500));
    board.supply_at(10, 0.0);
    board.supply_at(20, 5.0);
    board.chip.sim.set_source(board.source, 0.0);
    assert_eq!(board.chip.advance_to(Time::from_us(100)), Ok(Stop::Deadline));
    assert_eq!(board.chip.cpu.done, [read(0, 1)]);
    assert_eq!(board.out(50), Level::Floating);
}

/// After the chip has seen it, in the instant in which it returns.
#[test]
fn a_supply_that_goes_off_again_as_it_returns_does_not_start_the_chip() {
    let mut sim = Sim::new();
    let (gnd, vcc) = (sim.add_net("GND"), sim.add_net("VCC"));
    let (bench, driver) = bench(&mut sim, gnd, vcc);
    let rails = Rails { vcc, gnd };
    let five = sim.nets().source_between(sim.rails(bench).unwrap().vcc, gnd).unwrap();
    let ops = then_run(&[Op::Read(COUNT)], 500);
    let mut board = build(sim, rails, five, &ops, None, toy::as_built());
    board.chip.sim.allow(FindingKind::Unpowered);
    board.chip.sim.build(bench).spawn(move |cx| async move {
        cx.delay(Time::from_us(10)).await;
        cx.drive(driver, Drive::Low);
        cx.delay(Time::from_us(10)).await;
        cx.drive(driver, Drive::High);
        cx.changed(vcc).await;
        cx.drive(driver, Drive::Low);
    });
    assert_eq!(board.chip.advance_to(Time::from_us(100)), Ok(Stop::Deadline));
    assert_eq!(board.chip.cpu.done, [read(0, 1)]);
    assert!(board.chip.chip.is_off());
    assert_eq!(board.out(50), Level::Floating);
}

/// The chip gets its supply back at 20 us, but no clock until 35 us. Its
/// supply is off again from 30 us to 40 us.
#[test]
fn a_chip_that_loses_its_supply_before_it_starts_again_drives_its_pins_as_it_did() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
    let clk = sim.add_net("CLK");
    let (_, clock) = bench(&mut sim, rails.gnd, clk);
    sim.schedule_drive(clock, Drive::Low, Time::from_us(15));
    sim.schedule_drive(clock, Drive::High, Time::from_us(35));
    let find = move |cx: &mut StartCx| {
        if cx.nets.level(clk) == Level::High {
            return Ok(BoardClock { hz: 1_000_000, phase: None });
        }
        cx.wait_for_clock(clk, "CLK");
        Err(ComponentFault::Unmodelled { what: "a chip without its clock" })
    };
    let setup: toy::Setup = Box::new(move |chip| {
        let none = Io::new(Peripherals::new(), AddressMap::new());
        let io = std::mem::replace(&mut chip.io, none);
        *chip = Chip::clocked_by_board(io, find);
    });
    let mut board = build(sim, rails, source, &then_run(&[], 500), None, setup);
    board.chip.sim.allow(FindingKind::Unpowered);
    board.chip.sim.allow(FindingKind::NoClock);
    for (us, volts) in [(10, 0.0), (20, 5.0), (30, 0.0), (40, 5.0)] {
        board.supply_at(us, volts);
    }
    assert_eq!(board.chip.advance_to(Time::from_us(50)), Ok(Stop::Deadline));
    assert!(board.chip.chip.started());
    let levels = [5, 15, 25, 35, 45].map(|us| board.latch(us));
    let [high, floating, low] = [Level::High, Level::Floating, Level::Low];
    assert_eq!(levels, [high, floating, low, floating, high]);
}

#[test]
fn an_access_that_waits_as_the_supply_goes_off_is_abandoned() {
    let mut board = allowed(&[Op::Run(5), Op::Read(SLOW)]);
    board.supply_at(8, 0.0);
    board.supply_at(100, 5.0);
    board.run_out();
    assert_eq!(board.chip.cpu.done, [read(110, 7)]);
}

/// The core has run ahead to the access when the supply goes off.
#[test]
fn an_access_that_the_core_is_about_to_make_as_the_supply_goes_off_is_not_made() {
    let mut board = allowed(&[Op::Run(100), Op::Read(COUNT)]);
    board.supply_at(20, 0.0);
    board.supply_at(200, 5.0);
    board.run_out();
    assert_eq!(board.chip.cpu.done, [read(300, 1)]);
}

/// The instruction does not go on with an answer that is no longer to come.
#[test]
fn an_access_that_waits_as_the_chip_is_reset_is_abandoned() {
    for ops in [[Op::Run(5), Op::Read(SLOW)], [Op::Run(100), Op::Read(SLOW)]] {
        let mut board = allowed(&ops);
        assert_eq!(board.chip.advance_to(Time::from_us(8)), Ok(Stop::Deadline));
        board.chip.reset(Reset::External).unwrap();
        board.run_out();
        let [(_, answer)] = board.chip.cpu.done[..] else { panic!("one read: {ops:?}") };
        assert_eq!(answer, Done::Read(7));
    }
}

#[test]
fn a_chip_that_sleeps_as_its_supply_goes_off_does_not_wake() {
    let mut board = allowed(&[Op::Sleep(50), Op::Read(COUNT)]);
    board.supply_at(20, 0.0);
    board.supply_at(100, 5.0);
    board.run_out();
    assert_eq!(board.chip.cpu.done, [(150, Done::Woke), read(150, 1)]);
}

#[test]
fn a_chip_whose_supply_is_off_cannot_be_reset() {
    let mut board = allowed(&then_run(&[], 500));
    board.supply_at(20, 0.0);
    board.chip.advance_to(Time::from_us(30)).unwrap();
    let error = board.chip.reset(Reset::External).unwrap_err().to_string();
    assert!(error.contains("a chip whose supply is off"), "{error}");
}

/// One of a chip's supplies that is off alone is a finding, but does not stop
/// the chip.
#[test]
fn a_chip_runs_on_while_only_a_separate_supply_is_off() {
    let (mut board, aux) =
        board(&[&[Op::Run(1); 100][..], &[Op::Read(COUNT)]].concat(), 5.0, Some(Supply::Separate));
    board.chip.sim.allow(FindingKind::Unpowered);
    board.chip.advance_to(Time::from_us(20)).unwrap();
    board.chip.sim.set_source(aux.unwrap(), 0.0);
    board.run_out();
    assert_eq!(board.chip.cpu.done, [read(100, 1)]);
    assert_eq!(board.chip.sim.findings().len(), 1);
}

/// It keeps a part of the chip running, which nothing models.
#[test]
fn a_backup_supply_that_is_on_while_the_chips_supply_is_off_is_a_fault() {
    let (mut board, _) = board(&then_run(&[], 500), 5.0, Some(Supply::Backup));
    board.chip.sim.allow(FindingKind::Unpowered);
    board.supply_at(20, 0.0);
    let error = board.chip.advance_to(Time::from_us(30)).unwrap_err().to_string();
    let fault = "a backup supply that is on while the chip's supply is off";
    assert!(error.contains(fault), "{error}");
}

/// Until it comes on again. It goes off in the instant in which the chip's
/// supply does, after the chip has seen that.
#[test]
fn a_backup_supply_that_goes_off_as_the_chips_supply_does_is_no_fault() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
    let vaux = sim.add_net("VAUX");
    let (bench, driver) = bench(&mut sim, rails.gnd, vaux);
    sim.build(bench).spawn(move |cx| async move {
        cx.changed(rails.vcc).await;
        cx.drive(driver, Drive::Low);
        cx.delay(Time::from_us(5)).await;
        cx.drive(driver, Drive::High);
    });
    let other = Some((Supply::Backup, vaux));
    let mut board = build(sim, rails, source, &then_run(&[], 500), other, toy::as_built());
    board.chip.sim.allow(FindingKind::Unpowered);
    board.supply_at(20, 0.0);
    assert_eq!(board.chip.advance_to(Time::from_us(24)), Ok(Stop::Deadline));
    let error = board.chip.advance_to(Time::from_us(30)).unwrap_err().to_string();
    let fault = "a backup supply that is on while the chip's supply is off";
    assert!(error.contains(fault), "{error}");
}

#[test]
fn a_backup_supply_that_goes_off_with_the_chips_supply_is_no_fault() {
    let (mut board, aux) = board(&then_run(&[], 500), 5.0, Some(Supply::Backup));
    board.chip.sim.allow(FindingKind::Unpowered);
    board.supply_at(20, 0.0);
    board.chip.sim.set_source(aux.unwrap(), 0.0);
    assert_eq!(board.chip.advance_to(Time::from_us(30)), Ok(Stop::Deadline));
}

/// A chip finds the clock of its board anew, as it may be another.
#[test]
fn a_chip_finds_the_clock_of_its_board_again_when_its_supply_returns() {
    let mut sim = Sim::new();
    let rails = sim.add_supply("VCC", "GND", 5.0);
    let source = sim.nets().source_between(rails.vcc, rails.gnd).unwrap();
    let find = |cx: &mut StartCx| {
        let hz = if cx.time == Time::ZERO { 1_000_000 } else { 2_000_000 };
        Ok(BoardClock { hz, phase: None })
    };
    let config = Config {
        rate: 1.into(),
        ops: vec![Op::Run(20), Op::Sleep(1)],
        peripherals: Box::new(|_: &mut Builder| (Peripherals::new(), AddressMap::new())),
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup: Box::new(move |chip| {
            let none = Io::new(Peripherals::new(), AddressMap::new());
            let io = std::mem::replace(&mut chip.io, none);
            *chip = Chip::clocked_by_board(io, find);
        }),
    };
    let id = Machine::<Toy>::builder("U1", config).rails(rails).build(&mut sim).unwrap();
    let mut chip = Standalone { sim, id, rails };
    chip.advance_to(Time::from_us(10)).unwrap();
    chip.sim.set_source(source, 0.0);
    chip.advance_to(Time::from_us(30)).unwrap();
    chip.sim.set_source(source, 5.0);
    assert_eq!(chip.run_until(Time::from_ms(1)), Ok(Stop::Halted));
    assert_eq!(chip.chip.clock().hz(), 2_000_000);
    assert_eq!(chip.cpu.done, [(51, Done::Woke)]);
    assert_eq!(chip.now(), Time::from_ns(40_500), "21 cycles of 500 ns after 30 µs");
}
