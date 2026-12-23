//! What a chip does with a peripheral in a clock domain of its own: it
//! counts its domain's cycles, and is frozen while the domain is stopped.

#[path = "support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

use microsim_core::chip::{DomainId, SharedState, Standalone};
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{
    AddressMap, BusCx, MemoryMapped, PeripheralId, Peripherals, Reset, Size,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Builder, Time, join};
use toy::{Config, Done, Op, Toy};

/// Where the peripherals are on the bus.
const TICKER: u32 = 0x4000_0000;
const KEEPER: u32 = 0x4000_1000;

/// A peripheral that notes every tenth cycle of its clock, each change of
/// a net and each change of its clock, with the time. It requests interrupt
/// 0 from its cycle `irq_from` on, and its register reads as its cycle.
#[derive(Clone)]
struct Ticks {
    net: NetId,
    irq_from: u64,
    ticks: Vec<(u64, Time)>,
    heard: Vec<(u64, Time)>,
    clocked: Vec<(u64, Time)>,
}

impl MemoryMapped for Ticks {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(cx.cycle as u32)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for Ticks {
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(cycle >= self.irq_from)
    }
}

/// When the cycle and the time are now.
fn now<R: Registers>(cx: &Cx<R>) -> (u64, Time) {
    cx.access(|_, bus| (bus.cycle, bus.time()))
}

async fn tick(cx: Cx<Ticks>) {
    let ticks = async {
        loop {
            cx.clocks(10).await;
            let now = now(&cx);
            cx.regs(|regs| regs.ticks.push(now));
        }
    };
    let heard = async {
        let net = cx.regs(|regs| regs.net);
        loop {
            cx.changed(net).await;
            let now = now(&cx);
            cx.regs(|regs| regs.heard.push(now));
        }
    };
    let clocked = async {
        loop {
            cx.clock_changed().await;
            let now = now(&cx);
            cx.regs(|regs| regs.clocked.push(now));
        }
    };
    join(join(ticks, heard), clocked).await;
}

/// A peripheral on the chip's clock that opens and closes the gate of a
/// domain at the cycles of its plan, and drives a net at a cycle. It does
/// nothing after a reset. Its register reads as the domain's cycle.
#[derive(Clone)]
struct Keeper {
    domain: Arc<OnceLock<DomainId>>,
    plan: Vec<(u64, bool)>,
    drive: Option<(u64, DriverId)>,
}

impl MemoryMapped for Keeper {
    /// The cycle of the domain it gates.
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let domain = *self.domain.get().expect("the chip has the domain");
        Ok(cx.cycle_of(domain) as u32)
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
    let gates = async {
        let (domain, plan) = cx.regs(|regs| (regs.domain.clone(), regs.plan.clone()));
        let domain = *domain.get().expect("the chip has the domain");
        for (at, open) in plan {
            cx.until(at).await;
            cx.access(|_, bus| bus.gate(domain, open));
        }
    };
    let drive = async {
        if let Some((at, driver)) = cx.regs(|regs| regs.drive) {
            cx.until(at).await;
            cx.drive(driver, Drive::High);
        }
    };
    join(gates, drive).await;
}

/// A chip at 1 MHz, so that its cycle n is at n µs, running `ops`, with a
/// ticker in a domain of its own that a keeper gates as `plan` says. The
/// keeper drives the ticker's net at `drive`. The domain's gate is `open`
/// at power-on.
fn chip(ops: &[Op], plan: &[(u64, bool)], drive: Option<u64>, open: bool) -> Standalone<Toy> {
    chip_requesting(30, ops, plan, drive, open)
}

/// [`chip`], with the ticker requesting its interrupt from its cycle
/// `irq_from` on.
fn chip_requesting(
    irq_from: u64,
    ops: &[Op],
    plan: &[(u64, bool)],
    drive: Option<u64>,
    open: bool,
) -> Standalone<Toy> {
    chip_with(|ticks| Async::new(ticks, tick), irq_from, ops, plan, drive, open)
}

/// [`chip_requesting`], with the ticker that `ticker` makes.
fn chip_with(
    ticker: impl FnOnce(Ticks) -> Async<Ticks> + Send + 'static,
    irq_from: u64,
    ops: &[Op],
    plan: &[(u64, bool)],
    drive: Option<u64>,
    open: bool,
) -> Standalone<Toy> {
    let domain = Arc::new(OnceLock::new());
    let plan = plan.to_vec();
    let keeper_domain = domain.clone();
    let peripherals = Box::new(move |b: &mut Builder| {
        let net = b.add_net("NET");
        let driver = b.add_driver(net, Electrical::PLACEHOLDER);
        let mut peripherals = Peripherals::new();
        let (ticks, heard, clocked) = (Vec::new(), Vec::new(), Vec::new());
        let ticks = Ticks { net, irq_from, ticks, heard, clocked };
        let ticker = peripherals.push("TICKER", ticker(ticks));
        let keeper = Keeper { domain: keeper_domain, plan, drive: drive.map(|at| (at, driver)) };
        let keeper = peripherals.push("KEEPER", Async::new(keeper, keep));
        let mut map = AddressMap::new();
        map.claim(TICKER, TICKER + 0xff, ticker);
        map.claim(KEEPER, KEEPER + 0xff, keeper);
        (peripherals, map)
    });
    let setup = Box::new(move |chip: &mut microsim_core::chip::Chip| {
        let gated = chip.add_domain(DomainId::CHIP, open);
        chip.place(PeripheralId::from_index(0), gated);
        domain.set(gated).expect("set once");
    });
    let config = Config {
        rate: 1_000_000.into(),
        ops: ops.to_vec(),
        peripherals,
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup,
    };
    Standalone::new(config).expect("the chip builds")
}

/// What the ticker noted.
fn ticker<T>(chip: &Standalone<Toy>, read: impl FnOnce(&Ticks) -> T) -> T {
    let id = PeripheralId::from_index(0);
    chip.chip.io.peripherals.typed::<Async<Ticks>>(id).regs(read)
}

fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// The gate closes from the edge after cycle 25, and opens again from the
/// edge after cycle 55. The ticker's cycles stop at 25 and go on from 26 at
/// 56 µs.
#[test]
fn a_peripheral_behind_a_closed_gate_holds_its_count_until_it_opens() {
    let mut chip = chip(&[], &[(25, false), (55, true)], None, true);
    let _ = chip.run_until(us(75));
    let ticks = ticker(&chip, |ticks| ticks.ticks.clone());
    assert_eq!(ticks, [(10, us(10)), (20, us(20)), (30, us(60)), (40, us(70))]);
}

/// A change of a net that a peripheral waits for, while its clock is
/// stopped, reaches it at its clock's first edge after the gate opens.
#[test]
fn a_peripheral_hears_of_a_change_while_its_clock_is_stopped_once_it_runs() {
    let mut chip = chip(&[], &[(25, false), (55, true)], Some(40), true);
    let _ = chip.run_until(us(75));
    assert_eq!(ticker(&chip, |ticks| ticks.heard.clone()), [(26, us(56))]);
}

/// A function that runs between edges hears of the change at once, before the
/// edge that the clock starts again with. The interrupt it raises for that edge
/// is requested from the one after.
#[test]
fn a_function_between_edges_hears_of_a_change_while_its_clock_is_stopped() {
    async fn hear(cx: Cx<Ticks>) {
        cx.changed(cx.regs(|regs| regs.net)).await;
        assert!(cx.early());
        cx.access(|regs, bus| {
            regs.heard.push((bus.cycle, bus.moment()));
            regs.irq_from = bus.cycle + 1;
        });
        cx.edge().await;
        assert!(!cx.early());
        let now = now(&cx);
        cx.regs(|regs| regs.heard.push(now));
    }
    let ticker = |ticks| Async::new(ticks, hear).between_edges();
    let plan = [(25, false), (55, true)];
    let mut chip = chip_with(ticker, u64::MAX, &[Op::Spin(1)], &plan, Some(40), true);
    let _ = chip.run_until(us(75));
    assert_eq!(self::ticker(&chip, |ticks| ticks.heard.clone()), [(26, us(40)), (26, us(56))]);
    assert_eq!(chip.cpu.done, [(57, Done::Spun(1))]);
}

/// A register read while the clock is stopped sees the cycle the
/// peripheral stopped at, and one after sees the cycles since it opened.
#[test]
fn a_register_read_sees_the_cycle_of_the_peripherals_clock() {
    let ops = [Op::Run(40), Op::Read(TICKER), Op::Run(29), Op::Read(TICKER)];
    let mut chip = chip(&ops, &[(25, false), (55, true)], None, true);
    let _ = chip.run_until(us(100));
    assert_eq!(chip.cpu.done, [(40, Done::Read(25)), (70, Done::Read(40))]);
}

/// A peripheral on the chip's clock reads the cycle of a domain that it
/// gates: the one the domain stopped at while it is stopped, and the cycles
/// since it opened after.
#[test]
fn a_peripheral_reads_the_cycle_of_another_domain() {
    let ops = [Op::Run(40), Op::Read(KEEPER), Op::Run(29), Op::Read(KEEPER)];
    let mut chip = chip(&ops, &[(25, false), (55, true)], None, true);
    let _ = chip.run_until(us(100));
    assert_eq!(chip.cpu.done, [(40, Done::Read(25)), (70, Done::Read(40))]);
}

/// The ticker requests its interrupt from its cycle 30 on, which with
/// its clock stopped from 25 to 55 is the chip's 60.
#[test]
fn a_peripherals_interrupt_requests_wait_for_its_clock() {
    let mut chip = chip(&[Op::Spin(1)], &[(25, false), (55, true)], None, true);
    let _ = chip.run_until(us(100));
    assert_eq!(chip.cpu.done, [(60, Done::Spun(1))]);
}

/// The ticker is polled at its cycle 20, as its clock stops, and again as
/// it waits for the clock to change, and asks for its interrupt from its
/// cycle 21. That cycle comes at the chip's 51, once the gate opens from the
/// edge after 50.
#[test]
fn a_peripheral_polled_as_its_clock_stops_requests_nothing_new_until_it_runs() {
    let mut chip = chip_requesting(21, &[Op::Spin(1)], &[(20, false), (50, true)], None, true);
    let _ = chip.run_until(us(100));
    assert_eq!(chip.cpu.done, [(51, Done::Spun(1))]);
}

/// A peripheral that waits for its clock to change hears that it stopped,
/// at the edge it stopped at, and that it started, at its first edge.
#[test]
fn a_peripheral_waiting_for_its_clock_to_change_hears_it_stop_and_start() {
    let mut chip = chip(&[], &[(20, false), (50, true)], None, true);
    let _ = chip.run_until(us(75));
    assert_eq!(ticker(&chip, |ticks| ticks.clocked.clone()), [(20, us(20)), (21, us(51))]);
}

/// A domain whose gate is closed at power-on has only its first edge until
/// the gate opens.
#[test]
fn a_peripheral_behind_a_gate_closed_at_power_on_starts_when_it_opens() {
    let mut chip = chip(&[], &[(40, true)], None, false);
    let _ = chip.run_until(us(65));
    assert_eq!(ticker(&chip, |ticks| ticks.ticks.clone()), [(10, us(50)), (20, us(60))]);
}

/// A reset opens the gates that are open at power-on, and the peripherals
/// in them start again from the chip's next edge. The core sleeps until
/// cycle 40, where the reset finds it.
#[test]
fn a_reset_opens_the_gates_that_are_open_at_power_on() {
    let mut chip = chip(&[Op::Sleep(40)], &[(25, false)], None, true);
    let _ = chip.run_until(us(40));
    chip.reset(Reset::External).expect("the chip resets");
    let _ = chip.run_until(us(65));
    let ticks = ticker(&chip, |ticks| ticks.ticks.clone());
    // The reset at the chip's cycle 40 finds the ticker at its 25, and it
    // runs again from 26 at 41.
    assert_eq!(ticks, [(36, us(51)), (46, us(61))]);
}
