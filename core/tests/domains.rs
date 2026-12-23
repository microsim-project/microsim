//! What a chip does with a peripheral in a clock domain of its own: it
//! counts its domain's cycles, and is frozen while the domain is stopped.

#[path = "support/toy.rs"]
#[expect(dead_code, reason = "these tests use only part of the toy core")]
mod toy;

use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};
use std::task::Waker;

use microsim_core::chip::{DomainId, SharedState, Standalone};
use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{
    AddressMap, BusCx, MemoryMapped, Peripheral, PeripheralId, Peripherals, Reset, Size, WaitFor,
    WaitRequest,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Builder, Time, join};
use toy::{Config, Done, Op, Toy};

/// Where the peripherals are on the bus.
const TICKER: u32 = 0x4000_0000;
const KEEPER: u32 = 0x4000_1000;

/// The keeper's register that resets the ticker.
const RESETS: u32 = KEEPER + 4;

/// The keeper's register that has it request interrupt 0.
const REQUESTS: u32 = KEEPER + 8;

/// The ticker's register that reads as the next edge of its clock.
const NEXT_EDGE: u32 = TICKER + 4;

/// The ticker's id. It is not the chip's first peripheral, so that what the
/// chip does for it by its index is seen to reach it.
fn ticker_id() -> PeripheralId {
    PeripheralId::from_index(1)
}

/// A peripheral that notes every tenth cycle of its clock, each change of
/// a net and each change of its clock, with the time. It requests interrupt
/// 0 from its cycle `irq_from` on, and its register reads as its cycle. It
/// notes the chip's last reset and since when it runs as it starts. It waits
/// for its clock to change only if it `heeds_clock`.
#[derive(Clone)]
struct Ticks {
    heeds_clock: bool,
    net: NetId,
    irq_from: u64,
    ticks: Vec<(u64, Time)>,
    heard: Vec<(u64, Time)>,
    clocked: Vec<(u64, Time)>,
    started: (Option<(Reset, u64)>, Option<u64>),
}

impl MemoryMapped for Ticks {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(if addr == NEXT_EDGE { cx.next_edge() } else { cx.cycle } as u32)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for Ticks {
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(cycle >= self.irq_from)
    }

    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

/// When the cycle and the time are now.
fn now<R: Registers>(cx: &Cx<R>) -> (u64, Time) {
    cx.access(|_, bus| (bus.cycle, bus.time()))
}

async fn tick(cx: Cx<Ticks>) {
    let started = (cx.last_reset(), cx.running_since());
    cx.regs(|regs| regs.started = started);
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
        if !cx.regs(|regs| regs.heeds_clock) {
            return std::future::pending().await;
        }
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
/// nothing after a reset. Its register reads as the domain's cycle. Reading
/// the one at [`RESETS`] puts the ticker in reset, and the one at [`REQUESTS`]
/// has the keeper request interrupt 0 from then on.
#[derive(Clone)]
struct Keeper {
    domain: Arc<OnceLock<DomainId>>,
    plan: Vec<(u64, bool)>,
    drive: Option<(u64, DriverId)>,
    requests: bool,
}

impl MemoryMapped for Keeper {
    /// The cycle of the domain it gates.
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if addr == RESETS {
            cx.reset_peripheral(TICKER, true);
        }
        self.requests |= addr == REQUESTS;
        let domain = *self.domain.get().expect("the chip has the domain");
        Ok(cx.cycle_of(domain) as u32)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for Keeper {
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.requests)
    }
}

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
    chip_with(Ticker { irq_from, heeds_clock: true, under: false }, ticking, ops, plan, drive, open)
}

/// The ticker as [`tick`] runs it.
fn ticking(ticks: Ticks) -> Async<Ticks> {
    Async::new(ticks, tick)
}

/// What is different about the ticker.
#[derive(Clone, Copy)]
struct Ticker {
    /// The cycle from which it requests its interrupt.
    irq_from: u64,
    /// Whether it waits for its clock to change.
    heeds_clock: bool,
    /// Whether its domain has one under it, with nothing in it, that starts
    /// and stops with it.
    under: bool,
}

/// [`chip_requesting`], with the ticker as `ticker` says, run as `make` makes
/// it.
fn chip_with(
    ticker: Ticker,
    make: impl FnOnce(Ticks) -> Async<Ticks> + Send + 'static,
    ops: &[Op],
    plan: &[(u64, bool)],
    drive: Option<u64>,
    open: bool,
) -> Standalone<Toy> {
    let Ticker { irq_from, heeds_clock, under } = ticker;
    let make = move |net| {
        let (ticks, heard, clocked) = (Vec::new(), Vec::new(), Vec::new());
        let started = (None, None);
        make(Ticks { heeds_clock, net, irq_from, ticks, heard, clocked, started })
    };
    chip_of(under, make, ops, plan, drive, open)
}

/// [`chip_with`], with any peripheral in the ticker's place, which `make` makes
/// with the net that the keeper drives. `under` is as in [`Ticker`].
fn chip_of<P: Peripheral>(
    under: bool,
    make: impl FnOnce(NetId) -> P + Send + 'static,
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
        let drive = drive.map(|at| (at, driver));
        let keeper = Keeper { domain: keeper_domain, plan, drive, requests: false };
        let keeper = peripherals.push("KEEPER", Async::new(keeper, keep));
        let ticker = peripherals.push("TICKER", make(net));
        let mut map = AddressMap::new();
        map.claim(TICKER, TICKER + 0xff, ticker);
        map.claim(KEEPER, KEEPER + 0xff, keeper);
        (peripherals, map)
    });
    let setup = Box::new(move |chip: &mut microsim_core::chip::Chip| {
        let gated = chip.add_domain(DomainId::CHIP, open);
        chip.place(ticker_id(), gated);
        if under {
            chip.add_domain(gated, true);
        }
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
    chip.chip.io.peripherals.typed::<Async<Ticks>>(ticker_id()).regs(read)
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
    let hearing = Ticker { irq_from: u64::MAX, heeds_clock: true, under: false };
    let mut chip = chip_with(hearing, ticker, &[Op::Spin(1)], &plan, Some(40), true);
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

/// The next edge of a clock that stopped at 25 is 26, whenever that comes.
#[test]
fn the_next_edge_of_a_stopped_clock_is_the_one_it_starts_again_with() {
    let ops = [Op::Run(40), Op::Read(NEXT_EDGE)];
    let mut chip = chip(&ops, &[(25, false), (55, true)], None, true);
    let _ = chip.run_until(us(100));
    assert_eq!(chip.cpu.done, [(40, Done::Read(26))]);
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

/// A peripheral on the chip's clock that notes each change of it, beside a
/// domain under the chip's.
#[derive(Clone)]
struct Listener {
    domain: Arc<OnceLock<DomainId>>,
    heard: Vec<u64>,
}

impl MemoryMapped for Listener {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Registers for Listener {}

/// The gate of the other domain closes at cycle 20 and opens at 50, which is no
/// change of the chip's clock. The change at 70 is.
#[test]
fn a_peripheral_hears_its_clock_change_after_that_of_another_domain() {
    async fn listen(cx: Cx<Listener>) {
        let changes = async {
            let domain = *cx.regs(|regs| regs.domain.clone()).get().expect("the chip has it");
            for (at, open) in [(20, false), (50, true)] {
                cx.until(at).await;
                cx.access(|_, bus| bus.gate(domain, open));
            }
            cx.until(70).await;
            cx.access(|_, bus| bus.set_frequency(bus.cycle + 1, 2_000_000));
        };
        let heard = async {
            loop {
                cx.clock_changed().await;
                let now = cx.now();
                cx.regs(|regs| regs.heard.push(now));
            }
        };
        join(changes, heard).await;
    }
    let domain = Arc::new(OnceLock::new());
    let listener = Listener { domain: domain.clone(), heard: Vec::new() };
    let config = Config {
        rate: 1_000_000.into(),
        ops: Vec::new(),
        peripherals: Box::new(move |_| {
            let mut peripherals = Peripherals::new();
            peripherals.push("LISTENER", Async::new(listener, listen));
            (peripherals, AddressMap::new())
        }),
        shared: SharedState::default(),
        pins: BTreeMap::new(),
        supplies: Vec::new(),
        setup: Box::new(move |chip| {
            domain.set(chip.add_domain(DomainId::CHIP, true)).expect("set once");
        }),
    };
    let mut chip = Standalone::<Toy>::new(config).expect("the chip builds");
    let _ = chip.run_until(us(100));
    let listener = chip.chip.io.peripherals.typed::<Async<Listener>>(PeripheralId::from_index(0));
    assert_eq!(listener.regs(|regs| regs.heard.clone()), [70]);
}

/// A peripheral that waits for its clock to change hears that it stopped,
/// at the edge it stopped at, and that it started, at its first edge.
#[test]
fn a_peripheral_waiting_for_its_clock_to_change_hears_it_stop_and_start() {
    let mut chip = chip(&[], &[(20, false), (50, true)], None, true);
    let _ = chip.run_until(us(75));
    assert_eq!(ticker(&chip, |ticks| ticks.clocked.clone()), [(20, us(20)), (21, us(51))]);
}

/// A domain under the ticker's, which starts with it, has the ticker hear
/// its clock start all the same.
#[test]
fn a_peripheral_hears_its_clock_start_with_a_domain_under_its_own() {
    let under = Ticker { irq_from: 30, heeds_clock: true, under: true };
    let mut chip = chip_with(under, ticking, &[], &[(20, false), (50, true)], None, true);
    let _ = chip.run_until(us(75));
    assert_eq!(ticker(&chip, |ticks| ticks.clocked.clone()), [(20, us(20)), (21, us(51))]);
}

/// The ticker is polled at its cycle 20, as its clock stops, and asks for its
/// interrupt from its cycle 21. It does not wait for its clock, so the chip
/// polls it again only as it starts, at the chip's 51: until then, it requests
/// what it did at the stop.
#[test]
fn a_peripheral_polled_as_its_clock_stops_requests_nothing_new_without_another_poll() {
    let unheeding = Ticker { irq_from: 21, heeds_clock: false, under: false };
    let mut chip =
        chip_with(unheeding, ticking, &[Op::Spin(1)], &[(20, false), (50, true)], None, true);
    let _ = chip.run_until(us(100));
    assert_eq!(chip.cpu.done, [(51, Done::Spun(1))]);
}

/// The ticker is polled at its cycle 10 and asks for its interrupt from its
/// cycle 11. Its clock stops at 15, after that, so the request stays.
#[test]
fn a_peripheral_whose_clock_stops_after_its_request_came_holds_it() {
    let unheeding = Ticker { irq_from: 11, heeds_clock: false, under: false };
    let ops = [Op::Sleep(20), Op::Spin(1)];
    let mut chip = chip_with(unheeding, ticking, &ops, &[(15, false)], None, true);
    let _ = chip.run_until(us(100));
    assert_eq!(chip.cpu.done, [(20, Done::Woke), (20, Done::Spun(1))]);
}

/// The ticker and the keeper request one line, which stays requested as the
/// ticker's clock starts again.
#[test]
fn a_line_that_two_peripherals_request_stays_as_the_clock_of_one_starts() {
    let unheeding = Ticker { irq_from: 5, heeds_clock: false, under: false };
    let ops = [Op::Run(20), Op::Read(REQUESTS), Op::Sleep(29), Op::Spin(1)];
    let plan = [(15, false), (50, true)];
    let mut chip = chip_with(unheeding, ticking, &ops, &plan, None, true);
    let _ = chip.run_until(us(100));
    let done = [(20, Done::Read(15)), (50, Done::Woke), (50, Done::Spun(1))];
    assert_eq!(chip.cpu.done, done);
}

/// A peripheral that is no function, which waits for a net to change and notes
/// when it is polled.
struct Plain {
    net: NetId,
    waker: Option<Waker>,
    polled: Vec<Time>,
}

impl MemoryMapped for Plain {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

impl Peripheral for Plain {
    fn poll(&mut self, cx: &mut BusCx) {
        self.polled.push(cx.time());
        let waker = self.waker.clone().expect("the chip gave a waker");
        cx.wait(WaitRequest::Cancel(0, WaitFor::Net(self.net)));
        cx.wait(WaitRequest::Wait(0, WaitFor::Net(self.net), waker));
    }

    fn set_waker(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }
}

/// The net changes at 40, while the clock is stopped, and the peripheral is
/// polled for it at the clock's first edge after.
#[test]
fn a_peripheral_is_not_polled_while_its_clock_is_stopped_unless_it_says() {
    let make = |net| Plain { net, waker: None, polled: Vec::new() };
    let mut chip = chip_of(false, make, &[], &[(25, false), (55, true)], Some(40), true);
    let _ = chip.run_until(us(75));
    let plain = chip.chip.io.peripherals.typed::<Plain>(ticker_id());
    assert_eq!(plain.polled, [us(0), us(56)]);
}

/// A domain whose gate is closed at power-on has only its first edge until
/// the gate opens.
#[test]
fn a_peripheral_behind_a_gate_closed_at_power_on_starts_when_it_opens() {
    let mut chip = chip(&[], &[(40, true)], None, false);
    let _ = chip.run_until(us(65));
    assert_eq!(ticker(&chip, |ticks| ticks.ticks.clone()), [(10, us(50)), (20, us(60))]);
}

/// A reset opens the gates that are open at power-on from the chip's next
/// edge, and the peripherals in them start again at the reset. The core sleeps
/// until cycle 40, where the reset finds it.
#[test]
fn a_reset_opens_the_gates_that_are_open_at_power_on() {
    let mut chip = chip(&[Op::Sleep(40)], &[(25, false)], None, true);
    let _ = chip.run_until(us(40));
    chip.reset(Reset::External).expect("the chip resets");
    let _ = chip.run_until(us(65));
    let ticks = ticker(&chip, |ticks| ticks.ticks.clone());
    // The reset at the chip's cycle 40 finds the ticker at its 25, and its
    // clock runs again from 26 at 41.
    assert_eq!(ticks, [(35, us(50)), (45, us(60))]);
}

/// A function that notes when it starts, and with which of its edges its clock
/// did.
async fn start(cx: Cx<Ticks>) {
    let now = now(&cx);
    cx.access(|regs, bus| regs.heard.extend([now, (bus.clock_started(), bus.time())]));
}

/// A reset has a peripheral start again also behind a gate that is closed
/// before it and after, as at power-on, so that it drives its outputs.
#[test]
fn a_reset_starts_a_peripheral_whose_clock_stays_stopped() {
    let starting = Ticker { irq_from: u64::MAX, heeds_clock: false, under: false };
    let make = |ticks| Async::new(ticks, start);
    let mut chip = chip_with(starting, make, &[Op::Sleep(40)], &[], None, false);
    let _ = chip.run_until(us(40));
    assert_eq!(ticker(&chip, |ticks| ticks.heard[0]), (0, us(0)));
    chip.reset(Reset::External).expect("the chip resets");
    let _ = chip.run_until(us(65));
    assert_eq!(ticker(&chip, |ticks| ticks.heard[0]), (0, us(40)));
}

/// So does a reset of the peripheral alone, as by a clock controller's reset
/// bit.
#[test]
fn a_reset_of_a_peripheral_alone_starts_it_without_its_clock() {
    let starting = Ticker { irq_from: u64::MAX, heeds_clock: false, under: false };
    let make = |ticks| Async::new(ticks, start);
    let ops = [Op::Run(40), Op::Read(RESETS)];
    let mut chip = chip_with(starting, make, &ops, &[(25, false)], None, true);
    let _ = chip.run_until(us(65));
    assert_eq!(ticker(&chip, |ticks| ticks.heard[0]), (25, us(40)));
}

/// The ticker requests its interrupt from its cycle 5, and its clock stops at
/// 15. A reset of the ticker alone at the chip's 40 takes the request back.
#[test]
fn a_reset_takes_back_the_request_of_a_peripheral_whose_clock_is_stopped() {
    async fn request(cx: Cx<Ticks>) {
        if cx.now() == 0 {
            cx.regs(|regs| regs.irq_from = 5);
            cx.until(5).await;
        }
    }
    let requesting = Ticker { irq_from: u64::MAX, heeds_clock: false, under: false };
    let make = |ticks| Async::new(ticks, request);
    let ops = [Op::Sleep(30), Op::Spin(1), Op::Run(10), Op::Read(RESETS), Op::Spin(1)];
    let mut chip = chip_with(requesting, make, &ops, &[(15, false)], None, true);
    let _ = chip.run_until(us(100));
    let done = [(30, Done::Woke), (30, Done::Spun(1)), (40, Done::Read(15))];
    assert_eq!(chip.cpu.done, done);
}

/// A peripheral sees the chip's last reset and since when it runs in the
/// cycles of its own domain: the reset at the chip's cycle 40 is at the
/// ticker's 25, where its clock stopped.
#[test]
fn a_peripheral_sees_the_last_reset_in_the_cycles_of_its_domain() {
    let mut chip = chip(&[Op::Sleep(40)], &[(25, false)], None, true);
    let _ = chip.run_until(us(40));
    chip.reset(Reset::External).expect("the chip resets");
    let _ = chip.run_until(us(45));
    let started = ticker(&chip, |ticks| ticks.started);
    assert_eq!(started, (Some((Reset::External, 25)), Some(25)));
}

/// A function that runs between edges starts at a reset like any other, here at
/// the chip's cycle 40, which finds its clock stopped at 25. The clock starts
/// again with the edge after.
#[test]
fn a_function_between_edges_starts_again_at_a_reset() {
    let between = |ticks| Async::new(ticks, start).between_edges();
    let ops = [Op::Sleep(40)];
    let starting = Ticker { irq_from: u64::MAX, heeds_clock: true, under: false };
    let mut chip = chip_with(starting, between, &ops, &[(25, false)], None, true);
    let _ = chip.run_until(us(40));
    assert_eq!(ticker(&chip, |ticks| ticks.heard.clone()), [(0, us(0)), (0, us(0))]);
    chip.reset(Reset::External).expect("the chip resets");
    let _ = chip.run_until(us(65));
    assert_eq!(ticker(&chip, |ticks| ticks.heard.clone()), [(25, us(40)), (26, us(40))]);
}
