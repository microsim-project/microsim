//! The OCTOSPI I/O manager of the STM32U575 and STM32U585, OCTOSPIM: RM0456 rev
//! 7 chapter 29.
//!
//! It has two ports of pins, and OCTOSPIM_P1CR and OCTOSPIM_P2CR select which
//! signals of OCTOSPI1 and OCTOSPI2 each has: CLK, NCS, DQS, IO0 to IO3, and
//! IO4 to IO7. A task for each signal passes it on. What is disabled, or has an
//! unused source, drives nothing, and an input that no port has floats.
//!
//! In multiplexed mode (MUXEN) the OCTOSPIs share everything but NCS. Each asks
//! for the bus before a command, and has it until NCS rises. If both wait, the
//! one that did not have it last is next. REQ2ACK_TIME is counted from where
//! NCS rises, in cycles of the kernel clock of the OCTOSPI that asks. The
//! manual has it in "OCTOSPI clock cycles" and does not say which clock that
//! is.
// TODO: measure REQ2ACK_TIME on hardware, and whether it also passes between
// two commands of the same OCTOSPI, as section 29.5.1 could be read.
//!
//! What the manual rules out is a fault:
//!
//! - changing a register while an OCTOSPI is enabled, also by a reset
//! - enabling an OCTOSPI while two functions of the ports have one source
//! - in multiplexed mode, clock mode 3, and a command with neither MAXTRAN nor
//!   REFRESH. So there is no deadlock of section 2.6.4 of ES0499 rev 12, and no
//!   read that section 2.6.3 has corrupted.
//!
//! So is enabling an OCTOSPI while the OCTOSPIM has no clock, and stopping that
//! later, as no document says whether the pins still work.

use std::future::pending;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{TaskCx, Time, first};

use crate::gate::{Gate, Hold};
use crate::late::passed;
use crate::{
    Context, Description, Direction, ModelledRegister, Names, PeripheralDescription, Shared,
    input_signal,
};

/// The electrical characteristics of the drivers on nets inside the chip.
const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// Changes its level as the routes do, or as the bus gets free or is asked for.
pub(crate) const CHANGED: &str = "the OCTOSPIM's routes or requests changed";

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const P1CR: u32 = 0x04;
    pub const P2CR: u32 = 0x08;
}

// OCTOSPIM_CR, section 29.5.1.
pub const MUXEN: u32 = 1 << 0;
pub const REQ2ACK_TIME: u32 = 0xFF << 16;

// OCTOSPIM_PnCR, section 29.5.2.
pub const CLKEN: u32 = 1 << 0;
pub const CLKSRC: u32 = 1 << 1;
pub const DQSEN: u32 = 1 << 4;
pub const DQSSRC: u32 = 1 << 5;
pub const NCSEN: u32 = 1 << 8;
pub const NCSSRC: u32 = 1 << 9;
pub const IOLEN: u32 = 1 << 16;
pub const IOLSRC: u32 = 0b11 << 17;
pub const IOHEN: u32 = 1 << 24;
pub const IOHSRC: u32 = 0b11 << 25;
const PORT_BITS: u32 =
    CLKEN | CLKSRC | DQSEN | DQSSRC | NCSEN | NCSSRC | IOLEN | IOLSRC | IOHEN | IOHSRC;

/// OCTOSPI1's signals are on port 1 and OCTOSPI2's on port 2.
const PORTS_RESET: [u32; 2] = [0x0301_0111, 0x0705_0333];

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "P1CR", offset: reg::P1CR, reset: Some(PORTS_RESET[0]) },
    ModelledRegister { name: "P2CR", offset: reg::P2CR, reset: Some(PORTS_RESET[1]) },
];

/// The signals that the model has. NCLK is for HyperBus.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("P1_CLK", Direction::Out),
    ("P1_NCS", Direction::Out),
    ("P1_DQS", Direction::Both),
    ("P1_IO0", Direction::Both),
    ("P1_IO1", Direction::Both),
    ("P1_IO2", Direction::Both),
    ("P1_IO3", Direction::Both),
    ("P1_IO4", Direction::Both),
    ("P1_IO5", Direction::Both),
    ("P1_IO6", Direction::Both),
    ("P1_IO7", Direction::Both),
    ("P2_CLK", Direction::Out),
    ("P2_NCS", Direction::Out),
    ("P2_DQS", Direction::Both),
    ("P2_IO0", Direction::Both),
    ("P2_IO1", Direction::Both),
    ("P2_IO2", Direction::Both),
    ("P2_IO3", Direction::Both),
    ("P2_IO4", Direction::Both),
    ("P2_IO5", Direction::Both),
    ("P2_IO6", Direction::Both),
    ("P2_IO7", Direction::Both),
];

/// A signal of an OCTOSPI or of a port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Function {
    Clk,
    Ncs,
    Dqs,
    Io(usize),
}

/// The functions that a port selects together.
const GROUPS: [Function; 5] =
    [Function::Clk, Function::Ncs, Function::Dqs, Function::Io(0), Function::Io(4)];

impl Function {
    const ALL: [Function; 11] = [
        Function::Clk,
        Function::Ncs,
        Function::Dqs,
        Function::Io(0),
        Function::Io(1),
        Function::Io(2),
        Function::Io(3),
        Function::Io(4),
        Function::Io(5),
        Function::Io(6),
        Function::Io(7),
    ];

    fn name(self) -> String {
        match self {
            Function::Clk => "CLK".to_owned(),
            Function::Ncs => "NCS".to_owned(),
            Function::Dqs => "DQS".to_owned(),
            Function::Io(line) => format!("IO{line}"),
        }
    }

    /// Its place in [`Function::ALL`].
    fn at(self) -> usize {
        match self {
            Function::Clk => 0,
            Function::Ncs => 1,
            Function::Dqs => 2,
            Function::Io(line) => 3 + line,
        }
    }

    fn is_input(self) -> bool {
        matches!(self, Function::Dqs | Function::Io(_))
    }
}

/// What the registers and the arbiter have connected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Routes {
    ports: [u32; 2],
    is_muxed: bool,
    /// The OCTOSPI that has the bus in multiplexed mode, or had it last.
    owner: usize,
}

impl Routes {
    /// Which OCTOSPI, from 0, and which of its signals the port `port` has as
    /// `function`, if it has one.
    fn source(&self, port: usize, function: Function) -> Option<(usize, Function)> {
        let value = self.ports[port];
        let (enable, source) = match function {
            Function::Clk => (CLKEN, CLKSRC),
            Function::Ncs => (NCSEN, NCSSRC),
            Function::Dqs => (DQSEN, DQSSRC),
            Function::Io(0..4) => (IOLEN, IOLSRC),
            Function::Io(_) => (IOHEN, IOHSRC),
        };
        if value & enable == 0 {
            return None;
        }
        let source = (value & source) >> source.trailing_zeros();
        let (index, function) = match function {
            Function::Io(line) => {
                (source as usize / 2, Function::Io(line % 4 + 4 * (source as usize % 2)))
            }
            function => (source as usize, function),
        };
        // Section 29.4.4: "All the other signals are seen by the I/O matrix as
        // if they were seen from OCTOSPI1."
        match function {
            Function::Ncs => Some((index, function)),
            _ if !self.is_muxed => Some((index, function)),
            _ if index == 0 => Some((self.owner, function)),
            _ => None,
        }
    }

    /// The port and its function that the OCTOSPI `index` reads as `function`.
    fn sink(&self, index: usize, function: Function) -> Option<(usize, Function)> {
        // Both see the bus that they share.
        let routes = Routes { owner: index, ..*self };
        (0..2).flat_map(|port| Function::ALL.map(|of_port| (port, of_port))).find(
            |&(port, of_port)| {
                of_port.is_input() && routes.source(port, of_port) == Some((index, function))
            },
        )
    }

    /// Whether two functions of the ports have one source.
    fn is_ambiguous(&self) -> bool {
        let sources = (0..2).flat_map(|port| GROUPS.map(|group| self.source(port, group)));
        let sources: Vec<_> = sources.flatten().collect();
        (1..sources.len()).any(|at| sources[..at].contains(&sources[at]))
    }
}

/// The [`Routes`] for the tasks: the ports' registers, then whether the bus is
/// shared and who owns it.
#[derive(Clone, Debug, Default)]
struct Wiring(Arc<[AtomicU32; 3]>);

impl Wiring {
    fn get(&self) -> Routes {
        let [first, second, bus] = [0, 1, 2].map(|at| self.0[at].load(Ordering::Relaxed));
        Routes { ports: [first, second], is_muxed: bus & 1 != 0, owner: (bus >> 1) as usize }
    }

    fn set(&self, routes: &Routes) {
        let bus = u32::from(routes.is_muxed) | (routes.owner as u32) << 1;
        for (shared, value) in self.0.iter().zip([routes.ports[0], routes.ports[1], bus]) {
            shared.store(value, Ordering::Relaxed);
        }
    }
}

/// What the OCTOSPIM and the OCTOSPIs tell each other.
#[derive(Clone, Debug)]
pub struct State {
    gate: Gate,
    wiring: Wiring,
    routes: Routes,
    /// [`CHANGED`], what drives it, and whether it has to change.
    changed: (NetId, DriverId),
    is_told: bool,
    /// The OCTOSPIs whose EN is set.
    enabled: [bool; 2],
    /// The OCTOSPI that has the bus in multiplexed mode.
    owner: Option<usize>,
    /// Those that wait for it.
    waiting: [bool; 2],
    /// When the last one left the bus.
    left_at: Time,
    /// The cycles of REQ2ACK_TIME.
    switching: u64,
}

/// What an OCTOSPI gets that asks for the bus.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Bus {
    Taken,
    /// It may ask again once [`CHANGED`] changes.
    Busy,
    /// It may ask again after so many cycles of its kernel clock.
    Switching(u64),
}

impl State {
    /// Tell the tasks of the routes, and the OCTOSPIs that wait.
    fn tell(&mut self) {
        self.wiring.set(&self.routes);
        self.is_told = true;
    }

    /// As the registers are after a reset.
    fn reset(&mut self) {
        self.routes = Routes { ports: PORTS_RESET, is_muxed: false, owner: 0 };
        (self.owner, self.waiting, self.switching) = (None, [false; 2], 1);
        self.tell();
    }

    /// Ask for the bus for the OCTOSPI `index` at `now`, with a kernel clock of
    /// the period `period`.
    ///
    /// Section 29.4.4: "an arbitration phase occurs, which is round-robin: when
    /// another OCTOSPI requests the bus, it gets it."
    fn take(&mut self, index: usize, now: Time, period: Time) -> Bus {
        if !self.routes.is_muxed || self.owner == Some(index) {
            return Bus::Taken;
        }
        let is_new = !std::mem::replace(&mut self.waiting[index], true);
        let was_last = self.routes.owner == index;
        if self.owner.is_some() || was_last && self.waiting[1 - index] {
            if is_new {
                self.tell();
            }
            return Bus::Busy;
        }
        if !was_last {
            let (over, period) = (self.left_at.as_ps() + self.switching * period.as_ps(), period);
            // The edges of a clock are at rounded times.
            let left = over.saturating_sub(now.as_ps()) + period.as_ps() / 2;
            match left / period.as_ps() {
                0 => {}
                cycles => return Bus::Switching(cycles),
            }
        }
        self.waiting[index] = false;
        self.owner = Some(index);
        if !was_last {
            self.routes.owner = index;
            self.tell();
        }
        Bus::Taken
    }

    /// The OCTOSPI `index` has ended its command at `now`, or does not want the
    /// bus any more.
    fn leave(&mut self, index: usize, now: Time) {
        let was_waiting = std::mem::take(&mut self.waiting[index]);
        let had_it = self.owner == Some(index);
        if had_it {
            (self.owner, self.left_at) = (None, now);
        }
        if was_waiting || had_it {
            self.tell();
        }
    }
}

/// Use the state, if the chip has an OCTOSPIM, and tell the tasks if that
/// changed something for them.
fn with<T>(cx: &mut BusCx, change: impl FnOnce(&mut State) -> T) -> Option<T> {
    let state = cx.shared_mut::<Shared>().u5.octospim.as_deref_mut()?;
    let result = change(state);
    let (net, driver) = state.changed;
    if std::mem::take(&mut state.is_told) {
        // From what the net has now, so that two changes at once are one.
        let is_high = cx.nets.level(net) == Level::High;
        cx.drive(driver, if is_high { Drive::Low } else { Drive::High });
    }
    Some(result)
}

/// The OCTOSPI `index` has its EN set or cleared.
pub(crate) fn enable(
    index: Option<usize>,
    on: bool,
    cx: &mut BusCx,
) -> Result<(), PeripheralFault> {
    let Some(index) = index else { return Ok(()) };
    let Some(state) = cx.shared::<Shared>().u5.octospim.as_deref() else { return Ok(()) };
    let (gate, is_new) = (state.gate, on && !state.enabled[index]);
    if is_new && state.routes.is_ambiguous() {
        // Section 29.4.3: "When several I/O pins have the same configuration
        // and are enabled at the same time, the result can be unpredictable."
        return undefined(
            "enabling an OCTOSPI while two functions of the OCTOSPIM's ports have one source \
             (OCTOSPIM_PnCR)",
        );
    }
    if is_new && !gate.is_on(cx) {
        return undefined("enabling an OCTOSPI with the clock of the OCTOSPIM disabled in RCC");
    }
    enabled_set(index, on, cx);
    Ok(())
}

/// The OCTOSPI `index` is off as it starts, and has no bus.
pub(crate) fn disable(index: Option<usize>, cx: &mut BusCx) {
    bus_leave(index, cx);
    let Some(index) = index else { return };
    enabled_set(index, false, cx);
}

/// Note whether the OCTOSPI `index` is enabled, and that the clock has to run
/// while one is.
fn enabled_set(index: usize, on: bool, cx: &mut BusCx) {
    let Some(gate) = cx.shared::<Shared>().u5.octospim.as_ref().map(|state| state.gate) else {
        return;
    };
    let enabled = with(cx, |state| {
        state.enabled[index] = on;
        state.enabled
    });
    let hold = if enabled == Some([false; 2]) {
        Hold::Idle
    } else {
        Hold::Unstoppable("stopping the clock of the OCTOSPIM while an OCTOSPI is enabled")
    };
    cx.shared_mut::<Shared>().gates.hold_set(gate, hold);
}

/// Whether the OCTOSPIs share a bus.
pub(crate) fn is_muxed(index: Option<usize>, cx: &BusCx) -> bool {
    index.is_some()
        && cx.shared::<Shared>().u5.octospim.as_ref().is_some_and(|state| state.routes.is_muxed)
}

/// Whether an OCTOSPI other than `index` waits for the bus.
pub(crate) fn is_wanted(index: Option<usize>, cx: &BusCx) -> bool {
    let Some(index) = index else { return false };
    cx.shared::<Shared>().u5.octospim.as_ref().is_some_and(|state| state.waiting[1 - index])
}

/// Ask for the bus for a command of the OCTOSPI `index`, whose kernel clock has
/// the period `period`. Without an OCTOSPIM it has a bus of its own.
pub(crate) fn bus_take(index: Option<usize>, period: Time, cx: &mut BusCx) -> Bus {
    let Some(index) = index else { return Bus::Taken };
    let now = cx.time();
    with(cx, |state| state.take(index, now, period)).unwrap_or(Bus::Taken)
}

/// Leave the bus, or wait for it no longer.
pub(crate) fn bus_leave(index: Option<usize>, cx: &mut BusCx) {
    let Some(index) = index else { return };
    let now = cx.time();
    with(cx, |state| state.leave(index, now));
}

fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The nets of a signal for each [`Function`], by [`Function::at`].
type Nets = [Option<NetId>; 11];

/// Add the OCTOSPIM, with a task for each signal that it passes on.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    let changed = cx.signal(CHANGED);
    let driver = cx.sim.driver_add(changed, INTERNAL);
    let routes = Routes { ports: PORTS_RESET, is_muxed: false, owner: 0 };
    let wiring = Wiring::default();
    wiring.set(&routes);

    let interfaces = ["OCTOSPI1".to_owned(), "OCTOSPI2".to_owned()];
    let ports = [1, 2].map(|port| format!("{}_P{port}", description.name));
    // What the interfaces put out, and what comes in on the ports.
    let sources: [Nets; 2] = interfaces.each_ref().map(|name| {
        Function::ALL.map(|function| Some(cx.signal(&format!("{name}_{}", function.name()))))
    });
    let inputs: [Nets; 2] = ports.each_ref().map(|name| {
        Function::ALL.map(|function| {
            let signal = input_signal(&format!("{name}_{}", function.name()));
            function.is_input().then(|| cx.signal(&signal))
        })
    });
    for function in Function::ALL {
        for (port, name) in ports.iter().enumerate() {
            let output = cx.signal(&format!("{name}_{}", function.name()));
            let driver = cx.sim.driver_add(output, INTERNAL);
            let wiring = wiring.clone();
            let source = move || {
                let (index, source) = wiring.get().source(port, function)?;
                sources[index][source.at()]
            };
            cx.sim.spawn(move |cx| pass_on(cx, changed, source, driver));
        }
        for (index, name) in interfaces.iter().enumerate().filter(|_| function.is_input()) {
            let input = cx.signal(&input_signal(&format!("{name}_{}", function.name())));
            let driver = cx.sim.driver_add(input, INTERNAL);
            let wiring = wiring.clone();
            let source = move || {
                let (port, source) = wiring.get().sink(index, function)?;
                inputs[port][source.at()]
            };
            cx.sim.spawn(move |cx| pass_on(cx, changed, source, driver));
        }
    }

    let gate = cx.gate(&description.name);
    cx.shared.u5.octospim = Some(Box::new(State {
        gate,
        wiring,
        routes,
        changed: (changed, driver),
        is_told: false,
        enabled: [false; 2],
        owner: None,
        waiting: [false; 2],
        left_at: Time::ZERO,
        switching: 1,
    }));
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate,
        cr: 0,
        ports: PORTS_RESET,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Pass the level of the net that `source` gives on to `driver`, until
/// `changed` has it ask again.
async fn pass_on(cx: TaskCx, changed: NetId, source: impl Fn() -> Option<NetId>, driver: DriverId) {
    let mut driven = Drive::HighZ;
    loop {
        let rerouted = cx.changed(changed);
        let source = source();
        let moved = source.map(|net| cx.changed(net));
        let drive = source.map_or(Drive::HighZ, |net| passed(cx.level(net)));
        if std::mem::replace(&mut driven, drive) != drive {
            cx.drive(driver, drive);
        }
        first([rerouted].into_iter().chain(moved)).await;
    }
}

#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    cr: u32,
    ports: [u32; 2],
}

/// Connect everything as after a reset. The OCTOSPIs say that they are off as
/// they start. The rest is in the writes.
async fn behaviour(cx: Cx<Regs>) {
    cx.access(|_, bus| with(bus, State::reset));
    pending::<()>().await;
}

impl Regs {
    fn register_set(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let (register, bits) = match offset {
            reg::CR => (&mut self.cr, MUXEN | REQ2ACK_TIME),
            reg::P1CR => (&mut self.ports[0], PORT_BITS),
            reg::P2CR => (&mut self.ports[1], PORT_BITS),
            _ => return Err(self.names.no_model(offset)),
        };
        if value & !bits != 0 {
            return refused("a reserved bit of an OCTOSPIM register");
        }
        *register = value;
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = access(self.gate, addr - self.base, size, cx)?;
        match offset {
            reg::CR => Ok(self.cr),
            reg::P1CR => Ok(self.ports[0]),
            reg::P2CR => Ok(self.ports[1]),
            _ => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = access(self.gate, addr - self.base, size, cx)?;
        let old = (self.cr, self.ports);
        self.register_set(offset, value)?;
        if (self.cr, self.ports) == old {
            return Ok(());
        }
        let (cr, ports) = (self.cr, self.ports);
        let is_enabled = with(cx, |state| {
            state.routes.ports = ports;
            state.routes.is_muxed = cr & MUXEN != 0;
            // "The value is the number of OCTOSPI clock cycles - 1".
            state.switching = u64::from((cr & REQ2ACK_TIME) >> REQ2ACK_TIME.trailing_zeros()) + 1;
            state.tell();
            state.enabled != [false; 2]
        });
        if is_enabled == Some(true) {
            // Section 29.4.3: "The OCTOSPIM configuration can be changed only
            // when all OCTOSPIs are disabled."
            return undefined("a change of the OCTOSPIM's registers while an OCTOSPI is enabled");
        }
        Ok(())
    }
}

/// The offset of a register that an access of `size` at `offset` is to.
fn access(gate: Gate, offset: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
    if !gate.is_on(cx) {
        return refused("the OCTOSPIM with its clock disabled in RCC");
    }
    if size != Size::Word {
        return refused("an access to an OCTOSPIM register that is not of a word");
    }
    Ok(offset)
}

impl Registers for Regs {
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let is_change = (self.cr, self.ports) != (initial.cr, initial.ports);
        let is_enabled = with(cx, |state| {
            state.reset();
            state.enabled != [false; 2]
        });
        self.clone_from(initial);
        if is_change && is_enabled == Some(true) {
            return undefined("a reset of the OCTOSPIM while an OCTOSPI is enabled");
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
