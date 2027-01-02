//! Clock gates: the RCC enable bits, which RCC sets and the peripheral
//! behind each one checks. The chip owns them, in [`crate::Shared`].
//!
//! The gate of a peripheral whose model can stand still is a clock domain,
//! which RCC opens and closes with it: see [`crate::Family::freezes`]. The
//! peripheral holds where it was behind a closed gate, and says what that does
//! to it with a [`Hold`]. Any other peripheral keeps its gate open while it
//! runs.
//!
//! A timer with a clock other than HCLK's edges has an oscillator domain
//! instead, which RCC starts and stops as the gate opens and closes, and as
//! Stop mode stops the clocks. One that SYSCLK clocks, by an erratum of the
//! G071's revision B, follows SYSCLK: see [`sysclk`]. One whose clock RCC_CCIPR
//! selects runs at the [`Kernel`] that RCC tells it: see [`select`].
// TODO: give the other peripherals a domain too.

use microsim_core::PeripheralFault;
use microsim_core::chip::{DomainId, OscillatorSource};
use microsim_core::finding::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use crate::Shared;

/// A peripheral's clock gate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gate(Option<usize>);

impl Gate {
    /// For a peripheral that is always clocked.
    pub const ALWAYS_ON: Gate = Gate(None);

    /// Whether the peripheral is clocked, as the chip's gates say.
    pub fn is_on(self, cx: &mut BusCx) -> bool {
        cx.shared::<Shared>().gates.is_on(self)
    }

    /// Refuse a write to the peripheral while its kernel clock is off, as Stop
    /// mode may leave it.
    pub fn kernel_check(self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if cx.shared::<Shared>().gates.kernel(self) == Some(Kernel::Off) {
            return Err(PeripheralFault::Unmodelled {
                what: "a write to a peripheral whose kernel clock is off since Stop mode",
            });
        }
        Ok(())
    }
}

/// Whether the model of a `kind` of peripheral of the STM32 stands still
/// without its clock.
pub fn freezes(kind: &str) -> bool {
    let others = [
        "usart", "lpuart", "spi", "hspi", "octospi", "sdmmc", "fdcan", "i2c", "lptim", "dma",
        "gpdma", "lpdma", "dma2d", "fsmc", "adc", "rng", "pka", "sai", "adf", "mdf", "gfxmmu",
        "ltdc",
    ];
    kind.starts_with("tim") || others.contains(&kind)
}

/// What closing the gate of a peripheral does to it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Hold {
    /// It is idle, and waits for its clock.
    #[default]
    Idle,
    /// It is at work, and stands still where it was until its clock runs again.
    /// That is a finding, which names the peripheral as `"a timer"` does.
    Working(&'static str),
    /// The model does not cover what it does without its clock. Closing the
    /// gate is this fault.
    Unstoppable(&'static str),
}

/// The fault of closing the gate of a peripheral that goes on running.
const RUNNING: &str = "stopping the clock of a peripheral that is running";

/// The state of a gate.
#[derive(Clone, Copy, Debug)]
struct State {
    on: bool,
    /// The cycle at which it opened, while PCLK is divided as it was then.
    opened: Option<u64>,
    /// How often it opened.
    openings: u64,
    hold: Hold,
    domain: Option<Domain>,
    in_stop: InStop,
    /// The peripheral has its kernel clock in Stop mode.
    clocked_in_stop: bool,
}

/// What a peripheral does with its kernel clock in Stop mode, on a chip with
/// peripherals that ask for it there.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct InStop {
    /// It works there, if it has its clock.
    pub works: bool,
    /// It counts its clock while it does not ask for it too.
    pub counts: bool,
    /// Since when it has asked for its clock, while it does.
    pub asks: Option<Time>,
    /// Since when it has asked for the bus clocks, while it does.
    pub asks_bus: Option<Time>,
}

/// Tell `gate` that closing it does `hold` to the peripheral behind it from now
/// on, if it was told something else before.
///
/// Borrowing what is shared to change it has other peripherals polled.
pub fn hold_tell(gate: Gate, hold: Hold, cx: &mut BusCx) {
    if cx.shared::<Shared>().gates.told(gate).is_some_and(|told| told != hold) {
        cx.shared_mut::<Shared>().gates.hold_set(gate, hold);
    }
}

/// Tell the gate that the peripheral behind it does `new` in Stop mode, if that
/// is not what it was `told`.
pub fn in_stop_tell(gate: Gate, told: &mut InStop, new: InStop, cx: &mut BusCx) {
    if std::mem::replace(told, new) != new {
        cx.shared_mut::<Shared>().gates.in_stop_set(gate, new);
    }
}

/// Whether the clock of the peripheral being polled is off or starts: it has no
/// edge at this time or after it.
pub fn is_unclocked(cx: &BusCx) -> bool {
    cx.clock.time_of_edge(cx.cycle) < cx.time()
}

/// The clock domain behind a gate.
#[derive(Clone, Copy, Debug)]
enum Domain {
    /// Gated from the chip's clock.
    Gated(DomainId),
    /// An oscillator that runs at `kernel` while the gate is open.
    Oscillator { id: DomainId, kernel: Kernel },
}

/// The clock of a peripheral in an oscillator domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kernel {
    /// PCLK, or TIMPCLK for a timer: the chip's clock, of which the peripheral
    /// counts the cycles that PCLK's divider gives.
    Pclk,
    /// SYSCLK, whose every cycle the peripheral counts.
    Sysclk,
    /// A clock of its own, whose every cycle the peripheral counts.
    Own(OscillatorSource),
    /// A clock of its own that is off. The peripheral waits for it.
    Off,
}

/// The state of every gate of a chip.
#[derive(Clone, Debug, Default)]
pub struct Gates(Vec<State>);

impl Gates {
    /// A new gate, open or closed.
    pub fn add(&mut self, on: bool) -> Gate {
        self.0.push(State {
            on,
            opened: None,
            openings: 0,
            hold: Hold::Idle,
            domain: None,
            in_stop: InStop::default(),
            clocked_in_stop: false,
        });
        Gate(Some(self.0.len() - 1))
    }

    pub fn is_on(&self, gate: Gate) -> bool {
        gate.0.is_none_or(|index| self.0[index].on)
    }

    /// Open or close a gate, but not its clock domain, and without the cycle
    /// for [`Gates::opened`]: see [`switch`]. Panics for [`Gate::ALWAYS_ON`].
    pub fn set(&mut self, gate: Gate, on: bool) {
        let state = &mut self.0[Gates::index(gate)];
        (state.on, state.opened) = (on, None);
    }

    /// Have `gate` stop and start the clock of `domain`. Panics for
    /// [`Gate::ALWAYS_ON`].
    pub fn domain_set(&mut self, gate: Gate, domain: DomainId) {
        self.0[Gates::index(gate)].domain = Some(Domain::Gated(domain));
    }

    /// Have `gate` start and stop the oscillator `domain`, which runs at
    /// `kernel` until RCC selects another: see [`select`]. Panics for
    /// [`Gate::ALWAYS_ON`].
    pub fn oscillator_set(&mut self, gate: Gate, domain: DomainId, kernel: Kernel) {
        self.0[Gates::index(gate)].domain = Some(Domain::Oscillator { id: domain, kernel });
    }

    /// The peripheral behind `gate` does `in_stop` in Stop mode from now on.
    pub fn in_stop_set(&mut self, gate: Gate, in_stop: InStop) {
        self.0[Gates::index(gate)].in_stop = in_stop;
    }

    /// What the peripheral behind `gate` does in Stop mode.
    pub fn in_stop(&self, gate: Gate) -> InStop {
        gate.0.map_or_else(InStop::default, |index| self.0[index].in_stop)
    }

    /// Since when a peripheral has asked for the bus clocks in Stop mode, if
    /// one does.
    pub fn bus_asked(&self) -> Option<Time> {
        self.0.iter().filter_map(|state| state.in_stop.asks_bus).min()
    }

    /// The oscillators behind gates, and whether those are open.
    pub fn oscillators(&self) -> Vec<(DomainId, bool)> {
        let domains = self.0.iter().filter_map(|state| match state.domain {
            Some(Domain::Oscillator { id, .. }) => Some((id, state.on)),
            _ => None,
        });
        domains.collect()
    }

    /// Whether the peripheral behind `gate` counts each cycle of its clock
    /// domain, an oscillator that runs at SYSCLK or at a clock of its own,
    /// rather than the cycles of a PCLK the chip's clock divides.
    pub fn on_own_clock(&self, gate: Gate) -> bool {
        let domain = gate.0.and_then(|index| self.0[index].domain);
        matches!(domain, Some(Domain::Oscillator { kernel, .. }) if kernel != Kernel::Pclk)
    }

    /// Have the oscillator behind `gate` run at `kernel` once it starts.
    /// Panics for a gate without one.
    pub fn kernel_set(&mut self, gate: Gate, new: Kernel) {
        match &mut self.0[Gates::index(gate)].domain {
            Some(Domain::Oscillator { kernel, .. }) => *kernel = new,
            _ => panic!("a gate without an oscillator"),
        }
    }

    fn index(gate: Gate) -> usize {
        gate.0.expect("a gate that is always on has no switch")
    }

    /// What the oscillator behind `gate` runs at, if it has one.
    pub fn kernel(&self, gate: Gate) -> Option<Kernel> {
        match self.0[gate.0?].domain? {
            Domain::Oscillator { kernel, .. } => Some(kernel),
            Domain::Gated(_) => None,
        }
    }

    /// The cycle at which RCC opened `gate`, from which the peripheral behind
    /// it has had its clock.
    ///
    /// `None` for a gate that is closed or was never closed, and after a change
    /// of PCLK's divider, when the cycles since do not tell how many PCLK has
    /// had.
    pub fn opened(&self, gate: Gate) -> Option<u64> {
        self.0[gate.0?].opened
    }

    /// The peripheral behind `gate` was reset alone at `cycle`, from which on
    /// it counts its clock, as if RCC had opened the gate then.
    pub fn restarted(&mut self, gate: Gate, cycle: u64) {
        if let Some(index) = gate.0 {
            self.0[index].opened = self.0[index].on.then_some(cycle);
        }
    }

    /// How often RCC has opened `gate`, so that the peripheral behind it can
    /// tell that it had no clock for a while.
    pub fn openings(&self, gate: Gate) -> u64 {
        gate.0.map_or(0, |index| self.0[index].openings)
    }

    /// PCLK's divider has changed: see [`Gates::opened`].
    pub fn pclk_changed(&mut self) {
        self.0.iter_mut().for_each(|state| state.opened = None);
    }

    /// What closing `gate` does to the peripheral behind it, as that last said,
    /// if the gate can close.
    fn told(&self, gate: Gate) -> Option<Hold> {
        gate.0.map(|index| self.0[index].hold)
    }

    /// The peripheral behind `gate` starts or stops running. While it runs,
    /// its gate stays open: RCC refuses to close it, as the model would go
    /// on running without its clock.
    pub fn hold(&mut self, gate: Gate, running: bool) {
        self.hold_set(gate, if running { Hold::Unstoppable(RUNNING) } else { Hold::Idle });
    }

    /// Closing `gate` does `hold` to the peripheral behind it from now on.
    pub fn hold_set(&mut self, gate: Gate, hold: Hold) {
        if let Some(index) = gate.0 {
            self.0[index].hold = hold;
        }
    }

    /// Whether the peripheral behind `gate` is running.
    pub fn is_held(&self, gate: Gate) -> bool {
        gate.0.is_some_and(|index| self.0[index].hold != Hold::Idle)
    }
}

/// Open or close `gates` as RCC's enable bits say, from the next edge on for
/// one with a clock domain. None of them changes if one cannot close.
pub fn switch(gates: &[(Gate, bool)], cx: &mut BusCx) -> Result<(), PeripheralFault> {
    let states = &cx.shared::<Shared>().gates.0;
    let changed: Vec<_> = gates
        .iter()
        .map(|&(gate, on)| (Gates::index(gate), on))
        .filter(|&(index, on)| states[index].on != on)
        .map(|(index, on)| (index, on, states[index]))
        .collect();
    for (.., on, state) in &changed {
        match (on, state.hold) {
            (false, Hold::Unstoppable(what)) => return Err(PeripheralFault::Unmodelled { what }),
            // Nothing would stop it.
            (false, Hold::Working(_)) if state.domain.is_none() => {
                return Err(PeripheralFault::Unmodelled { what: RUNNING });
            }
            _ => {}
        }
    }
    for (index, on, state) in changed {
        if let (false, Hold::Working(name)) = (on, state.hold) {
            cx.report(Finding::clock_stopped(cx.time(), name));
        }
        let opened = on.then_some(cx.cycle);
        let state = &mut cx.shared_mut::<Shared>().gates.0[index];
        (state.on, state.opened) = (on, opened);
        state.openings += u64::from(on);
        let domain = state.domain;
        match domain {
            Some(Domain::Gated(domain)) => cx.gate(domain, on),
            Some(Domain::Oscillator { .. }) if cx.shared::<Shared>().oscillators_stopped => {}
            Some(Domain::Oscillator { id, kernel }) if on => run(id, kernel, cx),
            Some(Domain::Oscillator { id, .. }) => cx.oscillator_stop(id),
            None => {}
        }
    }
    Ok(())
}

/// Run the oscillator `id` at `kernel`, or stop it if that is off.
fn run(id: DomainId, kernel: Kernel, cx: &mut BusCx) {
    let source = match kernel {
        Kernel::Pclk => OscillatorSource::Chip,
        Kernel::Sysclk => cx.shared::<Shared>().sysclk,
        Kernel::Own(source) => source,
        Kernel::Off => return cx.oscillator_stop(id),
    };
    cx.oscillator_switch(id, source);
}

/// Start the oscillators of the open gates whose kernels `starts` picks,
/// unless Stop mode stops them.
fn start(starts: impl Fn(Kernel) -> bool, cx: &mut BusCx) {
    let shared = cx.shared::<Shared>();
    if shared.oscillators_stopped {
        return;
    }
    let gates = shared.gates.0.iter().filter(|state| state.on && !state.clocked_in_stop);
    let started = gates.filter_map(|state| match state.domain {
        Some(Domain::Oscillator { id, kernel }) if starts(kernel) => Some((id, kernel)),
        _ => None,
    });
    for (id, kernel) in started.collect::<Vec<_>>() {
        run(id, kernel, cx);
    }
}

/// Run the oscillators at SYSCLK from `source`, those whose gates are open
/// at once, unless Stop mode stops them.
pub fn sysclk_follow(source: OscillatorSource, cx: &mut BusCx) {
    cx.shared_mut::<Shared>().sysclk = source;
    start(|kernel| kernel == Kernel::Sysclk, cx);
}

/// Run the oscillator behind `gate` at `kernel`, at once if the gate is
/// open, unless Stop mode stops it. Panics for a gate without one.
pub fn select(gate: Gate, kernel: Kernel, cx: &mut BusCx) {
    cx.shared_mut::<Shared>().gates.kernel_set(gate, kernel);
    let state = cx.shared::<Shared>().gates.0[Gates::index(gate)];
    if let (true, false, Some(Domain::Oscillator { id, .. })) =
        (state.on, cx.shared::<Shared>().oscillators_stopped, state.domain)
    {
        run(id, kernel, cx);
    }
}

/// Give the peripheral behind `gate` its kernel clock in Stop mode, or stop
/// that with `None`. Panics for a gate without an oscillator.
pub fn clock_in_stop(gate: Gate, clock: Option<Kernel>, cx: &mut BusCx) {
    let shared = cx.shared::<Shared>();
    let (state, stopped) = (shared.gates.0[Gates::index(gate)], shared.oscillators_stopped);
    let Some(Domain::Oscillator { id, kernel: old }) = state.domain else {
        panic!("a gate without an oscillator")
    };
    let kernel = clock.unwrap_or(old);
    let is_clocked = clock.is_some();
    if (state.clocked_in_stop, old) == (is_clocked, kernel) {
        return;
    }
    let gates = &mut cx.shared_mut::<Shared>().gates;
    gates.kernel_set(gate, kernel);
    gates.0[Gates::index(gate)].clocked_in_stop = is_clocked;
    if is_clocked {
        run(id, kernel, cx);
    } else if stopped {
        cx.oscillator_stop(id);
    }
}

/// Stop the oscillators behind gates as Stop mode stops the clocks, but for
/// those of [`clock_in_stop`], or start those whose gates are open as they
/// start again, from the chip's edge being processed.
pub fn oscillators_stop(stopped: bool, cx: &mut BusCx) {
    cx.shared_mut::<Shared>().oscillators_stopped = stopped;
    if stopped {
        let gates = cx.shared::<Shared>().gates.0.iter();
        let running = gates.filter(|state| state.on && !state.clocked_in_stop);
        let domains = running.filter_map(|state| match state.domain {
            Some(Domain::Oscillator { id, .. }) => Some(id),
            _ => None,
        });
        for domain in domains.collect::<Vec<_>>() {
            cx.oscillator_stop(domain);
        }
        return;
    }
    // SYSCLK starts again with the chip's clock.
    let sysclk = sysclk(cx.shared::<Shared>().hpre, cx.clock.hz(), cx.time());
    cx.shared_mut::<Shared>().sysclk = sysclk;
    start(|_| true, cx);
    for state in &mut cx.shared_mut::<Shared>().gates.0 {
        state.clocked_in_stop = false;
    }
}

/// SYSCLK, as the source of an oscillator domain.
///
/// With an AHB prescaler of `hpre` and HCLK at `hclk_hz` with an edge at
/// `edge`, that is the chip's own clock if they are the same, and a clock of
/// `hpre` edges for each of HCLK's otherwise.
pub fn sysclk(hpre: u64, hclk_hz: u64, edge: Time) -> OscillatorSource {
    if hpre == 1 {
        OscillatorSource::Chip
    } else {
        OscillatorSource::Phased { hz: hclk_hz * hpre, phase: edge, lead: None }
    }
}

#[cfg(all(test, feature = "stm32c0"))]
mod tests {
    use microsim_arm::Config;
    use microsim_arm::mcu::Builder;
    use microsim_core::sim::{Clock, Sim};

    use super::*;
    use crate::{Context, Family, GateDescription};

    /// Other peripherals are polled only when a gate is told something new.
    #[test]
    fn a_gate_that_is_told_what_it_knows_changes_nothing_shared() {
        let mut sim = Sim::new();
        let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
        let gates =
            [GateDescription { register: 0x34, bit: 0, peripheral: "I2C1".into(), reset: true }];
        let mut chip = sim.component_build("U1", None);
        let context = Context::new(
            &mut chip,
            &mut builder,
            Family::C0,
            &gates,
            (crate::hsi::TEST, crate::lsi::TEST),
        );
        let gate = context.gate("I2C1");
        let mut shared = context.shared;
        let (clock, mut effects) = (Clock::new(1_000_000), vec![]);
        let mut cx = BusCx::new(1, sim.nets(), &clock, &mut effects).with_shared(&mut shared);
        let working = Hold::Working("an I2C controller");
        for (hold, changes) in
            [(Hold::Idle, false), (working, true), (working, false), (Hold::Idle, true)]
        {
            hold_tell(gate, hold, &mut cx);
            assert_eq!(cx.shared_changed_take(), changes, "{hold:?}");
            assert_eq!(cx.shared::<Shared>().gates.told(gate), Some(hold));
        }
        hold_tell(Gate::ALWAYS_ON, working, &mut cx);
        assert!(!cx.shared_changed_take(), "it never closes");
    }
}
