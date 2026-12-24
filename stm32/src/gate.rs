//! Clock gates: the RCC enable bits, which RCC sets and the peripheral
//! behind each one checks. The chip owns them, in [`crate::Shared`].
//!
//! The gate of a peripheral whose model can stand still is a clock domain,
//! which RCC opens and closes with it: see [`crate::Family::freezes`]. The
//! peripheral holds where it was behind a closed gate, and says what that does
//! to it with a [`Hold`]. Any other peripheral keeps its gate open while it
//! runs.
//!
//! A timer that SYSCLK clocks, by an erratum of the G071's revision B, has an
//! oscillator domain instead, which follows SYSCLK: see [`sysclk`]. RCC starts
//! and stops it as the gate opens and closes, and as Stop mode stops SYSCLK.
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
}

/// Whether the model of a `kind` of peripheral of the STM32 stands still
/// without its clock.
pub fn freezes(kind: &str) -> bool {
    let others = ["usart", "lpuart", "spi", "i2c", "lptim", "dma", "gpdma", "lpdma", "adc"];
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
}

/// The clock domain behind a gate.
#[derive(Clone, Copy, Debug)]
enum Domain {
    /// Gated from the chip's clock.
    Gated(DomainId),
    /// An oscillator that runs at SYSCLK while the gate is open.
    Sysclk(DomainId),
}

/// The state of every gate of a chip.
#[derive(Clone, Debug, Default)]
pub struct Gates(Vec<State>);

impl Gates {
    /// A new gate, open or closed.
    pub fn add(&mut self, on: bool) -> Gate {
        self.0.push(State { on, opened: None, openings: 0, hold: Hold::Idle, domain: None });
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
    pub fn set_domain(&mut self, gate: Gate, domain: DomainId) {
        self.0[Gates::index(gate)].domain = Some(Domain::Gated(domain));
    }

    /// Have `gate` start and stop the oscillator `domain`, which runs at
    /// SYSCLK: see [`sysclk`]. Panics for [`Gate::ALWAYS_ON`].
    pub fn set_sysclk_domain(&mut self, gate: Gate, domain: DomainId) {
        self.0[Gates::index(gate)].domain = Some(Domain::Sysclk(domain));
    }

    /// The oscillators that run at SYSCLK, by their gates, and whether those
    /// are open.
    pub fn sysclk_domains(&self) -> Vec<(DomainId, bool)> {
        let domains = self.0.iter().filter_map(|state| match state.domain {
            Some(Domain::Sysclk(domain)) => Some((domain, state.on)),
            _ => None,
        });
        domains.collect()
    }

    fn index(gate: Gate) -> usize {
        gate.0.expect("a gate that is always on has no switch")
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

    /// How often RCC has opened `gate`, so that the peripheral behind it can
    /// tell that it had no clock for a while.
    pub fn openings(&self, gate: Gate) -> u64 {
        gate.0.map_or(0, |index| self.0[index].openings)
    }

    /// PCLK's divider has changed: see [`Gates::opened`].
    pub fn pclk_changed(&mut self) {
        self.0.iter_mut().for_each(|state| state.opened = None);
    }

    /// The peripheral behind `gate` starts or stops running. While it runs,
    /// its gate stays open: RCC refuses to close it, as the model would go
    /// on running without its clock.
    pub fn hold(&mut self, gate: Gate, running: bool) {
        self.set_hold(gate, if running { Hold::Unstoppable(RUNNING) } else { Hold::Idle });
    }

    /// Closing `gate` does `hold` to the peripheral behind it from now on.
    pub fn set_hold(&mut self, gate: Gate, hold: Hold) {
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
            Some(Domain::Sysclk(_)) if cx.shared::<Shared>().sysclk_stopped => {}
            Some(Domain::Sysclk(domain)) if on => {
                let source = sysclk(cx.shared::<Shared>().hpre, cx.clock.hz(), cx.time());
                cx.switch_oscillator(domain, source);
            }
            Some(Domain::Sysclk(domain)) => cx.stop_oscillator(domain),
            None => {}
        }
    }
    Ok(())
}

/// Run the oscillators at SYSCLK whose gates are open from `source`, unless
/// Stop mode stops them.
pub fn follow_sysclk(source: OscillatorSource, cx: &mut BusCx) {
    if cx.shared::<Shared>().sysclk_stopped {
        return;
    }
    for (domain, on) in cx.shared::<Shared>().gates.sysclk_domains() {
        if on {
            cx.switch_oscillator(domain, source);
        }
    }
}

/// Stop the oscillators at SYSCLK as Stop mode stops SYSCLK, or start those
/// whose gates are open as it starts again, from the chip's edge being
/// processed.
pub fn stop_sysclk(stopped: bool, cx: &mut BusCx) {
    if stopped {
        for (domain, on) in cx.shared::<Shared>().gates.sysclk_domains() {
            if on {
                cx.stop_oscillator(domain);
            }
        }
    }
    cx.shared_mut::<Shared>().sysclk_stopped = stopped;
    if !stopped {
        let source = sysclk(cx.shared::<Shared>().hpre, cx.clock.hz(), cx.time());
        follow_sysclk(source, cx);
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
