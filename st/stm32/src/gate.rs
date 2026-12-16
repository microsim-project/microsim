//! Clock gates: the RCC enable bits, which RCC sets and the peripheral
//! behind each one checks. The chip owns them, in [`crate::Shared`].

use microsim_core::peripheral::BusCx;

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

/// The state of every gate of a chip.
#[derive(Clone, Debug, Default)]
pub struct Gates {
    on: Vec<bool>,
    /// Whether the peripheral behind each gate is running.
    held: Vec<bool>,
}

impl Gates {
    /// A new gate, open or closed.
    pub fn add(&mut self, on: bool) -> Gate {
        self.on.push(on);
        self.held.push(false);
        Gate(Some(self.on.len() - 1))
    }

    pub fn is_on(&self, gate: Gate) -> bool {
        gate.0.is_none_or(|index| self.on[index])
    }

    /// Open or close a gate. Panics for [`Gate::ALWAYS_ON`].
    pub fn set(&mut self, gate: Gate, on: bool) {
        let index = gate.0.expect("a gate that is always on has no switch");
        self.on[index] = on;
    }

    /// The peripheral behind `gate` starts or stops running. While it runs,
    /// its gate stays open: RCC refuses to close it, as the model would go
    /// on running without its clock.
    pub fn hold(&mut self, gate: Gate, running: bool) {
        if let Some(index) = gate.0 {
            self.held[index] = running;
        }
    }

    /// Whether the peripheral behind `gate` is running.
    pub fn is_held(&self, gate: Gate) -> bool {
        gate.0.is_some_and(|index| self.held[index])
    }
}
