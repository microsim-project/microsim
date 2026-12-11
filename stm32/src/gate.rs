//! Clock gates: an RCC enable bit, shared with the peripheral it clocks.

use std::cell::Cell;
use std::rc::Rc;

#[derive(Clone, Debug)]
pub struct Gate(Rc<Cell<bool>>);

impl Gate {
    /// A gate that starts closed, as most are after reset.
    pub fn off() -> Gate {
        Gate(Rc::new(Cell::new(false)))
    }

    /// For a peripheral that is always clocked.
    pub fn always_on() -> Gate {
        Gate(Rc::new(Cell::new(true)))
    }

    pub fn is_on(&self) -> bool {
        self.0.get()
    }

    pub fn set(&self, on: bool) {
        self.0.set(on);
    }
}
