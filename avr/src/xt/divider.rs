//! The prescaler of a timer: a counter of the peripherals' clock that stands
//! still while the timer does, and that keeps its count then.
//!
//! No document says that it does. In Microchip's simulator, a timer that is
//! stopped and started again goes on where its prescaler stood.
// TODO: measure on an ATtiny1614 whether the prescaler of TCA0 is reset.

/// The most that a prescaler divides by.
const LONGEST: u64 = 1024;

/// A prescaler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Divider {
    /// The cycle at which it was 0, while it runs.
    origin: u64,
    /// Its count, while it stands still.
    held: Option<u64>,
    /// What it divides by, as a power of two.
    shift: u32,
}

impl Default for Divider {
    fn default() -> Divider {
        Divider { origin: 0, held: Some(0), shift: 0 }
    }
}

impl Divider {
    /// Run from the cycle `at` on, or stand still.
    pub fn run(&mut self, runs: bool, at: u64) {
        match (runs, self.held) {
            (true, Some(held)) => {
                self.origin = at.wrapping_sub(held);
                self.held = None;
            }
            (false, None) => self.held = Some(at.wrapping_sub(self.origin) % LONGEST),
            _ => {}
        }
    }

    /// Divide by the power `shift` of two.
    pub fn divide(&mut self, shift: u32) {
        self.shift = shift;
    }

    /// The cycles of a tick.
    pub fn period(&self) -> u64 {
        1 << self.shift
    }

    /// The ticks up to the cycle `at`.
    fn count(&self, at: u64) -> u64 {
        at.wrapping_sub(self.origin) >> self.shift
    }

    /// The ticks after the cycle `from` and up to `to`.
    pub fn ticks(&self, from: u64, to: u64) -> u64 {
        if self.held.is_some() || to <= from {
            return 0;
        }
        self.count(to) - self.count(from)
    }

    /// The cycle of the tick that is the `n`th after the cycle `from`, unless
    /// it stands still.
    pub fn tick(&self, from: u64, n: u64) -> Option<u64> {
        let after = (self.count(from) + n) << self.shift;
        self.held.is_none().then(|| self.origin.wrapping_add(after))
    }
}

#[cfg(test)]
mod tests {
    use super::Divider;

    #[test]
    fn a_divider_ticks_a_period_after_it_starts() {
        let mut divider = Divider::default();
        divider.divide(2);
        assert_eq!((divider.ticks(0, 100), divider.tick(0, 1)), (0, None));
        divider.run(true, 10);
        assert_eq!(divider.tick(10, 1), Some(14));
        assert_eq!((divider.ticks(10, 13), divider.ticks(10, 14)), (0, 1));
        assert_eq!((divider.ticks(10, 30), divider.tick(14, 2)), (5, Some(22)));
    }

    #[test]
    fn a_divider_that_was_stopped_goes_on_where_it_stood() {
        let mut divider = Divider::default();
        divider.divide(3);
        divider.run(true, 10);
        divider.run(false, 15);
        assert_eq!(divider.ticks(15, 90), 0);
        divider.run(true, 100);
        assert_eq!(divider.tick(100, 1), Some(103));
    }
}
