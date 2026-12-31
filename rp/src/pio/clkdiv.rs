//! The clock divider of a state machine: RP2040 datasheet section 3.5.5.
//!
//! "The clock divider redefines how many system clock periods are
//! considered to be 'one cycle', for execution purposes. It does this by
//! generating a clock enable signal". With SMx_CLKDIV's integer part `n`
//! and fractional part `f`, "The clock divider repeatedly counts down from
//! n, and emits an enable pulse when it reaches 1", and "maintains a
//! running total of the fractional value from each division period, and
//! every time this value wraps through 1, the integer divisor is increased
//! by one for the next division period" (figures 46 and 47).
//!
//! So the period that follows a pulse is `n` cycles, or `n + 1` if adding
//! `f` to the running total at that pulse wrapped it. In figure 47, with a
//! divisor of 2.5, the periods are 2, 3, 2, 3. Pulse `m` after one with
//! the running total `a` comes `floor((m * (256 n + f) + a) / 256)` cycles
//! after it, which [`Divider`] works out at once rather than pulse by
//! pulse, so that a slow state machine is not stepped through the cycles
//! between its pulses.

/// SMx_CLKDIV's fields (table 390).
const INT: u32 = 16;
const FRAC: u32 = 8;

/// The divisor of `clkdiv`, in 256ths: "Effective frequency is
/// sysclk/(int + frac/256). Value of 0 is interpreted as 65536" (table
/// 390).
fn divisor(clkdiv: u32) -> u64 {
    let int = match clkdiv >> INT {
        0 => 1 << 16,
        int => u64::from(int),
    };
    int << 8 | u64::from(clkdiv >> FRAC & 0xFF)
}

/// A clock divider: its next enable pulse, and the running total of the
/// fractional parts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Divider {
    next: u64,
    total: u8,
}

impl Divider {
    /// A divider restarted at `cycle`: "Restart a state machine's clock
    /// divider from an initial phase of 0" (table 377). In figures 45 to
    /// 47, the clock enable is high in the first cycle.
    // TODO: check on hardware in which cycle the first pulse after
    // CLKDIV_RESTART comes. The model has it in the cycle of the restart.
    pub fn restarted(cycle: u64) -> Divider {
        Divider { next: cycle, total: 0 }
    }

    /// The first pulse at `cycle` or after, with the divisor `clkdiv`.
    pub fn next(&mut self, cycle: u64, clkdiv: u32) -> u64 {
        if self.next < cycle {
            let (divisor, total) = (divisor(clkdiv), u64::from(self.total));
            // The pulses come `floor((m * divisor + total) / 256)` cycles
            // after `self.next`: the first that is `cycle` or after.
            let after = 256 * (cycle - self.next);
            let pulses = after.saturating_sub(total).div_ceil(divisor);
            let ahead = pulses * divisor + total;
            self.next += ahead >> 8;
            self.total = ahead as u8;
        }
        self.next
    }

    /// Whether the divider pulses in `cycle`, with the divisor `clkdiv`.
    pub fn pulses(&mut self, cycle: u64, clkdiv: u32) -> bool {
        self.next(cycle, clkdiv) == cycle
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use super::*;

    /// The cycles in 0 to `cycles` in which a divider restarted at 0
    /// pulses, with `clkdiv`.
    fn pulses(clkdiv: u32, cycles: u64) -> Vec<u64> {
        let mut divider = Divider::restarted(0);
        (0..cycles).filter(|&cycle| divider.pulses(cycle, clkdiv)).collect()
    }

    /// A divisor of 1 pulses in every cycle, an integer one every n cycles.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 3.5.5: "If the clock divisor
    /// is set to 1, the state machine runs on every cycle", and "an integer
    /// clock divisor of n will cause the state machine to run 1 cycle in every
    /// n". Figures 45 and 46.
    #[test]
    fn an_integer_divisor_pulses_every_n_cycles() {
        assert_eq!(pulses(1 << 16, 4), [0, 1, 2, 3]);
        assert_eq!(pulses(2 << 16, 8), [0, 2, 4, 6]);
        assert_eq!(pulses(3 << 16, 9), [0, 3, 6]);
    }

    /// A fractional divisor extends some periods by a cycle: 2.5 gives periods
    /// of 2, 3, 2, 3.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 3.5.5: "Fractional division
    /// will maintain a steady state division rate of n + f/256 [...] by
    /// selectively extending some division periods from n cycles to n + 1", and
    /// figure 47.
    #[test]
    fn a_fractional_divisor_extends_some_periods() {
        assert_eq!(pulses(2 << 16 | 0x80 << 8, 13), [0, 2, 5, 7, 10, 12]);
        // 1.25: every fourth period is 2.
        assert_eq!(pulses(1 << 16 | 0x40 << 8, 11), [0, 1, 2, 3, 5, 6, 7, 8, 10]);
    }

    /// An INT of 0 is a divisor of 65536.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 390: INT, "Value of 0 is
    /// interpreted as 65536".
    #[test]
    fn an_int_of_0_divides_by_65536() {
        let mut divider = Divider::restarted(0);
        assert_eq!(divider.next(1, 0), 65536);
        assert_eq!(divider.next(65537, 0), 2 * 65536);
    }

    /// Working out a pulse far ahead gives the same as going pulse by pulse.
    #[test]
    fn a_pulse_far_ahead_is_the_one_pulse_by_pulse_gives() {
        let clkdiv = 3 << 16 | 0x37 << 8;
        let mut stepped = Divider::restarted(5);
        let mut pulse = 5;
        for _ in 0..1000 {
            pulse = stepped.next(pulse + 1, clkdiv);
        }
        let mut jumped = Divider::restarted(5);
        assert_eq!(jumped.next(pulse - 2, clkdiv), pulse);
        assert_eq!(jumped, stepped);
    }
}
