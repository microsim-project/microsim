//! The ATmega16U4 and ATmega32U4's PLL, Atmel-7766J sections 6.9 and
//! 6.11.5 to 6.11.6.
//!
//! PLLCSR and PLLFRQ take an 8 MHz input from the clock switch or the RC
//! oscillator and lock it to a frequency of 40 to 96 MHz.
//!
//! The [`System`](crate::system::System) model holds it, as its input is
//! the clock switch's. Timer/Counter4 runs from its output, which the
//! system model shares with the timer as a [`TimerClock`]. USB is not
//! modelled.

use crate::clock_switch::ClockSwitch;
use crate::layout::ModelledRegister;
use microsim_core::PeripheralFault;
use microsim_core::sim::Time;

/// PLL control and status register, section 6.11.5. The ATmega328P has no
/// PLL, so the model knows its registers at the ATmega32U4's addresses.
pub const PLLCSR: u16 = 0x49;
/// PLL Input Prescaler: divides the input by 2 when set.
const PLLCSR_PINDIV: u8 = 1 << 4;
/// PLL Enable.
const PLLCSR_PLLE: u8 = 1 << 1;
/// PLL Lock Detector, read-only.
const PLLCSR_PLOCK: u8 = 1 << 0;

/// PLL frequency control register, section 6.11.6.
pub const PLLFRQ: u16 = 0x52;
/// PLL Input Multiplexer: the RC oscillator when set, the clock switch's
/// source through the PLL prescaler when clear.
const PLLFRQ_PINMUX: u8 = 1 << 7;
/// PLL Postcaler for High Speed Timer: Timer/Counter4's clock from the
/// PLL, disconnected while 0.
const PLLFRQ_PLLTM: u8 = 0b11 << 4;
const PLLFRQ_PLLTM_SHIFT: u8 = 4;
/// PLL Lock Frequency.
const PLLFRQ_PDIV: u8 = 0b1111;
/// PLLFRQ after a reset: PDIV 0100, 48 MHz.
const PLLFRQ_RESET: u8 = 0b0000_0100;

/// The frequency the PLL takes as its input, section 6.9.1: "nominally
/// 8MHz".
const INPUT_HZ: u64 = 8_000_000;

/// How long the PLL takes to lock after PLLE is set.
///
/// Section 6.11.5: "After the PLL is enabled, it takes about several ms for
/// the PLL to lock." Section 15.3.1 has firmware "Wait 100µs for PLL to
/// stabilize" and then poll PLOCK. The model takes 1 ms, past the wait of
/// section 15.3.1, so that firmware that does not poll PLOCK is not lucky.
// TODO: measure on hardware.
pub const LOCK_TIME: Time = Time::from_ms(1);

/// The clock Timer/Counter4 counts on, which PLLTM selects (Atmel-7766J
/// figure 15-2): CK, the system clock, or PCK, the PLL's output through its
/// postscaler.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TimerClock {
    /// PLLTM is 0: the synchronous mode of section 15.2.4.
    #[default]
    System,
    /// PLLTM is not 0: the asynchronous mode, on PCK. `None` while the PLL
    /// is disabled, as PCK does not run then.
    Pll(Option<Pck>),
}

/// The fast peripheral clock PCK, which runs from `from` at
/// `numerator / denominator` Hz.
///
/// Its edges are evenly spaced at that frequency. Section 6.11.6: the
/// division by 1.5 "will introduce some jitter in the clock, but keeping
/// the error null since the average duty cycle is 50%". Figure 6-7 has it
/// use both edges of the PLL's output, so that the jitter depends on that
/// clock's duty cycle, which the datasheet does not give. The model leaves
/// it out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pck {
    pub numerator: u64,
    pub denominator: u64,
    /// When PCK starts: as the PLL locks, or PLLTM is written after.
    pub from: Time,
}

/// Picoseconds in a second.
const PS_PER_SECOND: u128 = 1_000_000_000_000;

impl Pck {
    /// The edges of PCK after `from` up to and including `time`.
    pub fn edges_by(&self, time: Time) -> u64 {
        let Some(elapsed) = time.as_ps().checked_sub(self.from.as_ps()) else { return 0 };
        let edges = u128::from(elapsed) * u128::from(self.numerator)
            / (u128::from(self.denominator) * PS_PER_SECOND);
        edges as u64
    }

    /// The time of edge `edge`, the first after `from` being 1.
    pub fn time_of(&self, edge: u64) -> Time {
        let numerator = u128::from(self.numerator);
        let ps =
            (u128::from(edge) * u128::from(self.denominator) * PS_PER_SECOND).div_ceil(numerator);
        self.from + Time::from_ps(ps as u64)
    }

    /// Whether the system clock at `hz` is "lower than half of the PCK
    /// frequency", as section 15.2.4 asks.
    pub fn outruns(&self, hz: u64) -> bool {
        u128::from(hz) * 2 * u128::from(self.denominator) < u128::from(self.numerator)
    }
}

/// The PLL's registers and whether it has locked.
#[derive(Clone, Debug)]
pub(crate) struct Pll {
    /// PINDIV and PLLE.
    pllcsr: u8,
    pllfrq: u8,
    /// While PLLE is set: from when the PLL is locked.
    lock: Option<Time>,
    /// When PLLTM was last changed, which starts the postscaler.
    postscaled_from: Time,
}

impl Pll {
    /// The PLL's registers, which the system model has. Sections 6.11.5 and
    /// 6.11.6 give their values after reset.
    pub const REGISTERS: [ModelledRegister; 2] = [
        ModelledRegister { name: "PLLCSR", bytes: &[PLLCSR], reset: Some(0) },
        ModelledRegister { name: "PLLFRQ", bytes: &[PLLFRQ], reset: Some(PLLFRQ_RESET as u32) },
    ];

    /// The PLL after a reset, disabled.
    pub fn new() -> Self {
        Pll { pllcsr: 0, pllfrq: PLLFRQ_RESET, lock: None, postscaled_from: Time::ZERO }
    }

    /// Whether PLLE is set.
    pub fn enabled(&self) -> bool {
        self.pllcsr & PLLCSR_PLLE != 0
    }

    /// The frequency of the PLL's input, from what `switch` runs, before
    /// the PLL prescaler: section 6.11.6.
    pub fn input_hz(&self, switch: &ClockSwitch) -> u64 {
        let hz = if self.pllfrq & PLLFRQ_PINMUX != 0 { switch.rc_hz() } else { switch.source_hz() };
        if self.pllcsr & PLLCSR_PINDIV != 0 { hz / 2 } else { hz }
    }

    /// Read one of the PLL's registers at `now`.
    pub fn read(&self, addr: u16, now: Time) -> u8 {
        match addr {
            PLLCSR => {
                let locked = self.lock.is_some_and(|from| from <= now);
                self.pllcsr | if locked { PLLCSR_PLOCK } else { 0 }
            }
            PLLFRQ => self.pllfrq,
            _ => unreachable!("not a PLL register: {addr:#x}"),
        }
    }

    /// Write one of the PLL's registers at `now`. Section 6.11.5: the
    /// RC oscillator "is automatically enabled when the PLLE bit is set and
    /// with PINMUX ... is set", so the PLL holds it running in `switch`
    /// then.
    ///
    /// The sections say how to set the PLL up before enabling it, and not
    /// what changing its input or frequency while it runs does. The model
    /// faults.
    pub fn write(
        &mut self,
        addr: u16,
        value: u8,
        now: Time,
        switch: &mut ClockSwitch,
    ) -> Result<(), PeripheralFault> {
        let mut next = self.clone();
        match addr {
            // Bits 7 to 5, 3, 2 and 0 are read-only.
            PLLCSR => next.pllcsr = value & (PLLCSR_PINDIV | PLLCSR_PLLE),
            PLLFRQ => {
                next.pllfrq = value;
                if (value ^ self.pllfrq) & PLLFRQ_PLLTM != 0 {
                    next.postscaled_from = now;
                }
            }
            _ => unreachable!("not a PLL register: {addr:#x}"),
        }
        let setup =
            |pll: &Pll| (pll.pllcsr & PLLCSR_PINDIV, pll.pllfrq & (PLLFRQ_PINMUX | PLLFRQ_PDIV));
        match (self.enabled(), next.enabled()) {
            (true, true) if setup(self) != setup(&next) => {
                return Err(PeripheralFault::Unmodelled {
                    what: "changing the PLL's input or frequency while it runs (PLLCSR, PLLFRQ)",
                });
            }
            (false, true) => {
                if output_hz(next.pllfrq & PLLFRQ_PDIV).is_none() {
                    return Err(PeripheralFault::Undefined {
                        what: "a PLL output frequency that is not allowed (PLLFRQ PDIV)",
                    });
                }
                // Section 6.11.5: PINDIV "must be set to 0" for an 8 MHz
                // source and to 1 for a 16 MHz one.
                if next.input_hz(switch) != INPUT_HZ {
                    return Err(PeripheralFault::Undefined {
                        what: "a PLL input that is not 8 MHz (PLLCSR PINDIV, PLLFRQ PINMUX)",
                    });
                }
                next.lock = Some(now + LOCK_TIME);
            }
            (_, false) => next.lock = None,
            (true, true) => {}
        }
        switch.hold_rc(next.enabled() && next.pllfrq & PLLFRQ_PINMUX != 0, now);
        *self = next;
        Ok(())
    }
}

impl Pll {
    /// The clock Timer/Counter4 counts on, which PLLTM selects (section
    /// 6.11.6): the PLL's output divided by 1, 1.5 or 2.
    ///
    /// PCK runs from when the PLL locks, or from the write to PLLTM after.
    /// Section 15.3.1 has firmware poll PLOCK before writing PLLTM, so
    /// the datasheet does not say what PCK does before the lock.
    pub fn timer_clock(&self) -> TimerClock {
        // Half-periods of the PLL's output per period of PCK.
        let halves = match (self.pllfrq & PLLFRQ_PLLTM) >> PLLFRQ_PLLTM_SHIFT {
            0 => return TimerClock::System,
            1 => 2,
            2 => 3,
            _ => 4,
        };
        let Some(lock) = self.lock else { return TimerClock::Pll(None) };
        let hz = output_hz(self.pllfrq & PLLFRQ_PDIV).expect("the PLL runs at an allowed PDIV");
        TimerClock::Pll(Some(Pck {
            numerator: 2 * hz,
            denominator: halves,
            from: lock.max(self.postscaled_from),
        }))
    }
}

/// The PLL's output frequency that PDIV selects, section 6.11.6, or `None`
/// where the table has "Not allowed".
fn output_hz(pdiv: u8) -> Option<u64> {
    let mhz = match pdiv {
        0b0011 => 40,
        0b0100 => 48,
        0b0101 => 56,
        0b0111 => 72,
        0b1000 => 80,
        0b1001 => 88,
        0b1010 => 96,
        _ => return None,
    };
    Some(mhz * 1_000_000)
}

#[cfg(test)]
mod tests;
