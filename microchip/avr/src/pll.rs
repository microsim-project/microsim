//! The ATmega16U4 and ATmega32U4's PLL, Atmel-7766J sections 6.9 and
//! 6.11.5 to 6.11.6: PLLCSR and PLLFRQ, which take an 8 MHz input from the
//! clock switch or the RC oscillator and lock to a frequency of 40 to 96
//! MHz.
//!
//! The [`System`](crate::system::System) model holds it, as its input is
//! the clock switch's. Nothing runs on its output yet: USB is not
//! modelled, and Timer/Counter4 runs on the system clock only.

use super::Fault;
use crate::clock_switch::ClockSwitch;
use crate::layout::ModelledRegister;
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

/// The PLL's registers and whether it has locked.
#[derive(Clone, Debug)]
pub(crate) struct Pll {
    /// PINDIV and PLLE.
    pllcsr: u8,
    pllfrq: u8,
    /// While PLLE is set: from when the PLL is locked.
    lock: Option<Time>,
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
        Pll { pllcsr: 0, pllfrq: PLLFRQ_RESET, lock: None }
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
    ) -> Result<(), Fault> {
        let mut next = self.clone();
        match addr {
            // Bits 7 to 5, 3, 2 and 0 are read-only.
            PLLCSR => next.pllcsr = value & (PLLCSR_PINDIV | PLLCSR_PLLE),
            // Section 15.3.1: PLLTM other than 0 runs Timer/Counter4 from
            // the PLL, which the timer's model does not have.
            PLLFRQ if value & PLLFRQ_PLLTM != 0 => {
                return Err(Fault::Unmodelled {
                    what: "Timer/Counter4's clock from the PLL (PLLFRQ PLLTM)",
                });
            }
            PLLFRQ => next.pllfrq = value,
            _ => unreachable!("not a PLL register: {addr:#x}"),
        }
        let setup =
            |pll: &Pll| (pll.pllcsr & PLLCSR_PINDIV, pll.pllfrq & (PLLFRQ_PINMUX | PLLFRQ_PDIV));
        match (self.enabled(), next.enabled()) {
            (true, true) if setup(self) != setup(&next) => {
                return Err(Fault::Unmodelled {
                    what: "changing the PLL's input or frequency while it runs (PLLCSR, PLLFRQ)",
                });
            }
            (false, true) => {
                if output_hz(next.pllfrq & PLLFRQ_PDIV).is_none() {
                    return Err(Fault::Undefined {
                        what: "a PLL output frequency that is not allowed (PLLFRQ PDIV)",
                    });
                }
                // Section 6.11.5: PINDIV "must be set to 0" for an 8 MHz
                // source and to 1 for a 16 MHz one.
                if next.input_hz(switch) != INPUT_HZ {
                    return Err(Fault::Undefined {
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
