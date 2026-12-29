//! The PLL of the ATmega16U4/32U4, Atmel-7766J sections 6.9 and 6.11.5 to
//! 6.11.6, and of the ATmega8U2/16U2/32U2, Atmel-7799E sections 8.10 and
//! 8.11.6.
//!
//! On the ATmega32U4, PLLCSR and PLLFRQ take an 8 MHz input from the clock
//! switch or the RC oscillator and lock it to a frequency of 40 to 96 MHz.
//! Timer/Counter4 runs from its output, which the system model shares with
//! the timer as a [`TimerClock`]. On the ATmega16U2, PLLCSR alone divides
//! the clock switch's source by PLLP to 8 MHz, which the PLL multiplies by
//! 6 to 48 MHz for USB. Which a chip has is its [`Kind`].
//!
//! The [`System`](crate::system::System) model holds it, as its input is
//! the clock switch's.

use microsim_core::PeripheralFault;
use microsim_core::sim::{Rate, Time};

use crate::clock_switch::ClockSwitch;
use crate::layout::ModelledRegister;

/// PLL control and status register, section 6.11.5. The ATmega328P has no
/// PLL, so the model knows its registers at the ATmega32U4's addresses.
pub const PLLCSR: u16 = 0x49;
/// PLL Prescaler on the ATmega16U2: see [`division`].
const PLLCSR_PLLP: u8 = 0b111 << 2;
const PLLCSR_PLLP_SHIFT: u8 = 2;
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
/// PLL Postcaler for USB Peripheral: divides the output for the USB controller
/// by 2 when set.
const PLLFRQ_PLLUSB: u8 = 1 << 6;
/// PLL Postcaler for High Speed Timer: Timer/Counter4's clock from the
/// PLL, disconnected while 0.
const PLLFRQ_PLLTM: u8 = 0b11 << 4;
const PLLFRQ_PLLTM_SHIFT: u8 = 4;
/// PLL Lock Frequency.
const PLLFRQ_PDIV: u8 = 0b1111;
/// PLLFRQ after a reset: PDIV 0100, 48 MHz.
const PLLFRQ_RESET: u8 = 0b0000_0100;

/// The nominal frequency the PLL takes as its input, section 6.9.1: "nominally
/// 8MHz". Atmel-7799E section 8.10.1 gives the same.
const INPUT_HZ: u64 = 8_000_000;

/// Which PLL a chip has.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// The ATmega16U4/32U4's: PINDIV in PLLCSR, and PLLFRQ, which selects
    /// the input and output and Timer/Counter4's clock.
    Frequency,
    /// The ATmega8U2/16U2/32U2's: PLLP in PLLCSR, and no PLLFRQ. Its input
    /// is the clock switch's source, and its output 48 MHz, for USB only.
    Prescaled,
}

/// How long the PLL takes to lock after PLLE is set.
///
/// Section 6.11.5: "After the PLL is enabled, it takes about several ms for
/// the PLL to lock." Section 15.3.1 has firmware "Wait 100µs for PLL to
/// stabilize" and then poll PLOCK. The model takes 1 ms, past the wait of
/// section 15.3.1, so that firmware that does not poll PLOCK is not lucky.
/// Atmel-7799E section 8.11.6 says "several ms" too, and Atmel-7707 section
/// 6.9.2, of the AT90USB82/162 with the same PLL, "about 1ms up to 100 ms".
/// It is no parameter of a chip, as no table of a datasheet gives it, and the
/// texts disagree. An ATmega32U4 on a Pro Micro board, whose PLL had been off
/// for 0.8 s, set PLOCK about 10 µs after PLLE. That is one chip, so the model
/// keeps to the documents.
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
    /// is disabled or stopped by a sleep mode, as PCK does not run then.
    Pll(Option<Pck>),
}

/// The clock that the PLL gives the USB controller, Atmel-7766J figure 6-6.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum UsbClock {
    /// The PLL is disabled, or a sleep mode has stopped it.
    #[default]
    Stopped,
    /// It is at 48 MHz, at `hz` in truth, with its edge 0 at `from`, when the
    /// PLL locks. From the RC oscillator, if `is_rc`, it is good enough for low
    /// speed only.
    Runs { hz: u64, from: Time, is_rc: bool },
    /// The PLL runs, but not so that the controller can work. This is what
    /// using it is a fault for.
    Unusable(&'static str),
}

/// The fast peripheral clock PCK: the PLL's output, of which `halves`
/// half-periods make a period of PCK. It runs from `from`.
///
/// Its edges are evenly spaced at that frequency. Section 6.11.6: the
/// division by 1.5 "will introduce some jitter in the clock, but keeping
/// the error null since the average duty cycle is 50%". Figure 6-7 has it
/// use both edges of the PLL's output, so that the jitter depends on that
/// clock's duty cycle, which the datasheet does not give. The model leaves
/// it out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pck {
    /// The frequency of the PLL's output.
    pub output: Rate,
    pub halves: u64,
    /// When PCK starts: as the PLL locks, or PLLTM is written after.
    pub from: Time,
}

/// Picoseconds in a second.
const PS_PER_SECOND: u128 = 1_000_000_000_000;

impl Pck {
    /// The edges of PCK after `from` up to and including `time`.
    pub fn edges_by(&self, time: Time) -> u64 {
        let Some(elapsed) = time.as_ps().checked_sub(self.from.as_ps()) else { return 0 };
        let edges = u128::from(elapsed) * 2 * u128::from(self.output.hz)
            / (u128::from(self.halves) * PS_PER_SECOND);
        edges as u64
    }

    /// The time of edge `edge`, the first after `from` being 1.
    pub fn time_of(&self, edge: u64) -> Time {
        let ps = (u128::from(edge) * u128::from(self.halves) * PS_PER_SECOND)
            .div_ceil(2 * u128::from(self.output.hz));
        self.from + Time::from_ps(ps as u64)
    }

    /// Whether the system clock at nominally `nominal_hz` is "lower than half
    /// of the PCK frequency", as section 15.2.4 asks, at its nominal frequency.
    pub fn outruns(&self, nominal_hz: u64) -> bool {
        u128::from(nominal_hz) * u128::from(self.halves) < u128::from(self.output.nominal_hz)
    }
}

/// The PLL's registers and whether it has locked.
#[derive(Clone, Debug)]
pub(crate) struct Pll {
    kind: Kind,
    /// PINDIV or PLLP, and PLLE.
    pllcsr: u8,
    /// PLLFRQ, which a PLL of [`Kind::Prescaled`] does not have: there it
    /// stays as after reset, which selects the clock switch's source, 48
    /// MHz and no clock for Timer/Counter4.
    pllfrq: u8,
    /// While PLLE is set: from when the PLL is locked.
    lock: Option<Time>,
    /// The frequency of the input as PLLE was set, which does not change while
    /// it is.
    input: Rate,
    /// Whether that input came from the RC oscillator.
    from_rc: bool,
    /// When PLLTM was last changed, which starts the postscaler.
    postscaled_from: Time,
    /// While the chip is in a sleep mode that stops the PLL's input: whether
    /// the PLL had locked.
    halted: Option<bool>,
}

impl Pll {
    /// The registers of a PLL of [`Kind::Frequency`], which the system
    /// model has. Sections 6.11.5 and 6.11.6 give their values after reset.
    pub const REGISTERS: [ModelledRegister; 2] = [
        ModelledRegister { name: "PLLCSR", bytes: &[PLLCSR], reset: Some(0) },
        ModelledRegister { name: "PLLFRQ", bytes: &[PLLFRQ], reset: Some(PLLFRQ_RESET as u32) },
    ];

    /// The registers of a PLL of [`Kind::Prescaled`]. Atmel-7799E section
    /// 8.11.6: PLLCSR is 0 after reset.
    pub const PRESCALED_REGISTERS: [ModelledRegister; 1] =
        [ModelledRegister { name: "PLLCSR", bytes: &[PLLCSR], reset: Some(0) }];

    /// The registers of a PLL of `kind`.
    pub fn registers(kind: Kind) -> &'static [ModelledRegister] {
        match kind {
            Kind::Frequency => &Pll::REGISTERS,
            Kind::Prescaled => &Pll::PRESCALED_REGISTERS,
        }
    }

    /// A PLL of `kind` after a reset, disabled.
    pub fn new(kind: Kind) -> Self {
        Pll {
            kind,
            pllcsr: 0,
            pllfrq: PLLFRQ_RESET,
            lock: None,
            input: INPUT_HZ.into(),
            from_rc: false,
            postscaled_from: Time::ZERO,
            halted: None,
        }
    }

    /// Which PLL it is.
    pub fn kind(&self) -> Kind {
        self.kind
    }

    /// Whether PLLE is set.
    pub fn enabled(&self) -> bool {
        self.pllcsr & PLLCSR_PLLE != 0
    }

    /// The chip enters a sleep mode that stops the main clock, in which the
    /// oscillator keeps running if it `is_standby`. Returns whether that stops
    /// the PLL: whether it was enabled.
    ///
    /// Section 6.11.5: "The PLL must be disabled before entering Power down
    /// mode in order to stop Internal RC Oscillator and avoid
    /// extra-consumption." So with PINMUX set the RC oscillator runs on, and
    /// the text does not say what else does. That faults. From the clock
    /// switch's source, which the mode stops (section 7.3), the PLL has no
    /// input, and gives no clock.
    ///
    /// Standby mode keeps "the Oscillator" running (section 7.5), and the
    /// datasheets do not say whether the PLL runs from it: a fault.
    pub fn halt(&mut self, is_standby: bool, now: Time) -> Result<bool, PeripheralFault> {
        if !self.enabled() {
            return Ok(false);
        }
        let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
        if self.pllfrq & PLLFRQ_PINMUX != 0 {
            return unmodelled(
                "a sleep mode that stops the main clock with the PLL on the RC oscillator, which \
                 it keeps running (PLLCSR PLLE, PLLFRQ PINMUX)",
            );
        }
        if is_standby {
            return unmodelled("a standby mode with the PLL enabled (PLLCSR PLLE)");
        }
        let locked = self.lock.take().is_some_and(|from| from <= now);
        self.halted = Some(locked);
        Ok(true)
    }

    /// The chip wakes at `now`. Returns whether the PLL was halted.
    ///
    /// The datasheets do not say what PLOCK reads then. On an ATmega32U4 on a
    /// Pro Micro board, with a crystal, it reads 1 as soon as the CPU runs
    /// again after power-down mode, and the USB controller works. One that had
    /// yet to lock starts over, as after PLLE is set.
    pub fn resume(&mut self, now: Time) -> bool {
        let Some(locked) = self.halted.take() else { return false };
        self.lock = Some(if locked { now } else { now + LOCK_TIME });
        true
    }

    /// The frequency of the PLL's input, from what `switch` runs, after
    /// the PLL prescaler: section 6.11.6, and Atmel-7799E section 8.10.1.
    pub fn input(&self, switch: &ClockSwitch) -> Rate {
        if self.kind == Kind::Prescaled {
            let division = division(self.pllcsr).expect("PLLCSR holds no reserved PLLP");
            let source = switch.source();
            return source.derived(source.nominal_hz / division);
        }
        let source = if self.pllfrq & PLLFRQ_PINMUX != 0 { switch.rc() } else { switch.source() };
        if self.pllcsr & PLLCSR_PINDIV != 0 {
            source.derived(source.nominal_hz / 2)
        } else {
            source
        }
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
            // Atmel-7799E section 8.11.6: bits 7 to 5 are reserved and read
            // as zero, and PLOCK is read-only.
            PLLCSR if self.kind == Kind::Prescaled => {
                if division(value).is_none() {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved PLL prescaler (PLLCSR PLLP)",
                    });
                }
                next.pllcsr = value & (PLLCSR_PLLP | PLLCSR_PLLE);
            }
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
        let setup = |pll: &Pll| {
            (pll.pllcsr & (PLLCSR_PINDIV | PLLCSR_PLLP), pll.pllfrq & (PLLFRQ_PINMUX | PLLFRQ_PDIV))
        };
        if !self.enabled() {
            next.input = next.input(switch);
            next.from_rc = next.pllfrq & PLLFRQ_PINMUX != 0 || switch.selects_rc();
        }
        match (self.enabled(), next.enabled()) {
            (true, true) if setup(self) != setup(&next) => {
                return Err(PeripheralFault::Unmodelled {
                    what: "changing the PLL's input or frequency while it runs (PLLCSR, PLLFRQ)",
                });
            }
            (false, true) if self.kind == Kind::Prescaled => {
                // Atmel-7799E section 8.10: the PLL's input is "the crystal
                // oscillator or external clock input pin from XTAL1".
                // Atmel-7707 figure 6-6 has the clock switch feed the PLL
                // prescaler, the RC oscillator too. Which holds for the
                // ATmega16U2 is not settled.
                if switch.selects_rc() {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the PLL from the RC oscillator (PLLCSR PLLE)",
                    });
                }
                // Atmel-7799E section 8.10.1: "the internal PLL clock
                // prescaler ... generates the 8 MHz".
                if next.input.nominal_hz != INPUT_HZ {
                    return Err(PeripheralFault::Undefined {
                        what: "a PLL input that is not 8 MHz (PLLCSR PLLP)",
                    });
                }
                next.lock = Some(now + LOCK_TIME);
            }
            (false, true) => {
                if output_hz(next.pllfrq & PLLFRQ_PDIV).is_none() {
                    return Err(PeripheralFault::Undefined {
                        what: "a PLL output frequency that is not allowed (PLLFRQ PDIV)",
                    });
                }
                // Section 6.11.5: PINDIV "must be set to 0" for an 8 MHz
                // source and to 1 for a 16 MHz one.
                if next.input.nominal_hz != INPUT_HZ {
                    return Err(PeripheralFault::Undefined {
                        what: "a PLL input that is not 8 MHz (PLLCSR PINDIV, PLLFRQ PINMUX)",
                    });
                }
                next.lock = Some(now + LOCK_TIME);
            }
            (_, false) => next.lock = None,
            (true, true) => {}
        }
        switch.rc_hold(next.enabled() && next.pllfrq & PLLFRQ_PINMUX != 0, now);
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
        if self.kind == Kind::Prescaled {
            return TimerClock::System;
        }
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
            output: self.input.derived(hz),
            halves,
            from: lock.max(self.postscaled_from),
        }))
    }
}

/// The nominal frequency that the USB controller takes, Atmel-7766J section
/// 21.2 and Atmel-7799E section 8.10.
const USB_HZ: u64 = 48_000_000;

impl Pll {
    /// The clock the USB controller gets: the PLL's output, or half of it with
    /// PLLUSB set (section 6.11.6).
    pub fn usb_clock(&self) -> UsbClock {
        let Some(from) = self.lock else { return UsbClock::Stopped };
        let output = output_hz(self.pllfrq & PLLFRQ_PDIV).expect("the PLL runs at an allowed PDIV");
        let hz = if self.pllfrq & PLLFRQ_PLLUSB != 0 { output / 2 } else { output };
        if hz != USB_HZ {
            return UsbClock::Unusable("a USB clock that is not 48 MHz (PLLFRQ PDIV, PLLUSB)");
        }
        UsbClock::Runs { hz: self.input.derived(hz).hz, from, is_rc: self.from_rc }
    }
}

/// What PLLP in `pllcsr` divides the PLL's input by, or `None` where it is
/// reserved.
///
/// Atmel-7799E section 8.11.6 contradicts itself here. Its table has DIV5,
/// DIV3 and PINDIV at bits 4 to 2, and its text has bits 3 and 2 reserved
/// and PINDIV "1:1, 1:2", to be set to 0 for an 8 MHz source and to 1 for
/// a 16 MHz one. Chapter 28, the register summary, and the ATDF have PLLP2
/// to PLLP0 at bits 4 to 2, without ratios. The ATDF's values, "Clock/4"
/// for 011 and "Clock/8" for 101, give no 8 MHz input from either source.
/// Atmel-7707 table 6-10, of the AT90USB82/162 with the same PLLCSR, gives
/// PLLP 000 as 1 and 001 as 2, and the rest as reserved, which agrees with
/// the text on PINDIV, PLLP0. The model follows Atmel-7707.
fn division(pllcsr: u8) -> Option<u64> {
    match (pllcsr & PLLCSR_PLLP) >> PLLCSR_PLLP_SHIFT {
        0b000 => Some(1),
        0b001 => Some(2),
        _ => None,
    }
}

/// The PLL's nominal output frequency that PDIV selects, section 6.11.6, or
/// `None` where the table has "Not allowed".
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
