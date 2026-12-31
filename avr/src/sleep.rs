//! The sleep modes. DS40002061B chapter 10, DS40002065A chapter 10,
//! DS40002211A chapter 11, Atmel-7766J chapter 7 and Atmel-7799E chapter 9.
//!
//! SLEEP enters the mode that SMCR selects. Idle mode stops clkCPU and
//! clkFLASH alone, and ADC noise reduction mode clkI/O besides. Power-down and
//! power-save mode stop the main clock source too, and standby and extended
//! standby mode only what it clocks. The core tells the peripherals of every
//! mode with [`Request::Sleep`], and the system registers stop clkI/O's clock
//! domain in the modes that stop it. The ADC starts a conversion in idle and
//! ADC noise reduction mode (DS40002211A section 26.6). The timers, the USARTs
//! and the SPI are on it, and hold where they were until the chip wakes: a
//! frame that comes and goes meanwhile is lost, and so is a pulse on a Tn that
//! a timer counts, which is a finding (`timer.rs`), and a byte sent to the SPI
//! as a slave (`spi.rs`).
//!
//! What a mode does that the model does not cover faults: the TWI during
//! another master's transfer (`twi.rs`), Timer/Counter2 running synchronously
//! in power-save and extended standby mode, which do not stop it, and
//! Timer/Counter4 running from the PLL. The PLL is to be disabled before those
//! modes: one that is not is a finding in power-down and power-save mode, and
//! locks anew as the chip wakes (`pll.rs`). So do the standby modes without a
//! crystal or resonator, for which they are "only recommended".
//!
//! Any interrupt wakes the chip from idle mode. From the others only those of
//! the datasheets' tables wake it, as the description gives them. An
//! asynchronous Timer/Counter2 runs in ADC noise reduction, power-save and
//! extended standby mode, and wakes the chip from them (`timer8.rs`). The
//! datasheets do not say what one that is not of them does if it is pending as
//! the CPU goes to sleep. On an Elegoo Mega 2560 (`tests/firmware/sleep.c`)
//! Timer/Counter0's overflow wakes the chip from ADC noise reduction mode at
//! once, and from the modes that stop the main clock waits for an interrupt of
//! the table to wake it, and comes after that one, as their priorities have it.
//! The model has every interrupt do so.
//!
//! From power-down and power-save mode, the start-up time of the clock source
//! passes first, "from the wake-up condition occurs until the wake-up becomes
//! effective" (section 10.5), and from the standby modes six cycles of it
//! (sections 10.7 and 10.8), or 60 µs if BODS turned the brown-out detector off
//! and that is longer (section 10.2). Then the CPU takes the interrupt, which
//! takes its response and a cycle more than awake, as from idle mode, and
//! clkI/O runs again 2 cycles into that (`AvrCpu::perform` in `chip.rs`). "If
//! the level disappears before the end of the Start-up Time, the MCU will
//! still wake up, but no interrupt will be generated": it goes on after
//! SLEEP.
//!
//! The chip's own clock counts on while the oscillator is stopped, for the
//! model of what the hardware does without a clock. An asynchronously detected
//! change of a pin takes as many of its cycles to request an interrupt as it
//! takes awake.
//!
//! [`Request::Sleep`]: microsim_core::chip::Request::Sleep
// TODO: measure on hardware how long after a change of a pin the CPU runs
// again.

use std::iter;

/// A sleep mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Mode {
    Idle,
    AdcNoiseReduction,
    PowerDown,
    PowerSave,
    Standby,
    ExtendedStandby,
    /// The ATtiny10's standby mode, which needs no crystal, and from which the
    /// chip wakes without a start-up time: DS40002060A sections 7.4.3 and
    /// 8.1.4.
    InstantStandby,
}

impl Mode {
    /// The ATmega328P's modes other than idle, DS40002061B table 10-2.
    pub const ATMEGA328P: [Mode; 5] = [
        Mode::AdcNoiseReduction,
        Mode::PowerDown,
        Mode::PowerSave,
        Mode::Standby,
        Mode::ExtendedStandby,
    ];

    /// The modes of every chip other than idle, those that stop clkI/O.
    pub const ALL: [Mode; 6] = [
        Mode::AdcNoiseReduction,
        Mode::PowerDown,
        Mode::PowerSave,
        Mode::Standby,
        Mode::ExtendedStandby,
        Mode::InstantStandby,
    ];

    /// SM2:0 in SMCR, which select the mode: DS40002061B table 10-2, and
    /// DS40002060A table 8-2 for [`Mode::InstantStandby`]. The chip tells the
    /// peripherals the mode with it.
    pub fn code(self) -> u32 {
        match self {
            Mode::Idle => 0b000,
            Mode::AdcNoiseReduction => 0b001,
            Mode::PowerDown => 0b010,
            Mode::PowerSave => 0b011,
            Mode::Standby => 0b110,
            Mode::ExtendedStandby => 0b111,
            Mode::InstantStandby => 0b100,
        }
    }

    /// The mode with the code `code`, if there is one.
    pub fn of(code: u32) -> Option<Mode> {
        iter::once(Mode::Idle).chain(Mode::ALL).find(|mode| mode.code() == code)
    }

    /// The mode's name among the interrupts' wake-up modes in the
    /// descriptions.
    pub fn name(self) -> &'static str {
        match self {
            Mode::Idle => "idle",
            Mode::AdcNoiseReduction => "adc",
            Mode::PowerDown => "down",
            Mode::PowerSave => "save",
            Mode::Standby => "standby",
            Mode::ExtendedStandby => "extended",
            Mode::InstantStandby => "instant_standby",
        }
    }

    /// Whether the mode stops clkI/O: every mode but idle.
    pub fn stops_io(self) -> bool {
        self != Mode::Idle
    }

    /// Whether the mode stops everything that runs from the main clock.
    /// ADC noise reduction mode leaves clkADC, and on some chips clkUSB.
    pub fn stops_main_clock(self) -> bool {
        !matches!(self, Mode::Idle | Mode::AdcNoiseReduction)
    }

    /// Whether the mode keeps the oscillator of the main clock running, with
    /// that clock stopped.
    pub fn is_standby(self) -> bool {
        matches!(self, Mode::Standby | Mode::ExtendedStandby | Mode::InstantStandby)
    }

    /// Whether the mode is for a crystal or resonator as the clock source.
    pub fn needs_crystal(self) -> bool {
        matches!(self, Mode::Standby | Mode::ExtendedStandby)
    }

    /// Whether the mode leaves Timer/Counter2 its clock, the main clock or
    /// the timer's oscillator.
    pub fn runs_timer2(self) -> bool {
        matches!(self, Mode::PowerSave | Mode::ExtendedStandby)
    }
}

/// Whether the core's sleep request `mode`, the code of a mode or `None` as
/// the core wakes, stops clkI/O.
pub(crate) fn stops_io(mode: Option<u32>) -> bool {
    mode.and_then(Mode::of).is_some_and(Mode::stops_io)
}

/// What SLEEP does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Slept {
    /// Nothing, without SE.
    Not,
    In(Mode),
}

/// Where the core stands in a sleep mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Asleep {
    /// In `mode`, until an interrupt of the vectors in `wake`, a bit each,
    /// is requested.
    In { mode: Mode, wake: u64 },
    /// Waking: the peripherals' clocks run again from this cycle.
    Waking(u64),
    /// The clocks run again, and the CPU takes the interrupt that woke it,
    /// if it is still requested.
    Woken,
}

#[cfg(test)]
mod tests;
