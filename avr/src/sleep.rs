//! The sleep modes other than idle, which stop clocks besides the CPU's.
//! DS40002061B chapter 10, DS40002065A chapter 10, DS40002211A chapter 11,
//! Atmel-7766J chapter 7 and Atmel-7799E chapter 9.
//!
//! SLEEP enters the mode that SMCR selects. ADC noise reduction mode stops
//! clkI/O besides clkCPU and clkFLASH. Power-down and power-save mode stop the
//! main clock source too, and standby and extended standby mode only what it
//! clocks. The core tells the peripherals with [`Request::Sleep`], and the
//! system registers stop clkI/O's clock domain. The timers, the USARTs and
//! the SPI are on it, and hold where they were until the chip wakes: a frame
//! that comes and goes meanwhile is lost.
//!
//! What a mode does that the model does not cover faults: a timer that
//! counts Tn, the SPI as a slave, the TWI at work (`twi.rs`),
//! Timer/Counter2 running in power-save and extended standby mode, which do
//! not stop it, Timer/Counter4 running from the PLL, and in the modes that
//! stop the main clock's use the PLL enabled, the USB controller clocked, and
//! two clock sources enabled at once. So do the standby modes without a
//! crystal or resonator, for which they are "only recommended".
//!
//! Only the interrupts of the datasheets' tables wake the chip, as the
//! description gives them. The datasheets do not say what one that is not of
//! them does if it is pending as the CPU goes to sleep. On an Elegoo Mega 2560
//! (`tests/firmware/sleep.c`) Timer/Counter0's overflow wakes the chip from
//! ADC noise reduction mode at once, and from the modes that stop the main
//! clock waits for an interrupt of the table to wake it, and comes after that
//! one, as their priorities have it. The model has every interrupt do so.
//!
//! From power-down and power-save mode, the start-up time of the clock source
//! passes first, "from the wake-up condition occurs until the wake-up becomes
//! effective" (section 10.5), and from the standby modes six cycles of it
//! (sections 10.7 and 10.8). Then the CPU takes the interrupt, which takes
//! its response and a cycle more than awake, as from idle mode, and clkI/O
//! runs again 2 cycles into that (`Cpu::perform` in `mega.rs`). "If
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

/// A sleep mode other than idle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Mode {
    AdcNoiseReduction,
    PowerDown,
    PowerSave,
    Standby,
    ExtendedStandby,
}

impl Mode {
    pub const ALL: [Mode; 5] = [
        Mode::AdcNoiseReduction,
        Mode::PowerDown,
        Mode::PowerSave,
        Mode::Standby,
        Mode::ExtendedStandby,
    ];

    /// SM2:0 in SMCR, which select the mode: DS40002061B table 10-2. The
    /// chip tells the peripherals the mode with it.
    pub fn code(self) -> u32 {
        match self {
            Mode::AdcNoiseReduction => 0b001,
            Mode::PowerDown => 0b010,
            Mode::PowerSave => 0b011,
            Mode::Standby => 0b110,
            Mode::ExtendedStandby => 0b111,
        }
    }

    /// The mode with the code `code`, if there is one.
    pub fn of(code: u32) -> Option<Mode> {
        Mode::ALL.into_iter().find(|mode| mode.code() == code)
    }

    /// The mode's name among the interrupts' wake-up modes in the
    /// descriptions.
    pub fn name(self) -> &'static str {
        match self {
            Mode::AdcNoiseReduction => "adc",
            Mode::PowerDown => "down",
            Mode::PowerSave => "save",
            Mode::Standby => "standby",
            Mode::ExtendedStandby => "extended",
        }
    }

    /// Whether the mode stops everything that runs from the main clock.
    /// ADC noise reduction mode leaves clkADC, and on some chips clkUSB.
    pub fn stops_main_clock(self) -> bool {
        self != Mode::AdcNoiseReduction
    }

    /// Whether the mode keeps the oscillator of the main clock running, with
    /// that clock stopped.
    pub fn is_standby(self) -> bool {
        matches!(self, Mode::Standby | Mode::ExtendedStandby)
    }

    /// Whether the mode leaves Timer/Counter2 its clock, the main clock or
    /// the timer's oscillator.
    pub fn runs_timer2(self) -> bool {
        matches!(self, Mode::PowerSave | Mode::ExtendedStandby)
    }
}

/// What SLEEP does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Slept {
    /// Nothing, without SE.
    Not,
    Idle,
    In(Mode),
}

/// Where the core stands in a sleep mode other than idle.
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
