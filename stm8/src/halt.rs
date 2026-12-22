//! Halt and Active-halt mode, which HALT enters. RM0016 rev 14, sections
//! 10.2.2 and 10.2.3.
//!
//! HALT enters Active-halt mode with AWU_CSR.AWUEN set, and Halt mode
//! otherwise: "To enter Active-halt mode, first enable the AWU [...] Then
//! execute a HALT instruction" (section 10.2.3). Active-halt mode is Halt
//! mode in which the LSI runs, for the AWU to wake the chip: see
//! [`crate::awu`]. What follows holds for both, but where it says
//! otherwise.
//!
//! HALT stops fMASTER, and with it the core and the peripherals it clocks.
//! The chip tells the peripherals with [`Request::Sleep`] and [`HALT`], and
//! CLK stops fMASTER's clock domain: see [`crate::clk`]. A peripheral on
//! fMASTER holds where it was until the chip wakes: a timer its count, a
//! UART the frame it sends, and an SPI master its byte. A frame that comes
//! and goes meanwhile is lost. One that does what the model cannot stop
//! faults (see [`crate::gate`]): a timer whose channel captures, TIM1 with
//! its break enabled, the SPI as a slave, the I2C enabled, and the FLASH
//! while it programs. The WWDG holds its counter too, with what RM0016 rev
//! 14 table 31 adds (see [`crate::wwdg`]). The IWDG runs on the LSI, and on
//! in Halt mode.
//!
//! Only the interrupts that the datasheets' interrupt tables mark as
//! "Wakeup from halt mode", or "Wakeup from active-halt mode", wake the
//! chip, as the description gives them.
//! Other requests wait until one does: "the first interrupt serviced can
//! only be an interrupt with exit-from-Halt mode capability" (section 6.3).
//! A request that cannot wake the chip and is pending as the core halts
//! faults, as section 6.3 has "any internal or external interrupt" that
//! "occurs while the HALT instruction is executing" wake it, which the
//! model does not cover.
//!
//! The core takes the interrupt tWU(H) after the request, which the
//! datasheets measure "from interrupt event to interrupt vector fetch":
//! 54 µs typical with the flash in power-down, as it is in Halt mode with
//! FLASH_CR1.HALT clear, and 52 µs with it set. DS6120 rev 15 table 29,
//! DS7147 rev 10 table 29, DS5855 rev 16 table 28 and DS5839 rev 13 table
//! 28. The core wakes, and the peripherals hear it, as it takes the
//! interrupt. fMASTER comes back as it was, the HSI through CLK_CKDIVR
//! (section 10.2.2): CLK_ICKR.FHWU matters only with the HSE, which the
//! model does not have.
// TODO: measure tWU(H) on hardware. The model takes the typical value, and
// the datasheets give no maximum.
//!
//! From Active-halt mode, the core takes the interrupt tWU(AH) after the
//! request, which depends on CLK_ICKR.REGAH, which powers the main voltage
//! regulator off, and FLASH_CR1.AHALT, which powers the flash down: 1 µs
//! typical with neither, 3 µs with AHALT, 48 µs with REGAH and 50 µs with
//! both. Each is "Plus 1 LSI clock depending on synchronization": the model
//! takes the first LSI edge at or after the typical time. DS7147 rev 10
//! table 29 and DS5839 rev 13 table 28. DS6120 rev 15 table 29 and DS5855
//! rev 16 table 28 give 3 µs with the regulator off and the flash
//! operating, the conditions of 48 µs too, and leave out the regulator on
//! with the flash powered down: the model takes that for a typo.
// TODO: measure tWU(AH) on hardware, and where in an LSI period the core
// wakes.
//!
//! [`Request::Sleep`]: microsim_core::chip::Request::Sleep

use microsim_core::sim::Time;

/// Halt mode, as the chip tells the peripherals.
pub const HALT: u32 = 0;

/// Active-halt mode, as the chip tells the peripherals.
pub const ACTIVE_HALT: u32 = 1;

/// The name the description gives Halt mode, among the interrupts' wakeup
/// modes.
pub const HALT_NAME: &str = "halt";

/// The name the description gives Active-halt mode, among the interrupts'
/// wakeup modes.
pub const ACTIVE_HALT_NAME: &str = "active_halt";

/// The mode that HALT enters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Halt,
    ActiveHalt,
}

impl Mode {
    /// The mode as the chip tells the peripherals.
    pub fn code(self) -> u32 {
        match self {
            Mode::Halt => HALT,
            Mode::ActiveHalt => ACTIVE_HALT,
        }
    }
}

/// tWU(H), from the request that wakes the chip to the fetch of its vector,
/// with the flash in operating mode in Halt mode, as FLASH_CR1.HALT has it,
/// or in power-down.
pub fn wakeup_time(flash_operating: bool) -> Time {
    match flash_operating {
        true => Time::from_us(52),
        false => Time::from_us(54),
    }
}

/// tWU(AH), from the request that wakes the chip to the fetch of its
/// vector, before the LSI edge that the core synchronises to.
///
/// With the main voltage regulator off in Active-halt mode, as
/// CLK_ICKR.REGAH has it, and the flash in operating mode, as
/// FLASH_CR1.AHALT clear has it, or in power-down.
pub fn active_wakeup_time(regulator_off: bool, flash_operating: bool) -> Time {
    match (regulator_off, flash_operating) {
        (false, true) => Time::from_us(1),
        (false, false) => Time::from_us(3),
        (true, true) => Time::from_us(48),
        (true, false) => Time::from_us(50),
    }
}

/// Where the core stands in Halt or Active-halt mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Halted {
    /// Asleep in the mode, until a request that wakes the chip from it.
    Asleep(Mode),
    /// Waking from the mode: the core takes the interrupt from this cycle.
    Waking(Mode, u64),
}

#[cfg(test)]
pub(crate) mod tests;
