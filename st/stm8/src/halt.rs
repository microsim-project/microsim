//! Halt mode, which HALT enters. RM0016 rev 14, section 10.2.2.
//!
//! HALT stops fMASTER, and with it the core and the peripherals it clocks.
//! The chip tells the peripherals with [`Request::Sleep`] and [`HALT`]. The
//! model cannot stop a peripheral's clock, so a peripheral that runs on
//! fMASTER faults if it has anything to do while the chip halts: a timer
//! that counts, a UART that sends or receives, the SPI or the I2C enabled,
//! the WWDG, whose counter runs even while the watchdog is stopped, and the
//! FLASH while it programs. The IWDG runs on the LSI, and on in Halt mode.
//!
//! Only the interrupts that the datasheets' interrupt tables mark as
//! "Wakeup from halt mode" wake the chip, as the description gives them.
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
//! [`Request::Sleep`]: microsim_core::chip::Request::Sleep

use microsim_core::sim::Time;

/// The sleep mode that HALT enters, as the chip tells the peripherals.
pub const HALT: u32 = 0;

/// The name the description gives Halt mode, among the interrupts' wakeup
/// modes.
pub const HALT_NAME: &str = "halt";

/// tWU(H), from the request that wakes the chip to the fetch of its vector,
/// with the flash in operating mode in Halt mode, as FLASH_CR1.HALT has it,
/// or in power-down.
pub fn wakeup_time(flash_operating: bool) -> Time {
    match flash_operating {
        true => Time::from_us(52),
        false => Time::from_us(54),
    }
}

/// Where the core stands in Halt mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Halted {
    /// Asleep, until a request that wakes the chip.
    Asleep,
    /// Waking: the core takes the interrupt from this cycle.
    Waking(u64),
}

#[cfg(test)]
mod tests;
