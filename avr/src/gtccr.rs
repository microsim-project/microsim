//! GTCCR, the General Timer/Counter Control Register.
//!
//! It is in DS40002061B sections 17.4.1 and 18.11.9, DS40002065A sections
//! 17.4.1 and 18.11.9, DS40002211A sections 18.4.1 and 20.10.9, Atmel-7766J
//! section 12.4.1 and Atmel-7799E section 14.5.1.
//!
//! PSRSYNC resets the prescaler that the synchronous timers share, and PSRASY
//! that of Timer/Counter2. Each "is normally cleared immediately by hardware".
//! With TSM, the two keep what is written, which holds the prescalers in reset
//! and halts their timers. A write that clears TSM clears the two as well, and
//! "the Timer/Counters start counting simultaneously".
//!
//! On the ATtiny102 and 104 it has REMAP too, which selects the pins of their
//! timer: doc42505D section 17.14.10. It keeps what is written.
//!
//! The timers do the rest (`timer.rs`, and `timer16.rs` for REMAP), which this
//! tells of each change.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::{remap, timer};

#[cfg(test)]
mod tests;

/// Prescaler Reset for the synchronous timers.
const PSRSYNC: u8 = 1 << 0;
/// Prescaler Reset for Timer/Counter2, the asynchronous one.
pub(crate) const PSRASY: u8 = 1 << 1;
/// The ATtiny102's REMAP, where the others have PSRASY.
const REMAP: u8 = 1 << 1;
/// Timer/Counter Synchronization Mode.
const TSM: u8 = 1 << 7;

/// The timers whose prescaler a bit of GTCCR resets, each by the address of one
/// of its registers.
#[derive(Clone, Debug, Default)]
pub(crate) struct Timers {
    pub synchronous: Vec<u16>,
    pub asynchronous: Vec<u16>,
}

/// GTCCR.
#[derive(Clone, Debug)]
pub(crate) struct Gtccr {
    value: u8,
    /// The bits there are. The others "will always read as zero".
    bits: u8,
    timers: Timers,
    /// It has REMAP, and no PSRASY.
    has_remap: bool,
}

impl Gtccr {
    pub fn new(bits: u8, timers: Timers, has_remap: bool) -> Self {
        Gtccr { value: 0, bits, timers, has_remap }
    }
}

impl MemoryMapped for Gtccr {
    fn read(&mut self, _: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(self.value))
    }

    fn write(
        &mut self,
        _: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        let written = value as u8 & self.bits;
        let remap = if self.has_remap { written & REMAP } else { 0 };
        let kept = if written & TSM != 0 { written } else { remap };
        let before = std::mem::replace(&mut self.value, kept);
        if self.has_remap && (before ^ kept) & REMAP != 0 {
            for &timer in &self.timers.synchronous {
                cx.peripheral_signal(timer.into(), remap::moved_to(remap != 0));
            }
        }
        for (bit, timers) in
            [(PSRSYNC, &self.timers.synchronous), (PSRASY, &self.timers.asynchronous)]
        {
            let signal = match (before & bit != 0, kept & bit != 0) {
                (false, true) => timer::HOLD_PRESCALER,
                (true, false) => timer::RESET_PRESCALER,
                (false, false) if written & bit != 0 => timer::RESET_PRESCALER,
                _ => continue,
            };
            for &timer in timers {
                cx.peripheral_signal(u32::from(timer), signal);
            }
        }
        Ok(())
    }
}

impl Peripheral for Gtccr {
    fn poll(&mut self, _: &mut BusCx) {}

    /// "Initial Value 0". The timers let go of their prescalers themselves.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.value = 0;
        Ok(())
    }
}
