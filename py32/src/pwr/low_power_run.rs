//! Low-power run mode of the PY32F032: PY32F032 Reference Manual (Chinese) V0.3
//! ("RM") chapter 6. Version A of the chip has it, and version B does not
//! (section 6.1.1).
//!
//! LPMS at 1 selects it. The system clock has to be HSISYS at 2 MHz or below,
//! and VR_MODE may give the chip the low-power regulator (table 6-3). Puya's
//! HAL writes VR_MODE first and its LL example LPMS, so the model takes either
//! order, and has the clock as slow for one alone.
//!
//! Low-power sleep mode is light sleep in it. Stop mode leads back into it,
//! with the same HSISYS and the low-power regulator, as VR_MODE had it before
//! (section 6.4.1).
//!
//! To leave it, firmware selects the main regulator, clears LPMS, and waits for
//! MR_RDY and LPRUN2RUN_RDY in PWR_SR (table 6-3, note 4). RCC refuses a faster
//! system clock until both are set. Meanwhile the flash cannot be programmed or
//! erased, and the bits of FLASH_CR for that ignore writes (section 4.7.5).
//!
//! No document has a time for the flags. For MR_RDY the model takes the 3 us
//! that it has for the main regulator in the wake-up time from Stop mode. For
//! LPRUN2RUN_RDY it takes the six cycles of HSISYS that the table of
//! FLASH_LPCR has as the reset value of LPRUN_EXITT (section 4.7.10). Going
//! into the mode takes no time.
// TODO: measure on hardware those times, and whether going into the mode stops
// the core for LPRUN_ENTERT.
//!
//! LPRUN2RUN_RDY is 0 after reset (section 6.4.3) and 1 once the chip has left
//! the mode. The model clears it as LPMS is set.
//!
//! A fault: a system clock that is another or too fast, leaving the mode before
//! the main regulator is selected, Stop mode before the flags are set, and a
//! reset by software, the window watchdog or the option bytes, as table 6-3 has
//! the mode support only a power reset, the independent watchdog's and NRST's.
//! Sleep mode with the low-power regulator but without LPMS, which note 2 of
//! that table rules out, is not checked.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::Time;
use microsim_stm32::Shared;

use super::{LPMS, Pwr, VR_MODE, refused};

pub(super) const LPRUN: u32 = 0b001;
pub(super) const VR_MODE_LPR: u32 = 0b01 << 9;
/// The cycles of HSISYS from LPMS at 0 to LPRUN2RUN_RDY.
const EXIT_CYCLES: u64 = 6;

/// A flag of PWR_SR.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Flag {
    pub is_set: bool,
    /// When it will be, if that is still to come.
    pub due: Option<Time>,
}

impl Flag {
    pub fn set() -> Flag {
        Flag { is_set: true, due: None }
    }

    pub fn at(time: Time) -> Flag {
        Flag { is_set: false, due: Some(time) }
    }

    pub fn follow(&mut self, now: Time) {
        if self.due.is_some_and(|due| due <= now) {
            *self = Flag::set();
        }
    }
}

/// Whether PWR_CR1 at `cr1` needs a slow system clock.
fn is_low(cr1: u32) -> bool {
    cr1 & LPMS == LPRUN || cr1 & VR_MODE == VR_MODE_LPR
}

impl Pwr {
    /// Check a change of LPMS and VR_MODE to those of the PWR_CR1 `new`, and
    /// have the flags follow it.
    pub(super) fn low_power_write(
        &mut self,
        new: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (old, shared) = (self.cr1, cx.shared::<Shared>());
        if is_low(new) {
            if !self.has_low_power_run {
                return refused(
                    "low-power run mode or the low-power regulator, which version B of the chip \
                     does not have (PWR_CR1 LPMS, VR_MODE)",
                );
            }
            if !shared.low_power_sysclk {
                return refused(
                    "low-power run mode or the low-power regulator with another system clock than \
                     HSISYS at 2 MHz or below (PWR_CR1 LPMS, VR_MODE)",
                );
            }
        }
        let leaves = old & LPMS == LPRUN && new & LPMS != LPRUN;
        if leaves && new & VR_MODE != 0 {
            return refused(
                "leaving low-power run mode without the main regulator (PWR_CR1 LPMS, VR_MODE)",
            );
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if new & VR_MODE != 0 {
            self.mr_ready = Flag::default();
        } else if old & VR_MODE != 0 {
            let settles = is_low(old);
            let ready_at = now + (self.traits.regulator)(new);
            self.mr_ready = if settles { Flag::at(ready_at) } else { Flag::set() };
        }
        if leaves {
            let hz = shared.clocks.hclk() * shared.hpre;
            let time = Time::from_ps(EXIT_CYCLES * 1_000_000_000_000 / hz);
            self.run_ready = Flag::at(now + time);
        } else if new & LPMS == LPRUN {
            self.run_ready = Flag::default();
        }
        Ok(())
    }

    /// Whether the chip is on its way back from low-power run mode.
    pub(super) fn is_leaving_low_power_run(&self) -> bool {
        self.mr_ready.due.is_some() || self.run_ready.due.is_some()
    }

    /// Set the flags that are due, and tell RCC and the flash. The cycle of the
    /// next flag.
    pub(super) fn low_power_follow(&mut self, cx: &mut BusCx) -> Option<u64> {
        let now = cx.clock.time_of_edge(cx.cycle);
        let flags = [&mut self.mr_ready, &mut self.run_ready];
        let next = flags.into_iter().filter_map(|flag| {
            flag.follow(now);
            flag.due
        });
        let next = next.min().map(|due| cx.clock.edge_at_or_after(due));
        self.low_power_publish(cx);
        next
    }

    pub(super) fn low_power_publish(&self, cx: &mut BusCx) {
        let low = self.traits.f032 && (is_low(self.cr1) || self.is_leaving_low_power_run());
        if cx.shared::<Shared>().low_power_run != low {
            cx.shared_mut::<Shared>().low_power_run = low;
        }
    }

    /// Whether a reset after `cause` is one that low-power run mode does not
    /// support.
    pub(super) fn resets_low_power_run(&self, cause: Reset) -> bool {
        let is_supported =
            matches!(cause, Reset::PowerOn | Reset::BrownOut | Reset::External | Reset::Watchdog);
        self.traits.f032 && self.cr1 & LPMS == LPRUN && !is_supported
    }
}

#[cfg(test)]
mod tests;
