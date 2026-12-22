//! Deep sleep, the core's side of it: what the chip hears of it, and when.
//!
//! SCR.SLEEPDEEP selects deep sleep for WFI, WFE and sleep-on-exit, and what
//! it does is the chip's: "The exact behavior is IMPLEMENTATION DEFINED"
//! (DDI 0419E section B1.5.17 and DDI 0403E.e section B1.5.17). A core whose
//! config has `deep_sleep` leaves it to the peripherals around it, which hear
//! of it with [`Request::Sleep`] and [`DEEP_SLEEP`]. Any other core faults.
//!
//! The core goes into deep sleep between two instructions, unless something
//! wakes it already: then the peripherals hear nothing. The model takes the
//! core's clock to stop in deep sleep, and SysTick with it, on whichever
//! clock it counts. What wakes the core is what wakes it from sleep. A
//! peripheral whose clock the chip stopped requests no interrupt, so it
//! cannot.
//!
//! The peripherals hear that the core wakes at the cycle of the event that
//! wakes it. One that knows how long the chip takes to wake then halts the
//! core for that time, with [`BusCx::halt_core`]. SysTick counts on when the
//! core runs again.
//!
//! [`BusCx::halt_core`]: microsim_core::peripheral::BusCx::halt_core

use microsim_core::ComponentFault;
use microsim_core::chip::{Request, Step};

use crate::mcu::Cortex;

/// Deep sleep, as the chip tells the peripherals. Which of its modes that
/// is, is for the peripherals to know.
pub const DEEP_SLEEP: u32 = 0;

/// The fault of a core that goes into deep sleep in a chip that does not
/// model it.
pub(crate) const UNMODELLED: ComponentFault =
    ComponentFault::Unmodelled { what: "deep sleep (SCR SLEEPDEEP)" };

/// Where a core stands in deep sleep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DeepSleep {
    /// It has gone to sleep, and the peripherals have not heard of it.
    Entering,
    /// The peripherals were told that it sleeps.
    Asleep,
    /// The peripherals were told that it wakes. It runs from its next step.
    Waking,
}

/// Take a core that is in deep sleep a step further, with its interrupt
/// request lines set: the step it comes to, or `None` if the core runs.
pub(crate) fn advance<C: Cortex>(core: &mut C) -> Option<Step> {
    let state = (*core.deep_sleep())?;
    let wakes = core.wakes();
    let (state, mode) = match state {
        DeepSleep::Entering if !wakes => {
            core.stop_systick();
            (DeepSleep::Asleep, Some(DEEP_SLEEP))
        }
        DeepSleep::Asleep if !wakes => return Some(Step::Idle(1)),
        DeepSleep::Asleep => (DeepSleep::Waking, None),
        DeepSleep::Entering => {
            *core.deep_sleep() = None;
            return None;
        }
        DeepSleep::Waking => {
            core.start_systick();
            *core.deep_sleep() = None;
            return None;
        }
    };
    *core.deep_sleep() = Some(state);
    Some(Step::Waiting(core.now(), Request::Sleep(mode)))
}

/// What a core comes to once the peripherals have heard what [`advance`] had
/// them told, or `None` if it waits for something else.
pub(crate) fn heard<C: Cortex>(core: &mut C) -> Option<Step> {
    match (*core.deep_sleep())? {
        DeepSleep::Entering => None,
        DeepSleep::Asleep => Some(Step::Idle(1)),
        DeepSleep::Waking => Some(Step::Running),
    }
}

#[cfg(test)]
mod tests;
