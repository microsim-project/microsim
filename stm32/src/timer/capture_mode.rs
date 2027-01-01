//! What a capture leaves in TIMx_CCRx on WCH's timers, with CAPOV and CAPLVL in
//! TIMx_CR1: CH32V003 Reference Manual V1.9 sections 10.4.1 and 10.4.14.
//!
//! CAPOV: "The CHxCVR value is 0xFFFF when a counter overflow is generated
//! before capture". The manual does not say since when. The model takes an
//! overflow since the channel's last capture, as the value then no longer tells
//! the time since. A capture is a fault if that is in doubt: if firmware or the
//! reset mode set the counter after the overflow, or if it was an underflow or
//! a turn in centre-aligned mode.
//!
//! CAPLVL: "In double-edge capture mode, the capture level indication is
//! enabled", and bit 16 of CHxCVR "indicates the level corresponding to the
//! capture value". The model takes the level after the edge that captured. A
//! capture at anything but both edges is a fault.
// TODO: measure on hardware both of these, and what the other captures leave.

use super::*;

/// LEVELx in TIMx_CCRx, on a timer with CAPLVL.
pub(super) const LEVEL: u32 = 1 << 16;

/// Whether the counter has overflowed since a channel's last capture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Overflow {
    None,
    Passed,
    /// It may not count as one.
    InDoubt,
}

impl Regs {
    /// Note that the counter reached an end, by an overflow or else by what may
    /// not be one.
    pub(super) fn overflow_note(&mut self, overflows: bool) {
        for channel in &mut self.channels {
            channel.overflow = if overflows { Overflow::Passed } else { Overflow::InDoubt };
        }
    }

    /// Note that the counter was set, which may end what an overflow does.
    pub(super) fn overflow_doubt(&mut self) {
        for channel in &mut self.channels {
            if channel.overflow == Overflow::Passed {
                channel.overflow = Overflow::InDoubt;
            }
        }
    }

    /// What channel `index` captures now.
    pub(super) fn capture_value(&mut self, index: usize) -> u32 {
        let overflow = std::mem::replace(&mut self.channels[index].overflow, Overflow::None);
        if self.cr1 & CAPOV == 0 {
            return self.cnt;
        }
        match overflow {
            Overflow::None => self.cnt,
            Overflow::Passed => 0xFFFF,
            Overflow::InDoubt => {
                self.capture_refused = Some(
                    "a capture with CAPOV set in TIMx_CTLR1 after the counter underflowed, turned \
                     in centre-aligned mode, or was set again after an overflow",
                );
                self.cnt
            }
        }
    }

    /// Keep the level of an edge that channel `index` captured at, which
    /// `rises` or not, or `None` for a capture at a trigger or by software.
    pub(super) fn capture_level(&mut self, index: usize, rises: Option<bool>) {
        let both = ccp(index + 1) | ccnp(index + 1);
        self.channels[index].level = match rises {
            _ if self.cr1 & CAPLVL == 0 => false,
            Some(rises) if self.ccer & both == both => rises,
            _ => {
                self.capture_refused =
                    Some("a capture with CAPLVL set in TIMx_CTLR1 other than at both edges");
                false
            }
        };
    }
}
