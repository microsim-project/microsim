//! Which exception is taken, and in which Security state: the priorities, the
//! targets and the escalation of the exceptions (DDI 0553B.z sections B3.9 and
//! B3.13).
//!
//! A core with one state has the rules of ARMv7-M, which [`Nvic`] has. With
//! both, a system exception that each state has of its own is in the [`Nvic`]
//! for the state that the core is in, and in a bank for the other. Those that
//! the states share, and the interrupts, are in the [`Nvic`] always.
//!
//! [`Nvic`]: crate::nvic::Nvic

use super::scs::{BANKED, Both, Scs};
use crate::faults::Fault;
use crate::nvic::exception::*;
use crate::nvic::{Masks, Set, group};

/// The priority to which AIRCR.PRIS restricts Non-secure exceptions (section
/// E2.1.343, RestrictedNSPri()).
const RESTRICTED: i32 = 0x80;

/// The execution priority with nothing active (section E2.1.215, HighestPri()).
const THREAD_PRIORITY: i32 = 256;

/// An exception, and the Security state that handles it. That is never the
/// Secure one on a core with one state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Target {
    pub number: u32,
    pub secure: bool,
}

/// The priority masks of the state that the core is in, and those of the other,
/// which are clear if there is none.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct StateMasks {
    pub own: Masks,
    pub other: Masks,
}

/// Whether each state has an exception `number` of its own.
fn is_banked(number: u32) -> bool {
    BANKED.contains(&number)
}

/// The exception `number` of a core with one state.
fn of_one_state(number: u32) -> Target {
    Target { number, secure: false }
}

impl Scs {
    /// AIRCR.PRIS.
    fn pris(&self) -> bool {
        self.both.as_ref().is_some_and(|both| both.registers.pris())
    }

    /// The state that handles exception `number`, raised in or for the Secure
    /// state or not (section E2.1.123, ExceptionTargetsSecure()).
    pub(super) fn targets_secure(&self, number: u32, secure: bool) -> bool {
        let Some(both) = &self.both else { return false };
        match number {
            NMI | BUS_FAULT => !both.registers.bfhfnmins(),
            HARD_FAULT => secure || !both.registers.bfhfnmins(),
            SECURE_FAULT => true,
            // DEMCR.SDME is clear, without a debugger.
            DEBUG_MONITOR => false,
            n if n >= IRQ0 => !both.registers.itns.contains(n),
            _ => secure,
        }
    }

    /// The exception `number`, raised in or for the Secure state or not.
    pub(super) fn target(&self, number: u32, secure: bool) -> Target {
        Target { number, secure: self.targets_secure(number, secure) }
    }

    /// The priority of an exception, before its group (section E2.1.120,
    /// ExceptionPriority()).
    pub(super) fn priority(&self, target: Target) -> i32 {
        self.priority_in(target, 0)
    }

    /// The group priority of an exception, which decides whether it preempts.
    pub(super) fn group_priority(&self, target: Target) -> i32 {
        self.priority_in(target, self.group_bits(target.secure))
    }

    /// The bits of a priority that are not its group's, in the Secure state or
    /// the Non-secure one: those that AIRCR.PRIGROUP selects.
    fn group_bits(&self, secure: bool) -> i32 {
        let prigroup = match &self.both {
            Some(both) if secure != self.is_secure() => both.exceptions.prigroup,
            _ => self.nvic.prigroup,
        };
        0xFF & !group(0xFF, prigroup)
    }

    /// The priority of an exception without `ignored` bits.
    fn priority_in(&self, target: Target, ignored: i32) -> i32 {
        let Target { number, secure } = target;
        let priority = match (number, &self.both) {
            (HARD_FAULT, Some(both)) if secure && both.registers.bfhfnmins() => -3,
            (n, Some(both)) if is_banked(n) && n != HARD_FAULT && secure != self.is_secure() => {
                both.exceptions.priority(n)
            }
            _ => self.nvic.priority(number),
        };
        match priority {
            ..0 => priority,
            priority => self.restricted(priority & !ignored, secure),
        }
    }

    /// What a configurable priority of the Secure state or the Non-secure one
    /// counts as.
    fn restricted(&self, priority: i32, secure: bool) -> i32 {
        if self.pris() && !secure { (priority >> 1) + RESTRICTED } else { priority }
    }

    /// Whether SHCSR enables the configurable fault exception.
    pub(super) fn fault_enabled(&self, target: Target) -> bool {
        match target.number {
            SECURE_FAULT => {
                self.both.as_ref().is_some_and(|both| both.registers.secure_fault_enabled)
            }
            number => self.faults(target.secure).enabled(number),
        }
    }

    /// The exceptions that are active.
    fn active(&self) -> impl Iterator<Item = Target> + '_ {
        let other = self.both.as_ref().map_or(Set::default(), |both| both.exceptions.active());
        let other = other.iter().map(|number| Target { number, secure: !self.is_secure() });
        self.nvic.active().iter().map(|n| self.target_of(n)).chain(other)
    }

    /// The exception that `number` stands for in the [`Nvic`].
    ///
    /// [`Nvic`]: crate::nvic::Nvic
    fn target_of(&self, number: u32) -> Target {
        if is_banked(number) {
            return Target { number, secure: self.is_secure() };
        }
        self.target(number, self.is_secure())
    }

    /// Whether an exception is active (section E2.1.238, IsActiveForState()).
    pub(super) fn is_active(&self, target: Target) -> bool {
        let Target { number, secure } = target;
        match &self.both {
            Some(both) if is_banked(number) && secure != self.is_secure() => {
                both.exceptions.active().contains(number)
            }
            Some(_) => self.nvic.is_active(number) && self.target_of(number) == target,
            None => self.nvic.is_active(number),
        }
    }

    /// How many exceptions are active, in both states.
    pub(super) fn active_count(&self) -> u32 {
        let other = self.both.as_ref().map_or(0, |both| both.exceptions.active().len());
        self.nvic.active_count() + other
    }

    /// Make an exception pending.
    pub(super) fn set_pending(&mut self, target: Target) {
        let own = target.secure == self.is_secure();
        match &mut self.both {
            Some(both) if is_banked(target.number) && !own => {
                both.exceptions.set_pending(target.number);
            }
            _ => self.nvic.set_pending(target.number),
        }
    }

    /// Whether an exception is pending.
    pub(super) fn is_pending(&self, target: Target) -> bool {
        match &self.both {
            Some(both) if is_banked(target.number) && target.secure != self.is_secure() => {
                both.exceptions.pending().contains(target.number)
            }
            _ => self.nvic.pending().contains(target.number),
        }
    }

    /// The handler of an exception returns. One that the other state handles
    /// stays as it is (section E2.1.370, SetActive()).
    pub(super) fn deactivate(&mut self, target: Target) {
        if !self.is_active(target) {
            return;
        }
        let own = target.secure == self.is_secure();
        match &mut self.both {
            Some(both) if is_banked(target.number) && !own => {
                both.exceptions.deactivate(target.number);
            }
            _ => self.nvic.deactivate(target.number),
        }
    }

    /// Whether an exception is pending, which nothing can be taken without.
    #[inline]
    pub(super) fn has_pending(&self) -> bool {
        let of_other = |both: &Both| !both.exceptions.pending().is_empty();
        !self.nvic.pending().is_empty() || self.both.as_deref().is_some_and(of_other)
    }

    /// The most urgent pending exception that can be taken at all. Ties go to
    /// the lower number, and then to the Secure state (section E2.1.53,
    /// ComparePriorities()).
    pub(super) fn most_urgent_pending(&self) -> Option<Target> {
        let Some(both) = &self.both else {
            return self.nvic.most_urgent_pending().map(of_one_state);
        };
        let own = self.nvic.pending_and_enabled();
        let other = both.exceptions.pending();
        let other = other.iter().map(|number| Target { number, secure: !self.is_secure() });
        own.iter()
            .map(|n| self.target_of(n))
            .chain(other)
            // The Non-secure HardFault is not enabled unless AIRCR.BFHFNMINS is
            // set (section E2.1.118, ExceptionEnabled()).
            .filter(|t| t.number != HARD_FAULT || t.secure || both.registers.bfhfnmins())
            .min_by_key(|&target| self.urgency(target))
    }

    /// What sorts exceptions by urgency, the most urgent first.
    pub(super) fn urgency(&self, target: Target) -> (i32, u32, bool) {
        (self.priority(target), target.number, !target.secure)
    }

    /// The exception to take now, if its group priority preempts the
    /// execution priority.
    pub(super) fn to_take(&self, masks: StateMasks) -> Option<Target> {
        if self.both.is_none() {
            return self.nvic.to_take(masks.own).map(of_one_state);
        }
        let target = self.most_urgent_pending()?;
        (self.group_priority(target) < self.execution_priority(masks)).then_some(target)
    }

    /// The priority the core runs at (section E2.1.128, ExecutionPriority()).
    pub(super) fn execution_priority(&self, masks: StateMasks) -> i32 {
        if self.both.is_none() {
            return self.nvic.execution_priority(masks.own);
        }
        self.raw_execution_priority().min(self.boosted_priority(masks))
    }

    /// The priority the core runs at without the masks (section E2.1.340,
    /// RawExecutionPriority()).
    pub(super) fn raw_execution_priority(&self) -> i32 {
        self.active().map(|target| self.group_priority(target)).min().unwrap_or(THREAD_PRIORITY)
    }

    /// The priority to which the masks of both states raise what runs.
    fn boosted_priority(&self, masks: StateMasks) -> i32 {
        let (secure, non_secure) =
            if self.is_secure() { (masks.own, masks.other) } else { (masks.other, masks.own) };
        let negative_non_secure = !self.targets_secure(HARD_FAULT, false);
        let of_state = |masks: Masks, state: bool| {
            let fault_mask = match (state, negative_non_secure) {
                (true, true) => -3,
                (true, false) | (false, true) => -1,
                (false, false) => self.restricted(0, false),
            };
            let base = i32::from(masks.basepri) & !self.group_bits(state);
            [
                (masks.basepri != 0, self.restricted(base, state)),
                (masks.primask, self.restricted(0, state)),
                (masks.faultmask, fault_mask),
            ]
        };
        let masks = [of_state(secure, true), of_state(non_secure, false)];
        let set = masks.iter().flatten().filter(|(set, _)| *set).map(|&(_, priority)| priority);
        set.min().unwrap_or(THREAD_PRIORITY)
    }

    /// Whether the priority that the Secure state or the Non-secure one asks
    /// for is negative, `faultmask` being its own (section E2.1.262,
    /// IsReqExcPriNeg()).
    pub(super) fn asks_negative_priority(&self, secure: bool, faultmask: bool) -> bool {
        faultmask
            || [HARD_FAULT, NMI].iter().any(|&number| self.is_active(Target { number, secure }))
    }

    /// Record that `fault` happened, in or for the Secure state or not, and
    /// give the exception that handles it: its own if that is enabled and
    /// preempts what runs, or else HardFault, to which it escalates (section
    /// E2.1.78, CreateException()).
    pub(super) fn raise(&mut self, fault: Fault, secure: bool, masks: StateMasks) -> Target {
        let hard_fault = self.target(HARD_FAULT, secure);
        if fault == Fault::Breakpoint {
            self.bus_faults_mut().breakpoint();
            return hard_fault;
        }
        if fault == Fault::VectorTable {
            self.bus_faults_mut().vector_record();
            return Target { number: HARD_FAULT, secure };
        }
        let target = self.target(fault.exception(), secure);
        self.fault_record(fault, target.secure);
        if self.fault_enabled(target)
            && self.group_priority(target) < self.execution_priority(masks)
        {
            target
        } else {
            self.escalate(target.secure)
        }
    }

    /// An exception of the Secure state or the Non-secure one that cannot be
    /// taken escalates to HardFault, and sets HFSR.FORCED.
    pub(super) fn escalate(&mut self, secure: bool) -> Target {
        self.bus_faults_mut().escalate();
        self.target(HARD_FAULT, secure)
    }
}
