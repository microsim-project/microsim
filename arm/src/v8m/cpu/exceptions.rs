//! How a step ends, and what interrupts the program: faults and lockup, SVC,
//! interrupts and sleep (DDI 0553B.z chapter B3).

use microsim_core::PeripheralFault;

use super::{Cpu, Exec, Masks, Sleep, Slow, StateMasks, Target, Transition, Trap};
use crate::ComponentFault;
use crate::deep_sleep::{DEEP_SLEEP, DeepSleep, SLEEP, UNMODELLED};
use crate::faults::Fault;
use crate::nvic::exception;
use crate::step::{Cx, Finished};
use crate::thumb2::memory::Access;
use crate::thumb2::{fetch, memory};

/// The bits of an EXC_RETURN value (DDI 0553B.z section D1.2.96).
pub(super) mod exc_return {
    /// PREFIX, and bits \[23:7\], which are RES1.
    pub const PREFIX: u32 = 0xFFFF_FF80;
    /// S: the registers are on a Secure stack.
    pub const S: u32 = 1 << 6;
    /// DCRS: the frame of r4 to r11 is as the stacking rules have it by
    /// default. If it is clear, they are on the stack already.
    pub const DCRS: u32 = 1 << 5;
    /// FType: a frame without the floating-point state.
    pub const STANDARD_FRAME: u32 = 1 << 4;
    /// Mode: returns to Thread mode.
    pub const THREAD: u32 = 1 << 3;
    /// SPSEL: what CONTROL.SPSEL was, in the handler's Security state.
    pub const SPSEL: u32 = 1 << 2;
    /// ES: the handler is Secure.
    pub const ES: u32 = 1 << 0;
    /// The bits that must be as entry sets them in any state: bits \[23:7\]
    /// and bit 1. Bits \[31:24\] made it an EXC_RETURN value.
    pub const CHECKED: u32 = 0x00FF_FF82;
}

/// SFPA in the stacked xPSR: what CONTROL.SFPA was (section D1.2.221).
pub(super) const SFPA: u32 = 1 << 20;

/// A fault that an exception entry or return raises, for the Secure state or
/// for the Non-secure one, and why. The architecture calls what handles it a
/// derived exception.
#[derive(Clone, Copy, Debug)]
pub(super) struct Derived {
    pub fault: Fault,
    pub secure: bool,
    pub why: &'static str,
}

/// The slow part of a step: what [`Cpu::begin`] could not finish.
impl<Io> Cx<Cpu, Io> {
    pub(super) async fn finish(self) -> Finished {
        let slow = self.with(|cpu, _| cpu.slow.take().expect("begin left something to finish"));
        let cycles = match slow {
            Slow::Exception(target) => {
                let pc = self.with(|cpu, _| {
                    cpu.at = cpu.pc;
                    cpu.pc
                });
                self.exception_take(target, pc).await?
            }
            Slow::Fetch => {
                let result = self.fetched().await;
                self.complete(result).await?
            }
            Slow::Finish(result) => self.complete(result).await?,
        };
        self.with(|cpu, _| cpu.now += u64::from(cycles));
        Ok(cycles)
    }

    /// Fetch the instruction, waiting where the bus leaves a halfword to
    /// whoever runs the core, and run it.
    async fn fetched(&self) -> Exec {
        let (op, op2) = fetch::slowly(self).await?;
        self.with(|cpu, bus| cpu.execute(bus, op, op2))
    }

    /// Do the access that an instruction left, if it left one, and deal
    /// with its outcome: an exception return, a fault, an SVC, or just its
    /// cycles.
    async fn complete(&self, result: Exec) -> Finished {
        let access = self.with(|cpu, _| cpu.access.take());
        let result = match (result, access) {
            (Ok(cycles) | Err(Trap::Restart(cycles)), Some(mut access)) => {
                match memory::perform(self, &mut access).await {
                    Ok(()) => self.with(|cpu, _| cpu.check_loaded_sp()).map(|()| cycles),
                    Err(Trap::Fault(fault)) => {
                        Err(self.with(|cpu, _| cpu.bus_error(fault, &access)))
                    }
                    Err(trap) => Err(trap),
                }
            }
            (result, _) => result,
        };
        let result = match (result, self.with(|cpu, _| cpu.transition.take())) {
            (Ok(_), Some(Transition::ExceptionReturn(exc_return))) => {
                return self.exception_return(exc_return).await;
            }
            (Ok(cycles), Some(Transition::FunctionReturn)) => self.function_return(cycles).await,
            (Ok(cycles), Some(Transition::Call(target))) => {
                self.non_secure_call(target).await.map(|()| cycles)
            }
            (Ok(cycles), Some(transition)) => self.accesses(transition).await.map(|()| cycles),
            (result, _) => result,
        };
        match result {
            Ok(cycles) | Err(Trap::Restart(cycles)) => Ok(cycles),
            Err(Trap::Fault(fault)) => Err(fault),
            Err(Trap::RaiseIn { secure, fault, why }) => {
                let (target, at) = self
                    .with(|cpu, _| cpu.fault_handler_in(fault, secure, why).map(|t| (t, cpu.at)))?;
                self.exception_take(target, at).await
            }
            Err(Trap::Raise(fault, why)) => {
                let (target, at) =
                    self.with(|cpu, _| cpu.fault_handler(fault, why).map(|t| (t, cpu.at)))?;
                self.exception_take(target, at).await
            }
            Err(Trap::Svc) => {
                let (target, pc) =
                    self.with(|cpu, _| cpu.supervisor_call().map(|t| (t, cpu.pc)))?;
                self.exception_take(target, pc).await
            }
            Err(Trap::Take(target)) => {
                let at = self.with(|cpu, _| cpu.at);
                self.exception_take(target, at).await
            }
        }
    }
}

impl<Io> Cx<Cpu, Io> {
    /// Make the accesses that `transition` is, and move on the IT block that
    /// the instruction is in.
    async fn accesses(&self, transition: Transition) -> Result<(), Trap> {
        match transition {
            Transition::FpStore(addr) => self.fp_store(addr).await?,
            Transition::FpLoad(addr) => self.fp_load(addr).await?,
            Transition::Coprocessor(accesses) => self.cp_accesses(accesses).await?,
            Transition::ExceptionReturn(_) | Transition::FunctionReturn | Transition::Call(_) => {
                unreachable!("a branch to other code makes no accesses of its own")
            }
        }
        self.with(|cpu, _| cpu.itstate.advance());
        Ok(())
    }
}

impl Cpu {
    /// Whether `number` is Thread mode's or that of an exception the core
    /// has.
    pub(super) fn has_exception(&self, number: u32) -> bool {
        match number {
            exception::SECURE_FAULT => self.scs.both.is_some(),
            // The reserved ones.
            8..=10 | 13 => false,
            _ => number < exception::IRQ0 + self.config.irq_count,
        }
    }

    // ---- faults and SVC ----

    /// What `fault` comes to, which the chip answered a word of an
    /// instruction's `access` with.
    ///
    /// One that the hardware refuses with a bus error raises a BusFault:
    /// PRECISERR, with the address in BFAR (DDI 0553B.z section D1.2.7). The
    /// Cortex-M33 has "Load and store operations that both support precise bus
    /// errors" (100230 0004-00 section A1.4.1).
    fn bus_error(&self, fault: ComponentFault, access: &Access) -> Trap {
        match fault {
            ComponentFault::Peripheral { fault: PeripheralFault::Refused { addr }, .. }
                if !matches!(access, Access::Preserve { .. }) =>
            {
                // The registers in the list are restored if they are the base
                // (section B3.27.5, R_TGGR), which is not modelled.
                if access.has_loaded() {
                    let what = "a load of several registers that a bus error ends";
                    return ComponentFault::Unsupported { pc: self.at, what }.into();
                }
                Trap::Raise(Fault::PreciseBusError(addr), "a bus error")
            }
            fault => Trap::Fault(fault),
        }
    }

    /// The exception that handles `fault` (DDI 0553B.z section E2.1.78,
    /// CreateException()). Stops the run where that is a HardFault that
    /// cannot be taken.
    fn fault_handler(&mut self, fault: Fault, why: &'static str) -> Result<Target, ComponentFault> {
        self.fault_handler_in(fault, self.is_secure(), why)
    }

    /// As [`Cpu::fault_handler`], for a fault of the Secure state or of the
    /// Non-secure one.
    pub(super) fn fault_handler_in(
        &mut self,
        fault: Fault,
        secure: bool,
        why: &'static str,
    ) -> Result<Target, ComponentFault> {
        let target = self.scs.raise(fault, secure, self.masks());
        if target.number == exception::HARD_FAULT {
            self.can_take_hard_fault(target, why)?;
        }
        Ok(target)
    }

    /// The exception that an SVC raises: SVCall, or HardFault where that
    /// cannot preempt what runs now.
    fn supervisor_call(&mut self) -> Result<Target, ComponentFault> {
        let secure = self.is_secure();
        let target = self.scs.target(exception::SVCALL, secure);
        if self.scs.group_priority(target) < self.scs.execution_priority(self.masks()) {
            return Ok(target);
        }
        let target = self.scs.escalate(secure);
        self.can_take_hard_fault(target, "SVC where its priority cannot preempt")?;
        Ok(target)
    }

    /// Whether `target`, a HardFault for the instruction at `self.at`, can be
    /// taken. If not, the run stops.
    fn can_take_hard_fault(&self, target: Target, why: &'static str) -> Result<(), ComponentFault> {
        if self.config.stop_on_hard_fault {
            return Err(ComponentFault::HardFault { pc: self.at, why });
        }
        // Where the HardFault is not more urgent than what runs, as in its own
        // handler, NMI's or with FAULTMASK set, no handler can run: lockup
        // (section B3.33).
        if self.scs.execution_priority(self.masks()) <= self.scs.group_priority(target) {
            return Err(ComponentFault::Lockup { pc: self.at, why });
        }
        Ok(())
    }

    /// The priority masks, as the System Control Space takes them.
    pub(in crate::v8m) fn masks(&self) -> StateMasks {
        let other = &self.other;
        StateMasks {
            own: Masks { primask: self.primask, basepri: self.basepri, faultmask: self.faultmask },
            other: Masks {
                primask: other.primask,
                basepri: other.basepri,
                faultmask: other.faultmask,
            },
        }
    }

    /// Whether FAULTMASK can be `set`, or cleared. It cannot be set at a
    /// priority of -1 or less, where it is left as it is (sections C2.4.43 and
    /// C2.4.126).
    pub(super) fn faultmask_permits(&self, set: bool) -> bool {
        !set || self.scs.execution_priority(self.masks()) > -1
    }

    /// Set or clear FAULTMASK, as CPS and MSR do once they find the core
    /// privileged.
    pub(super) fn faultmask_set(&mut self, set: bool) {
        if self.faultmask_permits(set) {
            self.faultmask = set;
        }
    }

    // ---- interrupts and sleep ----

    /// Set the interrupt request lines from the chip: bit n of word i for
    /// IRQ 64i + n, and at [`NMI_LINE`](crate::nvic::NMI_LINE) the NMI's. A
    /// line that is high keeps its interrupt pending.
    pub fn irq_lines_set(&mut self, lines: &[u64]) {
        self.event |= self.scs.nvic.lines_set(lines);
        if self.nmi {
            self.event |= self.scs.nvic.nmi_line_raise();
        }
    }

    /// Set the event register, as an event from outside the core does.
    pub fn event_receive(&mut self) {
        self.event = true;
    }

    /// Whether WFI or WFE has stopped the core, or a coprocessor that stalls an
    /// instruction.
    pub fn sleeping(&self) -> bool {
        self.sleep.is_some()
    }

    /// The next cycle at which the core itself will have something to do
    /// while it sleeps: SysTick reaching zero, or the end of a stall.
    pub fn next_event(&self) -> Option<u64> {
        let systick = self.scs.next_event();
        match self.sleep {
            Some(Sleep::Stall { until: Some(until), .. }) => {
                Some(systick.map_or(until, |cycle| cycle.min(until)))
            }
            _ => systick,
        }
    }

    /// Whether the core would do anything at the current cycle: take an
    /// exception, or wake up. Changes nothing the program can see.
    pub fn has_work(&mut self) -> bool {
        self.scs.sync(self.now);
        self.event |= self.scs.nvic.latch();
        match self.sleep {
            None => self.scs.to_take(self.masks()).is_some(),
            Some(_) => self.wakes(),
        }
    }

    /// Whether something wakes the sleeping core. WFI ignores PRIMASK, and
    /// WFE wakes on an event too.
    pub(super) fn wakes(&self) -> bool {
        match self.sleep {
            None => true,
            Some(Sleep::Interrupt) => {
                let mut masks = self.masks();
                (masks.own.primask, masks.other.primask) = (false, false);
                self.scs.to_take(masks).is_some()
            }
            Some(Sleep::Event) => self.event || self.scs.to_take(self.masks()).is_some(),
            Some(Sleep::Stall { until, .. }) => {
                until.is_some_and(|until| self.now >= until)
                    || self.scs.to_take(self.masks()).is_some()
            }
        }
    }

    /// Sleep, deeply if SCR.SLEEPDEEP selects that. It is a fault if the
    /// chip does not model it. WFI, WFE and sleep-on-exit all come here.
    pub(super) fn go_to_sleep(&mut self, sleep: Sleep) -> Result<(), ComponentFault> {
        if self.scs.sleep_deep {
            if !self.config.deep_sleep {
                return Err(UNMODELLED);
            }
            self.deep_sleep = Some(DeepSleep::Entering(DEEP_SLEEP));
        } else if self.config.hears_sleep {
            self.deep_sleep = Some(DeepSleep::Entering(SLEEP));
        }
        self.sleep = Some(sleep);
        Ok(())
    }

    /// The fault for UNPREDICTABLE behaviour of the instruction at
    /// `self.at`, outside an instruction's own checks.
    pub(super) fn unpredictable_fault(&self, what: &'static str) -> ComponentFault {
        ComponentFault::Unpredictable { pc: self.at, what }
    }
}
