//! The System Control Space of an ARMv7-M core: its registers at
//! 0xE000_E000 (SysTick, the NVIC and the System Control Block) and the
//! exception state they control.
//!
//! Sources: ARMv7-M Architecture Reference Manual (DDI 0403E.e), B1.5 "Armv7-M
//! exception model", B3.2 "System Control Space (SCS)", B3.3 "The system timer,
//! SysTick" and B3.4 "Nested Vectored Interrupt Controller, NVIC"; and the
//! Cortex-M4 TRM (100166 0001-04) table 4-1.
//!
//! Registers that belong to features not modelled yet fault when touched:
//! the configurable faults (SHPR1, SHCSR, CFSR, HFSR, MMFAR, BFAR), the FPU
//! (CPACR, FPCCR), the MPU, STIR, and priority grouping beyond what the
//! implemented priority bits make moot.

use microsim_core::ComponentFault;

use super::Config;
use crate::systick::SysTick;

/// The fault for an access to a System Control Space register without a model.
const UNMODELLED: ComponentFault =
    ComponentFault::Unmodelled { what: "this System Control Space register" };

pub const BASE: u32 = 0xE000_E000;
pub const LAST: u32 = 0xE000_EFFF;

/// Exception numbers (DDI 0403E.e B1.5.2).
pub mod exception {
    pub const NMI: u32 = 2;
    pub const HARD_FAULT: u32 = 3;
    pub const SVCALL: u32 = 11;
    pub const PENDSV: u32 = 14;
    pub const SYSTICK: u32 = 15;
    /// The exception number of external interrupt 0.
    pub const IRQ0: u32 = 16;
}

use exception::*;

/// The execution priority of Thread mode with nothing active: lower than
/// any configurable priority.
const THREAD_PRIORITY: i32 = 256;

/// Register offsets from [`BASE`].
mod reg {
    pub const ICTR: u32 = 0x004;
    pub const ACTLR: u32 = 0x008;
    pub const NVIC_ISER0: u32 = 0x100;
    pub const NVIC_ICER0: u32 = 0x180;
    pub const NVIC_ISPR0: u32 = 0x200;
    pub const NVIC_ICPR0: u32 = 0x280;
    pub const NVIC_IABR0: u32 = 0x300;
    pub const NVIC_IPR0: u32 = 0x400;
    pub const NVIC_IPR7: u32 = 0x41C;
    pub const CPUID: u32 = 0xD00;
    pub const ICSR: u32 = 0xD04;
    pub const VTOR: u32 = 0xD08;
    pub const AIRCR: u32 = 0xD0C;
    pub const SCR: u32 = 0xD10;
    pub const CCR: u32 = 0xD14;
    pub const SHPR2: u32 = 0xD1C;
    pub const SHPR3: u32 = 0xD20;
}

/// CCR at reset: STKALIGN set, everything else clear (100166 0001-04 table
/// 4-1). Of the other values it can take, only UNALIGN_TRP is modelled: the
/// rest need configurable faults or a different stack alignment.
const CCR_RESET: u32 = 0x200;

/// CCR.UNALIGN_TRP: trap unaligned word and halfword accesses (DDI 0403E.e
/// B3.2.8).
const UNALIGN_TRP: u32 = 1 << 3;

/// What a register write asks of the core, besides changing state here.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Requests {
    /// An interrupt became pending and SEVONPEND is set: an event for WFE.
    pub event: bool,
    /// AIRCR.SYSRESETREQ was written.
    pub reset: bool,
}

#[derive(Clone, Debug)]
pub struct Scs {
    config: Config,
    /// Bit n: exception n is pending.
    pending: u64,
    /// Bit n: exception n is active.
    active: u64,
    /// Bit n: external interrupt n is enabled.
    enabled: u32,
    /// The interrupt request lines from the chip, bit n for IRQ n.
    lines: u32,
    irq_priority: [u8; 32],
    svcall_priority: u8,
    pendsv_priority: u8,
    systick_priority: u8,
    /// AIRCR.PRIGROUP, as written.
    prigroup: u32,
    pub vtor: u32,
    pub sleep_on_exit: bool,
    pub sleep_deep: bool,
    sev_on_pend: bool,
    /// CCR.UNALIGN_TRP.
    pub unalign_trp: bool,
    systick: SysTick,
}

impl Scs {
    pub fn new(config: Config) -> Scs {
        Scs {
            config,
            pending: 0,
            active: 0,
            enabled: 0,
            lines: 0,
            irq_priority: [0; 32],
            svcall_priority: 0,
            pendsv_priority: 0,
            systick_priority: 0,
            prigroup: 0,
            vtor: 0,
            sleep_on_exit: false,
            sleep_deep: false,
            sev_on_pend: false,
            unalign_trp: false,
            systick: SysTick::new(config.systick_divider, config.systick_calib),
        }
    }

    // ---- exception state ----

    /// The external interrupts this chip has.
    fn irq_mask(&self) -> u32 {
        if self.config.irq_count >= 32 { u32::MAX } else { (1 << self.config.irq_count) - 1 }
    }

    /// Keep the bits of a priority, or of BASEPRI, that the NVIC
    /// implements. The rest read as zero (DDI 0403E.e B1.5.4).
    pub fn priority_bits(&self, value: u32) -> u8 {
        (value & (0xFF << (8 - self.config.priority_bits)) & 0xFF) as u8
    }

    pub fn priority(&self, number: u32) -> i32 {
        match number {
            NMI => -2,
            HARD_FAULT => -1,
            SVCALL => i32::from(self.svcall_priority),
            PENDSV => i32::from(self.pendsv_priority),
            SYSTICK => i32::from(self.systick_priority),
            n => i32::from(self.irq_priority[(n - IRQ0) as usize]),
        }
    }

    /// The priority the core runs at: that of the most urgent active
    /// exception, raised to 0 by PRIMASK.
    ///
    /// PRIGROUP is never high enough to split off a subpriority, so the
    /// group priority is the whole priority, and grouping changes nothing
    /// here.
    pub fn execution_priority(&self, primask: bool) -> i32 {
        let active = (0..64).filter(|n| self.active >> n & 1 != 0).map(|n| self.priority(n));
        let priority = active.min().unwrap_or(THREAD_PRIORITY);
        if primask { priority.min(0) } else { priority }
    }

    /// The most urgent pending exception that can be taken at all: system
    /// exceptions, and external interrupts that are enabled. Ties go to
    /// the lower exception number.
    pub fn most_urgent_pending(&self) -> Option<u32> {
        if self.pending == 0 {
            return None;
        }
        let irqs = u64::from(self.irq_mask()) << IRQ0;
        let candidates = (self.pending & !irqs) | (self.pending & u64::from(self.enabled) << IRQ0);
        (0..64).filter(|n| candidates >> n & 1 != 0).min_by_key(|&n| (self.priority(n), n))
    }

    /// The exception to take now, if any preempts the execution priority.
    pub fn to_take(&self, primask: bool) -> Option<u32> {
        self.most_urgent_pending().filter(|&n| self.priority(n) < self.execution_priority(primask))
    }

    pub fn is_active(&self, number: u32) -> bool {
        self.active >> number & 1 != 0
    }

    pub fn is_pending(&self, number: u32) -> bool {
        self.pending >> number & 1 != 0
    }

    /// How many exceptions are active.
    pub fn active_count(&self) -> u32 {
        self.active.count_ones()
    }

    pub fn set_pending(&mut self, number: u32) {
        self.pending |= 1 << number;
    }

    /// The core enters the handler.
    pub fn activate(&mut self, number: u32) {
        self.pending &= !(1 << number);
        self.active |= 1 << number;
    }

    /// The handler returns.
    pub fn deactivate(&mut self, number: u32) {
        self.active &= !(1 << number);
    }

    /// The interrupt request lines from the chip, bit n for IRQ n.
    ///
    /// Interrupts are level-sensitive: a line that is high makes its
    /// interrupt pending whenever the interrupt is not active, including
    /// after its handler returns or software clears it.
    pub fn set_lines(&mut self, lines: u32) -> Requests {
        self.lines = lines & self.irq_mask();
        self.latch()
    }

    /// Make the interrupts of high lines pending.
    pub fn latch(&mut self) -> Requests {
        let active_irqs = (self.active >> IRQ0) as u32;
        self.pend_irqs(self.lines & !active_irqs)
    }

    fn pend_irqs(&mut self, irqs: u32) -> Requests {
        let new = u64::from(irqs & self.irq_mask()) << IRQ0 & !self.pending;
        self.pending |= new;
        Requests { event: self.sev_on_pend && new != 0, ..Requests::default() }
    }

    /// The highest PRIGROUP whose group priority is still the whole of
    /// the implemented priority bits, so that grouping has no effect.
    ///
    /// DDI 0403E.e B1.5.4 table B1-7: PRIGROUP n makes bits [7:n+1] the
    /// group priority and bits [n:0] the subpriority.
    fn prigroup_moot(&self) -> u32 {
        7 - self.config.priority_bits
    }

    // ---- SysTick ----

    /// Bring SysTick up to `cycle`: reaching zero sets COUNTFLAG, and pends
    /// the SysTick exception if TICKINT is set.
    pub fn sync(&mut self, cycle: u64) {
        if self.systick.pends(cycle) {
            self.set_pending(SYSTICK);
        }
    }

    /// The next cycle at which SysTick will pend its exception, for a core
    /// that sleeps until then.
    pub fn next_event(&self) -> Option<u64> {
        self.systick.next_event()
    }

    // ---- registers ----

    /// Read a register. `ipsr` is the core's, for ICSR.
    pub fn read(&mut self, offset: u32, cycle: u64, ipsr: u32) -> Result<u32, ComponentFault> {
        self.sync(cycle);
        if let Some(value) = self.systick.read(offset, cycle) {
            return Ok(value);
        }
        let pending_irqs = (self.pending >> IRQ0) as u32;
        Ok(match offset {
            // INTLINESNUM: the interrupt lines in groups of 32, less one
            // (DDI 0403E.e B3.2.24).
            reg::ICTR => self.config.irq_count.div_ceil(32).saturating_sub(1),
            reg::ACTLR => 0,
            reg::NVIC_ISER0 | reg::NVIC_ICER0 => self.enabled,
            reg::NVIC_ISPR0 | reg::NVIC_ICPR0 => pending_irqs,
            reg::NVIC_IABR0 => (self.active >> IRQ0) as u32 & self.irq_mask(),
            reg::NVIC_IPR0..=reg::NVIC_IPR7 => {
                let first = (offset - reg::NVIC_IPR0) as usize;
                (0..4).map(|i| u32::from(self.irq_priority[first + i]) << (8 * i)).sum()
            }
            reg::CPUID => self.config.cpuid,
            reg::ICSR => {
                let vectpending = self.most_urgent_pending().unwrap_or(0);
                // RETTOBASE is UNKNOWN in Thread mode (B3.2.4). The model
                // gives what it gives in Handler mode: whether any exception
                // other than IPSR's is active.
                let others = self.active & !(1 << ipsr) != 0;
                u32::from(self.is_active(NMI)) << 31
                    | u32::from(self.is_pending(PENDSV)) << 28
                    | u32::from(self.is_pending(SYSTICK)) << 26
                    | u32::from(pending_irqs != 0) << 22
                    | (vectpending & 0x1FF) << 12
                    | u32::from(!others) << 11
                    | (ipsr & 0x1FF)
            }
            reg::VTOR => self.vtor,
            reg::AIRCR => 0xFA05_0000 | self.prigroup << 8,
            reg::SCR => {
                u32::from(self.sleep_on_exit) << 1
                    | u32::from(self.sleep_deep) << 2
                    | u32::from(self.sev_on_pend) << 4
            }
            reg::CCR => CCR_RESET | if self.unalign_trp { UNALIGN_TRP } else { 0 },
            reg::SHPR2 => u32::from(self.svcall_priority) << 24,
            reg::SHPR3 => {
                u32::from(self.systick_priority) << 24 | u32::from(self.pendsv_priority) << 16
            }
            _ => return Err(UNMODELLED),
        })
    }

    /// Write a register.
    pub fn write(
        &mut self,
        offset: u32,
        value: u32,
        cycle: u64,
        pc: u32,
    ) -> Result<Requests, ComponentFault> {
        self.sync(cycle);
        if self.systick.write(offset, value, cycle) {
            return Ok(Requests::default());
        }
        let mut requests = Requests::default();
        match offset {
            // ACTLR disables parts of the processor's pipeline and write
            // buffer (100166 0001-04 section 4.2), which the model does not
            // have.
            reg::ACTLR if value != 0 => {
                return Err(ComponentFault::Unmodelled { what: "ACTLR's disable bits" });
            }
            reg::ICTR | reg::ACTLR | reg::CPUID | reg::NVIC_IABR0 => {}
            reg::NVIC_ISER0 => self.enabled |= value & self.irq_mask(),
            reg::NVIC_ICER0 => self.enabled &= !value,
            reg::NVIC_ISPR0 => requests = self.pend_irqs(value),
            reg::NVIC_ICPR0 => {
                self.pending &= !(u64::from(value) << IRQ0);
                // A line still high makes its interrupt pending again.
                requests = self.latch();
            }
            reg::NVIC_IPR0..=reg::NVIC_IPR7 => {
                let first = (offset - reg::NVIC_IPR0) as usize;
                for i in 0..4 {
                    self.irq_priority[first + i] = self.priority_bits(value >> (8 * i));
                }
            }
            reg::ICSR => {
                if value & (1 << 31) != 0 {
                    self.set_pending(NMI);
                }
                for (set, clear, number) in [(28, 27, PENDSV), (26, 25, SYSTICK)] {
                    match (value >> set & 1 != 0, value >> clear & 1 != 0) {
                        (true, true) => {
                            return Err(ComponentFault::Unpredictable {
                                pc,
                                what: "setting and clearing a pending bit in ICSR at once",
                            });
                        }
                        (true, false) => self.set_pending(number),
                        (false, true) => self.pending &= !(1 << number),
                        (false, false) => {}
                    }
                }
            }
            reg::VTOR => self.vtor = self.checked_vtor(value, pc)?,
            reg::AIRCR => requests.reset = self.write_aircr(value, pc)?,
            reg::SCR => {
                self.sleep_on_exit = value & 2 != 0;
                self.sleep_deep = value & 4 != 0;
                self.sev_on_pend = value & 16 != 0;
            }
            reg::CCR if value & !UNALIGN_TRP != CCR_RESET => {
                return Err(ComponentFault::Unmodelled {
                    what: "CCR other than its reset value, apart from UNALIGN_TRP",
                });
            }
            reg::CCR => self.unalign_trp = value & UNALIGN_TRP != 0,
            reg::SHPR2 => self.svcall_priority = self.priority_bits(value >> 24),
            // PRI_12, DebugMonitor's priority (B3.2.12).
            reg::SHPR3 if value & 0xFF != 0 => {
                return Err(ComponentFault::Unmodelled { what: "DebugMonitor (SHPR3 PRI_12)" });
            }
            reg::SHPR3 => {
                self.systick_priority = self.priority_bits(value >> 24);
                self.pendsv_priority = self.priority_bits(value >> 16);
            }
            _ => return Err(UNMODELLED),
        }
        Ok(requests)
    }

    /// What a write makes VTOR.
    ///
    /// DDI 0403E.e B3.2.5 gives TBLOFF as bits [31:7], where "one or two of
    /// the high-order bits ... can be implemented as RAZ/WI". PM0214 rev 10
    /// section 4.4.4 gives bits [29:9] for ST's Cortex-M4, with bits [31:30]
    /// reserved. Until a test on hardware settles bits [31:30], a write that
    /// sets them faults.
    ///
    /// The table must be aligned to its size, rounded up to a power of two,
    /// and at least 32 words (B1.5.3). A smaller alignment is UNPREDICTABLE.
    fn checked_vtor(&self, value: u32, pc: u32) -> Result<u32, ComponentFault> {
        if value >> 30 != 0 {
            return Err(ComponentFault::Unmodelled {
                what: "VTOR bits [31:30], which DDI 0403 and PM0214 disagree on",
            });
        }
        let entries = IRQ0 + self.config.irq_count;
        let alignment = (4 * entries).next_power_of_two().max(128);
        if value & (alignment - 1) != 0 {
            return Err(ComponentFault::Unpredictable {
                pc,
                what: "a vector table offset that is not aligned to the table's size",
            });
        }
        Ok(value)
    }

    /// Write AIRCR. Returns whether SYSRESETREQ was written.
    fn write_aircr(&mut self, value: u32, pc: u32) -> Result<bool, ComponentFault> {
        // Without the key, the write is ignored (DDI 0403E.e B3.2.6).
        if value >> 16 != 0x05FA {
            return Ok(false);
        }
        if value & 3 != 0 {
            return Err(ComponentFault::Unpredictable {
                pc,
                what: "VECTRESET or VECTCLRACTIVE written outside debug state",
            });
        }
        let prigroup = value >> 8 & 7;
        if prigroup > self.prigroup_moot() {
            return Err(ComponentFault::Unmodelled {
                what: "priority grouping with a subpriority (AIRCR PRIGROUP)",
            });
        }
        self.prigroup = prigroup;
        Ok(value & 4 != 0)
    }
}
