//! The System Control Space: the Cortex-M0+'s own registers at 0xE000_E000
//! (SysTick, the NVIC and the System Control Block) and the exception
//! state they control.
//!
//! Sources: ARMv6-M Architecture Reference Manual (DDI 0419E), B1.5 "ARMv6-M
//! exception model", B3.2 "System Control Space (SCS)", B3.3 "The system
//! timer, SysTick" and B3.4 "Nested Vectored Interrupt Controller, NVIC".
//
// SysTick lives here rather than as a peripheral on the chip's bus: its
// counter is plain arithmetic on the core's cycle count, and reaching zero
// sets a bit in ICSR, which belongs to the core.

use microsim_core::ComponentFault;

use crate::Config;

/// The fault for an access to a System Control Space register without a model.
const UNMODELLED: ComponentFault =
    ComponentFault::Unmodelled { what: "this System Control Space register" };

pub const BASE: u32 = 0xE000_E000;
pub const LAST: u32 = 0xE000_EFFF;

/// Exception numbers.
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
    pub const SYST_CSR: u32 = 0x010;
    pub const SYST_RVR: u32 = 0x014;
    pub const SYST_CVR: u32 = 0x018;
    pub const SYST_CALIB: u32 = 0x01C;
    pub const NVIC_ISER: u32 = 0x100;
    pub const NVIC_ICER: u32 = 0x180;
    pub const NVIC_ISPR: u32 = 0x200;
    pub const NVIC_ICPR: u32 = 0x280;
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

/// What a register write asks of the core, besides changing state here.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Requests {
    /// An interrupt became pending and SEVONPEND is set: an event for WFE.
    pub event: bool,
    /// AIRCR.SYSRESETREQ was written.
    pub reset: bool,
}

/// The system timer: a 24-bit counter that counts down to zero and
/// reloads.
///
/// Its value is computed from the tick count since the last register
/// write, so it needs no work per cycle.
#[derive(Clone, Debug)]
struct SysTick {
    enable: bool,
    tickint: bool,
    /// Count the core clock rather than the reference clock.
    core_clock: bool,
    reload: u32,
    /// The counter value at cycle `anchor`.
    value: u32,
    anchor: u64,
    countflag: bool,
    /// Zero crossings up to this cycle have been counted.
    synced: u64,
    /// The reference clock as a divider of the core clock, if the chip
    /// has one.
    // TODO: on hardware, check how the reference clock's edges line up
    // with the core clock's. The model assumes every `divider`-th cycle,
    // counting from power-on.
    divider: Option<u32>,
}

impl SysTick {
    /// Clock ticks in the cycles `(from, to]`.
    fn ticks(&self, from: u64, to: u64) -> u64 {
        match (self.core_clock, self.divider) {
            (false, Some(d)) => to / u64::from(d) - from / u64::from(d),
            _ => to - from,
        }
    }

    /// The cycle of the `t`-th tick after the anchor.
    fn cycle_of_tick(&self, t: u64) -> u64 {
        match (self.core_clock, self.divider) {
            (false, Some(d)) => (self.anchor / u64::from(d) + t) * u64::from(d),
            _ => self.anchor + t,
        }
    }

    /// The counter `t` ticks after the anchor. At zero, the next tick
    /// reloads; the tick after the reload counts down.
    fn value_after(&self, t: u64) -> u32 {
        let (v, r) = (u64::from(self.value), u64::from(self.reload));
        if t <= v { (v - t) as u32 } else { (r - (t - v - 1) % (r + 1)) as u32 }
    }

    /// How many times the counter has gone from 1 to 0 in the first `t`
    /// ticks after the anchor.
    fn crossings(&self, t: u64) -> u64 {
        let (v, r) = (u64::from(self.value), u64::from(self.reload));
        let first = u64::from(v >= 1 && t >= v);
        let later = if r >= 1 && t > v { (t - v) / (r + 1) } else { 0 };
        first + later
    }

    /// The tick after `t` at which the counter next goes from 1 to 0.
    fn next_crossing(&self, t: u64) -> Option<u64> {
        let (v, r) = (u64::from(self.value), u64::from(self.reload));
        if v >= 1 && t < v {
            Some(v)
        } else if r >= 1 {
            Some(v + ((t.max(v) - v) / (r + 1) + 1) * (r + 1))
        } else {
            None
        }
    }

    fn value_at(&self, cycle: u64) -> u32 {
        if self.enable { self.value_after(self.ticks(self.anchor, cycle)) } else { self.value }
    }

    /// Count the zero crossings up to `cycle`. Returns whether there were
    /// any.
    fn sync(&mut self, cycle: u64) -> bool {
        let crossed = self.enable
            && self.crossings(self.ticks(self.anchor, cycle))
                > self.crossings(self.ticks(self.anchor, self.synced));
        self.countflag |= crossed;
        self.synced = self.synced.max(cycle);
        crossed
    }

    /// Start counting afresh from the value at `cycle`, before a change.
    fn reanchor(&mut self, cycle: u64) {
        self.value = self.value_at(cycle);
        self.anchor = cycle;
    }

    /// The cycle at which the counter next goes from 1 to 0.
    fn next_crossing_cycle(&self) -> Option<u64> {
        if !self.enable {
            return None;
        }
        let t = self.next_crossing(self.ticks(self.anchor, self.synced))?;
        Some(self.cycle_of_tick(t))
    }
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
    pub vtor: u32,
    pub sleep_on_exit: bool,
    pub sleep_deep: bool,
    sev_on_pend: bool,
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
            vtor: 0,
            sleep_on_exit: false,
            sleep_deep: false,
            sev_on_pend: false,
            systick: SysTick {
                enable: false,
                tickint: false,
                core_clock: config.systick_divider.is_none(),
                reload: 0,
                value: 0,
                anchor: 0,
                countflag: false,
                synced: 0,
                divider: config.systick_divider,
            },
        }
    }

    // ---- exception state ----

    /// The external interrupts this chip has.
    fn irq_mask(&self) -> u32 {
        if self.config.irq_count >= 32 { u32::MAX } else { (1 << self.config.irq_count) - 1 }
    }

    /// Keep the priority bits the core implements; the rest read as zero.
    fn priority_bits(&self, value: u32) -> u8 {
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

    /// A pending exception the core would take at the given execution
    /// priority, if one is waiting.
    pub fn to_take_after(&self, without: u32, primask: bool) -> Option<u32> {
        let mut after = self.clone();
        after.deactivate(without);
        after.to_take(primask)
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

    // ---- SysTick ----

    /// Bring SysTick up to `cycle`: reaching zero sets COUNTFLAG, and pends
    /// the SysTick exception if TICKINT is set.
    pub fn sync(&mut self, cycle: u64) {
        if self.systick.sync(cycle) && self.systick.tickint {
            self.set_pending(SYSTICK);
        }
    }

    /// The next cycle at which SysTick will pend its exception, for a core
    /// that sleeps until then.
    pub fn next_event(&self) -> Option<u64> {
        if self.systick.tickint { self.systick.next_crossing_cycle() } else { None }
    }

    // ---- registers ----

    /// Read a register. `ipsr` is the core's, for ICSR.
    pub fn read(&mut self, offset: u32, cycle: u64, ipsr: u32) -> Result<u32, ComponentFault> {
        self.sync(cycle);
        let pending_irqs = (self.pending >> IRQ0) as u32;
        Ok(match offset {
            reg::SYST_CSR => {
                let st = &mut self.systick;
                let value = u32::from(st.enable)
                    | u32::from(st.tickint) << 1
                    | u32::from(st.core_clock) << 2
                    | u32::from(st.countflag) << 16;
                st.countflag = false;
                value
            }
            reg::SYST_RVR => self.systick.reload,
            reg::SYST_CVR => self.systick.value_at(cycle),
            reg::SYST_CALIB => self.config.systick_calib,
            reg::NVIC_ISER | reg::NVIC_ICER => self.enabled,
            reg::NVIC_ISPR | reg::NVIC_ICPR => pending_irqs,
            reg::NVIC_IPR0..=reg::NVIC_IPR7 => {
                let first = (offset - reg::NVIC_IPR0) as usize;
                (0..4).map(|i| u32::from(self.irq_priority[first + i]) << (8 * i)).sum()
            }
            reg::CPUID => self.config.cpuid,
            reg::ICSR => {
                let vectpending = self.most_urgent_pending().unwrap_or(0);
                u32::from(self.is_pending(NMI)) << 31
                    | u32::from(self.is_pending(PENDSV)) << 28
                    | u32::from(self.is_pending(SYSTICK)) << 26
                    | u32::from(pending_irqs != 0) << 22
                    | (vectpending & 0x1FF) << 12
                    | (ipsr & 0x1FF)
            }
            reg::VTOR if self.config.vtor => self.vtor,
            reg::VTOR => 0,
            reg::AIRCR => 0xFA05_0000,
            reg::SCR => {
                u32::from(self.sleep_on_exit) << 1
                    | u32::from(self.sleep_deep) << 2
                    | u32::from(self.sev_on_pend) << 4
            }
            // STKALIGN and UNALIGN_TRP, fixed on ARMv6-M.
            reg::CCR => 0x208,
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
        let mut requests = Requests::default();
        match offset {
            reg::SYST_CSR => {
                let st = &mut self.systick;
                st.reanchor(cycle);
                st.enable = value & 1 != 0;
                st.tickint = value & 2 != 0;
                // Without a reference clock, CLKSOURCE reads as one.
                st.core_clock = value & 4 != 0 || st.divider.is_none();
            }
            reg::SYST_RVR => {
                self.systick.reanchor(cycle);
                self.systick.reload = value & 0x00FF_FFFF;
            }
            reg::SYST_CVR => {
                // Any write clears the counter and COUNTFLAG, without an
                // exception.
                let st = &mut self.systick;
                st.reanchor(cycle);
                st.value = 0;
                st.countflag = false;
            }
            reg::SYST_CALIB | reg::CPUID | reg::CCR => {}
            reg::NVIC_ISER => self.enabled |= value & self.irq_mask(),
            reg::NVIC_ICER => self.enabled &= !value,
            reg::NVIC_ISPR => requests = self.pend_irqs(value),
            reg::NVIC_ICPR => {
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
            // TBLOFF is bits [31:8] on the Cortex-M0+ (DDI 0484C table 4-1).
            reg::VTOR if self.config.vtor => self.vtor = value & 0xFFFF_FF00,
            reg::VTOR => {}
            reg::AIRCR => {
                // Without the key, the write is ignored.
                if value >> 16 == 0x05FA {
                    if value & 2 != 0 {
                        return Err(ComponentFault::Unpredictable {
                            pc,
                            what: "VECTCLRACTIVE written outside debug state",
                        });
                    }
                    requests.reset = value & 4 != 0;
                }
            }
            reg::SCR => {
                self.sleep_on_exit = value & 2 != 0;
                self.sleep_deep = value & 4 != 0;
                self.sev_on_pend = value & 16 != 0;
            }
            reg::SHPR2 => self.svcall_priority = self.priority_bits(value >> 24),
            reg::SHPR3 => {
                self.systick_priority = self.priority_bits(value >> 24);
                self.pendsv_priority = self.priority_bits(value >> 16);
            }
            _ => return Err(UNMODELLED),
        }
        Ok(requests)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn systick(value: u32, reload: u32) -> SysTick {
        SysTick {
            enable: true,
            tickint: true,
            core_clock: true,
            reload,
            value,
            anchor: 0,
            countflag: false,
            synced: 0,
            divider: None,
        }
    }

    /// The counter tick by tick, as B3.3.1 "SysTick operation"
    /// describes it: at zero, the next tick reloads; otherwise it counts
    /// down, and going from 1 to 0 is the event.
    fn naive(value: u32, reload: u32, ticks: u64) -> (Vec<u32>, Vec<u64>) {
        let (mut v, mut values, mut crossings) = (value, vec![value], vec![]);
        for t in 1..=ticks {
            if v == 0 {
                v = reload;
            } else {
                v -= 1;
                if v == 0 {
                    crossings.push(t);
                }
            }
            values.push(v);
        }
        (values, crossings)
    }

    /// SysTick's closed-form arithmetic gives the same values and zero
    /// crossings as counting tick by tick.
    #[test]
    fn systick_arithmetic_matches_counting_tick_by_tick() {
        for value in 0..6 {
            for reload in 0..6 {
                let st = systick(value, reload);
                let (values, crossings) = naive(value, reload, 40);
                for t in 0..=40u64 {
                    assert_eq!(
                        st.value_after(t),
                        values[t as usize],
                        "value {value} reload {reload} tick {t}"
                    );
                    let expected = crossings.iter().filter(|&&c| c <= t).count() as u64;
                    assert_eq!(st.crossings(t), expected, "value {value} reload {reload} tick {t}");
                    let next = crossings.iter().copied().find(|&c| c > t);
                    if t < 30 {
                        assert_eq!(
                            st.next_crossing(t),
                            next,
                            "value {value} reload {reload} tick {t}"
                        );
                    }
                }
            }
        }
    }

    /// On the reference clock, SysTick counts once every divider cycles.
    ///
    /// DDI 0419E section B3.3.3: CLKSOURCE = 0 selects the external reference
    /// clock.
    #[test]
    fn the_reference_clock_ticks_every_divider_cycles() {
        let mut st = systick(3, 9);
        st.core_clock = false;
        st.divider = Some(8);
        st.anchor = 5;
        // Ticks at cycles 8, 16 and 24: the counter is 0 from cycle 24.
        assert_eq!(st.value_at(23), 1);
        assert_eq!(st.value_at(24), 0);
        assert_eq!(st.next_crossing_cycle(), Some(24));
    }

    fn scs() -> Scs {
        Scs::new(Config { irq_count: 8, ..Config::cortex_m0plus() })
    }

    /// Priority fields keep only their top two bits, the ones the Cortex-M0+
    /// has.
    ///
    /// DDI 0419E sections B3.4.7 and B3.2.10: each priority is the top bits of
    /// its byte, and the rest are RAZ/WI. DDI 0484C section 2.1 gives the
    /// Cortex-M0+ four priority levels.
    #[test]
    fn priority_registers_keep_only_the_implemented_bits() {
        let mut scs = scs();
        scs.write(reg::NVIC_IPR0, 0xFFFF_FFFF, 0, 0).unwrap();
        assert_eq!(scs.read(reg::NVIC_IPR0, 0, 0), Ok(0xC0C0_C0C0));
        scs.write(reg::SHPR3, 0x7F7F_FFFF, 0, 0).unwrap();
        assert_eq!(scs.read(reg::SHPR3, 0, 0), Ok(0x4040_0000));
    }

    /// The enable and pending registers have a bit for each of the chip's
    /// interrupts, and the others read as 0.
    ///
    /// DDI 0419E sections B3.4.3 to B3.4.6: writing 1 to a set or clear
    /// register sets or clears the bit, writing 0 has no effect, and both read
    /// the state.
    #[test]
    fn enable_and_pending_registers_cover_only_the_chips_interrupts() {
        let mut scs = scs();
        scs.write(reg::NVIC_ISER, 0xFFFF_FFFF, 0, 0).unwrap();
        assert_eq!(scs.read(reg::NVIC_ICER, 0, 0), Ok(0xFF));
        scs.write(reg::NVIC_ICER, 0x0F, 0, 0).unwrap();
        assert_eq!(scs.read(reg::NVIC_ISER, 0, 0), Ok(0xF0));
        scs.write(reg::NVIC_ISPR, 0x1_0005, 0, 0).unwrap();
        assert_eq!(scs.read(reg::NVIC_ICPR, 0, 0), Ok(0x05));
        scs.write(reg::NVIC_ICPR, 0x01, 0, 0).unwrap();
        assert_eq!(scs.read(reg::NVIC_ISPR, 0, 0), Ok(0x04));
    }

    /// Clearing the pending bit of an interrupt whose line is still high leaves
    /// it pending.
    ///
    /// DDI 0419E section B3.4.1: a level-sensitive interrupt "still asserted on
    /// return from the ISR" becomes pending again. The model takes a high line
    /// as pending at every moment, so clearing it in ICPR does not stick
    /// either.
    #[test]
    fn a_high_line_keeps_its_interrupt_pending() {
        let mut scs = scs();
        scs.set_lines(0b10);
        scs.write(reg::NVIC_ICPR, 0b10, 0, 0).unwrap();
        assert_eq!(scs.read(reg::NVIC_ISPR, 0, 0), Ok(0b10));
        scs.set_lines(0);
        scs.write(reg::NVIC_ICPR, 0b10, 0, 0).unwrap();
        assert_eq!(scs.read(reg::NVIC_ISPR, 0, 0), Ok(0));
    }

    /// CPUID, CCR and AIRCR read as defined, AIRCR resets the chip only with
    /// its key, and VTOR keeps bits [31:8].
    ///
    /// DDI 0484C section 4.2.1: CPUID is 0x410CC601 on r0p1. DDI 0419E section
    /// B3.2.8: STKALIGN and UNALIGN_TRP are Read-As-One. DDI 0484C table 4-1:
    /// VTOR holds "bits[31:8] of the vector table address".
    ///
    /// Not settled: DDI 0419E section B3.2.6 calls a write without the key
    /// UNPREDICTABLE and VECTKEYSTAT UNKNOWN. The model ignores such writes and
    /// reads 0xFA05, as ARMv7-M does.
    #[test]
    fn fixed_registers_read_as_the_architecture_defines() {
        let mut scs = scs();
        assert_eq!(scs.read(reg::CPUID, 0, 0), Ok(0x410C_C601));
        assert_eq!(scs.read(reg::CCR, 0, 0), Ok(0x208));
        assert_eq!(scs.read(reg::AIRCR, 0, 0), Ok(0xFA05_0000));
        // Without the key, AIRCR ignores writes.
        assert_eq!(scs.write(reg::AIRCR, 4, 0, 0), Ok(Requests::default()));
        assert_eq!(
            scs.write(reg::AIRCR, 0x05FA_0004, 0, 0),
            Ok(Requests { reset: true, event: false })
        );
        scs.write(reg::VTOR, 0x2000_01FF, 0, 0).unwrap();
        assert_eq!(scs.read(reg::VTOR, 0, 0), Ok(0x2000_0100));
    }

    /// ICSR sets and clears PendSV and SysTick, and VECTPENDING names the most
    /// urgent pending exception.
    ///
    /// DDI 0419E section B3.2.4: writing PENDSTSET and PENDSTCLR "to '1'
    /// concurrently is UNPREDICTABLE". Section B1.5.4: of equal priorities, the
    /// lower exception number goes first.
    #[test]
    fn icsr_sets_and_clears_pendsv_and_systick() {
        let mut scs = scs();
        scs.write(reg::ICSR, 1 << 28 | 1 << 26, 0, 0).unwrap();
        assert_eq!(scs.read(reg::ICSR, 0, 0).unwrap() & (1 << 28 | 1 << 26), 1 << 28 | 1 << 26);
        // VECTPENDING: SysTick and PendSV have the same priority, so the
        // lower number, PendSV (14), comes first.
        assert_eq!(scs.read(reg::ICSR, 0, 0).unwrap() >> 12 & 0x1FF, 14);
        scs.write(reg::ICSR, 1 << 27, 0, 0).unwrap();
        assert_eq!(scs.read(reg::ICSR, 0, 0).unwrap() >> 12 & 0x1FF, 15);
        assert!(matches!(
            scs.write(reg::ICSR, 3 << 25, 0, 0),
            Err(ComponentFault::Unpredictable { .. })
        ));
    }

    /// SysTick reloads, counts down and sets COUNTFLAG on reaching 0, which a
    /// read of SYST_CSR clears.
    ///
    /// DDI 0419E section B3.3.3: "COUNTFLAG is cleared to 0 by a read of this
    /// register, and by any write to the Current Value register". Section
    /// B3.3.4: RELOAD is bits [23:0]. Section B3.3.5: "Any write to the
    /// register clears the register to 0."
    #[test]
    fn systick_registers_count_and_report_reaching_zero() {
        let mut scs = scs();
        scs.write(reg::SYST_RVR, 0xFFFF_FFFF, 0, 0).unwrap();
        assert_eq!(scs.read(reg::SYST_RVR, 0, 0), Ok(0x00FF_FFFF));
        scs.write(reg::SYST_RVR, 4, 0, 0).unwrap();
        // Enabled at cycle 10 with the counter at 0: it reloads at 11 and
        // reaches 0 at 15.
        scs.write(reg::SYST_CSR, 0b111, 10, 0).unwrap();
        assert_eq!(scs.read(reg::SYST_CVR, 11, 0), Ok(4));
        assert_eq!(scs.read(reg::SYST_CVR, 14, 0), Ok(1));
        assert_eq!(scs.read(reg::SYST_CSR, 14, 0).unwrap() >> 16, 0);
        assert!(!scs.is_pending(SYSTICK));
        assert_eq!(scs.read(reg::SYST_CSR, 15, 0).unwrap() >> 16, 1, "COUNTFLAG");
        assert_eq!(
            scs.read(reg::SYST_CSR, 15, 0).unwrap() >> 16,
            0,
            "reading CSR clears COUNTFLAG"
        );
        assert!(scs.is_pending(SYSTICK));
        assert_eq!(scs.next_event(), Some(20));
        // Writing CVR clears it and starts again from the reload.
        scs.write(reg::SYST_CVR, 123, 17, 0).unwrap();
        assert_eq!(scs.read(reg::SYST_CVR, 17, 0), Ok(0));
        assert_eq!(scs.read(reg::SYST_CVR, 18, 0), Ok(4));
        // Disabled, it holds its value.
        scs.write(reg::SYST_CSR, 0, 19, 0).unwrap();
        assert_eq!(scs.read(reg::SYST_CVR, 1000, 0), Ok(3));
        assert_eq!(scs.next_event(), None);
    }

    /// Without a reference clock, CLKSOURCE reads as 1.
    ///
    /// DDI 0419E section B3.3.3: "If no external clock is provided, this bit
    /// reads as one and ignores writes."
    #[test]
    fn without_a_reference_clock_clksource_reads_as_one() {
        let mut scs = scs();
        scs.write(reg::SYST_CSR, 0, 0, 0).unwrap();
        assert_eq!(scs.read(reg::SYST_CSR, 0, 0), Ok(0b100));
    }
}
