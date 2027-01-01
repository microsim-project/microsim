//! The Nested Vectored Interrupt Controller, and which exceptions are
//! pending and active, with their priorities: what the ARMv7-M core and the
//! ARMv8-M one have in common.
//!
//! Each core has its own System Control Space around it, with the registers
//! in which they differ.
//!
//! Sections are those of the ARMv7-M Architecture Reference Manual (DDI
//! 0403E.e): B1.5 "Armv7-M exception model" and B3.4 "Nested Vectored
//! Interrupt Controller, NVIC". The ARMv8-M one (DDI 0553B.z) has the same
//! rules for a core without the Security Extension, in section B3 and in the
//! registers of section D1.2.

use microsim_core::ComponentFault;

/// Exception numbers (DDI 0403E.e B1.5.2).
pub mod exception {
    pub const NMI: u32 = 2;
    pub const HARD_FAULT: u32 = 3;
    pub const MEM_MANAGE: u32 = 4;
    pub const BUS_FAULT: u32 = 5;
    pub const USAGE_FAULT: u32 = 6;
    /// SecureFault, which only an ARMv8-M core with the Security Extension has.
    pub const SECURE_FAULT: u32 = 7;
    pub const SVCALL: u32 = 11;
    pub const DEBUG_MONITOR: u32 = 12;
    pub const PENDSV: u32 = 14;
    pub const SYSTICK: u32 = 15;
    /// The exception number of external interrupt 0.
    pub const IRQ0: u32 = 16;
}

use exception::*;

/// The most external interrupts that the model takes.
///
/// They are those of a Cortex-M4: "The processor supports a maximum of 240
/// external interrupts" (100166 0001-04 section 6.2.2). A Cortex-M33 can have
/// 480 (100230 0004-00 section B4.1.2).
pub const MAX_IRQS: u32 = 240;

/// The line with which a peripheral of an ARMv7-M or ARMv8-M chip requests the
/// NMI: the last that the chip has, past [`MAX_IRQS`].
pub const NMI_LINE: u32 = 255;

/// The execution priority of Thread mode with nothing active: lower than
/// any configurable priority.
const THREAD_PRIORITY: i32 = 256;

/// The system exceptions whose priority SHPR1 to SHPR3 set (DDI 0403E.e
/// B3.2.10 to B3.2.12): MemManage, BusFault, UsageFault, SVCall,
/// DebugMonitor, PendSV and SysTick. The other fields are reserved.
const SYSTEM_PRIORITIES: [u32; 7] =
    [MEM_MANAGE, BUS_FAULT, USAGE_FAULT, SVCALL, DEBUG_MONITOR, PENDSV, SYSTICK];

/// The offsets of the NVIC's registers from the System Control Space's
/// base.
pub(crate) mod reg {
    pub const ISER0: u32 = 0x100;
    pub const ICER0: u32 = 0x180;
    pub const ICER15: u32 = 0x1BC;
    pub const ISPR0: u32 = 0x200;
    pub const ISPR15: u32 = 0x23C;
    pub const ICPR15: u32 = 0x2BC;
    pub const IABR0: u32 = 0x300;
    pub const IABR15: u32 = 0x33C;
    pub const IPR0: u32 = 0x400;
    pub const IPR123: u32 = 0x5EC;
}

/// A set of exception numbers, 0 to 255.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Set([u64; 4]);

impl Set {
    pub fn contains(&self, n: u32) -> bool {
        self.0[(n / 64) as usize] >> (n % 64) & 1 != 0
    }

    pub fn insert(&mut self, n: u32) {
        self.0[(n / 64) as usize] |= 1 << (n % 64);
    }

    pub fn remove(&mut self, n: u32) {
        self.0[(n / 64) as usize] &= !(1 << (n % 64));
    }

    pub fn is_empty(&self) -> bool {
        self.0 == [0; 4]
    }

    pub fn len(&self) -> u32 {
        self.0.iter().map(|word| word.count_ones()).sum()
    }

    /// The members, from the lowest.
    pub fn iter(self) -> impl Iterator<Item = u32> {
        self.0.into_iter().enumerate().flat_map(|(i, word)| {
            let mut bits = word;
            std::iter::from_fn(move || {
                let bit = (bits != 0).then(|| bits.trailing_zeros())?;
                bits &= bits - 1;
                Some(64 * i as u32 + bit)
            })
        })
    }

    pub fn union(self, other: Set) -> Set {
        Set(std::array::from_fn(|i| self.0[i] | other.0[i]))
    }

    pub fn intersection(self, other: Set) -> Set {
        Set(std::array::from_fn(|i| self.0[i] & other.0[i]))
    }

    pub fn difference(self, other: Set) -> Set {
        Set(std::array::from_fn(|i| self.0[i] & !other.0[i]))
    }

    /// The 32 members from `start` on, as bits: bit i for `start + i`.
    pub(crate) fn word(&self, start: u32) -> u32 {
        (0..32).filter(|&i| start + i < 256 && self.contains(start + i)).map(|i| 1 << i).sum()
    }

    /// The set of `start + i` for each bit i of `bits`.
    pub(crate) fn from_word(start: u32, bits: u32) -> Set {
        let mut set = Set::default();
        for i in (0..32).filter(|&i| bits >> i & 1 != 0 && start + i < 256) {
            set.insert(start + i);
        }
        set
    }

    /// The set of external interrupts 0 to `count` - 1.
    fn irqs(count: u32) -> Set {
        Set::of(IRQ0..IRQ0 + count)
    }

    /// The set of `numbers`.
    pub(crate) fn of(numbers: impl IntoIterator<Item = u32>) -> Set {
        let mut set = Set::default();
        for n in numbers {
            set.insert(n);
        }
        set
    }
}

/// The group priority of `priority` with AIRCR.PRIGROUP `prigroup`.
pub(crate) fn group(priority: i32, prigroup: u32) -> i32 {
    if priority < 0 { priority } else { priority & !((2 << prigroup) - 1) }
}

/// The core's priority masks, which raise its execution priority (DDI
/// 0403E.e B1.5.4, "Priority boosting").
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Masks {
    pub primask: bool,
    pub basepri: u8,
    pub faultmask: bool,
}

/// A bit of SHCSR that shows and sets the state of a system exception: the
/// bit, the exception, and whether the bit is the exception's pending state
/// rather than its active state.
pub(crate) type StateBit = (u32, u32, bool);

/// What the NVIC has of the system exceptions of a Security state that the
/// core is not in, for an ARMv8-M core with both: see [`Nvic::bank_swap`].
#[derive(Clone, Debug, Default)]
pub(crate) struct Bank {
    pending: Set,
    active: Set,
    system_priority: [u8; 16],
    pub(crate) prigroup: u32,
    pub(crate) sev_on_pend: bool,
}

impl Bank {
    pub(crate) fn pending(&self) -> Set {
        self.pending
    }

    pub(crate) fn active(&self) -> Set {
        self.active
    }

    pub(crate) fn priority(&self, number: u32) -> i32 {
        i32::from(self.system_priority[number as usize])
    }

    pub(crate) fn set_pending(&mut self, number: u32) {
        self.pending.insert(number);
    }

    pub(crate) fn deactivate(&mut self, number: u32) {
        self.active.remove(number);
    }
}

/// The state of every exception, and what decides which is taken.
#[derive(Clone, Debug)]
pub struct Nvic {
    irq_count: u32,
    priority_bits: u32,
    /// The external interrupts the chip has, by exception number.
    irqs: Set,
    /// Those of them that the registers show and change: all, but for the ones
    /// of the Secure state while an ARMv8-M core is in the Non-secure one.
    visible: Set,
    /// The exceptions that are an event for WFE when they become pending: all
    /// with SCR.SEVONPEND set.
    events: Set,
    pending: Set,
    active: Set,
    /// The external interrupts that are enabled, by exception number.
    enabled: Set,
    /// The external interrupts whose request line is high, by exception
    /// number, and the NMI if its line is.
    lines: Set,
    irq_priority: [u8; MAX_IRQS as usize],
    /// The priorities of the system exceptions, by exception number, of
    /// those in [`SYSTEM_PRIORITIES`].
    system_priority: [u8; 16],
    /// AIRCR.PRIGROUP, as written.
    pub(crate) prigroup: u32,
    /// SCR.SEVONPEND: an interrupt that becomes pending is an event for WFE.
    sev_on_pend: bool,
}

impl Nvic {
    /// An NVIC with `irq_count` external interrupts, and `priority_bits`
    /// bits in each priority.
    pub(crate) fn new(irq_count: u32, priority_bits: u32) -> Nvic {
        assert!(
            (1..=MAX_IRQS).contains(&irq_count),
            "the core has 1 to {MAX_IRQS} external interrupts"
        );
        Nvic {
            irq_count,
            priority_bits,
            irqs: Set::irqs(irq_count),
            visible: Set::irqs(irq_count),
            events: Set::default(),
            pending: Set::default(),
            active: Set::default(),
            enabled: Set::default(),
            lines: Set::default(),
            irq_priority: [0; MAX_IRQS as usize],
            system_priority: [0; 16],
            prigroup: 0,
            sev_on_pend: false,
        }
    }

    // ---- the Security states ----

    /// Change places with the `banked` system exceptions of the other Security
    /// state, in `other`, and with its AIRCR.PRIGROUP and SCR.SEVONPEND. The
    /// exceptions that the two states share stay.
    pub(crate) fn bank_swap(&mut self, other: &mut Bank, banked: Set) {
        for (own, other) in
            [(&mut self.pending, &mut other.pending), (&mut self.active, &mut other.active)]
        {
            let kept = own.difference(banked);
            let left = own.intersection(banked);
            *own = kept.union(*other);
            *other = left;
        }
        for n in banked.iter() {
            let n = n as usize;
            std::mem::swap(&mut self.system_priority[n], &mut other.system_priority[n]);
        }
        std::mem::swap(&mut self.prigroup, &mut other.prigroup);
        std::mem::swap(&mut self.sev_on_pend, &mut other.sev_on_pend);
    }

    /// Show only `irqs` in the registers.
    pub(crate) fn visible_set(&mut self, irqs: Set) {
        self.visible = irqs;
    }

    /// The external interrupts the chip has, by exception number.
    pub(crate) fn irqs(&self) -> Set {
        self.irqs
    }

    /// The exceptions that are active.
    pub(crate) fn active(&self) -> Set {
        self.active
    }

    /// The exceptions that are pending and not disabled in NVIC_ISERn.
    pub(crate) fn pending_and_enabled(&self) -> Set {
        self.pending.difference(self.irqs.difference(self.enabled))
    }

    // ---- priorities ----

    /// Keep the bits of a priority, or of BASEPRI, that the NVIC
    /// implements. The rest read as zero (DDI 0403E.e B1.5.4).
    pub fn priority_bits(&self, value: u32) -> u8 {
        (value & (0xFF << (8 - self.priority_bits)) & 0xFF) as u8
    }

    pub fn priority(&self, number: u32) -> i32 {
        match number {
            NMI => -2,
            HARD_FAULT => -1,
            n if n < IRQ0 => i32::from(self.system_priority[n as usize]),
            n => i32::from(self.irq_priority[(n - IRQ0) as usize]),
        }
    }

    /// The group priority of a priority: the bits above AIRCR.PRIGROUP's
    /// binary point (DDI 0403E.e B1.5.4 table B1-7). The fixed priorities
    /// of NMI and HardFault are their own group.
    fn group(&self, priority: i32) -> i32 {
        group(priority, self.prigroup)
    }

    /// The group priority of exception `number`, which decides whether it
    /// preempts.
    pub fn group_priority(&self, number: u32) -> i32 {
        self.group(self.priority(number))
    }

    /// The priority the core runs at: the group priority of the most
    /// urgent active exception, raised by the masks (DDI 0403E.e B1.5.4,
    /// ExecutionPriority()).
    pub fn execution_priority(&self, masks: Masks) -> i32 {
        let active = self.active.iter().map(|n| self.group_priority(n)).min();
        let boosted = if masks.faultmask {
            -1
        } else if masks.primask {
            0
        } else if masks.basepri != 0 {
            self.group(i32::from(masks.basepri))
        } else {
            THREAD_PRIORITY
        };
        active.unwrap_or(THREAD_PRIORITY).min(boosted)
    }

    /// The most urgent pending exception that can be taken at all: system
    /// exceptions, and external interrupts that are enabled. The
    /// subpriority sorts those of a group, and ties go to the lower
    /// exception number (B1.5.4).
    #[inline]
    pub fn most_urgent_pending(&self) -> Option<u32> {
        if self.pending.is_empty() {
            return None;
        }
        self.pending_and_enabled().iter().min_by_key(|&n| (self.priority(n), n))
    }

    /// The exception to take now, if its group priority preempts the
    /// execution priority.
    pub fn to_take(&self, masks: Masks) -> Option<u32> {
        let number = self.most_urgent_pending()?;
        (self.group_priority(number) < self.execution_priority(masks)).then_some(number)
    }

    // ---- exception state ----

    pub fn is_active(&self, number: u32) -> bool {
        self.active.contains(number)
    }

    /// The exceptions that are pending.
    pub(crate) fn pending(&self) -> Set {
        self.pending
    }

    pub fn is_pending(&self, number: u32) -> bool {
        self.pending.contains(number)
    }

    /// How many exceptions are active.
    pub fn active_count(&self) -> u32 {
        self.active.len()
    }

    pub fn set_pending(&mut self, number: u32) {
        self.pending.insert(number);
    }

    /// The core enters the handler.
    pub fn activate(&mut self, number: u32) {
        self.pending.remove(number);
        self.active.insert(number);
    }

    /// The handler returns.
    pub fn deactivate(&mut self, number: u32) {
        self.active.remove(number);
    }

    // ---- interrupt lines ----

    /// The interrupt request lines from the chip: bit n of word i for IRQ
    /// 64i + n, and at [`NMI_LINE`] the NMI's. Lines the chip does not have are
    /// ignored.
    ///
    /// Interrupts are level-sensitive: a line that is high makes its
    /// interrupt pending whenever the interrupt is not active, including
    /// after its handler returns or software clears it. Returns whether one
    /// becoming pending is an event for WFE.
    pub fn lines_set(&mut self, lines: &[u64]) -> bool {
        let mut set = Set::default();
        for (i, &word) in lines.iter().enumerate() {
            // Only the lines that are high: the chip passes all four words
            // at every step, and most lines are low.
            let mut high = word;
            while high != 0 {
                let n = IRQ0 + 64 * i as u32 + high.trailing_zeros();
                high &= high - 1;
                if n < IRQ0 + MAX_IRQS {
                    set.insert(n);
                }
            }
        }
        self.lines = set.intersection(self.irqs);
        if lines.get(NMI_LINE as usize / 64).is_some_and(|word| word >> (NMI_LINE % 64) & 1 != 0) {
            self.lines.insert(NMI);
        }
        self.latch()
    }

    /// Raise the NMI's line, until the lines are set again. Returns whether NMI
    /// becoming pending is an event for WFE.
    #[cfg(feature = "armv8m")]
    pub(crate) fn nmi_line_raise(&mut self) -> bool {
        self.lines.insert(NMI);
        self.latch()
    }

    /// Make the interrupts of high lines pending. Returns whether that is an
    /// event for WFE.
    pub fn latch(&mut self) -> bool {
        self.pend(self.lines.difference(self.active))
    }

    /// Make the external interrupts in `irqs` pending, of those that the
    /// registers show. Returns whether that is an event for WFE.
    fn pend_irqs(&mut self, irqs: Set) -> bool {
        self.pend(irqs.intersection(self.visible))
    }

    /// Make `exceptions` pending. Returns whether that is an event for WFE.
    fn pend(&mut self, exceptions: Set) -> bool {
        let new = exceptions.difference(self.pending);
        if new.is_empty() {
            return false;
        }
        self.pending = self.pending.union(new);
        !new.intersection(self.events).is_empty()
    }

    /// SCR.SEVONPEND.
    pub(crate) fn sev_on_pend(&self) -> bool {
        self.sev_on_pend
    }

    /// Write SCR.SEVONPEND, on a core with one Security state.
    pub(crate) fn sev_on_pend_set(&mut self, set: bool) {
        let events = if set { Set([u64::MAX; 4]) } else { Set::default() };
        self.events_set(set, events);
    }

    /// Write SCR.SEVONPEND, of one of two Security states, with `events` the
    /// exceptions that are now an event when they become pending.
    pub(crate) fn events_set(&mut self, sev_on_pend: bool, events: Set) {
        self.sev_on_pend = sev_on_pend;
        self.events = events;
    }

    // ---- registers ----

    /// The register of an NVIC bank, such as NVIC_ISERn, that `offset`
    /// is in: the exception number of its first interrupt. `None` past the
    /// registers the chip implements, which are reserved (DDI 0403E.e
    /// B3.4.2).
    fn bank(&self, offset: u32, first: u32) -> Option<u32> {
        let n = (offset - first) / 4;
        (n < self.irq_count.div_ceil(32)).then_some(IRQ0 + 32 * n)
    }

    /// The external interrupt whose priority is in byte 0 of NVIC_IPRn at
    /// `offset`. `None` past the registers the chip implements: a multiple
    /// of eight (B3.4.9), but no more than the Cortex-M4's NVIC_IPR0 to
    /// NVIC_IPR59 (100166 0001-04 table 6-1).
    fn priorities(&self, offset: u32) -> Option<usize> {
        let n = (offset - reg::IPR0) / 4;
        let implemented = (8 * self.irq_count.div_ceil(32)).min(MAX_IRQS / 4);
        (n < implemented).then_some(4 * n as usize)
    }

    /// Whether the registers show external interrupt `irq`. The priorities of
    /// those that the chip does not have are RAZ/WI (B3.4.2).
    fn shows(&self, irq: usize) -> bool {
        self.visible.contains(IRQ0 + irq as u32)
    }

    /// What ICTR reads as. INTLINESNUM is the interrupt lines in groups of
    /// 32, less one (B3.2.24).
    pub(crate) fn ictr(&self) -> u32 {
        self.irq_count.div_ceil(32) - 1
    }

    /// Read the NVIC register at `offset` from the System Control Space's
    /// base. `None` if the chip has none there.
    pub(crate) fn read(&self, offset: u32) -> Option<u32> {
        Some(match offset {
            reg::ISER0..=reg::ICER15 => {
                let start = self.bank(offset, offset & !0x7F)?;
                self.enabled.intersection(self.visible).word(start)
            }
            reg::ISPR0..=reg::ICPR15 => {
                let start = self.bank(offset, offset & !0x7F)?;
                self.pending.intersection(self.visible).word(start)
            }
            reg::IABR0..=reg::IABR15 => {
                let start = self.bank(offset, reg::IABR0)?;
                self.active.intersection(self.visible).word(start)
            }
            reg::IPR0..=reg::IPR123 => {
                let first = self.priorities(offset)?;
                (0..4)
                    .filter(|&i| self.shows(first + i))
                    .map(|i| u32::from(self.irq_priority[first + i]) << (8 * i))
                    .sum()
            }
            _ => return None,
        })
    }

    /// Write the NVIC register at `offset` from the System Control Space's
    /// base. Returns whether that is an event for WFE. `None` if the chip
    /// has no register there.
    pub(crate) fn write(&mut self, offset: u32, value: u32) -> Option<bool> {
        match offset {
            reg::ISER0..=reg::ICPR15 => {
                let first = offset & !0x7F;
                let irqs = Set::from_word(self.bank(offset, first)?, value);
                let irqs = irqs.intersection(self.visible);
                match first {
                    reg::ISER0 => self.enabled = self.enabled.union(irqs),
                    reg::ICER0 => self.enabled = self.enabled.difference(irqs),
                    reg::ISPR0 => return Some(self.pend_irqs(irqs)),
                    // NVIC_ICPRn.
                    _ => {
                        self.pending = self.pending.difference(irqs);
                        // A line still high makes its interrupt pending again.
                        return Some(self.latch());
                    }
                }
            }
            // Read-only.
            reg::IABR0..=reg::IABR15 => {
                self.bank(offset, reg::IABR0)?;
            }
            reg::IPR0..=reg::IPR123 => {
                let first = self.priorities(offset)?;
                for i in 0..4 {
                    if self.shows(first + i) {
                        self.irq_priority[first + i] = self.priority_bits(value >> (8 * i));
                    }
                }
            }
            _ => return None,
        }
        Some(false)
    }

    /// STIR: "the same effect as setting the NVIC ISPR bit" of the
    /// interrupt, if the chip has it (B3.2.26). Returns whether that is an
    /// event for WFE.
    pub(crate) fn stir_write(&mut self, value: u32) -> bool {
        let n = IRQ0 + (value & 0x1FF);
        let mut irq = Set::default();
        if n < IRQ0 + MAX_IRQS {
            irq.insert(n);
        }
        self.pend_irqs(irq)
    }

    /// What ICSR reads as, but for bit 31, NMI's. `ipsr` is the core's.
    pub(crate) fn icsr(&self, ipsr: u32) -> u32 {
        let vectpending = self.most_urgent_pending().unwrap_or(0);
        // RETTOBASE is UNKNOWN in Thread mode (B3.2.4). The model gives what
        // it gives in Handler mode: whether any exception other than IPSR's
        // is active.
        let mut others = self.active;
        others.remove(ipsr);
        u32::from(self.is_pending(PENDSV)) << 28
            | u32::from(self.is_pending(SYSTICK)) << 26
            | u32::from(!self.pending.intersection(self.irqs).is_empty()) << 22
            | (vectpending & 0x1FF) << 12
            | u32::from(others.is_empty()) << 11
            | (ipsr & 0x1FF)
    }

    /// Write ICSR, by the instruction at `pc`. `set_and_clear` has the bits
    /// that make an exception pending and that make it not, and the
    /// exception.
    pub(crate) fn icsr_write(
        &mut self,
        value: u32,
        set_and_clear: &[(u32, u32, u32)],
        pc: u32,
    ) -> Result<(), ComponentFault> {
        for &(set, clear, number) in set_and_clear {
            match (value >> set & 1 != 0, value >> clear & 1 != 0) {
                (true, true) => {
                    return Err(ComponentFault::Unpredictable {
                        pc,
                        what: "setting and clearing a pending bit in ICSR at once",
                    });
                }
                (true, false) => self.set_pending(number),
                (false, true) => self.pending.remove(number),
                (false, false) => {}
            }
        }
        Ok(())
    }

    /// Read SHPR1, SHPR2 or SHPR3, `n` being 1 to 3 (B3.2.10 to B3.2.12).
    pub(crate) fn shpr_read(&self, n: u32) -> u32 {
        (0..4).map(|i| u32::from(self.system_priority[(4 * n + i) as usize]) << (8 * i)).sum()
    }

    /// Set the priority of system exception `number`.
    pub(crate) fn system_priority_set(&mut self, number: u32, value: u32) {
        self.system_priority[number as usize] = self.priority_bits(value);
    }

    /// Write SHPR1, SHPR2 or SHPR3, `n` being 1 to 3. The reserved fields
    /// stay zero.
    pub(crate) fn shpr_write(&mut self, n: u32, value: u32) {
        for i in (0..4).filter(|i| SYSTEM_PRIORITIES.contains(&(4 * n + i))) {
            self.system_priority[(4 * n + i) as usize] = self.priority_bits(value >> (8 * i));
        }
    }

    /// The bits of SHCSR in `bits` (B3.2.13).
    pub(crate) fn state(&self, bits: &[StateBit]) -> u32 {
        bits.iter().fold(0, |shcsr, &(bit, n, pending)| {
            let set = if pending { self.is_pending(n) } else { self.is_active(n) };
            shcsr | u32::from(set) << bit
        })
    }

    /// Write the bits of SHCSR in `bits`.
    pub(crate) fn state_set(&mut self, bits: &[StateBit], value: u32) {
        for &(bit, n, pending) in bits {
            let set = if pending { &mut self.pending } else { &mut self.active };
            if value >> bit & 1 != 0 {
                set.insert(n);
            } else {
                set.remove(n);
            }
        }
    }

    /// Check a value written to VTOR by the instruction at `pc`.
    ///
    /// The table must be aligned to its size, rounded up to a power of two,
    /// and at least 32 words (B1.5.3). A smaller alignment is UNPREDICTABLE.
    pub(crate) fn vtor_check(&self, value: u32, pc: u32) -> Result<(), ComponentFault> {
        let entries = IRQ0 + self.irq_count;
        let alignment = (4 * entries).next_power_of_two().max(128);
        if value & (alignment - 1) != 0 {
            return Err(ComponentFault::Unpredictable {
                pc,
                what: "a vector table offset that is not aligned to the table's size",
            });
        }
        Ok(())
    }
}
