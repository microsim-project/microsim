//! The PFIC, the interrupt controller of the QingKe V2A: which interrupts are
//! enabled, pending and active, which one the core takes, and the settings of
//! its sleep.
//!
//! QingKeV2_Processor_Manual V1.3, chapter 3, and CH32V003RM V1.9, section
//! 6.5.2, which numbers the registers from 1 where the manual numbers them from
//! 0. The core stacks registers and enters the handlers. See
//! [`cpu`](super::cpu).
//!
//! An interrupt is pending while its request line is high and it is not
//! active, also after its handler returns or software clears it. A line that
//! rises while the interrupt is active makes it pending again.
// TODO: on hardware, check that the lines are taken by level, as here, whether
// IPR shows an interrupt pending again while its handler runs with the line
// still high, and what a wait for an event does after an interrupt was served:
// here its request is an event that the next wait takes.

use microsim_core::ComponentFault;

use crate::Size;

/// The numbers of the core's own interrupts. Table 3-1.
pub(super) const NMI: u32 = 2;
/// The number that all exceptions share.
pub(super) const EXCEPTION: u32 = 3;
pub(super) const SYSTICK: u32 = 12;
pub(super) const SOFTWARE: u32 = 14;
/// The number of the first interrupt from outside the core.
const EXTERNAL: u32 = 16;

/// The most vectors that the model takes. The CH32V003 has 39, and the PFIC can
/// have 256.
const MAX_VECTORS: u32 = 64;

/// The most handlers that can be active: "supports 2 levels of nesting".
/// Chapter 3.
const LEVELS: usize = 2;

/// The registers' addresses. Table 3-2.
mod reg {
    pub const ISR0: u32 = 0xE000_E000;
    pub const IPR0: u32 = 0xE000_E020;
    pub const ITHRESDR: u32 = 0xE000_E040;
    pub const CFGR: u32 = 0xE000_E048;
    pub const GISR: u32 = 0xE000_E04C;
    pub const VTFIDR: u32 = 0xE000_E050;
    pub const VTFIDR_LAST: u32 = VTFIDR + 3;
    pub const VTFADDRR0: u32 = 0xE000_E060;
    pub const VTFADDRR1: u32 = 0xE000_E064;
    pub const IENR0: u32 = 0xE000_E100;
    pub const IRER0: u32 = 0xE000_E180;
    pub const IPSR0: u32 = 0xE000_E200;
    pub const IPRR0: u32 = 0xE000_E280;
    pub const IACTR0: u32 = 0xE000_E300;
    pub const IPRIOR0: u32 = 0xE000_E400;
    pub const IPRIOR_LAST: u32 = IPRIOR0 + 255;
    pub const SCTLR: u32 = 0xE000_ED10;
}

/// The key that PFIC_CFGR takes with RESETSYS, and the bit.
const KEY3: u32 = 0xBEEF;
const RESETSYS: u32 = 1 << 7;

/// The bits of a priority that the PFIC has. "\[5:0\]: reserved, fixed to 0".
const PRIORITY_BITS: u8 = 0b1100_0000;

// The bits of PFIC_SCTLR.
const SLEEPONEXIT: u32 = 1 << 1;
const SLEEPDEEP: u32 = 1 << 2;
const WFITOWFE: u32 = 1 << 3;
const SEVONPEND: u32 = 1 << 4;
const SETEVENT: u32 = 1 << 5;
const SYSRESET: u32 = 1 << 31;

const NO_REGISTER: ComponentFault =
    ComponentFault::Unmodelled { what: "an address of the PFIC's that has no register" };
const WRITE_ONLY: ComponentFault =
    ComponentFault::Unmodelled { what: "a read of a write-only register of the PFIC" };
const READ_ONLY: ComponentFault =
    ComponentFault::Unmodelled { what: "a write to a read-only register of the PFIC" };
const THIRD_LEVEL: ComponentFault =
    ComponentFault::Unmodelled { what: "an exception or NMI in a nested handler" };

/// A handler that is active.
#[derive(Clone, Copy, Debug, Default)]
struct Level {
    number: u32,
    /// Whether the hardware saved registers on the stack for it.
    stacked: bool,
}

#[derive(Clone, Debug)]
pub(super) struct Pfic {
    /// The interrupts that can be enabled, bit n for number n, as in the sets
    /// below.
    maskable: u64,
    /// The request lines that are high.
    lines: u64,
    enabled: u64,
    pending: u64,
    /// The active handlers, the running one last.
    levels: [Level; LEVELS],
    depth: usize,
    priorities: [u8; 256],
    threshold: u8,
    /// The channels that need no vector table: the number of each one's
    /// interrupt, and the address of its handler with the enable in bit 0.
    vtf_numbers: [u8; 2],
    vtf_addresses: [u32; 2],
    /// SCTLR's SLEEPONEXIT, SLEEPDEEP, WFITOWFE and SEVONPEND.
    control: u32,
    /// An event came that no wait for one has taken.
    event: bool,
}

impl Pfic {
    /// The PFIC as after reset, for a chip whose vector table has `vectors`
    /// entries.
    pub fn new(vectors: u32) -> Pfic {
        assert!(
            (EXTERNAL..=MAX_VECTORS).contains(&vectors),
            "a QingKe V2A has {EXTERNAL} to {MAX_VECTORS} vectors in the model"
        );
        let external = (u64::MAX >> (64 - vectors)) & !((1 << EXTERNAL) - 1);
        Pfic {
            maskable: external | 1 << SYSTICK | 1 << SOFTWARE,
            lines: 0,
            enabled: 0,
            pending: 0,
            levels: [Level::default(); LEVELS],
            depth: 0,
            priorities: [0; 256],
            threshold: 0,
            vtf_numbers: [0; 2],
            vtf_addresses: [0; 2],
            control: 0,
            event: false,
        }
    }

    // ---- which interrupt to take ----

    /// Set the request lines, bit n for number n. Lines of numbers that the
    /// chip does not have are ignored.
    pub fn lines_set(&mut self, lines: u64) {
        let lines = lines & (self.maskable | 1 << NMI);
        let rose = lines & !self.lines;
        self.lines = lines;
        self.pend(rose | lines & !self.active());
    }

    /// Make `numbers` pending. One that was not is an event, if it is enabled
    /// or if SEVONPEND is set: "1: enabled events and all interrupts (including
    /// unenabled interrupts) can wake up the system". CH32V003RM V1.9, section
    /// 6.5.2.22.
    fn pend(&mut self, numbers: u64) {
        let new = numbers & !self.pending;
        if new == 0 {
            return;
        }
        self.pending |= new;
        self.event |= self.control & SEVONPEND != 0 || new & self.takeable() != 0;
    }

    /// The interrupts that are not masked by the PFIC. The NMI cannot be.
    fn takeable(&self) -> u64 {
        self.enabled | 1 << NMI
    }

    fn active(&self) -> u64 {
        self.levels[..self.depth].iter().map(|level| 1 << level.number).fold(0, |a, b| a | b)
    }

    /// The interrupt to take now, with mstatus.MIE as `enabled` and nesting as
    /// INTSYSCR.INESTEN has it.
    pub fn to_take(&self, enabled: bool, nesting: bool) -> Result<Option<u32>, ComponentFault> {
        let candidates = self.pending & self.takeable();
        if candidates == 0 {
            return Ok(None);
        }
        let running = self.levels[..self.depth].last();
        if candidates & 1 << NMI != 0 {
            return match running {
                None => Ok(Some(NMI)),
                Some(_) if self.active() & 1 << NMI != 0 => Ok(None),
                Some(_) if self.depth == LEVELS => Err(THIRD_LEVEL),
                Some(_) if nesting => Ok(Some(NMI)),
                Some(_) => {
                    let what = "an NMI in a handler without nesting";
                    Err(ComponentFault::Unmodelled { what })
                }
            };
        }
        if !enabled || self.depth == LEVELS || self.depth > 0 && !nesting {
            return Ok(None);
        }
        // Of two with the same priority, the one with the lower number goes
        // first: table 3-1 has the priorities in the order of the numbers.
        let first = (0..MAX_VECTORS)
            .filter(|n| candidates >> n & 1 != 0)
            .min_by_key(|&n| self.priorities[n as usize]);
        Ok(first.filter(|&number| {
            !self.is_below_threshold(number)
                && running
                    .is_none_or(|running| self.preemption(number) < self.preemption(running.number))
        }))
    }

    /// Whether PFIC_ITHRESDR keeps the interrupt from being taken.
    ///
    /// QingKeV2_Processor_Manual V1.3, table 3-2, has "The interrupt priority
    /// value ≥ threshold" kept back. CH32V003RM V1.9, section 6.5.2.5, has "The
    /// interrupt priority value lower than the current setting value". A lower
    /// priority has a higher value, so that they agree if it means the
    /// priority. No test on hardware settles it yet.
    fn is_below_threshold(&self, number: u32) -> bool {
        self.threshold != 0 && self.priorities[number as usize] >= self.threshold
    }

    /// The preemption priority of an interrupt: bit 7 of its priority, or less
    /// for the fixed priorities of the NMI and of the exceptions.
    fn preemption(&self, number: u32) -> i32 {
        match number {
            NMI => -2,
            EXCEPTION => -1,
            _ => i32::from(self.priorities[number as usize] >> 7),
        }
    }

    // ---- handlers ----

    /// How many handlers are active.
    pub fn depth(&self) -> usize {
        self.depth
    }

    /// Enter the handler of `number`, for which the hardware saved registers
    /// if `stacked`. The interrupt is active, and pending no longer.
    pub fn enter(&mut self, number: u32, stacked: bool) -> Result<(), ComponentFault> {
        let level = self.levels.get_mut(self.depth).ok_or(THIRD_LEVEL)?;
        *level = Level { number, stacked };
        self.depth += 1;
        self.pending &= !(1 << number);
        Ok(())
    }

    /// Return from the running handler. Returns whether the hardware saved
    /// registers for it, or `None` if there is none.
    pub fn leave(&mut self) -> Option<bool> {
        self.depth = self.depth.checked_sub(1)?;
        Some(self.levels[self.depth].stacked)
    }

    /// Whether the hardware saved registers for the running handler, and for
    /// the one that it interrupted: MPOP and MPPOP.
    pub fn stacked(&self) -> (bool, bool) {
        let level = |back: usize| {
            self.depth.checked_sub(back).is_some_and(|level| self.levels[level].stacked)
        };
        (level(1), level(2))
    }

    /// The handler of `number` in a channel that needs no vector table, if one
    /// has it.
    pub fn vtf(&self, number: u32) -> Option<u32> {
        let mut channels = self.vtf_numbers.iter().zip(self.vtf_addresses);
        let is_for = |&(&n, address): &(&u8, u32)| u32::from(n) == number && address & 1 != 0;
        channels.find(is_for).map(|(_, address)| address & !1)
    }

    // ---- sleep ----

    /// Set the event that a wait for one takes, as SETEVENT and events from
    /// outside the core do.
    pub fn event_set(&mut self) {
        self.event = true;
    }

    /// Whether there is an event that no wait has taken.
    pub fn has_event(&self) -> bool {
        self.event
    }

    pub fn event_take(&mut self) -> bool {
        std::mem::take(&mut self.event)
    }

    /// Whether WFI waits for an event: WFITOWFE.
    pub fn waits_for_event(&self) -> bool {
        self.control & WFITOWFE != 0
    }

    /// Whether the core sleeps as it returns from its last handler:
    /// SLEEPONEXIT.
    pub fn sleeps_on_exit(&self) -> bool {
        self.control & SLEEPONEXIT != 0
    }

    pub fn sleeps_deeply(&self) -> bool {
        self.control & SLEEPDEEP != 0
    }

    // ---- registers ----

    /// Read `size` bytes at `addr`.
    pub fn read(&self, addr: u32, size: Size) -> Result<u32, ComponentFault> {
        match addr {
            reg::IPRIOR0..=reg::IPRIOR_LAST => {
                let first = (addr - reg::IPRIOR0) as usize;
                let bytes = &self.priorities[first..first + size.bytes() as usize];
                return Ok(bytes.iter().rev().fold(0, |word, &b| word << 8 | u32::from(b)));
            }
            reg::VTFIDR..=reg::VTFIDR_LAST => {
                let [first, second] = self.vtf_numbers;
                let word = u32::from_le_bytes([first, second, 0, 0]);
                let mask = u32::MAX >> (32 - 8 * size.bytes());
                return Ok(word >> (8 * (addr - reg::VTFIDR)) & mask);
            }
            _ => word_check(size)?,
        }
        let [enabled, pending, active] = [
            (self.enabled | 1 << NMI | 1 << EXCEPTION, reg::ISR0),
            (self.pending, reg::IPR0),
            (self.active(), reg::IACTR0),
        ]
        .map(|(set, first)| word_of(addr, first).map(|word| (set >> (32 * word)) as u32));
        if let Some(value) = enabled.or(pending).or(active) {
            return Ok(value);
        }
        Ok(match addr {
            reg::ITHRESDR => u32::from(self.threshold),
            // "the readout data is fixed to 0". RESETSYS clears itself.
            reg::CFGR => 0,
            reg::GISR => {
                let nesting = [0, 0b01, 0b11][self.depth];
                u32::from(self.pending != 0) << 9 | u32::from(self.depth != 0) << 8 | nesting
            }
            reg::VTFADDRR0 => self.vtf_addresses[0],
            reg::VTFADDRR1 => self.vtf_addresses[1],
            // SETEVENT is write-only, and SYSRESET clears itself.
            reg::SCTLR => self.control,
            _ if is_set_register(addr) => return Err(WRITE_ONLY),
            _ => return Err(NO_REGISTER),
        })
    }

    /// Write the low `size` bytes of `value` at `addr`. Returns whether that
    /// asks for a system reset.
    pub fn write(&mut self, addr: u32, size: Size, value: u32) -> Result<bool, ComponentFault> {
        let bytes = &value.to_le_bytes()[..size.bytes() as usize];
        match addr {
            // The priorities of numbers 2 and 3 are fixed. Table 3-1. What is
            // written there has no effect.
            reg::IPRIOR0..=reg::IPRIOR_LAST => {
                let first = (addr - reg::IPRIOR0) as usize;
                for (priority, byte) in self.priorities[first..].iter_mut().zip(bytes) {
                    *priority = byte & PRIORITY_BITS;
                }
                return Ok(false);
            }
            reg::VTFIDR..=reg::VTFIDR_LAST => {
                let first = (addr - reg::VTFIDR) as usize;
                for (number, byte) in self.vtf_numbers.iter_mut().skip(first).zip(bytes) {
                    *number = *byte;
                }
                return Ok(false);
            }
            _ => word_check(size)?,
        }
        let bits = |first| word_of(addr, first).map(|word| u64::from(value) << (32 * word));
        if let Some(bits) = bits(reg::IENR0) {
            self.enabled |= bits & self.maskable;
        } else if let Some(bits) = bits(reg::IRER0) {
            self.enabled &= !bits;
        } else if let Some(bits) = bits(reg::IPSR0) {
            if bits & 1 << EXCEPTION != 0 {
                // It has no cause to put in mcause.
                let what = "an exception set pending in PFIC_IPSR";
                return Err(ComponentFault::Unmodelled { what });
            }
            self.pend(bits & (self.maskable | 1 << NMI));
        } else if let Some(bits) = bits(reg::IPRR0) {
            self.pending &= !bits;
        } else {
            return self.setting_write(addr, value);
        }
        Ok(false)
    }

    /// Write a register that is not one of a set of interrupts.
    fn setting_write(&mut self, addr: u32, value: u32) -> Result<bool, ComponentFault> {
        match addr {
            reg::ITHRESDR => self.threshold = value as u8 & PRIORITY_BITS,
            // Without the key, writing RESETSYS has no effect.
            reg::CFGR => return Ok(value >> 16 == KEY3 && value & RESETSYS != 0),
            reg::VTFADDRR0 => self.vtf_addresses[0] = value,
            reg::VTFADDRR1 => self.vtf_addresses[1] = value,
            reg::SCTLR => {
                self.control = value & (SLEEPONEXIT | SLEEPDEEP | WFITOWFE | SEVONPEND);
                self.event |= value & SETEVENT != 0;
                return Ok(value & SYSRESET != 0);
            }
            reg::GISR => return Err(READ_ONLY),
            _ if [reg::ISR0, reg::IPR0, reg::IACTR0]
                .iter()
                .any(|&r| word_of(addr, r).is_some()) =>
            {
                return Err(READ_ONLY);
            }
            _ => return Err(NO_REGISTER),
        }
        Ok(false)
    }
}

/// Which of the words of a set of interrupts, whose first is at `first`, is at
/// `addr`. Table 6-4 of CH32V003RM V1.9 has two.
fn word_of(addr: u32, first: u32) -> Option<u32> {
    addr.checked_sub(first).filter(|&offset| offset < MAX_VECTORS / 8).map(|offset| offset / 4)
}

/// Whether `addr` is one of the registers that enable, disable, set or clear
/// interrupts, which are write-only.
fn is_set_register(addr: u32) -> bool {
    let first = [reg::IENR0, reg::IRER0, reg::IPSR0, reg::IPRR0];
    first.iter().any(|&first| word_of(addr, first).is_some())
}

/// Refuse an access of less than a word where the manual does not say what it
/// does. The priorities and the numbers of the VTF channels are bytes.
fn word_check(size: Size) -> Result<(), ComponentFault> {
    if size == Size::Word {
        return Ok(());
    }
    Err(ComponentFault::Unmodelled { what: "an access to the PFIC of less than a word" })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Interrupts from outside the core. On the CH32V003, WWDG, PVD, and TIM2,
    /// the last. CH32V003RM V1.9, table 6-1.
    const FIRST: u32 = 16;
    const SECOND: u32 = 17;
    const LAST: u32 = 38;

    fn pfic() -> Pfic {
        Pfic::new(39)
    }

    /// The PFIC with `interrupts` enabled, with these priorities.
    fn enabled(interrupts: &[(u32, u8)]) -> Pfic {
        let mut pfic = pfic();
        for &(number, priority) in interrupts {
            set(&mut pfic, reg::IENR0 + number / 32 * 4, 1 << (number % 32));
            pfic.write(reg::IPRIOR0 + number, Size::Byte, priority.into()).unwrap();
        }
        pfic
    }

    fn set(pfic: &mut Pfic, addr: u32, value: u32) {
        assert_eq!(pfic.write(addr, Size::Word, value), Ok(false));
    }

    fn get(pfic: &Pfic, addr: u32) -> u32 {
        pfic.read(addr, Size::Word).unwrap()
    }

    // ---- which interrupt is taken ----

    /// It has to be enabled in the PFIC and in mstatus.MIE.
    #[test]
    fn an_interrupt_is_taken_if_it_is_enabled_and_pending() {
        let mut pfic = pfic();
        pfic.lines_set(1 << LAST);
        assert_eq!(pfic.to_take(true, false), Ok(None));
        set(&mut pfic, reg::IENR0 + 4, 1 << (LAST - 32));
        assert_eq!(pfic.to_take(true, false), Ok(Some(LAST)));
        assert_eq!(pfic.to_take(false, false), Ok(None));
        set(&mut pfic, reg::IRER0 + 4, 1 << (LAST - 32));
        assert_eq!(pfic.to_take(true, false), Ok(None));
    }

    /// QingKeV2_Processor_Manual V1.3, section 3.3: "The smaller the priority
    /// value, the higher the priority." Table 3-1 has the numbers' priorities
    /// in their order, if software sets none.
    #[test]
    fn the_smallest_priority_goes_first_and_then_the_smallest_number() {
        let mut pfic = enabled(&[(FIRST, 0xC0), (SECOND, 0x40), (LAST, 0x40)]);
        pfic.lines_set(1 << FIRST | 1 << SECOND | 1 << LAST);
        for expected in [SECOND, LAST, FIRST] {
            assert_eq!(pfic.to_take(true, false), Ok(Some(expected)));
            pfic.enter(expected, false).unwrap();
            pfic.lines_set(pfic.lines & !(1 << expected));
            pfic.leave();
        }
        assert_eq!(pfic.to_take(true, false), Ok(None));
    }

    /// QingKeV2_Processor_Manual V1.3, table 3-2, PFIC_ITHRESDR: an interrupt
    /// whose priority value is at least the threshold is not executed, and a
    /// threshold of 0 has no effect. CH32V003RM V1.9, section 6.5.2.5, has
    /// "lower than the current setting value". See
    /// [`Pfic::is_below_threshold`].
    #[test]
    fn the_threshold_keeps_back_priorities_from_its_value_on() {
        let mut pfic = enabled(&[(FIRST, 0x80)]);
        pfic.lines_set(1 << FIRST);
        for (threshold, taken) in [(0, true), (0x40, false), (0x80, false), (0xC0, true)] {
            set(&mut pfic, reg::ITHRESDR, threshold);
            let expected = taken.then_some(FIRST);
            assert_eq!(pfic.to_take(true, false), Ok(expected), "{threshold:#x}");
        }
    }

    /// Only bit 7 of the priority decides whether an interrupt interrupts a
    /// handler. QingKeV2_Processor_Manual V1.3, section 3.3 and table 3-2.
    #[test]
    fn an_interrupt_nests_if_its_preemption_bit_is_smaller() {
        for (running, other, nests) in
            [(0x80, 0x40, true), (0xC0, 0x80, false), (0x40, 0x00, false), (0x00, 0x80, false)]
        {
            let mut pfic = enabled(&[(FIRST, running), (SECOND, other)]);
            pfic.enter(FIRST, false).unwrap();
            pfic.lines_set(1 << SECOND);
            let expected = nests.then_some(SECOND);
            assert_eq!(pfic.to_take(true, true), Ok(expected), "{other:#x} over {running:#x}");
            assert_eq!(pfic.to_take(true, false), Ok(None), "nesting is off");
        }
    }

    /// QingKeV2_Processor_Manual V1.3, chapter 3: "supports 2 levels of
    /// nesting".
    #[test]
    fn there_is_no_third_level() {
        let mut pfic = enabled(&[(FIRST, 0xC0), (SECOND, 0x40), (LAST, 0x00)]);
        pfic.enter(FIRST, false).unwrap();
        pfic.enter(SECOND, false).unwrap();
        pfic.lines_set(1 << LAST);
        assert_eq!(pfic.to_take(true, true), Ok(None));
        assert_eq!(pfic.enter(EXCEPTION, false), Err(THIRD_LEVEL));
        pfic.lines_set(1 << NMI);
        assert_eq!(pfic.to_take(true, true), Err(THIRD_LEVEL));
    }

    /// It has a fixed priority of -2, above all others.
    /// QingKeV2_Processor_Manual V1.3, table 3-1.
    #[test]
    fn the_nmi_needs_no_enable_and_interrupts_any_handler_with_nesting() {
        let mut pfic = pfic();
        pfic.lines_set(1 << NMI);
        assert_eq!(pfic.to_take(false, false), Ok(Some(NMI)));
        pfic.enter(EXCEPTION, false).unwrap();
        assert_eq!(pfic.to_take(false, true), Ok(Some(NMI)));
        let what = "an NMI in a handler without nesting";
        assert_eq!(pfic.to_take(false, false), Err(ComponentFault::Unmodelled { what }));
        pfic.enter(NMI, false).unwrap();
        pfic.lines_set(0);
        pfic.lines_set(1 << NMI);
        assert_eq!(pfic.to_take(true, true), Ok(None), "it does not interrupt itself");
    }

    // ---- pending and active ----

    /// QingKeV2_Processor_Manual V1.3, table 3-2, PFIC_IACTR and PFIC_IPR.
    #[test]
    fn an_interrupt_is_active_from_its_entry_to_its_return() {
        let mut pfic = enabled(&[(FIRST, 0)]);
        pfic.lines_set(1 << FIRST);
        let state = |pfic: &Pfic| (get(pfic, reg::IPR0), get(pfic, reg::IACTR0));
        assert_eq!(state(&pfic), (1 << FIRST, 0));
        pfic.enter(FIRST, false).unwrap();
        assert_eq!(state(&pfic), (0, 1 << FIRST));
        pfic.leave();
        pfic.lines_set(1 << FIRST);
        assert_eq!(state(&pfic), (1 << FIRST, 0), "its line is still high");
    }

    #[test]
    fn a_line_that_rises_while_its_handler_runs_makes_it_pending_again() {
        let mut pfic = enabled(&[(FIRST, 0)]);
        pfic.lines_set(1 << FIRST);
        pfic.enter(FIRST, false).unwrap();
        pfic.lines_set(1 << FIRST);
        assert_eq!(get(&pfic, reg::IPR0), 0);
        pfic.lines_set(0);
        pfic.lines_set(1 << FIRST);
        assert_eq!(get(&pfic, reg::IPR0), 1 << FIRST);
    }

    /// QingKeV2_Processor_Manual V1.3, table 3-2, PFIC_IPSR and PFIC_IPRR.
    #[test]
    fn software_sets_and_clears_what_is_pending() {
        let mut pfic = pfic();
        set(&mut pfic, reg::IPSR0, !(1 << EXCEPTION));
        assert_eq!(get(&pfic, reg::IPR0), 0xFFFF_5004, "the numbers that there are");
        set(&mut pfic, reg::IPSR0 + 4, u32::MAX);
        assert_eq!(get(&pfic, reg::IPR0 + 4), 0x7F);
        set(&mut pfic, reg::IPRR0, 0xFFFE_FFFF);
        assert_eq!(get(&pfic, reg::IPR0), 1 << FIRST);
        // A line that is high keeps its interrupt pending.
        pfic.lines_set(1 << SECOND);
        set(&mut pfic, reg::IPRR0, 1 << SECOND);
        pfic.lines_set(1 << SECOND);
        assert_eq!(get(&pfic, reg::IPR0), 1 << FIRST | 1 << SECOND);
        let what = "an exception set pending in PFIC_IPSR";
        let refused = Err(ComponentFault::Unmodelled { what });
        assert_eq!(pfic.write(reg::IPSR0, Size::Word, 1 << EXCEPTION), refused);
    }

    // ---- events ----

    /// CH32V003RM V1.9, section 6.5.2.22, SEVONPEND: "1: enabled events and all
    /// interrupts (including unenabled interrupts) can wake up the system. 0:
    /// Only enabled events and enabled interrupts can wake up the system."
    #[test]
    fn an_interrupt_that_becomes_pending_is_an_event() {
        for (enable, sevonpend, event) in
            [(0, 0, false), (1 << FIRST, 0, true), (0, SEVONPEND, true)]
        {
            let mut pfic = pfic();
            set(&mut pfic, reg::IENR0, enable);
            set(&mut pfic, reg::SCTLR, sevonpend);
            pfic.lines_set(1 << FIRST);
            assert_eq!(pfic.event_take(), event);
            // It is pending already.
            pfic.lines_set(1 << FIRST);
            assert!(!pfic.event_take());
        }
    }

    // ---- registers ----

    /// QingKeV2_Processor_Manual V1.3, table 3-2: the reset value of ISR0 is
    /// 0xC, "NMI and EXC are always enabled by default". They "do not support
    /// interrupt enable clear and setting operation".
    #[test]
    fn the_nmi_and_the_exceptions_are_always_enabled() {
        let mut pfic = pfic();
        assert_eq!(get(&pfic, reg::ISR0), 0xC);
        set(&mut pfic, reg::IRER0, u32::MAX);
        assert_eq!(get(&pfic, reg::ISR0), 0xC);
        set(&mut pfic, reg::IENR0, u32::MAX);
        set(&mut pfic, reg::IENR0 + 4, u32::MAX);
        // CH32V003RM V1.9, sections 6.5.2.1 and 6.5.2.2: the bits there are.
        assert_eq!(get(&pfic, reg::ISR0), 0xFFFF_500C);
        assert_eq!(get(&pfic, reg::ISR0 + 4), 0x7F);
    }

    /// CH32V003RM V1.9, sections 6.5.2.5 and 6.5.2.21: "\[5:0\]: reserved,
    /// fixed to 0, write invalid".
    #[test]
    fn a_priority_has_two_bits() {
        let mut pfic = pfic();
        set(&mut pfic, reg::ITHRESDR, 0xFFFF_FFFF);
        assert_eq!(get(&pfic, reg::ITHRESDR), 0xC0);
        set(&mut pfic, reg::IPRIOR0 + 16, 0xFF7F_BF3F);
        assert_eq!(get(&pfic, reg::IPRIOR0 + 16), 0xC040_8000);
        assert_eq!(pfic.read(reg::IPRIOR0 + 17, Size::Byte), Ok(0x80));
        assert_eq!(pfic.read(reg::IPRIOR0 + 18, Size::Half), Ok(0xC040));
        pfic.write(reg::IPRIOR_LAST, Size::Byte, 0x40).unwrap();
        assert_eq!(get(&pfic, reg::IPRIOR_LAST - 3), 0x4000_0000);
    }

    /// CH32V003RM V1.9, section 6.5.2.7.
    #[test]
    fn gisr_tells_the_nesting_and_whether_an_interrupt_is_pending() {
        let mut pfic = pfic();
        assert_eq!(get(&pfic, reg::GISR), 0);
        pfic.lines_set(1 << FIRST);
        assert_eq!(get(&pfic, reg::GISR), 0x200);
        pfic.enter(FIRST, false).unwrap();
        assert_eq!(get(&pfic, reg::GISR), 0x101);
        pfic.enter(SECOND, false).unwrap();
        assert_eq!(get(&pfic, reg::GISR), 0x103);
    }

    /// Software writes the numbers one byte at a time, as WCH's SDK does.
    /// QingKeV2_Processor_Manual V1.3, section 3.5.
    #[test]
    fn a_vtf_channel_has_the_handler_of_its_interrupt() {
        let mut pfic = pfic();
        pfic.write(reg::VTFIDR + 1, Size::Byte, SECOND).unwrap();
        set(&mut pfic, reg::VTFADDRR1, 0x1234);
        assert_eq!(pfic.vtf(SECOND), None, "bit 0 enables it");
        set(&mut pfic, reg::VTFADDRR1, 0x1235);
        assert_eq!(pfic.vtf(SECOND), Some(0x1234));
        assert_eq!(pfic.vtf(FIRST), None);
        assert_eq!(get(&pfic, reg::VTFIDR), SECOND << 8);
        assert_eq!(get(&pfic, reg::VTFADDRR1), 0x1235);
    }

    /// CH32V003RM V1.9, sections 6.5.2.6 and 6.5.2.22: PFIC_CFGR takes RESETSYS
    /// with KEY3, 0xBEEF, and PFIC_SCTLR has SYSRESET without a key.
    #[test]
    fn a_system_reset_needs_its_key_in_cfgr() {
        let mut pfic = pfic();
        for value in [0x0000_0080, 0xFA05_0080, 0xBCAF_0080, 0xBEEF_0000] {
            assert_eq!(pfic.write(reg::CFGR, Size::Word, value), Ok(false));
        }
        assert_eq!(pfic.write(reg::CFGR, Size::Word, 0xBEEF_0080), Ok(true));
        assert_eq!(get(&pfic, reg::CFGR), 0);
        assert_eq!(pfic.write(reg::SCTLR, Size::Word, 1 << 31), Ok(true));
        assert_eq!(get(&pfic, reg::SCTLR), 0);
    }

    /// CH32V003RM V1.9, section 6.5.2.22.
    #[test]
    fn sctlr_keeps_its_settings_and_not_setevent() {
        let mut pfic = pfic();
        set(&mut pfic, reg::SCTLR, 0x7FFF_FFFF);
        assert_eq!(get(&pfic, reg::SCTLR), 0b1_1110);
        assert!(pfic.event_take());
    }

    /// The manual gives what is set by writing no value to read, and does not
    /// say what a write to a status register does.
    #[test]
    fn an_access_that_a_register_does_not_have_stops_the_run() {
        let mut pfic = pfic();
        for addr in [reg::IENR0, reg::IRER0, reg::IPSR0, reg::IPRR0 + 4] {
            assert_eq!(pfic.read(addr, Size::Word), Err(WRITE_ONLY));
        }
        for addr in [reg::ISR0, reg::IPR0 + 4, reg::IACTR0, reg::GISR] {
            assert_eq!(pfic.write(addr, Size::Word, 0), Err(READ_ONLY));
        }
        for addr in [reg::ISR0 + 8, 0xE000_E044, 0xE000_ED14] {
            assert_eq!(pfic.read(addr, Size::Word), Err(NO_REGISTER));
            assert_eq!(pfic.write(addr, Size::Word, 0), Err(NO_REGISTER));
        }
        let what = "an access to the PFIC of less than a word";
        assert_eq!(pfic.read(reg::ISR0, Size::Byte), Err(ComponentFault::Unmodelled { what }));
    }
}
