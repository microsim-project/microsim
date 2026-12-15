//! Xh3irq, Hazard3's controller for external interrupts, which drives
//! mip.MEIP.
//!
//! RP2350 datasheet f6dffdf503a8, section 3.8.6.1 and tables 427 to 432.
//! Where it leaves a detail open, Hazard3's hdl/hazard3_irq_ctrl.v at
//! commit 86fc4e3 settles it, with the RP2350's 4 priority bits and no
//! input registers on the lines (table 387).

/// The most external interrupt lines a core here can have.
///
/// Hazard3 has up to 512. The RP2350 has 52.
pub const MAX_IRQS: u32 = 64;

/// One more than the highest priority: a preemption level that no
/// interrupt reaches.
const NO_PREEMPTION: u8 = 0x10;

/// The next external interrupt, as MEINEXT shows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Next {
    irq: u32,
    priority: u8,
}

/// The interrupt controller's state.
#[derive(Clone, Debug)]
pub(crate) struct Xh3irq {
    /// Bit n: the interrupt exists.
    exists: u64,
    /// Bit n: the interrupt's line is high.
    lines: u64,
    /// MEIEA, MEIFA and MEIPRA: the enable, force and priority arrays.
    enabled: u64,
    forced: u64,
    priority: [u8; MAX_IRQS as usize],
    /// MEICONTEXT's fields.
    pppreempt: u8,
    ppreempt: u8,
    /// 5 bits: 0x10 lets no interrupt preempt.
    preempt: u8,
    noirq: bool,
    irq: u32,
    mreteirq: bool,
}

/// The CSR addresses of Xh3irq.
///
/// RP2350 datasheet f6dffdf503a8, table 388.
pub(crate) mod addr {
    pub const MEIEA: u16 = 0xBE0;
    pub const MEIPA: u16 = 0xBE1;
    pub const MEIFA: u16 = 0xBE2;
    pub const MEIPRA: u16 = 0xBE3;
    pub const MEINEXT: u16 = 0xBE4;
    pub const MEICONTEXT: u16 = 0xBE5;
}

use addr::*;

// MEICONTEXT's single-bit fields. RP2350 datasheet f6dffdf503a8, table 432.
const CONTEXT_NOIRQ: u32 = 1 << 15;
const CONTEXT_MTIESAVE: u32 = 1 << 3;
const CONTEXT_MSIESAVE: u32 = 1 << 2;
pub(crate) const CONTEXT_CLEARTS: u32 = 1 << 1;
const CONTEXT_MRETEIRQ: u32 = 1 << 0;

/// MEINEXT.NOIRQ and MEINEXT.UPDATE. RP2350 datasheet f6dffdf503a8, table
/// 431.
const NEXT_NOIRQ: u32 = 1 << 31;
const NEXT_UPDATE: u32 = 1 << 0;

impl Xh3irq {
    /// The controller after reset, for `irqs` external interrupts.
    ///
    /// MEICONTEXT.NOIRQ resets to 1, and everything else to 0. RP2350
    /// datasheet f6dffdf503a8, tables 427 to 432.
    pub fn new(irqs: u32) -> Xh3irq {
        assert!(irqs <= MAX_IRQS, "{irqs} external interrupts, more than {MAX_IRQS}");
        Xh3irq {
            exists: if irqs == MAX_IRQS { u64::MAX } else { (1 << irqs) - 1 },
            lines: 0,
            enabled: 0,
            forced: 0,
            priority: [0; MAX_IRQS as usize],
            pppreempt: 0,
            ppreempt: 0,
            preempt: 0,
            noirq: true,
            irq: 0,
            mreteirq: false,
        }
    }

    /// Set the external interrupt lines, bit n for IRQ n. Lines past the
    /// last interrupt are ignored.
    pub fn set_lines(&mut self, lines: u64) {
        self.lines = lines & self.exists;
    }

    /// MEIPA: a line that is high, or a force bit, makes an interrupt
    /// pending.
    fn pending(&self) -> u64 {
        self.lines | self.forced
    }

    /// The interrupts that are pending, enabled and of priority `level` or
    /// higher.
    fn active(&self, level: u8) -> impl Iterator<Item = u32> + '_ {
        let active = self.pending() & self.enabled;
        (0..MAX_IRQS).filter(move |&n| active >> n & 1 != 0 && self.priority[n as usize] >= level)
    }

    /// mip.MEIP: an interrupt is active at or above MEICONTEXT.PREEMPT.
    pub fn meip(&self) -> bool {
        self.active(self.preempt).next().is_some()
    }

    /// What MEINEXT shows: the highest-priority interrupt active at or above
    /// MEICONTEXT.PPREEMPT, the lowest-numbered on a tie.
    fn next(&self) -> Option<Next> {
        self.active(self.ppreempt)
            .map(|irq| Next { irq, priority: self.priority[irq as usize] })
            .min_by_key(|next| (std::cmp::Reverse(next.priority), next.irq))
    }

    /// The preemption level that an update from MEINEXT sets: one above the
    /// next interrupt's priority, or no preemption at all without one.
    fn level_next(&self) -> u8 {
        self.next().map_or(NO_PREEMPTION, |next| next.priority + 1)
    }

    /// Save the priority stack on entry to the external interrupt vector,
    /// or clear MRETEIRQ on entry to any other trap.
    ///
    /// RP2350 datasheet f6dffdf503a8, section 3.8.6.1.5.
    pub fn enter_trap(&mut self, external: bool) {
        if external {
            self.pppreempt = self.ppreempt;
            self.ppreempt = self.preempt & 0xF;
            self.preempt = self.level_next();
            self.mreteirq = true;
        } else {
            self.mreteirq = false;
        }
    }

    /// Restore the priority stack on MRET if MRETEIRQ is set, and clear
    /// MRETEIRQ.
    ///
    /// RP2350 datasheet f6dffdf503a8, section 3.8.6.1.5.
    pub fn mret(&mut self) {
        if std::mem::take(&mut self.mreteirq) {
            self.preempt = self.ppreempt;
            self.ppreempt = self.pppreempt;
            self.pppreempt = 0;
        }
    }

    /// The 16-bit window `index` of the bit array `bits`.
    fn window(&self, bits: u64, index: u32) -> u32 {
        let shift = index * 16;
        if shift < MAX_IRQS { (bits >> shift & 0xFFFF) as u32 } else { 0 }
    }

    /// Write `window` to the 16-bit window `index` of the bit array `bits`.
    fn set_window(&self, bits: u64, index: u32, window: u32) -> u64 {
        let shift = index * 16;
        if shift >= MAX_IRQS {
            return bits;
        }
        let mask = 0xFFFF << shift & self.exists;
        bits & !mask | u64::from(window) << shift & mask
    }

    /// Read CSR `addr`, with `raw` the value the instruction gives, before
    /// any set or clear: the array CSRs take their window's index from it.
    ///
    /// `clearts` is whether the access writes MEICONTEXT.CLEARTS, and `mie`
    /// is mie.MTIE and mie.MSIE in their places: MEICONTEXT reads them then.
    /// `None` for a CSR that is not Xh3irq's.
    pub fn read(&self, addr: u16, raw: u32, clearts: bool, mie: (bool, bool)) -> Option<u32> {
        let index = raw & 0x1F;
        Some(match addr {
            MEIEA => self.window(self.enabled, index) << 16,
            // Windows past the last interrupt read as zero. Hazard3's RTL
            // selects past the end of the array there, which simulates as X.
            MEIPA => self.window(self.pending(), index) << 16,
            MEIFA => self.window(self.forced, index) << 16,
            // Four priorities a window: the index has 7 bits, as in the RTL.
            // The datasheet's table 430 gives it 5, as for the other arrays,
            // which an immediate cannot tell apart.
            MEIPRA => {
                let first = (raw & 0x7F) * 4;
                (0..4)
                    .filter(|&i| first + i < MAX_IRQS)
                    .map(|i| u32::from(self.priority[(first + i) as usize]) << (16 + 4 * i))
                    .sum()
            }
            MEINEXT => match self.next() {
                Some(next) => next.irq << 2,
                None => NEXT_NOIRQ,
            },
            MEICONTEXT => {
                u32::from(self.pppreempt) << 28
                    | u32::from(self.ppreempt) << 24
                    | u32::from(self.preempt) << 16
                    | if self.noirq { CONTEXT_NOIRQ } else { 0 }
                    | self.irq << 4
                    | if clearts && mie.0 { CONTEXT_MTIESAVE } else { 0 }
                    | if clearts && mie.1 { CONTEXT_MSIESAVE } else { 0 }
                    | if self.mreteirq { CONTEXT_MRETEIRQ } else { 0 }
            }
            _ => return None,
        })
    }

    /// The side effect of reading `meinext` from MEINEXT: it clears the
    /// force bit of the interrupt it shows.
    ///
    /// RP2350 datasheet f6dffdf503a8, section 3.8.6.1.2.
    pub fn clear_forced(&mut self, meinext: u32) {
        if meinext & NEXT_NOIRQ == 0 {
            self.forced &= !(1 << (meinext >> 2 & 0x1FF));
        }
    }

    /// Write `value` to CSR `addr`, with `raw` as for [`Xh3irq::read`].
    ///
    /// MEIPA is read-only, and writes to it are ignored. A write to
    /// MEINEXT with UPDATE set loads MEICONTEXT from the interrupt it
    /// shows. RP2350 datasheet f6dffdf503a8, tables 427 to 432, and
    /// section 3.8.6.1.5.
    pub fn write(&mut self, addr: u16, raw: u32, value: u32) {
        let index = raw & 0x1F;
        match addr {
            MEIEA => self.enabled = self.set_window(self.enabled, index, value >> 16),
            MEIFA => self.forced = self.set_window(self.forced, index, value >> 16),
            MEIPRA => {
                let first = (raw & 0x7F) * 4;
                for i in (0..4).filter(|&i| first + i < MAX_IRQS) {
                    if self.exists >> (first + i) & 1 != 0 {
                        self.priority[(first + i) as usize] = (value >> (16 + 4 * i) & 0xF) as u8;
                    }
                }
            }
            MEINEXT if value & NEXT_UPDATE != 0 => {
                let next = self.next();
                self.preempt = self.level_next();
                self.noirq = next.is_none();
                self.irq = next.map_or(0, |next| next.irq);
            }
            MEICONTEXT => {
                self.pppreempt = (value >> 28 & 0xF) as u8;
                self.ppreempt = (value >> 24 & 0xF) as u8;
                self.preempt = (value >> 16 & 0x1F) as u8;
                self.noirq = value & CONTEXT_NOIRQ != 0;
                self.irq = value >> 4 & 0x1FF;
                self.mreteirq = value & CONTEXT_MRETEIRQ != 0;
            }
            _ => {}
        }
    }
}
