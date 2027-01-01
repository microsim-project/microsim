//! The cycle counter of the Data Watchpoint and Trace unit, DWT_CYCCNT, with
//! the bit of DEMCR that enables the unit.
//!
//! Sources: ARMv7-M Architecture Reference Manual (DDI 0403E.e) sections C1.6.5
//! and C1.8, and ARMv8-M Architecture Reference Manual (DDI 0553B.z) sections
//! B14.2.8, D1.2.37, D1.2.58 and D1.2.59, which define them the same way.
//!
//! The counter counts cycles of the processor clock, which sleep stops (PM0214
//! rev 10 section 2.5 and PM0264 rev 8 section 2.7), so it stands still then.
//! Only a power-on reset clears it and its enable bits.
//!
//! The rest of the unit faults when touched: the comparators, the other
//! counters and what they have the unit trace. So does an access on ARMv7-M
//! while DEMCR.TRCENA is clear, as the registers read UNKNOWN values then. On
//! ARMv8-M only the counter is "disabled when DEMCR.TRCENA == 0" (rule RXDVS of
//! section B14.2.8), and the registers can be accessed.
//
// TODO: measure on hardware that the counter stands still in sleep.
//
// It lives in the core for the reason SysTick does: its count is plain
// arithmetic on the core's cycles.

use microsim_core::ComponentFault;

/// Where the registers of the unit start and end.
pub(crate) const BASE: u32 = 0xE000_1000;
pub(crate) const LAST: u32 = 0xE000_1FFF;

const DWT_CTRL: u32 = 0x000;
const DWT_CYCCNT: u32 = 0x004;

/// DEMCR.TRCENA.
const TRCENA: u32 = 1 << 24;
/// DWT_CTRL.CYCCNTENA.
const CYCCNTENA: u32 = 1 << 0;
/// The bits of DWT_CTRL that say what the unit has: NUMCOMP, NOTRCPKT,
/// NOEXTTRIG, NOCYCCNT and NOPRFCNT. They are read-only.
const IMPLEMENTED: u32 = 0xFF00_0000;
/// Bits 15 to 13 of DWT_CTRL, which are reserved.
const RESERVED: u32 = 7 << 13;

/// The cycle counter, computed from the cycles since it last changed.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Dwt {
    /// What DWT_CTRL says that the unit has, if its chip tells.
    implemented: Option<u32>,
    /// DEMCR.TRCENA.
    is_traced: bool,
    /// DWT_CTRL.CYCCNTENA.
    is_enabled: bool,
    /// The count at the core's cycle `anchor`.
    count: u32,
    anchor: u64,
}

impl Dwt {
    /// That of a core whose DWT_CTRL resets to `control`, or whose unit has no
    /// model with `None`.
    pub(crate) fn new(control: Option<u32>) -> Dwt {
        let implemented = control.map(|control| control & IMPLEMENTED);
        Dwt { implemented, is_traced: false, is_enabled: false, count: 0, anchor: 0 }
    }

    /// The count at `cycle`.
    fn count_at(&self, cycle: u64) -> u32 {
        match self.is_traced && self.is_enabled {
            true => self.count.wrapping_add((cycle - self.anchor) as u32),
            false => self.count,
        }
    }

    /// Count from here on as `change` has it.
    fn change(&mut self, cycle: u64, change: impl FnOnce(&mut Dwt)) {
        (self.count, self.anchor) = (self.count_at(cycle), cycle);
        change(self);
    }

    /// Leave out `cycles` that the core slept for.
    pub(crate) fn sleep(&mut self, cycles: u64) {
        self.anchor += cycles;
    }

    /// Read DEMCR, or `None` if the unit has no model.
    pub(crate) fn demcr_read(&self) -> Option<u32> {
        self.implemented.map(|_| if self.is_traced { TRCENA } else { 0 })
    }

    /// Write DEMCR at `cycle`. `None` if that asks for more than the unit, or
    /// if that has no model.
    pub(crate) fn demcr_write(&mut self, value: u32, cycle: u64) -> Option<()> {
        self.implemented.filter(|_| value & !TRCENA == 0)?;
        self.change(cycle, |dwt| dwt.is_traced = value & TRCENA != 0);
        Some(())
    }

    /// Read the register at `offset` at `cycle`.
    pub(crate) fn read(&self, offset: u32, cycle: u64) -> Result<u32, ComponentFault> {
        let implemented = self.implemented.ok_or(UNMODELLED)?;
        match offset {
            DWT_CTRL => Ok(implemented | if self.is_enabled { CYCCNTENA } else { 0 }),
            DWT_CYCCNT => Ok(self.count_at(cycle)),
            _ => Err(UNMODELLED),
        }
    }

    /// Write the register at `offset` at `cycle`.
    pub(crate) fn write(
        &mut self,
        offset: u32,
        value: u32,
        cycle: u64,
    ) -> Result<(), ComponentFault> {
        self.implemented.ok_or(UNMODELLED)?;
        match offset {
            DWT_CTRL if value & !(IMPLEMENTED | RESERVED | CYCCNTENA) != 0 => {
                let what = "the trace and the event counters of the DWT (DWT_CTRL)";
                return Err(ComponentFault::Unmodelled { what });
            }
            DWT_CTRL => self.change(cycle, |dwt| dwt.is_enabled = value & CYCCNTENA != 0),
            DWT_CYCCNT => self.change(cycle, |dwt| dwt.count = value),
            _ => return Err(UNMODELLED),
        }
        Ok(())
    }

    /// Check that an ARMv7-M core can access the unit as it is.
    #[cfg(feature = "armv7m")]
    pub(crate) fn traced_check(&self) -> Result<(), ComponentFault> {
        if self.implemented.is_some() && !self.is_traced {
            let what = "an access to the DWT while DEMCR.TRCENA is clear";
            return Err(ComponentFault::Unmodelled { what });
        }
        Ok(())
    }
}

const UNMODELLED: ComponentFault =
    ComponentFault::Unmodelled { what: "the DWT but for its cycle counter" };

#[cfg(all(test, feature = "armv7m", feature = "armv8m"))]
mod tests;
