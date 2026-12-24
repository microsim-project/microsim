//! The 32-bit loads and stores that the Cortex-M4 has rules of its own
//! for: the exclusives, and which encodings are what.

use super::{Cpu, Effect, Exec, Thumb2, access_cycles};
use crate::Bus;
pub(super) use crate::thumb2::load_store::multiple;
use crate::thumb2::load_store::{dual, exclusive, single, table_branch};

impl Cpu {
    /// The single loads and stores, and the memory hints (DDI 0403E.e
    /// A5.3.7 to A5.3.10, tables A5-18 to A5-21).
    ///
    /// 100166 0001-04 table 3-1 does not list PLD and PLI. A revision Y
    /// STM32F303RET6 takes 1 cycle.
    pub(super) fn single(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let effect = single(self, op1, op2)?;
        // Without U, and with op2 zero, the offset is a register.
        let immediate = op1 & 0x80 != 0 || op2 & 0xFC0 != 0;
        self.effect(bus, effect, |_| 0, immediate)
    }

    /// Load and store dual and exclusive, and the table branches (DDI
    /// 0403E.e A5.3.6 table A5-17).
    pub(super) fn dual_or_table(
        &mut self,
        bus: &mut (impl Bus + ?Sized),
        op1: u32,
        op2: u32,
    ) -> Exec {
        match (op1 >> 7 & 3, op1 >> 4 & 3) {
            (0b00, 0b00 | 0b01) => self.exclusive(bus, op1, op2),
            (0b01, 0b01) if op2 >> 4 & 0xE == 0 => {
                let access = table_branch(self, op1, op2)?;
                self.leave(bus, access, access_cycles(&access, false))
            }
            (0b01, 0b00 | 0b01) if op2 >> 4 & 0xE == 0b0100 => self.exclusive(bus, op1, op2),
            (0b01, 0b00 | 0b01) => Err(self.undefined()),
            _ => {
                let access = dual(self, op1, op2)?;
                self.leave(bus, access, access_cycles(&access, false))
            }
        }
    }

    /// LDREX, STREX and their byte and halfword forms. Each takes 2 cycles
    /// (100166 0001-04 table 3-1).
    fn exclusive(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let exclusive = exclusive(self, op1, op2)?;
        // "The Cortex-M4 processor does not support exclusive accesses to
        // bit-band regions" (100166 0001-04 section 3.6).
        if matches!(exclusive.addr, 0x2200_0000..0x2400_0000 | 0x4200_0000..0x4400_0000) {
            return Err(self.unpredictable("an exclusive load or store to a bit-band alias"));
        }
        // Whether other stores clear the monitor is IMPLEMENTATION DEFINED
        // (DDI 0403E.e A3.4.1), and the TRM does not say. The model leaves
        // it as it is.
        // TODO: measure on hardware.
        let mut tagged = self.exclusive;
        let effect = exclusive.run(self, &mut tagged);
        self.exclusive = tagged;
        match effect? {
            Effect::Access(access) => self.leave(bus, access, 2),
            _ => Ok(2),
        }
    }
}
