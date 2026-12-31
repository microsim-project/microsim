//! The coprocessor space, where the floating-point extension, FPv4-SP,
//! has its instructions: its data processing, the loads and stores of its
//! registers, and the transfers between them and the core registers (DDI
//! 0403E.e A6.4 to A6.7).
//!
//! Cycles are those of 100166 0001-04 table 7-1.
//
// TODO: the cycle an instruction waits for the result of the one before,
// and VDIV and VSQRT completing while later instructions run (100166
// 0001-04 table 7-1 and section 7.2.3).

use super::{Access, Cpu, Exec, PPB_FIRST, PPB_LAST, PRESERVE_CYCLES, Thumb2, Trap, access_cycles};
use crate::Bus;
use crate::thumb2::float::{self, Timing};
use crate::v7m::scs::Fault;

impl Cpu {
    /// An instruction in the coprocessor space, `op1` and `op2` its
    /// halfwords (DDI 0403E.e A5.3.18 table A5-30). The core can have only
    /// one coprocessor, the FPU, as CP10 and CP11: the instructions of any
    /// other raise a NOCP UsageFault, and so do the FPU's while CPACR
    /// denies access to it (A5.3.18, "Note").
    pub(super) fn coprocessor(
        &mut self,
        bus: &mut (impl Bus + ?Sized),
        op1: u32,
        op2: u32,
    ) -> Exec {
        let op = op1 >> 4 & 0x3F;
        if matches!(op, 0b00_0000 | 0b00_0001 | 0b11_0000..=0b11_1111) {
            return Err(self.undefined());
        }
        if !self.config.fpu || op2 >> 9 & 7 != 0b101 {
            return Err(Trap::Raise(
                Fault::NoCoprocessor,
                "an instruction for a coprocessor the core does not have",
            ));
        }
        self.fp_enabled_check()?;
        // T, bit 12, selects the encodings of later FP extensions, which
        // FPv4-SP does not have (A6.4 to A6.7).
        if op1 & 0x1000 != 0 {
            return Err(self.undefined());
        }
        match op {
            // 100166 0001-04 table 7-1.
            0b00_0100 | 0b00_0101 => float::transfer64(self, op1, op2).map(|()| 2),
            0b00_0010..=0b01_1111 => {
                let access = float::load_or_store(self, op1, op2)?;
                // VLDR and VSTR, not VLDM and VSTM.
                let single = op1 & 0x120 == 0x100;
                self.leave(bus, access, access_cycles(&access, single))
            }
            _ if op2 & 0x10 == 0 => Ok(match float::data_processing(self, op1, op2)? {
                Timing::Single => 1,
                Timing::Accumulate => 3,
                Timing::DivideOrRoot => 14,
            }),
            _ => {
                // VMOV from an S register takes 2 cycles, the rest 1 (table
                // 7-1). The table gives 2 for VMOV to an S register too, but
                // a revision Y STM32F303RET6 takes 1. The other way is not
                // measured.
                let from_s = op1 & 0xF0 == 0x10 && op2 & 0x100 == 0;
                float::transfer32(self, op1, op2).map(|()| if from_s { 2 } else { 1 })
            }
        }
    }

    /// Whether CPACR permits the code running to use the FPU.
    pub(super) fn fp_permitted(&self) -> bool {
        match self.scs.cp10() {
            0b11 => true,
            0b01 => self.privileged(),
            _ => false,
        }
    }

    /// CheckVFPEnabled(): CPACR.CP10, which equals CP11, permits the FPU's
    /// use, or only privileged use, or no use, which raises a NOCP
    /// UsageFault (DDI 0403E.e B1.6.3). CPACR does not take different
    /// values for the two.
    fn fp_enabled_check(&self) -> Result<(), Trap> {
        match self.scs.cp10() {
            0b11 => Ok(()),
            0b01 if self.privileged() => Ok(()),
            0b10 => Err(self.unpredictable("a floating-point instruction with CPACR reserved")),
            _ => Err(Trap::Raise(
                Fault::NoCoprocessor,
                "a floating-point instruction while CPACR denies access",
            )),
        }
    }

    /// The rest of ExecuteFPCheck(), once the instruction is known to run.
    /// With FPCCR.LSPACT set, the floating-point state is saved first, and
    /// then the instruction runs again. With FPCCR.ASPEN, the first
    /// floating-point instruction of a context sets CONTROL.FPCA, and
    /// FPSCR takes FPDSCR's fields (DDI 0403E.e B1.6.3).
    ///
    /// The pseudocode keeps the rest of FPSCR, but a revision Y
    /// STM32F303RET6 clears it: an FPU interrupt handler's first VMRS reads
    /// 0 where the interrupted code left NZCV and DZC set, after automatic or
    /// lazy stacking. Until then, the flags still drive the FPU's interrupt.
    pub(super) fn begin_fp(&mut self) -> Result<(), Trap> {
        if self.scs.lspact() {
            return Err(self.fp_state_preserve());
        }
        if self.scs.aspen() && !self.fpca {
            self.fpscr = self.scs.fpdscr();
            self.fpca = true;
        }
        Ok(())
    }

    /// PreserveFPState(): store S0 to S15 and FPSCR where FPCAR says, as
    /// unprivileged code if FPCCR.USER, and clear FPCCR.LSPACT (DDI 0403E.e
    /// B1.6.3). The save is a step of its own, after which the instruction
    /// that needed it runs again, as after an exception that interrupts it:
    /// "The FP state saving operation starts over after that exception
    /// returns" (100166 0001-04 section 7.2.7).
    ///
    /// A save that faults raises MLSPERR or LSPERR (TakePreserveFPException()).
    /// A MemManage fault needs the MPU, and a bus error from the chip stops
    /// the run, so only a save to the private peripheral bus could, and that
    /// is not modelled.
    fn fp_state_preserve(&mut self) -> Trap {
        let addr = self.scs.fpcar();
        let ppb = PPB_FIRST..=PPB_LAST;
        if ppb.contains(&addr) || ppb.contains(&addr.wrapping_add(0x40)) {
            return self.unsupported("a lazy save of the floating-point state to the PPB");
        }
        self.pc = self.at;
        self.access =
            Some(Access::Preserve { addr, done: 0, user: self.scs.fpccr_user(), all: false });
        Trap::Restart(PRESERVE_CYCLES)
    }
}
