//! The coprocessor space, where the floating-point extension, FPv4-SP,
//! has its instructions: the loads and stores of its registers, and the
//! transfers between them and the core registers (DDI 0403E.e A6.5 to
//! A6.7). Its data processing (A6.4) is not modelled yet, and stops the
//! run.
//!
//! Cycles are those of 100166 0001-04 table 7-1.
//
// TODO: with the data processing, the cycle an instruction waits for the
// result of the one before, and VDIV and VSQRT completing while later
// instructions run (100166 0001-04 table 7-1 and section 7.2.3).

use super::{Access, Cpu, Exec, PC, PPB_FIRST, PPB_LAST, PRESERVE_CYCLES, SP, Then, Trap};
use crate::Bus;
use crate::v7m::scs::{FPDSCR_FIELDS, Fault};

/// FPSCR's fields: N, Z, C and V, AHP, DN, FZ and RMode, IDC, and the
/// other cumulative exception flags (DDI 0403E.e A2.5.3). The rest is
/// reserved.
const FPSCR_FIELDS: u32 = 0xF7C0_009F;

/// The S registers from `first`, `count` of them, as a list for
/// [`Access::Float`].
fn s_list(first: u32, count: u32) -> u32 {
    (((1u64 << count) - 1) << first) as u32
}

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
        self.check_fp_enabled()?;
        // T, bit 12, selects the encodings of later FP extensions, which
        // FPv4-SP does not have (A6.4 to A6.7).
        if op1 & 0x1000 != 0 {
            return Err(self.undefined());
        }
        match op {
            0b00_0100 | 0b00_0101 => self.fp_transfer64(op1, op2),
            0b00_0010..=0b01_1111 => self.fp_load_store(bus, op1, op2),
            _ if op2 & 0x10 == 0 => {
                Err(self.unsupported("floating-point data processing, which is not modelled yet"))
            }
            _ => self.fp_transfer32(op1, op2),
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
    fn check_fp_enabled(&self) -> Result<(), Trap> {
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
    fn fp_begin(&mut self) -> Result<(), Trap> {
        if self.scs.lspact() {
            return Err(self.preserve_fp_state());
        }
        if self.scs.aspen() && !self.fpca {
            self.fpscr = self.fpscr & !FPDSCR_FIELDS | self.scs.fpdscr();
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
    fn preserve_fp_state(&mut self) -> Trap {
        let addr = self.scs.fpcar();
        let ppb = PPB_FIRST..=PPB_LAST;
        if ppb.contains(&addr) || ppb.contains(&addr.wrapping_add(0x40)) {
            return self.unsupported("a lazy save of the floating-point state to the PPB");
        }
        self.pc = self.at;
        self.access = Some(Access::Preserve { addr, done: 0, user: self.scs.fpccr_user() });
        Trap::Restart(PRESERVE_CYCLES)
    }

    /// Finish a word of a floating-point load, store or lazy save, with the
    /// value read, or 0 for a write. Returns what is left of `access`.
    pub(super) fn completed_float(&mut self, access: Access, value: u32) -> Option<Access> {
        match access {
            Access::Float { load, list, addr, cycle, then } => {
                if load {
                    self.s[list.trailing_zeros() as usize] = value;
                }
                let list = list & (list - 1);
                if list == 0 {
                    self.then(then, None);
                    return None;
                }
                Some(Access::Float {
                    load,
                    list,
                    addr: addr.wrapping_add(4),
                    cycle: cycle + 1,
                    then,
                })
            }
            // S0 to S15 and FPSCR keep their values, which the architecture
            // leaves unknown.
            Access::Preserve { addr, done, user } => {
                if done < 16 {
                    return Some(Access::Preserve { addr, done: done + 1, user });
                }
                self.scs.set_lspact(false);
                None
            }
            _ => unreachable!("not a floating-point access"),
        }
    }

    /// The first S register of the double-precision register `D<n>`. There
    /// are only D0 to D15: D[] makes the others UNDEFINED (DDI 0403E.e
    /// A2.5.2).
    fn double(&self, n: u32) -> Result<usize, Trap> {
        if n >= 16 {
            return Err(self.undefined());
        }
        Ok(2 * n as usize)
    }

    /// VLDR, VSTR, VLDM, VSTM, VPUSH and VPOP (DDI 0403E.e A6.5 table A6-7,
    /// A7.7.235, A7.7.236, A7.7.251, A7.7.252, A7.7.258 and A7.7.259).
    /// VPUSH and VPOP are VSTMDB and VLDMIA with SP and writeback. Each
    /// takes 1 cycle and 1 a word, apart from VLDR and VSTR, which take 2
    /// for a word and 3 for two (100166 0001-04 table 7-1). On a revision Y
    /// STM32F303RET6, VSTR of a word takes 1, as STR does. Their addresses
    /// must be word-aligned (A3.2.1).
    fn fp_load_store(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let (index, up) = (op1 & 0x100 != 0, op1 & 0x80 != 0);
        let (writeback, load) = (op1 & 0x20 != 0, op1 & 0x10 != 0);
        let n = (op1 & 0xF) as usize;
        let double = op2 & 0x100 != 0;
        let (d, vd) = (op1 >> 6 & 1, op2 >> 12 & 0xF);
        let imm8 = op2 & 0xFF;
        // Sd is Vd:D, Dd D:Vd (A6.3 table A6-4).
        let first = if double { d << 4 | vd } else { vd << 1 | d };
        if index && !writeback {
            // VLDR and VSTR. Only VLDR may load relative to the PC.
            if !load && n == PC {
                return Err(self.unpredictable("VSTR with PC as its base"));
            }
            let base = if n == PC { self.reg(PC) & !3 } else { self.reg(n) };
            let offset = imm8 << 2;
            let addr = if up { base.wrapping_add(offset) } else { base.wrapping_sub(offset) };
            self.fp_begin()?;
            let (first, words) =
                if double { (self.double(first)?, 2) } else { (first as usize, 1) };
            self.check_fp_aligned(addr)?;
            let access = Access::Float {
                load,
                list: s_list(first as u32, words),
                addr,
                cycle: 1,
                then: Then::Nothing,
            };
            let cycles = if !load && words == 1 { 1 } else { 1 + words };
            return self.leave(bus, access, cycles);
        }
        // The rest are VLDM and VSTM, increment after, with or without
        // writeback, or decrement before, with it.
        if index == up {
            return Err(self.undefined());
        }
        // VPUSH and VPOP of D registers take imm8 DIV 2 of them, and move SP
        // by imm8 words even where it is odd. VLDM and VSTM with an odd imm8
        // are FLDMX and FSTMX.
        let push_or_pop = n == SP && writeback && load == up;
        if double && imm8 & 1 != 0 && !push_or_pop {
            return Err(self.unsupported("FLDMX and FSTMX, which ARMv7-M does not describe"));
        }
        if n == PC {
            return Err(self.unpredictable("VLDM or VSTM with PC as its base"));
        }
        let (first, words) = if double { (2 * first, imm8 & !1) } else { (first, imm8) };
        if words == 0 || words > 32 || first + words > 32 {
            return Err(self.unpredictable("VLDM or VSTM of no registers, or past the last"));
        }
        self.fp_begin()?;
        let base = self.reg(n);
        let size = 4 * imm8;
        let addr = if up { base } else { base.wrapping_sub(size) };
        self.check_fp_aligned(addr)?;
        let then = match (writeback, up) {
            (false, _) => Then::Nothing,
            (true, true) => Then::SetReg(n, base.wrapping_add(size)),
            (true, false) => Then::SetReg(n, addr),
        };
        let access = Access::Float { load, list: s_list(first, words), addr, cycle: 1, then };
        self.leave(bus, access, 1 + words)
    }

    /// The loads and stores of the floating-point extension fault on an
    /// address that is not word-aligned, whatever CCR.UNALIGN_TRP says
    /// (DDI 0403E.e A3.2.1).
    fn check_fp_aligned(&self, addr: u32) -> Result<(), Trap> {
        if addr & 3 != 0 {
            return Err(Trap::Raise(Fault::Unaligned, "an unaligned floating-point load or store"));
        }
        Ok(())
    }

    /// VMOV between a core register and an S register, or half of a D
    /// register, VMRS and VMSR (DDI 0403E.e A6.6 table A6-8, A7.7.241 to
    /// A7.7.243, A7.7.246 and A7.7.247). VMOV with an S register takes 2
    /// cycles, the rest 1 (100166 0001-04 table 7-1). On a revision Y
    /// STM32F303RET6, VMOV from a core register to an S register takes 1.
    /// The other way is not measured.
    fn fp_transfer32(&mut self, op1: u32, op2: u32) -> Exec {
        let to_core = op1 & 0x10 != 0;
        let (c, a, b) = (op2 & 0x100 != 0, op1 >> 5 & 7, op2 >> 5 & 3);
        let t = (op2 >> 12 & 0xF) as usize;
        let v = op1 & 0xF;
        // Bits [3:0] of the second halfword are (0) in all of them.
        let zeros = op2 & 0xF != 0;
        match (c, a) {
            // VMOV between a core register and Vn:N.
            (false, 0b000) => {
                if zeros || b != 0 {
                    return Err(self.unpredictable("VMOV with a (0) bit set"));
                }
                if t == SP || t == PC {
                    return Err(self.unpredictable("VMOV with SP or PC"));
                }
                self.fp_begin()?;
                let n = (v << 1 | op2 >> 7 & 1) as usize;
                if to_core {
                    self.set_reg(t, self.s[n]);
                    Ok(2)
                } else {
                    self.s[n] = self.reg(t);
                    Ok(1)
                }
            }
            // VMRS and VMSR, of FPSCR, the only register there is (B1.6.2
            // table B1-10).
            (false, 0b111) => {
                if zeros || op2 >> 5 & 7 != 0 || v != 0b0001 {
                    return Err(self.unpredictable("VMRS or VMSR with a (0) or (1) bit wrong"));
                }
                if t == SP || !to_core && t == PC {
                    return Err(self.unpredictable("VMRS or VMSR with SP or PC"));
                }
                self.fp_begin()?;
                if !to_core {
                    let value = self.reg(t);
                    if value & !FPSCR_FIELDS != 0 {
                        return Err(Trap::Fault(crate::ComponentFault::Unmodelled {
                            what: "FPSCR's reserved bits",
                        }));
                    }
                    self.fpscr = value;
                } else if t == PC {
                    // APSR_nzcv: the flags of FPSCR.
                    self.apsr = self.apsr & !0xF000_0000 | self.fpscr & 0xF000_0000;
                } else {
                    self.set_reg(t, self.fpscr);
                }
                Ok(1)
            }
            // VMOV between a core register and half of D:Vd, H being bit 0
            // of op1's A.
            (true, 0b000 | 0b001) if b == 0 => {
                if zeros {
                    return Err(self.unpredictable("VMOV with a (0) bit set"));
                }
                if t == SP || t == PC {
                    return Err(self.unpredictable("VMOV with SP or PC"));
                }
                self.fp_begin()?;
                let n = self.double(op2 >> 3 & 0x10 | v)? + (a & 1) as usize;
                if to_core {
                    self.set_reg(t, self.s[n]);
                } else {
                    self.s[n] = self.reg(t);
                }
                Ok(1)
            }
            _ => Err(self.undefined()),
        }
    }

    /// VMOV between two core registers and two S registers or a D register
    /// (DDI 0403E.e A6.7 table A6-9, A7.7.244 and A7.7.245). Each takes 2
    /// cycles (100166 0001-04 table 7-1).
    fn fp_transfer64(&mut self, op1: u32, op2: u32) -> Exec {
        if op2 & 0xD0 != 0x10 {
            return Err(self.undefined());
        }
        let to_core = op1 & 0x10 != 0;
        let double = op2 & 0x100 != 0;
        let (t, t2) = ((op2 >> 12 & 0xF) as usize, (op1 & 0xF) as usize);
        let (m, vm) = (op2 >> 5 & 1, op2 & 0xF);
        if t == SP || t == PC || t2 == SP || t2 == PC || to_core && t == t2 {
            return Err(self.unpredictable("VMOV with SP or PC, or into one register twice"));
        }
        // Sm is Vm:M, and its pair the next one, which must exist.
        if !double && (vm << 1 | m) == 31 {
            return Err(self.unpredictable("VMOV of S31 and the register after it"));
        }
        self.fp_begin()?;
        let first = if double { self.double(m << 4 | vm)? } else { (vm << 1 | m) as usize };
        if to_core {
            self.set_reg(t, self.s[first]);
            self.set_reg(t2, self.s[first + 1]);
        } else {
            self.s[first] = self.reg(t);
            self.s[first + 1] = self.reg(t2);
        }
        Ok(2)
    }
}
