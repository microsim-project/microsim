//! The Cortex-M0+ core: ARMv6-M, the Thumb instruction set.
//!
//! Instruction semantics follow the ARMv6-M Architecture Reference Manual
//! (DDI 0419). Cycle counts follow the Cortex-M0+ Technical Reference
//! Manual (DDI 0484), with no wait states: the bus adds those, once it can.
//!
//! What the architecture calls UNPREDICTABLE is a fault here, not a guess.
//!
// TODO: measure on hardware: in which cycle of a multi-cycle instruction
// each data access happens. The model puts the access of a 2-cycle load or
// store in its second cycle, and the n-th access of LDM, STM, PUSH and POP
// in cycle n.

use super::{Bus, Fault, Size};

/// CPU cycles taken by an instruction.
pub type Cycles = u32;

/// The bit positions of the condition flags in APSR.
pub mod flag {
    pub const N: u32 = 31;
    pub const Z: u32 = 30;
    pub const C: u32 = 29;
    pub const V: u32 = 28;
}

/// Options a chip vendor chooses when it builds a Cortex-M0+.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Cycles for MULS: 1 with the fast multiplier, 32 with the small one.
    pub multiply_cycles: Cycles,
}

/// System registers for MRS and MSR.
mod sysm {
    pub const APSR: u32 = 0;
    pub const IAPSR: u32 = 1;
    pub const EAPSR: u32 = 2;
    pub const XPSR: u32 = 3;
    pub const IPSR: u32 = 5;
    pub const EPSR: u32 = 6;
    pub const IEPSR: u32 = 7;
    pub const MSP: u32 = 8;
    pub const PSP: u32 = 9;
    pub const PRIMASK: u32 = 16;
    pub const CONTROL: u32 = 20;
}

/// Register numbers with a special meaning.
const SP: usize = 13;
const LR: usize = 14;
const PC: usize = 15;

#[derive(Clone, Debug)]
pub struct Cpu {
    /// r0 to r12.
    pub r: [u32; 13],
    pub lr: u32,
    /// The address of the next instruction.
    pub pc: u32,
    msp: u32,
    psp: u32,
    /// The condition flags, in bits 31 to 28; everything else is zero.
    pub apsr: u32,
    /// The number of the exception being handled; 0 in Thread mode.
    pub ipsr: u32,
    pub primask: bool,
    /// CONTROL.SPSEL: Thread mode uses the process stack.
    spsel: bool,
    /// CONTROL.nPRIV: Thread mode is unprivileged.
    npriv: bool,
    /// WFI or WFE stopped the core until something wakes it.
    pub sleeping: bool,
    /// The event register of WFE and SEV.
    event: bool,
    config: Config,
    /// The address of the instruction being executed.
    at: u32,
}

fn sign_extend(value: u32, bits: u32) -> u32 {
    let shift = 32 - bits;
    (((value << shift) as i32) >> shift) as u32
}

/// `x + y + carry`, with the carry and overflow flags.
fn add_with_carry(x: u32, y: u32, carry: bool) -> (u32, bool, bool) {
    let unsigned = u64::from(x) + u64::from(y) + u64::from(carry);
    let signed = i64::from(x as i32) + i64::from(y as i32) + i64::from(carry);
    let result = unsigned as u32;
    (result, unsigned >> 32 != 0, i64::from(result as i32) != signed)
}

impl Cpu {
    /// A core whose registers are all zero. On hardware, everything but
    /// the stack pointer, PC and the special registers is unknown at reset.
    pub fn new(config: Config) -> Cpu {
        Cpu {
            r: [0; 13],
            lr: 0,
            pc: 0,
            msp: 0,
            psp: 0,
            apsr: 0,
            ipsr: 0,
            primask: false,
            spsel: false,
            npriv: false,
            sleeping: false,
            event: false,
            config,
            at: 0,
        }
    }

    /// Reset: take the main stack pointer and the entry point from the
    /// vector table at address 0.
    pub fn reset(&mut self, bus: &mut impl Bus) -> Result<(), Fault> {
        let config = self.config;
        *self = Cpu::new(config);
        self.msp = bus.read(0, Size::Word, 0)? & !3;
        let entry = bus.read(4, Size::Word, 0)?;
        if entry & 1 == 0 {
            return Err(Fault::Unmodelled { what: "a HardFault (reset vector without the Thumb bit)" });
        }
        self.pc = entry & !1;
        Ok(())
    }

    // ---- registers ----

    /// The stack pointer in use.
    pub fn sp(&self) -> u32 {
        if self.uses_psp() { self.psp } else { self.msp }
    }

    pub fn msp(&self) -> u32 {
        self.msp
    }

    pub fn psp(&self) -> u32 {
        self.psp
    }

    /// CONTROL: bit 0 nPRIV, bit 1 SPSEL.
    pub fn control(&self) -> u32 {
        u32::from(self.npriv) | u32::from(self.spsel) << 1
    }

    fn uses_psp(&self) -> bool {
        self.spsel && self.ipsr == 0
    }

    pub(crate) fn set_sp(&mut self, value: u32) {
        // The low two bits of SP are always zero on ARMv6-M.
        if self.uses_psp() {
            self.psp = value & !3;
        } else {
            self.msp = value & !3;
        }
    }

    fn privileged(&self) -> bool {
        self.ipsr != 0 || !self.npriv
    }

    /// A register as an instruction reads it: PC reads as the address of
    /// the instruction plus 4.
    pub fn reg(&self, n: usize) -> u32 {
        match n {
            0..=12 => self.r[n],
            SP => self.sp(),
            LR => self.lr,
            _ => self.at.wrapping_add(4),
        }
    }

    /// Write r0 to r14. PC is written by the branch functions.
    fn set_reg(&mut self, n: usize, value: u32) {
        match n {
            0..=12 => self.r[n] = value,
            SP => self.set_sp(value),
            LR => self.lr = value,
            _ => unreachable!("PC is written by branches"),
        }
    }

    pub fn flag(&self, bit: u32) -> bool {
        self.apsr >> bit & 1 != 0
    }

    fn set_flag(&mut self, bit: u32, value: bool) {
        self.apsr = (self.apsr & !(1 << bit)) | u32::from(value) << bit;
    }

    fn set_nz(&mut self, result: u32) {
        self.set_flag(flag::N, result >> 31 != 0);
        self.set_flag(flag::Z, result == 0);
    }

    fn set_nzcv(&mut self, result: u32, carry: bool, overflow: bool) {
        self.set_nz(result);
        self.set_flag(flag::C, carry);
        self.set_flag(flag::V, overflow);
    }

    fn condition(&self, cond: u32) -> bool {
        let (n, z, c, v) = (self.flag(flag::N), self.flag(flag::Z), self.flag(flag::C), self.flag(flag::V));
        let result = match cond >> 1 {
            0 => z,
            1 => c,
            2 => n,
            3 => v,
            4 => c && !z,
            5 => n == v,
            6 => !z && n == v,
            _ => true,
        };
        if cond & 1 != 0 && cond != 0b1111 { !result } else { result }
    }

    // ---- branches ----

    fn branch_to(&mut self, addr: u32) {
        self.pc = addr & !1;
    }

    /// BX, BLX and POP into PC: bit 0 must be set, as only Thumb exists.
    fn bx_write_pc(&mut self, addr: u32) -> Result<(), Fault> {
        if self.ipsr != 0 && addr >> 28 == 0xF {
            return Err(Fault::Unmodelled { what: "exception return" });
        }
        if addr & 1 == 0 {
            // The T bit clears, and the next instruction raises a HardFault.
            return Err(Fault::Unmodelled { what: "a HardFault (branch to an address without the Thumb bit)" });
        }
        self.branch_to(addr);
        Ok(())
    }

    // ---- memory ----

    fn check_alignment(addr: u32, size: Size) -> Result<(), Fault> {
        if !addr.is_multiple_of(size.bytes()) {
            return Err(Fault::Unmodelled { what: "a HardFault (unaligned access)" });
        }
        Ok(())
    }

    fn load(&mut self, bus: &mut impl Bus, addr: u32, size: Size, cycle: Cycles) -> Result<u32, Fault> {
        Self::check_alignment(addr, size)?;
        bus.read(addr, size, cycle)
    }

    fn store(&mut self, bus: &mut impl Bus, addr: u32, size: Size, value: u32, cycle: Cycles) -> Result<(), Fault> {
        Self::check_alignment(addr, size)?;
        bus.write(addr, size, value, cycle)
    }

    // ---- execution ----

    fn unpredictable(&self, what: &'static str) -> Fault {
        Fault::Unsupported { pc: self.at, what }
    }

    /// Execute one instruction and return the cycles it took.
    pub fn step(&mut self, bus: &mut impl Bus) -> Result<Cycles, Fault> {
        self.at = self.pc;
        let op = bus.fetch(self.at)?;
        if op >> 11 >= 0b11101 {
            let op2 = bus.fetch(self.at.wrapping_add(2))?;
            self.pc = self.at.wrapping_add(4);
            self.execute32(op, op2)
        } else {
            self.pc = self.at.wrapping_add(2);
            self.execute16(bus, op)
        }
    }

    fn invalid(&self, opcode: u32) -> Fault {
        Fault::InvalidOpcode { pc: self.at, opcode }
    }

    fn execute16(&mut self, bus: &mut impl Bus, op: u16) -> Result<Cycles, Fault> {
        let op = u32::from(op);
        let low = |shift: u32| (op >> shift & 7) as usize;
        let (rd, rn) = (low(0), low(3));
        match op >> 11 {
            // LSLS, LSRS and ASRS by an immediate. LSLS #0 is MOVS.
            0b00000..=0b00010 => {
                let value = self.r[rn];
                let imm = op >> 6 & 0x1F;
                let (result, carry) = match op >> 11 {
                    0 if imm == 0 => (value, self.flag(flag::C)),
                    0 => (value << imm, value >> (32 - imm) & 1 != 0),
                    1 => {
                        let n = if imm == 0 { 32 } else { imm };
                        (if n == 32 { 0 } else { value >> n }, value >> (n - 1) & 1 != 0)
                    }
                    _ => {
                        let n = if imm == 0 { 32 } else { imm };
                        (((value as i32) >> n.min(31)) as u32, ((value as i32) >> (n - 1)) & 1 != 0)
                    }
                };
                self.r[rd] = result;
                self.set_nz(result);
                self.set_flag(flag::C, carry);
                Ok(1)
            }
            // ADDS and SUBS with a register or a 3-bit immediate.
            0b00011 => {
                let x = self.r[rn];
                let y = if op & (1 << 10) != 0 { op >> 6 & 7 } else { self.r[low(6)] };
                let (result, c, v) =
                    if op & (1 << 9) == 0 { add_with_carry(x, y, false) } else { add_with_carry(x, !y, true) };
                self.r[rd] = result;
                self.set_nzcv(result, c, v);
                Ok(1)
            }
            // MOVS, CMP, ADDS and SUBS with an 8-bit immediate.
            0b00100..=0b00111 => {
                let d = low(8);
                let imm = op & 0xFF;
                match op >> 11 & 3 {
                    0 => {
                        self.r[d] = imm;
                        self.set_nz(imm);
                    }
                    1 => {
                        let (result, c, v) = add_with_carry(self.r[d], !imm, true);
                        self.set_nzcv(result, c, v);
                    }
                    2 => {
                        let (result, c, v) = add_with_carry(self.r[d], imm, false);
                        self.r[d] = result;
                        self.set_nzcv(result, c, v);
                    }
                    _ => {
                        let (result, c, v) = add_with_carry(self.r[d], !imm, true);
                        self.r[d] = result;
                        self.set_nzcv(result, c, v);
                    }
                }
                Ok(1)
            }
            0b01000 if op & (1 << 10) == 0 => self.data_processing(op, rd, rn),
            0b01000 => self.special_data(op),
            // LDR (literal).
            0b01001 => {
                let addr = (self.reg(PC) & !3).wrapping_add((op & 0xFF) * 4);
                self.r[low(8)] = self.load(bus, addr, Size::Word, 1)?;
                Ok(2)
            }
            // Loads and stores with a register offset.
            0b01010 | 0b01011 => {
                let addr = self.r[rn].wrapping_add(self.r[low(6)]);
                let value = self.r[rd];
                match op >> 9 & 7 {
                    0 => self.store(bus, addr, Size::Word, value, 1)?,
                    1 => self.store(bus, addr, Size::Half, value, 1)?,
                    2 => self.store(bus, addr, Size::Byte, value, 1)?,
                    3 => self.r[rd] = sign_extend(self.load(bus, addr, Size::Byte, 1)?, 8),
                    4 => self.r[rd] = self.load(bus, addr, Size::Word, 1)?,
                    5 => self.r[rd] = self.load(bus, addr, Size::Half, 1)?,
                    6 => self.r[rd] = self.load(bus, addr, Size::Byte, 1)?,
                    _ => self.r[rd] = sign_extend(self.load(bus, addr, Size::Half, 1)?, 16),
                }
                Ok(2)
            }
            // Loads and stores with an immediate offset.
            0b01100..=0b10001 => {
                let imm = op >> 6 & 0x1F;
                let (size, scale) = match op >> 11 {
                    0b01100 | 0b01101 => (Size::Word, 4),
                    0b01110 | 0b01111 => (Size::Byte, 1),
                    _ => (Size::Half, 2),
                };
                let addr = self.r[rn].wrapping_add(imm * scale);
                if op & (1 << 11) != 0 {
                    self.r[rd] = self.load(bus, addr, size, 1)?;
                } else {
                    self.store(bus, addr, size, self.r[rd], 1)?;
                }
                Ok(2)
            }
            // LDR and STR relative to SP.
            0b10010 | 0b10011 => {
                let t = low(8);
                let addr = self.sp().wrapping_add((op & 0xFF) * 4);
                if op & (1 << 11) != 0 {
                    self.r[t] = self.load(bus, addr, Size::Word, 1)?;
                } else {
                    self.store(bus, addr, Size::Word, self.r[t], 1)?;
                }
                Ok(2)
            }
            // ADR, and ADD Rd, SP, #imm.
            0b10100 => {
                self.r[low(8)] = (self.reg(PC) & !3).wrapping_add((op & 0xFF) * 4);
                Ok(1)
            }
            0b10101 => {
                self.r[low(8)] = self.sp().wrapping_add((op & 0xFF) * 4);
                Ok(1)
            }
            0b10110 | 0b10111 => self.miscellaneous(bus, op),
            // STM and LDM, always incrementing after.
            0b11000 | 0b11001 => {
                let n = low(8);
                let list = op & 0xFF;
                if list == 0 {
                    return Err(self.unpredictable("LDM or STM with no registers"));
                }
                let count = list.count_ones();
                let base = self.r[n];
                let load = op & (1 << 11) != 0;
                if !load && list & (1 << n) != 0 && list & ((1 << n) - 1) != 0 {
                    return Err(self.unpredictable("STM that stores its base register, not as the lowest"));
                }
                let mut addr = base;
                for (cycle, reg) in (1..).zip((0..8).filter(|&reg| list & (1 << reg) != 0)) {
                    if load {
                        self.r[reg] = self.load(bus, addr, Size::Word, cycle)?;
                    } else {
                        self.store(bus, addr, Size::Word, self.r[reg], cycle)?;
                    }
                    addr = addr.wrapping_add(4);
                }
                if !load || list & (1 << n) == 0 {
                    self.r[n] = base.wrapping_add(4 * count);
                }
                Ok(1 + count)
            }
            // Conditional branch, UDF and SVC.
            0b11010 | 0b11011 => match op >> 8 & 0xF {
                0b1110 => Err(self.invalid(op)),
                0b1111 => Err(Fault::Unmodelled { what: "SVC (exceptions)" }),
                cond => {
                    if self.condition(cond) {
                        self.branch_to(self.reg(PC).wrapping_add(sign_extend(op & 0xFF, 8) << 1));
                        Ok(2)
                    } else {
                        Ok(1)
                    }
                }
            },
            // B.
            0b11100 => {
                self.branch_to(self.reg(PC).wrapping_add(sign_extend(op & 0x7FF, 11) << 1));
                Ok(2)
            }
            _ => unreachable!("32-bit instructions are decoded elsewhere"),
        }
    }

    /// The sixteen operations of the form `OPS Rdn, Rm`.
    fn data_processing(&mut self, op: u32, d: usize, m: usize) -> Result<Cycles, Fault> {
        let (x, y) = (self.r[d], self.r[m]);
        let carry_in = self.flag(flag::C);
        let mut cycles = 1;
        // Shifts by a register use its bottom byte.
        let amount = y & 0xFF;
        let shift = |result: u32, carry: bool, cpu: &mut Cpu| {
            cpu.r[d] = result;
            cpu.set_nz(result);
            cpu.set_flag(flag::C, carry);
        };
        match op >> 6 & 0xF {
            0x0 | 0x1 | 0xC | 0xE | 0xF => {
                let result = match op >> 6 & 0xF {
                    0x0 => x & y,
                    0x1 => x ^ y,
                    0xC => x | y,
                    0xE => x & !y,
                    _ => !y,
                };
                self.r[d] = result;
                self.set_nz(result);
            }
            0x2 => match amount {
                0 => shift(x, carry_in, self),
                1..=31 => shift(x << amount, x >> (32 - amount) & 1 != 0, self),
                32 => shift(0, x & 1 != 0, self),
                _ => shift(0, false, self),
            },
            0x3 => match amount {
                0 => shift(x, carry_in, self),
                1..=31 => shift(x >> amount, x >> (amount - 1) & 1 != 0, self),
                32 => shift(0, x >> 31 != 0, self),
                _ => shift(0, false, self),
            },
            0x4 => match amount {
                0 => shift(x, carry_in, self),
                1..=31 => shift(((x as i32) >> amount) as u32, ((x as i32) >> (amount - 1)) & 1 != 0, self),
                _ => shift(((x as i32) >> 31) as u32, x >> 31 != 0, self),
            },
            0x7 => {
                if amount == 0 {
                    shift(x, carry_in, self);
                } else {
                    let result = x.rotate_right(amount % 32);
                    shift(result, result >> 31 != 0, self);
                }
            }
            0x5 | 0x6 | 0x9 | 0xA | 0xB => {
                let (a, b, c) = match op >> 6 & 0xF {
                    0x5 => (x, y, carry_in),
                    0x6 => (x, !y, carry_in),
                    0x9 => (!y, 0, true), // RSBS Rd, Rn, #0, with Rn in the Rm field
                    0xA => (x, !y, true),
                    _ => (x, y, false),
                };
                let (result, c, v) = add_with_carry(a, b, c);
                if !matches!(op >> 6 & 0xF, 0xA | 0xB) {
                    self.r[d] = result;
                }
                self.set_nzcv(result, c, v);
            }
            0x8 => self.set_nz(x & y),
            _ => {
                // MULS Rdm, Rn, Rdm: C and V are left as they are.
                let result = x.wrapping_mul(y);
                self.r[d] = result;
                self.set_nz(result);
                cycles = self.config.multiply_cycles;
            }
        }
        Ok(cycles)
    }

    /// ADD, CMP and MOV with high registers, BX and BLX.
    fn special_data(&mut self, op: u32) -> Result<Cycles, Fault> {
        let dn = ((op >> 4 & 8) | (op & 7)) as usize;
        let m = (op >> 3 & 0xF) as usize;
        match op >> 8 & 3 {
            0 => {
                if dn == PC && m == PC {
                    return Err(self.unpredictable("ADD PC, PC"));
                }
                let result = self.reg(dn).wrapping_add(self.reg(m));
                if dn == PC {
                    self.branch_to(result);
                    return Ok(2);
                }
                self.set_reg(dn, result);
                Ok(1)
            }
            1 => {
                if (dn < 8 && m < 8) || dn == PC || m == PC {
                    return Err(self.unpredictable("CMP with two low registers, or with PC"));
                }
                let (result, c, v) = add_with_carry(self.reg(dn), !self.reg(m), true);
                self.set_nzcv(result, c, v);
                Ok(1)
            }
            2 => {
                let value = self.reg(m);
                if dn == PC {
                    self.branch_to(value);
                    return Ok(2);
                }
                self.set_reg(dn, value);
                Ok(1)
            }
            _ => {
                if op & 7 != 0 {
                    return Err(self.unpredictable("BX or BLX with nonzero low bits"));
                }
                let target = self.reg(m);
                if op & (1 << 7) != 0 {
                    if m == PC {
                        return Err(self.unpredictable("BLX PC"));
                    }
                    self.lr = self.at.wrapping_add(2) | 1;
                }
                self.bx_write_pc(target)?;
                Ok(2)
            }
        }
    }

    fn miscellaneous(&mut self, bus: &mut impl Bus, op: u32) -> Result<Cycles, Fault> {
        let (d, m) = ((op & 7) as usize, (op >> 3 & 7) as usize);
        match op >> 8 & 0xF {
            // ADD SP, SP, #imm and SUB SP, SP, #imm.
            0b0000 => {
                let imm = (op & 0x7F) * 4;
                let sp = if op & 0x80 == 0 { self.sp().wrapping_add(imm) } else { self.sp().wrapping_sub(imm) };
                self.set_sp(sp);
                Ok(1)
            }
            // SXTH, SXTB, UXTH, UXTB.
            0b0010 => {
                let value = self.r[m];
                self.r[d] = match op >> 6 & 3 {
                    0 => sign_extend(value & 0xFFFF, 16),
                    1 => sign_extend(value & 0xFF, 8),
                    2 => value & 0xFFFF,
                    _ => value & 0xFF,
                };
                Ok(1)
            }
            // PUSH.
            0b0100 | 0b0101 => {
                let list = (op & 0xFF) | (op >> 8 & 1) << LR;
                if list == 0 {
                    return Err(self.unpredictable("PUSH with no registers"));
                }
                let count = list.count_ones();
                let start = self.sp().wrapping_sub(4 * count);
                let mut addr = start;
                for (cycle, reg) in (1..).zip((0..16).filter(|&reg| list & (1 << reg) != 0)) {
                    self.store(bus, addr, Size::Word, self.reg(reg), cycle)?;
                    addr = addr.wrapping_add(4);
                }
                self.set_sp(start);
                Ok(1 + count)
            }
            // CPSIE i and CPSID i.
            0b0110 if op & 0xEF == 0x62 => {
                if self.privileged() {
                    self.primask = op & 0x10 != 0;
                }
                Ok(1)
            }
            // REV, REV16, REVSH.
            0b1010 if op >> 6 & 3 != 2 => {
                let value = self.r[m];
                self.r[d] = match op >> 6 & 3 {
                    0 => value.swap_bytes(),
                    1 => (value & 0xFF00_FF00) >> 8 | (value & 0x00FF_00FF) << 8,
                    _ => sign_extend((value & 0xFF) << 8 | (value >> 8 & 0xFF), 16),
                };
                Ok(1)
            }
            // POP.
            0b1100 | 0b1101 => {
                let list = (op & 0xFF) | (op >> 8 & 1) << PC;
                if list == 0 {
                    return Err(self.unpredictable("POP with no registers"));
                }
                let count = list.count_ones();
                let mut addr = self.sp();
                let mut new_pc = None;
                for (cycle, reg) in (1..).zip((0..16).filter(|&reg| list & (1 << reg) != 0)) {
                    let value = self.load(bus, addr, Size::Word, cycle)?;
                    if reg == PC {
                        new_pc = Some(value);
                    } else {
                        self.r[reg] = value;
                    }
                    addr = addr.wrapping_add(4);
                }
                self.set_sp(addr);
                match new_pc {
                    Some(target) => {
                        self.bx_write_pc(target)?;
                        Ok(3 + count)
                    }
                    None => Ok(1 + count),
                }
            }
            0b1110 => Err(Fault::Unsupported { pc: self.at, what: "BKPT" }),
            // Hints.
            0b1111 if op & 0xF == 0 => match op >> 4 & 0xF {
                0 | 1 => Ok(1), // NOP, YIELD
                2 => {
                    // WFE: sleep unless an event is pending.
                    if !std::mem::take(&mut self.event) {
                        self.sleeping = true;
                    }
                    Ok(2)
                }
                3 => {
                    self.sleeping = true;
                    Ok(2)
                }
                4 => {
                    self.event = true;
                    Ok(1)
                }
                _ => Err(Fault::Unsupported { pc: self.at, what: "an unallocated hint" }),
            },
            _ => Err(self.invalid(op)),
        }
    }

    /// The 32-bit instructions: BL and the system instructions, none of
    /// which touch memory.
    fn execute32(&mut self, op1: u16, op2: u16) -> Result<Cycles, Fault> {
        let (op1, op2) = (u32::from(op1), u32::from(op2));
        let opcode = op1 << 16 | op2;
        // BL.
        if op1 & 0xF800 == 0xF000 && op2 & 0xD000 == 0xD000 {
            let s = op1 >> 10 & 1;
            let i1 = !(op2 >> 13 ^ s) & 1;
            let i2 = !(op2 >> 11 ^ s) & 1;
            let imm = s << 24 | i1 << 23 | i2 << 22 | (op1 & 0x3FF) << 12 | (op2 & 0x7FF) << 1;
            self.lr = self.pc | 1;
            self.branch_to(self.pc.wrapping_add(sign_extend(imm, 25)));
            return Ok(3);
        }
        // MSR.
        if op1 & 0xFFF0 == 0xF380 && op2 & 0xFF00 == 0x8800 {
            let n = (op1 & 0xF) as usize;
            let sysm = op2 & 0xFF;
            if n == SP || n == PC || !Self::valid_sysm(sysm) {
                return Err(self.unpredictable("MSR with SP, PC or an unknown register"));
            }
            self.msr(sysm, self.reg(n));
            return Ok(3);
        }
        // MRS.
        if op1 == 0xF3EF && op2 & 0xF000 == 0x8000 {
            let d = (op2 >> 8 & 0xF) as usize;
            let sysm = op2 & 0xFF;
            if d == SP || d == PC || !Self::valid_sysm(sysm) {
                return Err(self.unpredictable("MRS into SP or PC, or from an unknown register"));
            }
            let value = self.mrs(sysm);
            self.set_reg(d, value);
            return Ok(3);
        }
        // DSB, DMB, ISB: with one core and no caches there is nothing to wait for.
        if op1 == 0xF3BF && matches!(op2 & 0xFFF0, 0x8F40 | 0x8F50 | 0x8F60) {
            return Ok(3);
        }
        Err(self.invalid(opcode))
    }

    fn valid_sysm(sysm: u32) -> bool {
        use sysm::*;
        matches!(sysm, APSR | IAPSR | EAPSR | XPSR | IPSR | EPSR | IEPSR | MSP | PSP | PRIMASK | CONTROL)
    }

    fn mrs(&self, sysm: u32) -> u32 {
        match sysm {
            sysm::MSP if self.privileged() => self.msp,
            sysm::PSP if self.privileged() => self.psp,
            sysm::MSP | sysm::PSP => 0,
            sysm::PRIMASK => u32::from(self.primask),
            sysm::CONTROL => self.control(),
            _ => {
                // The PSR views: bit 0 of SYSm adds IPSR, bit 2 leaves out
                // APSR. EPSR reads as zero.
                let mut value = 0;
                if sysm & 1 != 0 {
                    value |= self.ipsr & 0x3F;
                }
                if sysm & 4 == 0 {
                    value |= self.apsr;
                }
                value
            }
        }
    }

    fn msr(&mut self, sysm: u32, value: u32) {
        match sysm {
            // Only the views that include APSR write it.
            sysm::APSR | sysm::IAPSR | sysm::EAPSR | sysm::XPSR => self.apsr = value & 0xF000_0000,
            sysm::MSP if self.privileged() => self.msp = value & !3,
            sysm::PSP if self.privileged() => self.psp = value & !3,
            sysm::PRIMASK if self.privileged() => self.primask = value & 1 != 0,
            sysm::CONTROL if self.privileged() => {
                self.npriv = value & 1 != 0;
                if self.ipsr == 0 {
                    self.spsel = value & 2 != 0;
                }
            }
            // IPSR and EPSR cannot be written; unprivileged writes are
            // ignored.
            _ => {}
        }
    }
}
