//! The 32-bit loads and stores: single, dual, multiple and exclusive, and
//! the table branches (DDI 0403E.e A5.3.5 to A5.3.10).
//!
//! Cycles follow 100166 0001-04 table 3-1 and section 3.3.3: a load takes
//! 2, a load into the PC 2+P, a dual access 1+N and a multiple one 1+N,
//! plus P where it loads the PC.

use super::{Access, Cpu, Exec, LOAD_REFILL, PC, SP, Split, Then, Trap};
use crate::v7m::scs::Fault;
use crate::{Bus, Cycles, Size};

/// The cycles of a store with an immediate offset. Table 3-1 gives 2, but
/// section 3.3.3 says "STR Rx,[Ry,#imm] is always one cycle", as the data
/// goes out while the next instruction runs. The model takes 1, as for the
/// 16-bit stores.
//
// TODO: measure on hardware.
const STORE_IMMEDIATE_CYCLES: Cycles = 1;

/// The cycles of TBB and TBH. Table 3-1 gives 2+P, 5 cycles, but section
/// 3.3.3 says "at least two cycles for the load, one cycle for the add, and
/// three cycles for the pipeline reload. This means at least six cycles".
/// The model takes 6.
//
// TODO: measure on hardware.
const TABLE_BRANCH_CYCLES: Cycles = 6;

/// How a single load or store finds its address.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// The base register plus or minus an immediate, or the PC aligned
    /// down to a word plus or minus one.
    Offset,
    /// The base register plus a shifted register.
    Register,
    /// An immediate offset, with the base register written back.
    Writeback,
    /// LDRT and its kin: a positive immediate offset, accessed as
    /// unprivileged code does.
    User,
}

impl Cpu {
    /// The single loads and stores, and the memory hints (DDI 0403E.e
    /// A5.3.7 to A5.3.10, tables A5-18 to A5-21).
    pub(super) fn single(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let load = op1 & 0x10 != 0;
        let signed = op1 & 0x100 != 0;
        let size = match op1 >> 5 & 3 {
            0 => Size::Byte,
            1 => Size::Half,
            2 if !signed => Size::Word,
            _ => return Err(self.undefined()),
        };
        let (n, t) = ((op1 & 0xF) as usize, (op2 >> 12) as usize);
        let (addr, mode, writeback) = match self.address(op1, op2, load)? {
            Some(address) => address,
            None => return Err(self.undefined()),
        };
        if load && t == PC && size != Size::Word {
            return self.memory_hint(size, mode);
        }
        if mode == Mode::User && (t == SP || t == PC) {
            return Err(self.unpredictable("LDRT or STRT and their kin with SP or PC"));
        }
        if writeback.is_some() && n == t {
            return Err(self.unpredictable("a load or store that writes back its own register"));
        }
        if size != Size::Word && t == SP {
            return Err(self.unpredictable("a byte or halfword load or store with SP"));
        }
        let user = mode == Mode::User;
        let then = writeback.map_or(Then::Nothing, |value| Then::SetReg(n, value));
        if load {
            let sign = signed.then_some(size.bytes() * 8);
            let cycles = if t == PC {
                if addr & 3 != 0 {
                    return Err(self.unpredictable("a load into the PC from an unaligned address"));
                }
                2 + LOAD_REFILL
            } else {
                2
            };
            let access =
                Access::Load { reg: t, addr, size, sign, user, then, split: Split::default() };
            self.leave(bus, access, cycles)
        } else {
            if t == PC {
                return Err(self.unpredictable("a store of the PC"));
            }
            let cycles = if mode == Mode::Register { 2 } else { STORE_IMMEDIATE_CYCLES };
            let value = self.reg(t);
            let access = Access::Store { addr, size, value, user, then, split: Split::default() };
            self.leave(bus, access, cycles)
        }
    }

    /// The address of a single load or store, how it is found, and the
    /// value its base register is written back with, if it is. `None` if
    /// the encoding is UNDEFINED.
    fn address(
        &self,
        op1: u32,
        op2: u32,
        load: bool,
    ) -> Result<Option<(u32, Mode, Option<u32>)>, Trap> {
        let n = (op1 & 0xF) as usize;
        let up = op1 & 0x80 != 0;
        let offset = |base: u32, imm: u32, up: bool| match up {
            true => base.wrapping_add(imm),
            false => base.wrapping_sub(imm),
        };
        if n == PC {
            // A literal: there is no store to one.
            let base = self.reg(PC) & !3;
            return Ok(load.then(|| (offset(base, op2 & 0xFFF, up), Mode::Offset, None)));
        }
        let base = self.reg(n);
        if up {
            return Ok(Some((base.wrapping_add(op2 & 0xFFF), Mode::Offset, None)));
        }
        let imm8 = op2 & 0xFF;
        Ok(match op2 >> 8 & 0xF {
            0b0000 if op2 >> 6 & 3 == 0 => {
                let m = (op2 & 0xF) as usize;
                if m == SP || m == PC {
                    return Err(self.unpredictable("a register offset in SP or PC"));
                }
                Some((base.wrapping_add(self.reg(m) << (op2 >> 4 & 3)), Mode::Register, None))
            }
            0b1100 => Some((base.wrapping_sub(imm8), Mode::Offset, None)),
            0b1110 => Some((base.wrapping_add(imm8), Mode::User, None)),
            // P:U:W with W set: indexed before or after, and written back.
            puw if puw & 0b1001 == 0b1001 => {
                let address = offset(base, imm8, puw & 0b10 != 0);
                let at = if puw & 0b100 != 0 { address } else { base };
                Some((at, Mode::Writeback, Some(address)))
            }
            _ => None,
        })
    }

    /// A byte or halfword load into the PC: PLD and PLI, which do nothing
    /// here as there are no caches, or an unallocated memory hint (tables
    /// A5-19 and A5-20).
    fn memory_hint(&self, size: Size, mode: Mode) -> Exec {
        match mode {
            Mode::Writeback | Mode::User => {
                Err(self.unpredictable("a byte or halfword load into the PC"))
            }
            _ if size == Size::Half => Err(self.unsupported("an unallocated memory hint")),
            // PLD and PLI. 100166 0001-04 table 3-1 does not list them. The
            // model takes 1 cycle.
            //
            // TODO: measure on hardware.
            _ => Ok(1),
        }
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
            (0b01, 0b01) if op2 >> 4 & 0xE == 0 => self.table_branch(bus, op1, op2),
            (0b01, 0b00 | 0b01) if op2 >> 4 & 0xE == 0b0100 => self.exclusive(bus, op1, op2),
            (0b01, 0b00 | 0b01) => Err(self.undefined()),
            _ => self.dual(bus, op1, op2),
        }
    }

    /// LDREX, STREX and their byte and halfword forms (DDI 0403E.e A3.4.1,
    /// A7.7.52 to A7.7.54 and A7.7.167 to A7.7.169). Each takes 2 cycles
    /// (100166 0001-04 table 3-1).
    fn exclusive(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let load = op1 & 0x10 != 0;
        let (n, t) = ((op1 & 0xF) as usize, (op2 >> 12) as usize);
        // The word forms have an offset, the others a (1) field in its place.
        let (size, offset, d, ones) = match op1 & 0x80 == 0 {
            true => (Size::Word, (op2 & 0xFF) << 2, (op2 >> 8 & 0xF) as usize, 0xF00),
            false if op2 & 0x10 != 0 => (Size::Half, 0, (op2 & 0xF) as usize, 0xF00),
            false => (Size::Byte, 0, (op2 & 0xF) as usize, 0xF00),
        };
        let ones = match (load, size) {
            (true, Size::Word) => ones,
            (true, _) => ones | 0xF,
            (false, Size::Word) => 0,
            (false, _) => ones,
        };
        if op2 & ones != ones {
            return Err(self.unpredictable("an exclusive load or store with a (1) bit clear"));
        }
        if t == SP || t == PC || n == PC {
            return Err(self.unpredictable("an exclusive load or store with SP or PC"));
        }
        if !load && (d == SP || d == PC || d == n || d == t) {
            return Err(self.unpredictable("STREX with its status in SP, PC, Rn or Rt"));
        }
        let addr = self.reg(n).wrapping_add(offset);
        // Exclusives must be aligned, or raise an UNALIGNED UsageFault
        // (A3.2.1).
        if !addr.is_multiple_of(size.bytes()) {
            return Err(Trap::Raise(Fault::Unaligned, "an unaligned exclusive load or store"));
        }
        // "The Cortex-M4 processor does not support exclusive accesses to
        // bit-band regions" (100166 0001-04 section 3.6).
        if (0x2200_0000..0x2400_0000).contains(&addr) || (0x4200_0000..0x4400_0000).contains(&addr)
        {
            return Err(self.unpredictable("an exclusive load or store to a bit-band alias"));
        }
        if load {
            self.exclusive = Some(size);
            return self.leave(bus, Access::load(t, addr, size, None), 2);
        }
        // The monitor holds no address, so any STREX matches the last LDREX.
        // A different size "can be UNPREDICTABLE" (A3.4.5).
        //
        // Whether other stores clear the monitor is IMPLEMENTATION DEFINED
        // (A3.4.1), and the TRM does not say. The model leaves it as it is.
        // TODO: measure on hardware.
        match self.exclusive.take() {
            Some(tagged) if tagged != size => {
                Err(self.unpredictable("STREX of another size than the LDREX before it"))
            }
            Some(_) => {
                let value = self.reg(t);
                let then = Then::SetReg(d, 0);
                let split = Split::default();
                self.leave(bus, Access::Store { addr, size, value, user: false, then, split }, 2)
            }
            None => {
                self.set_reg(d, 1);
                Ok(2)
            }
        }
    }

    /// LDRD and STRD (DDI 0403E.e A7.7.50, A7.7.51 and A7.7.166).
    fn dual(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let (index, up) = (op1 & 0x100 != 0, op1 & 0x80 != 0);
        let (writeback, load) = (op1 & 0x20 != 0, op1 & 0x10 != 0);
        let n = (op1 & 0xF) as usize;
        let (t, t2) = ((op2 >> 12) as usize, (op2 >> 8 & 0xF) as usize);
        let imm = (op2 & 0xFF) << 2;
        if t == SP || t == PC || t2 == SP || t2 == PC || load && t == t2 {
            return Err(self.unpredictable("LDRD or STRD with SP or PC, or twice the same"));
        }
        if writeback && (n == t || n == t2) {
            return Err(self.unpredictable("LDRD or STRD that writes back its own register"));
        }
        let base = if n == PC {
            if !load || writeback || self.reg(PC) & 3 != 0 {
                return Err(self.unpredictable("STRD from the PC, or LDRD from an unaligned PC"));
            }
            self.reg(PC)
        } else {
            self.reg(n)
        };
        let address = if up { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
        let addr = if index { address } else { base };
        self.check_multiple(addr)?;
        let then = if writeback { Then::SetReg(n, address) } else { Then::Nothing };
        let access = Access::Double { load, regs: [t, t2], addr, second: false, then };
        self.leave(bus, access, 3)
    }

    /// TBB and TBH (DDI 0403E.e A7.7.185).
    fn table_branch(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let (n, m) = ((op1 & 0xF) as usize, (op2 & 0xF) as usize);
        if op2 & 0xFF00 != 0xF000 {
            return Err(self.unpredictable("TBB or TBH with a (1) bit clear or a (0) bit set"));
        }
        if n == SP || m == SP || m == PC {
            return Err(self.unpredictable("TBB or TBH with SP, or with an index in PC"));
        }
        let (size, index) = match op2 & 0x10 != 0 {
            true => (Size::Half, self.reg(m) << 1),
            false => (Size::Byte, self.reg(m)),
        };
        let addr = self.reg(n).wrapping_add(index);
        self.leave(bus, Access::Table { addr, size, split: Split::default() }, TABLE_BRANCH_CYCLES)
    }

    /// LDM, LDMDB, STM and STMDB, and with SP and writeback POP and PUSH
    /// (DDI 0403E.e A5.3.5 table A5-16).
    pub(super) fn multiple(&mut self, bus: &mut (impl Bus + ?Sized), op1: u32, op2: u32) -> Exec {
        let increment = match op1 >> 7 & 3 {
            0b01 => true,
            0b10 => false,
            _ => return Err(self.undefined()),
        };
        let (writeback, load) = (op1 & 0x20 != 0, op1 & 0x10 != 0);
        let n = (op1 & 0xF) as usize;
        let list = op2;
        let count = list.count_ones();
        if n == PC || count < 2 || list & (1 << SP) != 0 {
            return Err(self.unpredictable("LDM or STM from PC, of SP, or of one register"));
        }
        if load && list >> 14 == 0b11 || !load && list >> 15 != 0 {
            return Err(self.unpredictable("LDM of both LR and PC, or STM of PC"));
        }
        if writeback && list & (1 << n) != 0 {
            return Err(self.unpredictable("LDM or STM that writes back a register in its list"));
        }
        let base = self.reg(n);
        let addr = if increment { base } else { base.wrapping_sub(4 * count) };
        self.check_multiple(addr)?;
        let then = match (writeback, increment) {
            (false, _) => Then::Nothing,
            (true, true) => Then::SetReg(n, base.wrapping_add(4 * count)),
            (true, false) => Then::SetReg(n, addr),
        };
        let refill = if list >> 15 != 0 { LOAD_REFILL } else { 0 };
        let access = Access::Multiple { load, list, addr, cycle: 1, then };
        self.leave(bus, access, 1 + count + refill)
    }
}
