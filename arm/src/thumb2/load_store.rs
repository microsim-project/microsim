//! The 32-bit loads and stores: single, dual, multiple and exclusive, and
//! the table branches (DDI 0403E.e A5.3.5 to A5.3.10).

use super::basic::check_multiple;
use super::memory::{Access, Split, Then};
use super::{Effect, PC, Raised, SP, Thumb2};
use crate::Size;

/// How a single load or store finds its address.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// The base register plus or minus an immediate, the PC aligned down to
    /// a word plus or minus one, or the base register plus a shifted one.
    Offset,
    /// An immediate offset, with the base register written back.
    Writeback,
    /// LDRT and its kin: a positive immediate offset, accessed as
    /// unprivileged code does.
    User,
}

/// The address of a single load or store, how it is found, and the value its
/// base register is written back with, if it is.
type Address = (u32, Mode, Option<u32>);

/// The single loads and stores, and the memory hints (DDI 0403E.e
/// A5.3.7 to A5.3.10, tables A5-18 to A5-21).
pub(crate) fn single<C: Thumb2>(core: &C, op1: u32, op2: u32) -> Result<Effect, C::Trap> {
    let load = op1 & 0x10 != 0;
    let signed = op1 & 0x100 != 0;
    let size = match op1 >> 5 & 3 {
        0 => Size::Byte,
        1 => Size::Half,
        2 if !signed => Size::Word,
        _ => return Err(core.undefined()),
    };
    let (n, t) = ((op1 & 0xF) as usize, (op2 >> 12) as usize);
    let (addr, mode, writeback) = match address(core, op1, op2, load)? {
        Some(address) => address,
        None => return Err(core.undefined()),
    };
    if load && t == PC && size != Size::Word {
        return memory_hint(core, size, mode);
    }
    if mode == Mode::User && (t == SP || t == PC) {
        return Err(core.unpredictable("LDRT or STRT and their kin with SP or PC"));
    }
    if writeback.is_some() && n == t {
        return Err(core.unpredictable("a load or store that writes back its own register"));
    }
    if size != Size::Word && t == SP {
        return Err(core.unpredictable("a byte or halfword load or store with SP"));
    }
    let user = mode == Mode::User;
    let then = writeback.map_or(Then::Nothing, |value| Then::SetReg(n, value));
    if load {
        let sign = signed.then_some(size.bytes() * 8);
        if t == PC && addr & 3 != 0 {
            return Err(core.unpredictable("a load into the PC from an unaligned address"));
        }
        let access = Access::Load { reg: t, addr, size, sign, user, then, split: Split::default() };
        Ok(Effect::Access(access))
    } else {
        if t == PC {
            return Err(core.unpredictable("a store of the PC"));
        }
        let value = core.reg(t);
        let access = Access::Store { addr, size, value, user, then, split: Split::default() };
        Ok(Effect::Access(access))
    }
}

/// Find the address of a single load or store. `None` if the encoding is
/// UNDEFINED.
fn address<C: Thumb2>(
    core: &C,
    op1: u32,
    op2: u32,
    load: bool,
) -> Result<Option<Address>, C::Trap> {
    let n = (op1 & 0xF) as usize;
    let up = op1 & 0x80 != 0;
    let offset = |base: u32, imm: u32, up: bool| match up {
        true => base.wrapping_add(imm),
        false => base.wrapping_sub(imm),
    };
    if n == PC {
        // A literal: there is no store to one.
        let base = core.reg(PC) & !3;
        return Ok(load.then(|| (offset(base, op2 & 0xFFF, up), Mode::Offset, None)));
    }
    let base = core.reg(n);
    if up {
        return Ok(Some((base.wrapping_add(op2 & 0xFFF), Mode::Offset, None)));
    }
    let imm8 = op2 & 0xFF;
    Ok(match op2 >> 8 & 0xF {
        0b0000 if op2 >> 6 & 3 == 0 => {
            let m = (op2 & 0xF) as usize;
            if m == SP || m == PC {
                return Err(core.unpredictable("a register offset in SP or PC"));
            }
            Some((base.wrapping_add(core.reg(m) << (op2 >> 4 & 3)), Mode::Offset, None))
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
fn memory_hint<C: Thumb2>(core: &C, size: Size, mode: Mode) -> Result<Effect, C::Trap> {
    match mode {
        Mode::Writeback | Mode::User => {
            Err(core.unpredictable("a byte or halfword load into the PC"))
        }
        _ if size == Size::Half => Err(core.unsupported("an unallocated memory hint")),
        // PLD and PLI.
        _ => Ok(Effect::Done),
    }
}

/// An exclusive load or store: LDREX, STREX or one of their byte and
/// halfword forms (DDI 0403E.e A3.4.1, A7.7.52 to A7.7.54 and A7.7.167 to
/// A7.7.169).
pub(crate) struct Exclusive {
    pub load: bool,
    pub addr: u32,
    pub size: Size,
    /// The register to load or store.
    t: usize,
    /// The register for the status of a store.
    pub status: usize,
}

/// Decode an exclusive load or store.
pub(crate) fn exclusive<C: Thumb2>(core: &C, op1: u32, op2: u32) -> Result<Exclusive, C::Trap> {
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
        return Err(core.unpredictable("an exclusive load or store with a (1) bit clear"));
    }
    Exclusive::new(core, load, size, n, offset, t, d)
}

impl Exclusive {
    /// An exclusive access of register `t` at the address in register `n`
    /// plus `offset`. A store has its status in register `d`, which a load
    /// ignores.
    pub(crate) fn new<C: Thumb2>(
        core: &C,
        load: bool,
        size: Size,
        n: usize,
        offset: u32,
        t: usize,
        d: usize,
    ) -> Result<Exclusive, C::Trap> {
        if t == SP || t == PC || n == PC {
            return Err(core.unpredictable("an exclusive load or store with SP or PC"));
        }
        if !load && (d == SP || d == PC || d == n || d == t) {
            return Err(
                core.unpredictable("an exclusive store with its status in SP, PC, Rn or Rt")
            );
        }
        let addr = core.reg(n).wrapping_add(offset);
        // Exclusives must be aligned, or raise an UNALIGNED UsageFault
        // (A3.2.1).
        if !addr.is_multiple_of(size.bytes()) {
            return Err(core.raise(Raised::Unaligned, "an unaligned exclusive load or store"));
        }
        Ok(Exclusive { load, addr, size, t, status: d })
    }

    /// Do what the local monitor, `tagged`, allows. It has the size of the
    /// last exclusive load while it is in its Exclusive Access state, and no
    /// address, so any store matches the last load.
    ///
    /// A different size "can be UNPREDICTABLE" (DDI 0403E.e A3.4.5).
    pub(crate) fn run<C: Thumb2>(
        self,
        core: &mut C,
        tagged: &mut Option<Size>,
    ) -> Result<Effect, C::Trap> {
        let Exclusive { load, addr, size, t, status: d } = self;
        if load {
            *tagged = Some(size);
            return Ok(Effect::Access(Access::load(t, addr, size, None)));
        }
        match tagged.take() {
            Some(tagged) if tagged != size => {
                Err(core.unpredictable("STREX of another size than the LDREX before it"))
            }
            Some(_) => Ok(Effect::Access(Access::Store {
                addr,
                size,
                value: core.reg(t),
                user: false,
                then: Then::SetReg(d, 0),
                split: Split::default(),
            })),
            None => {
                core.reg_set(d, 1);
                Ok(Effect::Done)
            }
        }
    }
}

/// LDRD and STRD (DDI 0403E.e A7.7.50, A7.7.51 and A7.7.166).
pub(crate) fn dual<C: Thumb2>(core: &C, op1: u32, op2: u32) -> Result<Access, C::Trap> {
    let (index, up) = (op1 & 0x100 != 0, op1 & 0x80 != 0);
    let (writeback, load) = (op1 & 0x20 != 0, op1 & 0x10 != 0);
    let n = (op1 & 0xF) as usize;
    let (t, t2) = ((op2 >> 12) as usize, (op2 >> 8 & 0xF) as usize);
    let imm = (op2 & 0xFF) << 2;
    if t == SP || t == PC || t2 == SP || t2 == PC || load && t == t2 {
        return Err(core.unpredictable("LDRD or STRD with SP or PC, or twice the same"));
    }
    if writeback && (n == t || n == t2) {
        return Err(core.unpredictable("LDRD or STRD that writes back its own register"));
    }
    let base = if n == PC {
        if !load || writeback || core.reg(PC) & 3 != 0 {
            return Err(core.unpredictable("STRD from the PC, or LDRD from an unaligned PC"));
        }
        core.reg(PC)
    } else {
        core.reg(n)
    };
    let address = if up { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
    let addr = if index { address } else { base };
    check_multiple(core, addr)?;
    let then = if writeback { Then::SetReg(n, address) } else { Then::Nothing };
    let access = Access::Double { load, regs: [t, t2], addr, second: false, then };
    Ok(access)
}

/// TBB and TBH (DDI 0403E.e A7.7.185).
pub(crate) fn table_branch<C: Thumb2>(core: &C, op1: u32, op2: u32) -> Result<Access, C::Trap> {
    let (n, m) = ((op1 & 0xF) as usize, (op2 & 0xF) as usize);
    if op2 & 0xFF00 != 0xF000 {
        return Err(core.unpredictable("TBB or TBH with a (1) bit clear or a (0) bit set"));
    }
    if n == SP || m == SP || m == PC {
        return Err(core.unpredictable("TBB or TBH with SP, or with an index in PC"));
    }
    let (size, index) = match op2 & 0x10 != 0 {
        true => (Size::Half, core.reg(m) << 1),
        false => (Size::Byte, core.reg(m)),
    };
    let addr = core.reg(n).wrapping_add(index);
    Ok(Access::Table { addr, size, split: Split::default() })
}

/// LDM, LDMDB, STM and STMDB, and with SP and writeback POP and PUSH
/// (DDI 0403E.e A5.3.5 table A5-16).
pub(crate) fn multiple<C: Thumb2>(core: &C, op1: u32, op2: u32) -> Result<Access, C::Trap> {
    let increment = match op1 >> 7 & 3 {
        0b01 => true,
        0b10 => false,
        _ => return Err(core.undefined()),
    };
    let (writeback, load) = (op1 & 0x20 != 0, op1 & 0x10 != 0);
    let n = (op1 & 0xF) as usize;
    let list = op2;
    let count = list.count_ones();
    if n == PC || count < 2 || list & (1 << SP) != 0 {
        return Err(core.unpredictable("LDM or STM from PC, of SP, or of one register"));
    }
    if load && list >> 14 == 0b11 || !load && list >> 15 != 0 {
        return Err(core.unpredictable("LDM of both LR and PC, or STM of PC"));
    }
    if writeback && list & (1 << n) != 0 {
        return Err(core.unpredictable("LDM or STM that writes back a register in its list"));
    }
    let base = core.reg(n);
    let addr = if increment { base } else { base.wrapping_sub(4 * count) };
    check_multiple(core, addr)?;
    let then = match (writeback, increment) {
        (false, _) => Then::Nothing,
        (true, true) => Then::SetReg(n, base.wrapping_add(4 * count)),
        (true, false) => Then::SetReg(n, addr),
    };
    Ok(Access::Multiple { load, list, addr, cycle: 1, then })
}
