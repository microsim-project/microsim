//! The memory accesses of instructions: what is to be moved where, in
//! aligned parts, and what happens once it is.
//!
//! An instruction decodes to an [`Access`]. The core does as much of it as
//! its bus can at once, with [`proceed`], and the rest in the slow part of
//! a step, with [`perform`].

use super::{PC, Thumb2};
use crate::alu::sign_extend;
use crate::step::Cx;
use crate::{Answer, Bus, Cycles, Size};

/// The memory access of an instruction, or what is left of it.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Access {
    /// LDR and its byte and halfword forms, sign-extended from `sign` bits
    /// if given.
    /// `user` for LDRT and its kin, which access memory as unprivileged
    /// code does. `then` is the writeback of the base register. An
    /// unaligned access is done in aligned parts, as far as `split` says.
    Load {
        reg: usize,
        addr: u32,
        size: Size,
        sign: Option<u32>,
        user: bool,
        then: Then,
        split: Split,
    },
    Store {
        addr: u32,
        size: Size,
        value: u32,
        user: bool,
        then: Then,
        split: Split,
    },
    /// LDRD and STRD: `regs` as words from `addr` up. `second` once the
    /// first word is moved.
    Double {
        load: bool,
        regs: [usize; 2],
        addr: u32,
        second: bool,
        then: Then,
    },
    /// A load, into `reg`, or a store of the bit that a word of a bit-band
    /// alias stands for: `bit` of what is at `addr`. A load has it at bit
    /// `lane` of `reg`, or nowhere, and 0 in the others. A store reads what is
    /// there first, into `read`. Only an ARMv7-M core has these.
    Bit {
        reg: Option<usize>,
        addr: u32,
        size: Size,
        bit: u32,
        lane: Option<u32>,
        set: bool,
        read: Option<u32>,
        then: Then,
    },
    /// The loads and stores of several registers from a bit-band alias: the
    /// register `regs` has next is the word at `alias`, which stands for a bit.
    /// The first is in cycle `cycle`, and a store reads what holds the bit
    /// first, into `read`.
    Bits {
        load: bool,
        regs: Regs,
        alias: u32,
        cycle: Cycles,
        read: Option<u32>,
        then: Then,
    },
    /// TBB and TBH: read the entry at `addr`, and branch forward by twice
    /// its value.
    Table {
        addr: u32,
        size: Size,
        split: Split,
    },
    /// LDM, STM, PUSH and POP: the registers in `list`, as words from
    /// `addr` up, the first in cycle `cycle`. A POP into the PC branches.
    /// As words are moved, they leave `list`.
    Multiple {
        load: bool,
        list: u32,
        addr: u32,
        cycle: Cycles,
        then: Then,
    },
    /// The loads and stores of the floating-point extension: the S
    /// registers in `list`, as words from `addr` up, the first in cycle
    /// `cycle`. As words are moved, they leave `list`.
    Float {
        load: bool,
        list: u32,
        addr: u32,
        cycle: Cycles,
        then: Then,
    },
    /// The lazy save of the floating-point state: S0 to S15 and FPSCR, as
    /// words from `addr` up, of which `done` are stored. `user` if as
    /// unprivileged code (DDI 0403E.e B1.6.3, PreserveFPState()). With `all`,
    /// S16 to S31 follow after a reserved word, which only an ARMv8-M core with
    /// the Security Extension has.
    Preserve {
        addr: u32,
        done: u32,
        user: bool,
        all: bool,
    },
}

/// The registers that an [`Access::Bits`] still has to move.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Regs {
    /// Those of LDRD and STRD, in their order.
    Pair([usize; 2]),
    /// Those in a list, the lowest first.
    List(u32),
}

impl Regs {
    /// The one to move next.
    fn next(self) -> usize {
        match self {
            Regs::Pair([reg, _]) => reg,
            Regs::List(list) => list.trailing_zeros() as usize,
        }
    }

    /// Those after it, if there are any.
    fn rest(self) -> Option<Regs> {
        let list = match self {
            Regs::Pair([_, reg]) => 1 << reg,
            Regs::List(list) => list & (list - 1),
        };
        (list != 0).then_some(Regs::List(list))
    }

    fn count(self) -> u32 {
        match self {
            Regs::Pair(_) => 2,
            Regs::List(list) => list.count_ones(),
        }
    }
}

/// The word that holds the bit that the word at `alias` in a bit-band alias
/// stands for, and the bit's number in it (100166 0001-04 section 3.7).
fn bit_of(alias: u32) -> (u32, u32) {
    let byte = (alias & 0x01FF_FFFF) >> 5;
    ((alias & 0xF000_0000) + (byte & !3), 8 * (byte & 3) + (alias >> 2 & 7))
}

impl Access {
    /// A plain load, without writeback.
    pub(crate) fn load(reg: usize, addr: u32, size: Size, sign: Option<u32>) -> Access {
        Access::Load {
            reg,
            addr,
            size,
            sign,
            user: false,
            then: Then::Nothing,
            split: Split::default(),
        }
    }

    /// A plain store, without writeback.
    pub(crate) fn store(addr: u32, size: Size, value: u32) -> Access {
        Access::Store {
            addr,
            size,
            value,
            user: false,
            then: Then::Nothing,
            split: Split::default(),
        }
    }

    /// The addresses of the first and the last byte.
    pub(crate) fn range(&self) -> (u32, u32) {
        let (addr, bytes) = match *self {
            Access::Load { addr, size, .. }
            | Access::Store { addr, size, .. }
            | Access::Bit { addr, size, .. }
            | Access::Table { addr, size, .. } => (addr, size.bytes()),
            Access::Double { addr, .. } => (addr, 8),
            Access::Multiple { addr, list, .. } | Access::Float { addr, list, .. } => {
                (addr, 4 * list.count_ones())
            }
            Access::Bits { alias, regs, .. } => (alias, 4 * regs.count()),
            Access::Preserve { addr, all, .. } => (addr, 4 * if all { 34 } else { 17 }),
        };
        (addr, addr.wrapping_add(bytes - 1))
    }

    /// The addresses of the parts that the access is done in: the aligned parts
    /// of a single one, or the words.
    pub(crate) fn parts(self) -> impl Iterator<Item = u32> {
        let (first, last) = self.range();
        let single = self.single();
        let mut split = Some(Split::default());
        let mut at = Some(first);
        std::iter::from_fn(move || match single {
            Some((addr, size)) => {
                let now = split?;
                split = now.advance(addr, size, 0).err();
                Some(now.next(addr, size).0)
            }
            None => {
                let now = at?;
                at = Some(now.wrapping_add(4)).filter(|&next| next <= last);
                Some(now)
            }
        })
    }

    /// Whether the access is a load.
    pub(crate) fn is_load(&self) -> bool {
        match *self {
            Access::Load { .. } | Access::Table { .. } => true,
            Access::Bit { reg, .. } => reg.is_some(),
            Access::Double { load, .. }
            | Access::Multiple { load, .. }
            | Access::Bits { load, .. }
            | Access::Float { load, .. } => load,
            Access::Store { .. } | Access::Preserve { .. } => false,
        }
    }

    /// Whether a register of an instruction that loads several may have its
    /// value already.
    pub(crate) fn has_loaded(&self) -> bool {
        match *self {
            Access::Double { load, second, .. } => load && second,
            Access::Multiple { load, cycle, .. } => load && cycle > 1,
            _ => false,
        }
    }

    /// Whether the access is made as unprivileged code makes it, whatever runs.
    pub(crate) fn is_unprivileged(&self) -> bool {
        matches!(
            self,
            Access::Load { user: true, .. }
                | Access::Store { user: true, .. }
                | Access::Preserve { user: true, .. }
        )
    }

    /// The address and size of a single access, which may be unaligned.
    pub(crate) fn single(&self) -> Option<(u32, Size)> {
        match *self {
            Access::Load { addr, size, .. }
            | Access::Store { addr, size, .. }
            | Access::Bit { addr, size, .. }
            | Access::Table { addr, size, .. } => Some((addr, size)),
            _ => None,
        }
    }
}

/// How far a single access, done in aligned parts, has got: the bytes
/// moved, the parts moved, and the bytes read so far.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Split {
    done: u32,
    parts: Cycles,
    value: u32,
}

impl Split {
    /// The address and size of the next aligned part of an access of
    /// `size` at `addr`. An unaligned halfword is two bytes, a word at a
    /// halfword two halfwords, and a word at an odd address a byte, a
    /// halfword and a byte (100166 0001-04 section 3.3.3).
    pub(crate) fn next(&self, addr: u32, size: Size) -> (u32, Size) {
        let at = addr.wrapping_add(self.done);
        let left = size.bytes() - self.done;
        let part = if at.is_multiple_of(4) && left >= 4 {
            Size::Word
        } else if at.is_multiple_of(2) && left >= 2 {
            Size::Half
        } else {
            Size::Byte
        };
        (at, part)
    }

    /// Count the part just moved, with `value` read, or 0 for a write.
    /// Returns everything read once the last part is moved.
    pub(crate) fn advance(mut self, addr: u32, size: Size, value: u32) -> Result<u32, Split> {
        let (_, part) = self.next(addr, size);
        self.value |= value << (8 * self.done);
        self.done += part.bytes();
        self.parts += 1;
        if self.done == size.bytes() { Ok(self.value) } else { Err(self) }
    }

    /// The number of aligned parts an access of `size` at `addr` takes.
    pub(crate) fn count(addr: u32, size: Size) -> Cycles {
        let mut split = Split::default();
        loop {
            match split.advance(addr, size, 0) {
                Ok(_) => return split.parts + 1,
                Err(rest) => split = rest,
            }
        }
    }
}

/// What an access does once its words are moved.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Then {
    Nothing,
    /// Write the base register back.
    SetReg(usize, u32),
}

/// Start `access`, or its next word: the value read, 0 for a write, or
/// the bus's request.
pub(crate) fn attempt<C: Thumb2, B: Bus + ?Sized>(
    core: &mut C,
    bus: &mut B,
    access: &Access,
) -> Result<Answer<u32, B::Io>, C::Trap> {
    let written = |answer: Answer<(), B::Io>| match answer {
        Answer::Now(()) => Answer::Now(0),
        Answer::Io(io) => Answer::Io(io),
    };
    match *access {
        Access::Load { addr, size, user, split, .. } => {
            let (at, part) = split.next(addr, size);
            core.load(bus, at, part, 1 + split.parts, user)
        }
        Access::Store { addr, size, value, user, split, .. } => {
            let (at, part) = split.next(addr, size);
            let value = value >> (8 * split.done) & (u32::MAX >> (32 - 8 * part.bytes()));
            core.store(bus, at, part, value, 1 + split.parts, user).map(written)
        }
        Access::Double { load, regs, addr, second, .. } => {
            let (addr, cycle) = if second { (addr.wrapping_add(4), 2) } else { (addr, 1) };
            if load {
                core.load(bus, addr, Size::Word, cycle, false)
            } else {
                let value = core.reg(regs[usize::from(second)]);
                core.store(bus, addr, Size::Word, value, cycle, false).map(written)
            }
        }
        // Both in the store's one cycle: a write comes at the end of its cycle,
        // so nothing gets between the two.
        Access::Bit { addr, size, bit, set, read, .. } => match read {
            None => core.load(bus, addr, size, 1, false),
            Some(value) => {
                let value = value & !(1 << bit) | u32::from(set) << bit;
                core.store(bus, addr, size, value, 1, false).map(written)
            }
        },
        Access::Bits { load, regs, alias, cycle, read, .. } => {
            let (addr, bit) = bit_of(alias);
            match read {
                Some(value) if !load => {
                    let set = core.reg(regs.next()) & 1;
                    let value = value & !(1 << bit) | set << bit;
                    core.store(bus, addr, Size::Word, value, cycle, false).map(written)
                }
                _ => core.load(bus, addr, Size::Word, cycle, false),
            }
        }
        Access::Table { addr, size, split } => {
            let (at, part) = split.next(addr, size);
            core.load(bus, at, part, 1 + split.parts, false)
        }
        Access::Multiple { load: true, addr, cycle, .. }
        | Access::Float { load: true, addr, cycle, .. } => {
            core.load(bus, addr, Size::Word, cycle, false)
        }
        Access::Multiple { load: false, list, addr, cycle, .. } => {
            let value = core.reg(list.trailing_zeros() as usize);
            core.store(bus, addr, Size::Word, value, cycle, false).map(written)
        }
        Access::Float { load: false, list, addr, cycle, .. } => {
            let value = core.s()[list.trailing_zeros() as usize];
            core.store(bus, addr, Size::Word, value, cycle, false).map(written)
        }
        Access::Preserve { addr, done, user, .. } => {
            let value = match done as usize {
                n @ 0..16 => core.s()[n],
                16 => *core.fpscr(),
                n => core.s()[n - 2],
            };
            let addr = addr.wrapping_add(4 * done);
            core.preserve(bus, addr, value, 1 + done, user).map(written)
        }
    }
}

/// Finish what [`attempt`] started, with the value read, or 0 for
/// a write. Returns what is left of `access`, if anything.
pub(crate) fn completed<C: Thumb2>(core: &mut C, access: Access, value: u32) -> Option<Access> {
    match access {
        Access::Load { reg, addr, size, sign, user, then, split } => {
            let value = match split.advance(addr, size, value) {
                Ok(value) => value,
                Err(split) => {
                    return Some(Access::Load { reg, addr, size, sign, user, then, split });
                }
            };
            if reg == PC {
                finish(core, then, Some(value));
            } else {
                core.reg_set(reg, sign.map_or(value, |bits| sign_extend(value, bits)));
                finish(core, then, None);
            }
            None
        }
        Access::Store { addr, size, value: data, user, then, split } => {
            if let Err(split) = split.advance(addr, size, value) {
                return Some(Access::Store { addr, size, value: data, user, then, split });
            }
            finish(core, then, None);
            None
        }
        Access::Double { load, regs, addr, second, then } => {
            if load {
                core.reg_set(regs[usize::from(second)], value);
            }
            if second {
                finish(core, then, None);
                return None;
            }
            Some(Access::Double { load, regs, addr, second: true, then })
        }
        Access::Bit { .. } => completed_bit(core, access, value),
        Access::Bits { .. } => completed_bits(core, access, value),
        Access::Table { addr, size, split } => match split.advance(addr, size, value) {
            Ok(value) => {
                core.branch_to(core.pc().wrapping_add(2 * value));
                None
            }
            Err(split) => Some(Access::Table { addr, size, split }),
        },
        Access::Multiple { load, list, addr, cycle, then } => {
            let reg = list.trailing_zeros() as usize;
            let list = list & (list - 1);
            // The PC is the last register of a list.
            let new_pc = (load && reg == PC).then_some(value);
            if load && reg != PC {
                core.reg_set(reg, value);
            }
            if list == 0 {
                finish(core, then, new_pc);
                return None;
            }
            Some(Access::Multiple {
                load,
                list,
                addr: addr.wrapping_add(4),
                cycle: cycle + 1,
                then,
            })
        }
        Access::Float { load, list, addr, cycle, then } => {
            if load {
                core.s()[list.trailing_zeros() as usize] = value;
            }
            let list = list & (list - 1);
            if list == 0 {
                finish(core, then, None);
                return None;
            }
            Some(Access::Float { load, list, addr: addr.wrapping_add(4), cycle: cycle + 1, then })
        }
        Access::Preserve { .. } => completed_preserve(core, access),
    }
}

/// Finish a word of `access`, an [`Access::Preserve`], as [`completed`] does.
///
/// The registers keep their values, which the architecture leaves unknown.
fn completed_preserve<C: Thumb2>(core: &mut C, access: Access) -> Option<Access> {
    let Access::Preserve { addr, done, user, all } = access else {
        unreachable!("only a lazy save comes here")
    };
    let last = if all { 33 } else { 16 };
    if done == last {
        core.preserved();
        return None;
    }
    // S16 follows FPSCR after the reserved word.
    let done = if done == 16 { 18 } else { done + 1 };
    Some(Access::Preserve { addr, done, user, all })
}

/// Finish a word of `access`, an [`Access::Bits`], as [`completed`] does.
fn completed_bits<C: Thumb2>(core: &mut C, access: Access, value: u32) -> Option<Access> {
    let Access::Bits { load, regs, alias, cycle, read, then } = access else {
        unreachable!("only accesses to several bits come here")
    };
    if !load && read.is_none() {
        return Some(Access::Bits { load, regs, alias, cycle, read: Some(value), then });
    }
    if load {
        core.reg_set(regs.next(), value >> bit_of(alias).1 & 1);
    }
    let Some(regs) = regs.rest() else {
        finish(core, then, None);
        return None;
    };
    Some(Access::Bits {
        load,
        regs,
        alias: alias.wrapping_add(4),
        cycle: cycle + 1,
        read: None,
        then,
    })
}

/// [`completed`] for an [`Access::Bit`]: a store has its write left after the
/// read.
fn completed_bit<C: Thumb2>(core: &mut C, mut access: Access, value: u32) -> Option<Access> {
    let Access::Bit { reg, bit, lane, ref mut read, then, .. } = access else {
        unreachable!("only an access to a bit")
    };
    match reg {
        Some(reg) => core.reg_set(reg, lane.map_or(0, |lane| (value >> bit & 1) << lane)),
        None if read.is_none() => {
            *read = Some(value);
            return Some(access);
        }
        None => {}
    }
    finish(core, then, None);
    None
}

/// Do as much of `access` as the bus can at once. Returns what is left,
/// starting with a word the bus left to whoever runs the core.
pub(crate) fn proceed<C: Thumb2>(
    core: &mut C,
    bus: &mut (impl Bus + ?Sized),
    mut access: Access,
) -> Result<Option<Access>, C::Trap> {
    loop {
        match attempt(core, bus, &access)? {
            Answer::Now(value) => match completed(core, access, value) {
                Some(rest) => access = rest,
                None => return Ok(None),
            },
            Answer::Io(_) => return Ok(Some(access)),
        }
    }
}

/// What an access does once its words are moved, and the PC it loaded,
/// if it loaded one.
fn finish<C: Thumb2>(core: &mut C, then: Then, new_pc: Option<u32>) {
    match then {
        Then::Nothing => {}
        Then::SetReg(reg, value) => core.reg_set(reg, value),
    }
    if let Some(target) = new_pc {
        core.bx_write_pc(target);
    }
}

/// Do what is left of an instruction's memory access, waiting where the bus
/// leaves a word to whoever runs the core. Where it does not finish, `access`
/// starts with the word that failed.
pub(crate) async fn perform<C: Thumb2, Io>(
    cx: &Cx<C, Io>,
    access: &mut Access,
) -> Result<(), C::Trap> {
    loop {
        let value = match cx.with(|core, bus| attempt(core, bus, access))? {
            Answer::Now(value) => value,
            Answer::Io(io) => cx.ask(io).await?,
        };
        match cx.with(|core, _| completed(core, *access, value)) {
            Some(rest) => *access = rest,
            None => return Ok(()),
        }
    }
}
