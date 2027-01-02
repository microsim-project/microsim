//! How neighbouring instructions change each other's cycles: loads that
//! pipeline, addresses that wait for the register bank, and stores that
//! hold up the next access (100166 0001-04 section 3.3.3).
//!
//! "LDR [any] are pipelined when possible. This means that if the next
//! instruction is an LDR or STR, and the destination of the first LDR is not
//! used to compute the address for the next instruction, then one cycle is
//! removed from the cost of the next instruction." And "any load or store
//! that generates an address dependent on the result of a preceding data
//! processing operation stalls the pipeline for an additional cycle".
//!
//! A revision Y STM32F303RET6 shows that the pair pipelines only where both
//! accesses use the same bus, of those that table 3-3 gives each region: the
//! DCode bus, the system bus and the PPB. A load from flash, literals
//! included, does not pipeline with one from SRAM. A store after a load
//! takes no cycle of its own. VLDR and VSTR of a single register pipeline as
//! LDR and STR do. And an access right after a store to another bus waits a
//! cycle.
//!
//! An STM32F411RET6 shows that a NOP or YIELD right after a single load or
//! store of 2 cycles or more takes no cycle, as it overlaps with the last of
//! those. After LDM, STM, LDRD, STRD and their kin it takes its own, and so
//! does a second NOP. It also shows that a store with a register offset, which
//! takes 2 cycles, does not hold up the next access.
//!
//! On that chip, and not on the STM32F303RET6, a load from the SRAM takes a
//! cycle more right after a store of 1 cycle to the SRAM, whatever their
//! addresses. After an unaligned one it does not pipeline. So the chip says
//! whether its memories do that: see [`Bus::store_delays_load`](crate::Bus::store_delays_load).
//
// TODO: measure on hardware:
// - The model takes "data processing" as any instruction other than a load or
//   store that writes a core register, MRS and the multiplies among them.
// - Whether the writeback of a load or store stalls the next address as data
//   processing does. The model treats it as a load's destination.
// - An instruction that fails its condition. The model lets it end a pipelined
//   pair.
// - Whether a store before LDM, STM, PUSH, POP, LDRD or STRD to another bus
//   holds them up. The model lets it not.
// - A store to a bit-band alias holds up the next access to the system bus
//   "while the bit-band operation is being carried out" (100166 0001-04 section
//   3.7.1). For how long is not given. The model lets it not. An STM32F411RET6
//   without wait states takes 3 cycles for a store to the alias alone, 6 for
//   two, 5 with a load from SRAM after it, also with one or two NOPs between, 4
//   with a store to SRAM, and 6 with a load from flash. Which cycle each access
//   waits in is not settled by that.
// - A NOP or YIELD in an IT block after a load. The model lets it take its
//   cycle.
// - LDREX, TBB and TBH right after a store to the SRAM of an STM32F411RET6, and
//   loads after STREX. The model has them as any load and store. And a store to
//   a bit-band alias before a load from the SRAM: see above.
// - A store with a register offset that pipelines with a load before it. The
//   model lets it leave what a store with an immediate offset does.
// - The cycle in which a pipelined or stalled access reaches the bus. The model
//   keeps it where it would be alone.

use super::{Cycles, PC, SP};

/// The bus an access goes out on, by its region (100166 0001-04 table 3-3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::v7m) enum Port {
    /// The DCode bus, of the Code region below 0x2000_0000.
    Code,
    /// The Private Peripheral Bus, from 0xE000_0000 to 0xE00F_FFFF.
    Ppb,
    /// The system bus, of the rest.
    System,
}

impl Port {
    /// The bus of an access at `addr`.
    pub(in crate::v7m) fn of(addr: u32) -> Port {
        match addr {
            0..=0x1FFF_FFFF => Port::Code,
            0xE000_0000..=0xE00F_FFFF => Port::Ppb,
            _ => Port::System,
        }
    }
}

/// What an instruction leaves for the timing of the next one.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(in crate::v7m) enum Pipeline {
    /// Nothing the next instruction waits for or pipelines with: a branch,
    /// an exception, or a load or store that "cannot be pipelined with
    /// preceding or following instructions".
    #[default]
    Empty,
    /// A load on a bus, that the next load or store on that bus pipelines
    /// with, unless its address uses a register the load wrote.
    Load(Port),
    /// A store on a bus, that holds up the next access to another.
    Store(Port),
    /// A store that took the cycle in which its data goes out, so that it
    /// holds up nothing.
    Stored,
    /// An instruction other than a load or store, whose results the next
    /// address waits for.
    Wrote,
}

/// What a single load or store leaves for the next instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::v7m) enum Leaves {
    /// Nothing: LDM, STM, LDRD, STRD and their kin, and the table branches.
    Nothing,
    /// A load the next access may pipeline with.
    Load,
    /// A store that may hold up the next access.
    Store,
    /// A store with a register offset, which holds up nothing.
    OffsetStore,
}

impl Leaves {
    /// What the access leaves, once it went out on `port`, if it did.
    pub(in crate::v7m) fn on(self, port: Option<Port>) -> Pipeline {
        match (self, port) {
            (Leaves::Load, Some(port)) => Pipeline::Load(port),
            (Leaves::Store, Some(port)) => Pipeline::Store(port),
            (Leaves::OffsetStore, Some(_)) => Pipeline::Stored,
            _ => Pipeline::Empty,
        }
    }
}

/// What a load or store needs of the pipeline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::v7m) struct Use {
    /// The registers its address is computed from.
    pub regs: u16,
    /// Whether it pipelines after a load: the single loads and stores,
    /// LDREX and STREX, and VLDR and VSTR of a single register.
    pub pipelines: bool,
    /// What the next access finds: the single loads other than into the
    /// PC, LDREX and STREX, which "is treated more like an LDR", and VLDR of
    /// a single register leave a load, the single stores a store.
    pub leaves: Leaves,
}

/// What the load or store `op`, with its second halfword if it has one,
/// needs of the pipeline. `None` for any other instruction, and for the
/// memory hints.
pub(in crate::v7m) fn address_use(op: u16, op2: Option<u16>) -> Option<Use> {
    let reg = |n: u16| 1u16 << n;
    let offset = |regs: u16, load: bool| Use {
        regs,
        pipelines: true,
        leaves: if load { Leaves::Load } else { Leaves::OffsetStore },
    };
    let single = |regs: u16, load: bool| Use {
        regs,
        pipelines: true,
        leaves: if load { Leaves::Load } else { Leaves::Store },
    };
    let blocking = |regs: u16| Use { regs, pipelines: false, leaves: Leaves::Nothing };
    let Some(op2) = op2 else {
        let (n, m) = (op >> 3 & 7, op >> 6 & 7);
        return Some(match op >> 11 {
            // LDR (literal).
            0b01001 => single(reg(PC as u16), true),
            // Register offset: STR, STRH and STRB, then the loads.
            0b01010 | 0b01011 => offset(reg(n) | reg(m), op >> 9 & 7 >= 3),
            // Immediate offset: word, byte and halfword.
            0b01100..=0b10001 => single(reg(n), op & 0x0800 != 0),
            // SP-relative.
            0b10010 | 0b10011 => single(reg(SP as u16), op & 0x0800 != 0),
            // PUSH and POP.
            0b10110 | 0b10111 if op & 0x0600 == 0x0400 => blocking(reg(SP as u16)),
            // STM and LDM.
            0b11000 | 0b11001 => blocking(reg(op >> 8 & 7)),
            _ => return None,
        });
    };
    let n = op & 0xF;
    let t = op2 >> 12;
    // Single loads and stores (DDI 0403E.e A5.3.7 to A5.3.10).
    if op & 0xFE00 == 0xF800 {
        let load = op & 0x10 != 0;
        let word = op >> 5 & 3 == 2;
        if load && t == 15 && !word {
            return None;
        }
        if op & 0x80 == 0 && n != 15 && op2 & 0x0FC0 == 0 {
            let regs = reg(n) | reg(op2 & 0xF);
            return Some(if load && t == 15 { blocking(regs) } else { offset(regs, load) });
        }
        let regs = reg(n);
        // LDR PC "is always a blocking operation".
        return Some(if load && t == 15 { blocking(regs) } else { single(regs, load) });
    }
    // LDREX and STREX, the table branches, LDRD and STRD (A5.3.6).
    if op & 0xFE40 == 0xE840 {
        return Some(match op & 0xFFE0 {
            // TBB and TBH.
            0xE8C0 if op2 >> 4 & 0xE == 0 => blocking(reg(n) | reg(op2 & 0xF)),
            // The exclusives: word, then byte and halfword.
            0xE840 | 0xE8C0 => single(reg(n), true),
            _ => blocking(reg(n)),
        });
    }
    // LDM and STM (A5.3.5).
    if op & 0xFE40 == 0xE800 {
        return Some(blocking(reg(n)));
    }
    // VLDR and VSTR of a single register (A6.5 table A6-7). Those of a
    // doubleword neither pipeline after a load nor leave one.
    if op & 0xFF20 == 0xED00 && op2 & 0x0F00 == 0x0A00 {
        return Some(single(reg(n), op & 0x10 != 0));
    }
    None
}

/// Whether `op`, with its second halfword if it has one, is NOP or the 16-bit
/// YIELD.
pub(in crate::v7m) fn is_nop(op: u16, op2: Option<u16>) -> bool {
    matches!((op, op2), (0xBF00 | 0xBF10, None) | (0xF3AF, Some(0x8000)))
}

/// Whether `op`, with its second halfword if it has one, is B or BL with an
/// immediate offset and no condition.
pub(in crate::v7m) fn is_immediate_branch(op: u16, op2: Option<u16>) -> bool {
    match op2 {
        Some(op2) => op >> 11 == 0b11110 && op2 & 0x9000 == 0x9000,
        None => op >> 11 == 0b11100,
    }
}

/// Where `op` at `at`, with its second halfword if it has one, branches to if
/// its condition passes. `None` if it is not B<cond>, CBZ or CBNZ.
pub(in crate::v7m) fn conditional_target(at: u32, op: u16, op2: Option<u16>) -> Option<u32> {
    let op = u32::from(op);
    let offset = match op2.map(u32::from) {
        None if op >> 12 == 0b1101 && op >> 9 & 7 != 0b111 => i32::from(op as i8) * 2,
        // CBZ and CBNZ: i:imm5:'0' (DDI 0403E.e A7.7.21).
        None if op & 0xF500 == 0xB100 => ((op >> 9 & 1) << 6 | (op >> 3 & 0x1F) << 1) as i32,
        // S:J2:J1:imm6:imm11:'0' (A7.7.12, encoding T3).
        Some(op2) if op >> 11 == 0b11110 && op2 & 0xD000 == 0x8000 && op >> 7 & 7 != 0b111 => {
            let (sign, j2, j1) = (op >> 10 & 1, op2 >> 11 & 1, op2 >> 13 & 1);
            let bits = sign << 20 | j2 << 19 | j1 << 18 | (op & 0x3F) << 12 | (op2 & 0x7FF) << 1;
            (bits << 11) as i32 >> 11
        }
        _ => return None,
    };
    Some(at.wrapping_add(4).wrapping_add_signed(offset))
}

/// The cycles of a load or store that takes `cycles` alone and went out on
/// `port`, if it did, after an instruction that left `before` and wrote the
/// registers `written`.
pub(in crate::v7m) fn pipelined(
    before: Pipeline,
    written: u16,
    address: Use,
    port: Option<Port>,
    cycles: Cycles,
) -> Cycles {
    let depends = address.regs & written != 0;
    match before {
        Pipeline::Load(from) if address.pipelines && !depends && port == Some(from) => {
            cycles.saturating_sub(1)
        }
        Pipeline::Store(to) if port.is_some_and(|port| port != to) => cycles + 1,
        Pipeline::Wrote if depends => cycles + 1,
        _ => cycles,
    }
}
