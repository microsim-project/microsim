//! How neighbouring instructions change each other's cycles: loads that
//! pipeline, and addresses that wait for the register bank (100166 0001-04
//! section 3.3.3).
//!
//! "LDR [any] are pipelined when possible. This means that if the next
//! instruction is an LDR or STR, and the destination of the first LDR is not
//! used to compute the address for the next instruction, then one cycle is
//! removed from the cost of the next instruction." And "any load or store
//! that generates an address dependent on the result of a preceding data
//! processing operation stalls the pipeline for an additional cycle".
//
// TODO: measure on hardware:
// - The model takes "data processing" as any instruction other than a load or
//   store that writes a core register, MRS and the multiplies among them.
// - Whether the writeback of a load or store stalls the next address as data
//   processing does. The model treats it as a load's destination.
// - "LDR Rx,[PC,#imm] might add a cycle because of contention with the fetch
//   unit". The model adds none.
// - The floating-point loads and stores, which section 3.3.3 does not name. The
//   model neither pipelines nor stalls them.
// - An instruction that fails its condition. The model lets it end a pipelined
//   pair.
// - The cycle in which a pipelined or stalled access reaches the bus. The model
//   keeps it where it would be alone.

use super::{Cycles, PC, SP};

/// What an instruction leaves for the timing of the next one.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(in crate::v7m) enum Pipeline {
    /// Nothing the next instruction waits for or pipelines with: a branch,
    /// an exception, a store, or a load that "cannot be pipelined with
    /// preceding or following instructions".
    #[default]
    Empty,
    /// A load that the next load or store pipelines with, unless its
    /// address uses a register the load wrote.
    Load,
    /// An instruction other than a load or store, whose results the next
    /// address waits for.
    Wrote,
}

/// What a load or store needs of the pipeline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(in crate::v7m) struct Use {
    /// The registers its address is computed from.
    pub regs: u16,
    /// Whether it pipelines after a load: the single loads and stores,
    /// LDREX and STREX.
    pub pipelines: bool,
    /// Whether the next load or store pipelines after it: the single loads
    /// other than into the PC, LDREX and STREX, which "is treated more like
    /// an LDR".
    pub leaves: Pipeline,
}

/// What the load or store `op`, with its second halfword if it has one,
/// needs of the pipeline. `None` for any other instruction, and for the
/// memory hints.
pub(in crate::v7m) fn address_use(op: u16, op2: Option<u16>) -> Option<Use> {
    let reg = |n: u16| 1u16 << n;
    let single = |regs: u16, load: bool| Use {
        regs,
        pipelines: true,
        leaves: if load { Pipeline::Load } else { Pipeline::Empty },
    };
    let blocking = |regs: u16| Use { regs, pipelines: false, leaves: Pipeline::Empty };
    let Some(op2) = op2 else {
        let (n, m) = (op >> 3 & 7, op >> 6 & 7);
        return Some(match op >> 11 {
            // LDR (literal).
            0b01001 => single(reg(PC as u16), true),
            // Register offset: STR, STRH and STRB, then the loads.
            0b01010 | 0b01011 => single(reg(n) | reg(m), op >> 9 & 7 >= 3),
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
        let offset = op & 0x80 == 0 && n != 15 && op2 & 0x0FC0 == 0;
        let regs = reg(n) | if offset { reg(op2 & 0xF) } else { 0 };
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
    None
}

/// The cycles of a load or store that takes `cycles` alone, after an
/// instruction that left `before` and wrote the registers `written`.
pub(in crate::v7m) fn pipelined(
    before: Pipeline,
    written: u16,
    address: Use,
    cycles: Cycles,
) -> Cycles {
    let depends = address.regs & written != 0;
    match before {
        Pipeline::Load if address.pipelines && !depends => cycles.saturating_sub(1).max(1),
        Pipeline::Wrote if depends => cycles + 1,
        _ => cycles,
    }
}
