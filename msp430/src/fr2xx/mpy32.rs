//! The 32-bit hardware multiplier, MPY32. SLAU445I chapter 16.
//!
//! # Operands
//!
//! The register that OP1's low word is written to selects the operation,
//! MPY, MPYS, MAC or MACS, and a 16-bit OP1. A write to the high word of the
//! same operation's 32-bit register then makes OP1 32 bits wide, section
//! 16.2.1. A write to OP2 starts the operation with a 16-bit OP2. A write to
//! OP2L starts one with a 32-bit OP2, which completes as OP2H is written. A
//! write to OP2H without an OP2L before it "is ignored". A byte written to an
//! operand's low word is an 8-bit operand, and one to a high word the upper
//! byte of a 24-bit one, extended with its sign for MPYS and MACS. A byte
//! written to the upper byte of an operand register alone is undefined, as
//! is a high word for another operation than its low word's.
//!
//! # Results
//!
//! An operation of 16-bit operands or narrower has a 32-bit result, in RES0
//! and RES1, and any wider one a 64-bit result, in RES0 to RES3, section
//! 16.2.2. SUMEXT and MPYC are as table 16-4 gives them. For a 32-bit result
//! the documents disagree on RES2 and RES3: "The multiplication result is
//! always 64 bits wide", section 16.2.2, but figure 16-5 clears and fills only
//! RES0 and RES1. So a read of RES2 or RES3 after such an operation faults.
//!
//! MPYFRAC shifts the result left by one bit as it is read, and SUMEXT then
//! holds MPYC and the result's most significant bit, extended with the sign,
//! section 16.2.4.1. MPYSAT gives the most positive or most negative result as
//! it is read, as figure 16-4 decides, and MAC and MACS start from that
//! result, section 16.2.4.2. Mixing an operation of a 32-bit result with one
//! of a 64-bit result in MAC or MACS with MPYSAT set "leads to unpredictable
//! results", which faults.
//!
//! # Timing
//!
//! Each word of the result and MPYC are ready a number of cycles of MCLK
//! after OP2, OP2L or OP2H is written, tables 16-1, 16-5 and 16-6. Changing
//! an operand before then "renders any results invalid that are not ready",
//! and a read of one of those faults. Writing the result registers or
//! MPY32CTL0 before then is undefined, as the result registers "must not be
//! modified". MPYDLYWRTEN, which delays the core's writes until the result is
//! ready, is not modelled: a write that it would delay faults.
//!
//! A read of the result faults as early only between OP2L and OP2H, where
//! RES1 to RES3 wait for OP2H. The documents give an instruction's cycles but
//! not the cycle of its read, which the core takes at the first, so the model
//! cannot tell an early read in the next instruction, such as an indirect one
//! without the NOP of section 16.2.6, from one in time, such as an absolute
//! one. It gives the result to any read after the instruction that wrote the
//! operand.
//!
//! # Resets
//!
//! Table 16-7 gives every register as undefined after a reset, MPY32CTL0's
//! lower byte included, while table 16-9 gives each of MPY32CTL0's fields as
//! 0 after a reset. The model takes the fields' table: MPY32CTL0 reads as 0
//! after a reset, and every other register faults when read before it is
//! written or computed.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::{read_lane, write_lane};

/// The offsets of the registers. SLAU445I table 16-7.
mod offset {
    pub const MPY: u32 = 0x00;
    pub const MACS: u32 = 0x06;
    pub const OP2: u32 = 0x08;
    pub const RESLO: u32 = 0x0A;
    pub const RESHI: u32 = 0x0C;
    pub const SUMEXT: u32 = 0x0E;
    pub const MPY32L: u32 = 0x10;
    pub const MACS32H: u32 = 0x1E;
    pub const OP2L: u32 = 0x20;
    pub const OP2H: u32 = 0x22;
    pub const RES0: u32 = 0x24;
    pub const RES3: u32 = 0x2A;
    pub const MPY32CTL0: u32 = 0x2C;
}

/// The bits of MPY32CTL0. SLAU445I table 16-9.
pub mod mpy32ctl0 {
    pub const MPYDLY32: u16 = 0x0200;
    pub const MPYDLYWRTEN: u16 = 0x0100;
    pub const MPYOP2_32: u16 = 0x0080;
    pub const MPYOP1_32: u16 = 0x0040;
    pub const MPYM: u16 = 0x0030;
    pub const MPYSAT: u16 = 0x0008;
    pub const MPYFRAC: u16 = 0x0004;
    pub const MPYC: u16 = 0x0001;
    /// The bits that are not reserved.
    pub const BITS: u16 =
        MPYDLY32 | MPYDLYWRTEN | MPYOP2_32 | MPYOP1_32 | MPYM | MPYSAT | MPYFRAC | MPYC;
}

/// MPYM's operations. SLAU445I table 16-9.
const MPYS: u16 = 1;
const MAC: u16 = 2;

/// Why a word holds nothing known, as a read of it faults.
const UNWRITTEN: &str =
    "a read of an MPY32 register that nothing has written or computed since a reset";
const NARROW: &str = "a read of RES2 or RES3 after an operation of a 32-bit result, which SLAU445I \
                      section 16.2.2 and figure 16-5 disagree on";
const INVALID: &str =
    "a read of an MPY32 result that a change of an operand during its calculation made invalid";
const EARLY: &str = "a read of an MPY32 result between OP2L and OP2H, before it is ready, \
                     SLAU445I table 16-1";

/// A word of the multiplier: its value, or why it has none.
type Word = Result<u16, &'static str>;

/// The cycles after OP2 or OP2L is written, and after OP2H is, at which
/// RES0 to RES3 and MPYC are ready, for MPYSAT and for operands 32 bits wide.
/// SLAU445I tables 16-1, 16-5 and 16-6, which give RES0 after OP2H as N/A,
/// as it depends on OP2L alone, and RES2 and RES3 of a saturated 16x16
/// operation as N/A, as saturation leaves them.
fn latencies(sat: bool, op1_32: bool, op2_32: bool) -> ([u64; 5], [u64; 5]) {
    match (sat, op1_32, op2_32) {
        (_, false, false) => ([3, 3, 4, 4, 3], [0; 5]),
        (false, true, false) => ([3, 5, 6, 7, 7], [0; 5]),
        (false, false, true) => ([3, 5, 6, 7, 7], [0, 3, 4, 4, 4]),
        (false, true, true) => ([3, 8, 10, 11, 11], [0, 3, 5, 6, 6]),
        (true, true, false) => ([7; 5], [0; 5]),
        (true, false, true) => ([7; 5], [4; 5]),
        (true, true, true) => ([11; 5], [6; 5]),
    }
}

/// The result and MPYC before an operation.
#[derive(Clone, Copy, Debug)]
struct Base {
    res: [Word; 4],
    carry: Result<bool, &'static str>,
}

/// The multiplier.
#[derive(Clone, Debug)]
pub struct Mpy32 {
    base: u32,
    /// OP1's low and high words.
    op1: [Word; 2],
    /// OP2's low and high words.
    op2: [Word; 2],
    /// RES0 to RES3, as the operation left them, before MPYFRAC and MPYSAT.
    res: [Word; 4],
    /// SUMEXT, without MPYFRAC.
    sumext: Word,
    /// MPY32CTL0 but MPYC.
    ctl: u16,
    /// MPYC.
    carry: Result<bool, &'static str>,
    /// The cycles from which RES0 to RES3 and MPYC are ready.
    ready: [u64; 5],
    /// An operation that OP2L started, which waits for OP2H: the result
    /// before it, and the cycle of OP2L.
    started: Option<(Base, u64)>,
    /// The last operation accumulated, and had a 64-bit result.
    last: Option<(bool, bool)>,
}

impl Mpy32 {
    pub fn new(base: u32) -> Mpy32 {
        Mpy32 {
            base,
            op1: [Err(UNWRITTEN); 2],
            op2: [Err(UNWRITTEN); 2],
            res: [Err(UNWRITTEN); 4],
            sumext: Err(UNWRITTEN),
            ctl: 0,
            carry: Ok(false),
            ready: [0; 5],
            started: None,
            last: None,
        }
    }

    fn mode(&self) -> u16 {
        (self.ctl & mpy32ctl0::MPYM) >> 4
    }

    fn signed(&self) -> bool {
        self.mode() & MPYS != 0
    }

    fn has(&self, bits: u16) -> bool {
        self.ctl & bits != 0
    }

    /// Whether the operands are 16 bits wide or less, for a 32-bit result.
    fn narrow(&self) -> bool {
        !self.has(mpy32ctl0::MPYOP1_32 | mpy32ctl0::MPYOP2_32)
    }

    /// Whether the operation is still calculating at `cycle`.
    fn busy(&self, cycle: u64) -> bool {
        self.started.is_some() || self.ready.iter().any(|&ready| ready > cycle)
    }

    /// Fault for a write at `cycle` that MPYDLYWRTEN would delay.
    fn check_delay(&self, cycle: u64) -> Result<(), PeripheralFault> {
        let until = match self.has(mpy32ctl0::MPYDLY32) {
            true => self.ready[1],
            false => self.ready[3],
        };
        if self.has(mpy32ctl0::MPYDLYWRTEN) && until > cycle {
            return Err(PeripheralFault::Unmodelled {
                what: "a write to the MPY32 that MPYDLYWRTEN delays until the result is ready",
            });
        }
        Ok(())
    }

    /// A change of an operand at `cycle`: the words of the result that are
    /// not ready become invalid. SLAU445I section 16.2.1.
    fn invalidate(&mut self, cycle: u64) {
        for (word, &ready) in self.res.iter_mut().zip(&self.ready) {
            if ready > cycle {
                *word = Err(INVALID);
            }
        }
        if self.ready[4] > cycle {
            self.sumext = Err(INVALID);
        }
        self.ready = [0; 5];
        self.started = None;
    }

    fn base(&self) -> Base {
        Base { res: self.res, carry: self.carry }
    }

    /// Calculate the operation from the result `base`: RES0 to RES3, SUMEXT
    /// and MPYC. SLAU445I figure 16-5 and table 16-4.
    fn calculate(&mut self, base: Base) -> Result<(), PeripheralFault> {
        let mac = self.mode() & MAC != 0;
        let wide = !self.narrow();
        let sat = self.has(mpy32ctl0::MPYSAT);
        if sat && mac && self.last.is_some_and(|(was_mac, was_wide)| was_mac && was_wide != wide) {
            return Err(PeripheralFault::Undefined {
                what: "MAC or MACS with MPYSAT set that mixes a 32-bit and a 64-bit result, which \
                       SLAU445I section 16.2.4.2 says leads to unpredictable results",
            });
        }
        self.last = Some((mac, wide));
        let bits = if wide { 64 } else { 32 };
        match self.product(base, bits, mac, sat) {
            Ok((value, carry, sumext)) => {
                for (n, word) in self.res.iter_mut().enumerate() {
                    *word = match n < bits as usize / 16 {
                        true => Ok((value >> (16 * n)) as u16),
                        false => Err(NARROW),
                    };
                }
                self.carry = Ok(carry);
                self.sumext = Ok(sumext);
            }
            Err(why) => {
                self.res = [Err(why); 4];
                self.carry = Err(why);
                self.sumext = Err(why);
            }
        }
        Ok(())
    }

    /// The result of `bits` bits, MPYC and SUMEXT of the operation from
    /// `base`, accumulating if `mac` and from the saturated result if `sat`.
    fn product(
        &self,
        base: Base,
        bits: u32,
        mac: bool,
        sat: bool,
    ) -> Result<(u128, bool, u16), &'static str> {
        let signed = self.signed();
        let op1 = operand(self.op1, self.has(mpy32ctl0::MPYOP1_32), signed)?;
        let op2 = operand(self.op2, self.has(mpy32ctl0::MPYOP2_32), signed)?;
        let mask = (1u128 << bits) - 1;
        let product = (op1 * op2) as u128 & mask;
        let sign = |value: u128| value >> (bits - 1) & 1 == 1;
        if !mac {
            let negative = signed && sign(product);
            return Ok((product, negative, if negative { 0xFFFF } else { 0 }));
        }
        let mut acc = joined(&base.res[..bits as usize / 16])?;
        if sat && let Some(overflow) = saturates(acc, bits, base.carry?, false) {
            acc = saturated(overflow, bits);
        }
        let sum = acc + product;
        let (value, carry) = (sum & mask, sum >> bits & 1 == 1);
        let sumext = match signed {
            true if sign(value) => 0xFFFF,
            true => 0,
            false => u16::from(carry),
        };
        Ok((value, carry, sumext))
    }

    /// Whether RES0 to RES3 or MPYC, by `n`, waits for OP2H.
    fn waits(&self, n: usize) -> bool {
        self.ready[n] == u64::MAX
    }

    /// RES0 to RES3, by `n`, as a read gives it, with MPYSAT and MPYFRAC.
    /// SLAU445I sections 16.2.4.1 and 16.2.4.2.
    fn result(&self, n: usize) -> Result<u16, &'static str> {
        if self.waits(n) {
            return Err(EARLY);
        }
        let bits = if self.narrow() { 32 } else { 64 };
        let frac = self.has(mpy32ctl0::MPYFRAC);
        if self.has(mpy32ctl0::MPYSAT) && n < bits as usize / 16 {
            let value = joined(&self.res[..bits as usize / 16])?;
            if let Some(overflow) = saturates(value, bits, self.carry?, frac) {
                return Ok((saturated(overflow, bits) >> (16 * n)) as u16);
            }
        }
        match (frac, n) {
            (false, _) => self.res[n],
            (true, 0) => Ok(self.res[0]? << 1),
            (true, _) => Ok(self.res[n]? << 1 | self.res[n - 1]? >> 15),
        }
    }

    /// SUMEXT as a read gives it: with MPYFRAC, MPYC and the unshifted
    /// result's most significant bit, extended with the sign. SLAU445I
    /// section 16.2.4.1 and figure 16-5.
    fn sumext(&self) -> Result<u16, &'static str> {
        if self.waits(4) {
            return Err(EARLY);
        }
        if !self.has(mpy32ctl0::MPYFRAC) {
            return self.sumext;
        }
        let top = if self.narrow() { 1 } else { 3 };
        let msb = self.res[top]? >> 15 == 1;
        Ok(match (self.carry?, msb) {
            (false, false) => 0x0000,
            (false, true) => 0x0001,
            (true, false) => 0xFFFE,
            (true, true) => 0xFFFF,
        })
    }

    /// MPY32CTL0 as a read gives it.
    fn ctl0(&self) -> Result<u16, &'static str> {
        if self.waits(4) {
            return Err(EARLY);
        }
        Ok(self.ctl | u16::from(self.carry?))
    }

    /// The value of an operand's byte or word as written, extended to a
    /// word: with its sign for MPYS and MACS.
    fn extend(&self, size: Size, value: u32) -> u16 {
        match (size, self.signed()) {
            (Size::Byte, true) => value as u8 as i8 as i16 as u16,
            (Size::Byte, false) => u16::from(value as u8),
            _ => value as u16,
        }
    }
}

/// The operation that an OP1 register at `offset` selects, and whether it
/// holds the operand's high word.
fn op1_register(offset: u32) -> (u16, bool) {
    match offset {
        offset::MPY..=offset::MACS => (offset as u16 / 2, false),
        _ => {
            let index = (offset - offset::MPY32L) / 2;
            ((index / 2) as u16, index % 2 == 1)
        }
    }
}

/// OP1 or OP2 as a signed or unsigned number of `wide` bits, or why it has
/// none.
fn operand(words: [Word; 2], wide: bool, signed: bool) -> Result<i128, &'static str> {
    let low = words[0]?;
    if !wide {
        return Ok(if signed { i128::from(low as i16) } else { i128::from(low) });
    }
    let value = u32::from(words[1]?) << 16 | u32::from(low);
    Ok(if signed { i128::from(value as i32) } else { i128::from(value) })
}

/// The result's words as a number, or why it has none.
fn joined(words: &[Word]) -> Result<u128, &'static str> {
    let mut value = 0;
    for (n, word) in words.iter().enumerate() {
        value |= u128::from((*word)?) << (16 * n);
    }
    Ok(value)
}

/// Whether a result of `bits` bits, with MPYC `carry`, overflows (`Some
/// (true)`) or underflows (`Some(false)`) as figure 16-4 decides, in
/// fractional mode if `frac`.
fn saturates(value: u128, bits: u32, carry: bool, frac: bool) -> Option<bool> {
    let msb = value >> (bits - 1) & 1 == 1;
    let next = value >> (bits - 2) & 1 == 1;
    match (carry, msb) {
        (false, true) => Some(true),
        (true, false) => Some(false),
        _ if frac && !msb && next => Some(true),
        _ if frac && msb && !next => Some(false),
        _ => None,
    }
}

/// The most positive or most negative result of `bits` bits.
fn saturated(overflow: bool, bits: u32) -> u128 {
    let max = (1u128 << (bits - 1)) - 1;
    if overflow { max } else { max + 1 }
}

/// Fault for a byte written to the upper byte of an operand register, at
/// `offset`.
fn upper_byte(offset: u32, size: Size) -> Result<(), PeripheralFault> {
    match size == Size::Byte && offset & 1 == 1 {
        true => Err(PeripheralFault::Undefined {
            what: "a byte written to the upper byte of an MPY32 operand register alone, which \
                   SLAU445I section 16.2.1 does not describe",
        }),
        false => Ok(()),
    }
}

/// The fault for a read of a word without a value.
fn undefined(what: &'static str) -> PeripheralFault {
    PeripheralFault::Undefined { what }
}

impl Mpy32 {
    /// A write to an OP1 register at `offset`. SLAU445I section 16.2.1.
    fn write_op1(&mut self, offset: u32, size: Size, value: u32, cycle: u64) -> FaultOr {
        upper_byte(offset, size)?;
        let (mode, high) = op1_register(offset & !1);
        if self.busy(cycle) {
            self.invalidate(cycle);
        }
        if high {
            if mode != self.mode() {
                return Err(PeripheralFault::Undefined {
                    what: "a high word of OP1 written for another operation than its low word, \
                           which SLAU445I section 16.2.1 does not describe",
                });
            }
            self.ctl |= mpy32ctl0::MPYOP1_32;
            self.op1[1] = Ok(self.extend(size, value));
        } else {
            self.ctl = self.ctl & !(mpy32ctl0::MPYM | mpy32ctl0::MPYOP1_32) | mode << 4;
            self.op1[0] = Ok(self.extend(size, value));
        }
        Ok(())
    }

    /// A write to OP2, OP2L or OP2H at `offset`, which starts or completes
    /// an operation. SLAU445I section 16.2.1.
    fn write_op2(&mut self, offset: u32, size: Size, value: u32, cycle: u64) -> FaultOr {
        upper_byte(offset, size)?;
        let value = self.extend(size, value);
        let sat = self.has(mpy32ctl0::MPYSAT);
        if offset & !1 == offset::OP2H {
            let Some((base, started)) = self.started.take() else { return Ok(()) };
            self.op2[1] = Ok(value);
            self.calculate(base)?;
            let (low, high) = latencies(sat, self.has(mpy32ctl0::MPYOP1_32), true);
            for (n, ready) in self.ready.iter_mut().enumerate() {
                *ready = (started + low[n]).max(cycle + high[n]);
            }
            return Ok(());
        }
        if self.busy(cycle) {
            self.invalidate(cycle);
        }
        let base = self.base();
        self.op2[0] = Ok(value);
        let wide = offset & !1 == offset::OP2L;
        self.ctl = self.ctl & !mpy32ctl0::MPYOP2_32 | if wide { mpy32ctl0::MPYOP2_32 } else { 0 };
        let (low, _) = latencies(sat, self.has(mpy32ctl0::MPYOP1_32), wide);
        if !wide {
            self.calculate(base)?;
            self.ready = low.map(|latency| cycle + latency);
            return Ok(());
        }
        // RES0 depends on OP2L alone, so the result with OP2H as 0 gives it
        // until OP2H completes the operation.
        let high = std::mem::replace(&mut self.op2[1], Ok(0));
        let last = self.last;
        self.calculate(base)?;
        self.last = last;
        self.op2[1] = high;
        self.ready = [u64::MAX; 5];
        if !sat {
            self.ready[0] = cycle + low[0];
        }
        self.started = Some((base, cycle));
        Ok(())
    }

    /// A write to a result register, RES0 to RES3 by `n`.
    fn write_result(&mut self, n: usize, offset: u32, size: Size, value: u32) {
        self.res[n] = match (self.res[n], size) {
            (Ok(old), _) => Ok(write_lane(old, offset, size, value)),
            (Err(why), Size::Byte) => Err(why),
            (Err(_), _) => Ok(value as u16),
        };
    }

    /// A write to MPY32CTL0. SLAU445I table 16-9.
    fn write_ctl0(&mut self, offset: u32, size: Size, value: u32) {
        let old = self.ctl | u16::from(self.carry.unwrap_or(false));
        let new = write_lane(old, offset, size, value) & mpy32ctl0::BITS;
        self.ctl = new & !mpy32ctl0::MPYC;
        if size != Size::Byte || offset & 1 == 0 {
            self.carry = Ok(new & mpy32ctl0::MPYC != 0);
        }
    }
}

/// What a write gives: nothing, or a fault.
type FaultOr = Result<(), PeripheralFault>;

impl MemoryMapped for Mpy32 {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = addr - self.base;
        let value = match offset & !1 {
            offset::MPY..=offset::MACS | offset::MPY32L..=offset::MACS32H => {
                self.op1[usize::from(op1_register(offset & !1).1)]
            }
            offset::OP2 | offset::OP2L => self.op2[0],
            offset::OP2H => self.op2[1],
            offset::RESLO | offset::RESHI => {
                self.result(((offset & !1) - offset::RESLO) as usize / 2)
            }
            offset::SUMEXT => self.sumext(),
            offset::RES0..=offset::RES3 => self.result(((offset & !1) - offset::RES0) as usize / 2),
            offset::MPY32CTL0 => self.ctl0(),
            _ => return Err(PeripheralFault::NoModel { register: None, offset }),
        };
        Ok(read_lane(value.map_err(undefined)?, offset, size))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> FaultOr {
        let offset = addr - self.base;
        let register = offset & !1;
        if register > offset::MPY32CTL0 {
            return Err(PeripheralFault::NoModel { register: None, offset });
        }
        // OP2H completes the operation that the delay waits for.
        if register != offset::OP2H || self.started.is_none() {
            self.check_delay(cx.cycle)?;
        }
        let result = match register {
            offset::RESLO | offset::RESHI => Some(((register - offset::RESLO) / 2) as usize),
            offset::RES0..=offset::RES3 => Some(((register - offset::RES0) / 2) as usize),
            _ => None,
        };
        if (result.is_some() || register == offset::MPY32CTL0) && self.busy(cx.cycle) {
            return Err(PeripheralFault::Undefined {
                what: "a write to an MPY32 result register or MPY32CTL0 before the operation \
                       completes, which SLAU445I section 16.2.2 says must not be done",
            });
        }
        match register {
            offset::OP2 | offset::OP2L | offset::OP2H => {
                self.write_op2(offset, size, value, cx.cycle)
            }
            offset::SUMEXT => Err(PeripheralFault::Undefined {
                what: "a write to SUMEXT, which SLAU445I table 16-7 gives as read only",
            }),
            offset::MPY32CTL0 => {
                self.write_ctl0(offset, size, value);
                Ok(())
            }
            _ => match result {
                Some(n) => {
                    self.write_result(n, offset, size, value);
                    Ok(())
                }
                None => self.write_op1(offset, size, value, cx.cycle),
            },
        }
    }
}

impl Peripheral for Mpy32 {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// Every register is undefined after a reset, MPY32CTL0's fields 0.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        *self = Mpy32::new(self.base);
        Ok(())
    }
}
