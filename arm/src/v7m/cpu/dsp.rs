//! The DSP extension of ARMv7E-M: parallel addition and subtraction,
//! saturating arithmetic, packing, the extends that add, SEL, USAD8, and
//! the multiplies of halfwords and the most significant words (DDI 0403E.e
//! A5.3.3, A5.3.11 and A5.3.12 to A5.3.17).
//!
//! Each takes one cycle (100166 0001-04 table 3-2). A core without the
//! extension, as [`Config::dsp`](crate::v7m::Config::dsp) says, treats
//! them as UNDEFINED.

use super::thumb2::{Q, shift_by_immediate_c, sp_or_pc};
use super::{Cpu, Exec, PC, SP, Trap};
use crate::alu::sign_extend;

/// The GE bits of APSR, which the parallel instructions set and SEL reads
/// (DDI 0403E.e A2.3.2).
pub(super) const GE: u32 = 0xF << 16;

/// What a parallel instruction makes of each lane's sum or difference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    /// Keep its low bits, and set GE.
    Plain,
    /// Saturate it to the width of the lane.
    Saturating,
    /// Halve it.
    Halving,
}

/// The signed halfword of `value`, its top one if `high`.
fn half(value: u32, high: bool) -> i64 {
    let bits = if high { value >> 16 } else { value };
    i64::from(bits as u16 as i16)
}

/// The two products of a dual multiply: of the bottom halfwords and of
/// the top ones, with the halfwords of `y` exchanged if `exchange`.
fn dual(x: u32, y: u32, exchange: bool) -> (i64, i64) {
    let y = if exchange { y.rotate_right(16) } else { y };
    (half(x, false) * half(y, false), half(x, true) * half(y, true))
}

/// The lanes of the parallel instruction with op1 `op`, of DDI 0403E.e
/// tables A5-25 and A5-26: their width, and for each from the lowest
/// whether it subtracts, and which lane of Rm it takes. ASX and SAX
/// exchange the halfwords of Rm.
fn lanes(op: u32) -> Option<(u32, &'static [(bool, u32)])> {
    let lanes: (u32, &[(bool, u32)]) = match op {
        // ADD8 and SUB8.
        0b000 => (8, &[(false, 0), (false, 1), (false, 2), (false, 3)]),
        0b100 => (8, &[(true, 0), (true, 1), (true, 2), (true, 3)]),
        // ADD16, ASX, SAX and SUB16.
        0b001 => (16, &[(false, 0), (false, 1)]),
        0b010 => (16, &[(true, 1), (false, 0)]),
        0b110 => (16, &[(false, 1), (true, 0)]),
        0b101 => (16, &[(true, 0), (true, 1)]),
        _ => return None,
    };
    Some(lanes)
}

impl Cpu {
    /// Whether the core has the DSP extension. If not, its instructions are
    /// UNDEFINED.
    pub(super) fn check_dsp(&self) -> Result<(), Trap> {
        if self.config.dsp { Ok(()) } else { Err(self.undefined()) }
    }

    /// Parallel addition and subtraction, signed and unsigned: SADD16 to
    /// UHSUB8 (DDI 0403E.e A5.3.13 table A5-25 and A5.3.14 table A5-26).
    /// `op` is op1 of the tables, and `b` bits [7:4] of the second
    /// halfword: U and op2.
    pub(super) fn parallel(&mut self, op: u32, b: u32, d: usize, n: usize, m: usize) -> Exec {
        self.check_dsp()?;
        let unsigned = b & 4 != 0;
        let kind = match b & 3 {
            0 => Kind::Plain,
            1 => Kind::Saturating,
            2 => Kind::Halving,
            _ => return Err(self.undefined()),
        };
        let Some((width, lanes)) = lanes(op) else {
            return Err(self.undefined());
        };
        if sp_or_pc(d) || sp_or_pc(n) || sp_or_pc(m) {
            return Err(self.unpredictable("a parallel addition or subtraction with SP or PC"));
        }
        let mask = (1u32 << width) - 1;
        let lane = |value: u32, i: u32| {
            let bits = value >> (width * i) & mask;
            if unsigned { i64::from(bits) } else { i64::from(sign_extend(bits, width) as i32) }
        };
        // Each lane of a halfword sets two GE bits, and of a byte one.
        let ge_bits = width / 8;
        let (mut result, mut ge) = (0, 0);
        for (i, &(subtract, from)) in (0..).zip(lanes) {
            let (x, y) = (lane(self.r[n], i), lane(self.r[m], from));
            let sum = if subtract { x - y } else { x + y };
            let value = match kind {
                Kind::Plain => sum,
                Kind::Saturating if unsigned => sum.clamp(0, i64::from(mask)),
                Kind::Saturating => sum.clamp(-(1 << (width - 1)), (1 << (width - 1)) - 1),
                Kind::Halving => sum >> 1,
            };
            result |= (value as u32 & mask) << (width * i);
            // An unsigned sum sets GE where it carries, and a difference
            // where it does not borrow.
            let ge_set = if unsigned && !subtract { sum > i64::from(mask) } else { sum >= 0 };
            if ge_set {
                ge |= ((1 << ge_bits) - 1) << (ge_bits * i);
            }
        }
        self.set_reg(d, result);
        if kind == Kind::Plain {
            self.apsr = self.apsr & !GE | ge << 16;
        }
        Ok(1)
    }

    /// QADD, QDADD, QSUB and QDSUB, `op` op2 of DDI 0403E.e A5.3.15 table
    /// A5-27. They take Rm plus or minus Rn, Rn doubled for QDADD and QDSUB,
    /// and set Q where either step saturates.
    pub(super) fn saturating(&mut self, op: u32, d: usize, n: usize, m: usize) -> Exec {
        self.check_dsp()?;
        if sp_or_pc(d) || sp_or_pc(n) || sp_or_pc(m) {
            return Err(self.unpredictable("a saturating addition or subtraction with SP or PC"));
        }
        let saturate = |cpu: &mut Cpu, value: i64| {
            let saturated = value.clamp(i32::MIN.into(), i32::MAX.into());
            if saturated != value {
                cpu.apsr |= Q;
            }
            saturated
        };
        let x = i64::from(self.r[m] as i32);
        let mut y = i64::from(self.r[n] as i32);
        if op & 1 != 0 {
            y = saturate(self, 2 * y);
        }
        let result = if op & 2 != 0 { x - y } else { x + y };
        let result = saturate(self, result) as u32;
        self.set_reg(d, result);
        Ok(1)
    }

    /// SEL: each byte from Rn where its GE bit is set, and from Rm where
    /// not (DDI 0403E.e A7.7.128).
    pub(super) fn select(&mut self, d: usize, n: usize, m: usize) -> Exec {
        self.check_dsp()?;
        if sp_or_pc(d) || sp_or_pc(n) || sp_or_pc(m) {
            return Err(self.unpredictable("SEL with SP or PC"));
        }
        let ge = self.apsr >> 16;
        let mask = (0..4).filter(|i| ge >> i & 1 != 0).fold(0, |mask, i| mask | 0xFF << (8 * i));
        self.set_reg(d, self.r[n] & mask | self.r[m] & !mask);
        Ok(1)
    }

    /// SXTAH, UXTAH, SXTAB16, UXTAB16, SXTAB and UXTAB, and with Rn 1111
    /// SXTB16 and UXTB16 (DDI 0403E.e A5.3.12 table A5-24). `a` is op1 of
    /// the table, and Rm is rotated right by `rotation` bytes.
    pub(super) fn extend_and_add(
        &mut self,
        a: u32,
        d: usize,
        n: usize,
        m: usize,
        rotation: u32,
    ) -> Exec {
        self.check_dsp()?;
        if sp_or_pc(d) || n == SP || sp_or_pc(m) {
            return Err(self.unpredictable("an extend with SP or PC"));
        }
        let value = self.r[m].rotate_right(8 * rotation);
        let base = if n == PC { 0 } else { self.r[n] };
        self.set_reg(
            d,
            match a {
                0b0000 => base.wrapping_add(sign_extend(value & 0xFFFF, 16)),
                0b0001 => base.wrapping_add(value & 0xFFFF),
                0b0100 => base.wrapping_add(sign_extend(value & 0xFF, 8)),
                0b0101 => base.wrapping_add(value & 0xFF),
                // Two bytes, each extended to a halfword and added to the
                // halfword of Rn.
                _ => {
                    let extend = |byte: u32| if a == 0b0010 { sign_extend(byte, 8) } else { byte };
                    let low = base.wrapping_add(extend(value & 0xFF)) & 0xFFFF;
                    let high = (base >> 16).wrapping_add(extend(value >> 16 & 0xFF)) & 0xFFFF;
                    high << 16 | low
                }
            },
        );
        Ok(1)
    }

    /// PKHBT and PKHTB (DDI 0403E.e A7.7.93): the bottom halfword of Rn
    /// and the top of Rm shifted left, or the top of Rn and the bottom of
    /// Rm shifted right arithmetically.
    pub(super) fn pack(&mut self, op1: u32, op2: u32) -> Exec {
        self.check_dsp()?;
        let (n, d, m) = ((op1 & 0xF) as usize, (op2 >> 8 & 0xF) as usize, (op2 & 0xF) as usize);
        // S and T.
        if op1 & (1 << 4) != 0 || op2 & (1 << 4) != 0 {
            return Err(self.undefined());
        }
        if sp_or_pc(d) || sp_or_pc(n) || sp_or_pc(m) {
            return Err(self.unpredictable("PKHBT or PKHTB with SP or PC"));
        }
        let top = op2 & (1 << 5) != 0;
        let imm5 = (op2 >> 12 & 7) << 2 | op2 >> 6 & 3;
        // LSL, or for PKHTB ASR, with ASR #0 meaning ASR #32.
        let (shifted, _) = shift_by_immediate_c(self.r[m], u32::from(top) << 1, imm5, false);
        self.set_reg(
            d,
            if top {
                self.r[n] & 0xFFFF_0000 | shifted & 0xFFFF
            } else {
                shifted & 0xFFFF_0000 | self.r[n] & 0xFFFF
            },
        );
        Ok(1)
    }

    /// SSAT16, or if `unsigned` USAT16 (DDI 0403E.e A7.7.153 and
    /// A7.7.214): saturate each signed halfword of Rn, to sat_imm+1 bits
    /// signed or sat_imm bits unsigned, and set Q where one saturates.
    pub(super) fn saturate16(&mut self, unsigned: bool, d: usize, n: usize, op2: u32) -> Exec {
        self.check_dsp()?;
        // Bits [5:4] are (0); the caller checks bit 5.
        if op2 & (1 << 4) != 0 {
            return Err(self.unpredictable("SSAT16 or USAT16 with a (0) bit set"));
        }
        let bits = op2 & 0xF;
        let (lowest, highest) =
            if unsigned { (0, (1i64 << bits) - 1) } else { (-(1i64 << bits), (1i64 << bits) - 1) };
        let mut result = 0;
        for i in 0..2 {
            let half = i64::from(sign_extend(self.r[n] >> (16 * i) & 0xFFFF, 16) as i32);
            let saturated = half.clamp(lowest, highest);
            if saturated != half {
                self.apsr |= Q;
            }
            result |= (saturated as u32 & 0xFFFF) << (16 * i);
        }
        self.set_reg(d, result);
        Ok(1)
    }

    /// USAD8, and with Ra other than 1111 USADA8 (DDI 0403E.e A7.7.211 and
    /// A7.7.212): the sum of the absolute differences of the bytes of Rn and
    /// Rm, plus Ra.
    pub(super) fn sum_of_differences(&mut self, d: usize, n: usize, m: usize, a: usize) -> Exec {
        self.check_dsp()?;
        if sp_or_pc(d) || sp_or_pc(n) || sp_or_pc(m) || a == SP {
            return Err(self.unpredictable("USAD8 or USADA8 with SP or PC"));
        }
        let byte = |value: u32, i: u32| value >> (8 * i) & 0xFF;
        let sum: u32 = (0..4).map(|i| byte(self.r[n], i).abs_diff(byte(self.r[m], i))).sum();
        self.set_reg(d, if a == PC { sum } else { self.r[a].wrapping_add(sum) });
        Ok(1)
    }

    /// The multiplies of DDI 0403E.e A5.3.16 table A5-28 with op1 001 to
    /// 110: SMLA<x><y> and SMUL<x><y>, SMLAD and SMUAD, SMLAW<y> and
    /// SMULW<y>, SMLSD and SMUSD, SMMLA and SMMUL, and SMMLS. With Ra 1111,
    /// they do not accumulate, apart from SMMLS, for which it is
    /// UNPREDICTABLE. Those that accumulate into 32 bits set Q where the
    /// result overflows (A7.7.136, A7.7.137, A7.7.141, A7.7.142 and A7.7.144 to
    /// A7.7.151).
    pub(super) fn dsp_multiply(
        &mut self,
        op: u32,
        op2: u32,
        d: usize,
        n: usize,
        m: usize,
        a: usize,
    ) -> Exec {
        self.check_dsp()?;
        // Bit 5 of the second halfword is 0 for all but SMLA<x><y>.
        if op != 0b001 && op2 & 2 != 0 {
            return Err(self.undefined());
        }
        if sp_or_pc(d) || sp_or_pc(n) || sp_or_pc(m) || a == SP || (op == 0b110 && a == PC) {
            return Err(self.unpredictable("a DSP multiply with SP or PC"));
        }
        let (x, y) = (self.r[n], self.r[m]);
        let accumulator = if a == PC { 0 } else { i64::from(self.r[a] as i32) };
        let (result, overflow) = match op {
            // SMLA<x><y>: N and M pick the halfwords.
            0b001 => {
                let result = half(x, op2 & 2 != 0) * half(y, op2 & 1 != 0) + accumulator;
                (result as u32, result != i64::from(result as i32))
            }
            // SMLAD and SMLSD, with M to exchange.
            0b010 | 0b100 => {
                let (low, high) = dual(x, y, op2 & 1 != 0);
                let products = if op == 0b010 { low + high } else { low - high };
                let result = products + accumulator;
                (result as u32, result != i64::from(result as i32))
            }
            // SMLAW<y>: bits [47:16] of a word by a halfword, plus Ra.
            0b011 => {
                let result = i64::from(x as i32) * half(y, op2 & 1 != 0) + (accumulator << 16);
                let word = (result >> 16) as u32;
                (word, result >> 16 != i64::from(word as i32))
            }
            // SMMLA and SMMLS, with R to round: the most significant word of
            // Ra:0 plus or minus the product.
            _ => {
                let product = i128::from(x as i32) * i128::from(y as i32);
                let accumulator = i128::from(accumulator) << 32;
                let mut result =
                    if op == 0b101 { accumulator + product } else { accumulator - product };
                if op2 & 1 != 0 {
                    result += 0x8000_0000;
                }
                ((result >> 32) as u32, false)
            }
        };
        self.set_reg(d, result);
        if overflow {
            self.apsr |= Q;
        }
        Ok(1)
    }

    /// The long multiplies of DDI 0403E.e A5.3.17 table A5-29 of the
    /// extension: SMLAL<x><y>, SMLALD, SMLSLD and UMAAL, `op` and `op2`
    /// their op1 and op2 (A7.7.139, A7.7.140, A7.7.143 and A7.7.202).
    pub(super) fn dsp_long_multiply(
        &mut self,
        op: u32,
        op2: u32,
        lo: usize,
        hi: usize,
        n: usize,
        m: usize,
    ) -> Exec {
        self.check_dsp()?;
        if sp_or_pc(lo) || sp_or_pc(hi) || sp_or_pc(n) || sp_or_pc(m) || lo == hi {
            return Err(self.unpredictable("a long DSP multiply with SP, PC, or RdLo as RdHi"));
        }
        let (x, y) = (self.r[n], self.r[m]);
        let accumulator = u64::from(self.r[hi]) << 32 | u64::from(self.r[lo]);
        let result = match (op, op2) {
            // SMLAL<x><y>.
            (0b100, 0b1000..=0b1011) => {
                let product = half(x, op2 & 2 != 0) * half(y, op2 & 1 != 0);
                accumulator.wrapping_add(product as u64)
            }
            // SMLALD and SMLSLD, with M to exchange.
            (0b100 | 0b101, _) => {
                let (low, high) = dual(x, y, op2 & 1 != 0);
                let products = if op == 0b100 { low + high } else { low - high };
                accumulator.wrapping_add(products as u64)
            }
            // UMAAL, which cannot overflow 64 bits.
            _ => u64::from(x) * u64::from(y) + u64::from(self.r[hi]) + u64::from(self.r[lo]),
        };
        self.set_reg(lo, result as u32);
        self.set_reg(hi, (result >> 32) as u32);
        Ok(1)
    }
}
