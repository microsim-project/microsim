//! The double-precision coprocessor of the RP2350, the DCP: section 3.6.2 of
//! its datasheet.
//!
//! It adds, normalises, rounds and packs, and the Cortex-M33 multiplies. "The
//! accelerator is only meant to be used with the canned instruction sequences
//! that implement basic floating-point operations", which the Pico SDK has in
//! `dcp_canned.inc.S`. The model gives their results: "Denormals are flushed to
//! zero on input and output", and "Rounding is to nearest, even on tie".
//!
//! The datasheet has only an outline of each instruction. What is in the
//! registers between two instructions of a sequence follows from what the
//! sequences do with it. These are not documented at all:
//!
//! - The tables of the reciprocal and of the reciprocal square root, from which
//!   division and square root start. Those here are good enough for correctly
//!   rounded results, as the chip's are. The fast sequences, `ddiv_fast` and
//!   `dsqrt_fast`, "do not always give correctly rounded results", and where
//!   they do not, theirs may differ from the chip's in the last place.
//! - Which NaN a result is. Here it is the quiet one with no payload, positive.
//! - What a NaN converts to as an integer, and the version that RXVD reads
//!   besides the flags. Both stop the run.
//! - Where the exponents and the status are in the words of REFD, but for the
//!   flags, which the SDK's `fma` reads there.

#[cfg(test)]
mod tests;

use std::sync::{Arc, Mutex, PoisonError};

use microsim_arm::v8m::{Context, Coprocessor, Instruction, Operation, Outcome};
use microsim_core::ComponentFault;

/// The bias of a double-precision exponent, and that of a single-precision one.
const BIAS: i16 = 1023;
const BIAS_SINGLE: i16 = 127;
/// Where the leading one of a normalised mantissa is: "the top two bits of the
/// mantissa register are set to 01".
const ONE: u64 = 1 << 62;
/// The bits below a double's mantissa there, and below a single's.
const BELOW_DOUBLE: u32 = 62 - 52;
const BELOW_SINGLE: u32 = 62 - 23;

const NAN: u64 = 0x7FF8_0000_0000_0000;
const INFINITY: u64 = 0x7FF0_0000_0000_0000;
const NAN_SINGLE: u32 = 0x7FC0_0000;
const INFINITY_SINGLE: u32 = 0x7F80_0000;

/// What the conversions add to a number, 2^52 + 2^32: its mantissa then has the
/// integer in its lowest bits.
const OFFSET: u64 = 1 << 52 | 1 << 32;

/// What kind of number a register has: "its sign, whether it is a zero, whether
/// it is an infinity, and whether it is a NaN". In bits 31 to 28 of a word,
/// they are in this order from the top: `dclassify` returns them as N, Z, C and
/// V.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Flags {
    negative: bool,
    zero: bool,
    infinite: bool,
    nan: bool,
}

impl Flags {
    fn word(self) -> u32 {
        nzcv(self.negative, self.zero, self.infinite, self.nan)
    }

    fn from_word(word: u32) -> Flags {
        let bit = |n: u32| word >> n & 1 != 0;
        Flags { negative: bit(31), zero: bit(30), infinite: bit(29), nan: bit(28) }
    }
}

fn nzcv(n: bool, z: bool, c: bool, v: bool) -> u32 {
    u32::from(n) << 31 | u32::from(z) << 30 | u32::from(c) << 29 | u32::from(v) << 28
}

/// An unpacked number: the registers X or Y.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Number {
    /// The mantissa, with [`ONE`] as 1 if it is normalised.
    mantissa: u64,
    /// The exponent, with the bias of a double. The register has 14 bits.
    exponent: i16,
    flags: Flags,
}

impl Number {
    /// An integer that is not zero.
    fn from_integer(value: u64) -> Number {
        let mut number = Number { mantissa: value, exponent: BIAS + 62, flags: Flags::default() };
        number.normalise();
        number
    }

    fn from_double(bits: u64) -> Number {
        let exponent = (bits >> 52 & 0x7FF) as i16;
        let fraction = bits << 12 >> 12;
        Number {
            mantissa: ONE | fraction << BELOW_DOUBLE,
            exponent,
            flags: flags(bits >> 63 != 0, exponent, 0x7FF, fraction),
        }
    }

    fn from_single(bits: u32) -> Number {
        let exponent = (bits >> 23 & 0xFF) as i16;
        let fraction = u64::from(bits & 0x7F_FFFF);
        Number {
            mantissa: ONE | fraction << BELOW_SINGLE,
            exponent: exponent - BIAS_SINGLE + BIAS,
            flags: flags(bits >> 31 != 0, exponent, 0xFF, fraction),
        }
    }

    /// Have the leading one of the mantissa at [`ONE`], unless it is zero.
    fn normalise(&mut self) {
        match self.mantissa.leading_zeros() {
            64 => {}
            0 => {
                self.mantissa = shift_right(self.mantissa, 1);
                self.exponent += 1;
            }
            zeros => {
                self.mantissa <<= zeros - 1;
                self.exponent -= zeros as i16 - 1;
            }
        }
    }

    /// Normalise, and round off the lowest `below` bits of the mantissa: up if
    /// `up` says so of what is left and of the bits that go, as a fraction of 2
    /// to the power of `below`.
    fn round(&mut self, below: u32, up: impl Fn(u64, u64) -> bool) {
        self.normalise();
        let (kept, rest) = (self.mantissa >> below, self.mantissa & ((1 << below) - 1));
        self.mantissa = (kept + u64::from(up(kept, rest))) << below;
        self.normalise();
    }

    /// Round to the nearest, to the even one on a tie.
    fn round_to_nearest(&mut self, below: u32) {
        let half = 1 << (below - 1);
        self.round(below, |kept, rest| rest > half || rest == half && kept & 1 != 0);
    }
}

/// The flags of a packed number whose exponent field is `exponent`, of at most
/// `last`. A denormal number counts as zero.
fn flags(negative: bool, exponent: i16, last: i16, fraction: u64) -> Flags {
    Flags {
        negative,
        zero: exponent == 0,
        infinite: exponent == last && fraction == 0,
        nan: exponent == last && fraction != 0,
    }
}

/// Shift `value` right, with the lowest bit set if any bit that goes is.
fn shift_right(value: u64, by: u32) -> u64 {
    let kept = value >> by;
    kept | u64::from(kept << by != value)
}

/// What the magnitude of X is against that of Y.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Order {
    #[default]
    Equal,
    Less,
    Greater,
}

/// The status register.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Status {
    /// "The shift required to align the two operands", up to 63.
    shift: u32,
    order: Order,
    /// A sequence has begun, and not ended.
    engaged: bool,
}

/// What a result is made of, as the instruction that reads it knows.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Reading {
    Sum,
    Difference,
    Product,
    Quotient,
    Root,
    /// X itself.
    General,
}

/// A packed result, before it is single or double.
enum Packed {
    Nan,
    Infinity { negative: bool },
    Zero { negative: bool },
    Number { negative: bool },
}

/// One of the two instances, each of which a Security state has.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Registers {
    x: Number,
    y: Number,
    status: Status,
}

impl Registers {
    /// ADD0: compare the magnitudes, and find the shift that aligns them.
    fn compare(&mut self) {
        let magnitude = |number: Number| match number.flags.zero {
            true => (i16::MIN, 0),
            false => (number.exponent, number.mantissa),
        };
        let (x, y) = (magnitude(self.x), magnitude(self.y));
        self.status.order = match x.cmp(&y) {
            std::cmp::Ordering::Less => Order::Less,
            std::cmp::Ordering::Equal => Order::Equal,
            std::cmp::Ordering::Greater => Order::Greater,
        };
        self.status.shift = u32::from(self.x.exponent.abs_diff(self.y.exponent)).min(63);
    }

    /// ADD1 and SUB1: add the mantissas, or subtract the smaller from the
    /// larger, as the signs have it.
    fn add(&mut self, subtract: bool) {
        let mantissa = |number: Number| if number.flags.zero { 0 } else { number.mantissa };
        let (large, small) = match self.status.order {
            Order::Less => (self.y, self.x),
            _ => (self.x, self.y),
        };
        let aligned = shift_right(mantissa(small), self.status.shift);
        self.x.exponent = large.exponent;
        self.x.mantissa = match self.differs(subtract) {
            true => mantissa(large).wrapping_sub(aligned),
            false => mantissa(large).wrapping_add(aligned),
        };
    }

    /// Whether X and Y, or -Y to `subtract` it, have different signs.
    fn differs(&self, subtract: bool) -> bool {
        self.x.flags.negative != (self.y.flags.negative != subtract)
    }

    /// SQR0: halve the exponent, with a mantissa of 1 to 4.
    fn halve(&mut self) {
        let exponent = self.x.exponent - BIAS;
        self.x.mantissa <<= exponent & 1;
        self.x.exponent = (exponent >> 1) + BIAS;
    }

    /// Take `mantissa`, whose 1 is at bit `one`, as that of a result with this
    /// exponent.
    fn result_set(&mut self, mantissa: u64, one: i16, exponent: i16) {
        self.x.mantissa = mantissa;
        self.x.exponent = exponent + 62 - one;
    }

    /// As [`Registers::result_set`], of a product or, with the exponents
    /// subtracted, of a quotient.
    fn product_set(&mut self, mantissa: u64, one: i16, quotient: bool) {
        let (x, y) = (self.x.exponent, self.y.exponent);
        self.result_set(mantissa, one, if quotient { x - y + BIAS } else { x + y - BIAS });
        self.x.flags.negative ^= self.y.flags.negative;
    }

    // ---- results ----

    /// What the number in X is as `result`, with the special cases of that.
    fn special(&self, result: Reading) -> Packed {
        let (x, y) = (self.x.flags, self.y.flags);
        let negative = x.negative;
        let nan = x.nan || result != Reading::General && result != Reading::Root && y.nan;
        match result {
            _ if nan => Packed::Nan,
            Reading::Sum | Reading::Difference => {
                let differs = self.differs(result == Reading::Difference);
                let negative = match self.status.order {
                    Order::Less => negative != differs,
                    // "x - x" is positive.
                    Order::Equal => negative && !differs,
                    Order::Greater => negative,
                };
                match (x.infinite, y.infinite) {
                    (true, true) if differs => Packed::Nan,
                    (true, _) | (_, true) => Packed::Infinity { negative },
                    _ if self.x.mantissa == 0 => Packed::Zero { negative },
                    _ => Packed::Number { negative },
                }
            }
            Reading::Product if x.infinite && y.zero || x.zero && y.infinite => Packed::Nan,
            Reading::Product if x.infinite || y.infinite => Packed::Infinity { negative },
            Reading::Product if x.zero || y.zero => Packed::Zero { negative },
            Reading::Quotient if x.infinite && y.infinite || x.zero && y.zero => Packed::Nan,
            Reading::Quotient if x.infinite || y.zero => Packed::Infinity { negative },
            Reading::Quotient if x.zero || y.infinite => Packed::Zero { negative },
            // The root of -0 is -0.
            Reading::Root if negative && !x.zero => Packed::Nan,
            _ if x.infinite => Packed::Infinity { negative },
            _ if x.zero => Packed::Zero { negative },
            _ => Packed::Number { negative },
        }
    }

    fn double(&self, result: Reading) -> [u32; 2] {
        let sign = |negative| u64::from(negative) << 63;
        let bits = match self.special(result) {
            Packed::Nan => NAN,
            Packed::Infinity { negative } => sign(negative) | INFINITY,
            Packed::Zero { negative } => sign(negative),
            Packed::Number { negative } => match self.x.exponent {
                ..=0 => sign(negative),
                0x7FF.. => sign(negative) | INFINITY,
                exponent => {
                    let fraction = (self.x.mantissa & !ONE) >> BELOW_DOUBLE;
                    sign(negative) | (exponent as u64) << 52 | fraction
                }
            },
        };
        words(bits)
    }

    fn single(&self, result: Reading) -> u32 {
        let sign = |negative| u32::from(negative) << 31;
        match self.special(result) {
            Packed::Nan => NAN_SINGLE,
            Packed::Infinity { negative } => sign(negative) | INFINITY_SINGLE,
            Packed::Zero { negative } => sign(negative),
            Packed::Number { negative } => match self.x.exponent - BIAS + BIAS_SINGLE {
                ..=0 => sign(negative),
                0xFF.. => sign(negative) | INFINITY_SINGLE,
                exponent => {
                    let fraction = ((self.x.mantissa & !ONE) >> BELOW_SINGLE) as u32;
                    sign(negative) | (exponent as u32) << 23 | fraction
                }
            },
        }
    }

    /// RDIC and RDUC: the integer in X, once the sum of it and [`OFFSET`] is
    /// rounded, or the nearest from `least` to `most`. "On Arm this conversion
    /// is saturating", as the SDK's `pico/double.h` has it. `None` for a NaN.
    fn integer(&self, least: i64, most: i64) -> Option<u32> {
        let flags = self.x.flags;
        if flags.nan {
            return None;
        }
        // Anything whose sum has another exponent than the offset is far out of
        // range.
        let in_range = !flags.infinite && self.x.exponent == BIAS + 52;
        let value = match in_range {
            true => (self.x.mantissa >> BELOW_DOUBLE) as i64 - OFFSET as i64,
            false if flags.negative => least,
            false => most,
        };
        Some(value.clamp(least, most) as u32)
    }

    /// RCMP: N as the engaged flag, Z if the numbers are equal, C if X is not
    /// less, and V if they are unordered, which clears Z and C. The SDK's
    /// comparisons go by that.
    fn comparison(&self) -> u32 {
        let (x, y) = (self.x.flags, self.y.flags);
        let unordered = x.nan || y.nan;
        let equal = x.zero && y.zero || self.status.order == Order::Equal && !self.differs(false);
        let greater = match self.status.order {
            Order::Greater => !x.negative,
            Order::Less => y.negative,
            Order::Equal => y.negative && !x.negative,
        };
        let at_least = equal || greater;
        nzcv(self.status.engaged, equal && !unordered, at_least && !unordered, unordered)
    }

    // ---- the state in words ----

    /// REFD: the flags in bits 31 to 28 of both words.
    fn state(&self) -> [u32; 2] {
        let exponent = |number: Number| u32::from(number.exponent as u16 & 0x3FFF);
        let Status { shift, order, engaged } = self.status;
        let status = shift | (order as u32) << 6 | u32::from(engaged) << 8;
        [
            self.x.flags.word() | status << 14 | exponent(self.x),
            self.y.flags.word() | exponent(self.y),
        ]
    }

    /// WEFD.
    fn state_set(&mut self, [x, y]: [u32; 2]) {
        for (number, word) in [(&mut self.x, x), (&mut self.y, y)] {
            number.flags = Flags::from_word(word);
            number.exponent = ((word << 2) as i16) >> 2;
        }
        let status = x >> 14;
        self.status = Status {
            shift: status & 0x3F,
            order: match status >> 6 & 3 {
                0 => Order::Equal,
                1 => Order::Less,
                _ => Order::Greater,
            },
            engaged: status >> 8 & 1 != 0,
        };
    }

    // ---- instructions ----

    /// CDP: table 115, with the encodings of the SDK's `dcp_instr.inc.S`. False
    /// if there is none like that, as for the others.
    fn operate(&mut self, opc1: u8, crm: u8, opc2: u8) -> bool {
        self.status.engaged = true;
        match (opc1, crm, opc2) {
            // INIT.
            (0, 0, 0) => *self = Registers::default(),
            // ADD0, ADD1, SUB1 and SQR0.
            (0, 1, 0) => self.compare(),
            (1, 1, 0) => self.add(false),
            (1, 1, 1) => self.add(true),
            (2, 1, 0) => self.halve(),
            // NORM and NRDF, and NRDD and NRDC.
            (8, 2, 0) => self.x.normalise(),
            (8, 2, 1) => self.x.round_to_nearest(BELOW_SINGLE),
            (8, 0, 1 | 3) => self.x.round_to_nearest(BELOW_DOUBLE),
            // NTDC truncates towards zero, and the sum has lost the sign of the
            // number, which the flags still have.
            (8, 0, 2) => {
                let negative = self.x.flags.negative;
                self.x.round(BELOW_DOUBLE, |_, rest| negative && rest != 0);
            }
            _ => return false,
        }
        true
    }

    /// MCRR: table 114.
    fn write(&mut self, opc1: u8, crm: u8, values: [u32; 2]) -> bool {
        self.status.engaged = true;
        let [low, high] = values;
        let value = u64::from(high) << 32 | u64::from(low);
        match (opc1, crm) {
            // WXMD, WYMD and WEFD.
            (0, 0) => self.x.mantissa = value,
            (0, 1) => self.y.mantissa = value,
            (0, 2) => self.state_set(values),
            // WXUP, WYUP and WXYU.
            (1, 0) => self.x = Number::from_double(value),
            (1, 1) => self.y = Number::from_double(value),
            (1, 2) => {
                (self.x, self.y) = (Number::from_single(low), Number::from_single(high));
            }
            // WXMS and WXMO: a product of 1 to 4 whose 1 is at bit 124, the low
            // half first.
            (2, 0) => self.x.mantissa = self.x.mantissa & !1 | u64::from(value != 0),
            (3, 0) => self.product_set(value | self.x.mantissa & 1, 60, false),
            // WXDD and WXDQ.
            (4, 0) => self.product_set(value, 57, true),
            (5, 0) => self.result_set(value, 60, self.x.exponent),
            // WXUC, WXIC, WXDC and WXFC.
            (6, 0) => self.offset_add(Number::from_integer(OFFSET + u64::from(low))),
            (7, 0) => {
                let sum = OFFSET.wrapping_add_signed(i64::from(low as i32));
                self.offset_add(Number::from_integer(sum));
            }
            (8, 0) => self.offset_add(Number::from_double(value)),
            (9, 2) => self.offset_add(Number::from_single(low)),
            // WXFM, WXFD and WXFQ.
            (10, 0) => self.product_set(value, 60, false),
            (11, 0) => self.product_set(value, 61, true),
            (12, 0) => self.result_set(value, 61, self.x.exponent),
            _ => return false,
        }
        true
    }

    /// Take `x` as X and [`OFFSET`] as Y.
    fn offset_add(&mut self, x: Number) {
        (self.x, self.y) = (x, Number::from_integer(OFFSET));
    }

    /// MRRC of table 116, and whether it ends a sequence.
    fn read_pair(&self, opc1: u8, crm: u8) -> Option<([u32; 2], bool)> {
        let high = |number: Number| (number.mantissa >> 32) as u32;
        let result = |result| Some((self.double(result), true));
        match (opc1, crm) {
            (1, 0) => result(Reading::Sum),
            (3, 0) => result(Reading::Difference),
            (5, 0) => result(Reading::Product),
            (7, 0) => result(Reading::Quotient),
            (9, 0) => result(Reading::Root),
            (11, 0) => result(Reading::General),
            // RXYH, RYMR and RXMQ.
            (1, 1) => Some(([high(self.x), high(self.y)], false)),
            (2, 1) => Some(([reciprocal(high(self.y)), high(self.y) << 1], false)),
            (4, 1) => Some(([reciprocal_root(high(self.x)), high(self.x)], false)),
            // RXMS and RYMS.
            (shift, 4) => Some((words(self.x.mantissa >> shift), false)),
            (shift, 5) => Some((words(self.y.mantissa >> shift), false)),
            // RYMD. RXMD and REFD are in [`Dcp::execute`], as they do not touch
            // the engaged flag.
            (0, 9) => Some((words(self.y.mantissa), true)),
            _ => None,
        }
    }

    /// MRC of table 116, each of which ends a sequence. An error is the reason
    /// why it has no model.
    fn read(&self, crm: u8, opc2: u8, flags: bool) -> Result<u32, &'static str> {
        const NAN_TO_INTEGER: &str = "the conversion of a NaN to an integer";
        Ok(match (crm, opc2) {
            (0, 0) if flags => self.x.flags.word(),
            (0, 0) => return Err("the DCP's version, which RXVD reads into a register"),
            (0, 1) => self.comparison(),
            (2, 0) => self.single(Reading::Sum),
            (2, 1) => self.single(Reading::Difference),
            (2, 2) => self.single(Reading::Product),
            (2, 3) => self.single(Reading::Quotient),
            (2, 4) => self.single(Reading::Root),
            (2, 5) => self.single(Reading::General),
            (3, 0) => self.integer(i32::MIN.into(), i32::MAX.into()).ok_or(NAN_TO_INTEGER)?,
            (3, 1) => self.integer(0, u32::MAX.into()).ok_or(NAN_TO_INTEGER)?,
            _ => return Err(NO_SUCH),
        })
    }
}

/// The words of a doubleword, the low one first.
fn words(value: u64) -> [u32; 2] {
    [value as u32, (value >> 32) as u32]
}

/// The table of reciprocals: that of `mantissa`, whose 1 is at bit 30, with its
/// own 1 at bit 31. See the module's documentation.
fn reciprocal(mantissa: u32) -> u32 {
    let middle = f64::from((mantissa >> 22 & 0xFF) * 2 + 513) / 512.0;
    ((1 << 12) as f64 / middle) as u32 * (1 << 19)
}

/// The table of reciprocal square roots, in the same way, of 1 to 4. Each is
/// that of the largest mantissa with its index, so that the sequences, which
/// take what they refine it to as signed, have less than 1.
fn reciprocal_root(mantissa: u32) -> u32 {
    let largest = f64::from((mantissa >> 23) + 1) / 128.0;
    ((1 << 12) as f64 / largest.sqrt()) as u32 * (1 << 19)
}

const NO_SUCH: &str = "an instruction that the DCP's documents do not have";

/// The instance of the Non-secure state, and that of the Secure state.
type Instances = Arc<Mutex<[Registers; 2]>>;

/// The coprocessor, as one of its two numbers has it.
#[derive(Debug)]
pub(crate) struct Dcp {
    instances: Instances,
    /// It is CP5, which "always maps to the Non-secure coprocessor instance".
    /// CP4 "always maps to the coprocessor used for the current processor
    /// security state".
    non_secure: bool,
}

impl Dcp {
    /// CP4 and CP5.
    pub(crate) fn pair() -> [Dcp; 2] {
        let instances = Instances::default();
        [false, true].map(|non_secure| Dcp { instances: Arc::clone(&instances), non_secure })
    }
}

impl Coprocessor for Dcp {
    fn reset(&mut self) {
        *self.instances.lock().unwrap_or_else(PoisonError::into_inner) = Default::default();
    }

    /// "Each coprocessor instruction takes a single cycle, so coprocessor
    /// operations cannot stall the CPU."
    fn execute(
        &mut self,
        Instruction { second, operation }: Instruction,
        Context { rights, pc, .. }: Context,
    ) -> Result<Outcome, ComponentFault> {
        let unsupported = |what| Err(ComponentFault::Unsupported { pc, what });
        let mut instances = self.instances.lock().unwrap_or_else(PoisonError::into_inner);
        let registers = &mut instances[usize::from(rights.secure && !self.non_secure)];
        // The second variant of an instruction that reads is the one with a P:
        // it "preserves the engaged flag".
        let values = match operation {
            Operation::Cdp { opc1, crd: 0, crn: 0, crm, opc2 } if !second => {
                registers.operate(opc1, crm, opc2).then_some([0; 2])
            }
            Operation::Mcrr { opc1, crm, values } if !second => {
                registers.write(opc1, crm, values).then_some([0; 2])
            }
            // RXMD and REFD: "RXMD is identical to PXMD; REFD is identical to
            // PEFD".
            Operation::Mrrc { opc1: 0, crm: 8 } => Some(words(registers.x.mantissa)),
            Operation::Mrrc { opc1: 0, crm: 10 } => Some(registers.state()),
            Operation::Mrrc { opc1, crm } => {
                registers.read_pair(opc1, crm).map(|(values, ends)| {
                    if !second {
                        registers.status.engaged = !ends;
                    }
                    values
                })
            }
            Operation::Mrc { opc1: 0, crn: 0, crm, opc2, flags } => {
                match registers.read(crm, opc2, flags) {
                    Ok(value) => {
                        registers.status.engaged &= second;
                        Some([value, 0])
                    }
                    Err(what) => return unsupported(what),
                }
            }
            _ => None,
        };
        match values {
            Some(values) => Ok(Outcome::Done(values)),
            None => unsupported(NO_SUCH),
        }
    }
}
