//! Unit tests of the DCP: the SDK's canned sequences against the arithmetic of
//! the host, which is that of IEEE 754 too.
//!
//! The sequences are those of `dcp_canned.inc.S` of the Pico SDK 2.3.1, with a
//! function here for each instruction of the Cortex-M33 in them.

use microsim_arm::Rights;

use super::*;

/// What the sequences run on.
struct Port(Dcp);

impl Port {
    fn new() -> Port {
        let [cp4, _] = Dcp::pair();
        Port(cp4)
    }

    fn ask(&mut self, second: bool, operation: Operation) -> Result<[u32; 2], ComponentFault> {
        let context = Context { rights: Rights::ALL, now: 0, pc: 0 };
        match self.0.execute(Instruction { second, operation }, context)? {
            Outcome::Done(values) => Ok(values),
            other => panic!("{other:?}"),
        }
    }

    fn cdp(&mut self, opc1: u8, crm: u8, opc2: u8) {
        self.ask(false, Operation::Cdp { opc1, crd: 0, crn: 0, crm, opc2 }).unwrap();
    }

    fn mcrr(&mut self, opc1: u8, crm: u8, low: u32, high: u32) {
        self.ask(false, Operation::Mcrr { opc1, crm, values: [low, high] }).unwrap();
    }

    fn mrrc(&mut self, opc1: u8, crm: u8) -> (u32, u32) {
        let [low, high] = self.ask(false, Operation::Mrrc { opc1, crm }).unwrap();
        (low, high)
    }

    fn mrc(&mut self, crm: u8, opc2: u8) -> u32 {
        self.flags_or_not(crm, opc2, false).unwrap()
    }

    fn flags_or_not(&mut self, crm: u8, opc2: u8, flags: bool) -> Result<u32, ComponentFault> {
        let operation = Operation::Mrc { opc1: 0, crn: 0, crm, opc2, flags };
        self.ask(false, operation).map(|values| values[0])
    }

    /// WXUP and WYUP.
    fn operands(&mut self, x: f64, y: f64) {
        for (crm, value) in [(0, x), (1, y)] {
            let [low, high] = words(value.to_bits());
            self.mcrr(1, crm, low, high);
        }
    }

    /// WXYU.
    fn singles(&mut self, x: f32, y: f32) {
        self.mcrr(1, 2, x.to_bits(), y.to_bits());
    }

    fn add0(&mut self) {
        self.cdp(0, 1, 0);
    }

    fn add1(&mut self) {
        self.cdp(1, 1, 0);
    }

    fn sub1(&mut self) {
        self.cdp(1, 1, 1);
    }

    fn sqr0(&mut self) {
        self.cdp(2, 1, 0);
    }

    fn nrdd(&mut self) {
        self.cdp(8, 0, 1);
    }

    fn nrdf(&mut self) {
        self.cdp(8, 2, 1);
    }

    /// RDDA, RDDS, RDDM, RDDD, RDDQ and RDDG.
    fn double(&mut self, opc1: u8) -> f64 {
        let (low, high) = self.mrrc(opc1, 0);
        f64::from_bits(u64::from(high) << 32 | u64::from(low))
    }

    /// RDFA, RDFS, RDFM, RDFD, RDFQ and RDFG.
    fn single(&mut self, opc2: u8) -> f32 {
        f32::from_bits(self.mrc(2, opc2))
    }

    // ---- the sequences ----

    fn dadd(&mut self, x: f64, y: f64) -> f64 {
        self.operands(x, y);
        self.add0();
        self.add1();
        self.nrdd();
        self.double(1)
    }

    fn dsub(&mut self, x: f64, y: f64) -> f64 {
        self.operands(x, y);
        self.add0();
        self.sub1();
        self.nrdd();
        self.double(3)
    }

    fn dmul(&mut self, x: f64, y: f64) -> f64 {
        self.operands(x, y);
        let (ra, rb) = self.mrrc(0, 4);
        let (rc, rd) = self.mrrc(0, 5);
        let (re, rf) = umull(ra, rc);
        let (rf, rg) = umlal(rf, 0, ra, rd);
        let (rf, rg) = umlal(rf, rg, rb, rc);
        self.mcrr(2, 0, re, rf);
        let (rg, re) = umlal(rg, 0, rb, rd);
        self.mcrr(3, 0, rg, re);
        self.nrdd();
        self.double(5)
    }

    /// The start of both divisions: the quotient with its one at bit 57, and
    /// the reciprocal.
    fn quotient(&mut self, x: f64, y: f64) -> (u32, u32) {
        self.operands(x, y);
        let (ra, rb) = self.mrrc(2, 1);
        let ra = reciprocal_refined(ra, rb);
        let re = ra - (ra >> 31);
        let (_, rd) = self.mrrc(0, 4);
        let rb = smmulr(re, rd);
        let (rc, rd) = self.mrrc(1, 5);
        let (_, ra) = umull(rb, rc);
        let ra = rb.wrapping_mul(rd).wrapping_add(ra);
        let (rc, _) = self.mrrc(4, 4);
        let ra = rc.wrapping_sub(ra);
        let rc = smmulr(ra, re);
        let (ra, carry) = rc.overflowing_add(rb << 28);
        let rb = (rb >> 4).wrapping_add((rc as i32 >> 31) as u32).wrapping_add(carry.into());
        (ra, rb)
    }

    fn ddiv_fast(&mut self, x: f64, y: f64) -> f64 {
        let (ra, rb) = self.quotient(x, y);
        self.mcrr(4, 0, ra, rb);
        self.nrdd();
        self.double(7)
    }

    fn ddiv(&mut self, x: f64, y: f64) -> f64 {
        let (ra, rb) = self.quotient(x, y);
        let ra = ra | rb >> 21;
        let ra = ra & !(rb >> 22);
        let ra = ra & !7;
        let (rc, _) = self.mrrc(7, 5);
        let (_, re) = umull(ra, rc);
        let (rc, rd) = self.mrrc(7, 5);
        let re = ra.wrapping_mul(rd).wrapping_add(re);
        let re = rb.wrapping_mul(rc).wrapping_add(re);
        let (rc, _) = self.mrrc(0, 4);
        let re = re.wrapping_sub(rc << 18);
        let ra = ra | re >> 29;
        let ra = ra.wrapping_sub(1);
        self.mcrr(4, 0, ra, rb);
        self.nrdd();
        self.double(7)
    }

    /// The start of both square roots, once X is written: the root with its one
    /// at bit 28, the reciprocal of it, and what is left of the number.
    fn root(&mut self, x: f64) -> (u32, u32, u32, u32) {
        let [low, high] = words(x.to_bits());
        self.mcrr(1, 0, low, high);
        self.sqr0();
        let (rc, rd) = self.mrrc(4, 1);
        let rc = reciprocal_root_refined(rc, rd);
        let (_, rb) = umull(rc, rd);
        let rb = rb >> 1;
        let (rd, _) = umull(rb, rb);
        let (ra, _) = self.mrrc(6, 4);
        (ra, rb, rc, rd)
    }

    fn dsqrt_fast(&mut self, x: f64) -> f64 {
        let (ra, rb, rc, rd) = self.root(x);
        let ra = smmulr(ra.wrapping_sub(rd), rc);
        let rb = rb.wrapping_add((ra as i32 >> 28) as u32);
        self.mcrr(5, 0, ra << 4, rb);
        self.nrdd();
        self.double(9)
    }

    fn dsqrt(&mut self, x: f64) -> f64 {
        let (ra, rb, rc, rd) = self.root(x);
        let rd = smmulr(ra.wrapping_sub(rd), rc);
        let rb = rb.wrapping_add((rd as i32 >> 28) as u32);
        let rd = (rd << 4) & !255 | 128;
        let (_, rc) = umull(rd, rd);
        let re = rb.wrapping_mul(rb);
        let (rc, re) = umlal(rc, re, rb, rd);
        let (_, re) = umlal(rc, re, rb, rd);
        let re = re.wrapping_sub(ra);
        let rd = (rd | re >> 24).wrapping_sub(11);
        self.mcrr(5, 0, rd, rb);
        self.nrdd();
        self.double(9)
    }

    fn fadd(&mut self, x: f32, y: f32) -> f32 {
        self.singles(x, y);
        self.add0();
        self.add1();
        self.nrdf();
        self.single(0)
    }

    fn fsub(&mut self, x: f32, y: f32) -> f32 {
        self.singles(x, y);
        self.add0();
        self.sub1();
        self.nrdf();
        self.single(1)
    }

    fn fmul(&mut self, x: f32, y: f32) -> f32 {
        self.singles(x, y);
        let (ra, rb) = self.mrrc(1, 1);
        let (ra, rb) = umull(ra, rb);
        self.mcrr(10, 0, ra, rb);
        self.nrdf();
        self.single(2)
    }

    /// dcp_fxprod_m: the product of two singles as a double.
    fn fxprod(&mut self, x: f32, y: f32) -> f64 {
        self.singles(x, y);
        let (ra, rb) = self.mrrc(1, 1);
        let (ra, rb) = umull(ra, rb);
        self.mcrr(3, 0, ra, rb);
        self.nrdd();
        self.double(5)
    }

    fn fdiv_fast(&mut self, x: f32, y: f32) -> f32 {
        self.singles(x, y);
        let (ra, rb) = self.mrrc(2, 1);
        let ra = reciprocal_refined(ra, rb);
        let (rb, _) = self.mrrc(1, 1);
        let (_, rb) = umull(ra, rb);
        self.mcrr(11, 0, rb, rb);
        self.nrdf();
        self.single(3)
    }

    fn fdiv(&mut self, x: f32, y: f32) -> f32 {
        self.singles(x, y);
        let (ra, rb) = self.mrrc(2, 1);
        let ra = reciprocal_refined(ra, rb);
        let (rb, rc) = self.mrrc(1, 1);
        let (_, ra) = umull(ra, rb);
        let ra = ra | ra >> 24;
        let ra = ra & !(ra >> 25) & !15;
        let rd = ra.wrapping_mul(rc >> 7);
        let rd = (rb << 22).wrapping_sub(rd);
        let ra = ra.wrapping_sub(rd >> 31);
        self.mcrr(11, 0, ra, ra);
        self.nrdf();
        self.single(3)
    }

    fn fsqrt(&mut self, x: f32, fast: bool) -> f32 {
        self.singles(x, x);
        self.sqr0();
        let (rc, rd) = self.mrrc(4, 1);
        let rc = reciprocal_root_refined(rc, rd);
        let (ra, rb) = umull(rc, rd);
        let (ra, rb) = match fast {
            true => (ra, rb),
            false => {
                let rb = rb | 63;
                let ra = rb >> 5;
                let ra = (rd << 18).wrapping_sub(ra.wrapping_mul(ra));
                (ra, rb & !(ra >> 26))
            }
        };
        self.mcrr(12, 0, ra, rb);
        self.nrdf();
        self.single(4)
    }

    fn dcmp(&mut self, x: f64, y: f64) -> u32 {
        self.operands(x, y);
        self.add0();
        self.mrc(0, 1)
    }

    /// The conversions to an integer: what writes the number, then ADD0 and
    /// ADD1, NTDC or NRDC, and RDIC or RDUC.
    fn integer_read(
        &mut self,
        write: impl FnOnce(&mut Port),
        nearest: bool,
        unsigned: bool,
    ) -> Result<u32, ComponentFault> {
        write(self);
        self.add0();
        self.add1();
        self.cdp(8, 0, if nearest { 3 } else { 2 });
        self.flags_or_not(3, unsigned.into(), false)
    }

    fn double_to_integer(&mut self, x: f64, nearest: bool, unsigned: bool) -> u32 {
        let [low, high] = words(x.to_bits());
        self.integer_read(|port| port.mcrr(8, 0, low, high), nearest, unsigned).unwrap()
    }

    fn single_to_integer(&mut self, x: f32, nearest: bool, unsigned: bool) -> u32 {
        self.integer_read(|port| port.mcrr(9, 2, x.to_bits(), x.to_bits()), nearest, unsigned)
            .unwrap()
    }

    /// WXUC or WXIC, ADD0 and SUB1.
    fn integer_write(&mut self, opc1: u8, x: u32) {
        self.mcrr(opc1, 0, x, x);
        self.add0();
        self.sub1();
    }
}

// ---- instructions of the Cortex-M33 ----

fn umull(x: u32, y: u32) -> (u32, u32) {
    let [low, high] = words(u64::from(x) * u64::from(y));
    (low, high)
}

fn umlal(low: u32, high: u32, x: u32, y: u32) -> (u32, u32) {
    let sum = (u64::from(high) << 32 | u64::from(low)).wrapping_add(u64::from(x) * u64::from(y));
    let [low, high] = words(sum);
    (low, high)
}

fn smull(x: u32, y: u32) -> i64 {
    i64::from(x as i32) * i64::from(y as i32)
}

fn smmulr(x: u32, y: u32) -> u32 {
    (smull(x, y).wrapping_add(1 << 31) >> 32) as u32
}

fn smmlar(x: u32, y: u32, a: u32) -> u32 {
    ((i64::from(a as i32) << 32).wrapping_add(smull(x, y)).wrapping_add(1 << 31) >> 32) as u32
}

fn smmlsr(x: u32, y: u32, a: u32) -> u32 {
    ((i64::from(a as i32) << 32).wrapping_sub(smull(x, y)).wrapping_add(1 << 31) >> 32) as u32
}

/// What all divisions do with the reciprocal from the table, `ra`.
fn reciprocal_refined(ra: u32, rb: u32) -> u32 {
    let (_, rc) = umull(ra, rb);
    let rc = !(rc << 2);
    let ra = smmlar(rc, ra, ra);
    smmlar(smmulr(rc, rc), ra, ra)
}

/// And what all square roots do with theirs, `rc`.
fn reciprocal_root_refined(rc: u32, rd: u32) -> u32 {
    let step = |rc| {
        let (_, rb) = umull(rc, rc);
        umull(rb, rd)
    };
    let (_, rb) = step(rc);
    let rc = smmlsr(rc, (rb << 3).wrapping_sub(1 << 31), rc);
    let (ra, rb) = step(rc);
    let rb = (rb << 4).wrapping_add(ra >> 28).wrapping_add(ra >> 27 & 1);
    let ra = smmulr(rb, rc);
    rc.wrapping_sub((ra as i32 >> 1) as u32)
}

// ---- numbers ----

/// The same numbers on every run.
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let z = (self.0 ^ self.0 >> 30).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        let z = (z ^ z >> 27).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ z >> 31
    }

    /// A fraction of `bits` bits: any, or one near a power of two or with few
    /// bits set, where rounding goes wrong first.
    fn fraction(&mut self, bits: u32) -> u64 {
        let value = self.next();
        let mask = (1 << bits) - 1;
        mask & match self.next() % 8 {
            0 => value & 0xF,
            1 => !(value & 0xF),
            2 => 1 << (value % 64),
            3 => !(1 << (value % 64)),
            4 => value << (bits / 2),
            _ => value,
        }
    }

    /// A double with an exponent of up to `range` either way.
    fn double(&mut self, range: u64) -> f64 {
        let exponent = 1023 - range + self.next() % (2 * range + 1);
        f64::from_bits(self.next() << 63 | exponent << 52 | self.fraction(52))
    }

    fn single(&mut self, range: u64) -> f32 {
        let exponent = (127 - range + self.next() % (2 * range + 1)) as u32;
        f32::from_bits((self.next() as u32) << 31 | exponent << 23 | self.fraction(23) as u32)
    }
}

/// How many pairs of numbers each test tries.
const TRIES: u32 = 100_000;

/// `value` with a denormal flushed to zero, as the DCP does.
fn flushed(value: f64) -> f64 {
    if value.is_subnormal() { 0.0_f64.copysign(value) } else { value }
}

fn flushed_single(value: f32) -> f32 {
    if value.is_subnormal() { 0.0_f32.copysign(value) } else { value }
}

/// Zeros, denormal numbers, the ends of the normal ones, infinities and NaNs.
const SPECIAL: [f64; 15] = [
    0.0,
    -0.0,
    1.0,
    -1.0,
    2.5,
    f64::MIN_POSITIVE,
    -f64::MIN_POSITIVE,
    f64::MIN_POSITIVE / 4.0,
    -f64::MIN_POSITIVE / 4.0,
    f64::MAX,
    f64::MIN,
    f64::INFINITY,
    f64::NEG_INFINITY,
    f64::NAN,
    -f64::NAN,
];

/// The bits of a result, with every NaN alike.
fn bits(value: f64) -> u64 {
    if value.is_nan() { NAN } else { value.to_bits() }
}

/// Check the sequence `ours` against `host`, for random numbers with an
/// exponent of up to `range`, and for all pairs of special ones.
#[track_caller]
fn check(range: u64, ours: fn(&mut Port, f64, f64) -> f64, host: fn(f64, f64) -> f64) {
    let (mut port, mut random) = (Port::new(), Random(1));
    let mut check = |x: f64, y: f64| {
        let (ours, host) = (ours(&mut port, x, y), flushed(host(flushed(x), flushed(y))));
        // What IEEE 754 rounds up to the smallest normal number, with the
        // precision of a denormal one, is a denormal number before.
        if ours == 0.0 && host.abs() == f64::MIN_POSITIVE {
            return;
        }
        assert_eq!(bits(ours), bits(host), "{x:e} and {y:e}: {ours:e}, and not {host:e}");
    };
    for x in SPECIAL {
        SPECIAL.iter().for_each(|&y| check(x, y));
    }
    for _ in 0..TRIES {
        check(random.double(range), random.double(range));
    }
}

/// As [`check`], for singles.
#[track_caller]
fn check_single(range: u64, ours: fn(&mut Port, f32, f32) -> f32, host: fn(f32, f32) -> f32) {
    let (mut port, mut random) = (Port::new(), Random(2));
    let bits = |value: f32| if value.is_nan() { NAN_SINGLE } else { value.to_bits() };
    let mut check = |x: f32, y: f32| {
        let host = flushed_single(host(flushed_single(x), flushed_single(y)));
        let ours = ours(&mut port, x, y);
        if ours == 0.0 && host.abs() == f32::MIN_POSITIVE {
            return;
        }
        assert_eq!(bits(ours), bits(host), "{x:e} and {y:e}: {ours:e}, and not {host:e}");
    };
    let special = SPECIAL.map(|value| value as f32);
    for x in special.into_iter().chain([f32::MIN_POSITIVE, f32::MAX, f32::MIN_POSITIVE / 2.0]) {
        special.iter().for_each(|&y| check(x, y));
    }
    for _ in 0..TRIES {
        check(random.single(range), random.single(range));
    }
}

/// Section 3.6.2.9: "The canned instruction sequences provide IEEE-compliant
/// operations with the exception that denormals are flushed to zero on input
/// and output. Zeroes, NaNs and infinities are correctly handled. Rounding is
/// to nearest, even on tie."
#[test]
fn sums_and_differences_are_those_of_ieee_754() {
    check(60, Port::dadd, |x, y| x + y);
    check(3, Port::dadd, |x, y| x + y);
    check(1022, Port::dadd, |x, y| x + y);
    check(60, Port::dsub, |x, y| x - y);
    check(1, Port::dsub, |x, y| x - y);
    check_single(30, Port::fadd, |x, y| x + y);
    check_single(2, Port::fadd, |x, y| x + y);
    check_single(126, Port::fsub, |x, y| x - y);
}

#[test]
fn products_are_those_of_ieee_754() {
    check(300, Port::dmul, |x, y| x * y);
    check(1022, Port::dmul, |x, y| x * y);
    check_single(126, Port::fmul, |x, y| x * y);
    let (mut port, mut random) = (Port::new(), Random(3));
    for _ in 0..TRIES {
        let (x, y) = (random.single(126), random.single(126));
        assert_eq!(port.fxprod(x, y), f64::from(x) * f64::from(y));
    }
}

#[test]
fn quotients_are_those_of_ieee_754() {
    check(300, Port::ddiv, |x, y| x / y);
    check(1022, Port::ddiv, |x, y| x / y);
    check_single(126, Port::fdiv, |x, y| x / y);
}

#[test]
fn square_roots_are_those_of_ieee_754() {
    check(1022, |port, x, _| port.dsqrt(x), |x, _| x.sqrt());
    check(1, |port, x, _| port.dsqrt(x), |x, _| x.sqrt());
    check_single(126, |port, x, _| port.fsqrt(x, false), |x, _| x.sqrt());
}

/// "The fast division and square root sequences do not always give correctly
/// rounded results": here they are off by one in the last place at most.
#[test]
fn the_fast_sequences_are_off_by_one_in_the_last_place_at_most() {
    let (mut port, mut random) = (Port::new(), Random(4));
    for _ in 0..TRIES {
        let (x, y) = (random.double(300), random.double(300));
        let off = port.ddiv_fast(x, y).to_bits().abs_diff((x / y).to_bits());
        assert!(off <= 1, "{x:e} by {y:e} is off by {off}");
        let off = port.dsqrt_fast(x.abs()).to_bits().abs_diff(x.abs().sqrt().to_bits());
        assert!(off <= 1, "the root of {x:e} is off by {off}");
        let (x, y) = (random.single(60), random.single(60));
        let off = port.fdiv_fast(x, y).to_bits().abs_diff((x / y).to_bits());
        assert!(off <= 1, "{x:e} by {y:e} is off by {off}");
        let off = port.fsqrt(x.abs(), true).to_bits().abs_diff(x.abs().sqrt().to_bits());
        assert!(off <= 1, "the root of {x:e} is off by {off}");
    }
}

/// `dcp_dcmp_m` and `dcp_fcmp_m`, and how the SDK's comparisons take the flags:
/// equal by Z, less by C clear once the numbers are ordered, and unordered by
/// V.
#[test]
fn a_comparison_sets_the_flags_as_the_branches_of_the_sdk_need_them() {
    let (mut port, mut random) = (Port::new(), Random(5));
    let mut check = |x: f64, y: f64| {
        let flags = port.dcmp(x, y);
        let (x, y) = (flushed(x), flushed(y));
        // N is the engaged flag, which the last instruction saw set.
        let expected = nzcv(true, x == y, x >= y, x.is_nan() || y.is_nan());
        assert_eq!(flags, expected, "{x:e} and {y:e}");
    };
    for x in SPECIAL {
        SPECIAL.iter().for_each(|&y| check(x, y));
    }
    for _ in 0..TRIES {
        check(random.double(2), random.double(2));
    }
}

#[test]
fn a_number_is_classified_by_the_flags_of_x() {
    let mut port = Port::new();
    let mut classify = |x: f64| {
        port.operands(x, 0.0);
        port.flags_or_not(0, 0, true).unwrap() >> 28
    };
    assert_eq!(classify(1.5), 0b0000);
    assert_eq!(classify(-1.5), 0b1000);
    assert_eq!(classify(0.0), 0b0100);
    assert_eq!(classify(-f64::MIN_POSITIVE / 2.0), 0b1100);
    assert_eq!(classify(f64::INFINITY), 0b0010);
    assert_eq!(classify(f64::NEG_INFINITY), 0b1010);
    assert_eq!(classify(f64::NAN), 0b0001);
}

/// `dcp_double2int_m`, which truncates, `dcp_double2int_r_m`, which rounds to
/// the nearest, even on a tie, and their kind. They saturate.
#[test]
fn conversions_to_integers_saturate() {
    let (mut port, mut random) = (Port::new(), Random(6));
    let ends = [
        2_147_483_647.0,
        2_147_483_647.5,
        2_147_483_648.0,
        -2_147_483_648.0,
        -2_147_483_648.5,
        -2_147_483_649.0,
        4_294_967_295.0,
        4_294_967_295.5,
        4_294_967_296.0,
        0.5,
        -0.5,
        1.5,
        -1.5,
        2.5,
        1e-300,
        -1e-300,
        1e300,
        -1e300,
    ];
    let special = SPECIAL.into_iter().filter(|value| !value.is_nan());
    let mut values: Vec<f64> = special.chain(ends).collect();
    values.extend((0..TRIES).map(|_| random.double(34)));
    for x in values {
        let nearest = x.round_ties_even();
        assert_eq!(port.double_to_integer(x, false, false), x as i32 as u32, "{x:e}");
        assert_eq!(port.double_to_integer(x, true, false), nearest as i32 as u32, "{x:e}");
        assert_eq!(port.double_to_integer(x, false, true), x as u32, "{x:e}");
        assert_eq!(port.double_to_integer(x, true, true), nearest as u32, "{x:e}");
        let x = x as f32;
        let nearest = x.round_ties_even();
        assert_eq!(port.single_to_integer(x, false, false), x as i32 as u32, "{x:e}");
        assert_eq!(port.single_to_integer(x, true, false), nearest as i32 as u32, "{x:e}");
        assert_eq!(port.single_to_integer(x, false, true), x as u32, "{x:e}");
        assert_eq!(port.single_to_integer(x, true, true), nearest as u32, "{x:e}");
    }
}

/// `dcp_int2double_m`, `dcp_uint2double_m`, `dcp_int2float_m` and
/// `dcp_uint2float_m`.
#[test]
fn conversions_from_integers_round_to_the_nearest() {
    let (mut port, mut random) = (Port::new(), Random(7));
    let mut values = vec![0, 1, u32::MAX, 1 << 31, (1 << 31) - 1, 0x0100_0001, 0x0100_0003];
    values.extend((0..TRIES).map(|_| (random.next() as u32) >> (random.next() % 32)));
    for x in values {
        port.integer_write(6, x);
        port.nrdd();
        assert_eq!(port.double(3).to_bits(), f64::from(x).to_bits());
        port.integer_write(7, x);
        port.nrdd();
        assert_eq!(port.double(3).to_bits(), f64::from(x as i32).to_bits());
        port.integer_write(6, x);
        port.nrdf();
        assert_eq!(port.single(1).to_bits(), (x as f32).to_bits());
        port.integer_write(7, x);
        port.nrdf();
        assert_eq!(port.single(1).to_bits(), (x as i32 as f32).to_bits());
    }
}

/// `dcp_float2double_m` and `dcp_double2float_m`.
#[test]
fn singles_and_doubles_convert_into_each_other() {
    let (mut port, mut random) = (Port::new(), Random(8));
    for _ in 0..TRIES {
        let x = random.single(126);
        port.singles(x, x);
        assert_eq!(port.double(11), f64::from(x));
        let x = random.double(125);
        port.operands(x, 0.0);
        port.nrdf();
        assert_eq!(port.single(5), x as f32);
    }
}

/// Table 116: "The last of these instructions clears the engaged flag", and
/// those with a P preserve it.
#[test]
fn a_result_ends_a_sequence_unless_it_is_peeked() {
    let engaged = |port: &mut Port| {
        let peek = Operation::Mrc { opc1: 0, crn: 0, crm: 0, opc2: 1, flags: true };
        port.ask(true, peek).unwrap()[0] >> 31 != 0
    };
    let mut port = Port::new();
    assert!(!engaged(&mut port));
    port.operands(1.0, 2.0);
    assert!(engaged(&mut port));
    port.add0();
    port.add1();
    port.nrdd();
    let sum = Operation::Mrrc { opc1: 1, crm: 0 };
    assert_eq!(port.ask(true, sum).unwrap(), words(3.0_f64.to_bits()));
    assert!(engaged(&mut port));
    assert_eq!(port.ask(false, sum).unwrap(), words(3.0_f64.to_bits()));
    assert!(!engaged(&mut port));
}

/// The state that an interrupt's handler saves, as the SDK's
/// `dcp_save_state_m` does: PXMD, PYMD and PEFD.
#[test]
fn the_state_of_a_sequence_can_be_saved_and_restored() {
    for pause in 0..3 {
        let mut port = Port::new();
        port.operands(1.25, -7.5e10);
        let mut saved = Vec::new();
        for step in 0..3 {
            if step == pause {
                for crm in [8, 9, 10] {
                    saved.push(port.ask(true, Operation::Mrrc { opc1: 0, crm }).unwrap());
                }
                assert_eq!(port.dmul(3.0, 4.0), 12.0);
                for (crm, state) in saved.iter().enumerate() {
                    port.mcrr(0, crm as u8, state[0], state[1]);
                }
            }
            match step {
                0 => port.add0(),
                1 => port.add1(),
                _ => port.nrdd(),
            }
        }
        assert_eq!(port.double(1), 1.25 - 7.5e10, "with a pause before step {pause}");
    }
}

/// Section 3.6.2: CP4 "always maps to the coprocessor used for the current
/// processor security state" and CP5 "to the Non-secure coprocessor instance".
#[test]
fn each_security_state_has_an_instance_of_its_own() {
    let [mut cp4, mut cp5] = Dcp::pair();
    let write = |dcp: &mut Dcp, secure, value| {
        let operation = Operation::Mcrr { opc1: 0, crm: 0, values: [value, 0] };
        let context = Context { rights: Rights { secure, ..Rights::ALL }, now: 0, pc: 0 };
        dcp.execute(Instruction { second: false, operation }, context).unwrap();
    };
    let read = |dcp: &mut Dcp, secure| {
        let operation = Operation::Mrrc { opc1: 0, crm: 8 };
        let context = Context { rights: Rights { secure, ..Rights::ALL }, now: 0, pc: 0 };
        match dcp.execute(Instruction { second: true, operation }, context).unwrap() {
            Outcome::Done([low, _]) => low,
            other => panic!("{other:?}"),
        }
    };
    write(&mut cp4, true, 1);
    write(&mut cp4, false, 2);
    assert_eq!([read(&mut cp4, true), read(&mut cp4, false), read(&mut cp5, true)], [1, 2, 2]);
    write(&mut cp5, true, 3);
    assert_eq!([read(&mut cp4, true), read(&mut cp4, false)], [1, 3]);
}

/// What the documents leave open stops the run.
#[test]
fn what_is_not_documented_is_refused() {
    let mut port = Port::new();
    let what = |result: Result<_, ComponentFault>| match result {
        Err(ComponentFault::Unsupported { what, .. }) => what,
        other => panic!("{other:?}"),
    };
    let nan = port.integer_read(|port| port.mcrr(9, 2, NAN_SINGLE, 0), true, false);
    assert_eq!(what(nan), "the conversion of a NaN to an integer");
    let version = port.flags_or_not(0, 0, false);
    assert_eq!(what(version), "the DCP's version, which RXVD reads into a register");
    let cdp = Operation::Cdp { opc1: 15, crd: 0, crn: 0, crm: 0, opc2: 0 };
    assert_eq!(what(port.ask(false, cdp).map(|values| values[0])), NO_SUCH);
}
