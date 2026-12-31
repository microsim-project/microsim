//! Tests of the PKA on a whole STM32U545: RM0456 rev 7 chapter 53.
//!
//! The core sleeps while the test reads and writes registers as a debugger
//! would. The numbers without a source are from a script of its own in Python,
//! which adds points by the textbook's affine formulas.

use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::{Fault, FindingKind, Lines};
use microsim_loader::{EM_ARM, elf_parse};
use num_bigint::BigUint;

use super::*;
use crate::rcc::u5::tests::refusal_of;
use crate::rcc::u5::{HSI48ON, reg as rcc};
use crate::stm32u545::{Config, Param, Standalone, device};
use crate::{rng, saes};

/// RM0456 rev 7 table 6.
const PKA: u32 = 0x420C_2000;
const RNG: u32 = 0x420C_0800;
const RCC: u32 = 0x4602_0C00;
/// RCC_AHB2RSTR1, section 11.8.22.
const AHB2RSTR1: u32 = 0x64;
const PKAEN: u32 = 1 << 19;
const RNG_BIT: u32 = 1 << 18;
const SAESEN: u32 = 1 << 20;
/// SHSION, section 11.8.1.
const SHSION: u32 = 1 << 14;

/// An RSA key of 512 bits, with the public exponent 65537, and a message.
const P: &str = "eccbd7d8dd561ef5e589c5fa00b165835fa8e9d2aa0a2f4242361f51ea43f395";
const Q: &str = "e87798f046ef7ff7338eb1282ff121aeb1cc13e26f67323ff08b0ba633ed0815";
const N: &str = "\
    d7075bd52745538377e036200d2805ab66b1150f0bc938cc110edfe2a1196d3e8f38d2779ca5d2bbc0e914e2ca\
    17069a0085ea67cfa1cdf4355ae5178720a339";
const PHI: &str = "\
    d7075bd52745538377e036200d2805ab66b1150f0bc938cc110edfe2a1196d3cb9f561ae786033cea7d09dc099\
    747f67ef10ecb2b6306c720299ba1f68efa790";
const D: &str = "\
    af2e3f92983bd29df8bba15cdb5b0fc3641640a1d1684ded72b83b8dd6d1703d5902a062138fcca53ff2a59293\
    726599b71a82bbd5d1fd87a4b6b8fb7df24101";
const DP: &str = "1aa1f69dea8f041e6df9a7edad6446619741bd42b7633bdb7cecef6adc29565d";
const DQ: &str = "5cf2d4f7dda50d696df7f3e5b9a5946e2131141249b0dd6aab672d353b35df31";
const QINV: &str = "cfe7d97693d399487b1e59f6f99ecef5c7f504f0523d8e042bea0eb4d9153a78";
const M: &str = "\
    7d7086c49ed61a8dda78648e9f9053eab7b5c37668d0ca01ba968233abaf32b414c7f134a48a01f337ddc70bfa\
    09ec4214d9b339d77d2f03e1ca6f07fceb5";
/// M to the power of 65537, and the inverse of M.
const C: &str = "\
    bcfae027595f6c0e7a7dcf370574e84fd20af0b1d391551a2fd7841b7c97a836aaf19bca828bb02f9f70f86719\
    524b22e2faa48940f36c503c47e820e9c6cf21";
const MINV: &str = "\
    acda6ab136375fb8156f58e2d07506900c54940fe943eff6350c569fc0ebdd14c020e106cc074b898cc00268cc\
    a1bad68f181341918d92f1aacd536db37cb8fe";

/// P-256: p, n, b and G.
const FP: &str = "ffffffff00000001000000000000000000000000ffffffffffffffffffffffff";
const O: &str = "ffffffff00000000ffffffffffffffffbce6faada7179e84f3b9cac2fc632551";
const B: &str = "5ac635d8aa3a93e7b3ebbd55769886bc651d06b0cc53b0f63bce3c3e27d2604b";
const GX: &str = "6b17d1f2e12c4247f8bce6e563a440f277037d812deb33a0f4a13945d898c296";
const GY: &str = "4fe342e2fe1a7f9b8ee7eb4a7c0f9e162bce33576b315ececbb6406837bf51f5";
/// RFC 6979 section A.2.5: the private and the public key, and k, the hash and
/// the signature of "sample" with SHA-256. RX and RY are kG.
const X: &str = "c9afa9d845ba75166b5c215767b1d6934e50c3db36e89b127b8a622b120f6721";
const UX: &str = "60fed4ba255a9d31c961eb74c6356d68c049b8923b61fa6ce669622e60f29fb6";
const UY: &str = "7903fe1008b8bc99a41ae9e95628bc64f2f1b20c2d7e9f5177a3c294d4462299";
const K: &str = "a6e3c57dd01abe90086538398355dd4c3b17aa873382b0f24d6129493d8aad60";
const Z: &str = "af2bdbe1aa9b6ec1e2ade1d694f41fc71a831d0268e9891562113d8a62add1bf";
const R: &str = "efd48b2aacb6a8fd1140dd9cd45e81d69d2c877b56aaf991c34d0ea84eaf3716";
const S: &str = "f7cb1c942d657c41d436c7a1b6e29f65f3e900dbb9aff4064dc4ab2f843acda8";
const RY: &str = "34a7e72c423213443152c82df94fe0f6851bf894fd91c64b19555346093ff492";
/// 7G + zU, G + U and 2G, for the public key U.
const TX: &str = "9e36f413b521638c55b1c69be2ef9ccb550f99d0e1b5872f21e59bf529f58302";
const TY: &str = "7816cac14549f0859debefd09bbd5e1e33af9df7698d35fee7fb0f5784b19cde";
const SX: &str = "15797ae57c574afdcfcd1fe48482512bf8134a0338f14e0374a542585477fd70";
const SY: &str = "296a96b3f5cf14e63952aa745f9249d3d5d5d8db94651a93070f53513dc15271";
const DX: &str = "7cf27b188d034f7e8a52380304b51ac3c08969e277f21b35a60b48fc47669978";
const DY: &str = "7775510db8ed040293d9ac69f7430dbba7dade63ce982299e04b79d227873d1";

/// The core sleeps.
const SLEEP: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
);

fn number(hex: &str) -> BigUint {
    BigUint::parse_bytes(hex.as_bytes(), 16).unwrap()
}

struct Bench {
    mcu: Standalone,
}

/// The chip after its reset, with the HSI48.
fn bare() -> Bench {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SLEEP, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.or(RCC + rcc::CR, HSI48ON).pass(100);
    b
}

/// The PKA with its clock and INITOK.
fn bench() -> Bench {
    let mut b = bare();
    b.or(RCC + rcc::AHB2ENR1, RNG_BIT | PKAEN).or(RNG + rng::reg::CR, rng::RNGEN).pass(20_000);
    b.set(reg::CR, EN).pass(INITIALIZATION);
    assert_eq!(b.read(reg::SR), INITOK);
    b
}

impl Bench {
    fn peek(&mut self, address: u32) -> u32 {
        self.mcu.read(address, Size::Word).unwrap()
    }

    #[track_caller]
    fn poke(&mut self, address: u32, value: u32) -> &mut Self {
        self.mcu.write(address, Size::Word, value).unwrap();
        self
    }

    fn or(&mut self, address: u32, bits: u32) -> &mut Self {
        let old = self.peek(address);
        self.poke(address, old | bits)
    }

    fn pass(&mut self, cycles: u64) -> &mut Self {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        assert_eq!(self.mcu.advance_to(end), Ok(Stop::Deadline));
        self
    }

    #[track_caller]
    fn read(&mut self, offset: u32) -> u32 {
        self.peek(PKA + offset)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.poke(PKA + offset, value)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(PKA + offset, Size::Word, value)
    }

    /// Write a number of `bits`, with the zeros after it.
    #[track_caller]
    fn operand(&mut self, at: u32, value: &BigUint, bits: u32) -> &mut Self {
        let mut digits = value.to_u32_digits();
        digits.resize(2 * bits.div_ceil(64) as usize + 2, 0);
        for (offset, digit) in (at..).step_by(4).zip(digits) {
            self.set(offset, digit);
        }
        self
    }

    /// Write lengths and other single words.
    #[track_caller]
    fn words(&mut self, words: &[(u32, u32)]) -> &mut Self {
        words.iter().for_each(|&(at, value)| _ = self.set(at, value));
        self
    }

    #[track_caller]
    fn operands(&mut self, bits: u32, operands: &[(u32, &str)]) -> &mut Self {
        operands.iter().for_each(|&(at, hex)| _ = self.operand(at, &number(hex), bits));
        self
    }

    /// The number of `bits` at `at`, which has its word of zeros.
    #[track_caller]
    fn number(&mut self, at: u32, bits: u32) -> BigUint {
        let count = 2 * bits.div_ceil(64);
        let digits = (0..count).map(|index| self.read(at + 4 * index)).collect();
        assert_eq!([0, 4].map(|half| self.read(at + 4 * count + half)), [0; 2]);
        BigUint::new(digits)
    }

    #[track_caller]
    fn gives(&mut self, bits: u32, results: &[(u32, &str)]) -> &mut Self {
        for &(at, hex) in results {
            assert_eq!(self.number(at, bits), number(hex), "{at:#x}");
        }
        self
    }

    /// Run the operation `mode`, which takes `cycles`.
    #[track_caller]
    fn run(&mut self, mode: u32, cycles: u64) -> &mut Self {
        self.set(reg::CR, mode << 8 | START | EN);
        assert_eq!(self.read(reg::CR), mode << 8 | EN);
        self.pass(cycles - 2);
        assert_eq!(self.read(reg::SR), INITOK | BUSY, "less than {cycles}");
        self.pass(3);
        assert_eq!(self.read(reg::SR), INITOK | PROCENDF, "more than {cycles}");
        self.set(reg::CLRFR, PROCENDF)
    }

    /// Have the operation `mode` refused as it starts.
    #[track_caller]
    fn refuses(&mut self, mode: u32, what: &'static str) {
        assert_eq!(self.write(reg::CR, mode << 8 | START | EN), refusal_of("PKA", what));
    }

    fn lines(&mut self) -> Lines {
        *self.mcu.chip.io.interrupts(self.mcu.cycles())
    }

    /// The operands of [`Base`]'s operations: P-256, and k times G.
    fn base(&mut self, k: &str) -> &mut Self {
        self.words(&[(0x400, 256), (0x408, 256), (0x410, 1)]);
        self.operands(256, &[(0x418, "3"), (0x520, B), (0x1088, FP), (0xF88, O)]);
        self.operands(256, &[(0x578, GX), (0x470, GY), (0x12A0, k)])
    }

    /// Those of a signature.
    fn signature(&mut self, k: &str) -> &mut Self {
        self.base(k).operands(256, &[(0xFE8, Z), (0xF28, X)])
    }

    /// Those of a verification.
    fn verification(&mut self) -> &mut Self {
        self.words(&[(0x408, 256), (0x468, 1), (0x4C8, 256)]);
        self.operands(256, &[(0x470, "3"), (0x4D0, FP), (0x678, GX), (0x6D0, GY)]);
        self.operands(256, &[(0x12F8, UX), (0x1350, UY), (0x10E0, R), (0xC68, S)]);
        self.operands(256, &[(0x13A8, Z), (0x1088, O)])
    }

    /// The curve and the two points of tables 517 and 518.
    fn points(&mut self, first: [&str; 3], second: [&str; 3]) -> &mut Self {
        self.words(&[(0x400, 256), (0x408, 256), (0x410, 1)]);
        self.operands(256, &[(0x418, "3"), (0x470, FP)]);
        for (at, [x, y, z]) in [(0x628, first), (0x730, second)] {
            self.operands(256, &[(at, x), (at + 0x58, y), (at + 0xB0, z)]);
        }
        self
    }
}

/// R² mod p for P-256 and R = 2^256.
const R2: &str = "4fffffffdfffffffffffffffefffffffbffffffff0000000000000003";
const OK: u32 = 0xD60D;

/// RM0456 rev 7 section 53.7.
#[test]
fn the_registers_keep_what_they_have() {
    let mut b = bare();
    b.or(RCC + rcc::AHB2ENR1, PKAEN);
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    for (offset, value, expected) in [
        (reg::CR, 0x003A_2400, 0x003A_2400),
        (reg::SR, 0xFFFF_FFFF, 0),
        (reg::CLRFR, 0x003A_0000, 0),
    ] {
        assert_eq!(b.set(offset, value).read(offset), expected, "{offset:#x}");
    }
    assert_eq!(b.write(reg::CR, 1 << 18), refusal_of("PKA", "a reserved bit of PKA_CR"));
    assert_eq!(b.write(reg::CLRFR, 1), refusal_of("PKA", "a reserved bit of PKA_CLRFR"));
    let narrow = b.mcu.read(PKA, Size::Byte);
    assert_eq!(narrow, refusal_of("PKA", "an access to the PKA that is not of a word"));
    assert!(b.mcu.read(PKA + 0xC, Size::Word).is_err());
}

/// RM0456 rev 7 section 53.3.3: after a reset the "PKA_RAM is cleared
/// automatically, taking 667 clock cycles. During this time the setting of bit
/// EN in PKA_CR register is ignored." The PKA has its clock from PKAEN on only.
#[test]
fn a_reset_clears_the_ram_in_667_cycles() {
    let mut b = bare();
    b.pass(2_000).or(RCC + rcc::AHB2ENR1, PKAEN);
    for _ in 0..2 {
        b.set(reg::CR, EN | MODE & 0x100).pass(664);
        assert_eq!(b.read(reg::CR), 0x100);
        // The RAM is in use meanwhile.
        assert_eq!((b.read(RAM), b.read(reg::SR)), (0, RAMERRF));
        assert_eq!(b.set(reg::CR, EN).read(reg::CR), 0);
        b.pass(4).set(reg::CLRFR, RAMERRF);
        for offset in [RAM, RAM_END - 4] {
            assert_eq!(b.read(offset), 0);
            assert_eq!(b.set(offset, 5).read(offset), 5);
        }
        assert_eq!(b.set(reg::CR, EN).read(reg::CR), EN);
        b.poke(RCC + AHB2RSTR1, PKAEN).poke(RCC + AHB2RSTR1, 0);
        assert_eq!(b.read(reg::CR), 0);
    }
}

/// RM0456 rev 7 section 53.7.2: "When RNG is not able to output proper random
/// numbers or when SAES is using the RNG bus, INITOK remains at 0." Without it
/// START does nothing.
#[test]
fn initok_needs_the_rng_and_an_idle_saes() {
    let mut b = bare();
    b.or(RCC + rcc::AHB2ENR1, PKAEN).pass(700).set(reg::CR, EN).pass(20_000);
    assert_eq!(b.read(reg::SR), 0);
    b.or(RCC + rcc::AHB2ENR1, RNG_BIT).pass(20_000);
    assert_eq!(b.set(reg::CR, 0x100 | START | EN).read(reg::SR), 0);
    b.or(RCC + rcc::AHB2ENR1, SAESEN).or(RNG + rng::reg::CR, rng::RNGEN).pass(20_000);
    assert_eq!(b.peek(0x420C_0C00 + saes::reg::SR), saes::BUSY);
    assert_eq!(b.read(reg::SR), 0);
    b.or(RCC + rcc::CR, SHSION).pass(2_000);
    assert_eq!(b.read(reg::SR), INITOK);
    // It is gone with EN, and takes its time again.
    assert_eq!(b.set(reg::CR, 0).read(reg::SR), 0);
    b.set(reg::CR, EN).pass(INITIALIZATION - 3);
    assert_eq!(b.read(reg::SR), 0);
    assert_eq!(b.pass(4).read(reg::SR), INITOK);
    let cr = b.peek(RNG + rng::reg::CR);
    b.poke(RNG + rng::reg::CR, cr & !rng::RNGEN).set(reg::CR, 0).set(reg::CR, EN).pass(1_000);
    assert_eq!(b.read(reg::SR), 0);
    b.poke(RNG + rng::reg::CR, cr).pass(1_000);
    assert_eq!(b.read(reg::SR), INITOK);
    // Nor does the RNG give any without its clock.
    let on = b.peek(RCC + rcc::AHB2ENR1);
    b.poke(RCC + rcc::AHB2ENR1, on & !RNG_BIT).set(reg::CR, 0).set(reg::CR, EN).pass(1_000);
    assert_eq!(b.read(reg::SR), 0);
}

/// RM0456 rev 7 section 53.7.2: INITOK follows EN, so clearing EN before it
/// rises calls it off, and another write with EN set does not put it off.
#[test]
fn initok_follows_the_first_write_of_en() {
    // An RNG that is on has no numbers at once.
    let mut b = bare();
    b.or(RCC + rcc::AHB2ENR1, RNG_BIT | PKAEN).pass(700).set(reg::CR, EN).pass(INITIALIZATION);
    b.or(RNG + rng::reg::CR, rng::RNGEN).pass(100);
    assert_eq!(b.read(reg::SR), 0);
    assert_eq!(b.pass(20_000).read(reg::SR), INITOK);
    b.set(reg::CR, 0).set(reg::CR, EN).pass(INITIALIZATION / 2).set(reg::CR, 0);
    assert_eq!(b.pass(INITIALIZATION).read(reg::SR), 0);
    b.set(reg::CR, EN).pass(INITIALIZATION / 2).set(reg::CR, 0x100 | EN);
    assert_eq!(b.pass(INITIALIZATION / 2 + 2).read(reg::SR), INITOK);
}

/// RM0456 rev 7 section 53.3.3: a reset clears the RAM and stops everything,
/// so that the PKA no longer needs its clock.
#[test]
fn a_reset_ends_an_operation() {
    let mut b = bench();
    b.words(&[(0x408, 256)]).operands(256, &[(0x1088, FP)]).set(reg::CR, 0x0100 | START | EN);
    b.pass(100).poke(RCC + AHB2RSTR1, PKAEN).poke(RCC + AHB2RSTR1, 0);
    let on = b.peek(RCC + rcc::AHB2ENR1);
    b.poke(RCC + rcc::AHB2ENR1, on & !PKAEN).pass(1_000).poke(RCC + rcc::AHB2ENR1, on);
    b.pass(700);
    assert_eq!([b.read(reg::SR), b.read(0x408)], [0, 0]);
}

/// RM0456 rev 7 table 507: the product takes "2xROS", two operands with the
/// words of zeros of both.
#[test]
fn a_product_has_two_words_of_zeros() {
    let mut b = bench();
    b.words(&[(0x408, 64)]).operands(64, &[(0xA50, "3"), (0xC68, "4")]);
    for index in 0..9 {
        b.set(0xE78 + 4 * index, 9);
    }
    b.run(0x0B, times::multiplication(64));
    let words = [0, 1, 2, 3, 4, 5, 6, 7, 8].map(|index| b.read(0xE78 + 4 * index));
    assert_eq!(words, [12, 0, 0, 0, 0, 0, 0, 0, 9]);
}

/// RM0456 rev 7 table 513: r is x modulo n, which matters where x is not
/// smaller. That is so for 31 times (0, 198) on y² = x³ - 3x + 11 over the
/// integers mod 509, which has 467 points. The 9 bits of its p are the fewest:
/// "8 < value" (table 512).
#[test]
fn r_is_reduced_by_the_order() {
    let mut b = bench();
    b.words(&[(0x400, 9), (0x408, 9), (0x410, 1)]);
    b.operands(9, &[(0x418, "3"), (0x520, "b"), (0x1088, "1fd"), (0xF88, "1d3")]);
    b.operands(9, &[(0x578, "0"), (0x470, "c6"), (0x12A0, "1f"), (0xFE8, "4d"), (0xF28, "5")]);
    b.run(0x24, times::sign(9)).gives(9, &[(0x730, "15"), (0x788, "24")]);
    b.gives(9, &[(0x1400, "1e8"), (0x1458, "1e7")]);
    assert_eq!(b.read(0xFE0), OK);
}

/// RM0456 rev 7 tables 497 to 499 and 503 to 508.
#[test]
fn the_integer_operations_give_their_results() {
    let mut b = bench();
    b.words(&[(0x408, 512)]).operands(512, &[(0xA50, M), (0xC68, C), (0x1088, N)]);
    let [m, c, n] = [M, C, N].map(number);
    for (mode, expected) in
        [(0x0E, (&m + &c) % &n), (0x0F, &m + &n - &c), (0x0B, &m * &c), (0x09, &m + &c)]
    {
        let cycles = if mode == 0x0B { times::multiplication(512) } else { times::addition(512) };
        b.run(mode, cycles);
        assert_eq!(
            b.number(0xE78, if mode == 0x0B { 1024 + 64 } else { 512 + 64 * u32::from(mode == 9) }),
            expected,
            "{mode:#x}"
        );
    }
    for (first, second, code) in [(M, C, 0x916A), (C, M, 0x7AF8), (C, C, 0xED2C)] {
        b.operands(512, &[(0xA50, first), (0xC68, second)]).run(0x0C, times::addition(512));
        assert_eq!([b.read(0xE78), b.read(0xE7C)], [code, 0]);
    }
    b.operands(512, &[(0xA50, M), (0xC68, N)]).run(0x08, times::to_affine(512));
    b.gives(512, &[(0xE78, MINV)]);
    b.words(&[(0x400, 512), (0x408, 256)]).operands(256, &[(0xC68, P)]);
    b.run(0x0D, times::multiplication(512));
    assert_eq!(b.number(0xE78, 256), m % number(P));
}

/// RM0456 rev 7 section 53.4.10: a difference below 0 has the "32-bit word
/// following the most significant word" as 0xFFFF FFFF.
#[test]
fn a_negative_difference_is_in_twos_complement() {
    for (bits, expected) in [
        (32, [0xFFFF_FFFE, 0xFFFF_FFFF, 0, 0]),
        (40, [0xFFFF_FFFE, 0xFFFF_FFFF, 0xFFFF_FFFF, 0]),
        (64, [0xFFFF_FFFE, 0xFFFF_FFFF, 0xFFFF_FFFF, 0]),
    ] {
        let mut b = bench();
        b.words(&[(0x408, bits)]).operands(bits, &[(0xA50, "3"), (0xC68, "5")]);
        b.run(0x0A, times::addition(bits));
        assert_eq!([0, 4, 8, 12].map(|half| b.read(0xE78 + half)), expected, "{bits}");
        b.operands(bits, &[(0xA50, "5"), (0xC68, "3")]).run(0x0A, times::addition(bits));
        b.gives(bits, &[(0xE78, "2")]);
    }
}

/// RM0456 rev 7 section 53.4.5: a value times R² is in the Montgomery domain,
/// and one in the domain times one that is not is their product. Table 496 has
/// the parameter, for which R = 2^256 with a modulus of 256 bits.
#[test]
fn the_montgomery_domain_multiplies() {
    let mut b = bench();
    b.words(&[(0x408, 256)]).operands(256, &[(0x1088, FP)]).run(0x01, 8_710);
    b.gives(256, &[(0x620, R2)]).operands(256, &[(0xA50, GX), (0xC68, R2)]);
    b.run(0x10, times::multiplication(256));
    let ar = b.number(0xE78, 256);
    assert_eq!(ar, (number(GX) << 256) % number(FP));
    b.operand(0xA50, &ar, 256).operands(256, &[(0xC68, GY)]).run(0x10, times::multiplication(256));
    assert_eq!(b.number(0xE78, 256), number(GX) * number(GY) % number(FP));
}

/// RM0456 rev 7 tables 500 and 501: the normal mode leaves the Montgomery
/// parameter, which the fast mode needs. The base is an output too, of which
/// the manual does not say more.
#[test]
fn an_exponentiation_encrypts() {
    let mut b = bench();
    b.words(&[(0x400, 17), (0x408, 512)]).operands(512, &[(0xC68, M), (0x1088, N)]);
    b.operands(17, &[(0xE78, "10001")]);
    let fast = times::exponentiation(512, 17, 2);
    b.run(0x00, fast + times::montgomery_parameter(512)).gives(512, &[(0x838, C)]);
    let r2 = (BigUint::from(1_u32) << 1024) % number(N);
    assert_eq!(b.number(0x620, 512), r2);
    let what = "a word of the PKA's RAM whose content is not known, as an operation was aborted \
                or used it, or a Stop mode switched the RAM off";
    assert_eq!(b.mcu.read(PKA + 0xC68, Size::Word), refusal_of("PKA", what));
    b.refuses(0x02, what);
    b.operands(512, &[(0xC68, M), (0x838, "0")]).run(0x02, fast).gives(512, &[(0x838, C)]);
    b.operands(512, &[(0xC68, M), (0x620, "1")]);
    b.refuses(0x02, "a Montgomery parameter in the PKA's RAM that is not that of the modulus");
}

/// RM0456 rev 7 tables 502 and 509. The protected mode clears the RAM but for
/// its results (section 53.3.4).
#[test]
fn both_private_exponentiations_decrypt() {
    let mut b = bench();
    b.words(&[(0x400, 512), (0x408, 512)]).operands(512, &[(0x16C8, C), (0x14B8, D)]);
    b.operands(512, &[(0x838, N), (0xC68, PHI)]).run(0x03, 9_958_000 / 4);
    b.gives(512, &[(0x838, M), (0x14B8, "0"), (0x16C8, "0"), (0xC68, "0")]);
    assert_eq!(b.read(0x1298), OK);

    b.words(&[(0x408, 512)]).operands(512, &[(0x12A0, C)]);
    b.operands(256, &[(0x730, DP), (0xE78, DQ), (0x948, QINV), (0xB60, P), (0x1088, Q)]);
    b.run(0x07, 1_775_000 / 4).gives(512, &[(0x838, M), (0x12A0, C)]);
}

/// A phi that is not that of the modulus gives another result, as the PKA hides
/// the exponent with it. So does an order of a curve.
#[test]
fn a_wrong_phi_or_order_gives_a_wrong_result() {
    let mut b = bench();
    b.words(&[(0x400, 512), (0x408, 512)]).operands(512, &[(0x16C8, C), (0x14B8, D)]);
    b.operands(512, &[(0x838, N), (0xC68, M)]).run(0x03, 9_958_000 / 4);
    assert_ne!(b.number(0x838, 512), number(M));
    b.base(K).operands(256, &[(0xF88, FP)]).run(0x20, 3_083_000);
    assert_ne!(b.number(0x578, 256), number(R));
}

/// RM0456 rev 7 table 511, and section 53.3.4: the secrets "are automatically
/// erased". The times are those of table 522.
#[test]
fn a_scalar_multiplication_gives_the_point() {
    let mut b = bench();
    b.base(K).run(0x20, 3_083_000).gives(256, &[(0x578, R), (0x5D0, RY), (0x12A0, "0")]);
    assert_eq!(b.read(0x680), OK);
    // Section 53.5.1: a may be p - 3 too.
    let a = format!("{:x}", number(FP) - 3_u32);
    b.base(K).words(&[(0x410, 0)]).operands(256, &[(0x418, &a)]).run(0x20, 3_083_000);
    b.gives(256, &[(0x578, R)]);
}

/// RM0456 rev 7 section 53.4.15: with k = 0 the result is "a point at infinity
/// (0, 0) if curve parameter b is nonzero, (0, 1) otherwise".
///
/// The manual does not say which error code comes with it. The PKA driver of
/// embassy-stm32 has it that the "engine reports the point at infinity as an
/// error".
// TODO: measure on hardware.
#[test]
fn no_multiple_is_the_point_at_infinity() {
    let mut b = bench();
    b.base("0").run(0x20, 3_083_000).gives(256, &[(0x578, "0"), (0x5D0, "0")]);
    assert_eq!(b.read(0x680), 0xCBC9);
    // y² = x³ + x over the integers mod 1019, with the point (0, 0) of order 2.
    b.words(&[(0x400, 10), (0x408, 10), (0x410, 0)]);
    b.operands(10, &[(0x418, "1"), (0x520, "0"), (0x1088, "3fb"), (0xF88, "2")]);
    b.operands(10, &[(0x578, "0"), (0x470, "0"), (0x12A0, "0")]);
    b.run(0x20, times::scalar_multiplication(10)).gives(10, &[(0x578, "0"), (0x5D0, "1")]);
}

/// RFC 6979 section A.2.5, by RM0456 rev 7 tables 512 to 514. The times are
/// those of table 523.
#[test]
fn a_signature_is_that_of_the_rfc() {
    let mut b = bench();
    b.signature(K).run(0x24, 2_744_000).gives(256, &[(0x730, R), (0x788, S)]);
    b.gives(256, &[(0x1400, R), (0x1458, RY), (0xF28, "0"), (0x12A0, "0")]);
    assert_eq!(b.read(0xFE0), OK);
}

/// RM0456 rev 7 table 513: 0xA3B7 for r = 0, and 0xF946 for s = 0, which a hash
/// of -rd has.
#[test]
fn a_signature_without_r_or_s_is_an_error() {
    let mut b = bench();
    b.signature("0").run(0x24, 2_744_000).gives(256, &[(0x730, "0"), (0x788, "0")]);
    assert_eq!(b.read(0xFE0), 0xA3B7);
    let n = number(O);
    let z = &n - number(R) * number(X) % &n;
    b.signature(K).operand(0xFE8, &z, 256).run(0x24, 2_744_000);
    b.gives(256, &[(0x730, "0"), (0x788, "0")]);
    assert_eq!(b.read(0xFE0), 0xF946);
    // x is 0 in y² = x³ + 1 over the integers mod 1013, for the point (0, 1).
    b.words(&[(0x400, 10), (0x408, 10), (0x410, 0)]);
    b.operands(10, &[(0x418, "0"), (0x520, "1"), (0x1088, "3f5"), (0xF88, "3")]);
    b.operands(10, &[(0x578, "0"), (0x470, "1"), (0x12A0, "1"), (0xFE8, "1"), (0xF28, "1")]);
    b.run(0x24, times::sign(10));
    assert_eq!(b.read(0xFE0), 0xA3B7);
}

/// RM0456 rev 7 tables 515, 516 and 524.
#[test]
fn a_verification_tells_a_signature_from_another() {
    let mut b = bench();
    b.verification().run(0x26, 2_938_000).gives(256, &[(0x578, R)]);
    assert_eq!(b.read(0x5D0), OK);
    b.verification().operands(256, &[(0x13A8, X)]).run(0x26, 2_938_000);
    assert_eq!(b.read(0x5D0), 0xA3B7);
    assert_ne!(b.number(0x578, 256), number(R));
    b.verification().operands(256, &[(0x10E0, "0")]);
    b.refuses(0x26, "an operand of the PKA that is 0, which the operation does not take");
    b.verification().operands(256, &[(0xC68, O)]);
    b.refuses(0x26, "an operand of the PKA that is not smaller than its modulus");
}

/// RM0456 rev 7 tables 510 and 528.
#[test]
fn a_point_is_on_the_curve_or_not() {
    let mut b = bench();
    b.words(&[(0x408, 256), (0x410, 1)]);
    b.operands(256, &[(0x418, "3"), (0x520, B), (0x470, FP), (0x4C8, R2)]);
    for (x, y, code) in
        [(GX, GY, OK), (UX, UY, OK), (GX, UY, 0xA3B7), (FP, GY, 0xF946), (GX, FP, 0xF946)]
    {
        b.operands(256, &[(0x578, x), (0x5D0, y)]).run(0x28, 6_100);
        assert_eq!([b.read(0x680), b.read(0x684)], [code, 0]);
    }
    b.operands(256, &[(0x4C8, "1")]);
    b.refuses(0x28, "a Montgomery parameter in the PKA's RAM that is not that of the modulus");
}

/// RM0456 rev 7 tables 517 and 527: the sum is in Jacobian coordinates, in
/// which (x, y) = (X / Z², Y / Z³). It is complete: the points may be the same,
/// opposite or at infinity.
#[test]
fn a_complete_addition_adds_any_two_points() {
    let p = number(FP);
    let minus = format!("{:x}", &p - number(GY));
    // G with a Z of 2.
    let doubled = [
        format!("{:x}", number(GX) * 4_u32 % &p),
        format!("{:x}", number(GY) * 8_u32 % &p),
        "2".to_owned(),
    ];
    let [x, y, z] = &doubled;
    let g = [GX, GY, "1"];
    let nothing = ["1", "1", "0"];
    for (first, second, expected) in [
        (g, [UX, UY, "1"], Some([SX, SY])),
        ([x, y, z], [UX, UY, "1"], Some([SX, SY])),
        ([UX, UY, "1"], [x, y, z], Some([SX, SY])),
        (g, g, Some([DX, DY])),
        ([x, y, z], g, Some([DX, DY])),
        (g, nothing, Some([GX, GY])),
        (nothing, g, Some([GX, GY])),
        (g, [GX, &minus, "1"], None),
        (nothing, nothing, None),
    ] {
        let mut b = bench();
        b.points(first, second).run(0x23, 18_000);
        let [x, y, z] = [0xD60, 0xDB8, 0xE10].map(|at| b.number(at, 256));
        let affine = z.modinv(&p).map(|inverse| {
            let square = &inverse * &inverse % &p;
            [x * &square % &p, y * square * inverse % &p]
        });
        assert_eq!(affine, expected.map(|point| point.map(number)));
    }
}

/// RM0456 rev 7 tables 518 and 525. At infinity the "resulting coordinate
/// equals to (0, 0)".
#[test]
fn a_double_base_ladder_adds_two_multiples() {
    let mut b = bench();
    b.points([GX, GY, "1"], [UX, UY, "1"]).operands(256, &[(0x520, "7"), (0x578, Z)]);
    b.run(0x27, 2_768_000).gives(256, &[(0x578, TX), (0x5D0, TY)]);
    assert_eq!(b.read(0x520), OK);
    let minus = format!("{:x}", number(FP) - number(GY));
    b.points([GX, GY, "1"], [GX, &minus, "1"]).operands(256, &[(0x520, "7"), (0x578, "7")]);
    b.run(0x27, 2_768_000).gives(256, &[(0x578, "0"), (0x5D0, "0")]);
    assert_eq!(b.read(0x520), 0xA3B7);
    for (k, m) in [("0", "7"), ("7", "0")] {
        b.operands(256, &[(0x520, k), (0x578, m)]);
        b.refuses(0x27, "an operand of the PKA that is 0, which the operation does not take");
    }
}

/// RM0456 rev 7 tables 519 and 526: this one is of homogeneous coordinates, in
/// which (x, y) = (X / Z, Y / Z).
#[test]
fn a_projective_point_becomes_affine() {
    let p = number(FP);
    let mut b = bench();
    b.words(&[(0x408, 256)]).operands(256, &[(0x470, FP), (0x4C8, R2), (0xE10, "5")]);
    b.operand(0xD60, &(number(GX) * 5_u32 % &p), 256);
    b.operand(0xDB8, &(number(GY) * 5_u32 % &p), 256).run(0x2F, 148_300);
    b.gives(256, &[(0x578, GX), (0x5D0, GY)]);
    assert_eq!(b.read(0x680), OK);
    b.operands(256, &[(0xE10, "0")]).run(0x2F, 148_300);
    b.gives(256, &[(0x578, "0"), (0x5D0, "0")]);
    assert_eq!(b.read(0x680), 0xA3B7);
    b.operands(256, &[(0x4C8, "1")]);
    b.refuses(0x2F, "a Montgomery parameter in the PKA's RAM that is not that of the modulus");
}

/// RM0456 rev 7 table 521: the exponents 3, 17 and 2^16 + 1, and one as long as
/// the modulus, half of whose bits are set. The model is within 2 % of them.
#[test]
fn an_exponentiation_takes_the_time_of_the_table() {
    let near = |cycles: u64, table: u64| {
        assert!(cycles.abs_diff(table) * 50 <= table, "{cycles} for {table}");
    };
    for (bits, normal, fast) in [
        (1024, [124_600, 135_700, 180_000, 5_850_000], [22_700, 33_800, 78_200, 5_748_000]),
        (2048, [491_000, 531_400, 693_700, 42_240_000], [82_000, 122_500, 284_700, 41_832_000]),
        (
            3072,
            [684_000, 772_400, 1_126_200, 136_830_000],
            [178_000, 266_500, 620_400, 136_325_000],
        ),
        (
            4096,
            [1_133_200, 1_288_000, 1_907_200, 316_000_000],
            [311_000, 465_800, 1_085_000, 315_226_000],
        ),
    ] {
        let exponents = [(2, 2), (5, 2), (17, 2), (bits, u64::from(bits) / 2)];
        for (((length, ones), normal), fast) in exponents.into_iter().zip(normal).zip(fast) {
            let cycles = times::exponentiation(bits, length, ones);
            near(cycles, fast);
            near(cycles + times::montgomery_parameter(bits), normal);
        }
    }
    assert_eq!(times::protected_exponentiation(2048, 2048), 63_886_000);
    assert_eq!(times::protected_exponentiation(2048, 1024), 31_943_000);
    assert_eq!(times::crt(3072), 36_886_000);
}

/// RM0456 rev 7 tables 522 to 529 at some of their lengths, and between them.
#[test]
fn the_times_follow_the_tables() {
    for (time, bits, cycles) in [
        (times::scalar_multiplication as fn(u32) -> u64, 192, 1_590_000),
        (times::scalar_multiplication, 640, 31_826_000),
        (times::sign, 384, 7_184_000),
        (times::verify, 521, 19_254_000),
        (times::ladder, 160, 967_000),
        (times::to_affine, 512, 838_400),
        (times::complete_addition, 640, 89_000),
        (times::point_check, 512, 17_200),
        (times::montgomery_parameter, 4096, 822_000),
        (times::point_check, 224, 5_150),
        (times::point_check, 640, 23_500),
        (times::point_check, 80, 850),
    ] {
        assert_eq!(time(bits), cycles, "{bits}");
    }
}

/// RM0456 rev 7 section 53.3.7: a RAM access during an operation sets RAMERRF,
/// and "While the flag is set, reads form the PKA RAM return 0 and writes are
/// ignored". One outside the RAM sets ADDRERRF.
#[test]
fn a_wrong_access_to_the_ram_is_an_error() {
    let mut b = bench();
    b.words(&[(0x408, 64)]).operands(64, &[(0xA50, "3"), (0xC68, "4"), (0x500, "9")]);
    b.set(reg::CR, 0x0900 | START | EN).set(0xA50, 5);
    assert_eq!(b.read(reg::SR), INITOK | BUSY | RAMERRF);
    b.pass(100);
    assert_eq!((b.read(0x500), b.read(reg::SR)), (0, INITOK | PROCENDF | RAMERRF));
    b.set(0x500, 1).set(reg::CLRFR, PROCENDF | RAMERRF);
    assert_eq!([0x500, 0xA50, 0xE78].map(|at| b.read(at)), [9, 3, 7]);
    assert_eq!(b.read(reg::SR), INITOK);
    // "RAM size is 5336 bytes".
    assert_eq!(b.set(0x400 + 5332, 7).read(0x400 + 5332), 7);
    assert_eq!(b.read(reg::SR), INITOK);
    assert_eq!((b.read(0x400 + 5336), b.read(reg::SR)), (0, INITOK | ADDRERRF));
    b.set(reg::CLRFR, ADDRERRF).set(0x1FFC, 1);
    assert_eq!(b.read(reg::SR), INITOK | ADDRERRF);
}

/// RM0456 rev 7 sections 53.3.4, 53.3.7 and 53.7.1: a MODE that is not listed
/// is ignored and sets OPERRF with EN set, and nothing starts until that is
/// cleared.
#[test]
fn an_unknown_operation_is_an_error() {
    let mut b = bench();
    b.words(&[(0x408, 64)]).set(reg::CR, 0x0900 | EN);
    assert_eq!(b.set(reg::CR, 0x0400 | START | EN).read(reg::CR), 0x0900 | EN);
    assert_eq!(b.read(reg::SR), INITOK | OPERRF);
    assert_eq!(b.set(reg::CR, 0x0A00 | START | EN).read(reg::CR), 0x0900 | EN);
    assert_eq!(b.read(reg::SR), INITOK | OPERRF);
    b.set(reg::CLRFR, OPERRF).run(0x0A, times::addition(64));
    // Without EN it is taken, and is an error with EN only.
    b.set(reg::CR, 0x0400);
    assert_eq!((b.read(reg::CR), b.read(reg::SR)), (0x0400, 0));
    assert_eq!(b.set(reg::CR, 0x0400 | EN).read(reg::SR), OPERRF);
    for mode in 0..64 {
        let listed = [0x20, 0x23, 0x24, 0x26, 0x27, 0x28, 0x2F].contains(&mode)
            || mode <= 0x10 && !(4..=6).contains(&mode);
        assert_eq!(Operation::from_mode(mode).is_some(), listed, "{mode:#x}");
    }
}

/// RM0456 rev 7 table 530, and table 186 for the number 97.
#[test]
fn each_flag_requests_the_interrupt_with_its_enable_bit() {
    let mut b = bench();
    b.words(&[(0x408, 64)]).set(reg::CR, 0x0900 | START | EN).read(RAM);
    b.pass(100).read(0x1FFC);
    b.set(reg::CR, 0x0400 | EN);
    assert_eq!(b.read(reg::SR), INITOK | FLAGS);
    assert_eq!(b.lines(), Lines::NONE);
    for flag in [PROCENDF, RAMERRF, ADDRERRF, OPERRF] {
        b.set(reg::CR, flag | EN);
        assert_eq!(b.lines(), Lines::line(97));
        b.set(reg::CLRFR, flag);
        assert_eq!(b.lines(), Lines::NONE);
    }
    // The end of an operation requests it by itself.
    b.set(reg::CR, 0x0900 | PROCENDF | START | EN).pass(100);
    assert_eq!(b.lines(), Lines::line(97));
}

/// RM0456 rev 7 section 53.7.1: "START is ignored if PKA is busy."
#[test]
fn a_second_start_changes_nothing() {
    let mut b = bench();
    b.words(&[(0x408, 256)]).operands(256, &[(0x1088, FP)]).set(reg::CR, 0x0100 | START | EN);
    b.pass(8_000).set(reg::CR, 0x0100 | START | EN).pass(720);
    assert_eq!(b.read(reg::SR), INITOK | PROCENDF);
}

/// RM0456 rev 7 section 53.3.6: clearing EN aborts an operation. "In this case,
/// the content of the PKA memory is not guaranteed", but for the protected
/// operations "the PKA memory is cleared after abort, making the memory
/// unavailable for 667 cycles".
#[test]
fn clearing_en_aborts_an_operation() {
    let mut b = bench();
    b.verification().set(reg::CR, 0x2600 | START | EN).pass(10);
    assert_eq!(b.set(reg::CR, 0).pass(3_000_000).read(reg::SR), 0);
    let what = "a word of the PKA's RAM whose content is not known, as an operation was aborted \
                or used it, or a Stop mode switched the RAM off";
    assert_eq!(b.mcu.read(PKA + 0x12F8, Size::Word), refusal_of("PKA", what));
    assert_eq!(b.set(0x12F8, 5).read(0x12F8), 5);

    let mut b = bench();
    b.signature(K).set(reg::CR, 0x2400 | START | EN).pass(10);
    let what = "a write of PKA_CR during a protected operation that leaves EN set";
    assert_eq!(b.write(reg::CR, 0x2400 | EN), refusal_of("PKA", what));
    b.set(reg::CR, 0).pass(660);
    assert_eq!(b.set(reg::CR, EN).read(reg::CR), 0);
    b.pass(10);
    assert_eq!(b.set(reg::CR, EN).read(reg::CR), EN);
    b.gives(256, &[(0xF28, "0"), (0x12A0, "0")]);
    // It has to be initialized again.
    assert_eq!(b.read(reg::SR), 0);
    // An idle PKA keeps its RAM.
    let mut b = bench();
    b.set(0x500, 9).set(reg::CR, 0);
    assert_eq!(b.read(0x500), 9);
}

/// RM0456 rev 7 section 53.4.1: "ensure that all input parameters to the PKA
/// are valid and consistent, as the PKA assumes their correctness".
#[test]
fn operands_that_the_tables_rule_out_are_refused() {
    let length = "a length in the PKA's RAM that is 0 or too large for the operation";
    let mut b = bench();
    b.refuses(0x01, length);
    b.words(&[(0x408, 4161)]).refuses(0x01, length);
    b.words(&[(0x408, 512)]).refuses(0x01, "a modulus of 0 or 1 in the PKA's RAM");
    let even = "an even modulus in the PKA's RAM, for an operation that needs an odd one";
    b.operands(512, &[(0x1088, PHI)]).refuses(0x01, even);
    b.operands(512, &[(0x1088, N), (0xA50, N)]);
    let large = "an operand of the PKA that is not smaller than its modulus";
    b.refuses(0x0E, large);
    b.set(0x1088 + 64, 1);
    b.refuses(0x01, "an operand in the PKA's RAM without a word of zeros after it");
    // ST's HAL leaves the upper half of that word with an odd number of words.
    b.set(0x1088 + 64, 0).set(0x1088 + 68, 1).run(0x01, times::montgomery_parameter(512));
    b.words(&[(0x408, 500)]);
    b.refuses(0x01, "an operand in the PKA's RAM that is longer than its length there");
    b.words(&[(0x408, 256)]).operands(256, &[(0xC68, P), (0xA50, "0")]);
    b.refuses(0x08, "a number for the PKA to invert that has no inverse");

    b.words(&[(0x408, 8)]);
    let short = "a length of a curve's modulus of 8 bits or less in the PKA's RAM";
    b.refuses(0x28, short);
    b.words(&[(0x408, 641)]).refuses(0x28, length);
    b.base(K).words(&[(0x410, 2)]);
    b.refuses(0x20, "a sign of a curve's a in the PKA's RAM that is neither 0 nor 1");
    b.base(O).refuses(0x20, large);
    let off = "a protected operation of the PKA with a point that is not on the curve, which is a \
               tamper event";
    b.base(K).operands(256, &[(0x470, GX)]).refuses(0x20, off);
    let zero = "an operand of the PKA that is 0, which the operation does not take";
    b.signature(K).operands(256, &[(0xF28, "0")]).refuses(0x24, zero);
    b.words(&[(0x408, 512)]).operands(512, &[(0x12A0, "0")]);
    b.operands(256, &[(0x730, DP), (0xE78, DQ), (0x948, QINV), (0xB60, P), (0x1088, Q)]);
    b.refuses(0x07, zero);
}

/// Without PKAEN an operation stands still, which is a finding, and goes on
/// from there.
#[test]
fn an_operation_needs_the_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.words(&[(0x408, 256)]).operands(256, &[(0x1088, FP)]).set(reg::CR, 0x0100 | START | EN);
    b.pass(4_000);
    let on = b.peek(RCC + rcc::AHB2ENR1);
    b.poke(RCC + rcc::AHB2ENR1, on & !PKAEN).pass(10_000).poke(RCC + rcc::AHB2ENR1, on);
    assert_eq!(b.read(reg::SR), INITOK | BUSY);
    b.pass(4_690);
    assert_eq!(b.read(reg::SR), INITOK | BUSY);
    assert_eq!(b.pass(30).read(reg::SR), INITOK | PROCENDF);
}

/// Go into Stop 0 mode, or into Sleep mode, once the test has set a word to the
/// value for the SCR.
const STOP: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r2, =0xE000ED10     @ SCR
        ldr r5, =0x20000100
    wait:
        ldr r4, [r5]
        cmp r4, #0
        beq wait
        str r4, [r2]
        wfi
        b .
    "
);

/// RM0456 rev 7 section 53.3.6 has nothing on Stop mode, so the model has it
/// during an operation as a fault. Sleep mode leaves the PKA its clock.
#[test]
fn stop_mode_during_an_operation_is_refused() {
    let what = "Stop mode during an operation of the PKA";
    let goes_on = Ok(Stop::Deadline);
    // SLEEPDEEP, and SEVONPEND, which does nothing here.
    for (start, scr, expected) in
        [(START, 4, refusal_of("PKA", what)), (0, 4, goes_on.clone()), (START, 16, goes_on)]
    {
        let mut b = bench();
        b.words(&[(0x408, 256)]).operands(256, &[(0x1088, FP)]);
        b.poke(RNG + rng::reg::CR, 0x0080_0D00).pass(20_000);
        b.mcu.load(&elf_parse(STOP, EM_ARM).unwrap()).unwrap();
        b.set(reg::CR, 0x0100 | start | EN).poke(0x2000_0100, scr);
        let end = b.mcu.time_of_cycle(b.mcu.cycles() + 400);
        assert_eq!(b.mcu.advance_to(end), expected);
    }
}
