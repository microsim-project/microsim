//! The hash and AES engine of the LPC55S69 against the user manual, UM11126 rev
//! 2.8 sections 47.12 to 47.14, and the examples of FIPS 180-4, FIPS 197 and
//! NIST SP 800-38A.

use microsim_asm::thumb_asm;
use microsim_core::sim::Time;

use crate::bench::{Bench, SYSCON};
use crate::dma::{CFGVALID, DMA0, ENABLESET, FROM, SRCINC, WORDS};

const PRESETCTRLSET2: u32 = SYSCON + 0x128;
const PRESETCTRLCLR2: u32 = SYSCON + 0x148;
const AHBCLKCTRLSET2: u32 = SYSCON + 0x228;
const AHBCLKCTRLCLR2: u32 = SYSCON + 0x248;
const HASH_BIT: u32 = 1 << 18;
/// The engine's interrupt (table 8).
const IRQ: u32 = 54;

pub const HASHCRYPT: u32 = 0x400A_4000;
pub const CTRL: u32 = HASHCRYPT;
pub const STATUS: u32 = HASHCRYPT + 0x04;
const INTENSET: u32 = HASHCRYPT + 0x08;
const INTENCLR: u32 = HASHCRYPT + 0x0C;
pub const MEMCTRL: u32 = HASHCRYPT + 0x10;
pub const MEMADDR: u32 = HASHCRYPT + 0x14;
const INDATA: u32 = HASHCRYPT + 0x20;
const DIGEST0: u32 = HASHCRYPT + 0x40;
const CRYPTCFG: u32 = HASHCRYPT + 0x80;
const CONFIG: u32 = HASHCRYPT + 0x84;
const LOCK: u32 = HASHCRYPT + 0x8C;
const MASK0: u32 = HASHCRYPT + 0x90;

/// CTRL (table 983).
const SHA1: u32 = 1;
pub const SHA256: u32 = 2;
const AES: u32 = 4;
pub const NEW_HASH: u32 = 1 << 4;
const DMA_I: u32 = 1 << 8;
const HASHSWPB: u32 = 1 << 12;
/// STATUS (table 984).
const WAITING: u32 = 1;
const DIGEST: u32 = 2;
pub const ERROR: u32 = 4;
const NEEDKEY: u32 = 1 << 4;
const NEEDIV: u32 = 1 << 5;
/// CRYPTCFG (table 1005): big-endian blocks in memory, as `fsl_hashcrypt.c` has
/// them.
const BIG_ENDIAN: u32 = 0xF;
const MSW1ST_OUT: u32 = 1;
const MSW1ST: u32 = 1 << 3;
const CBC: u32 = 1 << 4;
const CTR: u32 = 2 << 4;
const AESDECRYPT: u32 = 1 << 6;
const AESSECRET: u32 = 1 << 7;
const AES192: u32 = 1 << 8;
const AES256: u32 = 2 << 8;
const AESCTRPOS_AT: u32 = 10;
const STREAMLAST: u32 = 1 << 16;

const SHA1_ABC: [u32; 5] = [0xA999_3E36, 0x4706_816A, 0xBA3E_2571, 0x7850_C26C, 0x9CD0_D89D];
const SHA256_ABC: [u32; 8] = [
    0xBA78_16BF,
    0x8F01_CFEA,
    0x4141_40DE,
    0x5DAE_2223,
    0xB003_61A3,
    0x9617_7A9C,
    0xB410_FF61,
    0xF200_15AD,
];
/// The message of two blocks of FIPS 180's examples, and its digests.
const TWO_BLOCKS: &[u8] = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
const SHA1_TWO: [u32; 5] = [0x8498_3E44, 0x1C3B_D26E, 0xBAAE_4AA1, 0xF951_29E5, 0xE546_70F1];
const SHA256_TWO: [u32; 8] = [
    0x248D_6A61,
    0xD206_38B8,
    0xE5C0_2693,
    0x0C3E_6039,
    0xA33C_E459,
    0x64FF_2167,
    0xF6EC_EDD4,
    0x19DB_06C1,
];

/// The examples of NIST SP 800-38A appendix F, with a key of 128 bits.
const KEY: u128 = 0x2B7E1516_28AED2A6_ABF71588_09CF4F3C;
const IV: u128 = 0x00010203_04050607_08090A0B_0C0D0E0F;
const COUNTER: u128 = 0xF0F1F2F3_F4F5F6F7_F8F9FAFB_FCFDFEFF;
const PLAIN: [u128; 4] = [
    0x6BC1BEE2_2E409F96_E93D7E11_7393172A,
    0xAE2D8A57_1E03AC9C_9EB76FAC_45AF8E51,
    0x30C81C46_A35CE411_E5FBC119_1A0A52EF,
    0xF69F2445_DF4F9B17_AD2B417B_E66C3710,
];
const ECB_CIPHER: [u128; 4] = [
    0x3AD77BB4_0D7A3660_A89ECAF3_2466EF97,
    0xF5D3D585_03B9699D_E785895A_96FDBAAF,
    0x43B1CD7F_598ECE23_881B00E3_ED030688,
    0x7B0C785E_27E8AD3F_82232071_04725DD4,
];
const CBC_CIPHER: [u128; 4] = [
    0x7649ABAC_8119B246_CEE98E9B_12E9197D,
    0x5086CB9B_507219EE_95DB113A_917678B2,
    0x73BED6B8_E3C1743B_7116E69E_22229516,
    0x3FF1CAA1_681FAC09_120ECA30_7586E1A7,
];
const CTR_CIPHER: [u128; 4] = [
    0x874D6191_B620E326_1BEF6864_990DB6CE,
    0x9806F66B_7970FDFF_8617187B_B9FFFDFF,
    0x5AE4DF3E_DBD5D35E_5B4F0902_0DB03EAB,
    0x1E031DDA_2FBE03D1_792170A0_F3009CEE,
];

/// The words of `bytes` as they are in memory.
fn words(bytes: &[u8]) -> Vec<u32> {
    bytes.as_chunks().0.iter().map(|&bytes| u32::from_le_bytes(bytes)).collect()
}

fn block(value: u128) -> Vec<u32> {
    words(&value.to_be_bytes())
}

/// `message` as the blocks that a hash is over (section 47.13.3).
fn padded(message: &[u8]) -> Vec<u32> {
    let mut bytes = message.to_vec();
    bytes.push(0x80);
    bytes.resize((message.len() + 9).next_multiple_of(64) - 8, 0);
    bytes.extend((8 * message.len() as u64).to_be_bytes());
    words(&bytes)
}

fn on(mut b: Bench) -> Bench {
    b.write(AHBCLKCTRLSET2, HASH_BIT);
    b
}

fn engine() -> Bench {
    on(Bench::new())
}

impl Bench {
    /// Start an operation, whose WAITING is set a clock after.
    fn operation(&mut self, ctrl: u32) {
        self.write(CTRL, NEW_HASH | ctrl);
        self.clocks(3);
    }

    /// Write `words` to INDATA and its aliases.
    fn indata(&mut self, words: &[u32]) {
        for (n, &word) in (0..).zip(words) {
            self.write(INDATA + 4 * (n % 8), word);
        }
    }

    fn digest<const N: usize>(&mut self) -> [u32; N] {
        std::array::from_fn(|n| self.read(DIGEST0 + 4 * n as u32))
    }

    /// An AES result as the words of a block in memory, big-endian.
    fn result(&mut self) -> u128 {
        let words: [u32; 4] = self.digest();
        words.into_iter().fold(0, |result, word| result << 32 | u128::from(word))
    }

    /// Start AES with `config`, and give it `key` and `iv`.
    fn aes(&mut self, config: u32, key: &[u32], iv: Option<u128>) {
        self.write(CRYPTCFG, config);
        self.operation(AES);
        self.indata(key);
        if let Some(iv) = iv {
            self.indata(&block(iv));
        }
    }

    /// The results for `blocks`, which the CPU writes and reads.
    fn blocks(&mut self, blocks: [u128; 4]) -> [u128; 4] {
        blocks.map(|data| {
            self.indata(&block(data));
            self.clocks(80);
            self.result()
        })
    }

    fn store(&mut self, addr: u32, words: &[u32]) {
        for (n, &word) in (0..).zip(words) {
            self.write(addr + 4 * n, word);
        }
    }
}

/// Table 982, and a reset by SYSCON (section 47.13.2).
#[test]
fn the_registers_have_their_reset_values() {
    let mut b = engine();
    let registers = [CTRL, STATUS, INTENSET, MEMCTRL, MEMADDR, DIGEST0, CRYPTCFG, CONFIG, LOCK];
    let reset = [0, 0, 0, 0, 0, 0, 0, 0x9CB, 0];
    assert_eq!(registers.map(|register| b.read(register)), reset);
    b.write(INTENSET, 7);
    b.write(CRYPTCFG, BIG_ENDIAN);
    b.write(MEMADDR, FROM);
    b.operation(SHA256);
    b.indata(&padded(b"abc"));
    b.clocks(100);
    assert_eq!(b.read(DIGEST0), SHA256_ABC[0]);
    b.write(PRESETCTRLSET2, HASH_BIT);
    b.write(PRESETCTRLCLR2, HASH_BIT);
    assert_eq!(registers.map(|register| b.read(register)), reset);
}

/// Section 47.13 and FIPS 180's examples. A digest's words are big-endian, and
/// those of SHA-1 are "DIGEST [0:4]" (section 47.14.9).
#[test]
fn the_examples_of_fips_180_have_their_digests() {
    let mut b = engine();
    for (message, sha1, sha256) in
        [(&b"abc"[..], SHA1_ABC, SHA256_ABC), (TWO_BLOCKS, SHA1_TWO, SHA256_TWO)]
    {
        for mode in [SHA1, SHA256] {
            b.operation(mode);
            for block in padded(message).chunks(16) {
                assert_eq!(b.read(STATUS) & WAITING, WAITING);
                b.indata(block);
                b.clocks(100);
            }
            match mode {
                SHA1 => assert_eq!(b.digest(), sha1),
                _ => assert_eq!(b.digest(), sha256),
            }
        }
    }
}

/// Table 983: HASHSWPB "allows swapping to MSB is first such as is shown in SHS
/// spec".
#[test]
fn hashswpb_has_the_words_be_big_endian() {
    let mut b = engine();
    b.operation(SHA256 | HASHSWPB);
    let message: Vec<_> = padded(b"abc").into_iter().map(u32::swap_bytes).collect();
    b.indata(&message);
    b.clocks(100);
    assert_eq!(b.digest(), SHA256_ABC);
}

/// Section 47.13.3: "SHA-1 hashing in 80 clock cycles per block or SHA-256
/// hashing in 64". Section 47.14.14.1 has "64 or 80 clock cycles based on SHA-1
/// or SHA-256", the other way round. The steps of the algorithms are as many as
/// the former has.
#[test]
fn a_hash_takes_a_clock_for_each_of_its_steps() {
    for (mode, clocks) in [(SHA1, 80), (SHA256, 64)] {
        assert_eq!(digest_after(mode, None), clocks);
    }
}

/// Section 47.12.5: "33+2 cycles for each block to encrypt when using 128-bit
/// keys", "43+2" to decrypt, and 6 or 12 more for longer keys.
#[test]
fn aes_takes_the_clocks_of_the_manual() {
    for (size, more) in [(0, 0), (AES192, 6), (AES256, 12)] {
        assert_eq!(digest_after(AES, Some(size)), 35 + more);
        assert_eq!(digest_after(AES, Some(size | AESDECRYPT)), 45 + more);
        // "Only encryption used if CTR mode" (table 1005).
        assert_eq!(digest_after(AES, Some(size | CTR | AESDECRYPT)), 35 + more);
    }
}

/// The clocks from the last word of a block to DIGEST.
fn digest_after(mode: u32, config: Option<u32>) -> u64 {
    // Each step is of one clock.
    let mut b = on(Bench::running(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x0",
        "
            .word 0x20010000, main
            .fill 14, 4, 0
            .thumb_func
        main:
            .rept 400
            nop
            .endr
        "
    )));
    if let Some(config) = config {
        let key = vec![0; 4 + 2 * (config >> 8 & 3) as usize];
        b.aes(BIG_ENDIAN | config, &key, (config & CTR != 0).then_some(0));
        b.indata(&[0; 4]);
    } else {
        b.operation(mode);
        b.indata(&[0; 16]);
    }
    b.0.step().unwrap();
    let start = b.0.cycles() - 1;
    while b.read(STATUS) & DIGEST == 0 {
        b.0.step().unwrap();
    }
    b.0.cycles() - start
}

/// Table 983: "The WAITING bit in Status register gets cleared for one cycle
/// during initialization." NEW_HASH "automatically self-clears".
#[test]
fn a_new_operation_waits_for_data_after_a_clock() {
    let mut b = engine();
    b.write(CTRL, NEW_HASH | SHA1);
    assert_eq!((b.read(CTRL), b.read(STATUS)), (SHA1, 0));
    b.clocks(3);
    assert_eq!(b.read(STATUS), WAITING);
    b.write(CTRL, 0);
    assert_eq!((b.read(CTRL), b.read(STATUS)), (0, 0));
}

/// Section 47.14.14: the engine "is double buffered and therefore, allows
/// loading another 16 words while processing the previous words". Table 984:
/// "an attempted overrun" is an ERROR, which writing 1 clears.
#[test]
fn a_hash_takes_the_next_block_while_it_works_on_one() {
    let mut b = engine();
    b.operation(SHA256);
    let message = padded(TWO_BLOCKS);
    b.indata(&message[..16]);
    assert_eq!(b.read(STATUS), WAITING);
    b.indata(&message[16..]);
    assert_eq!(b.read(STATUS), 0);
    b.write(INDATA, 0);
    assert_eq!(b.read(STATUS), ERROR);
    b.write(STATUS, ERROR);
    b.clocks(70);
    assert_eq!(b.read(STATUS), WAITING);
    b.clocks(64);
    assert_eq!(b.read(STATUS), WAITING | DIGEST);
    assert_eq!(b.digest(), SHA256_TWO);
    // DIGEST "is cleared when any data is written".
    b.write(INDATA, 0);
    assert_eq!(b.read(STATUS), WAITING);
}

/// Table 984: INDATA "written when it was not appropriate", as without an
/// operation.
#[test]
fn data_without_an_operation_is_an_error() {
    let mut b = engine();
    b.write(INDATA, 0);
    assert_eq!(b.read(STATUS), ERROR);
}

/// Section 47.12.4 and FIPS 197 appendix C: a key of each size, whose words
/// come first.
#[test]
fn the_examples_of_fips_197_have_their_results() {
    let key: Vec<u8> = (0..32).collect();
    let plain = 0x00112233_44556677_8899AABB_CCDDEEFF;
    for (size, length, cipher) in [
        (0, 16, 0x69C4E0D8_6A7B0430_D8CDB780_70B4C55A),
        (AES192, 24, 0xDDA97CA4_864CDFE0_6EAF70A0_EC0D7191),
        (AES256, 32, 0x8EA2B7CA_516745BF_EAFC4990_4B496089),
    ] {
        for (direction, from, to) in [(0, plain, cipher), (AESDECRYPT, cipher, plain)] {
            let mut b = engine();
            b.write(CRYPTCFG, BIG_ENDIAN | size | direction);
            b.operation(AES);
            assert_eq!(b.read(STATUS), WAITING | NEEDKEY);
            b.indata(&words(&key[..length]));
            assert_eq!(b.read(STATUS), WAITING);
            b.indata(&block(from));
            b.clocks(80);
            assert_eq!(b.result(), to);
        }
    }
}

/// Section 47.12.1 and NIST SP 800-38A appendix F.
#[test]
fn the_cipher_modes_give_the_results_of_sp_800_38a() {
    for (mode, iv, cipher) in
        [(0, None, ECB_CIPHER), (CBC, Some(IV), CBC_CIPHER), (CTR, Some(COUNTER), CTR_CIPHER)]
    {
        let mut b = engine();
        b.aes(BIG_ENDIAN | mode, &block(KEY), iv);
        assert_eq!(b.blocks(PLAIN), cipher);
        b.aes(BIG_ENDIAN | mode | AESDECRYPT, &block(KEY), iv);
        assert_eq!(b.blocks(cipher), PLAIN);
    }
}

/// Table 984: NEEDKEY and then NEEDIV are "set along with WAITING".
#[test]
fn a_cipher_mode_asks_for_its_iv_after_the_key() {
    let mut b = engine();
    b.write(CRYPTCFG, BIG_ENDIAN | CBC);
    b.operation(AES);
    assert_eq!(b.read(STATUS), WAITING | NEEDKEY);
    b.indata(&block(KEY));
    assert_eq!(b.read(STATUS), WAITING | NEEDIV);
    b.indata(&block(IV));
    assert_eq!(b.read(STATUS), WAITING);
}

/// Table 1005: without MSW1ST the words of the key and the data are little
/// endian, the least significant first, and OUTDATA0 is without MSW1ST_OUT.
#[test]
fn the_words_are_in_the_order_of_cryptcfg() {
    let value = |value: u128| -> [u32; 4] { std::array::from_fn(|n| (value >> (32 * n)) as u32) };
    let reversed = |mut words: [u32; 4]| {
        words.reverse();
        words
    };
    for config in [0, MSW1ST, MSW1ST_OUT, MSW1ST | MSW1ST_OUT] {
        let input = |words| if config & MSW1ST != 0 { reversed(words) } else { words };
        let mut b = engine();
        b.aes(config, &input(value(KEY)), None);
        b.indata(&input(value(PLAIN[0])));
        b.clocks(40);
        let result = value(ECB_CIPHER[0]);
        let expected = if config & MSW1ST_OUT != 0 { reversed(result) } else { result };
        assert_eq!(b.digest(), expected, "{config:#x}");
    }
}

/// Table 1005: AESCTRPOS is the "half word position of 16b counter in IV",
/// which "only supports 16b counter". With a key and data of each counter value
/// the result is the cipher of the counter.
#[test]
fn the_counter_has_16_bits_and_no_carry() {
    let start = 0x1111_2222_3333_4444_5555_6666_FFFF_FFFF_u128;
    for (position, next) in [
        (0, 0x1111_2222_3333_4444_5555_6666_FFFF_0000_u128),
        (1, 0x1111_2222_3333_4444_5555_6666_0000_FFFF),
        (2, 0x1111_2222_3333_4444_5555_6667_FFFF_FFFF),
        (7, 0x1112_2222_3333_4444_5555_6666_FFFF_FFFF),
    ] {
        let mut b = engine();
        b.aes(BIG_ENDIAN, &block(KEY), None);
        let [expected, ..] = b.blocks([next, 0, 0, 0]);
        b.aes(BIG_ENDIAN | CTR | position << AESCTRPOS_AT, &block(KEY), Some(start));
        let [_, second, ..] = b.blocks([0; 4]);
        assert_eq!(second, expected, "{position}");
    }
}

/// Table 984: for AES, WAITING is not set "until at least 1 word is read of the
/// output", and DIGEST is cleared "when the last word is read out".
#[test]
fn aes_waits_for_its_result_to_be_read() {
    let mut b = engine();
    b.aes(BIG_ENDIAN, &block(KEY), None);
    b.indata(&block(PLAIN[0]));
    assert_eq!(b.read(STATUS), 0);
    b.clocks(40);
    assert_eq!(b.read(STATUS), DIGEST);
    b.read(DIGEST0);
    assert_eq!(b.read(STATUS), WAITING | DIGEST);
    b.read(DIGEST0 + 12);
    assert_eq!(b.read(STATUS), WAITING);
}

/// Table 984: WAITING "is not set if IsLast is set", which is STREAMLAST, but
/// for a key.
#[test]
fn streamlast_has_aes_wait_for_no_more_data() {
    let mut b = engine();
    b.aes(BIG_ENDIAN, &block(KEY), None);
    b.write(CRYPTCFG, BIG_ENDIAN | STREAMLAST);
    assert_eq!(b.read(STATUS), 0);
    b.operation(AES);
    assert_eq!(b.read(STATUS), WAITING | NEEDKEY);
}

/// Section 47.14.6: COUNT "will decrement after each block is copied, ending in
/// 0", and MEMADDR "will advance as it processes the words".
#[test]
fn the_bus_master_reads_the_blocks_of_a_hash() {
    for (at, count) in [(FROM, 2), (0x0400_0100, 2), (0x1400, 2)] {
        let mut b = engine();
        let message = padded(TWO_BLOCKS);
        if at == 0x1400 {
            let data = message.iter().flat_map(|word| word.to_le_bytes()).collect();
            b.0.load(&[microsim_loader::Segment { addr: at, data }]).unwrap();
        } else {
            b.store(at, &message);
        }
        b.operation(SHA256);
        b.write(MEMADDR, at);
        b.write(MEMCTRL, count << 16 | 1);
        assert_eq!(b.read(STATUS), 0);
        b.clocks(30);
        assert_eq!((b.read(MEMCTRL), b.read(STATUS)), (1 << 16 | 1, 0));
        b.clocks(150);
        assert_eq!((b.read(MEMCTRL), b.read(MEMADDR)), (1, at + 128));
        assert_eq!(b.read(STATUS), WAITING | DIGEST);
        assert_eq!(b.digest(), SHA256_TWO, "{at:#x}");
    }
}

/// Section 47.12.4: the bus master "will load in the next four words first",
/// before the result is read. That COUNT is in blocks of 16 bytes is from
/// `fsl_hashcrypt.c`, where table 987 has "512-bit blocks".
#[test]
fn the_bus_master_reads_the_blocks_of_aes() {
    let mut b = engine();
    let data: Vec<u32> = PLAIN.into_iter().flat_map(block).collect();
    b.store(FROM, &data);
    b.aes(BIG_ENDIAN | CBC | STREAMLAST, &block(KEY), Some(IV));
    b.write(MEMADDR, FROM);
    b.write(MEMCTRL, 4 << 16 | 1);
    b.clocks(200);
    // One is a result, one waits for that to be read, and one is loaded.
    assert_eq!((b.read(MEMCTRL), b.read(STATUS)), (1 << 16 | 1, DIGEST));
    for cipher in CBC_CIPHER {
        assert_eq!(b.read(STATUS), DIGEST);
        assert_eq!(b.result(), cipher);
        b.clocks(60);
    }
    assert_eq!((b.read(MEMCTRL), b.read(STATUS)), (1, 0));
}

/// Section 47.14.6: "If a bus error occurs, it will stop with this field set to
/// indicate the block that failed", and MEMADDR has "the failing word".
#[test]
fn a_bus_error_stops_the_bus_master_where_it_is() {
    let mut b = engine();
    // The end of SRAM 4, and of the RAM.
    let end = 0x2004_4000;
    b.write(SYSCON + 0x220, 1 << 6);
    b.write(INTENSET, ERROR);
    b.operation(SHA256);
    b.write(MEMADDR, end - 72);
    b.write(MEMCTRL, 3 << 16 | 1);
    b.clocks(100);
    assert_eq!((b.read(MEMCTRL), b.read(MEMADDR)), (2 << 16 | 1, end));
    assert_eq!(b.read(STATUS), ERROR);
    let refused = b.refusal(MEMCTRL, 1 << 16 | 1);
    assert!(refused.contains("after a bus error"), "{refused}");
    b.write(STATUS, ERROR);
    b.operation(SHA256);
    b.indata(&padded(b"abc"));
    b.clocks(70);
    assert_eq!(b.digest(), SHA256_ABC);
}

/// Tables 985 and 986, and table 8 for the number of the interrupt. DIGEST "is
/// cleared when the SHA engine is disabled", as WAITING is.
#[test]
fn the_interrupts_are_those_that_are_enabled() {
    let taken = |b: &mut Bench| {
        b.clocks(200);
        b.interrupts(IRQ)
    };
    for (enabled, count) in [(0, 0), (DIGEST | ERROR, 0), (WAITING, 1)] {
        let mut b = on(Bench::counting(CTRL, 0));
        b.write(INTENSET, enabled);
        b.operation(SHA256);
        assert_eq!((taken(&mut b), b.read(INTENSET)), (count, enabled));
    }
    for (enabled, count) in [(WAITING | ERROR, 0), (DIGEST, 1)] {
        let mut b = on(Bench::counting(CTRL, 0));
        b.operation(SHA256);
        b.indata(&padded(b"abc")[..15]);
        // WAITING is no interrupt while there is a part of a block.
        b.write(INTENSET, enabled);
        assert_eq!(taken(&mut b), 0);
        b.write(INTENCLR, WAITING);
        b.indata(&padded(b"abc")[15..]);
        assert_eq!(taken(&mut b), count);
    }
    for (enabled, count) in [(WAITING | DIGEST, 0), (ERROR, 1)] {
        let mut b = on(Bench::counting(STATUS, ERROR));
        b.write(INTENSET, enabled);
        b.write(INDATA, 0);
        assert_eq!(taken(&mut b), count);
    }
}

/// Table 984 has the request of a DMA be WAITING, and table 983 has DMA_I "load
/// as many words as needed".
#[test]
fn a_dma_feeds_the_engine() {
    let mut b = engine();
    b.dma_on();
    let message = padded(TWO_BLOCKS);
    b.store(FROM, &message);
    b.operation(SHA1);
    b.requests_serve(0, [FROM + 4 * 31, INDATA], WORDS | SRCINC, 32);
    b.clocks(50);
    assert_eq!(b.transfers_left(0), 32);
    b.write(CTRL, SHA1 | DMA_I);
    b.clocks(400);
    assert_eq!(b.transfers_left(0), 0);
    assert_eq!(b.read(STATUS), WAITING | DIGEST);
    assert_eq!(b.digest(), SHA1_TWO);
    assert_eq!(b.read(DMA0 + ENABLESET) & CFGVALID, 1);
}

/// Table 1007: nothing but the pattern "to change bits 1:0", and 0 unlocks.
#[test]
fn an_unlock_of_an_engine_that_is_not_locked_does_nothing() {
    let mut b = engine();
    for value in [0, 1, 0xA750, 0xFFFF_FFFF] {
        b.write(LOCK, value);
        assert_eq!(b.read(LOCK), 0);
    }
    b.write(MASK0, 0x1234);
}

#[test]
fn what_the_engine_has_no_model_for_is_a_fault() {
    let refusals = [
        (CTRL, NEW_HASH | 5, "ICB-AES"),
        (CTRL, NEW_HASH | 3, "a reserved MODE"),
        (CTRL, 1 << 9, "DMA_O"),
        (CTRL, SHA1, "without NEW_HASH"),
        (CTRL, 1 << 3, "a reserved bit"),
        (MEMCTRL, 1 << 16, "without MASTER"),
        (MEMCTRL, 1 << 16 | 1, "without an operation"),
        (MEMADDR, FROM + 2, "not aligned"),
        (LOCK, 0xA751, "the lock"),
        (CONFIG, 0, "only read"),
    ];
    for (register, value, what) in refusals {
        let refused = engine().refusal(register, value);
        assert!(refused.contains(what), "{refused}");
    }
    for config in [3 << 4, 3 << 8] {
        let mut b = engine();
        b.write(CRYPTCFG, config);
        let refused = b.refusal(CTRL, NEW_HASH | AES);
        assert!(refused.contains("a reserved AESMODE or AESKEYSZ"), "{refused}");
    }
}

/// What the manual leaves open in an operation.
#[test]
fn an_operation_that_changes_on_its_way_is_a_fault() {
    let mut b = engine();
    b.write(CRYPTCFG, BIG_ENDIAN);
    b.operation(AES);
    assert!(b.refusal(MEMCTRL, 1 << 16 | 1).contains("MEMCTRL with a key"));
    b.write(CRYPTCFG, BIG_ENDIAN | AESDECRYPT);
    assert!(b.refusal(INDATA, 0).contains("a change of CRYPTCFG"));

    let mut b = engine();
    b.write(CRYPTCFG, BIG_ENDIAN | AESSECRET);
    b.operation(AES);
    assert_eq!(b.read(STATUS), WAITING | NEEDKEY);
    assert!(b.refusal(INDATA, 0).contains("its hidden key"));

    let mut b = engine();
    b.operation(SHA256);
    b.write(MEMADDR, FROM);
    b.write(MEMCTRL, 9 << 16 | 1);
    for (register, value) in [(MEMCTRL, 0), (MEMADDR, 0), (INDATA, 0), (CTRL, NEW_HASH)] {
        let refused = b.refusal(register, value);
        assert!(refused.contains("while the Hash-Crypt engine reads memory"), "{refused}");
    }
    b.write(AHBCLKCTRLCLR2, HASH_BIT);
    let fault = b.wait(Time::from_us(10)).unwrap_err().to_string();
    assert!(fault.contains("at work while its clock is off"), "{fault}");

    // In the only block.
    let mut b = engine();
    b.operation(SHA256);
    b.indata(&padded(b"abc"));
    b.write(AHBCLKCTRLCLR2, HASH_BIT);
    let fault = b.wait(Time::from_us(10)).unwrap_err().to_string();
    assert!(fault.contains("at work while its clock is off"), "{fault}");
}
