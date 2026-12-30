//! Tests of the AES on a whole STM32U545: RM0456 rev 7 chapter 49.
//!
//! The core sleeps, while the test reads and writes registers as a debugger
//! would. The messages are those of NIST SP 800-38A and SP 800-38C, of the GCM
//! specification by McGrew and Viega, and of NIST's CAVP for GMAC.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Stop, Time};
use microsim_core::{Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};
use crate::dma::u5::{DINC, DREQ, SINC};
use crate::rcc::u5::tests::refusal_of;
use crate::stm32u545::{Config, Param, Standalone, device};

/// RM0456 rev 7 table 6.
const AES: u32 = 0x420C_0000;
/// RCC_AHB2ENR1 and RCC_AHB2RSTR1, sections 11.8.31 and 11.8.22.
const RCC_AHB2ENR1: u32 = 0x4602_0C8C;
const RCC_AHB2RSTR1: u32 = 0x4602_0C64;
const AESEN: u32 = 1 << 16;
const SRAM: u32 = 0x2000_1000;

// CHMOD, MODE and GCMPH, section 49.7.1.
const ECB: u32 = 0;
const CBC: u32 = 0b01 << 5;
const CTR: u32 = 0b10 << 5;
const GCM: u32 = 0b11 << 5;
const CCM: u32 = 1 << 16;
const ENCRYPT: u32 = 0;
const DERIVE: u32 = 0b01 << 3;
const DECRYPT: u32 = 0b10 << 3;
const INIT: u32 = 0;
const HEADER: u32 = 0b01 << 13;
const PAYLOAD: u32 = 0b10 << 13;
const FINAL: u32 = 0b11 << 13;
/// DATATYPE for bytes.
const BYTES: u32 = 0b10 << 1;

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

struct Bench {
    mcu: Standalone,
}

fn bench_with(program: &[u8]) -> Bench {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    let mut b = Bench { mcu };
    b.clock();
    b
}

/// The chip with its core asleep, and the AES clocked.
fn bench() -> Bench {
    let mut b = bench_with(SLEEP);
    b.pass(100);
    b
}

/// The bytes of `hex`, which may have spaces.
fn hex(hex: &str) -> Vec<u8> {
    let digits: Vec<u32> = hex.chars().filter_map(|digit| digit.to_digit(16)).collect();
    digits.as_chunks::<2>().0.iter().map(|[high, low]| (high << 4 | low) as u8).collect()
}

/// `bytes` in words as software reads them from memory, with 0s up to the end
/// of a block.
fn words(bytes: &[u8]) -> Vec<u32> {
    let mut bytes = bytes.to_vec();
    bytes.resize(bytes.len().next_multiple_of(16), 0);
    bytes.as_chunks::<4>().0.iter().map(|word| u32::from_le_bytes(*word)).collect()
}

/// The first `len` bytes of `words`, as software writes them to memory.
fn unwords(words: &[u32], len: usize) -> Vec<u8> {
    words.iter().flat_map(|word| word.to_le_bytes()).take(len).collect()
}

/// NPBLB for a message of `len` bytes.
fn npblb(len: usize) -> u32 {
    ((len.next_multiple_of(16) - len) as u32) << 20
}

impl Bench {
    fn clock(&mut self) {
        let old = self.mcu.read(RCC_AHB2ENR1, Size::Word).unwrap();
        self.mcu.write(RCC_AHB2ENR1, Size::Word, old | AESEN).unwrap();
    }

    fn pass(&mut self, cycles: u64) -> &mut Self {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        assert_eq!(self.mcu.advance_to(end), Ok(Stop::Deadline));
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(AES + offset, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    #[track_caller]
    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(AES + offset, Size::Word).unwrap()
    }

    /// Set and clear bits of AES_CR.
    #[track_caller]
    fn cr(&mut self, clear: u32, set: u32) -> &mut Self {
        let old = self.read(reg::CR);
        self.set(reg::CR, old & !clear | set)
    }

    /// Wait for CCF, clear it, and return the cycles that it took.
    #[track_caller]
    fn wait(&mut self) -> u64 {
        let mut cycles = 0;
        while self.read(reg::SR) & CCF == 0 {
            self.pass(1);
            cycles += 1;
            assert!(cycles < 1_000, "no CCF");
        }
        self.set(reg::ICR, CCF);
        cycles
    }

    /// Write AES_KEYRx, whose highest one has the first bytes.
    #[track_caller]
    fn key(&mut self, key: &[u8]) -> &mut Self {
        for (index, word) in key.as_chunks::<4>().0.iter().rev().enumerate() {
            self.set(key_register(index), u32::from_be_bytes(*word));
        }
        self
    }

    /// Write AES_IVRx.
    #[track_caller]
    fn iv(&mut self, iv: &[u8]) -> &mut Self {
        for (offset, word) in (reg::IVR0..).step_by(4).zip(iv.as_chunks::<4>().0.iter().rev()) {
            self.set(offset, u32::from_be_bytes(*word));
        }
        self
    }

    /// Read AES_IVRx.
    fn iv_read(&mut self) -> Vec<u8> {
        (0..4).rev().flat_map(|x| self.read(reg::IVR0 + 4 * x).to_be_bytes()).collect()
    }

    /// Write words to AES_DINR.
    #[track_caller]
    fn data(&mut self, words: &[u32]) -> &mut Self {
        for &word in words {
            self.set(reg::DINR, word);
        }
        self
    }

    /// Read a block from AES_DOUTR.
    #[track_caller]
    fn output(&mut self) -> [u32; 4] {
        [(); 4].map(|()| self.read(reg::DOUTR))
    }

    /// Have the blocks of `bytes` calculated, and return what they give.
    #[track_caller]
    fn blocks(&mut self, bytes: &[u8]) -> Vec<u8> {
        let mut output = Vec::new();
        for block in words(bytes).as_chunks::<4>().0 {
            self.data(block).wait();
            output.extend(self.output());
        }
        unwords(&output, bytes.len())
    }

    /// The preparation of a key for decryption, section 49.4.5.
    #[track_caller]
    fn derive(&mut self, cr: u32, key: &[u8]) -> &mut Self {
        self.set(reg::CR, cr | DERIVE).key(key).cr(0, EN).wait();
        self
    }

    /// The init phase of GCM and CCM.
    #[track_caller]
    fn init(&mut self, cr: u32, key: &[u8], iv: &[u8]) -> &mut Self {
        self.set(reg::CR, cr | INIT).key(key).iv(iv).cr(0, EN).wait();
        assert_eq!(self.read(reg::CR), cr);
        self
    }

    /// The header phase of GCM and CCM.
    #[track_caller]
    fn header(&mut self, header: &[u8]) -> &mut Self {
        for block in words(header).as_chunks::<4>().0 {
            self.cr(GCMPH, HEADER | EN).data(block).wait();
        }
        self
    }

    /// The payload phase of GCM and CCM.
    #[track_caller]
    fn payload(&mut self, payload: &[u8]) -> Vec<u8> {
        self.cr(GCMPH, PAYLOAD | EN);
        let (full, rest) = payload.split_at(payload.len() / 16 * 16);
        let mut output = self.blocks(full);
        if !rest.is_empty() {
            output.extend(self.cr(NPBLB, npblb(rest.len())).blocks(rest));
        }
        output
    }

    /// The final phase of GCM, for `lengths` of the header and the payload in
    /// bytes.
    #[track_caller]
    fn gcm_final(&mut self, lengths: [usize; 2]) -> Vec<u8> {
        let [header, payload] = lengths.map(|length| 8 * length as u32);
        self.cr(GCMPH, FINAL).data(&[0, header, 0, payload]).wait();
        let output = self.output();
        unwords(&output, 16)
    }

    /// The final phase of CCM, for a tag of `len` bytes.
    #[track_caller]
    fn ccm_final(&mut self, len: usize) -> Vec<u8> {
        self.cr(GCMPH, FINAL).wait();
        let output = self.output();
        unwords(&output, len)
    }

    /// The lines of the NVIC.
    fn requested(&mut self) -> bool {
        let lines = *self.mcu.chip.io.interrupts(self.mcu.cycles());
        assert!(lines == Lines::NONE || lines == Lines::line(93));
        lines != Lines::NONE
    }

    #[track_caller]
    fn refuses(&mut self, offset: u32, value: u32, what: &'static str) -> &mut Self {
        assert_eq!(self.write(offset, value), refusal_of("AES", what));
        self
    }

    /// AES_CR as it is, with other bits, is refused.
    #[track_caller]
    fn cr_refuses(&mut self, clear: u32, set: u32, what: &'static str) -> &mut Self {
        let old = self.read(reg::CR);
        self.refuses(reg::CR, old & !clear | set, what)
    }
}

/// The offset of AES_KEYR `index`.
fn key_register(index: usize) -> u32 {
    let index = index as u32;
    if index < 4 { reg::KEYR0 + 4 * index } else { reg::KEYR4 + 4 * (index - 4) }
}

const KEY_128: &str = "2b7e151628aed2a6abf7158809cf4f3c";
const KEY_256: &str = "603deb1015ca71be2b73aef0857d7781 1f352c073b6108d72d9810a30914dff4";
/// The plaintext of SP 800-38A, two of its blocks.
const PLAIN: &str = "6bc1bee22e409f96e93d7e117393172a ae2d8a571e03ac9c9eb76fac45af8e51";

/// SP 800-38A sections F.1, F.2 and F.5: the chaining mode, the initialization
/// vector, and the ciphertext of `PLAIN` with a key of 128 and of 256 bits.
const BASIC: [(u32, &str, [&str; 2]); 3] = [
    (
        ECB,
        "",
        [
            "3ad77bb40d7a3660a89ecaf32466ef97 f5d3d58503b9699de785895a96fdbaaf",
            "f3eed1bdb5d2a03c064b5a7e3db181f8 591ccb10d410ed26dc5ba74a31362870",
        ],
    ),
    (
        CBC,
        "000102030405060708090a0b0c0d0e0f",
        [
            "7649abac8119b246cee98e9b12e9197d 5086cb9b507219ee95db113a917678b2",
            "f58c4c04d6e5f1ba779eabfb5f7bfbd6 9cfc4e967edb808d679f777bc6702c7d",
        ],
    ),
    (
        CTR,
        "f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff",
        [
            "874d6191b620e3261bef6864990db6ce 9806f66b7970fdff8617187bb9fffdff",
            "601ec313775789a5b7a7f504bbf3d228 f443e3ca4d62b59aca84e990cacaf5c5",
        ],
    ),
];

/// RM0456 rev 7 section 49.7.
#[test]
fn the_registers_keep_what_they_have() {
    let mut b = bench();
    for register in REGISTERS.iter().filter(|register| register.offset != reg::DOUTR) {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    let all = NPBLB | KEYSIZE | FINAL | DMAOUTEN | DMAINEN | GCM | DECRYPT | DATATYPE;
    for (offset, value, expected) in [
        (reg::CR, all, all),
        (reg::IVR0, 0x1234_5678, 0x1234_5678),
        (reg::IVR3, 0x9ABC_DEF0, 0x9ABC_DEF0),
        (reg::IER, 7, 7),
        // Write-only, read-only, and readable with EN set only.
        (reg::KEYR0, 5, 0),
        (reg::SR, 0xFFFF_FFFF, BUSY),
        (reg::ISR, 7, 0),
        (reg::ICR, 7, 0),
        (reg::SUSP0R, 5, 0),
    ] {
        assert_eq!(b.set(offset, value).read(offset), expected, "{offset:#x}");
    }
}

/// RM0456 rev 7 sections 49.4.8 and 49.4.9. AES_IVRx have what the next block
/// needs: the last ciphertext in CBC, the next counter in CTR.
#[test]
fn ecb_cbc_and_ctr_encrypt_and_decrypt() {
    let plain = hex(PLAIN);
    for (chaining, iv, ciphers) in BASIC {
        for (key, keysize, cipher) in [(KEY_128, 0, ciphers[0]), (KEY_256, KEYSIZE, ciphers[1])] {
            let (iv, cipher, cr) = (hex(iv), hex(cipher), chaining | keysize | BYTES);
            let next = match chaining {
                ECB => vec![0; 16],
                CBC => cipher[16..].to_vec(),
                _ => hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdff01"),
            };
            let mut b = bench();
            b.set(reg::CR, cr | ENCRYPT).key(&hex(key)).iv(&iv).cr(0, EN);
            assert_eq!(b.blocks(&plain), cipher);
            assert_eq!(b.iv_read(), next);
            b.cr(EN, 0);
            if chaining != CTR {
                b.derive(keysize, &hex(key));
            }
            b.set(reg::CR, cr | DECRYPT).iv(&iv).cr(0, EN);
            assert_eq!(b.blocks(&cipher), plain);
            assert_eq!(b.iv_read(), next);
        }
    }
}

/// RM0456 rev 7 section 49.4.9: a counter of 32 bits, "leaving the nonce bits
/// unchanged".
#[test]
fn the_counter_of_ctr_has_32_bits() {
    let mut b = bench();
    b.set(reg::CR, CTR).key(&[0; 16]).iv(&[0xFF; 16]).cr(0, EN).blocks(&[0; 16]);
    assert_eq!(b.iv_read(), hex("ffffffffffffffffffffffff00000000"));
}

/// RM0456 rev 7 section 49.4.14 and figure 482: the input and the output are
/// swapped, the key and the initialization vector are not.
#[test]
fn datatype_swaps_the_data() {
    let swap: [fn(u32) -> u32; 4] =
        [|word| word, |word| word.rotate_left(16), u32::swap_bytes, u32::reverse_bits];
    let msb_first = |text: &str| words(&hex(text)).into_iter().map(u32::swap_bytes);
    let (chaining, iv, [cipher, _]) = BASIC[1];
    for (datatype, swap) in (0..).zip(swap) {
        let plain: Vec<u32> = msb_first(PLAIN).map(swap).collect();
        let cipher: Vec<u32> = msb_first(cipher).map(swap).collect();
        let mut b = bench();
        b.set(reg::CR, chaining | datatype << 1).key(&hex(KEY_128)).iv(&hex(iv)).cr(0, EN);
        b.data(&plain[..4]).wait();
        assert_eq!(b.output(), cipher[..4]);
    }
}

const GCM_KEY: &str = "feffe9928665731c6d6a8f9467308308";
const GCM_IV: &str = "cafebabefacedbaddecaf888 00000002";
const GCM_HEADER: &str = "feedfacedeadbeeffeedfacedeadbeefabaddad2";
const GCM_PLAIN: &str = "d9313225f88406e5a55909c5aff5269a 86a7a9531534f7da2e4c303d8a318a72
    1c3c0c95956809532fcf0e2449a6b525 b16aedf5aa0de657ba637b39";

/// The key, KEYSIZE, the ciphertext and the tag of a message.
type Case = (Vec<u8>, u32, Vec<u8>, Vec<u8>);

/// Test cases 4 and 16 of the GCM specification.
fn gcm_cases() -> [Case; 2] {
    [
        (
            hex(GCM_KEY),
            0,
            hex("42831ec2217774244b7221b784d0d49c e3aa212f2c02a4e035c17e2329aca12e
                21d514b25466931c7d8f6a5aac84aa05 1ba30b396a0aac973d58e091"),
            hex("5bc94fbc3221a5db94fae95ae7121a47"),
        ),
        (
            hex(GCM_KEY).repeat(2),
            KEYSIZE,
            hex("522dc1f099567d07f47f37a32a84427d 643a8cdcbfe5c0c97598a2bd2555d1aa
                8cb08e48590dbb3da7b08b1056828838 c5f61e6393ba7a0abcc9f662"),
            hex("76fc6ece0f4e1768cddf8853bb2d551b"),
        ),
    ]
}

/// RM0456 rev 7 section 49.4.10, with a header and a payload that do not fill
/// their last block.
#[test]
fn gcm_encrypts_and_decrypts_with_a_tag() {
    let (iv, header, plain) = (hex(GCM_IV), hex(GCM_HEADER), hex(GCM_PLAIN));
    for (key, keysize, cipher, tag) in gcm_cases() {
        for (mode, input, output) in [(ENCRYPT, &plain, &cipher), (DECRYPT, &cipher, &plain)] {
            let mut b = bench();
            b.init(GCM | BYTES | keysize | mode, &key, &iv).header(&header);
            assert_eq!(b.payload(input), *output);
            // The counter of the next block.
            assert_eq!(b.read(reg::IVR0), 6);
            assert_eq!(b.gcm_final([header.len(), plain.len()]), tag);
        }
    }
}

/// RM0456 rev 7 section 49.4.10: "The header phase can be skipped", as can the
/// payload phase. Section 49.4.11: that is GMAC. Test case 2 of the GCM
/// specification, and one of CAVP's gcmEncryptExtIV128.
#[test]
fn gcm_and_gmac_skip_phases() {
    let mut b = bench();
    b.init(GCM | BYTES, &[0; 16], &hex("000000000000000000000000 00000002"));
    assert_eq!(b.payload(&[0; 16]), hex("0388dace60b6a392f328c2b971b2fe78"));
    assert_eq!(b.gcm_final([0, 16]), hex("ab6e47d42cec13bdf53a67b21257bddf"));
    b.cr(EN, 0);
    let key = hex("77be63708971c4e240d1cb79e8d77feb");
    b.init(GCM | BYTES, &key, &hex("e0e00f19fed7ba0136a797f3 00000002"));
    b.header(&hex("7a43ec1d9c0a5a78a0b16533a6213cab"));
    assert_eq!(b.gcm_final([16, 0]), hex("209fcc8d3675ed938e9c7166709dd946"));
}

/// The examples of SP 800-38C appendix C, the first of which section 49.4.12
/// quotes: B0, the header with its length, the plaintext, the ciphertext, and
/// the tag.
const CCM_CASES: [[&str; 5]; 3] = [
    [
        "4f101112131415160000000000000004",
        "00080001020304050607",
        "20212223",
        "7162015b",
        "4dac255d",
    ],
    [
        "56101112131415161700000000000010",
        "0010000102030405060708090a0b0c0d0e0f",
        "202122232425262728292a2b2c2d2e2f",
        "d2a1f0e051ea5f62081a7792073d593d",
        "1fc64fbfaccd",
    ],
    [
        "5a101112131415161718191a1b000018",
        "0014000102030405060708090a0b0c0d0e0f10111213",
        "202122232425262728292a2b2c2d2e2f3031323334353637",
        "e3b201a9f5b71a7a9b1ceaeccd97e70b6176aad9a4428aa5",
        "484392fbc1b09951",
    ],
];

const CCM_KEY: &str = "404142434445464748494a4b4c4d4e4f";

/// RM0456 rev 7 section 49.4.12.
#[test]
fn ccm_encrypts_and_decrypts_with_a_tag() {
    for case in CCM_CASES {
        let [b0, header, plain, cipher, tag] = case.map(hex);
        for (mode, input, output) in [(ENCRYPT, &plain, &cipher), (DECRYPT, &cipher, &plain)] {
            let mut b = bench();
            b.init(CCM | BYTES | mode, &hex(CCM_KEY), &b0).header(&header);
            assert_eq!(b.payload(input), *output);
            assert_eq!(b.ccm_final(tag.len()), tag);
        }
    }
}

/// RM0456 rev 7 section 49.4.12 and figure 481: the init phase leaves CTR0 in
/// AES_IVRx, whose counter has the length that B0 gives it, and each block
/// counts before it.
#[test]
fn the_counter_of_ccm_has_the_length_of_b0() {
    for (flags, first, last) in [
        // 2, 5 and 8 bytes.
        ("79", "01ffffffffffffffffffffffffff0000", "01ffffffffffffffffffffffffff0001"),
        ("7c", "04ffffffffffffffffffff0000000000", "04ffffffffffffffffffff0000000001"),
        ("7f", "07ffffffffffffff0000000000000000", "07ffffffffffffff0000000000000001"),
    ] {
        let mut b0 = hex(flags);
        b0.resize(16, 0xFF);
        let mut b = bench();
        b.init(CCM, &[0; 16], &b0);
        assert_eq!(b.iv_read(), hex(first));
        // One that has all bits set wraps within its length.
        let full: Vec<u8> = hex(first)
            .iter()
            .enumerate()
            .map(|(index, &byte)| if index == 0 { byte } else { 0xFF })
            .collect();
        b.iv(&full).payload(&[0; 16]);
        assert_eq!(b.iv_read(), hex(first));
        b.payload(&[0; 16]);
        assert_eq!(b.iv_read(), hex(last));
        b.ccm_final(16);
        assert_eq!(b.iv_read(), hex(first));
    }
    let mut b0 = [0; 16];
    b0[0] = 0x78;
    let what = "a first block of CCM with a counter of one byte in AES_IVRx";
    bench().set(reg::CR, CCM).key(&[0; 16]).iv(&b0).cr_refuses(0, EN, what);
}

/// RM0456 rev 7 tables 475 and 476.
#[test]
fn a_block_takes_the_cycles_of_the_tables() {
    for (keysize, len, [derivation, block, gcm, ccm]) in [
        (0, 16, [[59; 4], [51; 4], [64, 35, 51, 59], [63, 55, 114, 58]]),
        (KEYSIZE, 32, [[82; 4], [75; 4], [88, 35, 75, 75], [87, 79, 162, 82]]),
    ] {
        let key = vec![1; len];
        for chaining in [ECB, CBC, CTR] {
            let mut b = bench();
            b.set(reg::CR, chaining | keysize).key(&key).cr(0, EN);
            assert_eq!(b.data(&[0; 4]).wait(), block[0]);
            if chaining == CTR {
                continue;
            }
            b.cr(EN | MODE, DERIVE).key(&key).cr(0, EN);
            assert_eq!(b.wait(), derivation[0]);
            b.cr(MODE, DECRYPT).cr(0, EN);
            assert_eq!(b.data(&[0; 4]).wait(), block[0]);
        }
        for (chaining, cycles) in [(GCM, gcm), (CCM, ccm)] {
            for mode in [ENCRYPT, DECRYPT] {
                let mut b = bench();
                b.set(reg::CR, chaining | keysize | mode).key(&key).iv(&[1; 16]).cr(0, EN);
                assert_eq!(b.wait(), cycles[0]);
                b.cr(0, HEADER | EN);
                assert_eq!(b.data(&[0; 4]).wait(), cycles[1]);
                b.cr(GCMPH, PAYLOAD);
                assert_eq!(b.data(&[0; 4]).wait(), cycles[2]);
                b.output();
                b.cr(0, FINAL);
                if chaining == GCM {
                    b.data(&[0; 4]);
                }
                assert_eq!(b.wait(), cycles[3]);
            }
        }
    }
}

/// RM0456 rev 7 section 49.7.2: BUSY is for "GCM payload encryption" and the
/// loading of a key.
#[test]
fn busy_is_for_gcm_payload_encryption() {
    for (cr, expected) in [(GCM, BUSY), (GCM | DECRYPT, 0), (CCM, 0), (CCM | DECRYPT, 0)] {
        let mut b = bench();
        b.set(reg::CR, cr).key(&[0; 16]).iv(&[1; 16]).cr(0, EN);
        assert_eq!(b.read(reg::SR), KEYVALID);
        b.wait();
        b.cr(0, HEADER | EN).data(&[0; 4]);
        assert_eq!(b.read(reg::SR), KEYVALID);
        b.wait();
        b.cr(GCMPH, PAYLOAD).data(&[0; 4]);
        assert_eq!(b.read(reg::SR), KEYVALID | expected);
        b.wait();
        assert_eq!(b.read(reg::SR), KEYVALID);
    }
    let mut b = bench();
    b.set(reg::CR, ECB).key(&[0; 16]).cr(0, EN).data(&[0; 4]);
    assert_eq!(b.read(reg::SR), KEYVALID);
}

/// RM0456 rev 7 section 49.4.15: "in either ascending or descending order".
/// Section 49.7.2: "EN bit in AES_CR cannot be set" without KEYVALID.
#[test]
fn a_key_is_loaded_in_order() {
    for (key, keysize, cipher) in [(KEY_128, 0, BASIC[0].2[0]), (KEY_256, KEYSIZE, BASIC[0].2[1])] {
        let key = hex(key);
        let count = key.len() / 4;
        for order in [(0..count).collect::<Vec<_>>(), (0..count).rev().collect()] {
            let mut b = bench();
            b.set(reg::CR, BYTES | keysize);
            for &index in &order {
                b.cr(0, EN);
                assert_eq!(b.read(reg::CR), BYTES | keysize);
                assert_eq!(b.read(reg::SR), if index == order[0] { 0 } else { BUSY });
                let start = key.len() - 4 * (index + 1);
                let word = key[start..].first_chunk::<4>().unwrap();
                b.set(key_register(index), u32::from_be_bytes(*word));
            }
            assert_eq!(b.read(reg::SR), KEYVALID);
            assert_eq!(b.cr(0, EN).blocks(&hex(PLAIN)), hex(cipher));
            // Another key takes it away.
            b.cr(EN, 0).set(reg::KEYR0, 0);
            assert_eq!(b.read(reg::SR), BUSY);
        }
    }
    // Section 49.7.16: the others "have no effect" with 128 bits.
    let mut b = bench();
    b.key(&[0; 16]).set(reg::KEYR4, 1).set(reg::KEYR7, 1);
    assert_eq!((b.read(reg::SR), b.read(reg::ISR)), (KEYVALID, 0));
}

/// RM0456 rev 7 sections 49.4.18 and 49.7.19: "KEIF must be cleared by the
/// application software, otherwise KEYVALID cannot be set."
#[test]
fn a_key_in_another_order_is_an_error() {
    let registers: [&[usize]; 6] = [&[1], &[2], &[0, 2], &[0, 0], &[3, 1], &[0, 1, 2, 1]];
    for order in registers {
        let mut b = bench();
        b.key(&[0; 16]).set(reg::IER, KEIF);
        assert!(!b.requested());
        for &index in order {
            b.set(key_register(index), 0);
        }
        assert_eq!((b.read(reg::ISR), b.read(reg::SR)), (KEIF, 0));
        assert!(b.requested());
        b.key(&[0; 16]);
        assert_eq!((b.read(reg::ISR), b.read(reg::SR)), (KEIF, 0));
        b.set(reg::ICR, KEIF);
        assert!(!b.requested());
        b.key(&[0; 16]);
        assert_eq!((b.read(reg::ISR), b.read(reg::SR)), (0, KEYVALID));
    }
    // KEYR3 is not the last of 256 bits.
    let mut b = bench();
    b.set(reg::CR, KEYSIZE).set(reg::KEYR3, 0);
    assert_eq!(b.read(reg::ISR), KEIF);
}

/// RM0456 rev 7 section 49.4.18: AES_DOUTR "during the computation phase or
/// during the input phase", and AES_DINR "during the computation phase or
/// during the output phase". Neither disturbs the calculation.
#[test]
fn an_unexpected_access_is_an_error() {
    let plain = words(&hex(PLAIN));
    let mut b = bench();
    b.set(reg::CR, BYTES).set(reg::IER, RWEIF).key(&hex(KEY_128)).cr(0, EN);
    let check = |b: &mut Bench, error: u32| {
        assert_eq!(b.read(reg::SR) & (RDERR | WRERR), error);
        assert_eq!(b.read(reg::ISR) & RWEIF, RWEIF);
        assert!(b.requested());
        // The other flags leave it.
        b.set(reg::ICR, KEIF);
        assert!(b.requested());
        assert_eq!(b.read(reg::SR) & (RDERR | WRERR), error);
        b.set(reg::ICR, RWEIF);
        assert_eq!(b.read(reg::SR) & (RDERR | WRERR), 0);
        assert!(!b.requested());
    };
    b.data(&plain[..3]);
    assert_eq!(b.read(reg::DOUTR), 0);
    check(&mut b, RDERR);
    b.data(&plain[3..4]).set(reg::DINR, 1);
    check(&mut b, WRERR);
    assert_eq!(b.read(reg::DOUTR), 0);
    check(&mut b, RDERR);
    b.wait();
    b.set(reg::DINR, 1);
    check(&mut b, WRERR);
    let first = [(); 3].map(|()| b.read(reg::DOUTR));
    b.set(reg::DINR, 1);
    check(&mut b, WRERR);
    let block = [first[0], first[1], first[2], b.read(reg::DOUTR)];
    assert_eq!(unwords(&block, 16), hex(BASIC[0].2[0])[..16]);
    assert_eq!(b.read(reg::DOUTR), 0);
    check(&mut b, RDERR);
    // The header phase has no output.
    b.cr(EN, 0).init(GCM, &[0; 16], &[0; 16]).header(&[0; 16]);
    assert_eq!(b.read(reg::DOUTR), 0);
    check(&mut b, RDERR);
}

/// RM0456 rev 7 section 49.5 and table 474.
#[test]
fn the_end_of_a_calculation_requests_the_interrupt() {
    let mut b = bench();
    b.set(reg::IER, CCF).key(&[0; 16]).cr(0, EN).data(&[0; 4]).pass(50);
    assert!(!b.requested());
    b.pass(1);
    assert!(b.requested());
    assert_eq!((b.read(reg::ISR), b.read(reg::SR)), (CCF, CCF | KEYVALID));
    // It stays without a read, and a block may come before it is cleared.
    b.output();
    b.data(&[0; 4]);
    assert!(b.requested());
    b.set(reg::ICR, RWEIF);
    assert!(b.requested());
    b.set(reg::ICR, CCF);
    assert!(!b.requested());
    b.pass(51).set(reg::IER, RWEIF | KEIF);
    assert!(!b.requested());
}

/// RM0456 rev 7 section 49.7.1: KEYSIZE, CHMOD, MODE and DATATYPE are ignored
/// with EN set "and it is not cleared by that write access", and with BUSY set.
#[test]
fn the_configuration_is_kept_while_the_aes_is_enabled() {
    let other = KEYSIZE | CBC | DECRYPT | BYTES;
    let mut b = bench();
    b.key(&[0; 16]).cr(0, EN).set(reg::CR, other | EN | DMAINEN);
    assert_eq!(b.read(reg::CR), EN | DMAINEN);
    b.set(reg::CR, other);
    assert_eq!(b.read(reg::CR), other);
    // During the loading of a key, and GCM's payload encryption.
    b.set(reg::CR, 0).set(reg::KEYR0, 0).set(reg::CR, other | NPBLB);
    assert_eq!(b.read(reg::CR), NPBLB);
    let mut b = bench();
    b.init(GCM, &[0; 16], &[0; 16]).cr(0, PAYLOAD | EN).data(&[0; 4]).set(reg::CR, other);
    assert_eq!(b.read(reg::CR), GCM);
    // Section 49.4.16 and section 49.4.5 step 4: writes of AES_IVRx.
    let mut b = bench();
    b.key(&[0; 16]).set(reg::IVR0, 5).cr(0, EN).set(reg::IVR0, 6);
    assert_eq!(b.read(reg::IVR0), 5);
    b.set(reg::CR, DERIVE).set(reg::IVR0, 7);
    assert_eq!(b.read(reg::IVR0), 5);
}

/// RM0456 rev 7 section 49.7.1: "clearing then setting the bit re-initializes
/// the AES peripheral".
#[test]
fn clearing_en_drops_the_block() {
    let (key, plain, cipher) = (hex(KEY_128), hex(PLAIN), hex(BASIC[0].2[0]));
    let mut b = bench();
    b.set(reg::CR, BYTES).key(&key).cr(0, EN);
    // During the input, the calculation and the output.
    b.data(&[1; 3]).cr(EN, 0).cr(0, EN);
    assert_eq!(b.blocks(&plain), cipher);
    b.data(&[1; 4]).cr(EN, 0).pass(100);
    assert_eq!(b.read(reg::ISR), 0);
    assert_eq!(b.cr(0, EN).blocks(&plain), cipher);
    b.data(&[1; 4]).wait();
    b.read(reg::DOUTR);
    b.cr(EN, 0).cr(0, EN);
    assert_eq!(b.blocks(&plain), cipher);
    // GCM goes on between two blocks, but not from within one.
    let (iv, header) = (hex(GCM_IV), hex(GCM_HEADER));
    let (_, _, cipher, tag) = &gcm_cases()[0];
    b.cr(EN, 0).init(GCM | BYTES, &hex(GCM_KEY), &iv).header(&header).cr(EN, 0);
    assert_eq!(b.payload(&hex(GCM_PLAIN)), *cipher);
    assert_eq!(b.gcm_final([20, 60]), *tag);
    b.cr(EN, 0).init(GCM | BYTES, &hex(GCM_KEY), &iv);
    let what = "a phase of GCM or CCM without the init phase before it";
    b.cr(0, HEADER | EN).data(&[0; 4]).cr(EN, 0).cr_refuses(0, EN, what);
}

/// RM0456 rev 7 section 49.7.1: "putting all registers to their default values,
/// except the IPRST bit itself".
#[test]
fn iprst_resets_the_registers() {
    let mut b = bench();
    b.set(reg::IER, 7).iv(&[1; 16]).set(reg::KEYR0, 0).set(reg::KEYR0, 0).key(&[0; 16]);
    b.set(reg::ICR, KEIF).key(&[0; 16]).cr(0, EN).data(&[0; 4]).pass(51);
    b.set(reg::CR, IPRST | CTR);
    let registers = REGISTERS.iter().map(|register| register.offset);
    for offset in registers.filter(|&offset| offset != reg::DOUTR) {
        assert_eq!(b.read(offset), if offset == reg::CR { IPRST } else { 0 });
    }
    assert!(!b.requested());
    let what = "writing a register of the AES while IPRST in AES_CR is set";
    b.refuses(reg::KEYR0, 0, what);
    b.refuses(reg::CR, CTR, "writing AES_CR while its IPRST is set");
    b.set(reg::CR, 0).set(reg::CR, BYTES).key(&hex(KEY_128)).cr(0, EN);
    assert_eq!(b.blocks(&hex(PLAIN)), hex(BASIC[0].2[0]));
}

/// GPDMA_CxTR2: `aes_in_dma` and `aes_out_dma` of table 137.
const IN_REQUEST: u32 = 87 | DREQ;
const OUT_REQUEST: u32 = 88;

/// RM0456 rev 7 section 49.4.17: "DMA single requests are generated by AES
/// until it is disabled", and it goes on "automatically to a new data input
/// phase".
#[test]
fn the_dma_feeds_and_empties_the_aes() {
    let mut b = bench();
    let (chaining, iv, [cipher, _]) = BASIC[1];
    let plain = words(&hex(PLAIN));
    for (index, &word) in (0..).zip(&plain) {
        b.mcu.write(SRAM + 4 * index, Size::Word, word).unwrap();
    }
    let out = SRAM + 0x100;
    let (din, dout) = (AES + reg::DINR, AES + reg::DOUTR);
    channel(&mut b.mcu, GPDMA, 0, [FIXED_WORDS | SINC, IN_REQUEST, 32, SRAM, din]).unwrap();
    channel(&mut b.mcu, GPDMA, 1, [FIXED_WORDS | DINC, OUT_REQUEST, 32, dout, out]).unwrap();
    b.set(reg::CR, chaining | BYTES).key(&hex(KEY_128)).iv(&hex(iv)).cr(0, EN);
    // Without the enables, there is no request.
    b.pass(100);
    assert_eq!(b.read(reg::IVR3), 0x0001_0203);
    b.cr(0, DMAINEN | DMAOUTEN).pass(400);
    let words: Vec<u32> =
        (0..8).map(|index| b.mcu.read(out + 4 * index, Size::Word).unwrap()).collect();
    assert_eq!(unwords(&words, 32), hex(cipher));
    // Section 49.7.19: CCF "may stay high".
    assert_eq!((b.read(reg::ISR), b.read(reg::SR)), (CCF, CCF | KEYVALID));
}

/// RM0456 rev 7 section 49.4.17: requests in the input and the output phase
/// only.
#[test]
fn the_dma_is_requested_in_the_input_and_the_output_phase() {
    let mut b = bench();
    let nets = ["AES_IN_DMA", "AES_OUT_DMA"].map(|name| b.mcu.nets().find(name).unwrap());
    let requests = |b: &mut Bench| {
        b.pass(2);
        nets.map(|net| b.mcu.nets().level(net) == Level::High)
    };
    b.set(reg::CR, DMAINEN | DMAOUTEN).key(&[0; 16]);
    assert_eq!(requests(&mut b), [false, false]);
    b.cr(0, EN);
    assert_eq!(requests(&mut b), [true, false]);
    b.data(&[0; 3]);
    assert_eq!(requests(&mut b), [true, false]);
    b.data(&[0]);
    assert_eq!(requests(&mut b), [false, false]);
    b.wait();
    assert_eq!(requests(&mut b), [false, true]);
    b.cr(DMAOUTEN, 0);
    assert_eq!(requests(&mut b), [false, false]);
    b.cr(0, DMAOUTEN).output();
    assert_eq!(requests(&mut b), [true, false]);
    // Not in Mode 2, the init phase, or after the final phase.
    b.cr(EN, DERIVE).cr(0, EN);
    assert_eq!(requests(&mut b), [false, false]);
    b.wait();
    b.cr(MODE, CCM).key(&[0; 16]).iv(&[1; 16]).cr(0, EN);
    assert_eq!(requests(&mut b), [false, false]);
    b.wait();
    b.cr(0, HEADER | EN);
    assert_eq!(requests(&mut b), [true, false]);
    b.cr(0, FINAL);
    assert_eq!(requests(&mut b), [false, false]);
    b.wait();
    assert_eq!(requests(&mut b), [false, true]);
    b.output();
    assert_eq!(requests(&mut b), [false, false]);
}

/// RM0456 rev 7 sections 49.4.10 and 49.4.12: a message is suspended after each
/// of its blocks, for one of another mode.
#[test]
fn a_message_is_suspended_and_resumed() {
    let [b0, ccm_header, ccm_plain, ccm_cipher, ccm_tag] = CCM_CASES[2].map(hex);
    let (_, _, cipher, tag) = &gcm_cases()[0];
    let (gcm_iv, gcm_header, gcm_plain) = (hex(GCM_IV), hex(GCM_HEADER), hex(GCM_PLAIN));
    for (chaining, key, iv, header, plain, cipher, tag) in [
        (GCM, hex(GCM_KEY), &gcm_iv, &gcm_header, &gcm_plain, cipher, tag),
        (CCM, hex(CCM_KEY), &b0, &ccm_header, &ccm_plain, &ccm_cipher, &ccm_tag),
    ] {
        let suspend = |b: &mut Bench| {
            let saved: Vec<u32> = (0..8).map(|x| b.read(reg::SUSP0R + 4 * x)).collect();
            let (iv, cr) = (b.iv_read(), b.read(reg::CR));
            b.cr(EN, 0).init(GCM, &[1; 16], &[2; 16]).header(&[3; 16]).payload(&[4; 32]);
            b.cr(EN, 0);
            for (x, &word) in (0..).zip(&saved) {
                b.set(reg::SUSP0R + 4 * x, word);
            }
            b.iv(&iv).set(reg::CR, cr & !EN).key(&key).cr(0, EN);
        };
        let mut b = bench();
        b.init(chaining | BYTES, &key, iv);
        for block in header.chunks(16) {
            b.header(block);
            suspend(&mut b);
        }
        let mut output = Vec::new();
        for block in plain.chunks(16) {
            output.extend(b.payload(block));
            suspend(&mut b);
        }
        assert_eq!(output, *cipher);
        let result = if chaining == GCM {
            b.gcm_final([header.len(), plain.len()])
        } else {
            b.ccm_final(tag.len())
        };
        assert_eq!(result, *tag);
        // What was restored is used up.
        let what = "a phase of GCM or CCM without the init phase before it";
        b.cr(EN, 0).cr(GCMPH, PAYLOAD).cr_refuses(0, EN, what);
    }
}

/// RM0456 rev 7 section 49.7.17: "Reading these registers while AES is disabled
/// returns 0x0000 0000."
#[test]
fn the_suspend_registers_are_read_with_the_aes_enabled() {
    let mut b = bench();
    b.init(GCM, &[0; 16], &[0; 16]);
    let suspend = |b: &mut Bench| (0..8).any(|x| b.read(reg::SUSP0R + 4 * x) != 0);
    assert!(!suspend(&mut b));
    b.cr(0, HEADER | EN);
    assert!(suspend(&mut b));
    let what = "writing AES_SUSPxR with EN in AES_CR set";
    b.refuses(reg::SUSP0R, 0, what).data(&[0; 4]);
    let what = "reading AES_SUSPxR during a calculation";
    assert_eq!(b.mcu.read(AES + reg::SUSP0R, Size::Word), refusal_of("AES", what));
    // A part of a message is none to go on with.
    let mut b = bench();
    b.init(GCM, &[0; 16], &[0; 16]);
    for x in 0..7 {
        b.set(reg::SUSP0R + 4 * x, 0);
    }
    let what = "a phase of GCM or CCM without the init phase before it";
    b.cr_refuses(0, HEADER | EN, what).set(reg::SUSP7R, 0).cr(0, HEADER | EN);
}

/// RM0456 rev 7 sections 49.4.5, 49.4.9, 49.4.10 and 49.7.5.
#[test]
fn keys_that_do_not_fit_are_refused() {
    let derived = "using the key for decryption of the AES for something else";
    let encryption = "decryption by the AES with ECB or CBC without the key derivation";
    for chaining in [ECB, CBC] {
        let mut b = bench();
        b.set(reg::CR, chaining | DECRYPT).key(&[0; 16]).cr_refuses(0, EN, encryption);
        b.derive(chaining, &[0; 16]);
        b.set(reg::CR, chaining).cr_refuses(0, EN, derived);
        b.set(reg::CR, chaining | DERIVE).cr_refuses(0, EN, derived);
        b.set(reg::CR, CTR | DECRYPT).cr_refuses(0, EN, derived);
        b.set(reg::CR, chaining).key(&[0; 16]).cr(0, EN);
        b.refuses(reg::KEYR0, 0, "writing AES_KEYRx with EN in AES_CR set");
    }
    let what = "the key derivation of the AES with CTR, GCM or CCM";
    for chaining in [CTR, GCM, CCM] {
        bench().set(reg::CR, chaining | DERIVE).key(&[0; 16]).cr_refuses(0, EN, what);
    }
    let what = "EN in AES_CR with another KEYSIZE than that of the key";
    bench().key(&[0; 16]).cr_refuses(0, KEYSIZE | EN, what);
    bench().set(reg::CR, KEYSIZE).key(&[0; 32]).cr_refuses(KEYSIZE, EN, what);
}

/// RM0456 rev 7 section 49.4.10: the phases have an order, and with the final
/// one "the AES peripheral must not be disabled, otherwise the result is
/// wrong".
#[test]
fn phases_in_another_order_are_refused() {
    let begin = "a phase of GCM or CCM without the init phase before it";
    let last = "the final phase of GCM or CCM after EN in AES_CR was cleared";
    let order = "the phases of GCM or CCM in another order";
    let block = "another GCMPH in AES_CR before the end of a block";
    let after = "writing AES_DINR after the final phase of GCM or CCM";
    for chaining in [GCM, CCM] {
        let mut b = bench();
        b.set(reg::CR, chaining).key(&[0; 16]).iv(&[1; 16]);
        b.cr_refuses(0, HEADER | EN, begin);
        b.cr(GCMPH, 0).cr_refuses(0, PAYLOAD | EN, begin);
        // Another mode ends the message.
        b.cr(GCMPH, 0).init(chaining, &[0; 16], &[1; 16]);
        b.set(reg::CR, CTR).cr(0, EN).set(reg::CR, chaining).cr_refuses(0, PAYLOAD | EN, begin);
        b.cr(GCMPH, 0).init(chaining, &[0; 16], &[1; 16]);
        b.cr_refuses(0, FINAL | EN, last);
        // A phase cannot be left within a block.
        let mut b = bench();
        b.init(chaining, &[0; 16], &[1; 16]).cr(0, HEADER | EN).set(reg::DINR, 0);
        b.cr_refuses(GCMPH, PAYLOAD, block);
        let mut b = bench();
        b.init(chaining, &[0; 16], &[1; 16]).cr(0, HEADER | EN).data(&[0; 4]);
        b.cr_refuses(GCMPH, PAYLOAD, block);
        let mut b = bench();
        b.init(chaining, &[0; 16], &[1; 16]).cr(0, PAYLOAD | EN).data(&[0; 4]).wait();
        b.cr_refuses(GCMPH, FINAL, block);
        let mut b = bench();
        b.init(chaining, &[0; 16], &[1; 16]).cr(0, PAYLOAD | EN);
        b.cr_refuses(GCMPH, HEADER, order);
        // The final phase ends the message.
        let mut b = bench();
        b.init(chaining, &[0; 16], &[1; 16]).header(&[0; 16]);
        if chaining == GCM {
            b.gcm_final([16, 0]);
        } else {
            b.ccm_final(16);
        }
        b.refuses(reg::DINR, 0, after).cr_refuses(GCMPH, PAYLOAD, order);
        b.cr(EN, 0).cr(GCMPH, PAYLOAD).cr_refuses(0, EN, begin);
    }
    // Section 49.7.1: GCMPH "has no effect" in the others.
    let mut b = bench();
    b.set(reg::CR, BYTES | HEADER).key(&hex(KEY_128)).cr(0, EN).cr(0, FINAL);
    assert_eq!(b.blocks(&hex(PLAIN)), hex(BASIC[0].2[0]));
}

/// Go into Stop 0 mode after the last word of a block, right then or after as
/// many turns of a loop as the parameter has.
const STOP: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x420C0000
        ldr r2, =0xE000ED10     @ SCR
        movs r3, #4
        str r3, [r2]
        movs r4, #200
        ldr r5, =0x20000100
        ldr r5, [r5]
    wait:
        subs r4, #1
        bne wait
        movs r1, #0
        str r1, [r0, #0x10]     @ AES_KEYR0 to AES_KEYR3
        str r1, [r0, #0x14]
        str r1, [r0, #0x18]
        str r1, [r0, #0x1C]
        movs r2, #1
        str r2, [r0]
        str r1, [r0, #8]        @ AES_DINR
        str r1, [r0, #8]
        str r1, [r0, #8]
        str r1, [r0, #8]
        cbz r5, stop
    calculate:
        subs r5, #1
        bne calculate
    stop:
        wfi
        b .
    "
);

#[test]
fn stop_mode_during_a_calculation_is_refused() {
    let mut b = bench_with(STOP);
    let end = b.mcu.sim.now() + Time::from_ms(1);
    let what = "Stop mode while the AES calculates";
    assert_eq!(b.mcu.advance_to(end), refusal_of("AES", what));
    let mut b = bench_with(STOP);
    b.mcu.write(0x2000_0100, Size::Word, 60).unwrap();
    assert_eq!(b.mcu.advance_to(end), Ok(Stop::Deadline));
    assert_eq!(b.read(reg::ISR), CCF);
}

#[test]
fn accesses_without_a_meaning_are_refused() {
    let mut b = bench();
    for bit in [7, 8, 9, 10, 15, 17, 19, 26, 30] {
        b.refuses(reg::CR, 1 << bit, "a reserved bit of AES_CR");
    }
    b.refuses(reg::CR, 0b10 << 24, "a key shared by the SAES, with KMOD in AES_CR");
    for value in [0b01 << 24, 0b11 << 24, MODE] {
        b.refuses(reg::CR, value, "a reserved value of KMOD or MODE in AES_CR");
    }
    for value in [CCM | CBC, CCM | CTR, CCM | GCM] {
        b.refuses(reg::CR, value, "a reserved value of CHMOD in AES_CR");
    }
    for offset in [reg::IER, reg::ICR] {
        b.refuses(offset, 1 << 3, "a reserved bit of AES_IER or AES_ICR");
    }
    b.refuses(reg::DINR, 0, "writing AES_DINR with EN in AES_CR clear");
    let what = "reading AES_DOUTR with EN in AES_CR clear";
    assert_eq!(b.mcu.read(AES + reg::DOUTR, Size::Word), refusal_of("AES", what));
    let what = "an access to a register of the AES that is not of a word";
    assert_eq!(b.mcu.read(AES, Size::Half), refusal_of("AES", what));
    assert_eq!(b.mcu.write(AES + reg::DINR, Size::Byte, 0), refusal_of("AES", what));
}

/// RM0456 rev 7 section 11.8.22: AESRST, and a reset of the chip.
#[test]
fn a_reset_puts_the_registers_back() {
    for alone in [true, false] {
        let mut b = bench();
        b.set(reg::IER, 7).iv(&[1; 16]).set(reg::CR, CTR | DMAINEN).key(&[0; 16]).cr(0, EN);
        b.data(&[0; 4]).pass(51);
        assert!(b.requested());
        if alone {
            b.mcu.write(RCC_AHB2RSTR1, Size::Word, AESEN).unwrap();
            b.mcu.write(RCC_AHB2RSTR1, Size::Word, 0).unwrap();
        } else {
            b.mcu.reset(Reset::Software).unwrap();
            b.mcu.advance_to(b.mcu.sim.now() + Time::from_us(100)).unwrap();
            b.clock();
        }
        for register in REGISTERS.iter().filter(|register| register.offset != reg::DOUTR) {
            assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
        }
        assert!(!b.requested());
    }
}
