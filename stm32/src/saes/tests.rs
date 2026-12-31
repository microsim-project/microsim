//! Tests of the SAES on a whole STM32U545: RM0456 rev 7 chapter 50.
//!
//! The core sleeps, while the test reads and writes registers as a debugger
//! would. The messages are those of NIST SP 800-38A.

use microsim_asm::thumb_asm;
use microsim_core::sim::Stop;
use microsim_core::{Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::aes;
use crate::aes::tests::{hex, unwords, words};
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};
use crate::dma::u5::{DINC, DREQ, SINC};
use crate::rcc::u5::tests::refusal_of;
use crate::rcc::u5::{SHSION, SHSIRDY};
use crate::stm32u545::{Config, Param, Standalone, device};

/// RM0456 rev 7 table 6.
const SAES: u32 = 0x420C_0C00;
const AES: u32 = 0x420C_0000;
/// RCC_CR, RCC_AHB2ENR1, RCC_AHB2RSTR1 and RCC_CCIPR2, chapter 11.
const RCC_CR: u32 = 0x4602_0C00;
const RCC_AHB2ENR1: u32 = 0x4602_0C8C;
const RCC_AHB2RSTR1: u32 = 0x4602_0C64;
const RCC_CCIPR2: u32 = 0x4602_0CE4;
const AESEN: u32 = 1 << 16;
const RNGEN: u32 = 1 << 18;
const SAESEN: u32 = 1 << 20;
const SAESSEL: u32 = 1 << 11;
const SRAM: u32 = 0x2000_1000;

const CBC: u32 = 0b01 << 5;
const DERIVE: u32 = 0b01 << 3;
const DECRYPT: u32 = 0b10 << 3;
/// DATATYPE for bytes.
const BYTES: u32 = 0b10 << 1;

const KEY_128: &str = "2b7e151628aed2a6abf7158809cf4f3c";
const KEY_256: &str = "603deb1015ca71be2b73aef0857d7781 1f352c073b6108d72d9810a30914dff4";
/// The plaintext of SP 800-38A, two of its blocks.
const PLAIN: &str = "6bc1bee22e409f96e93d7e117393172a ae2d8a571e03ac9c9eb76fac45af8e51";
const IV: &str = "000102030405060708090a0b0c0d0e0f";
/// SP 800-38A sections F.1 and F.2: the ciphertext of `PLAIN` with ECB and CBC,
/// and a key of 128 and of 256 bits.
const CIPHERS: [(u32, [&str; 2]); 2] = [
    (
        0,
        [
            "3ad77bb40d7a3660a89ecaf32466ef97 f5d3d58503b9699de785895a96fdbaaf",
            "f3eed1bdb5d2a03c064b5a7e3db181f8 591ccb10d410ed26dc5ba74a31362870",
        ],
    ),
    (
        CBC,
        [
            "7649abac8119b246cee98e9b12e9197d 5086cb9b507219ee95db113a917678b2",
            "f58c4c04d6e5f1ba779eabfb5f7bfbd6 9cfc4e967edb808d679f777bc6702c7d",
        ],
    ),
];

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

/// The chip after its reset, with the core executing `program`.
fn bare(program: &[u8]) -> Bench {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(program, EM_ARM).unwrap()).unwrap();
    Bench { mcu }
}

/// The SAES and the AES with their clocks, after the fetch.
fn bench_with(program: &[u8]) -> Bench {
    let mut b = bare(program);
    b.shsi_start().or(RCC_AHB2ENR1, RNGEN | SAESEN | AESEN).ready();
    b
}

fn bench() -> Bench {
    bench_with(SLEEP)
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

    fn shsi_start(&mut self) -> &mut Self {
        self.or(RCC_CR, SHSION);
        while self.peek(RCC_CR) & SHSIRDY == 0 {
            self.pass(1);
        }
        self
    }

    fn pass(&mut self, cycles: u64) -> &mut Self {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        assert_eq!(self.mcu.advance_to(end), Ok(Stop::Deadline));
        self
    }

    #[track_caller]
    fn read(&mut self, offset: u32) -> u32 {
        self.peek(SAES + offset)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.poke(SAES + offset, value)
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(SAES + offset, Size::Word, value)
    }

    #[track_caller]
    fn refuses(&mut self, offset: u32, value: u32, what: &'static str) -> &mut Self {
        assert_eq!(self.write(offset, value), refusal_of("SAES", what));
        self
    }

    /// Set and clear bits of SAES_CR.
    #[track_caller]
    fn cr(&mut self, clear: u32, set: u32) -> &mut Self {
        let old = self.read(reg::CR);
        self.set(reg::CR, old & !clear | set)
    }

    /// Wait until BUSY is clear, and return the HCLK cycles that it took.
    #[track_caller]
    fn ready(&mut self) -> u64 {
        for cycles in 0..1_000 {
            if self.read(reg::SR) & BUSY == 0 {
                return cycles;
            }
            self.pass(1);
        }
        panic!("the SAES stays busy");
    }

    /// Wait for CCF, clear it, and return the HCLK cycles that it took.
    #[track_caller]
    fn wait(&mut self) -> u64 {
        for cycles in 0..1_000 {
            if self.read(reg::SR) & CCF != 0 {
                self.set(reg::ICR, CCF);
                return cycles;
            }
            self.pass(1);
        }
        panic!("no CCF");
    }

    /// Write SAES_KEYRx, whose highest one has the first bytes.
    #[track_caller]
    fn key(&mut self, key: &[u8]) -> &mut Self {
        for (index, word) in key.as_chunks::<4>().0.iter().rev().enumerate() {
            self.set(key_register(index), u32::from_be_bytes(*word));
        }
        self
    }

    /// Write SAES_IVRx.
    #[track_caller]
    fn iv(&mut self, iv: &[u8]) -> &mut Self {
        for (offset, word) in (reg::IVR0..).step_by(4).zip(iv.as_chunks::<4>().0.iter().rev()) {
            self.set(offset, u32::from_be_bytes(*word));
        }
        self
    }

    #[track_caller]
    fn data(&mut self, words: &[u32]) -> &mut Self {
        for &word in words {
            self.set(reg::DINR, word);
        }
        self
    }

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

    /// Have `words` encrypted (Mode 1) or decrypted (Mode 2 and Mode 3) with
    /// `cr` in SAES_CR, which has a hardware key, and leave EN set.
    #[track_caller]
    fn with_hardware_key(&mut self, cr: u32, decrypts: bool, data: &[u32]) -> Vec<u32> {
        self.set(reg::CR, IPRST).set(reg::CR, 0).set(reg::CR, cr);
        self.ready();
        assert_eq!(self.read(reg::SR), KEYVALID);
        if decrypts {
            self.cr(0, DERIVE | EN).wait();
            self.cr(MODE, DECRYPT);
        }
        self.iv(&hex(IV)).cr(0, EN);
        let mut output = Vec::new();
        for block in data.as_chunks::<4>().0 {
            self.data(block).wait();
            if !decrypts || cr & KMOD == 0 {
                output.extend(self.output());
            }
        }
        output
    }

    /// Wrap or share `key` with `cr`, and have the SAES decrypt it for itself.
    #[track_caller]
    fn unwrap(&mut self, cr: u32, key: &[u32]) {
        let wrapped = self.with_hardware_key(cr, false, key);
        assert_ne!(wrapped, key);
        assert_eq!(self.with_hardware_key(cr, true, &wrapped), []);
    }

    /// AES_CR with KMOD for a shared key and `bits`, and wait for it.
    #[track_caller]
    fn aes_share(&mut self, bits: u32) -> u32 {
        self.poke(AES + aes::reg::CR, SHARED | bits);
        assert_eq!(self.peek(AES + aes::reg::SR), BUSY);
        self.pass(8);
        self.peek(AES + aes::reg::SR)
    }

    /// The lines of the NVIC.
    fn requested(&mut self) -> Lines {
        *self.mcu.chip.io.interrupts(self.mcu.cycles())
    }
}

/// The offset of SAES_KEYR `index`.
fn key_register(index: usize) -> u32 {
    let index = index as u32;
    if index < 4 { reg::KEYR0 + 4 * index } else { reg::KEYR4 + 4 * (index - 4) }
}

/// A key in the words that go into SAES_DINR, the most significant first:
/// RM0456 rev 7 section 50.4.9 has DATATYPE as 00.
fn key_words(key: &str) -> Vec<u32> {
    hex(key).as_chunks::<4>().0.iter().map(|word| u32::from_be_bytes(*word)).collect()
}

/// RM0456 rev 7 section 50.7.
#[test]
fn the_registers_keep_what_they_have() {
    let mut b = bench();
    for register in REGISTERS.iter().filter(|register| register.offset != reg::DOUTR) {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    let all = KEYPROT | KEYSIZE | WRAPPED | DMAOUTEN | DMAINEN | CBC | DECRYPT | DATATYPE;
    for (offset, value, expected) in [
        (reg::CR, all, all),
        (reg::IVR0, 0x1234_5678, 0x1234_5678),
        (reg::IVR3, 0x9ABC_DEF0, 0x9ABC_DEF0),
        (reg::IER, 0xF, 0xF),
        // Write-only and read-only.
        (reg::KEYR0, 5, 0),
        (reg::SR, 0xFFFF_FFFF, BUSY),
        (reg::ISR, 0xF, 0),
        (reg::ICR, 0xFFFF_FFFF, 0),
    ] {
        assert_eq!(b.set(offset, value).read(offset), expected, "{offset:#x}");
    }
}

/// RM0456 rev 7 section 50.4.8. SAES_IVRx have the last ciphertext in CBC.
#[test]
fn ecb_and_cbc_encrypt_and_decrypt() {
    let plain = hex(PLAIN);
    for (chaining, ciphers) in CIPHERS {
        for (key, keysize, cipher) in [(KEY_128, 0, ciphers[0]), (KEY_256, KEYSIZE, ciphers[1])] {
            let (cipher, cr) = (hex(cipher), chaining | keysize | BYTES);
            let mut b = bench();
            b.set(reg::CR, cr).key(&hex(key)).iv(&hex(IV)).cr(0, EN);
            assert_eq!(b.read(reg::SR), KEYVALID);
            assert_eq!(b.blocks(&plain), cipher);
            let next = if chaining == CBC { cipher[16..].to_vec() } else { hex(IV) };
            let iv = [3, 2, 1, 0].map(|index| b.read(reg::IVR0 + 4 * index));
            assert_eq!(iv.map(u32::to_be_bytes).concat(), next);
            // SAES_IVRx cannot be written in Mode 2, nor with EN set.
            b.set(reg::CR, cr | DERIVE).key(&hex(key)).iv(&[7; 16]).cr(0, EN).wait();
            assert_eq!(b.read(reg::CR), cr | DERIVE);
            assert_ne!(b.read(reg::IVR0), 0x0707_0707);
            b.set(reg::CR, cr | DECRYPT).iv(&hex(IV)).cr(0, EN).iv(&[7; 16]);
            assert_eq!(b.blocks(&cipher), plain);
        }
    }
}

/// RM0456 rev 7 table 482, in cycles of the SHSI at 48 MHz, or at 24 MHz with
/// SAESSEL. HCLK is at 4 MHz.
#[test]
fn a_calculation_takes_the_cycles_of_the_table() {
    for (sel, divider) in [(0, 12), (SAESSEL, 6)] {
        for (keysize, key, derivation, block) in
            [(0, KEY_128, 200, 528), (KEYSIZE, KEY_256, 324, 743)]
        {
            let mut b = bench();
            b.poke(RCC_CCIPR2, sel).set(reg::CR, keysize).key(&hex(key)).cr(0, EN);
            let near = |cycles: u64, expected: u64| {
                let expected = expected.div_ceil(divider);
                assert!(cycles.abs_diff(expected) <= 1, "{cycles} {expected}");
            };
            b.data(&[0; 4]);
            near(b.wait(), block);
            b.cr(EN, DERIVE).cr(0, EN);
            near(b.wait(), derivation);
            b.cr(MODE, DECRYPT).cr(0, EN).data(&[0; 4]);
            near(b.wait(), block);
        }
    }
}

/// Without the SHSI the SAES stands still, and goes on where it was.
#[test]
fn the_saes_needs_the_shsi() {
    let mut b = bare(SLEEP);
    b.or(RCC_AHB2ENR1, RNGEN | SAESEN).pass(1_000);
    assert_eq!(b.read(reg::SR), BUSY);
    b.shsi_start().ready();
    b.key(&[0; 16]).cr(0, EN).data(&[0; 4]).pass(20);
    let cr = b.peek(RCC_CR);
    b.poke(RCC_CR, cr & !SHSION).pass(1_000);
    assert_eq!(b.read(reg::SR), KEYVALID);
    b.shsi_start();
    let rest = b.wait();
    assert!((20..=26).contains(&rest), "{rest}");
}

/// After a reset in RCC the SAES fetches a random number, with BUSY set, which
/// ends with the RNG's clock on only.
///
/// RM0456 rev 7 section 50.4.15, and the module `saes` of embassy-stm32.
#[test]
fn a_reset_in_rcc_starts_the_fetch_of_a_random_number() {
    let mut b = bare(SLEEP);
    b.shsi_start().or(RCC_AHB2ENR1, SAESEN).pass(1_000);
    assert_eq!(b.read(reg::SR), BUSY);
    // SAES_CR's configuration is not taken meanwhile, nor EN.
    b.set(reg::CR, KEYSIZE | CBC | DMAINEN);
    assert_eq!(b.read(reg::CR), DMAINEN);
    b.key(&[0; 16]);
    let what = "EN in SAES_CR while the SAES fetches a random number, with BUSY set";
    b.refuses(reg::CR, EN, what);
    b.or(RCC_AHB2ENR1, RNGEN);
    assert_eq!(b.read(reg::SR), KEYVALID);
    b.set(reg::IER, 0xF).iv(&[1; 16]);
    b.poke(RCC_AHB2RSTR1, SAESEN).poke(RCC_AHB2RSTR1, 0);
    assert_eq!(b.read(reg::SR), BUSY);
    assert_ne!(b.ready(), 0);
    for register in REGISTERS.iter().filter(|register| register.offset != reg::DOUTR) {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// The fetch begins as the SAES has its clocks and with its reset, however long
/// the SHSI and the SAES ran before.
///
/// RM0456 rev 7 sections 50.4.15 and 50.7.2.
#[test]
fn the_fetch_takes_its_whole_time() {
    let mut b = bare(SLEEP);
    b.shsi_start().or(RCC_AHB2ENR1, RNGEN).pass(1_000).or(RCC_AHB2ENR1, SAESEN);
    let first = b.ready();
    assert_ne!(first, 0);
    b.pass(1_000).poke(RCC_AHB2RSTR1, SAESEN).poke(RCC_AHB2RSTR1, 0);
    assert!(b.ready().abs_diff(first) <= 2);
}

/// Clearing flags in SAES_ICR leaves a key that is half written, unless KEIF
/// was set.
///
/// RM0456 rev 7 section 50.4.15.
#[test]
fn clearing_other_flags_keeps_a_half_written_key() {
    let mut b = bench();
    b.set(key_register(0), 1).set(key_register(1), 2).set(reg::ICR, CCF);
    b.set(key_register(2), 3).set(key_register(3), 4);
    assert_eq!(b.read(reg::SR), KEYVALID);
}

/// RM0456 rev 7 section 50.7.1: IPRST puts the registers back, and "must be low
/// while writing any configuration registers".
#[test]
fn the_software_reset_puts_the_registers_back() {
    let mut b = bench();
    b.set(reg::CR, CBC).key(&[0; 16]).iv(&[1; 16]).set(reg::IER, 7).cr(0, EN);
    b.data(&[0; 4]).set(reg::CR, IPRST | CBC);
    assert_eq!(b.read(reg::CR), IPRST);
    b.refuses(reg::CR, CBC, "writing SAES_CR while its IPRST is set");
    let what = "writing a register of the SAES while IPRST in SAES_CR is set";
    b.refuses(reg::IER, 1, what).set(reg::CR, 0).pass(100);
    for register in REGISTERS.iter().filter(|register| register.offset != reg::DOUTR) {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// RM0456 rev 7 section 50.7.1: the test mode key is "0xA5A5...A5A5".
#[test]
fn the_test_mode_key_is_the_constant() {
    for (keysize, len) in [(0, 16), (KEYSIZE, 32)] {
        let mut b = bench();
        b.set(reg::CR, keysize).key(&vec![0xA5; len]).cr(0, EN);
        let expected = b.blocks(&hex(PLAIN));
        b.set(reg::CR, keysize | TEST_KEY).ready();
        b.cr(0, EN);
        assert_eq!(b.blocks(&hex(PLAIN)), expected);
    }
}

/// A hardware key is loaded with BUSY set and KEYVALID clear, and the same
/// KEYSEL loads it once.
///
/// RM0456 rev 7 sections 50.4.12 and 50.7.1.
#[test]
fn keysel_loads_a_hardware_key() {
    let mut b = bench();
    b.key(&[1; 16]).set(reg::CR, DHUK);
    assert_eq!(b.read(reg::SR), BUSY);
    // What is written meanwhile is ignored, and EN needs the key.
    b.pass(30).set(reg::CR, DHUK | EN | CBC);
    assert_eq!(b.read(reg::CR), DHUK);
    assert!((1..20).contains(&b.ready()));
    assert_eq!(b.read(reg::SR), KEYVALID);
    b.set(reg::CR, DHUK | KEYPROT | BYTES);
    assert_eq!(b.read(reg::SR), KEYVALID);
    let what = "writing SAES_KEYRx with EN or KEYSEL in SAES_CR set";
    b.refuses(reg::KEYR0, 1, what);
    // Another one erases the key.
    b.set(reg::CR, TEST_KEY);
    assert_eq!(b.read(reg::SR), BUSY);
    b.ready();
    b.set(reg::CR, 0);
    assert_eq!(b.read(reg::SR), 0);
}

/// RM0456 rev 7 section 50.7.1: with KEYSIZE set, the key has 256 bits.
#[test]
fn the_halves_of_a_long_dhuk_differ() {
    let words = hardware_key(DHUK | KEYSIZE, false).words;
    assert_ne!(words[..4], words[4..]);
}

/// The DHUK is the same in each chip and depends on KMOD, CHMOD and KEYSIZE.
///
/// RM0456 rev 7 sections 3.8.1 and 50.4.9. It is the model's own.
#[test]
fn the_dhuk_depends_on_its_context() {
    let plain = words(&hex(PLAIN));
    let mut ciphers = Vec::new();
    for keysize in [0, KEYSIZE] {
        for context in [0, CBC, WRAPPED, WRAPPED | CBC, SHARED, SHARED | CBC] {
            let cr = DHUK | keysize | context;
            let cipher = bench().with_hardware_key(cr, false, &plain);
            assert_eq!(bench().with_hardware_key(cr, false, &plain), cipher);
            if context & KMOD == 0 {
                assert_eq!(bench().with_hardware_key(cr, true, &cipher), plain);
            }
            ciphers.push(cipher);
        }
    }
    ciphers.sort();
    ciphers.dedup();
    assert_eq!(ciphers.len(), 12);
    // The key is that of the context in SAES_CR also if that came after KEYSEL,
    // as ST's HAL has it.
    let mut b = bench();
    b.set(reg::CR, DHUK).ready();
    b.cr(0, WRAPPED);
    assert_eq!(b.read(reg::SR), BUSY);
    b.ready();
    b.cr(0, EN);
    let late = b.data(&plain[..4]).wait();
    assert_ne!(late, 0);
    let late = b.output().to_vec();
    assert_eq!(late, bench().with_hardware_key(DHUK | WRAPPED, false, &plain[..4]));
}

/// A wrapped key that is decrypted goes into SAES_KEYRx and not to
/// SAES_DOUTR, and KEYSEL is cleared.
///
/// RM0456 rev 7 section 50.4.9.
#[test]
fn the_saes_uses_a_wrapped_key() {
    for (chaining, ciphers) in CIPHERS {
        for datatype in [0, BYTES] {
            for (key, keysize, cipher) in [(KEY_128, 0, ciphers[0]), (KEY_256, KEYSIZE, ciphers[1])]
            {
                let mut b = bench();
                let cr = DHUK | WRAPPED | keysize | chaining | datatype;
                b.unwrap(cr, &key_words(key));
                assert_eq!(b.read(reg::CR), cr & !KEYSEL | DECRYPT | EN);
                assert_eq!(b.read(reg::DOUTR), 0);
                assert_eq!(b.read(reg::SR), RDERR | KEYVALID);
                assert_eq!(b.read(reg::ISR), RWEIF);
                let what = "a wrapped or shared key in the SAES (KMOD) without a hardware key";
                b.refuses(reg::DINR, 0, what);
                b.set(reg::CR, keysize | chaining | BYTES).iv(&hex(IV)).cr(0, EN);
                assert_eq!(b.blocks(&hex(PLAIN)), hex(cipher));
                // It is for the SAES alone.
                b.cr(EN, 0).cr(0, SHARED);
                assert_eq!(b.aes_share(keysize), 0);
            }
        }
    }
}

/// EN may be cleared between the two blocks of a key of 256 bits.
///
/// RM0456 rev 7 section 50.4.9: "repeat steps 10 and 11 if KEYSIZE is 256
/// bits", of which step 10 sets EN.
#[test]
fn a_long_key_is_unwrapped_in_two_steps() {
    let mut b = bench();
    let cr = DHUK | WRAPPED | KEYSIZE;
    let wrapped = b.with_hardware_key(cr, false, &key_words(KEY_256));
    b.with_hardware_key(cr, true, &wrapped[..4]);
    assert_eq!(b.read(reg::CR) & KEYSEL, DHUK);
    b.cr(EN, 0).cr(0, EN).data(&wrapped[4..]).wait();
    b.set(reg::CR, KEYSIZE | BYTES).cr(0, EN);
    assert_eq!(b.blocks(&hex(PLAIN)), hex(CIPHERS[0].1[1]));
    // Another key in between starts over.
    b.with_hardware_key(cr, true, &wrapped[..4]);
    b.set(reg::CR, 0).set(reg::CR, cr).ready();
    b.set(reg::ICR, FLAGS).cr(0, DERIVE | EN).wait();
    b.cr(MODE, DECRYPT).cr(0, EN);
    for block in wrapped.as_chunks::<4>().0 {
        b.data(block).wait();
    }
    b.set(reg::CR, KEYSIZE | BYTES).cr(0, EN);
    assert_eq!(b.blocks(&hex(PLAIN)), hex(CIPHERS[0].1[1]));
}

/// The AES takes a key that the SAES has decrypted with KMOD as 10, as often as
/// it asks.
///
/// RM0456 rev 7 sections 49.4.13 and 50.4.10.
#[test]
fn the_aes_takes_a_shared_key() {
    for (key, keysize, cipher) in
        [(KEY_128, 0, CIPHERS[0].1[0]), (KEY_256, KEYSIZE, CIPHERS[0].1[1])]
    {
        let mut b = bench();
        b.unwrap(DHUK | SHARED | keysize, &key_words(key));
        for _ in 0..2 {
            assert_eq!(b.aes_share(keysize), KEYVALID);
            let what = "EN in AES_CR with KMOD still that of a shared key";
            let write = b.mcu.write(AES, Size::Word, SHARED | keysize | EN);
            assert_eq!(write, refusal_of("AES", what));
            let write = b.mcu.write(AES + aes::reg::KEYR0, Size::Word, 0);
            let what = "writing AES_KEYRx with EN or KMOD in AES_CR set";
            assert_eq!(write, refusal_of("AES", what));
            b.poke(AES, keysize | BYTES).poke(AES, keysize | BYTES | EN);
            for word in &words(&hex(PLAIN))[..4] {
                b.poke(AES + aes::reg::DINR, *word);
            }
            b.pass(80);
            let output = [(); 4].map(|()| b.peek(AES + aes::reg::DOUTR));
            assert_eq!(unwords(&output, 16), hex(cipher)[..16]);
            b.poke(AES, keysize);
            let write = b.mcu.write(AES, Size::Word, SHARED | keysize);
            let what = "a key from the SAES (AES_CR KMOD) while the AES has one";
            assert_eq!(write, refusal_of("AES", what));
            b.poke(AES, IPRST).poke(AES, 0);
        }
        // Instead of being shared, the SAES can use it.
        b.set(reg::CR, keysize | BYTES).cr(0, EN);
        assert_eq!(b.blocks(&hex(PLAIN)), hex(cipher));
        // And then does not share it any more.
        b.cr(EN, 0).cr(0, SHARED);
        assert_eq!(b.aes_share(keysize), 0);
        assert_eq!(b.peek(AES + aes::reg::ISR), KEIF);
    }
}

/// Without a key to take, the AES has KEIF and no KEYVALID.
///
/// RM0456 rev 7 sections 49.4.13 and 50.7.18.
#[test]
fn the_aes_has_a_key_error_without_a_shared_key() {
    let shared = || {
        let mut b = bench();
        b.unwrap(DHUK | SHARED, &key_words(KEY_128));
        b
    };
    let fails = |mut b: Bench| {
        assert_eq!(b.aes_share(0), 0);
        assert_eq!(b.peek(AES + aes::reg::ISR), KEIF);
        assert_eq!(b.read(reg::ISR) & KEIF, 0);
    };
    fails(bench());
    // A key of the software, and the DHUK itself.
    let mut b = bench();
    b.key(&[0; 16]).set(reg::CR, SHARED);
    fails(b);
    let mut b = bench();
    b.set(reg::CR, DHUK | SHARED).ready();
    fails(b);
    // One that was decrypted for the SAES alone.
    let mut b = bench();
    b.unwrap(DHUK | WRAPPED, &key_words(KEY_128));
    b.cr(EN | KMOD, SHARED);
    assert_eq!(b.read(reg::SR), KEYVALID);
    fails(b);
    // The DHUK again, another key, and the two resets.
    let mut b = shared();
    b.cr(EN, DHUK).ready();
    fails(b);
    let mut b = shared();
    b.cr(EN, 0).key(&[0; 16]);
    fails(b);
    let mut b = shared();
    b.set(reg::CR, IPRST);
    fails(b);
    let mut b = shared();
    b.poke(RCC_AHB2RSTR1, SAESEN).poke(RCC_AHB2RSTR1, 0);
    fails(b);
    // KEYVALID is cleared before the end of the transfer.
    let mut b = shared();
    b.poke(AES, SHARED).pass(4).cr(EN, 0).set(reg::KEYR0, 0).pass(4);
    assert_eq!(b.peek(AES + aes::reg::SR), 0);
    assert_eq!(b.peek(AES + aes::reg::ISR), KEIF);
}

/// RM0456 rev 7 section 50.4.10: with another KEYSIZE "the key sharing fails
/// and the KEIF flag is raised in both peripherals".
#[test]
fn a_shared_key_of_another_size_is_an_error_in_both() {
    let mut b = bench();
    b.unwrap(DHUK | SHARED, &key_words(KEY_128));
    b.set(reg::IER, KEIF).poke(AES + aes::reg::IER, KEIF);
    assert_eq!(b.requested(), Lines::NONE);
    b.poke(AES, SHARED | KEYSIZE).pass(12);
    // RM0456 rev 7 table 186.
    let mut both = Lines::line(28);
    both |= Lines::line(93);
    assert_eq!(b.requested(), both);
    assert_eq!(b.read(reg::ISR), KEIF);
    assert_eq!(b.read(reg::SR), 0);
    assert_eq!(b.peek(AES + aes::reg::ISR), KEIF);
    assert_eq!(b.peek(AES + aes::reg::SR), 0);
    // The key is lost: "the whole key sharing process starting from the SAES
    // peripheral must be restarted".
    b.poke(AES, IPRST).poke(AES, 0).poke(AES, SHARED).pass(12);
    assert_eq!(b.peek(AES + aes::reg::ISR), KEIF);
}

/// RM0456 rev 7 section 50.4.12: the registers are written in ascending or
/// descending order.
#[test]
fn a_key_in_another_order_is_an_error() {
    let mut b = bench();
    b.set(reg::KEYR0, 0);
    assert_eq!(b.read(reg::SR), BUSY);
    b.set(reg::KEYR0 + 8, 0);
    assert_eq!((b.read(reg::SR), b.read(reg::ISR)), (0, KEIF));
    // "KEIF must be cleared by the application software, otherwise KEYVALID
    // cannot be set."
    b.key(&[0; 16]);
    assert_eq!(b.read(reg::SR), 0);
    b.set(reg::CR, DHUK).ready();
    assert_eq!(b.read(reg::SR), 0);
    b.set(reg::ICR, CCF);
    assert_eq!(b.read(reg::SR), 0);
    // So does the same KEYSEL while KEYVALID is 0. The flag may be cleared
    // meanwhile.
    b.set(reg::CR, DHUK).pass(30).set(reg::ICR, KEIF);
    assert!(b.ready() < 20);
    assert_eq!(b.read(reg::SR), KEYVALID);
    let mut b = bench();
    b.set(reg::KEYR0 + 4, 0).set(reg::CR, DHUK).ready();
    // Section 50.4.15: "clearing the KEIF flag automatically restarts the key
    // selection process."
    b.set(reg::ICR, KEIF);
    assert_eq!(b.read(reg::SR), BUSY);
    b.ready();
    assert_eq!(b.read(reg::SR), KEYVALID);
    let mut b = bench();
    for index in (0..4).rev() {
        b.set(key_register(index), 0);
    }
    assert_eq!(b.read(reg::SR), KEYVALID);
}

/// RM0456 rev 7 section 50.4.15.
#[test]
fn an_unexpected_access_to_the_data_is_an_error() {
    let mut b = bench();
    b.key(&[0; 16]).cr(0, EN);
    assert_eq!(b.read(reg::DOUTR), 0);
    assert_eq!((b.read(reg::SR), b.read(reg::ISR)), (RDERR | KEYVALID, RWEIF));
    b.set(reg::ICR, RWEIF);
    assert_eq!((b.read(reg::SR), b.read(reg::ISR)), (KEYVALID, 0));
    b.data(&[0; 5]);
    assert_eq!((b.read(reg::SR), b.read(reg::ISR)), (WRERR | KEYVALID, RWEIF));
    b.wait();
    // FIPS 197 with 0s: the write had no effect.
    assert_eq!(b.set(reg::DINR, 1).output()[0], 0x66E9_4BD4);
    assert_eq!(b.read(reg::ISR), RWEIF);
}

/// RM0456 rev 7 section 50.5 and table 186.
#[test]
fn the_flags_request_the_interrupt() {
    for (ier, isr) in [(CCF, CCF | RWEIF), (RWEIF, RWEIF)] {
        let mut b = bench();
        b.set(reg::IER, ier).key(&[0; 16]).cr(0, EN).data(&[0; 4]);
        assert_eq!(b.requested(), Lines::NONE);
        b.set(reg::DINR, 0);
        assert_eq!(b.requested() != Lines::NONE, ier == RWEIF);
        b.pass(60);
        assert_eq!(b.requested(), Lines::line(28));
        assert_eq!(b.read(reg::ISR), isr | CCF);
        b.set(reg::ICR, 0xF);
        assert_eq!(b.requested(), Lines::NONE);
    }
}

/// RM0456 rev 7 section 50.4.14 and table 137: `saes_in_dma` and
/// `saes_out_dma` are the requests 103 and 104.
#[test]
fn the_dma_feeds_and_empties_the_saes() {
    let mut b = bench();
    for (index, &word) in (0..).zip(&words(&hex(PLAIN))) {
        b.poke(SRAM + 4 * index, word);
    }
    let out = SRAM + 0x100;
    let (din, dout) = (SAES + reg::DINR, SAES + reg::DOUTR);
    channel(&mut b.mcu, GPDMA, 0, [FIXED_WORDS | SINC, 103 | DREQ, 32, SRAM, din]).unwrap();
    channel(&mut b.mcu, GPDMA, 1, [FIXED_WORDS | DINC, 104, 32, dout, out]).unwrap();
    // With TrustZone off, the DMA is no other security context than the core.
    let cr = KEYPROT | CBC | BYTES;
    b.set(reg::CR, cr).key(&hex(KEY_128)).iv(&hex(IV)).cr(0, EN).pass(100);
    assert_eq!(b.read(reg::IVR3), 0x0001_0203);
    b.cr(0, DMAINEN | DMAOUTEN).pass(400);
    let words: Vec<u32> = (0..8).map(|index| b.peek(out + 4 * index)).collect();
    assert_eq!(unwords(&words, 32), hex(CIPHERS[1].1[0]));
}

/// With EN set and not cleared, SAES_CR's configuration cannot change.
///
/// RM0456 rev 7 section 50.7.1.
#[test]
fn the_configuration_is_kept_while_enabled() {
    let mut b = bench();
    // "The bit cannot be set as long as KEYVALID = 0."
    b.set(reg::CR, EN);
    assert_eq!(b.read(reg::CR), 0);
    b.key(&[0; 16]).set(reg::CR, EN);
    b.set(reg::CR, DHUK | WRAPPED | KEYPROT | KEYSIZE | CBC | DECRYPT | BYTES | DMAINEN | EN);
    assert_eq!(b.read(reg::CR), EN | DMAINEN);
    // Clearing EN drops what a block has so far.
    b.data(&[1; 2]).set(reg::CR, 0).set(reg::CR, EN).data(&[0; 4]).wait();
    assert_eq!(b.output()[0], 0x66E9_4BD4);
    b.data(&[0; 4]).set(reg::CR, 0).pass(100);
    assert_eq!(b.read(reg::ISR), 0);
}

#[test]
fn accesses_without_a_meaning_are_refused() {
    let mut b = bench();
    for bit in [7, 8, 9, 10, 13, 14, 15, 17, 20, 21, 22, 23] {
        b.refuses(reg::CR, 1 << bit, "a reserved bit of SAES_CR");
    }
    for value in [KMOD, 1 << 26, 1 << 27, MODE] {
        b.refuses(reg::CR, value, "a reserved value of KMOD, KSHAREID or MODE in SAES_CR");
    }
    for value in [0b10 << 5, 0b11 << 5, 1 << 16, 1 << 16 | CBC] {
        let what = "a chaining mode in SAES_CR (CHMOD) other than ECB and CBC";
        b.refuses(reg::CR, value, what);
    }
    for value in [0b010 << 28, 0b100 << 28] {
        let what = "the boot hardware key (SAES_CR KEYSEL), which a secure application loads";
        b.refuses(reg::CR, value, what);
    }
    for value in [0b011 << 28, 0b101 << 28, 0b110 << 28] {
        b.refuses(reg::CR, value, "a reserved value of KEYSEL in SAES_CR");
    }
    b.refuses(reg::IER, 1 << 4, "a reserved bit of SAES_IER");
    b.refuses(reg::DINR, 0, "writing SAES_DINR with EN in SAES_CR clear");
    let what = "reading SAES_DOUTR with EN in SAES_CR clear";
    assert_eq!(b.mcu.read(SAES + reg::DOUTR, Size::Word), refusal_of("SAES", what));
    let what = "an access to a register of the SAES that is not of a word";
    assert_eq!(b.mcu.read(SAES, Size::Half), refusal_of("SAES", what));
    assert_eq!(b.mcu.write(SAES + reg::DINR, Size::Byte, 0), refusal_of("SAES", what));
}

/// RM0456 rev 7 sections 50.4.5 and 50.4.9.
#[test]
fn an_enable_that_does_not_fit_the_key_is_refused() {
    let mut b = bench();
    b.key(&[0; 16]);
    let what = "EN in SAES_CR with another KEYSIZE than that of the key";
    b.refuses(reg::CR, KEYSIZE | EN, what).set(reg::CR, 0);
    b.refuses(reg::CR, DECRYPT | EN, "decryption by the SAES without the key derivation");
    let what = "a wrapped or shared key in the SAES (KMOD) without a hardware key";
    b.refuses(reg::CR, WRAPPED | EN, what);
    b.set(reg::CR, DERIVE).set(reg::CR, DERIVE | EN).wait();
    b.refuses(reg::CR, EN, "using the key for decryption of the SAES for something else");
}

/// Go into Stop 0 mode as the AES takes a key.
const STOP_AES: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x420C0000
        ldr r2, =0xE000ED10     @ SCR
        movs r3, #4
        str r3, [r2]
        ldr r1, =0x02000000
        ldr r5, =0x20000100
    wait:
        ldr r4, [r5]            @ until the test has set it
        cmp r4, #0
        beq wait
        str r1, [r0]            @ AES_CR
        wfi
        b .
    "
);

#[test]
fn stop_mode_while_the_aes_takes_a_key_is_refused() {
    let mut b = bench_with(STOP_AES);
    b.poke(0x2000_0100, 1);
    let end = b.mcu.sim.now() + Time::from_ms(1);
    assert_eq!(b.mcu.advance_to(end), refusal_of("AES", "Stop mode while the AES calculates"));
}

/// Encrypt a block, and go into Stop 0 mode right then or after as many turns
/// of a loop as the parameter has.
const STOP: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x420C0C00
        ldr r2, =0xE000ED10     @ SCR
        movs r3, #4
        str r3, [r2]
        ldr r5, =0x20000100
    wait:
        ldr r4, [r5]            @ until the test has set it
        cmp r4, #0
        beq wait
        movs r1, #0
        str r1, [r0, #0x10]     @ SAES_KEYR0 to SAES_KEYR3
        str r1, [r0, #0x14]
        str r1, [r0, #0x18]
        str r1, [r0, #0x1C]
        movs r2, #1
        str r2, [r0]
        str r1, [r0, #8]        @ SAES_DINR
        str r1, [r0, #8]
        str r1, [r0, #8]
        str r1, [r0, #8]
    calculate:
        subs r4, #1
        bne calculate
        wfi
        b .
    "
);

#[test]
fn stop_mode_during_a_calculation_is_refused() {
    for (turns, expected) in
        [(1, refusal_of("SAES", "Stop mode while the SAES works")), (60, Ok(Stop::Deadline))]
    {
        let mut b = bench_with(STOP);
        b.poke(0x2000_0100, turns);
        let end = b.mcu.sim.now() + Time::from_ms(1);
        assert_eq!(b.mcu.advance_to(end), expected);
    }
}
