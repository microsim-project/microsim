//! Tests of the HASH on a whole STM32U545: RM0456 rev 7 chapter 51.
//!
//! Most have the core sleep while the test reads and writes registers as a
//! debugger would. Those of the stalls run a program.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Reset;
use microsim_core::sim::{Stop, Time};
use microsim_core::{Fault, Lines};
use microsim_loader::{EM_ARM, elf_parse};
use sha2::Sha256;
use sha2::digest::Digest;

use super::*;
use crate::dma::u5::tests::{FIXED_WORDS, GPDMA, channel};
use crate::dma::u5::{BNDT, DREQ, SINC, TCF, reg as dma};
use crate::rcc::u5::tests::refusal_of;
use crate::stm32u545::{Config, Param, Standalone, device};

/// RM0456 rev 7 table 6.
const HASH: u32 = 0x420C_0400;
/// RCC_AHB2ENR1 and RCC_AHB2RSTR1, sections 11.8.31 and 11.8.22.
const RCC_AHB2ENR1: u32 = 0x4602_0C8C;
const RCC_AHB2RSTR1: u32 = 0x4602_0C64;
const HASHEN: u32 = 1 << 17;
const SRAM: u32 = 0x2000_1000;

// ALGO, section 51.6.1.
const SHA1: u32 = 0b00 << 17;
const MD5: u32 = 0b01 << 17;
const SHA224: u32 = 0b10 << 17;
const SHA256: u32 = 0b11 << 17;
/// DATATYPE for bytes.
const BYTES: u32 = 0b10 << 4;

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

/// The chip with its core asleep, and the HASH clocked.
fn bench() -> Bench {
    let mut b = bench_with(SLEEP);
    b.pass(100);
    b
}

/// `bytes` in words as software reads them from memory, with 1s after the last.
fn words(bytes: &[u8]) -> Vec<u32> {
    let word = |chunk: &[u8]| {
        let mut word = [0xFF; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        u32::from_le_bytes(word)
    };
    bytes.chunks(4).map(word).collect()
}

/// NBLW for `bytes`.
fn nblw(bytes: &[u8]) -> u32 {
    8 * (bytes.len() % 4) as u32
}

/// A message that differs in each byte.
fn message(len: usize) -> Vec<u8> {
    (0..len).map(|index| (index * 37 + 11) as u8).collect()
}

fn sha256(bytes: &[u8]) -> String {
    Sha256::digest(bytes).iter().map(|byte| format!("{byte:02x}")).collect()
}

impl Bench {
    fn clock(&mut self) {
        let old = self.mcu.read(RCC_AHB2ENR1, Size::Word).unwrap();
        self.mcu.write(RCC_AHB2ENR1, Size::Word, old | HASHEN).unwrap();
    }

    fn pass(&mut self, cycles: u64) -> &mut Self {
        let end = self.mcu.time_of_cycle(self.mcu.cycles() + cycles);
        assert_eq!(self.mcu.advance_to(end), Ok(Stop::Deadline));
        self
    }

    fn write(&mut self, offset: u32, value: u32) -> Result<(), Fault> {
        self.mcu.write(HASH + offset, Size::Word, value)
    }

    #[track_caller]
    fn set(&mut self, offset: u32, value: u32) -> &mut Self {
        self.write(offset, value).unwrap();
        self
    }

    fn read(&mut self, offset: u32) -> u32 {
        self.mcu.read(HASH + offset, Size::Word).unwrap()
    }

    /// The bits of HASH_SR in `mask`.
    fn status(&mut self, mask: u32) -> u32 {
        self.read(reg::SR) & mask
    }

    /// NBWE and NBWP.
    fn counts(&mut self) -> [u32; 2] {
        let sr = self.read(reg::SR);
        [sr >> 16 & 0x1F, sr >> 9 & 0x1F]
    }

    /// Wait for the calculation that runs, and return its cycles.
    fn wait(&mut self) -> u64 {
        let mut cycles = 0;
        while self.status(BUSY) != 0 {
            self.pass(1);
            cycles += 1;
        }
        cycles
    }

    /// Write words to HASH_DIN, without stalls.
    #[track_caller]
    fn data(&mut self, words: &[u32]) -> &mut Self {
        for &word in words {
            self.wait();
            self.set(reg::DIN, word);
        }
        self
    }

    /// Write a message or a key, and have it calculated.
    #[track_caller]
    fn feed(&mut self, bytes: &[u8]) -> &mut Self {
        self.set(reg::STR, nblw(bytes)).data(&words(bytes)).set(reg::STR, DCAL);
        self.wait();
        self
    }

    /// The digest of `words` words.
    fn digest(&mut self, words: u32) -> String {
        assert_eq!(self.status(DCIS | DINIS | BUSY), DCIS | DINIS);
        (0..words).map(|word| format!("{:08x}", self.read(reg::HR0 + 4 * word))).collect()
    }

    /// Put `bytes` into the SRAM, and have channel 0 of the GPDMA write them to
    /// the HASH.
    fn dma(&mut self, bytes: &[u8]) -> &mut Self {
        let words = words(bytes);
        for (index, &word) in (0..).zip(&words) {
            self.mcu.write(SRAM + 4 * index, Size::Word, word).unwrap();
        }
        let bytes = 4 * words.len() as u32;
        channel(&mut self.mcu, GPDMA, 0, [FIXED_WORDS | SINC, REQUEST, bytes, SRAM, DIN]).unwrap();
        self
    }

    /// The bytes that channel 0 has left.
    fn left(&mut self) -> u32 {
        self.mcu.read(GPDMA.2 + dma::BR1, Size::Word).unwrap() & BNDT
    }

    fn requested(&mut self) -> bool {
        let lines = *self.mcu.chip.io.interrupts(self.mcu.cycles());
        assert!(lines == Lines::NONE || lines == Lines::line(96));
        lines != Lines::NONE
    }

    #[track_caller]
    fn refuses(&mut self, offset: u32, value: u32, what: &'static str) {
        assert_eq!(self.write(offset, value), refusal_of("HASH", what));
    }

    /// The registers of section 51.4.8.
    fn save(&mut self) -> Vec<(u32, u32)> {
        let context = (0..54).map(|x| reg::CSR0 + 4 * x);
        let saved = [reg::IMR, reg::STR, reg::CR].into_iter().chain(context);
        saved.map(|offset| (offset, self.read(offset))).collect()
    }

    fn restore(&mut self, saved: &[(u32, u32)]) -> &mut Self {
        for &(offset, value) in &saved[..3] {
            self.set(offset, value);
        }
        self.set(reg::CR, saved[2].1 | INIT);
        for &(offset, value) in &saved[3..] {
            self.set(offset, value);
        }
        self
    }
}

const DIN: u32 = HASH + reg::DIN;
/// GPDMA_CxTR2: `hash_in_dma` of table 137.
const REQUEST: u32 = 89 | DREQ;

/// RM0456 rev 7 sections 51.6.1 to 51.6.7.
#[test]
fn the_registers_keep_what_they_have() {
    let mut b = bench();
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
    for (offset, value, expected) in [
        (reg::CR, 0x0007_2070, 0x0007_2070),
        // The counts are read-only.
        (reg::CR, 0x0000_1F00, 0),
        (reg::STR, 0x1F, 0x1F),
        (reg::IMR, 3, 3),
        (reg::HRA0, 5, 0),
        (reg::HR7, 5, 0),
    ] {
        assert_eq!(b.set(offset, value).read(offset), expected);
    }
}

/// RM0456 rev 7 section 51.4.6 has the digest of "abc" for SHA-1, FIPS 180-4's
/// examples and RFC 1321's have the others. Table 485 has the registers.
#[test]
fn each_algorithm_gives_its_digest() {
    for (algorithm, digest, empty) in [
        (MD5, "900150983cd24fb0d6963f7d28e17f72", "d41d8cd98f00b204e9800998ecf8427e"),
        (
            SHA1,
            "a9993e364706816aba3e25717850c26c9cd0d89d",
            "da39a3ee5e6b4b0d3255bfef95601890afd80709",
        ),
        (
            SHA224,
            "23097d223405d8228642a477bda255b32aadbce4bda0b3f7e36c9da7",
            "d14a028c2a3a2bc9476102bb288234c415a2b01f828ea62ac5b3e42f",
        ),
        (
            SHA256,
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        ),
    ] {
        let words = digest.len() as u32 / 8;
        let mut b = bench();
        b.set(reg::CR, algorithm | BYTES | INIT).feed(b"abc");
        assert_eq!(b.digest(words), digest);
        // The others read as 0, and the first five have an alias.
        assert!((words..8).all(|word| b.read(reg::HR0 + 4 * word) == 0));
        for word in 0..5 {
            assert_eq!(b.read(reg::HRA0 + 4 * word), b.read(reg::HR0 + 4 * word));
        }
        b.set(reg::CR, algorithm | BYTES | INIT);
        assert_eq!(b.read(reg::HR0), 0);
        assert_eq!(b.feed(b"").digest(words), empty);
    }
}

/// RM0456 rev 7 section 51.4.4 and figure 502.
#[test]
fn datatype_swaps_the_data() {
    // The first word of a message of 60 bits, and the second.
    let bits = [0x0123_4567, 0x89AB_CDE0];
    let mut digests = Vec::new();
    let half_words = [0x4567_0123, 0xCDE0_89AB];
    let bytes = [0x6745_2301, 0xE0CD_AB89];
    let reversed = [0xE6A2_C480, 0x07B3_D591];
    for (datatype, words) in [bits, half_words, bytes, reversed].iter().enumerate() {
        let mut b = bench();
        b.set(reg::CR, SHA256 | (datatype as u32) << 4 | INIT).set(reg::STR, 28);
        b.data(words).set(reg::STR, DCAL).wait();
        digests.push(b.digest(8));
    }
    let word = |index: usize| u32::from_str_radix(&digests[0][8 * index..][..8], 16).unwrap();
    let expected = Message::new(Algorithm::Sha256).finish(&bits, 28).0;
    assert!((0..8).all(|index| word(index) == expected[index]));
    assert!(digests.iter().all(|digest| *digest == digests[0]));
}

/// RM0456 rev 7 section 51.4.5: messages of one to four blocks, at every fill
/// of the last one.
#[test]
fn messages_of_several_blocks_are_hashed() {
    let mut b = bench();
    for len in (1..=200).step_by(7).chain([55, 56, 60, 63, 64, 65, 68, 128, 132]) {
        let bytes = message(len);
        b.set(reg::CR, SHA256 | BYTES | INIT).feed(&bytes);
        assert_eq!(b.digest(8), sha256(&bytes), "{len}");
    }
}

/// RM0456 rev 7 section 51.4.7: the example of the manual, which writes words
/// without swapping them.
#[test]
fn the_hmac_of_the_manual_is_calculated() {
    let key: Vec<u32> = (0..16).map(|index| 0x0001_0203 + index * 0x0404_0404).collect();
    let message: Vec<u32> =
        words(b"Sample message for keylen=blocklen").into_iter().map(u32::swap_bytes).collect();
    let mut b = bench();
    b.set(reg::CR, SHA1 | MODE | INIT).data(&key).set(reg::STR, DCAL).wait();
    // The key alone gives no digest.
    assert_eq!((b.status(DCIS | DINIS), b.counts()), (DINIS, [17, 0]));
    b.data(&message).set(reg::STR, 16).set(reg::STR, DCAL).wait();
    assert_eq!(b.status(DCIS | DINIS), DINIS);
    b.data(&key).set(reg::STR, 0).set(reg::STR, DCAL).wait();
    assert_eq!(b.digest(5), "5fd596ee78d5553c8ff4e72d266dfd192366da29");
}

/// RM0456 rev 7 section 51.4.7: with LKEY "the hash of the key is used instead
/// of the real key". The keys and messages are those of RFC 2202 and RFC 4231.
#[test]
fn hmacs_have_short_and_long_keys() {
    let short = (&b"Jefe"[..], &b"what do ya want for nothing?"[..], 0);
    let long = |len| {
        let message = &b"Test Using Larger Than Block-Size Key - Hash Key First"[..];
        (&[0xAA; 131][..len], message, LKEY)
    };
    for (algorithm, (key, message, lkey), expected) in [
        (MD5, short, "750c783e6ab0b503eaa86e310a5db738"),
        (MD5, long(80), "6b1ab7fe4bd7bf8f0b62e6ce61b9d0cd"),
        (SHA1, short, "effcdf6ae5eb2fa2d27416d5f184df9c259a7c79"),
        (SHA1, long(80), "aa4ae5e15272d00e95705637ce8a3b55ed402112"),
        (SHA224, short, "a30e01098bc6dbbf45690f3a7e9e6d0f8bbea2a39e6148008fd05e44"),
        (SHA224, long(131), "95e9a0db962095adaebe9b2d6f0dbce2d499f112f2d2b7273fa6870e"),
        (SHA256, short, "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843"),
        (
            SHA256,
            (b"Jefe!", short.1, 0),
            "5343841cbe5a5202b717005e774dd9504757c6b59b281dda63322ff6fde62915",
        ),
        (SHA256, long(131), "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54"),
    ] {
        let mut b = bench();
        b.set(reg::CR, algorithm | BYTES | MODE | lkey | INIT);
        b.feed(key).feed(message).feed(key);
        assert_eq!(b.digest(expected.len() as u32 / 8), expected);
        // The garbage after a key does not count, as all of it is in place.
        assert_eq!(b.status(DINNE), 0);
    }
}

/// RM0456 rev 7 section 51.4.11, table 486: 66 cycles for a block, and 82 for
/// one of SHA-1. The last block of a message takes "1 to 2.5" of them. The
/// model has one or two.
#[test]
fn a_block_takes_the_cycles_of_the_table() {
    for (algorithm, cycles) in [(MD5, 66), (SHA1, 82), (SHA224, 66), (SHA256, 66)] {
        let mut b = bench();
        b.set(reg::CR, algorithm | INIT).data(&[0; 17]);
        assert_eq!(b.wait(), cycles);
        b.data(&[0; 12]).set(reg::STR, DCAL);
        assert_eq!(b.wait(), cycles);
        b.set(reg::CR, algorithm | INIT).data(&[0; 14]).set(reg::STR, DCAL);
        assert_eq!(b.wait(), 2 * cycles);
    }
}

/// RM0456 rev 7 section 51.4.11: "~2.5 for an HMAC input-key", "~2.5 for an
/// HMAC output key in case of a short key" and "3.5 to 5 for an HMAC output key
/// in case of a long key".
#[test]
fn a_key_takes_longer_than_a_block() {
    for (algorithm, block) in [(SHA1, 82), (SHA256, 66)] {
        for (lkey, words, outer) in [(0, 14, 5), (LKEY, 3, 7), (LKEY, 14, 9)] {
            let mut b = bench();
            b.set(reg::CR, algorithm | MODE | lkey | INIT).data(&vec![0; words]);
            b.set(reg::STR, DCAL);
            assert_eq!(b.wait(), block * 5 / 2);
            b.data(&[0]).set(reg::STR, DCAL);
            assert_eq!(b.wait(), block);
            b.data(&vec![0; words]).set(reg::STR, DCAL);
            assert_eq!(b.wait(), block * outer / 2);
        }
    }
}

/// RM0456 rev 7 section 51.6.6: NBWE is 0x11 with INIT, one less with each
/// write, and "the expected block size when partial digest calculation ends".
/// NBWP is one more with each write, and less by a block as a calculation
/// starts.
#[test]
fn the_counts_follow_the_data() {
    let mut b = bench();
    b.set(reg::CR, SHA256 | INIT);
    assert_eq!((b.counts(), b.status(DINNE | DINIS)), ([17, 0], DINIS));
    for count in 1..=16 {
        b.set(reg::DIN, count);
        assert_eq!((b.counts(), b.status(DINNE | DINIS | BUSY)), ([17 - count, count], DINNE));
        let cr = b.read(reg::CR);
        assert_eq!((cr & CR_DINNE, cr & NBW), (CR_DINNE, count << 8 & NBW));
    }
    b.set(reg::DIN, 0);
    assert_eq!((b.counts(), b.status(DINIS | BUSY)), ([0, 1], BUSY));
    b.pass(66);
    assert_eq!((b.counts(), b.status(DINNE | DINIS | BUSY)), ([16, 1], DINNE | DINIS));
    // The next block starts after as many.
    b.data(&[0; 15]);
    assert_eq!((b.counts(), b.status(BUSY)), ([1, 16], 0));
    b.data(&[0]).set(reg::STR, DCAL);
    assert_eq!(b.status(DINNE | BUSY), BUSY);
    b.wait();
    assert_eq!(b.counts()[1], 0);
}

/// RM0456 rev 7 sections 51.5 and 51.6.6, and table 186: vector 96. The flags
/// are cleared with 0, and DINIS "or by writing the HASH_DIN register".
#[test]
fn the_flags_request_the_interrupt() {
    let mut b = bench();
    b.set(reg::CR, SHA1 | INIT).pass(1);
    assert!(!b.requested());
    assert!(b.set(reg::IMR, DINIE).pass(1).requested());
    assert!(!b.set(reg::DIN, 0).pass(1).requested());
    b.set(reg::IMR, DCIE).set(reg::STR, DCAL).pass(81);
    assert!(!b.requested());
    assert!(b.pass(1).requested());
    assert_ne!(b.read(reg::HR0), 0);
    b.set(reg::SR, !DINIS).pass(1);
    assert!(b.requested());
    assert_eq!(b.status(DINIS | DCIS), DCIS);
    b.set(reg::SR, !DCIS).pass(1);
    assert!(!b.requested());
    // "No digest available in the HASH_HRx registers (zeros are returned)".
    assert_eq!((b.status(DINIS | DCIS), b.read(reg::HR0)), (0, 0));
    // A write of 1 does not set them.
    assert_eq!(b.set(reg::SR, 3).status(DINIS | DCIS), 0);
}

/// RM0456 rev 7 section 51.6.1: INIT "resets the hash processor core, so that
/// the HASH is ready to compute the message digest of a new message".
#[test]
fn init_drops_a_message() {
    let mut b = bench();
    b.set(reg::CR, SHA256 | BYTES | INIT).data(&[1; 17]).set(reg::STR, DCAL).pass(20);
    b.set(reg::CR, SHA256 | BYTES | INIT);
    assert_eq!((b.status(BUSY | DINIS), b.counts()), (DINIS, [17, 0]));
    // DCAL is not waiting any more.
    b.data(&[2; 17]).wait();
    assert_eq!(b.status(DCIS | DINIS), DINIS);
    b.set(reg::CR, SHA256 | BYTES | INIT).feed(b"abc");
    assert_eq!(b.digest(8), sha256(b"abc"));
    assert_eq!(b.set(reg::CR, INIT).status(DCIS | DINIS), DINIS);
}

/// RM0456 rev 7 sections 51.4.9 and 51.6.1: "A DMA request is sent as soon as
/// the HASH core is ready to receive data."
#[test]
fn the_dma_is_requested_as_the_hash_is_ready() {
    // Not before INIT.
    let mut b = bench();
    b.set(reg::CR, SHA256 | BYTES | DMAE).dma(&message(256)).pass(200);
    assert_eq!(b.left(), 256);
    b.set(reg::CR, SHA256 | BYTES | DMAE | INIT);
    // Not during a calculation: INIT finds no write that waits.
    while b.status(BUSY) == 0 {
        b.pass(1);
    }
    b.pass(30).set(reg::CR, SHA256 | BYTES | INIT);
    // Not beyond a block for a key.
    let mut b = bench();
    b.set(reg::CR, SHA256 | MODE | MDMAT | DMAE | INIT).dma(&[0; 128]).pass(500);
    assert_eq!((b.counts(), b.status(BUSY)), ([1, 16], 0));
    // A block that is there already is calculated as DMAE is set.
    let mut b = bench();
    b.set(reg::CR, SHA256 | INIT).data(&[0; 16]);
    assert_eq!(b.status(BUSY), 0);
    b.set(reg::CR, SHA256 | DMAE);
    assert_eq!((b.status(BUSY), b.counts()[1]), (BUSY, 0));
    // A channel whose requests are off does not end the message.
    let mut b = bench();
    b.set(reg::CR, SHA256 | INIT).dma(&[0; 4]).data(&[0]).pass(200);
    assert_eq!((b.status(DCIS), b.counts()[1]), (0, 1));
}

/// RM0456 rev 7 section 51.4.5: "The final digest computation is triggered
/// automatically when the last block has been transferred", and DMAE "is
/// cleared by hardware". The last word may be the last of a block, and hold
/// less than 32 bits.
#[test]
fn the_dma_hashes_a_message() {
    for len in [1, 4, 16, 55, 61, 64, 100, 125, 128, 129, 400] {
        let bytes = message(len);
        let mut b = bench();
        b.set(reg::CR, SHA256 | BYTES | INIT).set(reg::STR, nblw(&bytes)).dma(&bytes).pass(50);
        assert_eq!(b.left(), 4 * len.div_ceil(4) as u32);
        assert_eq!(b.status(DMAS), 0);
        b.set(reg::CR, SHA256 | BYTES | DMAE);
        assert_eq!(b.status(DMAS), DMAS);
        b.pass(3_000);
        assert_eq!(b.digest(8), sha256(&bytes), "{len}");
        assert_eq!((b.status(DMAS), b.read(reg::CR)), (0, SHA256 | BYTES));
        assert_eq!(b.mcu.read(GPDMA.2 + dma::SR, Size::Word).unwrap() & TCF, TCF);
    }
}

/// RM0456 rev 7 section 51.4.5: with MDMAT, the end of a transfer does not end
/// the message.
#[test]
fn the_dma_hashes_a_message_in_several_transfers() {
    let bytes = message(64 + 48 + 33);
    let mut b = bench();
    b.set(reg::CR, SHA256 | BYTES | MDMAT | DMAE | INIT);
    b.dma(&bytes[..64]).pass(500).dma(&bytes[64..112]).pass(500);
    assert_eq!((b.left(), b.status(DCIS | DMAS)), (0, DMAS));
    b.set(reg::CR, SHA256 | BYTES | DMAE).set(reg::STR, 8).dma(&bytes[112..]).pass(500);
    assert_eq!(b.digest(8), sha256(&bytes));
}

/// RM0456 rev 7 section 51.4.7: "the DMA can also be used to feed the message
/// string", between the keys.
#[test]
fn the_dma_feeds_the_message_of_an_hmac() {
    let key = message(64);
    let bytes = message(150);
    let mut expected = String::new();
    for has_dma in [false, true] {
        let mut b = bench();
        b.set(reg::CR, SHA256 | BYTES | MODE | INIT);
        for bytes in [&key, &bytes, &key] {
            if has_dma {
                b.set(reg::STR, nblw(bytes)).set(reg::CR, SHA256 | BYTES | MODE | DMAE);
                b.dma(bytes).pass(1_000);
            } else {
                b.feed(bytes);
            }
        }
        let digest = b.digest(8);
        assert!(!has_dma || digest == expected);
        expected = digest;
    }
}

/// RM0456 rev 7 section 51.4.8: the context is saved after any block, and
/// another message is hashed before the rest.
#[test]
fn a_message_is_suspended_and_resumed() {
    let bytes = message(301);
    let all = words(&bytes);
    for (blocks, cr) in [(1, 0), (3, 0), (1, MODE), (2, MODE | LKEY)] {
        let mut b = bench();
        let mut plain = String::new();
        for is_suspended in [false, true] {
            let cr = SHA256 | BYTES | cr;
            b.set(reg::CR, cr | INIT).set(reg::STR, 0);
            if cr & MODE != 0 {
                b.feed(&message(40));
            }
            let (first, rest) = all.split_at(16 * blocks + 1);
            b.data(first).wait();
            if is_suspended {
                let saved = b.save();
                assert_eq!(saved[3].1 & 0xF, 2);
                // Without an HMAC, HASH_CSR38 and on need not be saved.
                assert!(cr & MODE != 0 || saved[3 + 38..].iter().all(|&(_, value)| value == 0));
                b.set(reg::IMR, 0).set(reg::CR, MD5 | INIT).feed(b"other").restore(&saved);
            }
            b.data(rest).set(reg::STR, 8).set(reg::STR, DCAL).wait();
            if cr & MODE != 0 {
                b.set(reg::STR, 0);
                if is_suspended {
                    // The inner digest is saved too.
                    let saved = b.save();
                    b.set(reg::CR, SHA1 | MODE | INIT).feed(b"key").feed(b"").restore(&saved);
                }
                b.feed(&message(40));
            }
            let digest = b.digest(8);
            if cr & MODE == 0 {
                assert_eq!(digest, sha256(&bytes));
            }
            assert!(!is_suspended || digest == plain);
            plain = digest;
        }
    }
}

/// RM0456 rev 7 section 51.6.7: "HASH_CSRx registers can be read only when
/// DINIS equals to 1, otherwise zeros are returned."
#[test]
fn the_context_reads_as_0_without_dinis() {
    let mut b = bench();
    b.set(reg::CR, SHA256 | INIT);
    assert_ne!(b.read(reg::CSR0 + 4 * 3), 0);
    b.set(reg::DIN, 0);
    assert_eq!((b.read(reg::CSR0), b.read(reg::CSR0 + 4 * 3)), (0, 0));
}

/// RM0456 rev 7 section 51.4.8: with DMAE cleared, the DMA still completes the
/// block, and DMAS stays set until then.
#[test]
fn the_dma_completes_the_block_as_it_is_disabled() {
    let bytes = message(256);
    let mut b = bench();
    b.set(reg::CR, SHA256 | BYTES | DMAE | INIT).dma(&bytes);
    while b.counts()[1] != 5 {
        b.pass(1);
    }
    b.set(reg::CR, SHA256 | BYTES);
    assert_eq!(b.status(DMAS), DMAS);
    b.pass(500);
    assert_eq!((b.status(DMAS | DINIS), b.left()), (DINIS, 256 - 64 - 4));
    assert_eq!(b.counts(), [16, 0]);
    let saved = b.save();
    b.set(reg::CR, SHA1 | INIT).feed(b"other").restore(&saved);
    b.set(reg::CR, saved[2].1 | DMAE).pass(1_000);
    assert_eq!(b.digest(8), sha256(&bytes));
    // Between two blocks it ends at once.
    b.set(reg::CR, SHA256 | DMAE | INIT).set(reg::CR, SHA256);
    assert_eq!(b.status(DMAS), 0);
    b.set(reg::CR, SHA256 | DMAE | INIT).data(&[0]).set(reg::CR, SHA256 | INIT);
    assert_eq!(b.status(DMAS), 0);
}

/// Hash as many words as r5 has, without looking whether the HASH is ready.
const AT_ONCE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x420C0400
        ldr r3, =0x20000100
    wait:
        ldr r5, [r3]
        cmp r5, #0
        beq wait
        ldr r1, =0x60004        @ SHA-256, INIT
        str r1, [r0]
        movs r4, #0
    next:
        str r4, [r0, #4]
        adds r4, #1
        cmp r4, r5
        bne next
        mov r1, #0x100          @ DCAL
        str r1, [r0, #8]
        str r1, [r3, #4]
        b .
    "
);

/// RM0456 rev 7 section 51.6.2: "a write access to the HASH_DIN register might
/// stall the AHB bus if the digest calculation (intermediate or final) is not
/// complete". DCAL waits for a block that is being calculated.
#[test]
fn a_write_waits_for_the_calculation() {
    let took = |count: u32| {
        let mut b = bench_with(AT_ONCE);
        b.pass(200).mcu.write(0x2000_0100, Size::Word, count).unwrap();
        let start = b.mcu.cycles();
        while b.mcu.read(0x2000_0104, Size::Word).unwrap() == 0 {
            b.pass(1);
        }
        let took = b.mcu.cycles() - start;
        b.pass(300);
        let bytes: Vec<u8> = (0..count).flat_map(u32::to_be_bytes).collect();
        assert_eq!(b.digest(8), sha256(&bytes), "{count}");
        took
    };
    // The 17th word starts a calculation, and the 18th waits for it.
    let [none, starts, waits, more] = [16, 17, 18, 19].map(took);
    assert_eq!(more - waits, starts - none);
    assert!((60..=66).contains(&(waits - starts)), "{waits} and {starts}");
    took(60);
    // INIT from outside, while the core waits.
    let mut b = bench_with(AT_ONCE);
    b.pass(200).mcu.write(0x2000_0100, Size::Word, 18).unwrap();
    while b.mcu.read(HASH + reg::SR, Size::Word).unwrap() & BUSY == 0 {
        b.pass(1);
    }
    b.pass(20).refuses(reg::CR, INIT, "INIT in HASH_CR while a write of HASH_DIN waits");
}

/// Go into Stop 0 mode after the write of DCAL, right then or after as many
/// turns of a loop as the parameter has.
const STOP: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x420C0400
        ldr r2, =0xE000ED10     @ SCR
        movs r3, #4
        str r3, [r2]
        movs r4, #200
        ldr r5, =0x20000100
        ldr r5, [r5]
    wait:
        subs r4, #1
        bne wait
        movs r1, #4
        str r1, [r0]
        mov r1, #0x100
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
    let what = "Stop mode while the HASH calculates";
    assert_eq!(b.mcu.advance_to(end), refusal_of("HASH", what));
    let mut b = bench_with(STOP);
    b.mcu.write(0x2000_0100, Size::Word, 60).unwrap();
    assert_eq!(b.mcu.advance_to(end), Ok(Stop::Deadline));
    assert_eq!(b.status(DCIS), DCIS);
}

/// A debugger cannot wait for the calculation.
#[test]
fn a_debugger_cannot_write_data_during_a_calculation() {
    let mut b = bench();
    b.set(reg::CR, INIT).data(&[0; 17]);
    let what = "an access from outside the core that is answered later";
    b.refuses(reg::DIN, 0, what);
}

#[test]
fn data_that_belongs_to_no_message_is_refused() {
    let data = "writing HASH_DIN without an INIT in HASH_CR since the last digest";
    let dcal = "DCAL in HASH_STR without an INIT in HASH_CR since the last digest";
    let mut b = bench();
    b.refuses(reg::DIN, 0, data);
    b.refuses(reg::STR, DCAL, dcal);
    b.set(reg::CR, INIT).feed(b"abc");
    b.refuses(reg::DIN, 0, data);
    b.refuses(reg::STR, DCAL, dcal);
    let what = "another DATATYPE in HASH_CR between the words of a block";
    b.set(reg::CR, INIT).set(reg::DIN, 0).set(reg::CR, BYTES).refuses(reg::DIN, 0, what);
    b.set(reg::CR, 0).set(reg::DIN, 0);
    let what = "a key of more than 64 bytes without LKEY in HASH_CR";
    b.set(reg::CR, MODE | INIT).data(&[0; 16]).refuses(reg::DIN, 0, what);
    let what = "NBLW in HASH_STR for a message without a last word";
    b.set(reg::CR, INIT).set(reg::STR, 8).refuses(reg::STR, DCAL, what);
}

#[test]
fn a_context_that_was_not_saved_is_refused() {
    let what = "writing HASH_CSRx without an INIT in HASH_CR before it";
    let mut b = bench();
    b.refuses(reg::CSR0, 2, what);
    let what = "a value of HASH_CSR0 that was not read from it";
    b.set(reg::CR, INIT);
    let saved = b.read(reg::CSR0);
    // The low bits, a step of an HMAC, too many words, a reserved bit.
    for value in [saved ^ 1, saved | 1 << 4, saved | 17 << 12, 18 << 20 | 2, saved | 1 << 7] {
        b.refuses(reg::CSR0, value, what);
    }
    b.set(reg::CSR0, saved);
    // Any other value counts, such as a message of more than 2^32 blocks.
    for (x, value) in [(2, 7), (1, 5)] {
        b.set(reg::CSR0 + 4 * x, value);
    }
    assert_eq!([1, 2].map(|x| b.read(reg::CSR0 + 4 * x)), [5, 7]);
    b.set(reg::CR, INIT);
    let what = "a value of HASH_CSRx that was not read from it";
    for x in [28, 37, 46, 53] {
        b.set(reg::CSR0 + 4 * x, 0).refuses(reg::CSR0 + 4 * x, 1, what);
    }
    b.data(&[0; 17]).refuses(reg::CSR0, saved, "writing HASH_CSRx during a calculation");
}

/// The transfer that the manual leaves open stops the run, as the GPDMA writes.
#[test]
fn dma_transfers_that_the_manual_leaves_open_are_refused() {
    let run = |b: &mut Bench| b.mcu.advance_to(b.mcu.time_of_cycle(b.mcu.cycles() + 1_000));
    let linked = "a DMA channel that goes on with another block for the HASH without MDMAT";
    // Two repeated blocks, for which channel 12 has a counter.
    for (mdmat, expected) in [(0, refusal_of("HASH", linked)), (MDMAT, Ok(Stop::Deadline))] {
        let mut b = bench();
        b.set(reg::CR, DMAE | mdmat | INIT);
        let transfer = [FIXED_WORDS | SINC, REQUEST, 1 << 16 | 16, SRAM, DIN];
        channel(&mut b.mcu, GPDMA, 12, transfer).unwrap();
        assert_eq!(run(&mut b), expected);
        assert!(mdmat == 0 || b.counts()[1] == 8);
    }
    // A linked list.
    let mut b = bench();
    b.set(reg::CR, DMAE | INIT);
    channel(&mut b.mcu, GPDMA, 1, [0; 5]).unwrap();
    b.mcu.write(GPDMA.2 + dma::CR, Size::Word, 0).unwrap();
    b.mcu.write(GPDMA.2 + dma::LLR, Size::Word, 1 << 16 | 0x1000).unwrap();
    b.dma(&[0; 16]);
    assert_eq!(run(&mut b), refusal_of("HASH", linked));
    let mut b = bench();
    b.set(reg::CR, DMAE | MDMAT | INIT).dma(&[0; 20]);
    let what = "a DMA transfer with MDMAT that is no multiple of four words";
    assert_eq!(run(&mut b), refusal_of("HASH", what));
}

#[test]
fn reserved_bits_and_sizes_are_refused() {
    let mut b = bench();
    for bit in [0, 1, 7, 14, 15, 19] {
        b.refuses(reg::CR, 1 << bit, "a reserved bit of HASH_CR");
    }
    b.refuses(reg::STR, 1 << 5, "a reserved bit of HASH_STR");
    b.refuses(reg::IMR, 1 << 2, "a reserved bit of HASH_IMR");
    let what = "an access to a register of the HASH that is not of a word";
    assert_eq!(b.mcu.read(HASH, Size::Half), refusal_of("HASH", what));
    assert_eq!(b.mcu.write(DIN, Size::Byte, 0), refusal_of("HASH", what));
}

/// RM0456 rev 7 section 11.8.22: HASHRST, and a reset of the chip.
#[test]
fn a_reset_puts_the_registers_back() {
    for alone in [true, false] {
        let mut b = bench();
        b.set(reg::IMR, DINIE).set(reg::CR, SHA256 | BYTES | DMAE | INIT).data(&[0; 20]);
        if alone {
            b.mcu.write(RCC_AHB2RSTR1, Size::Word, HASHEN).unwrap();
            b.mcu.write(RCC_AHB2RSTR1, Size::Word, 0).unwrap();
        } else {
            b.mcu.reset(Reset::Software).unwrap();
            b.mcu.advance_to(b.mcu.sim.now() + Time::from_us(100)).unwrap();
            b.clock();
        }
        for register in REGISTERS {
            assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
        }
        assert!(!b.requested());
        b.set(reg::CR, SHA256 | BYTES | INIT).feed(b"abc");
        assert_eq!(b.digest(8), sha256(b"abc"));
    }
}
