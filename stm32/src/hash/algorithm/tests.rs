//! Tests of the algorithms and of the padding, against RustCrypto's own.

use sha2::digest::Digest;
use sha2::{Sha224, Sha256};

use super::*;

/// The words of `bytes`, the first byte at the top, with 1s after the last.
fn words(bytes: &[u8]) -> Vec<u32> {
    let word = |chunk: &[u8]| {
        let mut word = [0xFF; 4];
        word[..chunk.len()].copy_from_slice(chunk);
        u32::from_be_bytes(word)
    };
    bytes.chunks(4).map(word).collect()
}

/// The digest of `bytes`, whose whole blocks are added first, but for the last.
fn digest(algorithm: Algorithm, bytes: &[u8]) -> Vec<u8> {
    let words = words(bytes);
    let mut message = Message::new(algorithm);
    let mut rest = &words[..];
    while let Some((block, after)) = rest.split_first_chunk()
        && !after.is_empty()
    {
        message.block_add(block);
        rest = after;
    }
    let valid = 32 - 8 * (4 * words.len() - bytes.len()) as u32;
    let (digest, _) = message.finish(rest, valid);
    assert!(digest[algorithm.digest_words()..].iter().all(|&word| word == 0));
    digest[..algorithm.digest_words()].iter().flat_map(|word| word.to_be_bytes()).collect()
}

/// RM0456 rev 7 section 51.4.6: "a “1” followed by k “0”s, itself followed by a
/// 64-bit integer that is equal to the length L in bits of the message".
#[test]
fn messages_of_every_length_are_padded() {
    let bytes: Vec<u8> = (0..200).map(|index: u8| index.wrapping_mul(37) ^ 0x5A).collect();
    for len in 0..=bytes.len() {
        let bytes = &bytes[..len];
        assert_eq!(digest(Algorithm::Md5, bytes), md5::Md5::digest(bytes)[..], "{len}");
        assert_eq!(digest(Algorithm::Sha1, bytes), sha1::Sha1::digest(bytes)[..], "{len}");
        assert_eq!(digest(Algorithm::Sha224, bytes), Sha224::digest(bytes)[..], "{len}");
        assert_eq!(digest(Algorithm::Sha256, bytes), Sha256::digest(bytes)[..], "{len}");
    }
}

/// The message of five bits 10011 of NIST's test vectors for SHA-1.
#[test]
fn a_message_can_end_within_a_byte() {
    let expected = [0x2982_6B00, 0x3B90_6E66, 0x0EFF_4027, 0xCE98_AF35, 0x31AC_75BA, 0, 0, 0];
    for rest in [0, 0x07FF_FFFF] {
        assert_eq!(Message::new(Algorithm::Sha1).finish(&[0x9800_0000 | rest], 5), (expected, 1));
    }
}

/// The length has 64 bits, with its low word first for MD5.
#[test]
fn a_long_message_has_a_length_of_two_words() {
    for (algorithm, length) in
        [(Algorithm::Md5, [0x0002_0000, 0x0100_0000]), (Algorithm::Sha1, [1, 0x200])]
    {
        let message = Message { blocks: (1 << 23) + 1, ..Message::new(algorithm) };
        let mut block = [0; WORDS];
        (block[0], block[14], block[15]) = (1 << 31, length[0], length[1]);
        let mut expected = message;
        expected.block_add(&block);
        assert_eq!(message.finish(&[], 32), (expected.digest(), 1));
    }
}

/// 13 words leave place for the 1 and the length in the block, and 14 do not.
#[test]
fn a_last_block_of_more_than_13_words_gives_two() {
    for (words, valid, blocks) in [(0, 32, 1), (13, 32, 1), (14, 31, 1), (14, 32, 2), (16, 32, 2)] {
        assert_eq!(Message::new(Algorithm::Sha256).finish(&[0; 16][..words], valid).1, blocks);
    }
}
