//! The calculations of the AES: the block cipher, and what the chaining modes
//! of RM0456 rev 7 sections 49.4.8 to 49.4.12 make of it.
//!
//! A block is four words, the most significant first, as they come through
//! `AES_DINR` and as `AES_IVR3` to `AES_IVR0` have them.

use aes::cipher::{BlockCipherDecrypt, BlockCipherEncrypt, KeyInit};
use aes::{Aes128, Aes256};
use ghash::GHash;
use ghash::universal_hash::UniversalHash;

/// A block of 128 bits.
pub type Block = [u32; 4];

/// Which way a message goes: MODE without the key derivation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    Encrypt,
    Decrypt,
}

/// A key of 128 or 256 bits.
#[derive(Clone, Copy, Debug)]
pub struct Key {
    /// The words of `AES_KEYRx`, the last of which has the first byte.
    pub words: [u32; 8],
    pub is_long: bool,
}

/// What the header, payload and final phase of GCM and CCM go on with.
#[derive(Clone, Copy, Debug, Default)]
pub struct Tag {
    /// What GF2mul or the CBC-MAC gave last.
    pub sum: Block,
    /// GCM's hash subkey H.
    pub subkey: Block,
}

/// What a calculation gives.
#[derive(Clone, Copy, Debug)]
pub struct Calculated {
    /// `AES_IVRx` after it.
    pub iv: Block,
    pub tag: Tag,
    /// What `AES_DOUTR` has, unswapped.
    pub output: Option<Block>,
}

/// The bytes of a block in the order of FIPS 197.
fn bytes(block: Block) -> [u8; 16] {
    let mut bytes = [0; 16];
    for (bytes, word) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(block) {
        *bytes = word.to_be_bytes();
    }
    bytes
}

fn block(bytes: [u8; 16]) -> Block {
    let mut block = [0; 4];
    for (word, bytes) in block.iter_mut().zip(bytes.as_chunks::<4>().0) {
        *word = u32::from_be_bytes(*bytes);
    }
    block
}

fn xor(a: Block, b: Block) -> Block {
    [a[0] ^ b[0], a[1] ^ b[1], a[2] ^ b[2], a[3] ^ b[3]]
}

/// GF2mul: the multiplication in the field of GCM.
fn gf_mul(a: Block, subkey: Block) -> Block {
    // The hash of a single block is its product with the subkey.
    let mut hash = GHash::new(&bytes(subkey).into());
    hash.update(&[bytes(a).into()]);
    block(hash.finalize().into())
}

/// `block` with its last `padding` bytes as 0.
fn cut(block: Block, padding: u32) -> Block {
    let mask = u128::MAX.checked_shl(8 * padding).unwrap_or(0);
    let word = |shift: u32| (mask >> shift) as u32;
    [block[0] & word(96), block[1] & word(64), block[2] & word(32), block[3] & word(0)]
}

/// The counter block with its 32-bit counter one higher.
fn counted(iv: Block) -> Block {
    [iv[0], iv[1], iv[2], iv[3].wrapping_add(1)]
}

/// The bits of CCM's counter, whose bytes the lowest bits of the first block's
/// flags have, less one. SP 800-38C appendix A.
fn ccm_mask(iv: Block) -> u64 {
    let bytes = (iv[0] >> 24 & 7) + 1;
    u64::MAX >> (64 - 8 * bytes)
}

/// CCM's counter block `iv` with its counter one higher.
fn ccm_counted(iv: Block) -> Block {
    let mask = ccm_mask(iv);
    let low = u64::from(iv[2]) << 32 | u64::from(iv[3]);
    let low = low & !mask | low.wrapping_add(1) & mask;
    [iv[0], iv[1], (low >> 32) as u32, low as u32]
}

/// CCM's counter block with 0 as its counter, from the first block B0 or
/// another counter block. SP 800-38C appendix A.3.
fn ccm_first(iv: Block) -> Block {
    let mask = ccm_mask(iv);
    // The flags keep the length of the counter only.
    [iv[0] & 0x07FF_FFFF, iv[1], iv[2] & !(mask >> 32) as u32, iv[3] & !(mask as u32)]
}

/// Whether the flags of CCM's first block have a length for the counter that SP
/// 800-38C allows: 2 to 8 bytes.
pub fn ccm_is_valid(iv: Block) -> bool {
    iv[0] >> 24 & 7 != 0
}

impl Key {
    /// The key in the order of FIPS 197.
    fn bytes(&self) -> [u8; 32] {
        let count = if self.is_long { 8 } else { 4 };
        let mut bytes = [0; 32];
        let words = self.words[..count].iter().rev();
        for (bytes, word) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(words) {
            *bytes = word.to_be_bytes();
        }
        bytes
    }

    fn encrypt(&self, input: Block) -> Block {
        let (key, mut data) = (self.bytes(), bytes(input).into());
        if self.is_long {
            Aes256::new(&key.into()).encrypt_block(&mut data);
        } else {
            Aes128::new(key.first_chunk::<16>().unwrap_or(&[0; 16]).into())
                .encrypt_block(&mut data);
        }
        block(data.into())
    }

    fn decrypt(&self, input: Block) -> Block {
        let (key, mut data) = (self.bytes(), bytes(input).into());
        if self.is_long {
            Aes256::new(&key.into()).decrypt_block(&mut data);
        } else {
            Aes128::new(key.first_chunk::<16>().unwrap_or(&[0; 16]).into())
                .decrypt_block(&mut data);
        }
        block(data.into())
    }

    /// A block of ECB.
    pub fn ecb(&self, direction: Direction, iv: Block, input: Block) -> Calculated {
        let output = match direction {
            Direction::Encrypt => self.encrypt(input),
            Direction::Decrypt => self.decrypt(input),
        };
        Calculated { iv, tag: Tag::default(), output: Some(output) }
    }

    /// A block of CBC, figures 469 and 470.
    pub fn cbc(&self, direction: Direction, iv: Block, input: Block) -> Calculated {
        let (output, iv) = match direction {
            Direction::Encrypt => {
                let output = self.encrypt(xor(input, iv));
                (output, output)
            }
            Direction::Decrypt => (xor(self.decrypt(input), iv), input),
        };
        Calculated { iv, tag: Tag::default(), output: Some(output) }
    }

    /// A block of CTR, figures 474 and 475.
    pub fn ctr(&self, iv: Block, input: Block) -> Calculated {
        let output = xor(input, self.encrypt(iv));
        Calculated { iv: counted(iv), tag: Tag::default(), output: Some(output) }
    }

    /// GCM's init phase, figure 477.
    pub fn gcm_init(&self, iv: Block) -> Calculated {
        let tag = Tag { sum: [0; 4], subkey: self.encrypt([0; 4]) };
        Calculated { iv, tag, output: None }
    }

    /// A block of GCM's payload, whose last `padding` bytes do not count for
    /// the tag of a ciphertext that is made.
    pub fn gcm_payload(
        &self,
        direction: Direction,
        iv: Block,
        tag: Tag,
        input: Block,
        padding: u32,
    ) -> Calculated {
        let output = xor(input, self.encrypt(iv));
        let ciphertext = match direction {
            Direction::Encrypt => cut(output, padding),
            Direction::Decrypt => input,
        };
        Calculated { iv: counted(iv), tag: tag.gcm_add(ciphertext), output: Some(output) }
    }

    /// GCM's final phase, whose `input` has the lengths of the message. The
    /// counter is 1 for the tag.
    pub fn gcm_final(&self, iv: Block, tag: Tag, input: Block) -> Calculated {
        let iv = [iv[0], iv[1], iv[2], 1];
        let tag = tag.gcm_add(input);
        Calculated { iv, tag, output: Some(xor(tag.sum, self.encrypt(iv))) }
    }

    /// CCM's init phase, figure 481, with the first block B0 as `iv`.
    pub fn ccm_init(&self, iv: Block) -> Calculated {
        let tag = Tag { sum: self.encrypt(iv), subkey: [0; 4] };
        Calculated { iv: ccm_first(iv), tag, output: None }
    }

    /// `tag` with another block of CCM's CBC-MAC.
    pub fn ccm_add(&self, tag: Tag, input: Block) -> Tag {
        Tag { sum: self.encrypt(xor(tag.sum, input)), ..tag }
    }

    /// A block of CCM's payload, whose last `padding` bytes do not count for
    /// the tag of a plaintext that is made.
    pub fn ccm_payload(
        &self,
        direction: Direction,
        iv: Block,
        tag: Tag,
        input: Block,
        padding: u32,
    ) -> Calculated {
        let iv = ccm_counted(iv);
        let output = xor(input, self.encrypt(iv));
        let plaintext = match direction {
            Direction::Encrypt => input,
            Direction::Decrypt => cut(output, padding),
        };
        Calculated { iv, tag: self.ccm_add(tag, plaintext), output: Some(output) }
    }

    /// CCM's final phase.
    pub fn ccm_final(&self, iv: Block, tag: Tag) -> Calculated {
        let iv = ccm_first(iv);
        Calculated { iv, tag, output: Some(xor(tag.sum, self.encrypt(iv))) }
    }
}

impl Tag {
    /// The tag with another block of GCM's hash.
    pub fn gcm_add(self, input: Block) -> Tag {
        Tag { sum: gf_mul(xor(self.sum, input), self.subkey), ..self }
    }
}
