//! The algorithms of the HASH, on messages in blocks of 16 words: RM0456 rev 7
//! section 51.4.3.
//!
//! The compression functions are those of RustCrypto's crates. The padding is
//! here, as the HASH pads messages of any number of bits.

/// A block of a message, in the order of its bits: the first one is the top bit
/// of the first word.
pub type Block = [u32; WORDS];

pub const WORDS: usize = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Algorithm {
    Sha1,
    Md5,
    Sha224,
    Sha256,
}

impl Algorithm {
    /// The one that HASH_CR's ALGO selects, section 51.6.1.
    pub fn new(algo: u32) -> Self {
        match algo & 0b11 {
            0b00 => Algorithm::Sha1,
            0b01 => Algorithm::Md5,
            0b10 => Algorithm::Sha224,
            _ => Algorithm::Sha256,
        }
    }

    /// The words that a message begins with: FIPS 180-4 section 5.3, and RFC
    /// 1321 section 3.3.
    fn initial(self) -> [u32; 8] {
        match self {
            Algorithm::Sha1 | Algorithm::Md5 => {
                let e = if self == Algorithm::Sha1 { 0xC3D2_E1F0 } else { 0 };
                [0x6745_2301, 0xEFCD_AB89, 0x98BA_DCFE, 0x1032_5476, e, 0, 0, 0]
            }
            Algorithm::Sha224 => [
                0xC105_9ED8,
                0x367C_D507,
                0x3070_DD17,
                0xF70E_5939,
                0xFFC0_0B31,
                0x6858_1511,
                0x64F9_8FA7,
                0xBEFA_4FA4,
            ],
            Algorithm::Sha256 => [
                0x6A09_E667,
                0xBB67_AE85,
                0x3C6E_F372,
                0xA54F_F53A,
                0x510E_527F,
                0x9B05_688C,
                0x1F83_D9AB,
                0x5BE0_CD19,
            ],
        }
    }

    /// How many words a digest has, table 485.
    pub fn digest_words(self) -> usize {
        match self {
            Algorithm::Md5 => 4,
            Algorithm::Sha1 => 5,
            Algorithm::Sha224 => 7,
            Algorithm::Sha256 => 8,
        }
    }

    /// The cycles for a block, table 486.
    pub fn cycles(self) -> u64 {
        if self == Algorithm::Sha1 { 82 } else { 66 }
    }
}

/// A message as far as its blocks are processed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message {
    pub algorithm: Algorithm,
    pub state: [u32; 8],
    pub blocks: u64,
}

impl Message {
    pub fn new(algorithm: Algorithm) -> Self {
        Message { algorithm, state: algorithm.initial(), blocks: 0 }
    }

    /// A message that begins with `block`.
    pub fn after(algorithm: Algorithm, block: &Block) -> Self {
        let mut message = Message::new(algorithm);
        message.block_add(block);
        message
    }

    pub fn block_add(&mut self, block: &Block) {
        let mut bytes = [0; 4 * WORDS];
        for (bytes, word) in bytes.as_chunks_mut().0.iter_mut().zip(block) {
            *bytes = word.to_be_bytes();
        }
        let [a, b, c, d, e, ..] = &mut self.state;
        match self.algorithm {
            Algorithm::Sha1 => {
                let mut state = [*a, *b, *c, *d, *e];
                sha1::block_api::compress(&mut state, &[bytes]);
                [*a, *b, *c, *d, *e] = state;
            }
            Algorithm::Md5 => {
                let mut state = [*a, *b, *c, *d];
                md5::block_api::compress(&mut state, &[bytes]);
                [*a, *b, *c, *d] = state;
            }
            Algorithm::Sha224 | Algorithm::Sha256 => {
                sha2::block_api::compress256(&mut self.state, &[bytes]);
            }
        }
        self.blocks += 1;
    }

    /// The digest after the last `words`, of a block at most, of which the last
    /// one has `valid` bits. Returns with it how many blocks those are with
    /// their padding, section 51.4.6.
    pub fn finish(mut self, words: &[u32], valid: u32) -> ([u32; 8], u64) {
        let whole = words.len() - usize::from(valid < 32);
        let bits = self.blocks * 512 + 32 * whole as u64 + u64::from(valid % 32);
        let mut padded = [0; 2 * WORDS];
        padded[..words.len()].copy_from_slice(words);
        let one = 1 << 31 >> (valid % 32);
        // The bits from the one on are cleared.
        padded[whole] = padded[whole] & !(one | (one - 1)) | one;
        let blocks = if whole < 14 { 1 } else { 2 };
        let [low, high] = [bits as u32, (bits >> 32) as u32];
        let length = if self.algorithm == Algorithm::Md5 {
            [low.swap_bytes(), high.swap_bytes()]
        } else {
            [high, low]
        };
        padded[WORDS * blocks - 2..WORDS * blocks].copy_from_slice(&length);
        let (padded, _) = padded.as_chunks();
        padded[..blocks].iter().for_each(|block| self.block_add(block));
        (self.digest(), blocks as u64)
    }

    /// The digest in the words of HASH_HRx, with 0 in those that it does not
    /// have.
    ///
    /// Section 51.6.4 has them "return A, B, C and D (respectively), as defined
    /// by MD5", and also "In all cases, the digest most significant bit is
    /// stored in HASH_H0[31]". Those differ for MD5, as RFC 1321 has the digest
    /// begin "with the low-order byte of A". The model has the latter, by which
    /// software reads the digests of all algorithms in the same way.
    fn digest(&self) -> [u32; 8] {
        let mut digest = self.state;
        digest[self.algorithm.digest_words()..].fill(0);
        if self.algorithm == Algorithm::Md5 { digest.map(u32::swap_bytes) } else { digest }
    }
}

/// The key block of an HMAC with each byte exclusive-or `pad`, section 51.4.7.
pub fn padded_key(key: &Block, pad: u8) -> Block {
    key.map(|word| word ^ u32::from_ne_bytes([pad; 4]))
}

#[cfg(test)]
mod tests;
