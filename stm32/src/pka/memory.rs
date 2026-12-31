//! The RAM of the PKA, and the numbers in it: RM0456 rev 7 section 53.4.1.
//!
//! A number begins with its least significant word, and has a word of zeros of
//! 64 bits after the last. Its address is an offset from the PKA's base, as in
//! the manual's tables.

use microsim_core::PeripheralFault;
use num_bigint::BigUint;

use super::{RAM, refused};

/// The words of 32 bits: "667 words of 64 bits".
pub const WORDS: usize = 2 * 667;

/// The RAM. A word is None if what it holds is not known.
#[derive(Clone, Debug)]
pub struct Memory(Vec<Option<u32>>);

/// A number that an operation writes.
#[derive(Clone, Debug)]
pub struct Output {
    pub at: u32,
    /// Its words of 32 bits, with those of zeros.
    pub words: Vec<u32>,
}

impl Output {
    /// `value` with the words of an operand of `bits`.
    pub fn new(at: u32, value: &BigUint, bits: u32) -> Output {
        let mut words = value.to_u32_digits();
        words.resize(2 * (words_64(bits) + 1), 0);
        Output { at, words }
    }

    /// A code of 64 bits.
    pub fn code(at: u32, code: u32) -> Output {
        Output { at, words: vec![code, 0] }
    }
}

/// How many words of 64 bits `bits` take, without the one of zeros.
pub fn words_64(bits: u32) -> usize {
    bits.div_ceil(64) as usize
}

fn index(at: u32) -> usize {
    ((at - RAM) / 4) as usize
}

impl Memory {
    pub fn cleared() -> Memory {
        Memory(vec![Some(0); WORDS])
    }

    pub fn unknown() -> Memory {
        Memory(vec![None; WORDS])
    }

    pub fn word(&self, at: u32) -> Result<u32, PeripheralFault> {
        match self.0[index(at)] {
            Some(word) => Ok(word),
            None => refused(
                "a word of the PKA's RAM whose content is not known, as an operation was aborted \
                 or used it, or a Stop mode switched the RAM off",
            ),
        }
    }

    pub fn word_write(&mut self, at: u32, value: u32) {
        self.0[index(at)] = Some(value);
    }

    pub fn store(&mut self, output: &Output) {
        let words = output.words.iter().map(|&word| Some(word));
        let at = index(output.at);
        self.0.splice(at..at + output.words.len(), words);
    }

    /// Have the content of an operand of `bits` be unknown.
    pub fn spoil(&mut self, at: u32, bits: u32) {
        self.0[index(at)..][..2 * words_64(bits)].fill(None);
    }

    /// A length in bits, of which ST's HAL writes the lower half only.
    pub fn length(&self, at: u32, max: u32) -> Result<u32, PeripheralFault> {
        match self.word(at)? {
            bits if (1..=max).contains(&bits) => Ok(bits),
            _ => refused("a length in the PKA's RAM that is 0 or too large for the operation"),
        }
    }

    /// The operand of `bits` at `at`.
    ///
    /// Section 53.4.1: "append an additional 64-bit word of zeros after the
    /// most significant word". Only the lower half of that is looked at: for an
    /// odd number of words of 32 bits, ST's HAL leaves the other half as it
    /// was.
    pub fn operand(&self, at: u32, bits: u32) -> Result<BigUint, PeripheralFault> {
        let count = 2 * words_64(bits) as u32;
        let words = (0..count).map(|index| self.word(at + 4 * index));
        let value = BigUint::new(words.collect::<Result<_, _>>()?);
        if self.word(at + 4 * count)? != 0 {
            return refused("an operand in the PKA's RAM without a word of zeros after it");
        }
        if value.bits() > u64::from(bits) {
            return refused("an operand in the PKA's RAM that is longer than its length there");
        }
        Ok(value)
    }
}
