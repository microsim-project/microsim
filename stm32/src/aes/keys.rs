//! The key registers of the AES and the SAES, which work alike: RM0456 rev 7
//! sections 49.4.15 and 50.4.12.

use super::KEIF;
use super::cipher::Key;

/// The loading of a key by software.
#[derive(Clone, Copy, Debug)]
struct Loading {
    /// The number of the register that is next.
    next: usize,
    is_ascending: bool,
}

/// `AES_KEYRx` or `SAES_KEYRx`, and what they hold.
#[derive(Clone, Debug)]
pub struct KeyRegisters {
    pub key: Key,
    /// KEYVALID.
    pub is_valid: bool,
    /// The key is that for the decryption, which Mode 2 made.
    pub is_derived: bool,
    loading: Option<Loading>,
}

impl Default for KeyRegisters {
    fn default() -> Self {
        let key = Key { words: [0; 8], is_long: false };
        KeyRegisters { key, is_valid: false, is_derived: false, loading: None }
    }
}

impl KeyRegisters {
    /// Whether software has written a part of the key.
    pub fn is_loading(&self) -> bool {
        self.loading.is_some()
    }

    /// Take a key from hardware, with the interrupt flags `flags`.
    ///
    /// Section 49.7.19: "KEIF must be cleared by the application software,
    /// otherwise KEYVALID cannot be set."
    pub fn load(&mut self, key: Key, flags: u32) {
        *self = KeyRegisters { key, is_valid: flags & KEIF == 0, ..KeyRegisters::default() };
    }

    /// Take a write of the register `index` with KEYSIZE as `is_long`, which
    /// may set KEIF in `flags`.
    ///
    /// Section 49.7.2.
    pub fn write(&mut self, index: usize, value: u32, is_long: bool, flags: &mut u32) {
        let last = if is_long { 7 } else { 3 };
        // Section 49.7.16: registers 4 to 7 "have no effect when the key length
        // of 128 bits is selected".
        if index > last {
            return;
        }
        self.is_valid = false;
        let loading = Loading { next: if index == 0 { 0 } else { last }, is_ascending: index == 0 };
        let Loading { next, is_ascending } = self.loading.take().unwrap_or(loading);
        if index != next {
            *flags |= KEIF;
            return;
        }
        self.key.words[index] = value;
        (self.key.is_long, self.is_derived) = (is_long, false);
        if index == if is_ascending { last } else { 0 } {
            self.is_valid = *flags & KEIF == 0;
        } else {
            let next = if is_ascending { index + 1 } else { index - 1 };
            self.loading = Some(Loading { next, is_ascending });
        }
    }
}
