//! The hash and AES engine, HASHCRYPT: UM11126 rev 2.8 sections 47.12 to
//! 47.14.
//!
//! It calculates SHA-1 and SHA-256, and encrypts and decrypts with AES in the
//! modes ECB, CBC and CTR, with keys of 128, 192 and 256 bits. NEW_HASH of CTRL
//! starts an operation, for which CRYPTCFG is as it is then. The words come
//! from INDATA and its aliases, which a CPU or a DMA writes, or the engine
//! reads them as a bus master, by MEMCTRL and MEMADDR.
//!
//! COUNT of MEMCTRL is in blocks of 64 bytes for a hash, and by NXP's
//! `fsl_hashcrypt.c` in those of 16 for AES, for which table 987 does not say
//! another size. It also has the engine read from SRAM 0 and SRAM X alone,
//! where section 47.14.14 has the flash too and the driver gives it the stack.
//! Here it reads from any memory.
//!
//! An AES result stays in OUTDATA0 until the last of its words is read, and the
//! next waits for that. WAITING is set after a block once a word of its result
//! is read, and not at all with STREAMLAST, but for a key and an IV.
//!
//! With AESSECRET the key is the one that the PUF has put into the hold
//! register of KEY0, see [`crate::puf`]. An operation takes it as it starts, or
//! once the register has it. Its bytes come as from NXP's `fsl_puf.c`, the last
//! word of the key first, whatever SWAPKEY and MSW1ST are.
//!
//! # Timing model
//!
//! By section 47.13.3 a block takes 80 clocks with SHA-1 and 64 with SHA-256,
//! which are the steps of the algorithms. Section 47.14.14.1 has them the other
//! way round. With AES one takes 35 clocks to encrypt and 45 to decrypt, and
//! with longer keys 6 or 12 more (section 47.12.5). The next block can be
//! loaded meanwhile. As a bus master the engine reads a word in a clock, which
//! is an assumption.
//!
//! # What is not modelled
//!
//! A fault: ICB-AES, output by a DMA (DMA_O), LOCK but to unlock, a
//! hidden key of another length than AESKEYSZ has, and what the manual leaves
//! open, such as a change of MODE or CRYPTCFG in an operation, or a digest that
//! is read before it is there. MASK is only for ICB-AES and does nothing. On
//! revision 0A hidden keys need the accesses to be Secure privileged ones
//! (ES_LPC55S6x rev 2.9 section 3.18, erratum AES.1), and others are a fault.
// TODO: measure on hardware: the clocks of a hash, and of the bus master, what
// MEMCTRL accepts for AES while the key or the IV is missing, whether any word
// or the last clears DIGEST, and whose level the bus master has, as table 1007
// has it "only issue non-secure requests" while the engine is not locked, and
// MASTER_SEC_LEVEL has a level for it too, which the model takes.

use aes::cipher::{BlockCipherDecrypt, BlockCipherEncrypt, KeyInit};
use aes::{Aes128, Aes192, Aes256};
use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Rights, Size};
use microsim_core::sim::first;

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused, Requests};
use crate::fifos::check;
use crate::power::LowPower;
use crate::security::{self, Denied, Master};
use crate::signals::{Request, Signals, Wire};

const CTRL: u32 = 0x00;
const STATUS: u32 = 0x04;
const INTENSET: u32 = 0x08;
const INTENCLR: u32 = 0x0C;
const MEMCTRL: u32 = 0x10;
const MEMADDR: u32 = 0x14;
const INDATA: u32 = 0x20;
const ALIAS6: u32 = 0x3C;
const DIGEST0: u32 = 0x40;
const DIGEST7: u32 = 0x5C;
const CRYPTCFG: u32 = 0x80;
const CONFIG: u32 = 0x84;
const LOCK: u32 = 0x8C;
const MASK0: u32 = 0x90;
const MASK3: u32 = 0x9C;

/// Table 982.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: Some(0) },
    Modelled { name: "STATUS", offset: STATUS, reset: Some(0) },
    Modelled { name: "INTENSET", offset: INTENSET, reset: Some(0) },
    Modelled { name: "INTENCLR", offset: INTENCLR, reset: None },
    Modelled { name: "MEMCTRL", offset: MEMCTRL, reset: Some(0) },
    Modelled { name: "MEMADDR", offset: MEMADDR, reset: Some(0) },
    Modelled { name: "INDATA", offset: INDATA, reset: None },
    Modelled { name: "ALIAS0", offset: 0x24, reset: None },
    Modelled { name: "ALIAS1", offset: 0x28, reset: None },
    Modelled { name: "ALIAS2", offset: 0x2C, reset: None },
    Modelled { name: "ALIAS3", offset: 0x30, reset: None },
    Modelled { name: "ALIAS4", offset: 0x34, reset: None },
    Modelled { name: "ALIAS5", offset: 0x38, reset: None },
    Modelled { name: "ALIAS6", offset: ALIAS6, reset: None },
    Modelled { name: "DIGEST00", offset: DIGEST0, reset: Some(0) },
    Modelled { name: "DIGEST01", offset: 0x44, reset: Some(0) },
    Modelled { name: "DIGEST02", offset: 0x48, reset: Some(0) },
    Modelled { name: "DIGEST03", offset: 0x4C, reset: Some(0) },
    Modelled { name: "DIGEST04", offset: 0x50, reset: Some(0) },
    Modelled { name: "DIGEST05", offset: 0x54, reset: Some(0) },
    Modelled { name: "DIGEST06", offset: 0x58, reset: Some(0) },
    Modelled { name: "DIGEST07", offset: DIGEST7, reset: Some(0) },
    Modelled { name: "CRYPTCFG", offset: CRYPTCFG, reset: Some(0) },
    Modelled { name: "CONFIG", offset: CONFIG, reset: Some(FEATURES) },
    Modelled { name: "LOCK", offset: LOCK, reset: Some(0) },
    Modelled { name: "MASK0", offset: MASK0, reset: None },
    Modelled { name: "MASK1", offset: 0x94, reset: None },
    Modelled { name: "MASK2", offset: 0x98, reset: None },
    Modelled { name: "MASK3", offset: MASK3, reset: None },
];

/// CTRL (table 983).
const MODE: u32 = 7;
const SHA1: u32 = 1;
const SHA256: u32 = 2;
const AES: u32 = 4;
const ICB_AES: u32 = 5;
const NEW_HASH: u32 = 1 << 4;
const DMA_I: u32 = 1 << 8;
const DMA_O: u32 = 1 << 9;
const HASHSWPB: u32 = 1 << 12;
/// STATUS (table 984), whose first three bits are the interrupts.
const WAITING: u32 = 1 << 0;
const DIGEST: u32 = 1 << 1;
const ERROR: u32 = 1 << 2;
const NEEDKEY: u32 = 1 << 4;
const NEEDIV: u32 = 1 << 5;
const INTERRUPTS: u32 = WAITING | DIGEST | ERROR;
/// MEMCTRL (table 987).
const MASTER: u32 = 1 << 0;
const COUNT_AT: u32 = 16;
const COUNT: u32 = 0x7FF << COUNT_AT;
/// CRYPTCFG (table 1005).
const MSW1ST_OUT: u32 = 1 << 0;
const SWAPKEY: u32 = 1 << 1;
const SWAPDAT: u32 = 1 << 2;
const MSW1ST: u32 = 1 << 3;
const AESMODE_AT: u32 = 4;
const CBC: u32 = 1;
const CTR: u32 = 2;
const AESDECRYPT: u32 = 1 << 6;
const AESSECRET: u32 = 1 << 7;
const AESKEYSZ_AT: u32 = 8;
const AESCTRPOS_AT: u32 = 10;
const STREAMLAST: u32 = 1 << 16;
const CRYPTCFG_BITS: u32 = 0x1FFF | STREAMLAST | 0xF << 20;
/// CONFIG: two buffers, the DMA, the bus master, AES with each size of key, the
/// hidden key and ICB (table 982).
const FEATURES: u32 = 0x9CB;
/// LOCK (table 1007).
const SECLOCK: u32 = 3;
const PATTERN_AT: u32 = 4;
const PATTERN: u32 = 0xA75;

/// The words of a block of AES and of a hash.
const AES_WORDS: usize = 4;
const HASH_WORDS: usize = 16;

const fn refused<T>(what: &'static str) -> Result<T, Refused> {
    Err(Refused::Unmodelled(what))
}

/// The block cipher with its key.
#[derive(Clone)]
enum Cipher {
    Aes128(Aes128),
    Aes192(Aes192),
    Aes256(Aes256),
}

impl Cipher {
    /// That with `key`, whose length has to be one of a key.
    fn new(key: &[u8]) -> Cipher {
        let wrong = "a key is as long as AESKEYSZ has it";
        match key.len() {
            16 => Cipher::Aes128(Aes128::new_from_slice(key).expect(wrong)),
            24 => Cipher::Aes192(Aes192::new_from_slice(key).expect(wrong)),
            _ => Cipher::Aes256(Aes256::new_from_slice(key).expect(wrong)),
        }
    }

    fn encrypt(&self, block: u128) -> u128 {
        let mut block = block.to_be_bytes().into();
        match self {
            Cipher::Aes128(cipher) => cipher.encrypt_block(&mut block),
            Cipher::Aes192(cipher) => cipher.encrypt_block(&mut block),
            Cipher::Aes256(cipher) => cipher.encrypt_block(&mut block),
        }
        u128::from_be_bytes(block.into())
    }

    fn decrypt(&self, block: u128) -> u128 {
        let mut block = block.to_be_bytes().into();
        match self {
            Cipher::Aes128(cipher) => cipher.decrypt_block(&mut block),
            Cipher::Aes192(cipher) => cipher.decrypt_block(&mut block),
            Cipher::Aes256(cipher) => cipher.decrypt_block(&mut block),
        }
        u128::from_be_bytes(block.into())
    }
}

/// An operation with AES.
#[derive(Clone)]
struct Aes {
    /// CRYPTCFG as the operation started.
    config: u32,
    cipher: Option<Cipher>,
    /// The IV or the counter of the next block.
    iv: Option<u128>,
}

impl Aes {
    fn mode(&self) -> u32 {
        self.config >> AESMODE_AT & 3
    }

    /// The words of the key.
    fn key_words(&self) -> usize {
        4 + 2 * (self.config >> AESKEYSZ_AT & 3) as usize
    }

    /// Take the hidden key `words`, if it is that and there.
    fn hidden_key_take(&mut self, words: &[u32]) {
        let is_wanted = self.config & AESSECRET != 0 && self.cipher.is_none();
        if is_wanted && words.len() == self.key_words() {
            let key: Vec<u8> = words.iter().rev().flat_map(|word| word.to_be_bytes()).collect();
            self.cipher = Some(Cipher::new(&key));
        }
    }

    fn needs_iv(&self) -> bool {
        self.mode() != 0 && self.iv.is_none()
    }

    /// The bytes of `words` as they were given, the most significant first.
    fn bytes(&self, mut words: Vec<u32>, swap: u32) -> Vec<u8> {
        if self.config & MSW1ST == 0 {
            words.reverse();
        }
        let swaps = self.config & swap != 0;
        let bytes = |word: u32| if swaps { word.to_le_bytes() } else { word.to_be_bytes() };
        words.into_iter().flat_map(bytes).collect()
    }

    fn block(&self, words: Vec<u32>) -> u128 {
        self.bytes(words, SWAPDAT).into_iter().fold(0, |block, byte| block << 8 | u128::from(byte))
    }

    /// The result for `words`, and the clocks that it takes.
    fn run(&mut self, words: Vec<u32>) -> (u128, u64) {
        let (block, iv) = (self.block(words), self.iv.unwrap_or(0));
        let cipher = self.cipher.as_ref().expect("data comes after the key");
        let encrypts = self.config & AESDECRYPT == 0;
        let (result, next) = match (self.mode(), encrypts) {
            (CTR, _) => (cipher.encrypt(iv) ^ block, self.counter_next(iv)),
            (CBC, true) => {
                let result = cipher.encrypt(block ^ iv);
                (result, result)
            }
            (CBC, false) => (cipher.decrypt(block) ^ iv, block),
            (_, true) => (cipher.encrypt(block), iv),
            (_, false) => (cipher.decrypt(block), iv),
        };
        self.iv = self.iv.map(|_| next);
        let more = 6 * u64::from(self.config >> AESKEYSZ_AT & 3);
        (result, more + if encrypts || self.mode() == CTR { 35 } else { 45 })
    }

    /// The counter after `counter`, of which 16 bits count, without a carry.
    fn counter_next(&self, counter: u128) -> u128 {
        let at = 16 * (self.config >> AESCTRPOS_AT & 7);
        let count = (counter >> at) as u16;
        counter & !(0xFFFF << at) | u128::from(count.wrapping_add(1)) << at
    }

    /// The words of OUTDATA0 with `result`.
    fn output(&self, result: u128) -> [u32; 8] {
        let mut output = [0; 8];
        for (n, word) in output[..AES_WORDS].iter_mut().enumerate() {
            let place = if self.config & MSW1ST_OUT != 0 { 3 - n } else { n };
            *word = (result >> (32 * place)) as u32;
        }
        output
    }
}

/// A hash.
#[derive(Clone)]
struct Hash {
    is_sha256: bool,
    /// Of which SHA-1 has the first five.
    state: [u32; 8],
}

impl Hash {
    /// FIPS 180-4 sections 5.3.1 and 5.3.3.
    fn new(is_sha256: bool) -> Hash {
        let state = match is_sha256 {
            true => [
                0x6A09_E667,
                0xBB67_AE85,
                0x3C6E_F372,
                0xA54F_F53A,
                0x510E_527F,
                0x9B05_688C,
                0x1F83_D9AB,
                0x5BE0_CD19,
            ],
            false => [0x6745_2301, 0xEFCD_AB89, 0x98BA_DCFE, 0x1032_5476, 0xC3D2_E1F0, 0, 0, 0],
        };
        Hash { is_sha256, state }
    }

    /// Add a block. Returns the clocks that it takes.
    fn run(&mut self, words: &[u32]) -> u64 {
        let mut block = [0; 4 * HASH_WORDS];
        for (bytes, word) in block.as_chunks_mut().0.iter_mut().zip(words) {
            *bytes = word.to_be_bytes();
        }
        if self.is_sha256 {
            sha2::block_api::compress256(&mut self.state, &[block]);
            return 64;
        }
        let [a, b, c, d, e, ..] = self.state;
        let mut state = [a, b, c, d, e];
        sha1::block_api::compress(&mut state, &[block]);
        self.state[..5].copy_from_slice(&state);
        80
    }
}

#[derive(Clone)]
enum Kind {
    Hash(Hash),
    Aes(Box<Aes>),
}

/// What NEW_HASH started.
#[derive(Clone)]
struct Operation {
    kind: Kind,
    /// The cycle it started at, after which the engine waits for data.
    since: u64,
    /// The words of the buffer that is loaded.
    input: Vec<u32>,
    /// The clock at which the block that the engine works on is done, and what
    /// it leaves in DIGEST.
    busy: Option<(u64, [u32; 8])>,
    /// It has had a result.
    has_result: bool,
    /// An AES result has words to be read.
    is_unread: bool,
    /// The result of the last AES block has not been looked at.
    is_held: bool,
    /// The bus master had an error.
    has_failed: bool,
}

impl Operation {
    fn new(kind: Kind, since: u64) -> Operation {
        Operation {
            kind,
            since,
            input: Vec::new(),
            busy: None,
            has_result: false,
            is_unread: false,
            is_held: false,
            has_failed: false,
        }
    }

    /// The bits of STATUS for what comes before the data.
    fn needs(&self) -> u32 {
        match &self.kind {
            Kind::Aes(aes) if aes.cipher.is_none() => NEEDKEY,
            Kind::Aes(aes) if aes.needs_iv() => NEEDIV,
            _ => 0,
        }
    }

    /// The words that the buffer takes.
    fn words(&self) -> usize {
        match &self.kind {
            Kind::Hash(_) => HASH_WORDS,
            Kind::Aes(aes) if aes.cipher.is_none() => aes.key_words(),
            Kind::Aes(_) => AES_WORDS,
        }
    }

    fn is_full(&self) -> bool {
        self.input.len() == self.words()
    }

    /// Take the key or the IV, once the buffer has it.
    fn preface_take(&mut self) {
        if !self.is_full() {
            return;
        }
        let Kind::Aes(aes) = &mut self.kind else { return };
        if aes.cipher.is_none() {
            let key = aes.bytes(std::mem::take(&mut self.input), SWAPKEY);
            aes.cipher = Some(Cipher::new(&key));
        } else if aes.needs_iv() {
            aes.iv = Some(aes.block(std::mem::take(&mut self.input)));
        }
    }

    /// End the block that is done by `cycle`, and begin the next if there is
    /// one. Returns the result of the former.
    fn advance(&mut self, cycle: u64) -> Option<[u32; 8]> {
        let done = self.busy.filter(|&(done_at, _)| done_at <= cycle && !self.is_unread);
        if done.is_some() {
            self.busy = None;
            self.has_result = true;
            self.is_unread = matches!(self.kind, Kind::Aes(_));
        }
        if self.busy.is_none() && self.is_full() && self.needs() == 0 {
            let words = std::mem::take(&mut self.input);
            let (result, clocks) = match &mut self.kind {
                Kind::Hash(hash) => {
                    let clocks = hash.run(&words);
                    (hash.state, clocks)
                }
                Kind::Aes(aes) => {
                    let (result, clocks) = aes.run(words);
                    (aes.output(result), clocks)
                }
            };
            self.busy = Some((cycle + clocks, result));
        }
        done.map(|(_, result)| result)
    }
}

/// What the engine does next by itself.
enum Step {
    /// It reads the word at the address.
    Read(u32),
    /// Something is due at the cycle.
    Until(u64),
    Idle,
}

#[derive(Clone)]
pub(crate) struct Hashcrypt {
    irq: u32,
    has_aes1: bool,
    wire: Wire,
    is_requesting: bool,
    /// CTRL but for NEW_HASH.
    ctrl: u32,
    cryptcfg: u32,
    /// MEMCTRL, whose COUNT counts down.
    memctrl: u32,
    memaddr: u32,
    /// The cycle from which the bus master reads, if it does.
    reads_from: Option<u64>,
    interrupts_enabled: u32,
    requests: Requests,
    has_error: bool,
    operation: Option<Operation>,
    digest: [u32; 8],
}

impl Hashcrypt {
    /// The engine, which requests the interrupt `irq` and has the erratum AES.1
    /// if `has_aes1`, as after reset.
    pub fn new(irq: u32, has_aes1: bool, signals: &Signals) -> Hashcrypt {
        Hashcrypt {
            irq,
            has_aes1,
            wire: signals.request(Request::Hash),
            is_requesting: false,
            ctrl: 0,
            cryptcfg: 0,
            memctrl: 0,
            memaddr: 0,
            reads_from: None,
            interrupts_enabled: 0,
            requests: Requests::default(),
            has_error: false,
            operation: None,
            digest: [0; 8],
        }
    }

    fn is_waiting(&self, cycle: u64) -> bool {
        let Some(operation) = &self.operation else { return false };
        let takes_data = match operation.kind {
            Kind::Aes(_) if operation.needs() == 0 => {
                !operation.is_held && self.cryptcfg & STREAMLAST == 0
            }
            _ => true,
        };
        takes_data
            && cycle > operation.since
            && self.reads_from.is_none()
            && !operation.has_failed
            && !operation.is_full()
    }

    fn has_digest(&self) -> bool {
        self.operation.as_ref().is_some_and(|operation| match operation.kind {
            Kind::Aes(_) => operation.is_unread,
            Kind::Hash(_) => {
                operation.has_result
                    && operation.busy.is_none()
                    && operation.input.is_empty()
                    && self.reads_from.is_none()
                    && !operation.has_failed
            }
        })
    }

    fn status(&self, cycle: u64) -> u32 {
        let flag = |is_set, flag| if is_set { flag } else { 0 };
        let status = flag(self.has_digest(), DIGEST) | flag(self.has_error, ERROR);
        match &self.operation {
            Some(operation) if self.is_waiting(cycle) => status | WAITING | operation.needs(),
            _ => status,
        }
    }

    /// Do what is due, and request what follows from that.
    fn settle(&mut self, cx: &mut BusCx) {
        if let Some(Operation { kind: Kind::Aes(aes), .. }) = &mut self.operation {
            aes.hidden_key_take(&cx.shared::<Shared>().keys[0]);
        }
        if let Some(operation) = &mut self.operation
            && let Some(result) = operation.advance(cx.cycle)
        {
            self.digest = result;
        }
        let mut wanted = self.status(cx.cycle) & self.interrupts_enabled;
        // "The interrupt is cleared when any data is written" (table 985).
        if self.operation.as_ref().is_some_and(|operation| !operation.input.is_empty()) {
            wanted &= !WAITING;
        }
        self.requests.set(cx.cycle, wanted);
        let requests = self.ctrl & DMA_I != 0 && self.is_waiting(cx.cycle);
        if requests != self.is_requesting {
            self.is_requesting = requests;
            self.wire.drive(requests, cx);
        }
    }

    /// Whether it has worked on something until `cycle`.
    fn is_at_work(&self, cycle: u64) -> bool {
        let busy = self.operation.as_ref().and_then(|operation| operation.busy);
        self.reads_from.is_some() || busy.is_some_and(|(done_at, _)| done_at >= cycle)
    }

    fn step(&self, cycle: u64) -> Step {
        let Some(operation) = &self.operation else { return Step::Idle };
        if let Some(from) = self.reads_from
            && !operation.is_full()
        {
            return if cycle < from { Step::Until(from) } else { Step::Read(self.memaddr) };
        }
        let done_at = operation.busy.map(|(done_at, _)| done_at);
        let due = [Some(operation.since + 1), done_at].into_iter().flatten();
        due.filter(|&due| due > cycle).min().map_or(Step::Idle, Step::Until)
    }

    /// Whether the operation can take data as it is configured.
    fn config_check(&self) -> Result<(), Refused> {
        let Some(Operation { kind: Kind::Aes(aes), .. }) = &self.operation else { return Ok(()) };
        if (aes.config ^ self.cryptcfg) & !STREAMLAST != 0 {
            return refused("data for an AES operation after a change of CRYPTCFG");
        }
        if aes.cipher.is_none() && aes.config & AESSECRET != 0 {
            return refused("data for an AES operation that waits for its hidden key (AESSECRET)");
        }
        Ok(())
    }

    fn ctrl_write(&mut self, value: u32, cx: &BusCx) -> Result<(), Refused> {
        let bits = MODE | NEW_HASH | DMA_I | DMA_O | HASHSWPB;
        check(value, bits, &[(DMA_O, "the output of the Hash-Crypt engine by DMA (DMA_O)")])?;
        let mode = value & MODE;
        match mode {
            0 | SHA1 | SHA256 | AES => {}
            ICB_AES => return refused("ICB-AES of the Hash-Crypt engine (MODE)"),
            _ => return refused("a reserved MODE of the Hash-Crypt engine"),
        }
        if (value & NEW_HASH != 0 || mode == 0) && self.reads_from.is_some() {
            return refused("the end of an operation while the Hash-Crypt engine reads memory");
        }
        if value & NEW_HASH != 0 && mode != 0 {
            let kind = match mode {
                AES => Kind::Aes(Box::new(self.aes(cx)?)),
                _ => Kind::Hash(Hash::new(mode == SHA256)),
            };
            self.operation = Some(Operation::new(kind, cx.cycle));
        } else if mode == 0 {
            self.operation = None;
        } else if mode != self.ctrl & MODE {
            return refused("another MODE of the Hash-Crypt engine without NEW_HASH");
        }
        self.ctrl = value & !NEW_HASH;
        Ok(())
    }

    /// An operation with AES, as CRYPTCFG has it.
    fn aes(&self, cx: &BusCx) -> Result<Aes, Refused> {
        let mut aes = Aes { config: self.cryptcfg, cipher: None, iv: None };
        if aes.mode() == 3 || aes.key_words() > 8 {
            return refused("a reserved AESMODE or AESKEYSZ of the Hash-Crypt engine");
        }
        if aes.config & AESSECRET != 0 {
            if self.has_aes1 && cx.rights() != Rights::ALL {
                return refused(
                    "a hidden key for an access that is not Secure and privileged (erratum AES.1)",
                );
            }
            let key = &cx.shared::<Shared>().keys[0];
            if !key.is_empty() && key.len() != aes.key_words() {
                return refused("a hidden key of another length than AESKEYSZ has");
            }
            aes.hidden_key_take(key);
        }
        Ok(aes)
    }

    /// A CPU or a DMA writes `word` to INDATA.
    fn word_write(&mut self, word: u32, cycle: u64) -> Result<(), Refused> {
        if self.reads_from.is_some() {
            return refused("a write to INDATA while the Hash-Crypt engine reads memory");
        }
        if !self.is_waiting(cycle) {
            self.has_error = true;
            return Ok(());
        }
        self.config_check()?;
        let Some(operation) = &mut self.operation else { return Ok(()) };
        let is_data = operation.needs() == 0;
        // DIGEST "is cleared when any data is written".
        operation.is_unread = false;
        self.word_take(word);
        if let Some(operation) = &mut self.operation {
            operation.is_held |= is_data && operation.is_full();
        }
        Ok(())
    }

    /// Put `word` into the buffer.
    fn word_take(&mut self, word: u32) {
        let Some(operation) = &mut self.operation else { return };
        // The hash is over the bytes as they are in memory.
        let is_swapped = matches!(operation.kind, Kind::Hash(_)) && self.ctrl & HASHSWPB == 0;
        operation.input.push(if is_swapped { word.swap_bytes() } else { word });
        operation.preface_take();
    }

    fn memctrl_write(&mut self, value: u32, cycle: u64) -> Result<(), Refused> {
        check(value, MASTER | COUNT, &[])?;
        if self.reads_from.is_some() {
            return refused("a write to MEMCTRL while the Hash-Crypt engine reads memory");
        }
        self.memctrl = value;
        if value & COUNT == 0 {
            return Ok(());
        }
        if value & MASTER == 0 {
            return refused("a COUNT of the Hash-Crypt engine without MASTER (MEMCTRL)");
        }
        self.config_check()?;
        match &mut self.operation {
            Some(operation) if operation.has_failed => {
                refused("more data for the Hash-Crypt engine after a bus error, without NEW_HASH")
            }
            Some(operation) if operation.needs() == 0 && operation.input.is_empty() => {
                operation.is_unread = false;
                self.reads_from = Some(cycle + 1);
                Ok(())
            }
            Some(_) => refused("MEMCTRL with a key, an IV or the rest of a block to be written"),
            None => refused("MEMCTRL of the Hash-Crypt engine without an operation"),
        }
    }

    /// The bus master has read `word`.
    fn master_take(&mut self, word: u32) {
        self.word_take(word);
        self.memaddr = self.memaddr.wrapping_add(4);
        let Some(operation) = &mut self.operation else { return };
        if operation.is_full() {
            self.memctrl -= 1 << COUNT_AT;
            operation.is_held = true;
            if self.memctrl & COUNT == 0 {
                self.reads_from = None;
            }
        }
    }

    /// The bus master had an error. "If a bus error occurs, it will stop with
    /// this field set to indicate the block that failed."
    fn master_fail(&mut self) {
        (self.has_error, self.reads_from) = (true, None);
        if let Some(operation) = &mut self.operation {
            operation.has_failed = true;
        }
    }

    /// Read word `n` of the digest.
    fn digest_read(&mut self, n: usize, cx: &mut BusCx) -> Result<u32, Refused> {
        let has_digest = self.has_digest();
        let word = self.digest[n];
        let Some(operation) = &mut self.operation else { return Ok(word) };
        match operation.kind {
            Kind::Hash(_) if !has_digest => {
                return refused("a read of DIGEST while there is no digest");
            }
            Kind::Aes(_) if !operation.has_result => {
                return refused("a read of OUTDATA0 before the first result of AES");
            }
            Kind::Aes(_) if n >= AES_WORDS => {
                return refused("a read of OUTDATA0 after the words of an AES result");
            }
            Kind::Aes(_) if operation.is_unread => {
                operation.is_held = false;
                operation.is_unread = n + 1 != AES_WORDS;
                self.settle(cx);
                cx.wake();
            }
            _ => {}
        }
        Ok(word)
    }

    fn clear(&mut self, cx: &mut BusCx) {
        self.wire.drive(false, cx);
        *self = Hashcrypt {
            is_requesting: false,
            ctrl: 0,
            cryptcfg: 0,
            memctrl: 0,
            memaddr: 0,
            reads_from: None,
            interrupts_enabled: 0,
            requests: Requests::default(),
            has_error: false,
            operation: None,
            digest: [0; 8],
            ..*self
        };
    }
}

impl Block for Hashcrypt {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.settle(cx);
        Ok(match offset {
            CTRL => self.ctrl,
            STATUS => self.status(cx.cycle),
            INTENSET => self.interrupts_enabled,
            MEMCTRL => self.memctrl,
            MEMADDR => self.memaddr,
            DIGEST0..=DIGEST7 => return self.digest_read((offset - DIGEST0) as usize / 4, cx),
            CRYPTCFG => self.cryptcfg,
            CONFIG => FEATURES,
            LOCK => 0,
            INTENCLR | INDATA..=ALIAS6 | MASK0..=MASK3 => {
                return refused("a read of a register that is only written");
            }
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.settle(cx);
        match offset {
            CTRL => self.ctrl_write(value, cx)?,
            STATUS => self.has_error &= value & ERROR == 0,
            INTENSET => {
                check(value, INTERRUPTS, &[])?;
                self.interrupts_enabled |= value;
            }
            INTENCLR => {
                check(value, INTERRUPTS, &[])?;
                self.interrupts_enabled &= !value;
            }
            MEMCTRL => self.memctrl_write(value, cx.cycle)?,
            MEMADDR if self.reads_from.is_some() => {
                return refused("a write to MEMADDR while the Hash-Crypt engine reads memory");
            }
            MEMADDR if !value.is_multiple_of(4) => {
                return refused("a MEMADDR of the Hash-Crypt engine that is not aligned");
            }
            MEMADDR => self.memaddr = value,
            INDATA..=ALIAS6 => self.word_write(value, cx.cycle)?,
            CRYPTCFG => {
                check(value, CRYPTCFG_BITS, &[])?;
                self.cryptcfg = value;
            }
            // Without the pattern nothing changes.
            LOCK if value >> PATTERN_AT == PATTERN && value & SECLOCK != 0 => {
                return refused("the lock of the Hash-Crypt engine (LOCK)");
            }
            LOCK | MASK0..=MASK3 => {}
            DIGEST0..=DIGEST7 | CONFIG => {
                return refused("a write to a register that is only read");
            }
            _ => return Err(Refused::NoModel),
        }
        self.settle(cx);
        Ok(())
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        self.clear(cx);
    }

    fn sleep(&mut self, _: LowPower, cx: &mut BusCx) -> Result<(), Refused> {
        if self.is_at_work(cx.cycle) {
            return Err(Refused::Unmodelled("a low-power mode while it works"));
        }
        Ok(())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.clear(cx);
        Ok(())
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle) != 0) << self.irq
    }
}

/// Work through the blocks, and read those of the bus master.
pub(crate) async fn run(cx: Cx<Bus<Hashcrypt>>) {
    loop {
        let (step, is_stopped) = cx.access(|bus, cx| {
            let was_at_work = bus.block.is_at_work(cx.cycle);
            bus.block.settle(cx);
            let gates = &cx.shared::<Shared>().gates;
            let is_clocked = bus.gate.is_none_or(|gate| gate.check(gates).is_ok());
            (bus.block.step(cx.cycle), was_at_work && !is_clocked)
        });
        if is_stopped {
            let what = "the Hash-Crypt engine at work while its clock is off (AHBCLKCTRL2)";
            cx.fault(PeripheralFault::Unmodelled { what });
            return;
        }
        match step {
            Step::Read(address) => match master_read(&cx, address).await {
                Ok(word) => cx.regs(|bus| bus.block.master_take(word)),
                Err(Denied::BusError) => cx.regs(|bus| bus.block.master_fail()),
                Err(Denied::Unmodelled(what)) => {
                    cx.fault(PeripheralFault::Unmodelled { what });
                    return;
                }
            },
            Step::Until(cycle) => _ = first([cx.until(cycle), cx.written()]).await,
            Step::Idle => cx.written().await,
        }
    }
}

/// Read the word at `address`, which takes a clock.
async fn master_read(cx: &Cx<Bus<Hashcrypt>>, address: u32) -> Result<u32, Denied> {
    let checked = cx.access(|_, cx| security::master_check(Master::Hash, address, false, cx));
    let read = match checked {
        Ok(rights) => cx.bus_read_as(rights, address, Size::Word).await,
        Err(denied) => return Err(denied),
    };
    cx.clocks(1).await;
    read.map_err(|_| Denied::BusError)
}
