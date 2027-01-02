//! The PUF controller and the key management: UM11126 rev 2.8 section 47.11.
//!
//! An SRAM whose contents at power-on are a chip's own gives the PUF a secret.
//! ENROLL makes an activation code, with which START finds the secret again.
//! With it the PUF wraps keys into key codes, and GETKEY unwraps them, into
//! KEYOUTPUT or, those of index 0, into the hold registers of the AES engine
//! and PRINCE, which no software can read.
//!
//! The codes are not those of a chip, which are NXP's and not documented, but
//! for the header of a key code (table 978). Here the secret follows from the
//! simulation's seed and the chip's reference, as the numbers of the RNG do. So
//! the codes work in every simulation with the same seed, and not for another
//! chip, for which START and GETKEY end in the error state.
//!
//! Figure 179 has the states. Only an SRAM that was off for long enough starts
//! anew. The manual has "up to 400 ms" for that, by the temperature, and here
//! it takes all of it. NXP's `fsl_puf.c` tries 50 ms first, and 400 ms if the
//! PUF is in the error state after that. Until then a power-up is as a reset,
//! which leaves an enrolled PUF in the error state, and a started one waiting
//! for START. RAMON is off after a reset of the chip and of the PUF alone.
//!
//! A key store in the protected flash region has the boot ROM start the PUF
//! with its activation code before the program, see [`crate::boot`].
//!
//! # Timing model
//!
//! The operations take the clocks of table 976 when the firmware is fast. Here
//! the words of a code or a key come in equal steps.
//!
//! # What is not modelled
//!
//! A fault: a key of a blocked index, a key into a hold register that has one,
//! or that is longer than it, and the reserved values of the fields of the key
//! management. KEYMASK has no effect that firmware can see.
// TODO: measure on hardware: RAMSTAT, VERSION, PWRCTRL after a reset of the PUF
// alone, what an access that sets ERROR of IFSTAT reads, and which reset ends
// the locks, which tables 968 and 971 have as a power-on reset and section
// 47.11.7.14 as "the next system reset".

use std::collections::VecDeque;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{BusCx, Reset, Signal};
use microsim_core::sim::{Time, first};
use sha2::{Digest, Sha256};

use crate::bus::{Block, Bus, Modelled, Refused, Requests};
use crate::fifos::check;
use crate::power::{LowPower, is_power_on};
use crate::rng::Noise;
use crate::{Shared, flash};

const CTRL: u32 = 0x00;
const KEYINDEX: u32 = 0x04;
const KEYSIZE: u32 = 0x08;
const STAT: u32 = 0x20;
const ALLOW: u32 = 0x28;
const KEYINPUT: u32 = 0x40;
const CODEINPUT: u32 = 0x44;
const CODEOUTPUT: u32 = 0x48;
const KEYOUTINDEX: u32 = 0x60;
const KEYOUTPUT: u32 = 0x64;
const IFSTAT: u32 = 0xDC;
const VERSION: u32 = 0xFC;
const INTEN: u32 = 0x100;
const INTSTAT: u32 = 0x104;
const PWRCTRL: u32 = 0x108;
const CFG: u32 = 0x10C;
const KEYLOCK: u32 = 0x200;
const KEYENABLE: u32 = 0x204;
const KEYRESET: u32 = 0x208;
const IDXBLK_L: u32 = 0x20C;
const IDXBLK_H_DP: u32 = 0x210;
const KEYMASK0: u32 = 0x214;
const KEYMASK3: u32 = 0x220;
const IDXBLK_H: u32 = 0x254;
const IDXBLK_L_DP: u32 = 0x258;
const SHIFT_STATUS: u32 = 0x25C;

/// Table 951. It has 0x8000_AAAA for IDXBLK_H_DP and IDXBLK_L_DP, whose own
/// tables have no lock there.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CTRL", offset: CTRL, reset: Some(0) },
    Modelled { name: "KEYINDEX", offset: KEYINDEX, reset: Some(0) },
    Modelled { name: "KEYSIZE", offset: KEYSIZE, reset: Some(0) },
    Modelled { name: "STAT", offset: STAT, reset: Some(BUSY) },
    Modelled { name: "ALLOW", offset: ALLOW, reset: Some(0) },
    Modelled { name: "KEYINPUT", offset: KEYINPUT, reset: Some(0) },
    Modelled { name: "CODEINPUT", offset: CODEINPUT, reset: Some(0) },
    Modelled { name: "CODEOUTPUT", offset: CODEOUTPUT, reset: Some(0) },
    Modelled { name: "KEYOUTINDEX", offset: KEYOUTINDEX, reset: Some(0) },
    Modelled { name: "KEYOUTPUT", offset: KEYOUTPUT, reset: Some(0) },
    Modelled { name: "IFSTAT", offset: IFSTAT, reset: Some(0) },
    Modelled { name: "VERSION", offset: VERSION, reset: Some(0) },
    Modelled { name: "INTEN", offset: INTEN, reset: Some(0) },
    Modelled { name: "INTSTAT", offset: INTSTAT, reset: Some(0) },
    Modelled { name: "PWRCTRL", offset: PWRCTRL, reset: Some(0) },
    Modelled { name: "CFG", offset: CFG, reset: Some(0) },
    Modelled { name: "KEYLOCK", offset: KEYLOCK, reset: Some(KEYLOCK_RESET) },
    Modelled { name: "KEYENABLE", offset: KEYENABLE, reset: Some(KEYENABLE_RESET) },
    Modelled { name: "KEYRESET", offset: KEYRESET, reset: Some(0) },
    Modelled { name: "IDXBLK_L", offset: IDXBLK_L, reset: Some(OPEN | UNLOCKED) },
    Modelled { name: "IDXBLK_H_DP", offset: IDXBLK_H_DP, reset: Some(OPEN) },
    Modelled { name: "KEYMASK0", offset: KEYMASK0, reset: Some(0) },
    Modelled { name: "KEYMASK1", offset: 0x218, reset: Some(0) },
    Modelled { name: "KEYMASK2", offset: 0x21C, reset: Some(0) },
    Modelled { name: "KEYMASK3", offset: KEYMASK3, reset: Some(0) },
    Modelled { name: "IDXBLK_H", offset: IDXBLK_H, reset: Some(OPEN | UNLOCKED) },
    Modelled { name: "IDXBLK_L_DP", offset: IDXBLK_L_DP, reset: Some(OPEN) },
    Modelled { name: "SHIFT_STATUS", offset: SHIFT_STATUS, reset: Some(0) },
];

/// CTRL (table 952).
const ZEROIZE: u32 = 1 << 0;
const ENROLL: u32 = 1 << 1;
const START: u32 = 1 << 2;
const GENERATEKEY: u32 = 1 << 3;
const SETKEY: u32 = 1 << 4;
const GETKEY: u32 = 1 << 6;
/// STAT (table 955).
const BUSY: u32 = 1 << 0;
const SUCCESS: u32 = 1 << 1;
const ERROR: u32 = 1 << 2;
const KEYINREQ: u32 = 1 << 4;
const KEYOUTAVAIL: u32 = 1 << 5;
const CODEINREQ: u32 = 1 << 6;
const CODEOUTAVAIL: u32 = 1 << 7;
/// ALLOW (table 956).
const ALLOWENROLL: u32 = 1 << 0;
const ALLOWSTART: u32 = 1 << 1;
const ALLOWSETKEY: u32 = 1 << 2;
const ALLOWGETKEY: u32 = 1 << 3;
/// INTEN and INTSTAT (tables 964 and 965): READY, and the bits of STAT.
const READY: u32 = 1 << 0;
const INTERRUPTS: u32 = READY | SUCCESS | ERROR | KEYINREQ | KEYOUTAVAIL | CODEINREQ | CODEOUTAVAIL;
/// PWRCTRL (table 966).
const RAMON: u32 = 1 << 0;
const RAMSTAT: u32 = 1 << 1;
/// CFG (table 967).
const BLOCKENROLL_SETKEY: u32 = 1 << 0;
const BLOCKKEYOUTPUT: u32 = 1 << 1;
/// The fields of KEYLOCK, KEYENABLE, KEYRESET and the IDXBLK registers, of 2
/// bits each (tables 968 to 974).
const OFF: u32 = 1;
const ON: u32 = 2;
const KEYLOCK_RESET: u32 = 0xAA;
const KEYENABLE_RESET: u32 = 0x55;
const OPEN: u32 = 0xAAAA;
const LOCK_IDX_AT: u32 = 30;
const UNLOCKED: u32 = ON << LOCK_IDX_AT;

/// The keys of the key management: KEY0 is that of the AES engine, and the
/// others those of PRINCE's regions.
pub(crate) const KEYS: usize = 4;
/// The words of the longest key that a hold register takes, and of an
/// activation code (section 47.11.7.2).
const HOLD_WORDS: usize = 8;
pub(crate) const ACTIVATION_WORDS: usize = 1192 / 4;

/// How long the SRAM has to be off to lose its contents (section 47.11.4).
const DISCHARGE: Time = Time::from_ms(400);

/// The clocks of the operations (table 976), to the first word of those with
/// words, and until RAMSTAT is set. The last two are assumptions.
const INITIALIZATION: u64 = 46_200;
const FIRST_WORD: u64 = 100;
const RAM_ON: u64 = 64;

const fn refused<T>(what: &'static str) -> Result<T, Refused> {
    Err(Refused::Unmodelled(what))
}

/// The states of figure 179, but for those while it is busy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Unpowered,
    Cold,
    Warm,
    Enrolled,
    Started,
    Error,
}

/// What the PUF works on.
#[derive(Clone, Debug)]
struct Operation {
    command: u32,
    /// The words that it still asks for, and those that it was given.
    wanted: usize,
    input: Vec<u32>,
    output: VecDeque<u32>,
    /// The index of the key that it gives, if that is not hidden.
    key_index: Option<u32>,
    /// It asks for a word, or has one.
    is_offering: bool,
    /// The clocks between two words.
    step: u64,
}

impl Operation {
    /// The bit of STAT for what it waits for.
    fn offer(&self) -> u32 {
        match (self.is_offering, self.wanted > 0) {
            (false, _) => 0,
            (true, true) if self.command == SETKEY => KEYINREQ,
            (true, true) => CODEINREQ,
            (true, false) if self.command == GETKEY => KEYOUTAVAIL,
            (true, false) => CODEOUTAVAIL,
        }
    }
}

/// The secret that the PUF has from its SRAM and an enrollment.
#[derive(Clone)]
struct Secret([u8; 32]);

impl Secret {
    /// That of the chip with `noise`, for the enrollment `nonce`.
    fn new(noise: &Noise, nonce: [u32; 2]) -> Secret {
        let mut hash = Sha256::new();
        hash.update(noise.draw("PUF").to_le_bytes());
        nonce.iter().for_each(|word| hash.update(word.to_le_bytes()));
        Secret(hash.finalize().into())
    }

    /// `count` words that follow from the secret and `salt`.
    fn words(&self, salt: &[u32], count: usize) -> Vec<u32> {
        let block = |n: u32| {
            let mut hash = Sha256::new();
            hash.update(self.0);
            salt.iter().chain([&n]).for_each(|word| hash.update(word.to_le_bytes()));
            <[u8; 32]>::from(hash.finalize())
        };
        let words = (0..).flat_map(|n| {
            let bytes = block(n);
            bytes.as_chunks().0.iter().map(|&word| u32::from_le_bytes(word)).collect::<Vec<_>>()
        });
        words.take(count).collect()
    }

    fn activation_code(&self, nonce: [u32; 2]) -> Vec<u32> {
        let mut code = nonce.to_vec();
        code.extend(self.words(&nonce, ACTIVATION_WORDS - 2));
        code
    }

    /// The secret of an activation code, if it is of this chip.
    fn of(noise: &Noise, code: &[u32]) -> Option<Secret> {
        let &[first, second, ..] = code else { return None };
        let nonce = [first, second];
        let secret = Secret::new(noise, nonce);
        (secret.activation_code(nonce) == code).then_some(secret)
    }

    /// The key code of `key` with `header`: a tag of the key, and the key as
    /// that conceals it.
    fn key_code(&self, header: u32, key: &[u32]) -> Vec<u32> {
        let mut key = key.to_vec();
        key.resize(key.len().next_multiple_of(8), 0);
        let salt: Vec<u32> = [header].into_iter().chain(key.iter().copied()).collect();
        let tag = self.words(&salt, 4);
        let pad = self.words(&tag, key.len());
        let concealed = key.iter().zip(pad).map(|(word, pad)| word ^ pad);
        [header].into_iter().chain(tag.iter().copied()).chain(concealed).collect()
    }

    /// The key of the key code `code`, if it is of this secret.
    fn key(&self, code: &[u32]) -> Option<Vec<u32>> {
        let (header, tag, concealed) = (*code.first()?, code.get(1..5)?, code.get(5..)?);
        let pad = self.words(tag, concealed.len());
        let mut key: Vec<u32> = concealed.iter().zip(pad).map(|(word, pad)| word ^ pad).collect();
        key.truncate(size_words(header >> 24));
        (self.key_code(header, &key) == code).then_some(key)
    }
}

/// The header of a key code, as its first word (figure 180): the type in byte
/// 0, the index in byte 1 and the size in byte 3.
fn header(is_generated: bool, index: u32, size: u32) -> u32 {
    u32::from(is_generated) | index << 8 | size << 24
}

/// Whether `word` can be a header.
fn is_header(word: u32) -> bool {
    word & !0x3F00_0F01 == 0
}

/// The words of a key whose KEYSIZE is `size`, in units of 64 bits (table 977).
fn size_words(size: u32) -> usize {
    2 * if size == 0 { 64 } else { size as usize }
}

/// The words of its key code, of "160 + (((Key size + 255) / 256) x 256)" bits.
fn code_words(size: u32) -> usize {
    5 + size_words(size).next_multiple_of(8)
}

/// The clocks of an operation in table 976 whose words, by the sizes that the
/// table has, are `words`.
fn step(command: u32, words: usize) -> u64 {
    let (total, longest) = match command {
        ENROLL => (17_100, ACTIVATION_WORDS),
        START => (37_000, ACTIVATION_WORDS),
        GENERATEKEY => (1_800, 13),
        SETKEY => (2_000, 21),
        _ => (2_100, 21),
    };
    (total - FIRST_WORD) / words.min(longest) as u64
}

#[derive(Clone)]
pub(crate) struct Puf {
    irq: u32,
    /// The address of the flash controller, which it tells of a change of the
    /// hold registers, as those have the keys of PRINCE.
    controller: u32,
    noise: Noise,
    /// How many random values it has drawn, which a reset does not start over.
    count: u64,
    state: State,
    /// What the SRAM still has of the state before it was off, and since when
    /// it is off. None for an SRAM that has lost its contents.
    before: Option<(State, Time)>,
    /// The PUF initializes itself. The state is the one that follows.
    is_initializing: bool,
    ram_ready_at: u64,
    /// The cycle at which the operation or the initialization goes on.
    due: Option<u64>,
    operation: Option<Operation>,
    secret: Option<Secret>,
    has_succeeded: bool,
    key_index: u32,
    key_size: u32,
    has_bus_error: bool,
    is_ready: bool,
    interrupts_enabled: u32,
    requests: Requests,
    cfg: u32,
    key_lock: u32,
    key_enable: u32,
    /// IDXBLK_L and IDXBLK_H, and their duplicates.
    blocks: [u32; 2],
    duplicates: [u32; 2],
}

impl Puf {
    /// The PUF, which requests the interrupt `irq`, as after power-on. The
    /// flash controller is at `controller`.
    pub fn new(irq: u32, controller: u32, noise: Noise) -> Puf {
        Puf {
            irq,
            controller,
            noise,
            count: 0,
            state: State::Unpowered,
            before: None,
            is_initializing: false,
            ram_ready_at: 0,
            due: None,
            operation: None,
            secret: None,
            has_succeeded: false,
            key_index: 0,
            key_size: 0,
            has_bus_error: false,
            is_ready: false,
            interrupts_enabled: 0,
            requests: Requests::default(),
            cfg: 0,
            key_lock: KEYLOCK_RESET,
            key_enable: KEYENABLE_RESET,
            blocks: [OPEN | UNLOCKED; 2],
            duplicates: [OPEN; 2],
        }
    }

    fn random(&mut self) -> [u32; 2] {
        self.count += 1;
        let value = self.noise.draw(&format!("PUF {}", self.count));
        [value as u32, (value >> 32) as u32]
    }

    fn is_busy(&self) -> bool {
        self.state == State::Unpowered || self.is_initializing || self.operation.is_some()
    }

    fn status(&self) -> u32 {
        if self.is_busy() {
            return BUSY | self.operation.as_ref().map_or(0, Operation::offer);
        }
        if self.state == State::Error { ERROR } else { u32::from(self.has_succeeded) * SUCCESS }
    }

    fn allowed(&self) -> u32 {
        if self.is_busy() {
            return 0;
        }
        let allowed = match self.state {
            State::Cold => ALLOWENROLL | ALLOWSTART,
            State::Warm => ALLOWSTART,
            State::Enrolled => ALLOWSETKEY,
            State::Started => ALLOWSETKEY | ALLOWGETKEY,
            State::Unpowered | State::Error => 0,
        };
        match self.cfg & BLOCKENROLL_SETKEY {
            0 => allowed,
            _ => allowed & !(ALLOWENROLL | ALLOWSETKEY),
        }
    }

    fn interrupts_pending(&self) -> u32 {
        (self.status() & !BUSY | (u32::from(self.is_ready) * READY)) & self.interrupts_enabled
    }

    fn request(&mut self, cycle: u64) {
        self.requests.set(cycle, self.interrupts_pending());
    }

    fn power_on(&mut self, cx: &BusCx) {
        if self.state != State::Unpowered {
            return;
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        self.state = match self.before {
            Some((before, since)) if now < since + DISCHARGE => match before {
                State::Cold | State::Unpowered => State::Cold,
                State::Warm | State::Started => State::Warm,
                State::Enrolled | State::Error => State::Error,
            },
            _ => State::Cold,
        };
        self.is_initializing = true;
        self.ram_ready_at = cx.cycle + RAM_ON;
        self.due = Some(self.ram_ready_at + INITIALIZATION);
    }

    fn power_off(&mut self, cx: &BusCx) {
        if self.state == State::Unpowered {
            return;
        }
        let state = match &self.operation {
            Some(Operation { command: ENROLL, .. }) => State::Enrolled,
            _ => self.state,
        };
        self.before = Some((state, cx.clock.time_of_edge(cx.cycle)));
        self.state = State::Unpowered;
        (self.is_initializing, self.due, self.operation) = (false, None, None);
        (self.secret, self.has_succeeded) = (None, false);
    }

    fn command(&mut self, value: u32, cycle: u64) -> Result<(), Refused> {
        check(value, ZEROIZE | ENROLL | START | GENERATEKEY | SETKEY | GETKEY, &[])?;
        if value & ZEROIZE != 0 {
            if self.state == State::Unpowered {
                return refused("ZEROIZE of a PUF whose SRAM is off");
            }
            self.fail();
            return Ok(());
        }
        let allow = match value {
            0 => return Ok(()),
            ENROLL => ALLOWENROLL,
            START => ALLOWSTART,
            GENERATEKEY | SETKEY => ALLOWSETKEY,
            GETKEY => ALLOWGETKEY,
            // "Multiple commands are written at the same time."
            _ => 0,
        };
        if self.allowed() & allow == 0 {
            self.has_bus_error = true;
            return Ok(());
        }
        let (size, index) = (self.key_size, self.key_index);
        let (wanted, output) = match value {
            ENROLL => {
                let nonce = self.random();
                let secret = Secret::new(&self.noise, nonce);
                let code = secret.activation_code(nonce);
                self.secret = Some(secret);
                (0, code)
            }
            START => (ACTIVATION_WORDS, Vec::new()),
            GENERATEKEY => {
                let words = size_words(size);
                let key: Vec<u32> = (0..words / 2).flat_map(|_| self.random()).collect();
                (0, self.code_of(header(true, index, size), &key))
            }
            SETKEY => (size_words(size), Vec::new()),
            // The header says how many there are.
            _ => (1, Vec::new()),
        };
        let words = match value {
            SETKEY => wanted + code_words(size),
            _ => wanted + output.len(),
        };
        self.operation = Some(Operation {
            command: value,
            wanted,
            input: Vec::new(),
            output: output.into(),
            key_index: None,
            is_offering: false,
            step: step(value, words),
        });
        self.due = Some(cycle + FIRST_WORD);
        self.has_succeeded = false;
        Ok(())
    }

    fn code_of(&self, header: u32, key: &[u32]) -> Vec<u32> {
        let secret = self.secret.as_ref();
        secret.expect("a PUF with a command for keys has its secret").key_code(header, key)
    }

    /// End whatever goes on in the error state.
    fn fail(&mut self) {
        (self.state, self.is_initializing) = (State::Error, false);
        (self.operation, self.due, self.secret) = (None, None, None);
        self.is_ready = true;
    }

    /// Do what is due by `cx.cycle`.
    fn settle(&mut self, cx: &BusCx) {
        if self.due.is_some_and(|due| due <= cx.cycle) {
            self.due = None;
            if self.is_initializing {
                self.is_initializing = false;
                (self.is_ready, self.has_succeeded) = (true, self.state != State::Error);
            } else if let Some(operation) = &mut self.operation {
                if operation.wanted == 0 && operation.output.is_empty() {
                    self.state = match operation.command {
                        ENROLL => State::Enrolled,
                        START => State::Started,
                        _ => self.state,
                    };
                    self.operation = None;
                    (self.is_ready, self.has_succeeded) = (true, true);
                } else {
                    operation.is_offering = true;
                }
            }
        }
        self.request(cx.cycle);
    }

    /// The firmware writes `word` to the register that the bit `offer` of STAT
    /// asks for.
    fn word_write(&mut self, offer: u32, word: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let operation = self.operation.as_mut();
        let Some(operation) = operation.filter(|operation| operation.offer() == offer) else {
            self.has_bus_error = true;
            return Ok(());
        };
        operation.is_offering = false;
        operation.input.push(word);
        operation.wanted -= 1;
        if operation.command == GETKEY && operation.input.len() == 1 {
            if !is_header(word) {
                self.fail();
                return Ok(());
            }
            let (size, is_hidden) = (word >> 24, word >> 8 & 0xF == 0);
            operation.wanted = code_words(size) - 1;
            let words = code_words(size) + if is_hidden { 0 } else { size_words(size) };
            operation.step = step(GETKEY, words);
        }
        self.due = Some(cx.cycle + operation.step);
        if operation.wanted == 0 {
            self.input_take(cx)?;
        }
        Ok(())
    }

    /// Go on with an operation that has all of its words.
    fn input_take(&mut self, cx: &mut BusCx) -> Result<(), Refused> {
        let Some(operation) = &mut self.operation else { return Ok(()) };
        let input = std::mem::take(&mut operation.input);
        match operation.command {
            START => match Secret::of(&self.noise, &input) {
                Some(secret) => self.secret = Some(secret),
                None => self.fail(),
            },
            SETKEY => {
                let code = self.code_of(header(false, self.key_index, self.key_size), &input);
                if let Some(operation) = &mut self.operation {
                    operation.output = code.into();
                }
            }
            _ => match self.secret.as_ref().and_then(|secret| secret.key(&input)) {
                Some(key) => self.key_give(input[0] >> 8 & 0xF, key, cx)?,
                None => self.fail(),
            },
        }
        Ok(())
    }

    /// Give `key` to where its index has it go (table 979).
    fn key_give(&mut self, index: u32, mut key: Vec<u32>, cx: &mut BusCx) -> Result<(), Refused> {
        if index == 0 {
            let keys = &mut cx.shared_mut::<Shared>().keys;
            for (n, hold) in keys.iter_mut().enumerate() {
                if field(self.key_enable, n) != ON {
                    continue;
                }
                if !hold.is_empty() {
                    return refused("a key for a hold register that has one (KEYRESET)");
                }
                if key.len() > HOLD_WORDS {
                    return refused("a key of index 0 that is longer than 256 bits");
                }
                hold.clone_from(&key);
            }
            self.keys_changed(cx);
            return Ok(());
        }
        if self.is_blocked(index) {
            return refused("a key of a blocked index (IDXBLK)");
        }
        if index == 15 && self.cfg & BLOCKKEYOUTPUT != 0 {
            key.fill(0);
        }
        if let Some(operation) = &mut self.operation {
            (operation.key_index, operation.output) = (Some(index), key.into());
        }
        Ok(())
    }

    fn keys_changed(&self, cx: &mut BusCx) {
        cx.peripheral_signal(self.controller, Signal { number: flash::CODING, data: [0; 2] });
    }

    fn is_blocked(&self, index: u32) -> bool {
        let (half, n) = (index as usize / 8, index as usize % 8);
        [self.blocks[half], self.duplicates[half]].iter().any(|&fields| field(fields, n) != ON)
    }

    /// The firmware reads the register whose word the bit `offer` of STAT
    /// announces.
    fn word_read(&mut self, offer: u32, cx: &mut BusCx) -> u32 {
        let operation = self.operation.as_mut();
        let Some(operation) = operation.filter(|operation| operation.offer() == offer) else {
            self.has_bus_error = true;
            return 0;
        };
        operation.is_offering = false;
        self.due = Some(cx.cycle + operation.step);
        cx.wake();
        operation.output.pop_front().unwrap_or(0)
    }

    fn key_index_read(&mut self) -> u32 {
        let operation = self.operation.as_ref();
        match operation.filter(|operation| operation.offer() == KEYOUTAVAIL) {
            Some(operation) => operation.key_index.unwrap_or(0),
            None => {
                self.has_bus_error = true;
                0
            }
        }
    }

    fn is_key_locked(&self, n: usize) -> bool {
        field(self.key_lock, n) == OFF
    }

    fn key_management_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), Refused> {
        match offset {
            KEYLOCK => {
                fields_check(value, &[OFF, ON])?;
                for n in (0..KEYS).filter(|&n| !self.is_key_locked(n)).collect::<Vec<_>>() {
                    field_set(&mut self.key_lock, n, field(value, n));
                }
            }
            KEYENABLE => {
                // `fsl_puf.c` leaves the fields of the other keys at 0.
                fields_check(value, &[0, OFF, ON])?;
                for n in (0..KEYS).filter(|&n| !self.is_key_locked(n)).collect::<Vec<_>>() {
                    field_set(&mut self.key_enable, n, field(value, n));
                }
            }
            KEYRESET => {
                fields_check(value, &[0, OFF, ON])?;
                let keys = &mut cx.shared_mut::<Shared>().keys;
                for (n, hold) in keys.iter_mut().enumerate() {
                    if field(value, n) == ON && !self.is_key_locked(n) {
                        hold.clear();
                    }
                }
                self.keys_changed(cx);
            }
            IDXBLK_L | IDXBLK_H | IDXBLK_L_DP | IDXBLK_H_DP => {
                let half = usize::from(matches!(offset, IDXBLK_H | IDXBLK_H_DP));
                let has_lock = matches!(offset, IDXBLK_L | IDXBLK_H);
                let fields = value & 0xFFFF;
                check(value, 0xFFFF | ((u32::from(has_lock) * 3) << LOCK_IDX_AT), &[])?;
                let lock = value >> LOCK_IDX_AT;
                // The first field of IDXBLK_L is reserved.
                let first = usize::from(offset == IDXBLK_L);
                let is_known = |bits| matches!(bits, OFF | ON);
                if !(first..8).all(|n| is_known(field(fields, n))) || has_lock && !is_known(lock) {
                    return refused("a reserved value of a field of IDXBLK");
                }
                if self.blocks[half] >> LOCK_IDX_AT == OFF {
                    return Ok(());
                }
                let register =
                    if has_lock { &mut self.blocks[half] } else { &mut self.duplicates[half] };
                *register = value;
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    /// Reset the controller, but not the key management, "on global system
    /// reset, not on this IP reset" (section 47.11.2).
    fn controller_reset(&mut self, cx: &BusCx) {
        self.power_off(cx);
        (self.key_index, self.key_size) = (0, 0);
        (self.has_bus_error, self.is_ready, self.interrupts_enabled) = (false, false, 0);
        self.request(cx.cycle);
    }
}

fn field(fields: u32, n: usize) -> u32 {
    fields >> (2 * n) & 3
}

fn field_set(fields: &mut u32, n: usize, value: u32) {
    *fields = *fields & !(3 << (2 * n)) | value << (2 * n);
}

/// Check that each key's field of `value` is one of `known`.
fn fields_check(value: u32, known: &[u32]) -> Result<(), Refused> {
    check(value, 0xFF, &[])?;
    match (0..KEYS).all(|n| known.contains(&field(value, n))) {
        true => Ok(()),
        false => refused("a reserved value of a field of KEYLOCK, KEYENABLE or KEYRESET"),
    }
}

/// SHIFT_STATUS for the hold registers `keys`. Section 47.11.6.25 has the
/// "number of words loaded", of which a field of 4 bits could have all. By
/// table 975 it is an "index counter", and `fsl_puf.c` fails unless it is one
/// less.
fn shift_status(keys: &[Vec<u32>; KEYS]) -> u32 {
    let counts = (0..).zip(keys).map(|(n, key)| (key.len().saturating_sub(1) as u32) << (4 * n));
    counts.sum()
}

impl Block for Puf {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.settle(cx);
        let is_on = self.state != State::Unpowered;
        let value = match offset {
            CTRL | VERSION => 0,
            KEYINDEX => self.key_index,
            KEYSIZE => self.key_size,
            STAT => self.status(),
            ALLOW => self.allowed(),
            CODEOUTPUT => self.word_read(CODEOUTAVAIL, cx),
            KEYOUTINDEX => self.key_index_read(),
            KEYOUTPUT => self.word_read(KEYOUTAVAIL, cx),
            // "Read from a write-only register."
            KEYINPUT | CODEINPUT => {
                self.has_bus_error = true;
                0
            }
            IFSTAT => u32::from(self.has_bus_error),
            INTEN => self.interrupts_enabled,
            INTSTAT => self.interrupts_pending(),
            PWRCTRL if is_on && cx.cycle >= self.ram_ready_at => RAMON | RAMSTAT,
            PWRCTRL => u32::from(is_on) * RAMON,
            CFG => self.cfg,
            KEYLOCK => self.key_lock,
            KEYENABLE => self.key_enable,
            IDXBLK_L => self.blocks[0],
            IDXBLK_H => self.blocks[1],
            IDXBLK_L_DP => self.duplicates[0],
            IDXBLK_H_DP => self.duplicates[1],
            SHIFT_STATUS => shift_status(&cx.shared::<Shared>().keys),
            KEYRESET | KEYMASK0..=KEYMASK3 => {
                return refused("a read of a register that is only written");
            }
            _ => return Err(Refused::NoModel),
        };
        Ok(value)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.settle(cx);
        match offset {
            CTRL => self.command(value, cx.cycle)?,
            KEYINDEX => {
                check(value, 0xF, &[])?;
                self.key_index = value;
            }
            KEYSIZE => {
                check(value, 0x3F, &[])?;
                self.key_size = value;
            }
            KEYINPUT => self.word_write(KEYINREQ, value, cx)?,
            CODEINPUT => self.word_write(CODEINREQ, value, cx)?,
            IFSTAT => {
                check(value, 1, &[])?;
                self.has_bus_error &= value == 0;
            }
            // "Write to a read-only register."
            STAT | ALLOW | CODEOUTPUT | KEYOUTINDEX | KEYOUTPUT | VERSION => {
                self.has_bus_error = true;
            }
            INTEN => {
                check(value, INTERRUPTS, &[])?;
                self.interrupts_enabled = value;
            }
            INTSTAT => {
                check(value, INTERRUPTS, &[])?;
                self.is_ready &= value & READY == 0;
            }
            PWRCTRL => {
                check(value, RAMON | RAMSTAT, &[])?;
                match value & RAMON {
                    0 => self.power_off(cx),
                    _ => self.power_on(cx),
                }
            }
            CFG => {
                check(value, BLOCKENROLL_SETKEY | BLOCKKEYOUTPUT, &[])?;
                self.cfg |= value;
            }
            KEYMASK0..=KEYMASK3 => {}
            SHIFT_STATUS => return refused("a write to a register that is only read"),
            _ => self.key_management_write(offset, value, cx)?,
        }
        self.request(cx.cycle);
        Ok(())
    }

    /// The boot ROM starts the PUF with an activation code.
    fn signal(&mut self, _: Signal, cx: &mut BusCx) -> Result<(), Refused> {
        let code = cx.shared_mut::<Shared>().activation_code.take().unwrap_or_default();
        let Some(secret) = Secret::of(&self.noise, &code) else {
            return refused("a key store whose activation code is not of this chip");
        };
        self.power_on(cx);
        (self.state, self.is_initializing, self.due) = (State::Started, false, None);
        (self.secret, self.has_succeeded) = (Some(secret), true);
        Ok(())
    }

    fn reset(&mut self, cause: Reset, cx: &mut BusCx) {
        self.controller_reset(cx);
        (self.cfg, self.key_enable) = (0, KEYENABLE_RESET);
        let is_power_on = is_power_on(cause);
        for n in 0..KEYS {
            if is_power_on || !self.is_key_locked(n) {
                field_set(&mut self.key_lock, n, ON);
            }
        }
        for half in 0..2 {
            if is_power_on || self.blocks[half] >> LOCK_IDX_AT != OFF {
                (self.blocks[half], self.duplicates[half]) = (OPEN | UNLOCKED, OPEN);
            }
        }
        if is_power_on {
            self.before = None;
        }
        cx.shared_mut::<Shared>().keys = Default::default();
    }

    fn sleep(&mut self, _: LowPower, _: &mut BusCx) -> Result<(), Refused> {
        if self.is_initializing || self.operation.is_some() {
            return Err(Refused::Unmodelled("a low-power mode while it works"));
        }
        Ok(())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        self.controller_reset(cx);
        Ok(())
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle) != 0) << self.irq
    }
}

/// Go on with the operations.
pub(crate) async fn run(cx: Cx<Bus<Puf>>) {
    loop {
        let due = cx.access(|bus, cx| {
            let gates = &cx.shared::<Shared>().gates;
            let is_clocked = bus.gate.is_none_or(|gate| gate.check(gates).is_ok());
            if bus.block.due.is_some() && !is_clocked {
                return Err("the PUF at work while its clock is off (AHBCLKCTRL2)");
            }
            bus.block.settle(cx);
            Ok(bus.block.due)
        });
        let due = match due {
            Ok(due) => due,
            Err(what) => return cx.fault(PeripheralFault::Unmodelled { what }),
        };
        match due {
            Some(due) => _ = first([cx.until(due), cx.written()]).await,
            None => cx.written().await,
        }
    }
}
