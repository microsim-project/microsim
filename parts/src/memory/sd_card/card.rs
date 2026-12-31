//! What the card does in both modes of its bus.

use std::collections::{BTreeMap, BTreeSet};

use microsim_core::pin::In;
use microsim_core::sim::{Signal, State, TaskCx, Time};
use microsim_core::{ComponentFault, Finding};
use microsim_proto::sd::crc7;
use registers::{COPY, FILE_FORMAT, PERM_WRITE_PROTECT, TMP_WRITE_PROTECT};

use super::{BLOCK, Timing, registers};

/// The bits of the card status that the model sets: table 4-42.
pub(super) mod status {
    pub const OUT_OF_RANGE: u32 = 1 << 31;
    pub const ADDRESS_ERROR: u32 = 1 << 30;
    pub const BLOCK_LEN_ERROR: u32 = 1 << 29;
    pub const ERASE_SEQ_ERROR: u32 = 1 << 28;
    pub const ERASE_PARAM: u32 = 1 << 27;
    pub const WP_VIOLATION: u32 = 1 << 26;
    pub const CARD_IS_LOCKED: u32 = 1 << 25;
    pub const LOCK_UNLOCK_FAILED: u32 = 1 << 24;
    pub const COM_CRC_ERROR: u32 = 1 << 23;
    pub const ILLEGAL_COMMAND: u32 = 1 << 22;
    pub const CSD_OVERWRITE: u32 = 1 << 16;
    pub const WP_ERASE_SKIP: u32 = 1 << 15;
    pub const ERASE_RESET: u32 = 1 << 13;
    pub const READY_FOR_DATA: u32 = 1 << 8;
    pub const APP_CMD: u32 = 1 << 5;
}
use status::*;

/// How long the power has to be on before the first command, and for how many
/// clocks: section 6.4.1.1.
const START: Time = Time::from_ms(1);
const START_CLOCKS: u64 = 74;

/// How long the card has to change its speed after CMD0, or after the status of
/// CMD6: section 4.3.10.1.
const SWITCH_CLOCKS: u64 = 8;

/// The bits of the data of CMD42: table 4-6.
const SET_PWD: u8 = 1 << 0;
const CLR_PWD: u8 = 1 << 1;
const LOCK: u8 = 1 << 2;
const ERASE: u8 = 1 << 3;
/// The longest password, in bytes.
const PASSWORD_MAX: usize = 16;

/// What the card keeps without power.
#[derive(Clone, Debug)]
pub(super) struct Stored {
    /// The blocks that were written. The others are zeros.
    pub blocks: BTreeMap<u32, Box<[u8; BLOCK]>>,
    /// How many there are.
    pub count: u32,
    /// The byte of the CSD that CMD27 writes.
    pub flags: u8,
    /// The groups of blocks that are protected: CMD28.
    pub protected: BTreeSet<u32>,
    /// PWD, which is empty if there is none.
    pub password: Vec<u8>,
    /// Until when a write or an erase goes on, which a loss of power cuts
    /// short.
    pub writing_until: Option<Time>,
}

impl Stored {
    pub fn read(&self, address: u32) -> [u8; BLOCK] {
        self.blocks.get(&address).map_or([0; BLOCK], |block| **block)
    }

    fn is_protected(&self, address: u32) -> bool {
        self.flags & (PERM_WRITE_PROTECT | TMP_WRITE_PROTECT) != 0
            || self.protected.contains(&(address / registers::group_size(self.count)))
    }
}

/// The addresses that an erase has so far: section 4.3.5.1.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Erase {
    None,
    /// CMD32 gave the first.
    From(u32),
    /// CMD33 gave the last.
    Range(u32, u32),
}

/// Whether ACMD41 has started the initialisation.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Initialisation {
    None,
    /// It is over at a time.
    Until(Time),
    /// The host does not know cards of high capacity, so it never ends.
    Never,
}

/// Data that a command reads.
#[derive(Clone, Debug)]
struct Read {
    source: Source,
    /// When the card has the next block.
    at: Time,
}

#[derive(Clone, Debug)]
enum Source {
    /// A register, sent once.
    Register(Vec<u8>),
    /// The status that CMD6 answers with, and the high-speed mode after it.
    Switch(Vec<u8>, Option<bool>),
    /// The memory from a byte on.
    Memory { address: u64, is_multiple: bool },
    /// Nothing more, until CMD12.
    Ended,
}

/// Where data goes that a command writes.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Target {
    /// The memory from a block on.
    Memory(u32),
    /// The CSD: CMD27.
    Csd,
    /// The lock: CMD42.
    Lock,
}

/// Data that a command writes.
#[derive(Clone, Copy, Debug)]
pub(super) struct Write {
    target: Target,
    pub is_multiple: bool,
    /// A block was not taken, and those after it are not either.
    pub has_failed: bool,
}

/// Why a block was not written.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Refusal {
    WrongCrc,
    OutOfRange,
    Protected,
}

/// The card behind its bus.
pub(super) struct Card {
    pub cx: TaskCx,
    pub timing: Timing,
    stored: State<Stored>,
    /// Raised when a write or an erase starts.
    writes: Signal,
    count: u32,
    /// The block length of CMD16.
    length: usize,
    is_locked: bool,
    /// When the force erase is over that unlocks the card.
    unlocks_at: Option<Time>,
    /// The errors found while a command was executed, after its response.
    found: u32,
    cid: [u8; 16],
    pub is_high_speed: bool,
    /// The high-speed mode that CMD6 has chosen, and from which clock on.
    switching: Option<(bool, u64)>,
    /// The host has sent CMD8, so it may know high capacity.
    has_condition: bool,
    initialisation: Initialisation,
    erase: Erase,
    read: Option<Read>,
    pub write: Option<Write>,
    /// How many blocks the last write command has written: ACMD22.
    written: u32,
    busy_until: Time,
    /// When the power came on, and the clocks since then.
    powered_at: Time,
    clocks: u64,
    /// The clock from which on the card has its speed.
    settled_at: u64,
    has_command: bool,
}

impl Card {
    pub fn new(
        cx: TaskCx,
        timing: Timing,
        stored: State<Stored>,
        writes: Signal,
        serial_number: u32,
    ) -> Card {
        let (count, is_locked) = stored.get(|stored| (stored.count, !stored.password.is_empty()));
        Card {
            cx,
            timing,
            stored,
            writes,
            count,
            length: BLOCK,
            is_locked,
            unlocks_at: None,
            found: 0,
            cid: registers::cid(serial_number),
            is_high_speed: false,
            switching: None,
            has_condition: false,
            initialisation: Initialisation::None,
            erase: Erase::None,
            read: None,
            write: None,
            written: 0,
            busy_until: Time::ZERO,
            powered_at: cx.now(),
            clocks: 0,
            settled_at: 0,
            has_command: false,
        }
    }

    pub fn undefined(&self, what: &'static str) {
        self.cx.fault(ComponentFault::Undefined { what });
    }

    /// CLK rises.
    pub fn clock_count(&mut self) {
        self.clocks += 1;
        if let Some((is_high_speed, _)) = self.switching.take_if(|(_, at)| *at == self.clocks) {
            self.is_high_speed = is_high_speed;
        }
    }

    /// Whether the card may still change its speed.
    pub fn is_settling(&self) -> bool {
        self.clocks < self.settled_at
    }

    /// A command starts on `cmd` at this clock. The first may not come too
    /// soon.
    pub fn command_check(&mut self, cmd: In) {
        if std::mem::replace(&mut self.has_command, true) {
            return;
        }
        let now = self.cx.now();
        if now - self.powered_at < START {
            let rule = "1 ms before the first command";
            self.cx.report(Finding::protocol(cmd.net(), now, rule));
        }
        // The clock of the start bit is the first of the command.
        if self.clocks <= START_CLOCKS {
            let rule = "74 clocks before the first command";
            self.cx.report(Finding::protocol(cmd.net(), now, rule));
        }
    }

    /// Whether a loss of power cut a write short.
    pub fn is_damaged(&self) -> bool {
        self.stored.get(|stored| stored.writing_until.is_some())
    }

    /// CMD0: the card is as after its power came on, but for what it holds.
    ///
    /// Section 7.2.4: it "will terminate any pending or active programming
    /// operation. This may destroy the data formats on the card."
    pub fn reset(&mut self) {
        if self.is_busy() {
            self.undefined("what a card holds that is reset while it writes or erases");
        }
        self.is_high_speed = false;
        self.switching = None;
        self.settled_at = self.clocks + SWITCH_CLOCKS;
        self.has_condition = false;
        self.initialisation = Initialisation::None;
        self.erase = Erase::None;
        self.read = None;
        self.write = None;
        self.written = 0;
        self.length = BLOCK;
        self.is_locked = self.stored.get(|stored| !stored.password.is_empty());
        self.found = 0;
    }

    pub fn is_busy(&self) -> bool {
        self.cx.now() < self.busy_until
    }

    /// A command other than CMD0 is executed next. Returns ERASE_RESET if it
    /// does not belong to the sequence of an erase that has started.
    pub fn sequence_check(&mut self, index: u8, is_app: bool) -> u32 {
        // "If an out of sequence command (except SEND_STATUS) is received".
        let is_part = matches!(index, 13 | 32 | 33 | 38) && !is_app;
        if is_part || self.erase == Erase::None {
            return 0;
        }
        self.erase = Erase::None;
        ERASE_RESET
    }

    /// CMD8 with `argument`: what the card answers with, unless it cannot
    /// work with the voltage.
    ///
    /// The bits above the voltage ask for what an SD Express card has, and the
    /// answer has them 0.
    pub fn condition_check(&mut self, argument: u32) -> Option<u32> {
        let is_supported = argument >> 8 & 0xF == 0b0001;
        self.has_condition |= is_supported;
        is_supported.then_some(argument & 0xFFF)
    }

    /// Whether the card is of high capacity, with the addresses of blocks
    /// rather than bytes.
    pub fn is_high_capacity(&self) -> bool {
        registers::is_high_capacity(self.count)
    }

    /// CARD_IS_LOCKED.
    ///
    /// "The card shall keep its locked state during the erase execution"
    /// (section 4.3.7.3.3).
    pub fn is_locked(&mut self) -> bool {
        if self.unlocks_at.take_if(|at| *at <= self.cx.now()).is_some() {
            self.is_locked = false;
        }
        self.is_locked
    }

    /// The errors found since the last response that told them.
    pub fn found_take(&mut self) -> u32 {
        std::mem::take(&mut self.found)
    }

    /// ACMD41 of a host that knows cards of `high_capacity`, or not: whether
    /// the card is ready.
    ///
    /// Only the first counts for the capacity.
    pub fn initialise(&mut self, high_capacity: bool) -> bool {
        let now = self.cx.now();
        if self.initialisation == Initialisation::None {
            // "HCS is ignored by cards, which didn't respond to CMD8."
            // "Standard Capacity SD Memory Card ignores HCS."
            let is_known = high_capacity && self.has_condition || !self.is_high_capacity();
            self.initialisation = if is_known {
                Initialisation::Until(now + self.timing.initialisation)
            } else {
                Initialisation::Never
            };
        }
        matches!(self.initialisation, Initialisation::Until(ready) if ready <= now)
    }

    /// The SD Status with `lines` of data.
    pub fn sd_status(&self, lines: usize) -> [u8; 64] {
        registers::sd_status(self.count, lines)
    }

    pub fn is_initialising(&self) -> bool {
        self.initialisation != Initialisation::None
    }

    pub fn cid(&self) -> [u8; 16] {
        self.cid
    }

    pub fn csd(&self) -> [u8; 16] {
        registers::csd(self.count, self.is_high_speed, self.stored.get(|stored| stored.flags))
    }

    /// CMD16: the errors of a block length. That of 0, which nothing rules out
    /// by name, is one as well.
    pub fn length_set(&mut self, length: u32) -> u32 {
        if !(1..=BLOCK as u32).contains(&length) {
            return BLOCK_LEN_ERROR;
        }
        self.length = length as usize;
        0
    }

    /// The length of the blocks that a command reads. It "is fixed to 512 bytes
    /// regardless CMD16" on a card of high capacity (section 4.3.14).
    fn read_length(&self) -> usize {
        if self.is_high_capacity() { BLOCK } else { self.length }
    }

    /// The first byte that the `address` in a command means.
    fn byte_address(&self, address: u32) -> u64 {
        u64::from(address) * if self.is_high_capacity() { BLOCK as u64 } else { 1 }
    }

    /// The block that the `address` in a command is in, or the error.
    fn block_address(&self, address: u32) -> Result<u32, u32> {
        let block = (self.byte_address(address) / BLOCK as u64) as u32;
        if block < self.count { Ok(block) } else { Err(OUT_OF_RANGE) }
    }

    /// Whether a block of `length` bytes from `address` on is there, and within
    /// 512 bytes: the errors.
    fn bytes_check(&self, address: u64, length: usize) -> u32 {
        let block = BLOCK as u64;
        if address >= u64::from(self.count) * block {
            OUT_OF_RANGE
        } else if address % block + length as u64 > block {
            ADDRESS_ERROR
        } else {
            0
        }
    }

    /// Read a register, which the card has after `latency`.
    pub fn register_read(&mut self, register: &[u8], latency: Time) {
        let source = Source::Register(register.to_vec());
        self.read = Some(Read { source, at: self.cx.now() + latency });
    }

    /// CMD6 with `argument`.
    pub fn switch(&mut self, argument: u32) {
        let (high_speed, status) = registers::switch(argument, self.is_high_speed);
        let source = Source::Switch(status.to_vec(), high_speed);
        self.read = Some(Read { source, at: self.cx.now() + self.timing.access });
    }

    /// ACMD22.
    pub fn written_read(&mut self) {
        self.register_read(&self.written.to_be_bytes(), self.timing.access);
    }

    /// CMD17 or CMD18: the errors.
    pub fn read_start(&mut self, address: u32, is_multiple: bool) -> u32 {
        let address = self.byte_address(address);
        let errors = self.bytes_check(address, self.read_length());
        if errors == 0 {
            let source = Source::Memory { address, is_multiple };
            self.read = Some(Read { source, at: self.cx.now() + self.timing.access });
        }
        errors
    }

    pub fn is_reading(&self) -> bool {
        self.read.is_some()
    }

    /// The block to send now, if there is one, or `Err` with the errors where
    /// the memory ends or a block is not within 512 bytes.
    ///
    /// The block after it comes after [`Card::block_sent`].
    pub fn read_poll(&mut self) -> Option<Result<Vec<u8>, u32>> {
        let read = self.read.as_ref().filter(|read| read.at <= self.cx.now())?;
        match &read.source {
            Source::Register(data) | Source::Switch(data, _) => Some(Ok(data.clone())),
            &Source::Memory { address, .. } => {
                let length = self.read_length();
                let errors = self.bytes_check(address, length);
                if errors != 0 {
                    let at = read.at;
                    self.read = Some(Read { source: Source::Ended, at });
                    return Some(Err(errors));
                }
                let block = (address / BLOCK as u64) as u32;
                let first = (address % BLOCK as u64) as usize;
                let block = self.stored.get(|stored| stored.read(block));
                Some(Ok(block[first..first + length].to_vec()))
            }
            Source::Ended => None,
        }
    }

    /// The last bit of a block is out. Returns whether the read is over.
    pub fn block_sent(&mut self) -> bool {
        let next = self.cx.now() + self.timing.access;
        let length = self.read_length() as u64;
        match self.read.as_mut() {
            Some(Read { source: Source::Memory { address, is_multiple: true }, at }) => {
                *address += length;
                *at = next;
                false
            }
            Some(Read { source: Source::Switch(_, high_speed), .. }) => {
                if let Some(high_speed) = high_speed {
                    let at = self.clocks + SWITCH_CLOCKS;
                    self.switching = Some((*high_speed, at));
                    // The host may change the clock from there on.
                    self.settled_at = at + 1;
                }
                self.read = None;
                true
            }
            _ => {
                self.read = None;
                true
            }
        }
    }

    /// CMD12, or in SD mode CMD7 of another card, ends a read.
    pub fn read_stop(&mut self) {
        if let Some(Read { source: Source::Switch(..), .. }) = self.read {
            // Section 4.3.10.5 is blank.
            self.undefined("the function of a card after a CMD6 whose data is cut short");
        }
        self.read = None;
    }

    /// CMD24 or CMD25: the errors.
    pub fn write_start(&mut self, address: u32, is_multiple: bool) -> u32 {
        if self.read_length() != BLOCK {
            return BLOCK_LEN_ERROR;
        }
        let errors = self.bytes_check(self.byte_address(address), BLOCK);
        if errors == 0 {
            let block = (self.byte_address(address) / BLOCK as u64) as u32;
            self.write_expect(Target::Memory(block), is_multiple);
            self.written = 0;
        }
        errors
    }

    /// CMD27.
    pub fn csd_write_start(&mut self) {
        self.write_expect(Target::Csd, false);
    }

    /// CMD42.
    pub fn lock_start(&mut self) {
        self.write_expect(Target::Lock, false);
    }

    fn write_expect(&mut self, target: Target, is_multiple: bool) {
        self.write = Some(Write { target, is_multiple, has_failed: false });
    }

    /// How many bytes the block has that a write waits for.
    pub fn write_length(&self) -> usize {
        match self.write.map(|write| write.target) {
            // It "does not require a previous block length setting" (section
            // 4.3.4).
            Some(Target::Csd) => 16,
            Some(Target::Lock) => self.length,
            _ => BLOCK,
        }
    }

    /// Take `block` for the write, which ends a write of a single block.
    /// Without a block, as the CRC was wrong, beyond the memory or where that
    /// is protected, the write fails.
    pub fn block_write(&mut self, block: Option<&[u8]>) -> Result<(), Refusal> {
        let mut write = self.write.take().expect("a block comes within a write");
        let result = match (block, write.target) {
            (None, _) => Err(Refusal::WrongCrc),
            (Some(block), Target::Memory(address)) => {
                write.target = Target::Memory(address.saturating_add(1));
                self.memory_write(address, block)
            }
            (Some(block), Target::Csd) => {
                self.csd_write(block);
                Ok(())
            }
            (Some(block), Target::Lock) => {
                if self.lock(block).is_none() {
                    self.found |= LOCK_UNLOCK_FAILED;
                }
                Ok(())
            }
        };
        write.has_failed = result.is_err();
        self.write = write.is_multiple.then_some(write);
        result
    }

    fn memory_write(&mut self, address: u32, block: &[u8]) -> Result<(), Refusal> {
        if address >= self.count {
            self.found |= OUT_OF_RANGE;
            return Err(Refusal::OutOfRange);
        }
        if self.stored.get(|stored| stored.is_protected(address)) {
            self.found |= WP_VIOLATION;
            return Err(Refusal::Protected);
        }
        let mut bytes = [0; BLOCK];
        bytes.copy_from_slice(block);
        self.stored.with(|stored| stored.blocks.insert(address, Box::new(bytes)));
        self.write_begin(self.timing.program);
        self.written += 1;
        Ok(())
    }

    /// The data of CMD27. If what cannot be changed "match fails, then the card
    /// will report an error and not change any register contents" (section
    /// 4.3.4).
    fn csd_write(&mut self, block: &[u8]) {
        let csd = self.csd();
        let bits = block[..15].iter().fold(0, |bits, &byte| bits << 8 | u128::from(byte));
        if block[15] != crc7(bits, 120) << 1 | 1 {
            self.undefined("a CMD27 whose CSD has a wrong CRC7");
        }
        let (old, new) = (csd[14], block[14]);
        let format = if self.is_high_capacity() { 0 } else { FILE_FORMAT };
        let once = COPY | PERM_WRITE_PROTECT | format;
        let is_fixed = (old ^ new) & !(once | TMP_WRITE_PROTECT) != 0;
        if block[..14] != csd[..14] || is_fixed || old & !new & once != 0 {
            self.found |= CSD_OVERWRITE;
            return;
        }
        self.stored.with(|stored| stored.flags = new);
        self.write_begin(self.timing.program);
    }

    /// The data of CMD42, as table 4-7 has it for a card without Card Ownership
    /// Protection: nothing if it fails. Bits 7 to 4 "shall be don't care".
    fn lock(&mut self, data: &[u8]) -> Option<()> {
        let mode = data[0] & 0xF;
        if mode == ERASE {
            return self.force_erase();
        }
        let is_set = mode & !LOCK == SET_PWD;
        if !is_set && !matches!(mode, 0 | CLR_PWD | LOCK) {
            return None;
        }
        let length = usize::from(*data.get(1).unwrap_or(&0));
        let Some(given) = data.get(2..2 + length) else {
            // "Otherwise, the result of CMD42 is undefined and the card may be
            // in the unexpected locked state" (section 4.3.7.2).
            self.undefined("a CMD42 whose block is shorter than its data");
            return None;
        };
        let password = self.stored.get(|stored| stored.password.clone());
        let is_locked = self.is_locked();
        let (next, locks) = if is_set {
            // Without a password, this is the empty one.
            (given.strip_prefix(&password[..])?, mode & LOCK != 0)
        } else {
            if password.is_empty() || given != password {
                return None;
            }
            match mode {
                CLR_PWD => (&[][..], false),
                // An attempt to lock a locked card or to unlock an unlocked one
                // fails.
                _ if (mode == LOCK) == is_locked => return None,
                _ => (&password[..], mode == LOCK),
            }
        };
        if is_set && !(1..=PASSWORD_MAX).contains(&next.len()) {
            return None;
        }
        let next = next.to_vec();
        self.stored.with(|stored| stored.password = next);
        self.is_locked = locks;
        self.write_begin(self.timing.program);
        Some(())
    }

    /// Erase all that a locked card holds, and its password: section 4.3.7.3.
    fn force_erase(&mut self) -> Option<()> {
        let is_permanent = self.stored.get(|stored| stored.flags & PERM_WRITE_PROTECT != 0);
        if !self.is_locked() || is_permanent {
            return None;
        }
        self.stored.with(|stored| {
            stored.blocks.clear();
            stored.password.clear();
            stored.protected.clear();
            stored.flags &= !TMP_WRITE_PROTECT;
        });
        self.write_begin(self.timing.erase);
        self.unlocks_at = Some(self.busy_until);
        Some(())
    }

    /// CMD28, which `protects` the group of blocks that `address` is in, or
    /// CMD29, which does not: the errors.
    pub fn group_protect(&mut self, address: u32, protects: bool) -> u32 {
        let block = match self.block_address(address) {
            Ok(block) => block,
            Err(errors) => return errors,
        };
        let group = block / registers::group_size(self.count);
        self.stored.with(|stored| {
            if protects {
                stored.protected.insert(group);
            } else {
                stored.protected.remove(&group);
            }
        });
        self.write_begin(self.timing.program);
        0
    }

    /// CMD30: the errors. "The last (least significant) bit of the protection
    /// bits corresponds to the first addressed group", and those beyond the
    /// memory are 0 (table 4-26).
    pub fn protection_read(&mut self, address: u32) -> u32 {
        let block = match self.block_address(address) {
            Ok(block) => block,
            Err(errors) => return errors,
        };
        let first = block / registers::group_size(self.count);
        let bits = self.stored.get(|stored| {
            (0..32).fold(0u32, |bits, n| {
                bits | u32::from(stored.protected.contains(&(first + n))) << n
            })
        });
        self.register_read(&bits.to_be_bytes(), self.timing.access);
        0
    }

    /// CMD12, or the token Stop Tran, ends a write. The card is busy once more
    /// (figure 7-7).
    pub fn write_stop(&mut self) {
        self.write = None;
        self.write_begin(self.timing.program);
    }

    /// CMD32: the errors.
    pub fn erase_from(&mut self, address: u32) -> u32 {
        let errors = match self.erase {
            Erase::None => match self.block_address(address) {
                Ok(first) => {
                    self.erase = Erase::From(first);
                    return 0;
                }
                Err(errors) => errors,
            },
            _ => ERASE_SEQ_ERROR,
        };
        self.erase = Erase::None;
        errors
    }

    /// CMD33: the errors.
    pub fn erase_to(&mut self, address: u32) -> u32 {
        let (next, errors) = match self.erase {
            Erase::From(first) => match self.block_address(address) {
                Ok(last) => (Erase::Range(first, last), 0),
                Err(errors) => (Erase::None, errors),
            },
            _ => (Erase::None, ERASE_SEQ_ERROR),
        };
        self.erase = next;
        errors
    }

    /// CMD38: the errors.
    ///
    /// The card supports neither discard nor FULE, so that every argument
    /// erases.
    pub fn erase(&mut self) -> u32 {
        let erase = std::mem::replace(&mut self.erase, Erase::None);
        let Erase::Range(first, last) = erase else {
            return ERASE_SEQ_ERROR;
        };
        if last < first {
            return ERASE_PARAM;
        }
        let size = registers::group_size(self.count);
        let has_skipped = self.stored.with(|stored| {
            let is_protected = |address: u32| stored.is_protected(address);
            // The first block of each group that the range is in.
            let mut groups = (first / size..=last / size).map(|group| group * size);
            let has_skipped = groups.any(is_protected);
            let kept = stored.blocks.keys().copied();
            let kept: BTreeSet<u32> = kept
                .filter(|&address| !(first..=last).contains(&address) || is_protected(address))
                .collect();
            stored.blocks.retain(|address, _| kept.contains(address));
            has_skipped
        });
        if has_skipped {
            self.found |= WP_ERASE_SKIP;
        }
        self.write_begin(self.timing.erase);
        0
    }

    /// The card is busy for `duration`, and what it holds is at stake.
    fn write_begin(&mut self, duration: Time) {
        let until = self.cx.now() + duration;
        self.busy_until = until;
        self.stored.with(|stored| stored.writing_until = Some(until));
        self.writes.raise();
    }
}

/// Whether the specification defines the application-specific command `index`.
/// "When an ACMD is not defined, the card treats it as regular command"
/// (section 4.3.9.1).
pub(super) fn is_app_command(index: u8) -> bool {
    matches!(index, 6 | 13 | 22 | 23 | 41 | 42 | 51) || app_refusal(index).is_some()
}

/// Whether a locked card takes the command `index`: those of class 0, CMD16,
/// CMD42, CMD55, ACMD41 and ACMD42 (table 4.3.7-5).
pub(super) fn is_for_locked(index: u8, is_app: bool) -> bool {
    if is_app {
        return matches!(index, 41 | 42);
    }
    matches!(index, 0..=4 | 7..=10 | 12 | 13 | 15 | 16 | 42 | 55 | 58 | 59)
}

/// What to stop the run with for a command of the memory card that has no
/// model.
pub(super) fn refusal(index: u8, is_app: bool) -> Option<&'static str> {
    if is_app {
        return app_refusal(index);
    }
    match index {
        56 => Some("CMD56 of an SD card, the general command, whose data its maker defines"),
        _ => None,
    }
}

/// The application-specific commands of other specifications: table 4-31.
fn app_refusal(index: u8) -> Option<&'static str> {
    match index {
        14..=16 | 28 => Some("ACMD14 to ACMD16 and ACMD28 of an SD card, its data protection"),
        18 | 25..=27 | 30..=35 | 38 | 43..=49 | 52..=54 | 56..=59 => {
            Some("the security commands of an SD card, ACMD18 to ACMD59")
        }
        _ => None,
    }
}
