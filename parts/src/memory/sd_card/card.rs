//! What the card does in both modes of its bus.

use std::collections::BTreeMap;

use microsim_core::pin::In;
use microsim_core::sim::{Signal, State, TaskCx, Time};
use microsim_core::{ComponentFault, Finding};

use super::{BLOCK, Timing, registers};

/// The bits of the card status that the model sets: table 4-42.
pub(super) mod status {
    pub const OUT_OF_RANGE: u32 = 1 << 31;
    pub const BLOCK_LEN_ERROR: u32 = 1 << 29;
    pub const ERASE_SEQ_ERROR: u32 = 1 << 28;
    pub const ERASE_PARAM: u32 = 1 << 27;
    pub const COM_CRC_ERROR: u32 = 1 << 23;
    pub const ILLEGAL_COMMAND: u32 = 1 << 22;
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

/// What the card keeps without power.
#[derive(Clone, Debug)]
pub(super) struct Stored {
    /// The blocks that were written. The others are zeros.
    pub blocks: BTreeMap<u32, Box<[u8; BLOCK]>>,
    /// How many there are.
    pub count: u32,
    /// Until when a write or an erase goes on, which a loss of power cuts
    /// short.
    pub writing_until: Option<Time>,
}

impl Stored {
    pub fn read(&self, address: u32) -> [u8; BLOCK] {
        self.blocks.get(&address).map_or([0; BLOCK], |block| **block)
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
    /// The memory from a block on.
    Memory { address: u32, is_multiple: bool },
    /// Nothing more, until CMD12.
    Ended,
}

/// Data that a command writes to the memory.
#[derive(Clone, Copy, Debug)]
pub(super) struct Write {
    pub address: u32,
    pub is_multiple: bool,
    /// A block was not taken, and those after it are not either.
    pub has_failed: bool,
}

/// The card behind its bus.
pub(super) struct Card {
    pub cx: TaskCx,
    pub timing: Timing,
    stored: State<Stored>,
    /// Raised when a write or an erase starts.
    writes: Signal,
    count: u32,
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
        let count = stored.get(|stored| stored.count);
        Card {
            cx,
            timing,
            stored,
            writes,
            count,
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

    /// ACMD41 of a host that knows cards of `high_capacity`, or not: whether
    /// the card is ready.
    ///
    /// Only the first counts for the capacity.
    pub fn initialise(&mut self, high_capacity: bool) -> bool {
        let now = self.cx.now();
        if self.initialisation == Initialisation::None {
            // "HCS is ignored by cards, which didn't respond to CMD8."
            self.initialisation = if high_capacity && self.has_condition {
                Initialisation::Until(now + self.timing.initialisation)
            } else {
                Initialisation::Never
            };
        }
        matches!(self.initialisation, Initialisation::Until(ready) if ready <= now)
    }

    pub fn is_initialising(&self) -> bool {
        self.initialisation != Initialisation::None
    }

    pub fn cid(&self) -> [u8; 16] {
        self.cid
    }

    pub fn csd(&self) -> [u8; 16] {
        registers::csd(self.count, self.is_high_speed)
    }

    /// CMD16: the errors of a block length. It has no effect on the transfers
    /// of a card of high capacity.
    pub fn length_check(&self, length: u32) -> u32 {
        if length > BLOCK as u32 { BLOCK_LEN_ERROR } else { 0 }
    }

    fn address_check(&self, address: u32) -> u32 {
        if address < self.count { 0 } else { OUT_OF_RANGE }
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
        let errors = self.address_check(address);
        if errors == 0 {
            let source = Source::Memory { address, is_multiple };
            self.read = Some(Read { source, at: self.cx.now() + self.timing.access });
        }
        errors
    }

    pub fn is_reading(&self) -> bool {
        self.read.is_some()
    }

    /// The block to send now, if there is one, or `Err` where the memory ends.
    ///
    /// The block after it comes after [`Card::block_sent`].
    pub fn read_poll(&mut self) -> Option<Result<Vec<u8>, ()>> {
        let read = self.read.as_mut().filter(|read| read.at <= self.cx.now())?;
        match &read.source {
            Source::Register(data) | Source::Switch(data, _) => Some(Ok(data.clone())),
            &Source::Memory { address, .. } if address < self.count => {
                Some(Ok(self.stored.get(|stored| stored.read(address)).to_vec()))
            }
            Source::Memory { .. } => {
                read.source = Source::Ended;
                Some(Err(()))
            }
            Source::Ended => None,
        }
    }

    /// The last bit of a block is out. Returns whether the read is over.
    pub fn block_sent(&mut self) -> bool {
        let next = self.cx.now() + self.timing.access;
        match self.read.as_mut() {
            Some(Read { source: Source::Memory { address, is_multiple: true }, at }) => {
                *address += 1;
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
        let errors = self.address_check(address);
        if errors == 0 {
            self.write = Some(Write { address, is_multiple, has_failed: false });
            self.written = 0;
        }
        errors
    }

    /// Write `block` at the address the write has come to, which ends the write
    /// of a single block. Without a block, as the CRC was wrong, or beyond the
    /// memory, the write fails: the errors for the card status.
    pub fn block_write(&mut self, block: Option<&[u8; BLOCK]>) -> Result<(), u32> {
        let mut write = self.write.take().expect("a block comes within a write");
        let errors = self.address_check(write.address);
        let result = match block {
            Some(block) if errors == 0 => {
                self.stored.with(|stored| stored.blocks.insert(write.address, Box::new(*block)));
                self.write_begin(self.timing.program);
                write.address += 1;
                self.written += 1;
                Ok(())
            }
            _ => {
                write.has_failed = true;
                Err(errors)
            }
        };
        self.write = write.is_multiple.then_some(write);
        result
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
            Erase::None => self.address_check(address),
            _ => ERASE_SEQ_ERROR,
        };
        self.erase = if errors == 0 { Erase::From(address) } else { Erase::None };
        errors
    }

    /// CMD33: the errors.
    pub fn erase_to(&mut self, address: u32) -> u32 {
        let (next, errors) = match self.erase {
            Erase::From(first) => match self.address_check(address) {
                0 => (Erase::Range(first, address), 0),
                errors => (Erase::None, errors),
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
        self.stored.with(|stored| {
            stored.blocks.retain(|address, _| !(first..=last).contains(address));
        });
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

/// What to stop the run with for a command of the memory card that has no
/// model.
pub(super) fn refusal(index: u8, is_app: bool) -> Option<&'static str> {
    if is_app {
        return app_refusal(index);
    }
    match index {
        27 => Some("CMD27 of an SD card, a write of the CSD"),
        42 => Some("CMD42 of an SD card, its lock"),
        56 => Some("CMD56 of an SD card, the general command"),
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
