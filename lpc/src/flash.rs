//! The flash controller: UM11126 rev 2.8 chapter 5.
//!
//! An async peripheral: the registers take a command, and [`run`] performs it.
//! The commands are those of table 171.
//!
//! # Commands
//!
//! While one runs, reads of the flash wait for its end, and so do accesses to
//! CMD, STARTA, STOPA and DATAW0 to DATAW3. By section 5.7.9 "Other registers
//! remain accessible", which NXP's polling of INT_STATUS needs, where section
//! 5.6.1 has all but EVENT stall. A test's access cannot wait, and is a fault.
//!
//! An erase takes the 2 ms of the data sheet, however many pages it has, and a
//! program 1.09 ms (LPC55S6x rev 2.5 table 26). The manual has no times for the
//! others. Here they take the least they can: a clock, and for each word that
//! the controller reads one more and the wait states that CMD_SET_READ_MODE
//! gave it.
//!
//! The address of a failing page is that of its first word. A command leaves
//! the DATAWx that have no result undefined, and reading one before it is
//! written is a fault. The exception is CMD_SET_READ_MODE, after which NXP's
//! SDK writes back what it reads.
//!
//! The reset by EVENT takes no time here, and sets DONE as that of the chip
//! does. Table 166 has DONE as 0 after reset, but firmware that runs on the
//! chip waits for it after this one: the HAL of the Solo 2, `lpc55-hal`.
//!
//! # Erased pages
//!
//! An erased page has an uncorrectable ECC error in each of its words. A bus
//! master that reads one gets a bus error, and the ECC log an entry for each
//! access. The core has a hard fault (section 5.3), which stops the run here.
//! The flash is erased but for the pages that firmware is loaded into. What the
//! firmware leaves of those is ones.
//!
//! The controller's own read of an erased word gives 0 and the ECC error.
//!
//! # Encrypted pages
//!
//! [`crate::prince`] says what PRINCE does with an address. What is written to
//! a DATAWx is encrypted, if at all, for the address in STARTA at that time,
//! and a page remembers the key and the IV. While PRINCE would decrypt it
//! otherwise, or a page that is not encrypted, the page is hidden, and a read
//! of it comes here and is a fault.
//!
//! # What has no model, and faults
//!
//! - CMD_INIT and CMD_POWERDOWN, and the reset by EVENT during a command
//! - CMD_CHECKSUM, as the manual does not have its algorithm
//! - commands on NXP's part of the protected flash region and on the pages from
//!   0x9D800 to 0x9DDFF
//! - an erase or a program of a page of the protected flash region that a
//!   digest seals: see [`crate::pfr`]
//!
//! - CMD_READ_SINGLE_WORD of a page that PRINCE has encrypted or decrypts, as
//!   its bytes in the flash are not known
//!
//! FMCCR's prefetch can read into an erased page and set ECC_ERR on the chip,
//! which it does not here.
//!
//! # What is a fault
//!
//! What the manual does not define: a program of a page that is not erased, or
//! before all 32 words of the page register are written, a reserved bit or
//! command, a command with the prefetch on, one that needs a system clock of at
//! most 100 MHz with a faster one, and a change of the system clock during one.
//! The contents of a page are undefined after an erase or a program that a
//! reset or an abort cut short, until the page is erased. CMD_MARGIN_CHECK
//! fails for it.
//!
//! With PRINCE it is also a page or a word that is encrypted in part, STARTA at
//! another page or word than the one that the DATAWx were encrypted for, and a
//! DATAWx that is encrypted, but read or the parameter of a command.
//!
//! FMCCR of SYSCON has the wait states of the reads through the bus, in
//! [`crate::clocks`].
// TODO: measure on hardware:
// - whether the boot ROM clears the DONE that the initialization sets
// - how long the commands other than erase and program take
// - which address BLANK_CHECK and MARGIN_CHECK give of a failing page
// - what the page register holds after a program and after a reset, and what a
//   program does with words that were not written
// - whether STOPA is in the range of an erase, as table 171 says and the
//   example of section 5.7.10 contradicts
// - how many ECC events a read of an erased word through the bus logs

use std::collections::{BTreeMap, BTreeSet};

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Signal, Size};
use microsim_core::sim::{Time, first};

use crate::bus::{Block, Bus, Modelled, Refused, Requests};
use crate::clocks::RESERVED;
use crate::power::LowPower;
use crate::prince::{Cipher, Coding};
use crate::{SECURE, Shared, pfr, security};

pub(crate) const CMD: u32 = 0x00;
pub(crate) const EVENT: u32 = 0x04;
pub(crate) const STARTA: u32 = 0x10;
pub(crate) const STOPA: u32 = 0x14;
pub(crate) const DATAW0: u32 = 0x80;
const DATAW3: u32 = 0x8C;
const INT_CLR_ENABLE: u32 = 0xFD8;
const INT_SET_ENABLE: u32 = 0xFDC;
pub(crate) const INT_STATUS: u32 = 0xFE0;
const INT_ENABLE: u32 = 0xFE4;
pub(crate) const INT_CLR_STATUS: u32 = 0xFE8;
const INT_SET_STATUS: u32 = 0xFEC;
const MODULE_ID: u32 = 0xFFC;

/// The flash has pages of 512 bytes with 32 words of 16 (section 5.3).
pub(crate) const PAGE: u32 = 512;
const WORDS: u32 = 32;
/// The words that the controller reads of a page to check it, with the DMACC
/// word.
const CHECKED: u64 = 33;

/// Data sheet table 26, ter: "1 page or multiple pages".
const ERASE_TIME: Time = Time::from_ms(2);
/// Data sheet table 26, tprog.
const PROGRAM_TIME: Time = Time::from_us(1090);
/// Data sheet table 26, note 1.
const MAX_HZ: u64 = 100_000_000;

/// RST, WAKEUP and ABORT of EVENT (table 163).
pub(crate) const RST: u32 = 1;
const EVENTS: u32 = 0x7;
const ABORT: u32 = 1 << 2;

/// STARTA and STOPA (tables 160 and 161).
const ADDRESS: u32 = 0x3_FFFF;

/// The wait states of CMD_SET_READ_MODE (table 172).
const WAIT_STATES: u32 = 0xF;

/// The mode of CMD_READ_SINGLE_WORD (table 173).
const READ_DMACC: u32 = 1 << 15;
const READ_MARGIN: u32 = 3 << 10;
const READ_WITHOUT_ECC: u32 = 1 << 2;

/// The counters of CMD_REPORT_ECC have 20 bits and saturate.
const COUNT_MAX: u32 = 0xF_FFFF;

/// The first address and the size of a memory.
pub(crate) type Memory = (u32, u32);

const OUTSIDE: PeripheralFault = PeripheralFault::Unmodelled {
    what: "a flash command on the end of the flash, with NXP's part of the protected flash region,",
};
const SEALED: PeripheralFault = PeripheralFault::Unmodelled {
    what: "a change of a page of the protected flash region that a digest seals",
};
const ERASED: PeripheralFault =
    PeripheralFault::Unmodelled { what: "a read of an erased page of the flash, a hard fault," };
const DAMAGED: PeripheralFault = PeripheralFault::Undefined {
    what: "the contents of a page of the flash whose erase or program was cut short",
};

const HIDDEN: PeripheralFault = PeripheralFault::Unmodelled {
    what: "a read of a page of the flash that PRINCE does not decrypt as it was encrypted, whose \
           contents are not known,",
};

/// The [`Signal`] that the registers or the keys of PRINCE changed.
pub(crate) const CODING: u32 = 0;

/// FAIL, ERR, DONE and ECC_ERR of the interrupt registers (table 166).
pub(crate) const INTERRUPTS: u32 = 0xF;
const FAIL: u32 = 1 << 0;
const ERR: u32 = 1 << 1;
pub(crate) const DONE: u32 = 1 << 2;
const ECC_ERR: u32 = 1 << 3;
/// Firmware can clear a fifth flag, which is not there: section 5.7.4 has
/// "INT_CLR_ENABLE = 0x1f; //clear all interrupt enables", and the SDK the same
/// for INT_CLR_STATUS.
const CLEARED: u32 = 0x1F;

/// Table 170.
const ID: u32 = 0xC40F_0800;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CMD", offset: CMD, reset: None },
    Modelled { name: "EVENT", offset: EVENT, reset: None },
    Modelled { name: "STARTA", offset: STARTA, reset: Some(0) },
    Modelled { name: "STOPA", offset: STOPA, reset: Some(0) },
    Modelled { name: "DATAW0", offset: DATAW0, reset: Some(0) },
    Modelled { name: "DATAW1", offset: 0x84, reset: Some(0) },
    Modelled { name: "DATAW2", offset: 0x88, reset: Some(0) },
    Modelled { name: "DATAW3", offset: DATAW3, reset: Some(0) },
    Modelled { name: "INT_CLR_ENABLE", offset: INT_CLR_ENABLE, reset: None },
    Modelled { name: "INT_SET_ENABLE", offset: INT_SET_ENABLE, reset: None },
    // DONE comes from the initialization.
    Modelled { name: "INT_STATUS", offset: INT_STATUS, reset: None },
    Modelled { name: "INT_ENABLE", offset: INT_ENABLE, reset: Some(0) },
    Modelled { name: "INT_CLR_STATUS", offset: INT_CLR_STATUS, reset: None },
    Modelled { name: "INT_SET_STATUS", offset: INT_SET_STATUS, reset: None },
    Modelled { name: "MODULE_ID", offset: MODULE_ID, reset: Some(ID) },
];

/// Those of the commands that the boot ROM needs (table 171).
pub(crate) const CMD_ERASE_RANGE: u32 = 4;
pub(crate) const CMD_WRITE: u32 = 8;
pub(crate) const CMD_PROGRAM: u32 = 12;

/// The commands with a model (table 171).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Command {
    SetReadMode,
    ReadSingleWord,
    EraseRange,
    BlankCheck,
    MarginCheck,
    Write,
    WriteProgram,
    Program,
    ReportEcc,
}

impl Command {
    fn from_code(code: u32) -> Result<Command, Refused> {
        Ok(match code {
            2 => Command::SetReadMode,
            3 => Command::ReadSingleWord,
            CMD_ERASE_RANGE => Command::EraseRange,
            5 => Command::BlankCheck,
            6 => Command::MarginCheck,
            CMD_WRITE => Command::Write,
            10 => Command::WriteProgram,
            CMD_PROGRAM => Command::Program,
            13 => Command::ReportEcc,
            0 => return Err(Refused::Unmodelled("CMD_INIT of the flash controller")),
            1 => return Err(Refused::Unmodelled("CMD_POWERDOWN of the flash controller")),
            7 => return Err(Refused::Unmodelled("CMD_CHECKSUM of the flash controller")),
            _ => return Err(Refused::Unmodelled("a flash command that the manual does not list")),
        })
    }

    /// Whether it takes a system clock of at most [`MAX_HZ`]: "erase, blank
    /// check, program" and "reading single word".
    fn is_slow(self) -> bool {
        !matches!(self, Command::SetReadMode | Command::Write | Command::ReportEcc)
    }
}

/// What the ECC found since the last CMD_REPORT_ECC.
#[derive(Clone, Copy, Default)]
struct EccLog {
    /// The word that the first event was in.
    first: Option<u32>,
    errors: u32,
}

/// What a command leaves behind.
#[derive(Default)]
struct Outcome {
    /// FAIL, ERR and ECC_ERR, as far as it sets them.
    status: u32,
    /// DATAW0 to DATAW3, unless it leaves them as they were.
    data: Option<[Option<u32>; 4]>,
    /// The words that the controller reads.
    reads: u64,
}

impl Outcome {
    fn undefined() -> Outcome {
        Outcome { data: Some([None; 4]), ..Outcome::default() }
    }

    fn error() -> Outcome {
        Outcome { status: ERR, ..Outcome::default() }
    }
}

/// What a DATAWx was encrypted for: the word of the flash in STARTA, and with
/// what.
#[derive(Clone, PartialEq, Eq)]
struct Sealed {
    word: u32,
    cipher: Cipher,
}

/// A word of the page register, and what it was encrypted for.
#[derive(Clone)]
struct Column {
    data: [u32; 4],
    sealed: Option<Sealed>,
}

/// The registers of the flash controller.
#[derive(Clone)]
pub(crate) struct Flash {
    irq: u32,
    /// The addresses of the flash and of the protected flash region that it
    /// erases and programs.
    memories: [Memory; 2],
    start: u32,
    stop: u32,
    /// None where undefined.
    data: [Option<u32>; 4],
    /// Of which PRINCE has encrypted these.
    sealed: [Option<Sealed>; 4],
    status: u32,
    enabled: u32,
    requests: Requests,
    /// The command under way.
    command: Option<Command>,
    aborted: bool,
    /// An access waits for the end of the command, and whether it is a bus
    /// master's.
    waiting: Option<bool>,
    wait_states: u32,
    /// The words of the page register that were written since the last program.
    columns: [Option<Column>; WORDS as usize],
    log: EccLog,
    /// The pages with undefined contents.
    damaged: BTreeSet<u32>,
    /// The pages that PRINCE has encrypted.
    encrypted: BTreeMap<u32, Cipher>,
    /// The pages that are hidden, as PRINCE does not decrypt them as they are
    /// encrypted.
    hidden: BTreeSet<u32>,
    /// PRINCE or its keys changed since the pages were looked at.
    is_recoded: bool,
}

impl Flash {
    /// A controller of a flash and its protected flash region that requests
    /// the interrupt `irq`.
    pub fn new(irq: u32, memories: [Memory; 2]) -> Flash {
        Flash {
            irq,
            memories,
            start: 0,
            stop: 0,
            data: [Some(0); 4],
            sealed: [const { None }; 4],
            status: DONE,
            enabled: 0,
            requests: Requests::default(),
            command: None,
            aborted: false,
            waiting: None,
            wait_states: 0,
            columns: [const { None }; WORDS as usize],
            log: EccLog::default(),
            damaged: BTreeSet::new(),
            encrypted: BTreeMap::new(),
            hidden: BTreeSet::new(),
            is_recoded: false,
        }
    }

    /// Have the access under way wait for the end of the command.
    fn wait(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        cx.defer().map_err(|_| "an access from outside the core during a flash command")?;
        self.waiting = Some(cx.outside());
        Ok(())
    }

    /// Update the interrupt.
    fn request(&mut self, cx: &BusCx) {
        self.requests.set(cx.cycle, (self.status & self.enabled != 0).into());
    }

    /// Leave reset, with the registers as they are after it.
    fn initialize(&mut self) {
        *self = Flash {
            damaged: std::mem::take(&mut self.damaged),
            encrypted: std::mem::take(&mut self.encrypted),
            hidden: std::mem::take(&mut self.hidden),
            is_recoded: true,
            ..Flash::new(self.irq, self.memories)
        };
    }

    /// The word at `address` has an ECC error.
    fn ecc_log(&mut self, address: u32) {
        self.log.first.get_or_insert(address);
        self.log.errors = (self.log.errors + 1).min(COUNT_MAX);
        self.status |= ECC_ERR;
    }

    /// The fault of a read at `addr`, in a page that is erased, for the core or
    /// a bus `master`.
    fn erased_read(&mut self, addr: u32, master: bool, cx: &BusCx) -> PeripheralFault {
        let offset = addr & !SECURE;
        if self.damaged.contains(&(offset / PAGE)) {
            return DAMAGED;
        }
        if self.hidden.contains(&(offset / PAGE)) {
            return HIDDEN;
        }
        if !master {
            return ERASED;
        }
        self.ecc_log(offset / 16);
        self.request(cx);
        PeripheralFault::BadDataAddress { addr }
    }

    /// The parameter in DATAW0 and the registers after it.
    fn parameters<const N: usize>(&self) -> Result<[u32; N], PeripheralFault> {
        if self.sealed[..N].iter().any(Option::is_some) {
            let what = "a parameter of a flash command that PRINCE has encrypted (ENC_ENABLE)";
            return Err(PeripheralFault::Undefined { what });
        }
        let mut words = [0; N];
        for (word, data) in words.iter_mut().zip(self.data) {
            *word = data.ok_or(PeripheralFault::Undefined {
                what: "a parameter of a flash command in a DATAWx that was not written since the \
                       command before",
            })?;
        }
        Ok(words)
    }

    /// The memory that has `addr`.
    fn memory(&self, addr: u32) -> Option<Memory> {
        let addr = addr & !SECURE;
        self.memories.into_iter().find(|&(start, size)| (start..start + size).contains(&addr))
    }

    /// The page of the word `address`, and whether its contents are undefined.
    fn page(&self, address: u32) -> Result<(u32, bool), PeripheralFault> {
        let page = address / WORDS;
        if self.memory(page * PAGE).is_none() {
            return Err(OUTSIDE);
        }
        Ok((page, self.damaged.contains(&page)))
    }

    /// The page of STARTA and that of STOPA.
    fn pages(&self) -> Result<(u32, u32), PeripheralFault> {
        let (from, to) = (self.page(self.start)?.0, self.page(self.stop)?.0);
        // What is between the memories has no model.
        if self.memory(from * PAGE) != self.memory(to * PAGE) {
            return Err(OUTSIDE);
        }
        Ok((from, to))
    }

    /// CMD_SET_READ_MODE.
    fn read_mode_set(&mut self) -> Result<Outcome, PeripheralFault> {
        let [mode] = self.parameters()?;
        if mode & !WAIT_STATES != 0 {
            return Err(PeripheralFault::Unmodelled { what: RESERVED });
        }
        self.wait_states = mode;
        Ok(Outcome::default())
    }

    /// CMD_WRITE: "only the column part of the address is significant".
    fn column_write(&mut self) -> Result<Outcome, PeripheralFault> {
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        let [sealed, others @ ..] = std::mem::take(&mut self.sealed);
        if others.iter().any(|other| *other != sealed) {
            return undefined("a word for the flash of which PRINCE has encrypted a part");
        }
        if sealed.as_ref().is_some_and(|sealed| sealed.word != self.start) {
            return undefined("a STARTA other than the one that PRINCE has encrypted DATAWx for");
        }
        let data = self.parameters()?;
        self.columns[(self.start % WORDS) as usize] = Some(Column { data, sealed });
        Ok(Outcome::undefined())
    }

    /// What PRINCE encrypts a word for that is written to a DATAWx now, if it
    /// does.
    fn sealed(&self, cx: &BusCx) -> Result<Option<Sealed>, Refused> {
        let shared = cx.shared::<Shared>();
        let word = self.start;
        if !shared.prince.encrypts || self.memory(word * 16).is_none() {
            return Ok(None);
        }
        match shared.prince.coding(&shared.keys, word * 16) {
            Coding::Plain => Ok(None),
            Coding::Cipher(cipher) => Ok(Some(Sealed { word, cipher })),
            Coding::Keyless => Err(Refused::Unmodelled("an encryption by PRINCE without a key")),
        }
    }

    /// Whether a read of the page `page` gives what was programmed.
    fn is_readable(&self, page: u32, cx: &BusCx) -> bool {
        let shared = cx.shared::<Shared>();
        match (shared.prince.coding(&shared.keys, page * PAGE), self.encrypted.get(&page)) {
            (Coding::Plain, None) => true,
            (Coding::Cipher(now), Some(then)) => now == *then,
            _ => false,
        }
    }

    /// CMD_REPORT_ECC. There are no correctable errors here.
    fn ecc_report(&mut self) -> Outcome {
        let EccLog { first, errors } = std::mem::take(&mut self.log);
        let data = Some([first, Some(errors), Some(0), None]);
        Outcome { data, ..Outcome::default() }
    }

    /// The end of the command under way.
    fn finish(&mut self, outcome: &Outcome, cx: &BusCx) {
        self.command = None;
        self.aborted = false;
        self.status |= outcome.status | DONE;
        if let Some(data) = outcome.data {
            self.data = data;
            self.sealed = Default::default();
        }
        self.request(cx);
    }
}

impl Block for Flash {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let undefined = "a DATAWx that the last flash command left undefined";
        match offset {
            STARTA | STOPA | DATAW0..=DATAW3 if self.command.is_some() => {
                self.wait(cx).map_err(Refused::Unmodelled)?;
                Ok(0)
            }
            STARTA => Ok(self.start),
            STOPA => Ok(self.stop),
            DATAW0..=DATAW3 if self.sealed[(offset - DATAW0) as usize / 4].is_some() => {
                Err(Refused::Unmodelled("a read of a DATAWx that PRINCE has encrypted"))
            }
            DATAW0..=DATAW3 => {
                let data = self.data[(offset - DATAW0) as usize / 4];
                data.ok_or(Refused::Unmodelled(undefined))
            }
            INT_STATUS => Ok(self.status),
            INT_ENABLE => Ok(self.enabled),
            MODULE_ID => Ok(ID),
            CMD | EVENT | INT_CLR_ENABLE | INT_SET_ENABLE | INT_CLR_STATUS | INT_SET_STATUS => {
                Err(Refused::Unmodelled("a read of a register that is only written"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let bits = |bits: u32| match value & !bits {
            0 => Ok(value),
            _ => Err(Refused::Unmodelled(RESERVED)),
        };
        match offset {
            CMD | STARTA | STOPA | DATAW0..=DATAW3 if self.command.is_some() => {
                self.wait(cx).map_err(Refused::Unmodelled)?;
            }
            // "Associated prefetches should be disabled before issuing any
            // Flash commands for CPU0."
            CMD if cx.shared::<Shared>().clocks.prefetches() => {
                return Err(Refused::Unmodelled("a flash command with PREFEN of FMCCR set"));
            }
            CMD => {
                let command = Command::from_code(value)?;
                if command.is_slow() && system_hz(cx)? > MAX_HZ {
                    let what = "a flash command with a system clock above 100 MHz";
                    return Err(Refused::Unmodelled(what));
                }
                self.command = Some(command);
            }
            EVENT if bits(EVENTS)? & RST != 0 => {
                if self.command.is_some() {
                    let what = "a reset of the flash controller by EVENT during a command";
                    return Err(Refused::Unmodelled(what));
                }
                self.initialize();
            }
            // Only an erase and a program can be aborted. Nothing is asleep
            // that WAKEUP could wake.
            EVENT => self.aborted = value & ABORT != 0 && self.command.is_some(),
            STARTA => self.start = bits(ADDRESS)?,
            STOPA => self.stop = bits(ADDRESS)?,
            DATAW0..=DATAW3 => {
                let n = (offset - DATAW0) as usize / 4;
                (self.data[n], self.sealed[n]) = (Some(value), self.sealed(cx)?);
            }
            INT_CLR_ENABLE => self.enabled &= !bits(CLEARED)?,
            INT_SET_ENABLE => self.enabled |= bits(INTERRUPTS)?,
            INT_CLR_STATUS => self.status &= !bits(CLEARED)?,
            INT_SET_STATUS => self.status |= bits(INTERRUPTS)?,
            // The table has them as read and written, the sections only as
            // set and cleared by the others.
            INT_STATUS | INT_ENABLE => {
                return Err(Refused::Unmodelled("a write of INT_STATUS or INT_ENABLE themselves"));
            }
            _ => return Err(Refused::NoModel),
        }
        self.request(cx);
        Ok(())
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.requests.at(cycle)) << self.irq
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) {
        self.initialize();
    }

    /// PRINCE or its keys changed.
    fn signal(&mut self, _: Signal, _: &mut BusCx) -> Result<(), Refused> {
        self.is_recoded = true;
        Ok(())
    }

    /// "Flash and ROM are shut down" in deep-sleep mode (section 13.2.3).
    fn sleep(&mut self, _: LowPower, _: &mut BusCx) -> Result<(), Refused> {
        match self.command {
            Some(_) => Err(Refused::Unmodelled("a low-power mode during a flash command")),
            None => Ok(()),
        }
    }

    fn power_down(&mut self, low_power: LowPower, cx: &mut BusCx) -> Result<(), Refused> {
        self.sleep(low_power, cx)
    }

    /// The core may run from the flash, which the manual does not say more
    /// about.
    fn reset_alone(&mut self, _: &mut BusCx) -> Result<(), &'static str> {
        Err("a reset of the flash controller alone")
    }
}

fn system_hz(cx: &BusCx) -> Result<u64, Refused> {
    let system = cx.shared::<Shared>().clocks.system(cx.time());
    system.map(|rate| rate.nominal_hz).map_err(Refused::Unmodelled)
}

/// The flash controller on the bus, which gets the accesses to the flash too
/// that the flash does not take itself.
#[derive(Clone)]
pub(crate) struct Controller(pub Bus<Flash>);

impl Controller {
    /// Have the reads of the flash wait.
    fn close(&self, bus: &mut BusCx) {
        for (start, _) in self.0.block.memories {
            bus.memory(MemoryRequest::Close(start));
        }
    }

    fn open(&self, bus: &mut BusCx) {
        for (start, _) in self.0.block.memories {
            bus.memory(MemoryRequest::Open(start));
        }
    }
}

impl MemoryMapped for Controller {
    /// The flash answers itself, but not during a command or in an erased page.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let flash = &mut self.0.block;
        if flash.memory(addr).is_none() {
            return self.0.read(addr, size, cx);
        }
        security::check(addr, false, cx)?;
        if flash.command.is_some() {
            flash.wait(cx).map_err(|what| PeripheralFault::Unmodelled { what })?;
            return Ok(0);
        }
        Err(flash.erased_read(addr, cx.outside() && !cx.is_debugger(), cx))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.0.block.memory(addr).is_some() {
            security::check(addr, true, cx)?;
            return Err(PeripheralFault::Unmodelled { what: "a write to the flash itself" });
        }
        self.0.write(addr, size, value, cx)
    }
}

impl Registers for Controller {
    fn interrupts(&self, cycle: u64) -> u64 {
        Registers::interrupts(&self.0, cycle)
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        Registers::signal(&mut self.0, signal, cx)
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        Registers::sleep(&mut self.0, mode, cx)
    }

    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        Registers::reset(&mut self.0, &initial.0, cause, cx);
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        Registers::reset_alone(&mut self.0, &initial.0, cx)
    }
}

/// Perform the commands that the registers take, and answer the accesses that
/// wait for their end.
pub(crate) async fn run(cx: Cx<Controller>) {
    // It is still closed after a reset during a command.
    cx.access(|flash, bus| flash.open(bus));
    loop {
        if cx.regs(|flash| std::mem::take(&mut flash.0.block.is_recoded)) {
            pages_recode(&cx).await;
        }
        if let Some(command) = cx.regs(|flash| flash.0.block.command) {
            match perform(&cx, command).await {
                Ok(outcome) => cx.access(|flash, bus| flash.0.block.finish(&outcome, bus)),
                Err(fault) => {
                    cx.fault(fault);
                    return;
                }
            }
        } else if let Some(master) = cx.regs(|flash| flash.0.block.waiting.take()) {
            answer(&cx, master).await;
        } else {
            cx.written().await;
        }
    }
}

/// Make the access that waited, for the core or a bus `master`.
async fn answer(cx: &Cx<Controller>, master: bool) {
    let access = cx.deferred().await;
    let answer = if cx.regs(|flash| flash.0.block.memory(access.addr)).is_some() {
        let read = cx.bus_read(access.addr, access.size).await;
        read.or_else(|error| {
            cx.access(|flash, bus| Err(flash.0.block.erased_read(error.addr, master, bus)))
        })
    } else {
        cx.access(|flash, bus| match access.write {
            Some(value) => flash.0.write(access.addr, access.size, value, bus).map(|()| 0),
            None => flash.0.read(access.addr, access.size, bus),
        })
    };
    cx.answer(access, answer);
}

async fn perform(cx: &Cx<Controller>, command: Command) -> Result<Outcome, PeripheralFault> {
    let regs = |access: fn(&mut Flash) -> Result<Outcome, PeripheralFault>| {
        cx.regs(|flash| access(&mut flash.0.block))
    };
    let outcome = match command {
        Command::SetReadMode => regs(Flash::read_mode_set)?,
        Command::Write => regs(Flash::column_write)?,
        Command::ReportEcc => regs(|flash| Ok(flash.ecc_report()))?,
        Command::ReadSingleWord => word_read(cx).await?,
        Command::BlankCheck => pages_check(cx, Check::Blank).await?,
        Command::MarginCheck => pages_check(cx, Check::Programmed).await?,
        Command::EraseRange => return pages_erase(cx).await,
        Command::Program => return page_program(cx).await,
        Command::WriteProgram => {
            regs(Flash::column_write)?;
            if cx.regs(|flash| flash.0.block.start % WORDS == WORDS - 1) {
                return page_program(cx).await;
            }
            Outcome::undefined()
        }
    };
    let wait_states = cx.regs(|flash| flash.0.block.wait_states);
    let clocks = 1 + outcome.reads * u64::from(1 + wait_states);
    cx.access(|flash, bus| flash.close(bus));
    cx.clocks(clocks).await;
    cx.access(|flash, bus| flash.open(bus));
    Ok(outcome)
}

/// Whether the page `page` is erased.
async fn is_erased(cx: &Cx<Controller>, page: u32) -> bool {
    let is_hidden = cx.regs(|flash| flash.0.block.hidden.contains(&page));
    !is_hidden && cx.bus_read(page * PAGE, Size::Word).await.is_err()
}

/// Hide the pages that cannot be read as PRINCE is now, and show those again
/// that can.
async fn pages_recode(cx: &Cx<Controller>) {
    let pages = cx.access(|flash, bus| {
        let flash = &flash.0.block;
        let decrypted = bus.shared::<Shared>().prince.subregions();
        let decrypted = decrypted.flat_map(|(start, size)| start / PAGE..(start + size) / PAGE);
        let mut pages: BTreeSet<u32> = decrypted.collect();
        pages.extend(flash.encrypted.keys().chain(&flash.hidden));
        pages.retain(|page| flash.memory(page * PAGE).is_some());
        pages
    });
    for page in pages {
        page_recode(cx, page).await;
    }
}

/// The same for the page `page`.
async fn page_recode(cx: &Cx<Controller>, page: u32) {
    let (is_hidden, is_readable) = cx.access(|flash, bus| {
        let flash = &flash.0.block;
        (flash.hidden.contains(&page), flash.is_readable(page, bus))
    });
    // A read of an erased page is not one of a page that is hidden.
    if is_hidden != is_readable || !is_hidden && is_erased(cx, page).await {
        return;
    }
    cx.access(|flash, bus| {
        let hidden = !is_readable;
        bus.memory(MemoryRequest::Hide { addr: page * PAGE, len: PAGE, hidden });
        let pages = &mut flash.0.block.hidden;
        _ = if hidden { pages.insert(page) } else { pages.remove(&page) };
    });
}

/// A fault if a digest seals the page `page`: section 9.3.3, "FFR write and
/// flash erase commands to FFR regions are inhibited if a region has a SHA256
/// hash digest field programmed".
async fn seal_check(cx: &Cx<Controller>, page: u32) -> Result<(), PeripheralFault> {
    let [_, (start, size)] = cx.regs(|flash| flash.0.block.memories);
    let addr = page * PAGE;
    if !(start..start + size).contains(&addr) {
        return Ok(());
    }
    for word in pfr::seals(addr - start) {
        if cx.bus_read(start + word, Size::Word).await.is_ok_and(|word| word != 0) {
            return Err(SEALED);
        }
    }
    Ok(())
}

/// CMD_READ_SINGLE_WORD. A margin makes no difference here.
async fn word_read(cx: &Cx<Controller>) -> Result<Outcome, PeripheralFault> {
    let (parameters, start) = cx.regs(|flash| (flash.0.block.parameters(), flash.0.block.start));
    let [mode] = parameters?;
    let (page, is_damaged) = cx.regs(|flash| flash.0.block.page(start))?;
    if mode & !(READ_DMACC | READ_MARGIN | READ_WITHOUT_ECC) != 0 {
        return Err(PeripheralFault::Unmodelled { what: RESERVED });
    }
    if mode & READ_MARGIN == READ_MARGIN {
        return Ok(Outcome::error());
    }
    if is_damaged {
        return Err(DAMAGED);
    }
    let is_plain = cx.access(|flash, bus| {
        let flash = &flash.0.block;
        flash.is_readable(page, bus) && !flash.encrypted.contains_key(&page)
    });
    if !is_plain {
        let what = "CMD_READ_SINGLE_WORD of a page that PRINCE has encrypted or decrypts";
        return Err(PeripheralFault::Unmodelled { what });
    }
    let mut data = [Some(0); 4];
    if is_erased(cx, page).await {
        if mode & (READ_DMACC | READ_WITHOUT_ECC) == 0 {
            cx.regs(|flash| flash.0.block.ecc_log(start));
        }
    } else if mode & READ_DMACC != 0 {
        data = [Some(!0); 4];
    } else {
        for (addr, data) in (start * 16..).step_by(4).zip(&mut data) {
            *data = cx.bus_read(addr, Size::Word).await.ok();
        }
    }
    Ok(Outcome { data: Some(data), reads: 1, ..Outcome::default() })
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Check {
    Blank,
    Programmed,
}

/// CMD_BLANK_CHECK and CMD_MARGIN_CHECK.
async fn pages_check(cx: &Cx<Controller>, check: Check) -> Result<Outcome, PeripheralFault> {
    let (from, to) = cx.regs(|flash| flash.0.block.pages())?;
    if from > to {
        return Ok(Outcome::error());
    }
    if check == Check::Blank {
        cx.regs(|flash| flash.0.block.log = EccLog::default());
    }
    let mut outcome = Outcome::undefined();
    for page in from..=to {
        outcome.reads += CHECKED;
        let is_damaged = cx.regs(|flash| flash.0.block.damaged.contains(&page));
        if is_damaged && check == Check::Blank {
            return Err(DAMAGED);
        }
        // A damaged page reads as an erased one does.
        if is_erased(cx, page).await != (check == Check::Blank) {
            outcome.status = FAIL;
            outcome.data = Some([Some(page * WORDS), None, None, None]);
            break;
        }
    }
    Ok(outcome)
}

/// CMD_ERASE_RANGE.
async fn pages_erase(cx: &Cx<Controller>) -> Result<Outcome, PeripheralFault> {
    let (from, to) = cx.regs(|flash| flash.0.block.pages())?;
    if from > to {
        return Ok(Outcome::error());
    }
    for page in from..=to {
        seal_check(cx, page).await?;
    }
    cx.access(|flash, bus| {
        flash.close(bus);
        bus.memory(MemoryRequest::Erase { addr: from * PAGE, len: (to - from + 1) * PAGE });
        let flash = &mut flash.0.block;
        flash.damaged.extend(from..=to);
        flash.encrypted.retain(|page, _| !(from..=to).contains(page));
        flash.hidden.retain(|page| !(from..=to).contains(page));
    });
    let is_done = change(cx, ERASE_TIME).await?;
    if is_done {
        cx.regs(|flash| flash.0.block.damaged.retain(|page| !(from..=to).contains(page)));
    }
    let status = if is_done { 0 } else { FAIL };
    Ok(Outcome { status, ..Outcome::undefined() })
}

/// CMD_PROGRAM.
async fn page_program(cx: &Cx<Controller>) -> Result<Outcome, PeripheralFault> {
    let undefined = |what| Err(PeripheralFault::Undefined { what });
    let (page, is_damaged) = cx.regs(|flash| flash.0.block.page(flash.0.block.start))?;
    let columns = cx.regs(|flash| {
        std::mem::replace(&mut flash.0.block.columns, [const { None }; WORDS as usize])
    });
    if is_damaged || !is_erased(cx, page).await {
        return undefined("a program of a page of the flash that is not erased");
    }
    seal_check(cx, page).await?;
    let mut data = Vec::with_capacity(PAGE as usize);
    let mut ciphers = Vec::with_capacity(WORDS as usize);
    for column in columns {
        let Some(Column { data: words, sealed }) = column else {
            return undefined(
                "a program of a flash page without all 32 words of the page register",
            );
        };
        data.extend(words.iter().flat_map(|word| word.to_le_bytes()));
        if sealed.as_ref().is_some_and(|sealed| sealed.word / WORDS != page) {
            return undefined("a page of the flash that PRINCE has encrypted for another");
        }
        ciphers.push(sealed.map(|sealed| sealed.cipher));
    }
    if ciphers.windows(2).any(|pair| pair[0] != pair[1]) {
        return undefined("a page of the flash of which PRINCE has encrypted a part");
    }
    cx.access(|flash, bus| {
        flash.close(bus);
        flash.0.block.damaged.insert(page);
    });
    let is_done = change(cx, PROGRAM_TIME).await?;
    if is_done {
        cx.access(|flash, bus| {
            bus.memory(MemoryRequest::Program { addr: page * PAGE, data });
            let flash = &mut flash.0.block;
            flash.damaged.remove(&page);
            if let Some(cipher) = ciphers.pop().flatten() {
                flash.encrypted.insert(page, cipher);
            }
        });
        page_recode(cx, page).await;
    }
    let status = if is_done { 0 } else { FAIL };
    Ok(Outcome { status, ..Outcome::undefined() })
}

/// Wait for `time`, in which the flash changes, and open it again. Returns
/// false if an abort came before the end.
///
/// "The clock frequency should be kept constant while a controller command is
/// being executed" (table 171).
async fn change(cx: &Cx<Controller>, time: Time) -> Result<bool, PeripheralFault> {
    let hz = |cx: &Cx<Controller>| cx.access(|_, bus| system_hz(bus).ok());
    let before = hz(cx);
    let end = cx.access(|_, bus| bus.clock.edge_at_or_after(bus.time() + time));
    while cx.now() < end && !cx.regs(|flash| flash.0.block.aborted) {
        first([cx.until(end), cx.written()]).await;
        if hz(cx) != before {
            return Err(PeripheralFault::Undefined {
                what: "a change of the system clock during a flash command",
            });
        }
    }
    cx.access(|flash, bus| flash.open(bus));
    Ok(cx.now() >= end)
}
