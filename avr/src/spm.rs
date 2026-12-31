//! Self-programming of the flash with SPM: SPMCSR, the temporary page buffer,
//! page erase and page write, and the SPM Ready interrupt.
//!
//! That is DS40002211A chapter 29, whose sections are those below, chapter 27
//! of DS40002061B, DS40002065A and Atmel-7766J, and Atmel-7799E chapter 23.
//! They differ in the sizes of [`Flash`] and in the lock bits that SPM reaches.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]). The core
//! tells it of each SPM with [`store`], and it times each operation and then
//! has the chip's memory erase or program the page, as a bus master does.
//!
//! # The timed sequence
//!
//! A write of SPMCSR with SPMEN set, alone or with one of RWWSRE, BLBSET,
//! PGWRT and PGERS, or with SIGRD, enables SPM for that command for four
//! cycles from the edge of the write (section 29.7.1). Any other combination
//! has no effect. SPMEN and the command's bit read as set for those cycles,
//! and clear again after them, or as an SPM takes the command. A write of
//! SPMCSR while a command waits for its SPM faults, as the datasheet does not
//! say what it does.
//!
//! An SPM only acts from the boot loader section (section 29.2.1), within the
//! four cycles. Otherwise it does nothing.
//!
//! - With SPMEN alone, it stores R1:R0 in the temporary page buffer, at the
//!   word that Z addresses within a page (section 29.6.2). A word is written
//!   once until the buffer is erased: a second write of it faults, as "it is
//!   not possible to write more than one time to each address". It also clears
//!   RWWSB (section 29.7.1).
//! - With PGERS, it erases the page that Z addresses (section 29.6.1).
//! - With PGWRT, it writes the buffer to that page, and erases the buffer
//!   (section 29.6.3). The words of the buffer that were not written are
//!   0xFFFF, as erased flash. The rest of Z "must be written to zero", below
//!   the page and beyond the flash: otherwise it faults. So does a page that is
//!   not erased, as "the page must be erased" first (section 29.6). DS40002061B
//!   and DS40002065A say that too, in section 27.8.3, but also that the bits
//!   beyond the flash are "always ignored" (tables 27-15 and 27-12). They fault
//!   there as well: such a Z breaks the rule, and would write another page than
//!   it says.
//! - With RWWSRE, it clears RWWSB and erases the buffer (section 29.7.1). While
//!   an erase or a write is under way that does nothing: "The RWW section
//!   cannot be re-enabled while the Flash is busy".
//! - With BLBSET, it programs the lock bits that are clear in R0 (section
//!   29.6.7), all of them on the ATmega2560, ATmega328P and ATmega168P, and
//!   only the boot lock bits on the ATmega16U2 and ATmega32U4 (Atmel-7799E
//!   section 23.8.7, Atmel-7766J section 27.7.7). The chip's memory keeps them.
//! - With SIGRD, it does nothing (section 29.7.1).
//!
//! The boot lock bits protect the application section, BLB0, and the boot
//! loader section, BLB1 (tables 29-2 and 29-3). The chip checks them: an
//! erase or write of a section whose BLBx1 is programmed faults, as does an
//! (E)LPM from the other section of one whose BLBx2 is, as the datasheet
//! does not say what either does. With BLB12 programmed, interrupts are
//! disabled while the CPU runs from the boot loader section, as the vectors
//! are in the application section.
//!
//! An LPM or ELPM soon after a write of SPMCSR with BLBSET or SIGRD, and
//! SPMEN, reads the fuses and lock bits, or the signature row, at Z, instead
//! of the flash (sections 29.6.9 and 29.6.10). The sections say "within three
//! CPU cycles", but an ATmega2560 on an Elegoo Mega 2560 board
//! (`tests/firmware/timing.c`) still reads them with four NOPs between the
//! OUT and the LPM: the model has that. An LPM in the four cycles after
//! faults, as where the window ends is not measured, and one later reads the
//! flash. DS40002065A
//! section 27.9.1 has SIGRD reserved on the ATmega168P, but its section 27.8.10
//! and the ATDF have it, and the model follows those. The read clears
//! SPMEN and the command's bit. The chip's memory has the bytes. The
//! calibration byte of the RC oscillator is each chip's own: one read on a
//! chip not given one faults, and so do the reserved addresses. The
//! ATmega16U2's unique serial number is the one the chip is built with.
//!
//! A page erase or write, or a write of the lock bits, takes the parameter
//! tSPM, which the calibrated RC oscillator times, whatever the system clock
//! (section 29.6.12 and table 29-6). SPMEN and PGERS, PGWRT or BLBSET stay set
//! until it is over. While the lock bits are written, all of the flash can be
//! read. In the Read-While-Write section
//! it sets RWWSB, and while RWWSB is set that section cannot be read: a fetch
//! or LPM from it faults (section 29.3.1), until RWWSRE or a page load clears
//! RWWSB. Another SPM while the flash is busy faults: "only one SPM
//! instruction should be active at any time". In the No Read-While-Write
//! section "the CPU is halted during the entire Page Erase or Page Write
//! operation" (section 29.3.2): the SPM waits until it is over, and RWWSB
//! stays as it was.
//!
//! The SPM Ready interrupt is requested while SPMIE is set and SPMEN clear
//! (section 29.6.4).
//!
//! While the EEPROM is written, a write of SPMCSR gives no command, so an SPM
//! does nothing and an LPM reads the flash: that "will block all software
//! programming to Flash", under the heading "EEPROM Write Prevents Writing to
//! SPMCSR" (section 29.6.8). SPMIE is written all the same, as in Microchip's
//! simulator core for the ATmega168P. A write of the EEPROM between two page
//! loads loses the words loaded, but on the ATmega2560, where they are "still
//! buffered" (section 29.6.2, and DS40002061B section 27.8.2).
//!
//! # Without a boot loader section
//!
//! The ATtiny84A's flash is one section, [`Sections::One`]: DS40002269A
//! chapter 18. What differs:
//!
//! - An SPM acts from anywhere, if the SELFPRGEN fuse is programmed.
//! - "The CPU is halted" during every page erase and page write (sections 18.1
//!   and 18.3).
//! - There is no RWWSB, SPMIE and interrupt: bits 7 and 6 read as zero (section
//!   18.9.1).
//! - The bit of RWWSRE is CTPB. "If the CTPB bit is written while filling the
//!   temporary page buffer, the temporary page buffer will be cleared", so it
//!   takes the write alone, with SPMEN or without. An SPM that follows does
//!   nothing more.
//! - The bits of BLBSET and SIGRD are RFLB and RSIG, which read as before. An
//!   SPM after them faults, as the datasheet gives it no meaning. Table 18-1
//!   has a time for "write Lock bits by SPM", but nothing says how.
//! - SPMEN with a combination of the other bits faults, as the datasheet does
//!   not say what it does.
//! - On the ATtiny13A such a combination "will have no effect" (DS40002307A
//!   section 16.9.1). One with CTPB faults, as the bit's description has it
//!   clear the buffer. The ATtiny2313A is the same (doc8246B section 19.7.1).
//! - The ATtiny13A has no RSIG, and a one written to its bit faults. The
//!   ATtiny43U is the same: doc8048C reads the signature with RSIG (section
//!   18.6.3), but has no such bit in SPMCSR (section 18.9.1).
//! - The ATtiny441 and 841 erase four pages at once, those of which Z is in
//!   one, as "PCPAGE[1:0] are ignored" (doc8495H section 22.4.2).
//! - An LPM reads the row "within three CPU cycles" (section 18.6.1). One in
//!   the next cycles faults, as no measurement says where the window ends.
//!
//! # Not modelled
//!
//! These fault:
//!
//! - a reset while the flash is busy, which "will be completed provided that
//!   the power supply voltage is sufficient" (section 29.6.11)
//! - a write of the lock bits with the EEPROM Ready interrupt enabled.
//!   DS40002061B section 8.6.3 has it not generated during SPM, and the other
//!   chips' datasheets but DS40002065A do not say so
// TODO: measure on hardware how many cycles SPM takes. DS40002198B section
// 6.112 says only that it "varies with the programming time of the device".
// The model follows Microchip's simulator core for the ATmega2560: 4 cycles,
// and 6 when it stores a word, starts an erase or a write, or clears RWWSB.
// An erase or write in the NRWW section adds the time until it is over.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Signal, Size};
use microsim_core::sim::{Time, first};

use crate::Shared;
use crate::eeprom::{report_too_fast, until_programmed};
use crate::fuses::LOCK_ADDRESS;
use crate::layout::{Layout, ModelledRegister};
use crate::rc::{Programming, Trim};

/// Store Program Memory Control and Status Register.
pub const SPMCSR: u16 = 0x57;

/// SPM Interrupt Enable.
const SPMIE: u8 = 1 << 7;
/// Read-While-Write Section Busy, which only the hardware sets.
const RWWSB: u8 = 1 << 6;
/// Signature Row Read.
const SIGRD: u8 = 1 << 5;
/// Read-While-Write Section Read Enable.
const RWWSRE: u8 = 1 << 4;
/// Boot Lock Bit Set.
const BLBSET: u8 = 1 << 3;
/// Page Write.
const PGWRT: u8 = 1 << 2;
/// Page Erase.
const PGERS: u8 = 1 << 1;
/// Store Program Memory Enable.
const SPMEN: u8 = 1 << 0;

/// The commands a write of SPMCSR can give SPM, as its bits: "Writing any
/// other combination than "10001", "01001", "00101", "00011" or "00001" in the
/// lower five bits will have no effect", and SIGRD with SPMEN (section
/// 29.7.1).
const LOAD: u8 = SPMEN;
const ERASE: u8 = PGERS | SPMEN;
const WRITE: u8 = PGWRT | SPMEN;
const LOCK: u8 = BLBSET | SPMEN;
const ENABLE_RWW: u8 = RWWSRE | SPMEN;
const SIGNATURE: u8 = SIGRD | SPMEN;
const COMMANDS: [u8; 6] = [LOAD, ERASE, WRITE, LOCK, ENABLE_RWW, SIGNATURE];

/// The cycles after the edge of the write of SPMCSR in which an SPM still
/// takes its command: "within four clock cycles after writing SPMCSR"
/// (section 29.6.1). The edge is the first.
const WINDOW: u64 = 3;

/// The cycles after the edge of the write of SPMCSR in which an LPM still
/// reads the fuses, lock bits or signature. Section 29.6.9 has "within three
/// CPU cycles after the BLBSET and SPMEN bits are set", which would be 2.
/// An ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/timing.c`)
/// reads them with an LPM that starts 4 cycles after.
// TODO: measure on hardware where the window ends.
const READ_WINDOW: u64 = 4;

/// The cycles after [`READ_WINDOW`] in which an LPM faults, as no measurement
/// says whether it reads the row or the flash: as many as the datasheet's
/// window for SPM.
const UNMEASURED: u64 = 4;

/// What an LPM faults with in the cycles after the measured window.
pub const UNMEASURED_READ: &str = "an LPM more than four cycles after a write of SPMCSR asked it to read the fuses, lock bits \
     or signature (BLBSET, SIGRD)";

/// The same on a chip whose flash is one section.
pub const LATE_READ: &str = "an LPM more than three cycles after a write of SPMCSR asked it to read the fuses, lock bits \
     or imprint table (RFLB, RSIG)";

/// The cycles that SPM takes beyond its four when it acts. See the TODO
/// above.
const ACTING: u64 = 2;

/// The cycles after the edge of the write of SPMCSR in which an LPM reads the
/// fuses, lock bits or imprint table of a chip whose flash is one section:
/// "within three CPU cycles" (DS40002269A section 18.6.1).
const ONE_READ_WINDOW: u64 = 2;

/// The register the model implements.
pub const REGISTERS: [ModelledRegister; 1] =
    [ModelledRegister { name: "SPMCSR", bytes: &[SPMCSR], reset: Some(0) }];

/// What the core tells the model of an SPM: the byte address in RAMPZ:Z, the
/// word in R1:R0, and whether it acts: it came from the boot loader section, or
/// the SELFPRGEN fuse enables it.
pub fn store(z: u32, data: u16, enabled: bool) -> Signal {
    Signal { number: 0, data: [z, u32::from(data) | u32::from(enabled) << 16] }
}

/// What the core tells the model of an LPM that read the fuses, lock bits or
/// signature, which [`Regs::row_at`] said it would.
pub fn read() -> Signal {
    Signal { number: 1, data: [0, 0] }
}

/// What an LPM reads instead of the flash, after a write of SPMCSR asks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Row {
    /// With BLBSET: the fuses and lock bits (section 29.6.9).
    FusesAndLocks,
    /// With SIGRD: the signature row (section 29.6.10).
    Signature,
}

/// The sections of the flash.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sections {
    /// A Read-While-Write section of `rww_words` from 0, and a No
    /// Read-While-Write section with the boot loader after it.
    Two {
        rww_words: u32,
        /// The bits of the lock byte that SPM can program.
        lock_bits: u8,
        /// The vector of the SPM Ready interrupt.
        vector: u32,
    },
    /// One, which halts the CPU while it is erased or written.
    One {
        /// Whether SPMCSR has RSIG.
        has_rsig: bool,
    },
}

impl Sections {
    /// The words of the Read-While-Write section, from 0.
    pub fn rww_words(self) -> u32 {
        match self {
            Sections::Two { rww_words, .. } => rww_words,
            Sections::One { .. } => 0,
        }
    }
}

/// The flash, as self-programming sees it.
#[derive(Clone, Copy, Debug)]
pub struct Flash {
    /// The words of a page.
    pub page_words: u32,
    /// The words of the whole flash.
    pub words: u32,
    /// How many pages an erase takes, from a multiple of as many: more than one
    /// only on a chip whose flash is one section.
    pub erase_pages: u32,
    pub sections: Sections,
    /// Whether the temporary page buffer keeps its words through a write of
    /// the EEPROM.
    pub buffer_survives_eeprom_write: bool,
    /// Whether SPMEN with a combination of the other bits that is no command
    /// has no effect, on a chip whose flash is one section.
    pub ignores_other_commands: bool,
}

/// What a page erase or write does to the flash, or a write of the lock
/// bits to them.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Operation {
    Erase {
        page: u32,
    },
    Write {
        page: u32,
        words: Vec<u16>,
    },
    /// The lock bits, with those to program clear.
    Lock {
        bits: u8,
    },
}

impl Operation {
    /// The page it changes, if it changes the flash.
    fn page(&self) -> Option<u32> {
        match self {
            Operation::Erase { page } | Operation::Write { page, .. } => Some(*page),
            Operation::Lock { .. } => None,
        }
    }

    /// Its bit in SPMCSR, which reads as set with SPMEN while it is under way.
    fn bit(&self) -> u8 {
        match self {
            Operation::Erase { .. } => PGERS,
            Operation::Write { .. } => PGWRT,
            Operation::Lock { .. } => BLBSET,
        }
    }
}

/// A command that waits for its SPM.
#[derive(Clone, Copy, Debug)]
struct Armed {
    /// SPMCSR's bits for it, SPMEN among them.
    bits: u8,
    /// The edge of the write, and the last cycle an SPM takes it in.
    from: u64,
    until: u64,
}

/// SPMCSR, the temporary page buffer and the operation under way.
#[derive(Clone, Debug)]
pub struct Regs {
    layout: Layout,
    flash: Flash,
    /// tSPM, how long a page erase or write takes.
    duration: Time,
    spmie: bool,
    /// SPMIE before the last write of SPMCSR, and the edge of that write.
    spmie_before: bool,
    written_at: u64,
    rwwsb: bool,
    /// Whether the chip's memory has the Read-While-Write section closed.
    closed: bool,
    armed: Option<Armed>,
    /// The cycle in which SPMEN last cleared. The interrupt is requested from
    /// the next.
    cleared_at: u64,
    /// The cycle of the last LPM that read a row, and the row, for when the
    /// core does the LPM again with the answer.
    read: Option<(u64, Row)>,
    /// The edge of the last write of SPMCSR that asked an LPM to read a row,
    /// and the row, until an LPM or SPM takes it.
    reading: Option<(u64, Row)>,
    /// The words of the temporary page buffer that were written.
    buffer: Vec<Option<u16>>,
    /// The writes of the EEPROM when the buffer was last looked at.
    eeprom_writes: u32,
    /// The operation an SPM started, for the function to see through.
    started: Option<Operation>,
    /// The operation under way.
    busy: Option<Operation>,
    /// The time that it takes.
    programming: Programming,
    /// A reset came while the flash was busy.
    reset_while_busy: bool,
}

pub type Spm = Async<Regs>;

/// SPMCSR where a device has it, for `flash`, whose pages take `duration` to
/// erase or write.
pub fn placed(layout: Layout, flash: Flash, duration: Time) -> Spm {
    assert!(flash.page_words.is_power_of_two(), "pages of {} words", flash.page_words);
    let regs = Regs {
        layout,
        flash,
        duration,
        spmie: false,
        spmie_before: false,
        written_at: 0,
        rwwsb: false,
        closed: false,
        armed: None,
        cleared_at: 0,
        read: None,
        reading: None,
        buffer: vec![None; flash.page_words as usize],
        eeprom_writes: 0,
        started: None,
        busy: None,
        programming: Programming::new(Time::ZERO, Time::ZERO, Trim::default()),
        reset_while_busy: false,
    };
    Async::new(regs, behaviour)
}

/// Keep the Read-While-Write section closed while RWWSB is set, see each
/// erase or write through, and wake as SPMEN clears, for the interrupt.
async fn behaviour(cx: Cx<Regs>) {
    if cx.regs(|regs| regs.reset_while_busy) {
        return cx.fault(PeripheralFault::Unmodelled {
            what: "a reset while a page erase or write is under way",
        });
    }
    loop {
        cx.access(Regs::close_or_open);
        if let Some(operation) = cx.regs(|regs| regs.started.take()) {
            run(&cx, operation).await;
            continue;
        }
        let clears = cx.regs(|regs| regs.armed.map(|armed| armed.until + 1));
        let clears = clears.filter(|&cycle| cycle > cx.now()).map(|cycle| cx.until(cycle));
        first(std::iter::once(cx.written()).chain(clears)).await;
        cx.access(|regs, bus| regs.expire(bus.cycle));
    }
}

/// See an erase or a write through: it ends tSPM after it started.
async fn run(cx: &Cx<Regs>, operation: Operation) {
    cx.access(|regs, bus| {
        let trim = bus.shared::<Shared>().rc;
        report_too_fast(trim, "a page erase or write", bus);
        regs.programming = Programming::new(bus.time(), regs.duration, trim);
    });
    until_programmed(cx, |regs| &mut regs.programming).await;
    cx.access(|regs, bus| regs.finish(&operation, bus));
}

impl Regs {
    /// Have the chip's memory close the Read-While-Write section while RWWSB
    /// is set, and open it again once it is clear.
    fn close_or_open(&mut self, cx: &mut BusCx) {
        if self.closed != self.rwwsb {
            self.closed = self.rwwsb;
            let request =
                if self.closed { MemoryRequest::Close(0) } else { MemoryRequest::Open(0) };
            cx.memory(request);
        }
    }

    /// The command that an SPM at `cycle` takes, if one waits for it.
    fn armed_at(&self, cycle: u64) -> Option<Armed> {
        self.armed.filter(|armed| (armed.from..=armed.until).contains(&cycle))
    }

    /// What an LPM that starts at `cycle` reads instead of the flash, if a
    /// write of SPMCSR asked for it, or what it faults with where that is not
    /// known.
    pub fn row_at(&self, cycle: u64) -> Result<Option<Row>, &'static str> {
        if let Some((_, row)) = self.read.filter(|&(at, _)| at == cycle) {
            return Ok(Some(row));
        }
        let Some((from, row)) = self.reading else {
            return Ok(None);
        };
        let window = match self.flash.sections {
            Sections::Two { .. } => READ_WINDOW,
            Sections::One { .. } => ONE_READ_WINDOW,
        };
        if cycle <= from + window {
            Ok(Some(row))
        } else if cycle <= from + window + UNMEASURED {
            Err(match self.flash.sections {
                Sections::Two { .. } => UNMEASURED_READ,
                Sections::One { .. } => LATE_READ,
            })
        } else {
            Ok(None)
        }
    }

    /// Whether an SPM at `cycle` that is enabled would erase or
    /// write a page, for the chip to check the boot lock bits first.
    pub fn writes_at(&self, cycle: u64) -> bool {
        self.armed_at(cycle).is_some_and(|armed| matches!(armed.bits, ERASE | WRITE))
    }

    /// Forget a command whose cycles are over by `cycle`.
    fn expire(&mut self, cycle: u64) {
        if let Some(armed) = self.armed.filter(|armed| cycle > armed.until) {
            self.armed = None;
            self.cleared_at = armed.until;
        }
    }

    /// Whether SPMIE is set at the edge `cycle`.
    fn spmie(&self, cycle: u64) -> bool {
        if cycle > self.written_at { self.spmie } else { self.spmie_before }
    }

    fn spmcsr_read(&self, cycle: u64) -> u8 {
        let bit = |set: bool, bit: u8| if set { bit } else { 0 };
        let armed = self.armed_at(cycle).map_or(0, |armed| armed.bits);
        let busy = self.busy.as_ref().map_or(0, |operation| operation.bit() | SPMEN);
        bit(self.spmie, SPMIE) | bit(self.rwwsb, RWWSB) | armed | busy
    }

    fn spmcsr_write(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.armed_at(cx.cycle).is_some() {
            return Err(PeripheralFault::Undefined {
                what: "a write of SPMCSR while a command waits for its SPM",
            });
        }
        self.expire(cx.cycle);
        self.spmie_before = self.spmie(cx.cycle);
        self.written_at = cx.cycle;
        let one = matches!(self.flash.sections, Sections::One { .. });
        let has_rsig = !matches!(self.flash.sections, Sections::One { has_rsig: false });
        self.spmie = value & SPMIE != 0 && !one;
        let bits = value & !(SPMIE | RWWSB);
        self.reading = None;
        if one && !cx.shared::<Shared>().eeprom_busy {
            if !has_rsig && bits & SIGRD != 0 {
                return Err(PeripheralFault::Undefined {
                    what: "a write of a reserved bit of SPMCSR",
                });
            }
            // DS40002307A section 16.9.1: "Writing any other combination than
            // "10001", "01001", "00101", "00011" or "00001" in the lower five
            // bits will have no effect." But it also has a write of CTPB clear
            // the buffer, without a condition. Doc8246B section 19.7.1 has
            // both.
            let ignores = self.flash.ignores_other_commands;
            if ignores && bits & RWWSRE != 0 && bits != ENABLE_RWW {
                return Err(PeripheralFault::Undefined {
                    what: "a write of SPMCSR with CTPB and not SPMEN alone",
                });
            }
            if !ignores && bits & SPMEN != 0 && !COMMANDS.contains(&bits) {
                return Err(PeripheralFault::Undefined {
                    what: "a write of SPMCSR with SPMEN and more than one command",
                });
            }
            if bits & RWWSRE != 0 {
                self.buffer.fill(None);
            }
        }
        if COMMANDS.contains(&bits) && !cx.shared::<Shared>().eeprom_busy {
            self.armed = Some(Armed { bits, from: cx.cycle, until: cx.cycle + WINDOW });
            self.reading = match bits {
                LOCK => Some((cx.cycle, Row::FusesAndLocks)),
                SIGNATURE => Some((cx.cycle, Row::Signature)),
                _ => None,
            };
        }
        Ok(())
    }

    /// An SPM at `cx.cycle`, of the word `data` to the byte address `z`.
    fn spm(
        &mut self,
        z: u32,
        data: u16,
        enabled: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(armed) = self.armed_at(cx.cycle).filter(|_| enabled) else {
            return Ok(());
        };
        (self.armed, self.reading) = (None, None);
        self.cleared_at = cx.cycle;
        let eeprom_writes = cx.shared::<Shared>().eeprom_writes;
        if self.eeprom_writes != eeprom_writes {
            self.eeprom_writes = eeprom_writes;
            if !self.flash.buffer_survives_eeprom_write {
                self.buffer.fill(None);
            }
        }
        let busy = self.busy.is_some();
        let word = z / 2 % self.flash.words;
        let page = word / self.flash.page_words;
        match (armed.bits, self.flash.sections) {
            (LOCK | SIGNATURE, Sections::One { .. }) => {
                return Err(PeripheralFault::Undefined {
                    what: "an SPM after a write of SPMCSR with RFLB or RSIG",
                });
            }
            // The write of CTPB has cleared the buffer.
            (ENABLE_RWW, Sections::One { .. }) => return Ok(()),
            _ => {}
        }
        match armed.bits {
            SIGNATURE => return Ok(()),
            ENABLE_RWW if busy => return Ok(()),
            _ if busy => {
                return Err(PeripheralFault::Undefined {
                    what: "an SPM while a page erase or write is under way",
                });
            }
            LOAD => {
                let slot = &mut self.buffer[(word % self.flash.page_words) as usize];
                if slot.is_some() {
                    return Err(PeripheralFault::Undefined {
                        what: "a second write of a word of the temporary page buffer",
                    });
                }
                *slot = Some(data);
                self.rwwsb = false;
            }
            ENABLE_RWW => {
                self.rwwsb = false;
                self.buffer.fill(None);
            }
            ERASE => {
                let page = page - page % self.flash.erase_pages;
                self.start(Operation::Erase { page }, cx)?;
            }
            WRITE => self.page_write(z, cx)?,
            LOCK if cx.shared::<Shared>().eeprom_ready_enabled => {
                return Err(PeripheralFault::Unmodelled {
                    what: "a write of the lock bits with the EEPROM Ready interrupt enabled",
                });
            }
            LOCK => {
                let Sections::Two { lock_bits, .. } = self.flash.sections else {
                    unreachable!("such an SPM faults above");
                };
                let bits = data as u8 | !lock_bits;
                self.start(Operation::Lock { bits }, cx)?;
            }
            bits => unreachable!("not a command: {bits:#04x}"),
        }
        cx.core_halt(ACTING);
        Ok(())
    }

    /// Start the write of the temporary page buffer to the page at the byte
    /// address `z`.
    fn page_write(&mut self, z: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Flash { page_words, words, .. } = self.flash;
        if !z.is_multiple_of(page_words * 2) {
            return Err(PeripheralFault::Undefined {
                what: "a page write with Z not zero below the page",
            });
        }
        if z / 2 >= words {
            return Err(PeripheralFault::Undefined {
                what: "a page write with Z beyond the flash",
            });
        }
        let words = self.buffer.iter().map(|word| word.unwrap_or(0xFFFF)).collect();
        self.start(Operation::Write { page: z / 2 / page_words, words }, cx)?;
        self.buffer.fill(None);
        Ok(())
    }

    /// Whether the page `page` is in the No Read-While-Write section.
    fn in_nrww(&self, page: u32) -> bool {
        page * self.flash.page_words >= self.flash.sections.rww_words()
    }

    /// Start an erase or a write of a page. One in the No Read-While-Write
    /// section halts the CPU until it is over: the SPM waits for it.
    /// Otherwise RWWSB is set.
    ///
    /// A write of the lock bits does neither: "When programming the Lock bits
    /// the entire Flash can be read during the operation" (section 29.6.7).
    fn start(&mut self, operation: Operation, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match operation.page() {
            Some(page) if self.in_nrww(page) => cx.defer()?,
            Some(_) => self.rwwsb = true,
            None => {}
        }
        cx.shared_mut::<Shared>().flash_busy = true;
        self.busy = Some(operation.clone());
        self.started = Some(operation);
        Ok(())
    }

    /// An operation is over: change the flash, or the lock bits, which the
    /// chip's memory has at [`LOCK_ADDRESS`].
    fn finish(&mut self, operation: &Operation, cx: &mut BusCx) {
        let bytes = self.flash.page_words * 2;
        cx.memory(match operation {
            Operation::Erase { page } => {
                let len = bytes * self.flash.erase_pages;
                MemoryRequest::Erase { addr: page * bytes, len }
            }
            Operation::Write { page, words } => {
                let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
                MemoryRequest::Program { addr: page * bytes, data }
            }
            Operation::Lock { bits } => {
                MemoryRequest::Program { addr: LOCK_ADDRESS, data: vec![*bits] }
            }
        });
        if operation.page().is_some_and(|page| self.in_nrww(page)) {
            cx.answer(Ok(0));
        }
        cx.shared_mut::<Shared>().flash_busy = false;
        self.busy = None;
        self.cleared_at = cx.cycle;
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        debug_assert_eq!(self.layout.model(addr as u16), SPMCSR);
        Ok(self.spmcsr_read(cx.cycle).into())
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        debug_assert_eq!(self.layout.model(addr as u16), SPMCSR);
        self.spmcsr_write(value as u8, cx)
    }
}

impl Registers for Regs {
    /// SPM Ready, while SPMIE is set and SPMEN clear, from the cycle after
    /// SPMEN cleared.
    fn interrupts(&self, cycle: u64) -> u64 {
        let Sections::Two { vector, .. } = self.flash.sections else {
            return 0;
        };
        let spmen = self.armed_at(cycle).is_some() || self.busy.is_some();
        let ready = self.spmie(cycle) && !spmen && cycle > self.cleared_at;
        u64::from(ready) << vector
    }

    /// An SPM, or an LPM that read the fuses, lock bits or signature. That
    /// clears SPMEN and the command's bit: they "auto-clear upon completion
    /// of reading" (sections 29.6.9 and 29.6.10).
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let [z, data] = signal.data;
        if signal.number == read().number {
            let row = self.row_at(cx.cycle).ok().flatten().expect("the LPM reads a row");
            self.read = Some((cx.cycle, row));
            (self.armed, self.reading) = (None, None);
            self.cleared_at = cx.cycle;
            return Ok(());
        }
        self.spm(z, data as u16, data >> 16 != 0, cx)
    }

    /// SPMCSR clears, and the temporary page buffer is erased (section
    /// 29.6.2). The flash's state is what the reset leaves to the memory.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        let (closed, reset_while_busy) = (self.closed, self.busy.is_some());
        self.clone_from(initial);
        (self.closed, self.reset_while_busy) = (closed, reset_while_busy);
    }
}

#[cfg(test)]
mod tests;
