//! The flash memory interface, FLASH, which programs the flash program
//! memory and the data EEPROM. RM0016 rev 14, chapter 4.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the
//! registers are [`Regs`], and the function times each operation and then
//! writes the memory, as a bus master does.
//!
//! # Write protection
//!
//! After reset both memories are write protected. Writing the MASS keys
//! 0x56 and 0xAE to FLASH_PUKR unlocks the program memory and sets PUL, and
//! 0xAE and 0x56 to FLASH_DUKR unlocks the data EEPROM and sets DUL
//! (section 4.5.2). A wrong first key to FLASH_PUKR, or a wrong second key
//! to either, locks the register until reset, and later writes to it do
//! nothing. A wrong first key to FLASH_DUKR leaves it ready for the first
//! key again. Clearing PUL or DUL protects the memory again, and the keys
//! unlock it again. A write to a protected memory sets WR_PG_DIS and
//! changes nothing (section 4.6.2).
//!
//! # Programming
//!
//! The core writes a byte to the memory's address, and the byte is
//! programmed (section 4.6.2). With WPRG set in FLASH_CR2 and NWPRG clear
//! in FLASH_NCR2, the four bytes of a word are written in order from its
//! first, and the word is programmed after the fourth (section 4.6.3). Then
//! EOP is set, and WPRG is cleared and NWPRG set. EOP or WR_PG_DIS requests
//! the interrupt with IE set in FLASH_CR1, from the cycle after it, and a
//! read of FLASH_IAPSR clears both. HVOFF is clear while the memory is
//! programmed.
//!
//! Programming takes tprog, 6 ms typical, and a byte half that if its word
//! is erased, all 0x00, and FIX in FLASH_CR1 is clear (section 4.8.1, and
//! table 37 of DS6120 rev 15 or 36 of DS7147 rev 10, DS5855 rev 16 and
//! DS5839 rev 13). The core stalls for that time, unless the chip can read
//! while it writes the data EEPROM, which the medium and high density
//! chips can (section 4.6.1, DS5855 rev 16 and DS5839 rev 13 section 4.5).
//! Then an access to FLASH_CR1 or FLASH_CR2 stalls the core until the end.
// TODO: measure on hardware: the programming times, which the model takes as
// the datasheets' typical ones; whether word programming of an erased word
// is faster, as section 4.6.2 says only of bytes; and whether HVOFF reads 1
// after reset, as RM0016 rev 14 section 4.8.8 says, or 0, as the datasheets'
// register maps say.
//!
//! The option bytes are as shipped: no user boot code area, so FLASH_FPR
//! reads 0x00 and FLASH_NFPR 0xFF (section 4.8.4).
//!
//! Not modelled, and a fault: block programming and erasing (PRG, FPRG and
//! ERASE), programming with FLASH_CR2 and FLASH_NCR2 not complementary, a
//! word written out of order, writing either memory while one is being
//! programmed, reading the data EEPROM then (see [`crate::chip`]), reserved
//! bits, and accesses wider than a byte. A reset while a memory is
//! programmed leaves it as it was, which the hardware need not.

use std::ops::Range;

use microsim_core::Fault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, Size};
use microsim_core::sim::{Time, first};

use crate::description::ModelledRegister;

const CR1: u32 = 0x00;
const CR2: u32 = 0x01;
const NCR2: u32 = 0x02;
const FPR: u32 = 0x03;
const NFPR: u32 = 0x04;
const IAPSR: u32 = 0x05;
const PUKR: u32 = 0x08;
const DUKR: u32 = 0x0A;

/// The registers the model implements. RM0016 rev 14 table 7. FLASH_IAPSR
/// resets to 0x40 there and in section 4.8.8, with HVOFF set, and to 0x00
/// in the register maps of DS6120 rev 15, DS7147 rev 10, DS5855 rev 16 and
/// DS5839 rev 13.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: CR1, reset: Some(0x00) },
    ModelledRegister { name: "CR2", offset: CR2, reset: Some(0x00) },
    ModelledRegister { name: "NCR2", offset: NCR2, reset: Some(0xFF) },
    ModelledRegister { name: "FPR", offset: FPR, reset: Some(0x00) },
    ModelledRegister { name: "NFPR", offset: NFPR, reset: Some(0xFF) },
    ModelledRegister { name: "IAPSR", offset: IAPSR, reset: Some(0x40) },
    ModelledRegister { name: "PUKR", offset: PUKR, reset: Some(0x00) },
    ModelledRegister { name: "DUKR", offset: DUKR, reset: Some(0x00) },
];

// FLASH_CR1's bits. Section 4.8.1.
const HALT: u8 = 1 << 3;
const AHALT: u8 = 1 << 2;
const IE: u8 = 1 << 1;
const FIX: u8 = 1 << 0;
// FLASH_CR2's bits, and FLASH_NCR2's complements. Section 4.8.2.
const OPT: u8 = 1 << 7;
const WPRG: u8 = 1 << 6;
const ERASE: u8 = 1 << 5;
const FPRG: u8 = 1 << 4;
const PRG: u8 = 1 << 0;
const MODES: u8 = WPRG | ERASE | FPRG | PRG;
// FLASH_IAPSR's bits. Section 4.8.8.
const HVOFF: u8 = 1 << 6;
const DUL: u8 = 1 << 3;
const EOP: u8 = 1 << 2;
const PUL: u8 = 1 << 1;
const WR_PG_DIS: u8 = 1 << 0;

/// The MASS keys of the program memory, and of the data EEPROM, in the
/// order they are written. Section 4.5.2.
const PROGRAM_KEYS: [u8; 2] = [0x56, 0xAE];
const DATA_KEYS: [u8; 2] = [0xAE, 0x56];

/// tprog, typical: a byte, a word or a block, erase included. DS6120 rev
/// 15 table 37, DS5855 rev 16 table 36.
const TPROG: Time = Time::from_ms(6);

/// Half tprog, for a byte whose word is erased. Section 4.8.1, FIX.
const FAST: Time = Time::from_ms(3);

/// The density of the chip, which a variant of the kind file names.
/// Section 4.4.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Density {
    /// The STM8S003 and STM8S103, without read-while-write (DS6120 rev 15
    /// table 2, note 1, and DS7147 rev 10 table 2, note 1).
    Low,
    /// The STM8S105, with it (DS5855 rev 16 section 4.5).
    Medium,
    /// The STM8S207, with it (DS5839 rev 13 section 4.5).
    High,
}

impl Density {
    /// The density the variant `variant` names.
    pub fn of(variant: Option<&str>) -> Option<Density> {
        match variant? {
            "low_density" => Some(Density::Low),
            "medium_density" => Some(Density::Medium),
            "high_density" => Some(Density::High),
            _ => None,
        }
    }

    /// Whether the core runs while the data EEPROM is programmed. Section
    /// 4.6.1.
    fn read_while_write(self) -> bool {
        self != Density::Low
    }
}

/// The memories the FLASH programs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Area {
    Program,
    Data,
}

/// Where a MASS key register is in its sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Keys {
    /// The next write is compared with the first key.
    First,
    /// The first key was right, and the next write is compared with the
    /// second.
    Second,
    /// A key was wrong: writes do nothing until reset.
    Locked,
}

/// A write that is to be programmed.
#[derive(Clone, Debug)]
struct Operation {
    /// The bytes, each with its address.
    bytes: Vec<(u32, u8)>,
    /// A word, rather than a byte.
    word: bool,
    /// FIX was set.
    fix: bool,
}

/// An access that waits for programming to end.
#[derive(Clone, Copy, Debug)]
enum Waiting {
    /// The write to the memory being programmed.
    Memory,
    /// A read of a register.
    Read(u32),
    /// A write of a register.
    Write(u32, u8),
}

/// The registers, and the operation under way.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    irq: u32,
    density: Density,
    program: Range<u32>,
    data: Range<u32>,
    cr1: u8,
    cr2: u8,
    ncr2: u8,
    /// FLASH_IAPSR without HVOFF, which `busy` gives.
    iapsr: u8,
    pukr: Keys,
    dukr: Keys,
    /// The bytes of a word written so far.
    word: Vec<(u32, u8)>,
    /// A write that is to be timed and programmed.
    operation: Option<Operation>,
    /// The memory being programmed.
    busy: Option<Area>,
    /// The access that waits for the end.
    waiting: Option<Waiting>,
    /// The cycle at which EOP or WR_PG_DIS was last set.
    raised_at: u64,
}

pub type Flash = Async<Regs>;

/// The FLASH at `base` of a chip of `density`, requesting IRQ `irq`, which
/// programs the program memory at `program` and the data EEPROM at `data`.
pub fn new(base: u32, density: Density, irq: u32, program: Range<u32>, data: Range<u32>) -> Flash {
    let regs = Regs {
        base,
        irq,
        density,
        program,
        data,
        cr1: 0,
        cr2: 0,
        ncr2: 0xFF,
        iapsr: 0,
        pukr: Keys::First,
        dukr: Keys::First,
        word: Vec::new(),
        operation: None,
        busy: None,
        waiting: None,
        raised_at: 0,
    };
    Async::new(regs, behaviour)
}

/// Program each write: time it, wait for the time, write the memory, and
/// answer the access that waits for the end.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let Some(operation) = cx.regs(|regs| regs.operation.take()) else {
            cx.written().await;
            continue;
        };
        let &(addr, _) = operation.bytes.first().expect("an operation programs bytes");
        // Section 4.6.2: "If the word (4 bytes) containing the byte to be
        // programmed is not empty, the whole word is automatically erased
        // before the program operation."
        let mut erased = true;
        if !operation.word && !operation.fix {
            for addr in addr & !3..(addr & !3) + 4 {
                let byte = cx.bus_read(addr, Size::Byte).await;
                erased &= byte.expect("the FLASH reads its own memories") == 0;
            }
        }
        // Section 4.8.1, FIX: "Standard programming time of (1/2 tprog) if
        // the memory is already erased and tprog otherwise."
        let fast = erased && !operation.word && !operation.fix;
        let time = if fast { FAST } else { TPROG };
        let end = cx.access(|_, bus| bus.clock.time_of_edge(bus.cycle) + time);
        loop {
            let cycle = cx.nets(|_, clock| clock.edge_at_or_after(end));
            if cx.now() >= cycle {
                break;
            }
            first([cx.until(cycle), cx.clock_changed()]).await;
        }
        for (addr, value) in operation.bytes {
            let written = cx.bus_write(addr, Size::Byte, value.into()).await;
            written.expect("the FLASH writes its own memories");
        }
        let answer = cx.access(|regs, bus| regs.finish(bus));
        if let Some(answer) = answer {
            let access = cx.deferred().await;
            cx.answer(access, answer);
        }
    }
}

impl Regs {
    /// Whether the data EEPROM is being programmed, which it cannot be read
    /// while (section 4.6.1).
    pub fn programming_data(&self) -> bool {
        self.busy == Some(Area::Data)
    }

    /// The end of programming at `cx.cycle`: EOP is set, and so are WPRG
    /// and NWPRG back. The answer to the access that waits for it.
    fn finish(&mut self, cx: &mut BusCx) -> Option<Result<u32, Fault>> {
        self.busy = None;
        self.cr2 &= !WPRG;
        self.ncr2 |= WPRG;
        self.raise(EOP, cx.cycle);
        Some(match self.waiting.take()? {
            Waiting::Memory => Ok(0),
            Waiting::Read(offset) => self.read_register(offset).map(u32::from),
            Waiting::Write(offset, value) => self.write_register(offset, value).map(|()| 0),
        })
    }

    fn raise(&mut self, flag: u8, cycle: u64) {
        self.iapsr |= flag;
        self.raised_at = cycle;
    }

    /// The memory that has `addr`, if one does.
    fn area(&self, addr: u32) -> Option<Area> {
        match addr {
            _ if self.program.contains(&addr) => Some(Area::Program),
            _ if self.data.contains(&addr) => Some(Area::Data),
            _ => None,
        }
    }

    /// Take a MASS key written to the register `keys` is the sequence of,
    /// with `unlock` the flag it sets. A wrong first key locks the register
    /// if `strict`.
    fn key(keys: &mut Keys, value: u8, expected: [u8; 2], strict: bool) -> bool {
        let (next, unlocked) = match *keys {
            Keys::First if value == expected[0] => (Keys::Second, false),
            Keys::First if strict => (Keys::Locked, false),
            Keys::First => (Keys::First, false),
            Keys::Second if value == expected[1] => (Keys::First, true),
            Keys::Second | Keys::Locked => (Keys::Locked, false),
        };
        *keys = next;
        unlocked
    }

    /// Whether FLASH_CR2 and FLASH_NCR2 select the same mode, and which.
    fn mode(&self) -> Result<u8, Fault> {
        let mode = self.cr2 & MODES;
        if mode != !self.ncr2 & MODES {
            return Err(Fault::Unmodelled {
                what: "programming with FLASH_CR2 and FLASH_NCR2 not complementary",
            });
        }
        Ok(mode)
    }

    /// A write of `value` to `addr` in `area`, the memory: program it.
    fn write_memory(
        &mut self,
        area: Area,
        addr: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), Fault> {
        if self.busy.is_some() {
            return Err(Fault::Unmodelled {
                what: "a write to the flash or data EEPROM while one is being programmed",
            });
        }
        let mode = self.mode()?;
        if mode & (ERASE | FPRG | PRG) != 0 {
            return Err(Fault::Unmodelled {
                what: "block programming and erasing of the flash (PRG, FPRG and ERASE)",
            });
        }
        let unlocked = match area {
            Area::Program => PUL,
            Area::Data => DUL,
        };
        if self.iapsr & unlocked == 0 {
            // Section 4.6.2: "WR_PG_DIS is set when the software has tried
            // to write to a protected page. In this case, the write
            // procedure is not performed."
            self.raise(WR_PG_DIS, cx.cycle);
            return Ok(());
        }
        let bytes = if mode & WPRG != 0 {
            // Section 4.6.3: "the 4 bytes of the word to be programmed must
            // be loaded starting with the first address."
            let next = self.word.last().map_or(addr & !3, |&(last, _)| last + 1);
            if addr != next {
                return Err(Fault::Unmodelled {
                    what: "a word of the flash written other than in order from its first byte",
                });
            }
            self.word.push((addr, value));
            if self.word.len() < 4 {
                return Ok(());
            }
            std::mem::take(&mut self.word)
        } else {
            vec![(addr, value)]
        };
        // Sections 4.6.2 and 4.6.3: the application stops while the program
        // memory is programmed, and while the data EEPROM is without
        // read-while-write.
        if area == Area::Program || !self.density.read_while_write() {
            cx.defer()?;
            self.waiting = Some(Waiting::Memory);
        }
        // Section 4.8.8, EOP: "cleared ... when a new write/erase operation
        // starts".
        self.iapsr &= !EOP;
        self.busy = Some(area);
        let (word, fix) = (mode & WPRG != 0, self.cr1 & FIX != 0);
        self.operation = Some(Operation { bytes, word, fix });
        Ok(())
    }

    /// Whether an access to the register at `offset` waits for the end of
    /// programming: "Any access to Flash control registers FLASH_CR1 and
    /// FLASH_CR2 while writing to the memory stalls the CPU" (section
    /// 4.6.1).
    fn stalls(&self, offset: u32) -> bool {
        self.busy.is_some() && matches!(offset, CR1 | CR2)
    }

    fn reserved(value: u8, bits: u8) -> Result<(), Fault> {
        match value & !bits {
            0 => Ok(()),
            _ => Err(Fault::Unmodelled { what: "setting a reserved bit of the FLASH" }),
        }
    }

    fn write_register(&mut self, offset: u32, value: u8) -> Result<(), Fault> {
        match offset {
            CR1 => {
                Regs::reserved(value, HALT | AHALT | IE | FIX)?;
                self.cr1 = value;
            }
            CR2 => {
                Regs::reserved(value, OPT | MODES)?;
                self.cr2 = value;
            }
            // Bits 3:1 are reserved and read as 1, the reset value.
            NCR2 => self.ncr2 = value | !(OPT | MODES),
            // Read-only, from the option bytes.
            FPR | NFPR => {}
            // DUL and PUL are rc_w0: writing 0 clears them. EOP and
            // WR_PG_DIS clear when read, and HVOFF is read-only.
            IAPSR => self.iapsr &= value | !(DUL | PUL),
            PUKR => {
                if Regs::key(&mut self.pukr, value, PROGRAM_KEYS, true) {
                    self.iapsr |= PUL;
                }
            }
            DUKR => {
                if Regs::key(&mut self.dukr, value, DATA_KEYS, false) {
                    self.iapsr |= DUL;
                }
            }
            _ => return Err(Fault::BadDataAddress { addr: self.base + offset }),
        }
        Ok(())
    }

    fn read_register(&mut self, offset: u32) -> Result<u8, Fault> {
        Ok(match offset {
            CR1 => self.cr1,
            CR2 => self.cr2,
            NCR2 => self.ncr2,
            FPR => 0x00,
            NFPR => 0xFF,
            IAPSR => {
                let hvoff = if self.busy.is_none() { HVOFF } else { 0 };
                let value = self.iapsr | hvoff;
                self.iapsr &= !(EOP | WR_PG_DIS);
                value
            }
            // "It returns 0x00 when read" (sections 4.8.6 and 4.8.7).
            PUKR | DUKR => 0x00,
            _ => return Err(Fault::BadDataAddress { addr: self.base + offset }),
        })
    }
}

/// What an access wider than a byte faults with.
const WIDE: &str = "an access to the FLASH wider than a byte";

impl Registers for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        if size != Size::Byte {
            return Err(Fault::Unmodelled { what: WIDE });
        }
        // The core reads the memories directly.
        let offset = addr.checked_sub(self.base).ok_or(Fault::BadDataAddress { addr })?;
        if self.stalls(offset) {
            cx.defer()?;
            self.waiting = Some(Waiting::Read(offset));
            return Ok(0);
        }
        self.read_register(offset).map(u32::from)
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        if size != Size::Byte {
            return Err(Fault::Unmodelled { what: WIDE });
        }
        if let Some(area) = self.area(addr) {
            return self.write_memory(area, addr, value as u8, cx);
        }
        let offset = addr - self.base;
        if self.stalls(offset) {
            cx.defer()?;
            self.waiting = Some(Waiting::Write(offset, value as u8));
            return Ok(());
        }
        self.write_register(offset, value as u8)
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            self.cr1 & IE != 0 && self.iapsr & (EOP | WR_PG_DIS) != 0 && self.raised_at < cycle;
        if requested { 1 << self.irq } else { 0 }
    }
}

#[cfg(test)]
mod tests;
