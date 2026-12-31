//! The flash interface: reference manual V1.9 chapter 16.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], which take the writes to the flash too, and the function runs
//! each operation. It has the flash closed meanwhile: an access of the core
//! waits until the operation is over. The manual does not say so, but ch32fun's
//! flashtest has it that waiting for BSY is "only needed if running from RAM".
// TODO: measure on hardware that the core waits, and for how long.
//!
//! # Reading
//!
//! FLASH_ACTLR's LATENCY is 0 for a SYSCLK of up to 24 MHz and 1 for one of up
//! to 48 MHz (section 16.3.1). The manual only recommends these, but does not
//! say what a faster clock does, so one is a fault.
//!
//! The core does not wait for them: its cycles are not measured yet.
// TODO: measure on hardware what a wait state costs.
//!
//! # Programming and erasing
//!
//! The two keys in FLASH_KEYR unlock FLASH_CTLR (section 16.4.2), and LOCK
//! locks it again. A write to it while it is locked does nothing. The two in
//! FLASH_MODEKEYR unlock its fast modes (section 16.4.5), and FLOCK locks them.
//!
//! - With PG set, the core programs a half-word by writing it to the flash
//!   (section 16.4.3).
//! - STRT erases the 1 KB at FLASH_ADDR with PER set, all of the main flash
//!   with MER (section 16.4.4), and the page of 64 bytes at FLASH_ADDR with
//!   FTER (section 16.4.7).
//! - With FTPG set, BUFRST clears a buffer of 64 bytes. BUFLOAD loads the word
//!   that the core last wrote to the flash into it, and STRT programs the page
//!   at FLASH_ADDR with it (section 16.4.6).
//!
//! BSY is set until the operation is over, and then EOP. The times are those of
//! the datasheet V1.8, table 3-14. It has none for the erase of 1 KB, which
//! takes that of a page here, and no document has one for the buffer, whose
//! operations take [`BUFFER_CYCLES`].
//!
//! Hardware clears STRT, and here BUFRST and BUFLOAD too, as firmware sets them
//! for each operation.
// TODO: measure on hardware the times of the erase of 1 KB and of the buffer,
// and whether BUFRST and BUFLOAD clear.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - the option bytes, the read protection and the write protection
//!   (FLASH_OBKEYR, FLASH_OBR, FLASH_WPR, OBPG and OBER), and so WRPRTERR
//! - the switch to the boot loader (FLASH_BOOT_MODEKEYR and MODE)
//! - a wrong key, which is a bus error, and a key while what it unlocks is
//!   unlocked
//! - a write of another size than PG and FTPG take, which is a bus error for PG
//! - a write to a register while BSY is set, which section 16.4.3 prohibits
//! - programming flash that is not erased, of which the manual says nothing
//! - more than one mode at a time, an address in FLASH_ADDR that is not the
//!   first of what STRT erases or programs, and a page whose 16 words were not
//!   loaded in order from there, after a reset of the buffer
//! - a write to the flash in no mode, through its addresses from 0, or by a
//!   debugger or the DMA
//! - an operation with VDD below 2.8 V (table 3-14) or without the HSI, which
//!   "must be turned on" (section 16.2.2)
//! - a reset during an operation

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::{Time, first};
use microsim_stm32::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::rcc::word_check;

pub mod reg {
    pub const ACTLR: u32 = 0x00;
    pub const KEYR: u32 = 0x04;
    pub const STATR: u32 = 0x0C;
    pub const CTLR: u32 = 0x10;
    pub const ADDR: u32 = 0x14;
    pub const MODEKEYR: u32 = 0x24;
}

const LATENCY: u32 = 0b11;

/// KEY1 and KEY2, section 16.3.2.
pub const KEYS: [u32; 2] = [0x4567_0123, 0xCDEF_89AB];

// FLASH_STATR, section 16.3.4.
pub const BSY: u32 = 1 << 0;
pub const WRPRTERR: u32 = 1 << 4;
pub const EOP: u32 = 1 << 5;
const MODE: u32 = 1 << 14;
/// Its LOCK, which locks MODE.
const BOOT_LOCK: u32 = 1 << 15;

// FLASH_CTLR, section 16.3.5.
pub const PG: u32 = 1 << 0;
pub const PER: u32 = 1 << 1;
pub const MER: u32 = 1 << 2;
const OBPG: u32 = 1 << 4;
const OBER: u32 = 1 << 5;
pub const STRT: u32 = 1 << 6;
pub const LOCK: u32 = 1 << 7;
const OBWRE: u32 = 1 << 9;
pub const ERRIE: u32 = 1 << 10;
pub const EOPIE: u32 = 1 << 12;
pub const FLOCK: u32 = 1 << 15;
pub const FTPG: u32 = 1 << 16;
pub const FTER: u32 = 1 << 17;
pub const BUFLOAD: u32 = 1 << 18;
pub const BUFRST: u32 = 1 << 19;
/// The bits that select what an operation does.
const MODES: u32 = PG | PER | MER | FTPG | FTER;
/// The bits that start an operation.
const STARTS: u32 = STRT | BUFLOAD | BUFRST;
/// The bits that FLOCK locks.
const FAST: u32 = FTPG | FTER | BUFLOAD | BUFRST;
/// The bits that can only be set, but by the hardware.
const SET_ONLY: u32 = LOCK | FLOCK;
const CTLR_BITS: u32 = MODES | STARTS | SET_ONLY | OBPG | OBER | OBWRE | ERRIE | EOPIE;
const CTLR_RESET: u32 = LOCK | FLOCK;

/// The 1 KB that PER erases, section 16.2.1.
const SECTOR: u32 = 1024;
/// A page of the fast modes, table 16-1.
const PAGE: u32 = 64;

/// How long BUFRST and BUFLOAD take, in HCLK cycles. ch32fun's flashtest has it
/// that the first "takes about 6 clock cycles".
const BUFFER_CYCLES: u64 = 6;

/// Vprog, the least VDD for programming, in volts: datasheet V1.8 table 3-14.
const PROGRAMMING_MIN: f64 = 2.8;

/// The registers the model implements. The others are a fault.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACTLR", offset: reg::ACTLR, reset: Some(0) },
    ModelledRegister { name: "KEYR", offset: reg::KEYR, reset: None },
    ModelledRegister { name: "STATR", offset: reg::STATR, reset: Some(BOOT_LOCK) },
    ModelledRegister { name: "CTLR", offset: reg::CTLR, reset: Some(CTLR_RESET) },
    ModelledRegister { name: "ADDR", offset: reg::ADDR, reset: None },
    ModelledRegister { name: "MODEKEYR", offset: reg::MODEKEYR, reset: None },
];

/// Add the flash interface.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("FLASH has one interrupt") };
    let base = description.base;
    let regs = Regs {
        base,
        names: Names::new(description),
        irq,
        flash: chip.flash,
        times: Times {
            program: cx.time("tprog"),
            page_program: cx.time("tERASE_64"),
            page_erase: cx.time("tERASE"),
            all: cx.time("tME"),
        },
        ctlr: CTLR_RESET,
        eop: false,
        raised_at: 0,
        addr: None,
        first_key: false,
        first_fast_key: false,
        word: None,
        buffer: None,
        operation: None,
        busy: None,
        waiting: false,
        interrupted: false,
    };
    let last = base + description.size - 1;
    let id = cx.builder.peripheral(&description.name, base, last, Async::new(regs, behaviour));
    cx.builder.programs(id, "flash");
}

/// Refuse a SYSCLK of `hz` with `latency` wait states, if it is too fast.
pub fn sysclk_check(hz: u64, latency: u32) -> Result<(), PeripheralFault> {
    let max = if latency == 0 { 24_000_000 } else { 48_000_000 };
    if hz <= max {
        return Ok(());
    }
    refused("a SYSCLK above what FLASH_ACTLR LATENCY is for, at which flash reads may fail")
}

/// It runs the operations that the registers start.
async fn behaviour(cx: Cx<Regs>) {
    if cx.regs(|regs| regs.interrupted) {
        cx.fault(PeripheralFault::Undefined {
            what: "the flash's contents after a reset during a program or erase operation",
        });
    }
    loop {
        if let Some(operation) = cx.regs(|regs| regs.operation.take()) {
            run(&cx, operation).await;
            continue;
        }
        // EOP requests the interrupt from the cycle after it rose.
        let request = cx.regs(|regs| regs.raised_at + 1);
        let request = (request > cx.now()).then(|| cx.until(request));
        first(std::iter::once(cx.written()).chain(request)).await;
    }
}

/// Run `operation`, with the flash closed, and answer the access that waited
/// for its end.
async fn run(cx: &Cx<Regs>, operation: Operation) {
    if let Operation::Program { addr, ref data } = operation {
        for word in (addr & !3..addr + data.len() as u32).step_by(4) {
            let old = cx.bus_read(word, Size::Word).await.expect("the flash is open").to_le_bytes();
            let programmed = (word..).zip(old).filter(|(at, _)| (addr..).contains(at));
            if programmed.take(data.len()).any(|(_, old)| old != 0xFF) {
                cx.fault(PeripheralFault::Undefined {
                    what: "programming flash that is not erased",
                });
                return;
            }
        }
    }
    let duration = cx.access(|regs, bus| {
        bus.memory(MemoryRequest::Close(regs.flash.0));
        regs.duration(&operation).map(|time| bus.clock.time_of_edge(bus.cycle) + time)
    });
    match duration {
        None => cx.clocks(BUFFER_CYCLES).await,
        Some(end) => loop {
            let cycle = cx.nets(|_, clock| clock.edge_at_or_after(end));
            if cx.now() >= cycle {
                break;
            }
            first([cx.until(cycle), cx.clock_changed()]).await;
        },
    }
    if let Err(fault) = cx.access(|regs, bus| regs.finish(operation, bus)) {
        cx.fault(fault);
        return;
    }
    if !cx.regs(|regs| std::mem::take(&mut regs.waiting)) {
        return;
    }
    let access = cx.deferred().await;
    let answer = if access.write.is_none() {
        Ok(cx.bus_read(access.addr, access.size).await.expect("the flash is open"))
    } else {
        cx.access(|regs, bus| regs.perform(&access, bus))
    };
    cx.answer(access, answer);
}

/// What the flash does while BSY is set.
#[derive(Clone, Debug)]
enum Operation {
    /// Program a half-word or a page.
    Program {
        addr: u32,
        data: Vec<u8>,
    },
    Erase {
        first: u32,
        len: u32,
    },
    BufferReset,
    BufferLoad,
}

/// How long the operations take: datasheet V1.8 table 3-14.
#[derive(Clone)]
struct Times {
    program: Time,
    /// tERASE_64, which the table calls the "page (64 bytes) programming time".
    page_program: Time,
    page_erase: Time,
    all: Time,
}

/// The buffer of a page, since its last reset.
#[derive(Clone, Default)]
struct Buffer {
    /// The address of the first word.
    first: u32,
    data: Vec<u8>,
}

/// The registers of FLASH.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    /// Where the main flash is, and its size.
    flash: (u32, u32),
    times: Times,
    /// FLASH_CTLR, without the bits of `busy`.
    ctlr: u32,
    eop: bool,
    /// The cycle at which EOP last rose.
    raised_at: u64,
    /// FLASH_ADDR, once it was written.
    addr: Option<u32>,
    /// The first key of the two in FLASH_KEYR was written.
    first_key: bool,
    /// The first key of the two in FLASH_MODEKEYR was written.
    first_fast_key: bool,
    /// The word that BUFLOAD loads, and its address.
    word: Option<(u32, u32)>,
    /// None before a reset of the buffer.
    buffer: Option<Buffer>,
    /// The operation that was started, until the function takes it.
    operation: Option<Operation>,
    /// The bit of FLASH_CTLR that started the operation under way, or none for
    /// a half-word's, while there is one.
    busy: Option<u32>,
    /// An access was deferred until the operation is over.
    waiting: bool,
    /// A reset came during an operation.
    interrupted: bool,
}

/// FLASH refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// FLASH refusing something whose outcome the documents leave open.
fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// Take a key of the two, of which `first` says whether the first was written.
/// Returns whether it completes them.
fn key_take(value: u32, first: &mut bool, wrong: &'static str) -> Result<bool, PeripheralFault> {
    let second = std::mem::replace(first, true);
    if value != KEYS[usize::from(second)] {
        return refused(wrong);
    }
    *first = !second;
    Ok(second)
}

impl Regs {
    /// Whether `addr` is in the main flash, or where it shows at 0.
    fn is_flash(&self, addr: u32) -> bool {
        let (start, size) = self.flash;
        addr < size || (start..start + size).contains(&addr)
    }

    // ---- operations ----

    /// How long `operation` takes, or None for [`BUFFER_CYCLES`].
    fn duration(&self, operation: &Operation) -> Option<Time> {
        Some(match operation {
            Operation::Program { data, .. } if data.len() == 2 => self.times.program,
            Operation::Program { .. } => self.times.page_program,
            Operation::Erase { len, .. } if *len == self.flash.1 => self.times.all,
            Operation::Erase { .. } => self.times.page_erase,
            Operation::BufferReset | Operation::BufferLoad => return None,
        })
    }

    /// Whether what a program or erase operation needs is there.
    fn supplies_check(&self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let rails = cx.shared::<Shared>().rails;
        let vdd = rails.and_then(|rails| cx.nets.voltage(rails.vcc, rails.gnd));
        if vdd.is_some_and(|vdd| vdd < PROGRAMMING_MIN) {
            return undefined("programming or erasing the flash with VDD below 2.8 V");
        }
        let now = cx.clock.time_of_edge(cx.cycle);
        if cx.shared::<Shared>().clocks.hsi_ready_at.is_none_or(|ready| now < ready) {
            return undefined("programming or erasing the flash without the HSI");
        }
        Ok(())
    }

    /// Start `operation`, which the bit `by` of FLASH_CTLR does, if any.
    fn start(&mut self, operation: Operation, by: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if matches!(operation, Operation::Program { .. } | Operation::Erase { .. }) {
            self.supplies_check(cx)?;
        }
        self.operation = Some(operation);
        self.busy = Some(by);
        Ok(())
    }

    /// An operation is over: change the memory, and open the flash again.
    fn finish(&mut self, operation: Operation, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match operation {
            Operation::Program { addr, data } => {
                self.supplies_check(cx)?;
                cx.memory(MemoryRequest::Program { addr, data });
            }
            Operation::Erase { first, len } => {
                self.supplies_check(cx)?;
                cx.memory(MemoryRequest::Erase { addr: first, len });
            }
            Operation::BufferReset | Operation::BufferLoad => {}
        }
        cx.memory(MemoryRequest::Open(self.flash.0));
        self.busy = None;
        self.eop = true;
        self.raised_at = cx.cycle;
        Ok(())
    }

    /// The core writes to the flash.
    fn flash_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if cx.outside() {
            return refused("a write to the flash by a debugger or the DMA");
        }
        if self.busy.is_some() {
            return refused("a write to the flash while FLASH_STATR's BSY is set");
        }
        if addr < self.flash.0 {
            return refused("a write to the flash through its addresses from 0");
        }
        match (self.ctlr & MODES, size) {
            (PG, Size::Half) => {
                let data = (value as u16).to_le_bytes().to_vec();
                self.start(Operation::Program { addr, data }, 0, cx)
            }
            (PG, _) => refused("programming other than a half-word, which is a bus error,"),
            (FTPG, Size::Word) => {
                if self.word.replace((addr, value)).is_some() {
                    return undefined("a second word for the flash's buffer before a BUFLOAD");
                }
                Ok(())
            }
            (FTPG, _) => undefined("fast programming other than a word"),
            _ => undefined("a write to the flash with neither PG nor FTPG alone set"),
        }
    }

    /// STRT is set in the mode `mode`: what it starts.
    fn started(&mut self, mode: u32) -> Result<Operation, PeripheralFault> {
        let (start, size) = self.flash;
        let len = match mode {
            MER => return Ok(Operation::Erase { first: start, len: size }),
            PER => SECTOR,
            FTER | FTPG => PAGE,
            _ => return undefined("FLASH_CTLR's STRT with none or several of its modes"),
        };
        let first = self
            .addr
            .filter(|addr| (start..start + size).contains(addr) && addr.is_multiple_of(len));
        let Some(first) = first else {
            return undefined(
                "FLASH_CTLR's STRT with FLASH_ADDR not at the start of a page of the main flash",
            );
        };
        if mode != FTPG {
            return Ok(Operation::Erase { first, len });
        }
        match self.buffer.take() {
            Some(Buffer { first: loaded, data }) if loaded == first && data.len() == 64 => {
                Ok(Operation::Program { addr: first, data })
            }
            _ => undefined("programming a page whose 64 bytes were not loaded into the buffer"),
        }
    }

    /// BUFLOAD is set: the word that was written goes into the buffer.
    fn buffer_load(&mut self) -> Result<(), PeripheralFault> {
        let Some((addr, value)) = self.word.take() else {
            return undefined("FLASH_CTLR's BUFLOAD without a word written to the flash");
        };
        let Some(buffer) = &mut self.buffer else {
            return undefined("loading the flash's buffer without a BUFRST before");
        };
        if buffer.data.is_empty() {
            buffer.first = addr;
        }
        if addr != buffer.first + buffer.data.len() as u32 || buffer.data.len() == 64 {
            return undefined("loading the flash's buffer with other than 16 consecutive words");
        }
        buffer.data.extend(value.to_le_bytes());
        Ok(())
    }

    // ---- registers ----

    fn actlr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !LATENCY != 0 {
            return refused("setting a reserved bit in FLASH_ACTLR");
        }
        if value > 1 {
            return refused("an invalid LATENCY in FLASH_ACTLR");
        }
        let shared = cx.shared_mut::<Shared>();
        sysclk_check(shared.clocks.hclk() * shared.hpre, value)?;
        shared.clocks.flash_latency_set(value)
    }

    /// Write FLASH_KEYR, section 16.4.2.
    fn key_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if self.ctlr & LOCK == 0 {
            return refused("a key in FLASH_KEYR while FLASH_CTLR is not locked");
        }
        let wrong = "a wrong key in FLASH_KEYR, which is a bus error,";
        if key_take(value, &mut self.first_key, wrong)? {
            self.ctlr &= !LOCK;
        }
        Ok(())
    }

    /// Write FLASH_MODEKEYR, section 16.4.5.
    fn fast_key_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if self.ctlr & FLOCK == 0 {
            return refused("a key in FLASH_MODEKEYR while the fast modes are not locked");
        }
        let wrong = "a wrong key in FLASH_MODEKEYR, which locks the fast modes until a reset,";
        if key_take(value, &mut self.first_fast_key, wrong)? {
            self.ctlr &= !FLOCK;
        }
        Ok(())
    }

    /// Write FLASH_STATR, section 16.3.4. MODE stays locked, as its keys have
    /// no model.
    fn statr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(BSY | WRPRTERR | EOP | MODE | BOOT_LOCK) != 0 {
            return refused("setting a reserved bit in FLASH_STATR");
        }
        if value & MODE != 0 {
            return refused("the switch to the boot loader (FLASH_STATR's MODE)");
        }
        if value & EOP != 0 {
            self.eop = false;
        }
        Ok(())
    }

    /// Write FLASH_CTLR, section 16.3.5. A write while it is locked does
    /// nothing.
    fn ctlr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.ctlr & LOCK != 0 {
            return Ok(());
        }
        if value & !CTLR_BITS != 0 {
            return refused("setting a reserved bit in FLASH_CTLR");
        }
        if value & (OBPG | OBER) != 0 {
            return refused("programming or erasing the option bytes (FLASH_CTLR's OBPG and OBER)");
        }
        let locks = (self.ctlr | value) & SET_ONLY;
        if locks & FLOCK != 0 && value & FAST != 0 {
            return undefined("a fast mode in FLASH_CTLR while FLOCK is set");
        }
        // Only its keys set OBWRE.
        self.ctlr = value & !(STARTS | OBWRE) | locks;
        let starts = value & STARTS;
        if starts != 0 && value & LOCK != 0 {
            return undefined("an operation in the write that locks FLASH_CTLR");
        }
        let mode = value & MODES;
        let operation = match starts {
            0 => return Ok(()),
            STRT => self.started(mode)?,
            BUFRST | BUFLOAD if mode != FTPG => {
                return undefined("FLASH_CTLR's BUFRST or BUFLOAD without FTPG alone");
            }
            BUFRST => {
                (self.buffer, self.word) = (Some(Buffer::default()), None);
                Operation::BufferReset
            }
            BUFLOAD => {
                self.buffer_load()?;
                Operation::BufferLoad
            }
            _ => return undefined("more than one of FLASH_CTLR's STRT, BUFRST and BUFLOAD"),
        };
        self.start(operation, starts, cx)
    }

    /// Leave an access of the core until the operation is over.
    fn defer(&mut self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        self.waiting = true;
        Ok(0)
    }

    /// The write that waited, now that the operation is over.
    fn perform(&mut self, access: &Deferred, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let value = access.write.expect("a write waited");
        self.write(access.addr, access.size, value, cx).map(|()| 0)
    }
}

impl MemoryMapped for Regs {
    /// The flash's memory answers itself, but not while an operation has it
    /// closed.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_flash(addr) {
            return self.defer(cx);
        }
        let offset = addr - self.base;
        let flag = |is_set, flag| if is_set { flag } else { 0 };
        let value = match offset & !3 {
            reg::ACTLR => cx.shared::<Shared>().clocks.flash_latency(),
            reg::STATR => BOOT_LOCK | flag(self.eop, EOP) | flag(self.busy.is_some(), BSY),
            reg::CTLR => self.ctlr | self.busy.unwrap_or(0),
            reg::KEYR | reg::ADDR | reg::MODEKEYR => {
                return undefined("reading a write-only register of FLASH");
            }
            offset => return Err(self.names.no_model(offset)),
        };
        word_check(size)?;
        Ok(value)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_flash(addr) {
            return self.flash_write(addr, size, value, cx);
        }
        let offset = (addr - self.base) & !3;
        if !REGISTERS.iter().any(|register| register.offset == offset) {
            return Err(self.names.no_model(offset));
        }
        word_check(size)?;
        if self.busy.is_some() {
            return refused("a write to a register of FLASH while FLASH_STATR's BSY is set");
        }
        match offset {
            reg::ACTLR => self.actlr_write(value, cx),
            reg::KEYR => self.key_write(value),
            reg::STATR => self.statr_write(value),
            reg::CTLR => self.ctlr_write(value, cx),
            reg::ADDR if self.ctlr & LOCK != 0 => {
                undefined("a write to FLASH_ADDR while FLASH_CTLR is locked")
            }
            reg::ADDR => {
                self.addr = Some(value);
                Ok(())
            }
            _ => self.fast_key_write(value),
        }
    }
}

impl Registers for Regs {
    /// Section 16.3.5: EOP with EOPIE. WRPRTERR never rises.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = self.eop && self.ctlr & EOPIE != 0 && self.raised_at < cycle;
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.busy.is_some() {
            return refused("a low-power mode while FLASH_STATR's BSY is set");
        }
        Ok(false)
    }

    /// The registers go back to their reset values. The flash latency is the
    /// clock tree's, which the chip puts back itself.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        // A reset during one of the buffer's operations leaves the flash alone.
        let interrupted = self.busy.is_some_and(|by| by & (BUFRST | BUFLOAD) == 0);
        *self = Regs { interrupted, ..initial.clone() };
    }
}

#[cfg(test)]
mod tests;
