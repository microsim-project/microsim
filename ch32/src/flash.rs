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
//! # Option bytes
//!
//! They are at 0x1FFF_F800, each with its inverse in the byte after it (table
//! 16-4). Every reset loads them, which FLASH_OBR and FLASH_WPR show. An erased
//! one loads as 0xFF.
//!
//! The two keys in FLASH_OBKEYR set OBWRE, which firmware can clear. Then a
//! half-word written with OBPG set programs a byte and its inverse (section
//! 16.5.2), and STRT with OBER erases them all (section 16.5.3). They take
//! effect at the next reset.
//!
//! # Protection
//!
//! A sector of 1 KB whose bit in WRPR0 or WRPR1 is 0 is neither programmed nor
//! erased, and WRPRTERR rises instead. With RDPR other than 0xA5 the flash is
//! under read protection, and so are its first 2 KB under write protection
//! (section 16.2.2). To program 0xA5 then erases the main flash first.
//!
//! The read protection does not keep out the simulation, which reads the flash
//! as a debugger would.
//!
//! # Boot loader
//!
//! The factory's has no model, and an access of the system memory is a fault.
//! Another can be in its place: see
//! [`Config::boot_loader`](crate::Config::boot_loader). The chip starts it at
//! power-on if the option START_MODE is 1 (table 16-4).
//!
//! The two keys in FLASH_BOOT_MODEKEYR unlock MODE, with which a software reset
//! starts the boot loader, and without which it starts the user's program
//! (section 16.3.4). The system memory shows at address 0 while the boot loader
//! runs, and the main flash does otherwise (figure 1-2).
//!
//! MODE reads 0 after a reset, but the documents do not say whether the next
//! reset then leaves the boot loader, and every one known writes MODE first.
//! Without that, a reset in the boot loader is a fault, but for a power-on.
// TODO: measure on hardware what a reset in the boot loader starts if it did not
// write MODE, and what a reset other than by software starts with MODE set.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - STRT with OBPG: section 16.5.2 asks for it, but section 16.3.4 has STRT 0
//!   while programming, and ch32fun's optionbytes does not set it
//! - programming an option byte that is not erased, or a reserved one or bit
//! - OBERR with an erased option byte, whose inverse does not match
//! - the erase of the whole main flash with a sector under write protection
//! - programming or erasing the main flash from the RAM under read protection,
//!   but for the erase of all of it
//! - a wrong key, which is a bus error, and a key while what it unlocks is
//!   unlocked, but for the right ones in FLASH_KEYR and FLASH_MODEKEYR, which
//!   do nothing
//! - a write of another size than PG and FTPG take, which is a bus error for PG
//! - a write to a register while BSY is set, which section 16.4.3 prohibits,
//!   but for one to FLASH_ADDR, which does nothing (section 16.3.6)
//! - programming flash that is not erased, of which the manual says nothing
//! - more than one mode at a time, an address in FLASH_ADDR that is not the
//!   first of what STRT erases or programs, and a page whose 16 words were not
//!   loaded in order from there, after a reset of the buffer
//! - a write to the flash in no mode, through its addresses from 0, or by a
//!   debugger or the DMA, and any to the system memory
//! - reading what is at the addresses from 0 after the end of the system
//!   memory, while that shows there
//! - a reset with MODE set and no boot loader, or that is not one by software
//! - an operation with VDD below 2.8 V (table 3-14) or without the HSI, which
//!   "must be turned on" (section 16.2.2)
//! - a reset during an operation

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::{Time, first};
use microsim_stm32::{
    Context, Description, LoadedOptions, ModelledRegister, Names, PeripheralDescription, Shared,
};

use crate::rcc::word_check;
use crate::v003::nrst_mode;

pub mod reg {
    pub const ACTLR: u32 = 0x00;
    pub const KEYR: u32 = 0x04;
    pub const OBKEYR: u32 = 0x08;
    pub const STATR: u32 = 0x0C;
    pub const CTLR: u32 = 0x10;
    pub const ADDR: u32 = 0x14;
    pub const OBR: u32 = 0x1C;
    pub const WPR: u32 = 0x20;
    pub const MODEKEYR: u32 = 0x24;
    pub const BOOT_MODEKEYR: u32 = 0x28;
}

const LATENCY: u32 = 0b11;

/// KEY1 and KEY2, section 16.3.2.
pub const KEYS: [u32; 2] = [0x4567_0123, 0xCDEF_89AB];

// FLASH_STATR, section 16.3.4.
pub const BSY: u32 = 1 << 0;
pub const WRPRTERR: u32 = 1 << 4;
pub const EOP: u32 = 1 << 5;
pub const MODE: u32 = 1 << 14;
/// Its LOCK, which locks MODE.
pub const BOOT_LOCK: u32 = 1 << 15;

// FLASH_CTLR, section 16.3.5.
pub const PG: u32 = 1 << 0;
pub const PER: u32 = 1 << 1;
pub const MER: u32 = 1 << 2;
pub const OBPG: u32 = 1 << 4;
pub const OBER: u32 = 1 << 5;
pub const STRT: u32 = 1 << 6;
pub const LOCK: u32 = 1 << 7;
pub const OBWRE: u32 = 1 << 9;
pub const ERRIE: u32 = 1 << 10;
pub const EOPIE: u32 = 1 << 12;
pub const FLOCK: u32 = 1 << 15;
pub const FTPG: u32 = 1 << 16;
pub const FTER: u32 = 1 << 17;
pub const BUFLOAD: u32 = 1 << 18;
pub const BUFRST: u32 = 1 << 19;
/// The bits that select what an operation does.
const MODES: u32 = PG | PER | MER | FTPG | FTER | OBPG | OBER;
/// The bits that start an operation.
const STARTS: u32 = STRT | BUFLOAD | BUFRST;
/// The bits that FLOCK locks.
const FAST: u32 = FTPG | FTER | BUFLOAD | BUFRST;
/// The bits that can only be set, but by the hardware.
const SET_ONLY: u32 = LOCK | FLOCK;
const CTLR_BITS: u32 = MODES | STARTS | SET_ONLY | OBWRE | ERRIE | EOPIE;
const CTLR_RESET: u32 = LOCK | FLOCK;

/// The 1 KB that PER erases, section 16.2.1.
const SECTOR: u32 = 1024;
/// A page of the fast modes, table 16-1.
const PAGE: u32 = 64;

/// The system memory, which holds the boot loader, and its size: figure 1-2.
pub const SYSTEM_MEMORY: (u32, u32) = (0x1FFF_F000, 1920);

/// The option bytes, table 16-4, and all that an erase of them erases, section
/// 16.5.3.
const OPTION_BYTES: u32 = 0x1FFF_F800;
const OPTION_BYTES_SIZE: u32 = 64;
/// The half-words that have an option.
const OPTIONS: usize = 6;
/// The first two of them.
const RDPR: usize = 0;
const USER: usize = 1;
/// RDPR without read protection.
const UNPROTECTED: u8 = 0xA5;
/// The first pages, 0 to 31, which the read protection keeps from changes.
const READ_PROTECTED: u32 = 2 * 1024;
/// The bits of USER that "must be 1".
const USER_RESERVED: u8 = 0b1100_0010;
const IWDGSW: u8 = 1 << 0;
const STANDYRST: u8 = 1 << 2;
/// The chip starts the boot loader at power-on. twiboot's documentation has it
/// the other way round, but chips as shipped have it set and start the
/// factory's.
const START_MODE: u8 = 1 << 5;
const ERASED: u16 = 0xFFFF;

/// How long BUFRST and BUFLOAD take, in HCLK cycles. ch32fun's flashtest has it
/// that the first "takes about 6 clock cycles".
const BUFFER_CYCLES: u64 = 6;

/// Vprog, the least VDD for programming, in volts: datasheet V1.8 table 3-14.
const PROGRAMMING_MIN: f64 = 2.8;

/// The registers the model implements. The others are a fault.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACTLR", offset: reg::ACTLR, reset: Some(0) },
    ModelledRegister { name: "KEYR", offset: reg::KEYR, reset: None },
    ModelledRegister { name: "OBKEYR", offset: reg::OBKEYR, reset: None },
    ModelledRegister { name: "STATR", offset: reg::STATR, reset: Some(BOOT_LOCK) },
    ModelledRegister { name: "CTLR", offset: reg::CTLR, reset: Some(CTLR_RESET) },
    ModelledRegister { name: "ADDR", offset: reg::ADDR, reset: None },
    ModelledRegister { name: "OBR", offset: reg::OBR, reset: None },
    ModelledRegister { name: "WPR", offset: reg::WPR, reset: None },
    ModelledRegister { name: "MODEKEYR", offset: reg::MODEKEYR, reset: None },
    ModelledRegister { name: "BOOT_MODEKEYR", offset: reg::BOOT_MODEKEYR, reset: None },
];

/// Add the flash interface.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("FLASH has one interrupt") };
    let base = description.base;
    let options: Vec<u16> = cx.options.iter().map(|&byte| with_inverse(byte as u8)).collect();
    let options = options.try_into().expect("there are six option bytes");
    let system_memory = cx.system_memory.take();
    let has_loader = system_memory.is_some();
    let boot = Boot::at_power_on(has_loader, &options);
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
        options,
        loaded: options,
        ctlr: CTLR_RESET,
        eop: None,
        wrprterr: None,
        boot_locked: true,
        mode: boot.mode(),
        addr: None,
        first_key: false,
        first_fast_key: false,
        first_option_key: false,
        first_boot_key: false,
        obwre_unclear: false,
        word: None,
        buffer: None,
        operation: None,
        busy: None,
        waiting: None,
        interrupted: false,
        has_loader,
        boot,
        reset_at: None,
    };
    cx.shared.loaded = regs.options_for_others(cx.shared.loaded);
    let last = base + description.size - 1;
    let id = cx.builder.peripheral(&description.name, base, last, Async::new(regs, behaviour));
    cx.builder.programs(id, "flash");
    let (base, size) = SYSTEM_MEMORY;
    if let Some(contents) = system_memory {
        cx.builder.memory("system memory", base, size, false, 0xFF);
        cx.builder.contents(base, contents).programs(id, "system memory");
    } else {
        cx.builder.claim(id, base, base + (size - 1));
    }
    cx.builder.claim(id, OPTION_BYTES, OPTION_BYTES + (OPTION_BYTES_SIZE - 1));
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
    if let Err(fault) = cx.access(|regs, bus| regs.boot_show(bus)) {
        cx.fault(fault);
    }
    loop {
        if let Some(operation) = cx.regs(|regs| regs.operation.take()) {
            run(&cx, operation).await;
            continue;
        }
        // A flag requests the interrupt from the cycle after it rose.
        let request = cx.regs(|regs| regs.eop.max(regs.wrprterr)).map(|raised| raised + 1);
        let request = request.filter(|&at| at > cx.now()).map(|at| cx.until(at));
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
        regs.memories().for_each(|addr| bus.memory(MemoryRequest::Close(addr)));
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
    if cx.regs(|regs| regs.waiting.take()).is_none() {
        return;
    }
    let access = cx.deferred().await;
    let answer = if access.write.is_none() && is_option(access.addr) {
        cx.regs(|regs| regs.option_read(access.addr, access.size))
    } else if access.write.is_none() {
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
    /// Program the option of this number, after an erase of the main flash if
    /// that is so.
    OptionProgram {
        number: usize,
        option: u8,
        erases: bool,
    },
    OptionsErase,
    BufferReset,
    BufferLoad,
}

impl Operation {
    /// Whether it only changes the buffer, not the flash.
    fn is_buffers(&self) -> bool {
        matches!(self, Operation::BufferReset | Operation::BufferLoad)
    }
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

/// What a reset starts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Boot {
    /// The program in the main flash.
    Flash,
    /// The program in the system memory.
    Loader,
    /// The factory's boot loader, which has no model.
    Factory,
    /// The documents do not say.
    Unclear(&'static str),
}

impl Boot {
    /// What START_MODE in `options` has the chip start at power-on.
    ///
    /// Without a program in the system memory that is the one in the main
    /// flash, which the factory's boot loader starts too.
    fn at_power_on(has_loader: bool, options: &[u16; OPTIONS]) -> Boot {
        let starts = has_loader && options[USER] as u8 & START_MODE != 0;
        if starts { Boot::Loader } else { Boot::Flash }
    }

    /// FLASH_STATR's MODE after the reset, if it is known.
    fn mode(self) -> Option<bool> {
        (self == Boot::Flash).then_some(false)
    }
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
    /// The option bytes in the flash, each with its inverse.
    options: [u16; OPTIONS],
    /// Those that the last reset loaded.
    loaded: [u16; OPTIONS],
    /// FLASH_CTLR, without the bits of `busy`.
    ctlr: u32,
    /// The cycle at which EOP rose, while it is set.
    eop: Option<u64>,
    /// The cycle at which WRPRTERR rose, while it is set.
    wrprterr: Option<u64>,
    /// FLASH_STATR's LOCK.
    boot_locked: bool,
    /// FLASH_STATR's MODE. None in the boot loader until it is written, when it
    /// reads 0, but what a reset makes of it is not known.
    mode: Option<bool>,
    /// FLASH_ADDR, once it was written.
    addr: Option<u32>,
    /// The first key of the two in FLASH_KEYR was written.
    first_key: bool,
    /// The first key of the two in FLASH_MODEKEYR was written.
    first_fast_key: bool,
    /// The first key of the two in FLASH_OBKEYR was written.
    first_option_key: bool,
    /// The first key of the two in FLASH_BOOT_MODEKEYR was written.
    first_boot_key: bool,
    /// The two keys in FLASH_OBKEYR came while FLASH_CTLR was locked, and
    /// nobody knows whether they set OBWRE.
    obwre_unclear: bool,
    /// The word that BUFLOAD loads, and its address.
    word: Option<(u32, u32)>,
    /// None before a reset of the buffer.
    buffer: Option<Buffer>,
    /// The operation that was started, until the function takes it.
    operation: Option<Operation>,
    /// The bit of FLASH_CTLR that started the operation under way, or none for
    /// a half-word's, while there is one.
    busy: Option<u32>,
    /// The address of the access that was deferred until the operation is over.
    waiting: Option<u32>,
    /// A reset came during an operation.
    interrupted: bool,
    /// The system memory holds a program.
    has_loader: bool,
    /// What the last reset started.
    boot: Boot,
    /// The cycle of the last reset.
    reset_at: Option<u64>,
}

/// Whether `addr` is in the area of the option bytes.
fn is_option(addr: u32) -> bool {
    (OPTION_BYTES..OPTION_BYTES + OPTION_BYTES_SIZE).contains(&addr)
}

/// Whether `addr` is in the system memory.
fn is_system_memory(addr: u32) -> bool {
    let (base, size) = SYSTEM_MEMORY;
    (base..base + size).contains(&addr)
}

/// An option byte with its inverse above it.
fn with_inverse(option: u8) -> u16 {
    u16::from_le_bytes([option, !option])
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

/// What the documents leave open after the keys in FLASH_OBKEYR came too early.
const OBWRE_UNCLEAR: Result<(), PeripheralFault> = Err(PeripheralFault::Undefined {
    what: "FLASH_CTLR's OBWRE after keys in FLASH_OBKEYR while LOCK was set",
});

impl Regs {
    /// Whether `addr` is in the main flash or the system memory, or where
    /// either shows at 0.
    fn is_flash(&self, addr: u32) -> bool {
        let (start, size) = self.flash;
        addr < size || (start..start + size).contains(&addr) || is_system_memory(addr)
    }

    /// The addresses of the memories that an operation closes.
    fn memories(&self) -> impl Iterator<Item = u32> + use<> {
        [Some(self.flash.0), self.has_loader.then_some(SYSTEM_MEMORY.0)].into_iter().flatten()
    }

    /// Show at address 0 the memory that the last reset started.
    fn boot_show(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let addr = match self.boot {
            Boot::Flash => self.flash.0,
            Boot::Loader => SYSTEM_MEMORY.0,
            Boot::Factory => {
                return refused(
                    "the boot loader, which a reset with FLASH_STATR's MODE set starts",
                );
            }
            Boot::Unclear(what) => return undefined(what),
        };
        cx.memory(MemoryRequest::Show { at: 0, addr });
        Ok(())
    }

    // ---- operations ----

    /// How long `operation` takes, or None for [`BUFFER_CYCLES`].
    fn duration(&self, operation: &Operation) -> Option<Time> {
        Some(match operation {
            Operation::Program { data, .. } if data.len() == 2 => self.times.program,
            Operation::Program { .. } => self.times.page_program,
            Operation::Erase { len, .. } if *len == self.flash.1 => self.times.all,
            Operation::Erase { .. } | Operation::OptionsErase => self.times.page_erase,
            Operation::OptionProgram { erases: false, .. } => self.times.program,
            Operation::OptionProgram { erases: true, .. } => self.times.all + self.times.program,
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
    ///
    /// WRPRTERR rises instead if that is under write protection.
    fn start(&mut self, operation: Operation, by: u32, cx: &BusCx) -> Result<(), PeripheralFault> {
        if !operation.is_buffers() {
            self.supplies_check(cx)?;
        }
        if self.forbids(&operation)? {
            self.wrprterr = Some(cx.cycle);
            return Ok(());
        }
        self.operation = Some(operation);
        self.busy = Some(by);
        Ok(())
    }

    /// An operation is over: change the memory, and open the flash again.
    fn finish(&mut self, operation: Operation, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !operation.is_buffers() {
            self.supplies_check(cx)?;
        }
        let (start, size) = self.flash;
        // A core that runs from the flash waits for its next instruction.
        let changes_part = match operation {
            Operation::Program { .. } => true,
            Operation::Erase { len, .. } => len != size,
            _ => false,
        };
        // So does one that runs from the system memory.
        let from_flash = self.waiting.is_some_and(|addr| {
            !is_system_memory(addr) && (addr >= self.flash.0 || self.boot != Boot::Loader)
        });
        if changes_part && self.is_read_protected() && !from_flash {
            return refused(
                "programming or erasing the flash from the RAM or the system memory under read \
                 protection, which section 16.2.2 rules out,",
            );
        }
        match operation {
            Operation::Program { addr, data } => cx.memory(MemoryRequest::Program { addr, data }),
            Operation::Erase { first, len } => {
                cx.memory(MemoryRequest::Erase { addr: first, len });
            }
            Operation::OptionProgram { number, option, erases } => {
                if erases {
                    cx.memory(MemoryRequest::Erase { addr: start, len: size });
                }
                self.options[number] = with_inverse(option);
            }
            Operation::OptionsErase => self.options = [ERASED; OPTIONS],
            Operation::BufferReset | Operation::BufferLoad => {}
        }
        self.memories().for_each(|addr| cx.memory(MemoryRequest::Open(addr)));
        self.busy = None;
        self.eop = Some(cx.cycle);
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
        if self.ctlr & LOCK != 0 && self.ctlr & MODES != 0 {
            return undefined("a write to the flash in a mode of FLASH_CTLR while that is locked");
        }
        if is_option(addr) {
            return self.option_write(addr, size, value, cx);
        }
        if addr < self.flash.0 {
            return refused("a write to the flash through its addresses from 0");
        }
        if is_system_memory(addr) {
            return refused("a write to the system memory");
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
            OBER if self.ctlr & OBWRE != 0 => return Ok(Operation::OptionsErase),
            OBER => return undefined("erasing the option bytes while OBWRE is 0"),
            OBPG => return undefined("FLASH_CTLR's STRT with OBPG"),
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

    // ---- option bytes and protection ----

    /// The option of this number that the last reset loaded.
    fn option(&self, number: usize) -> u8 {
        self.loaded[number] as u8
    }

    /// The flash is under read protection: table 16-4, RDPR.
    fn is_read_protected(&self) -> bool {
        self.option(RDPR) != UNPROTECTED
    }

    /// WRPR1 and WRPR0: a bit for each sector, 0 if it is under write
    /// protection.
    fn wrpr(&self) -> u16 {
        u16::from_le_bytes([self.option(4), self.option(5)])
    }

    /// Whether the write protection keeps `operation` from its part of the main
    /// flash.
    fn forbids(&self, operation: &Operation) -> Result<bool, PeripheralFault> {
        let first = match *operation {
            Operation::Erase { len, .. } if len == self.flash.1 => {
                if self.wrpr() != u16::MAX {
                    return undefined("erasing all of the flash with a sector write-protected");
                }
                return Ok(false);
            }
            Operation::Program { addr, .. } => addr - self.flash.0,
            Operation::Erase { first, .. } => first - self.flash.0,
            _ => return Ok(false),
        };
        let by_read_protection = self.is_read_protected() && first < READ_PROTECTED;
        Ok(by_read_protection || self.wrpr() >> (first / SECTOR) & 1 == 0)
    }

    /// The loaded options that others go by, in place of those in `others`.
    fn options_for_others(&self, others: LoadedOptions) -> LoadedOptions {
        let user = self.option(USER);
        LoadedOptions {
            nrst_mode: nrst_mode(u32::from(user >> 3 & 0b11)),
            hardware_watchdog: user & IWDGSW == 0,
            read_protected: self.is_read_protected(),
            standby_resets: user & STANDYRST == 0,
            ..others
        }
    }

    /// Read the option bytes at `addr`.
    fn option_read(&self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        let offset = (addr - OPTION_BYTES) as usize;
        let bytes = self.options.map(u16::to_le_bytes);
        let Some(bytes) = bytes.as_flattened().get(offset..offset + size.bytes() as usize) else {
            return refused("reading a reserved part of the option bytes");
        };
        Ok(bytes.iter().rev().fold(0, |word, &byte| word << 8 | u32::from(byte)))
    }

    /// The core writes to the option bytes, section 16.5.2.
    fn option_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.ctlr & (MODES | OBWRE) != OBPG | OBWRE {
            return undefined("a write to the option bytes without OBWRE and OBPG alone set");
        }
        if size != Size::Half {
            return undefined("programming other than a half-word of the option bytes");
        }
        let number = (addr - OPTION_BYTES) as usize / 2;
        let option = value as u8;
        match self.options.get(number) {
            None => return refused("programming a reserved part of the option bytes"),
            Some(&ERASED) => {}
            Some(_) => return undefined("programming an option byte that is not erased"),
        }
        if number == USER && option & USER_RESERVED != USER_RESERVED {
            return refused("programming a reserved bit of the option byte USER as 0");
        }
        // Section 16.5.4, step 2. ch32fun's optionbytes shows that a chip not
        // under read protection keeps its flash.
        let erases = number == RDPR && self.is_read_protected() && option == UNPROTECTED;
        if erases && self.wrpr() != u16::MAX {
            return undefined("lifting the read protection with a sector write-protected");
        }
        self.start(Operation::OptionProgram { number, option, erases }, 0, cx)
    }

    /// FLASH_OBR, section 16.3.7. Bits 9 to 2 are USER's.
    fn obr(&self) -> Result<u32, PeripheralFault> {
        if self.loaded.contains(&ERASED) {
            return undefined("FLASH_OBR's OBERR after a reset loaded an erased option byte");
        }
        let [_, user, data0, data1, ..] = self.loaded.map(|option| u32::from(option as u8));
        let protected = u32::from(self.is_read_protected());
        Ok(data1 << 18 | data0 << 10 | user << 2 | protected << 1)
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
    ///
    /// The section does not say what the keys do while LOCK is clear. twiboot
    /// writes them then, before it sets LOCK and resets the chip.
    // TODO: measure on hardware that they leave LOCK clear.
    fn key_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let wrong = "a wrong key in FLASH_KEYR, which is a bus error,";
        if key_take(value, &mut self.first_key, wrong)? {
            self.ctlr &= !LOCK;
        }
        Ok(())
    }

    /// Write FLASH_MODEKEYR, section 16.4.5.
    ///
    /// The section does not say what the keys do while FLOCK is clear. PicoRVD
    /// writes them before each erase and each page, and locks nothing in
    /// between.
    fn fast_key_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let wrong = "a wrong key in FLASH_MODEKEYR, which locks the fast modes until a reset,";
        if key_take(value, &mut self.first_fast_key, wrong)? {
            self.ctlr &= !FLOCK;
        }
        Ok(())
    }

    /// Write FLASH_OBKEYR, section 16.5.1.
    ///
    /// ch32fun's optionbytes writes the keys while LOCK is set, and again
    /// afterwards, and also while OBWRE is set already. The erase and the
    /// programming that follow work.
    // TODO: measure on hardware what the keys do while LOCK is set.
    fn option_key_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        let wrong = "a wrong key in FLASH_OBKEYR";
        if key_take(value, &mut self.first_option_key, wrong)? {
            self.obwre_unclear = self.ctlr & LOCK != 0;
            if !self.obwre_unclear {
                self.ctlr |= OBWRE;
            }
        }
        Ok(())
    }

    /// Write FLASH_BOOT_MODEKEYR, section 16.3.10.
    fn boot_key_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if !self.boot_locked {
            return refused("a key in FLASH_BOOT_MODEKEYR while FLASH_STATR is not locked");
        }
        let wrong = "a wrong key in FLASH_BOOT_MODEKEYR";
        if key_take(value, &mut self.first_boot_key, wrong)? {
            self.boot_locked = false;
        }
        Ok(())
    }

    /// Write FLASH_STATR, section 16.3.4. Its LOCK keeps MODE as it is.
    fn statr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(BSY | WRPRTERR | EOP | MODE | BOOT_LOCK) != 0 {
            return refused("setting a reserved bit in FLASH_STATR");
        }
        if !self.boot_locked {
            self.mode = Some(value & MODE != 0);
            self.boot_locked = value & BOOT_LOCK != 0;
        }
        self.eop = self.eop.filter(|_| value & EOP == 0);
        self.wrprterr = self.wrprterr.filter(|_| value & WRPRTERR == 0);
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
        if self.obwre_unclear {
            return OBWRE_UNCLEAR;
        }
        let locks = (self.ctlr | value) & SET_ONLY;
        if locks & FLOCK != 0 && value & FAST != 0 {
            return undefined("a fast mode in FLASH_CTLR while FLOCK is set");
        }
        // Only its keys set OBWRE.
        let obwre = self.ctlr & value & OBWRE;
        self.ctlr = value & !(STARTS | OBWRE) | locks | obwre;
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
    fn defer(&mut self, addr: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        self.waiting = Some(addr);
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
        if is_system_memory(addr) && !self.has_loader {
            return refused("the boot loader in the system memory");
        }
        if self.is_flash(addr) {
            if self.busy.is_none() {
                return undefined("an address from 0 after the end of the system memory there");
            }
            return self.defer(addr, cx);
        }
        if is_option(addr) {
            if self.busy.is_some() && !cx.outside() {
                return self.defer(addr, cx);
            }
            return self.option_read(addr, size);
        }
        let offset = addr - self.base;
        let flag = |is_set, flag| if is_set { flag } else { 0 };
        let value = match offset & !3 {
            reg::ACTLR => cx.shared::<Shared>().clocks.flash_latency(),
            reg::STATR => {
                flag(self.boot_locked, BOOT_LOCK)
                    | flag(self.mode == Some(true), MODE)
                    | flag(self.eop.is_some(), EOP)
                    | flag(self.wrprterr.is_some(), WRPRTERR)
                    | flag(self.busy.is_some(), BSY)
            }
            reg::CTLR if self.obwre_unclear && self.ctlr & LOCK == 0 => {
                OBWRE_UNCLEAR.map(|()| 0)?
            }
            reg::CTLR => self.ctlr | self.busy.unwrap_or(0),
            reg::OBR => self.obr()?,
            // Table 16-2 has the reserved half as ones, and section 16.3.8 as
            // undefined.
            reg::WPR => 0xFFFF_0000 | u32::from(self.wrpr()),
            reg::KEYR | reg::OBKEYR | reg::ADDR | reg::MODEKEYR | reg::BOOT_MODEKEYR => {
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
        if self.is_flash(addr) || is_option(addr) {
            return self.flash_write(addr, size, value, cx);
        }
        let offset = (addr - self.base) & !3;
        if !REGISTERS.iter().any(|register| register.offset == offset) {
            return Err(self.names.no_model(offset));
        }
        word_check(size)?;
        if self.busy.is_some() {
            // Section 16.3.6: it "cannot be written" then. PicoRVD does so
            // right after BUFRST.
            if offset == reg::ADDR {
                return Ok(());
            }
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
            reg::OBKEYR => self.option_key_write(value),
            reg::MODEKEYR => self.fast_key_write(value),
            reg::BOOT_MODEKEYR => self.boot_key_write(value),
            _ => refused("a write to a read-only register of FLASH"),
        }
    }
}

impl Registers for Regs {
    /// Section 16.3.5: EOP with EOPIE, and WRPRTERR with ERRIE.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested = [(self.eop, EOPIE), (self.wrprterr, ERRIE)].iter().any(|(flag, enable)| {
            flag.is_some_and(|raised_at| raised_at < cycle) && self.ctlr & enable != 0
        });
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.busy.is_some() {
            return refused("Standby mode while FLASH_STATR's BSY is set, for which it waits");
        }
        Ok(false)
    }

    /// The registers go back to their reset values, and the option bytes are
    /// loaded: section 16.5, "after system reset". Section 16.5.4 asks for a
    /// power-on reset to lift the read protection, but section 16.3.7 has it
    /// loaded after a system reset too. The flash latency is the clock tree's,
    /// which the chip puts back itself.
    // TODO: measure on hardware that a software reset lifts the read
    // protection.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        // A reset during one of the buffer's operations leaves the flash alone.
        let interrupted = self.busy.is_some_and(|by| by & (BUFRST | BUFLOAD) == 0);
        let options = self.options;
        // Section 16.3.4 has MODE choose what a software reset starts. The
        // supply coming up clears it.
        let boot = match (cause, self.mode) {
            // The reset logic holds the chip after a reset that a test asks
            // for, which is the same reset.
            (Reset::Software, _) if self.reset_at == Some(cx.cycle) => self.boot,
            (Reset::PowerOn, _) => Boot::at_power_on(self.has_loader, &options),
            (_, Some(false)) => Boot::Flash,
            (_, None) => Boot::Unclear("a reset in the boot loader before a write to MODE"),
            (_, Some(true)) if !self.has_loader => Boot::Factory,
            (Reset::Software, Some(true)) => Boot::Loader,
            _ => Boot::Unclear("a reset other than by software with FLASH_STATR's MODE set"),
        };
        *self = Regs {
            interrupted,
            boot,
            mode: boot.mode(),
            reset_at: Some(cx.cycle),
            options,
            loaded: options,
            ..initial.clone()
        };
        let shared = cx.shared_mut::<Shared>();
        // The chip has put back those it was built with.
        shared.options_load(self.options_for_others(shared.loaded));
    }
}

#[cfg(test)]
mod tests;
