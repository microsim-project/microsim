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
//! Programming takes tprog, a parameter of the chip, 6 ms typical, and a byte
//! half that if its word is erased, all 0x00, and FIX in FLASH_CR1 is clear
//! (section 4.8.1, and table 37 of DS6120 rev 15 and DS7147 rev 10, or 36 of
//! DS5855 rev 16 and DS5839 rev 13). The core stalls for that time, unless the
//! chip can read while it writes the data EEPROM, which the medium and high
//! density chips can (section 4.6.1, DS5855 rev 16 and DS5839 rev 13 section
//! 4.5). Then an access to FLASH_CR1 or FLASH_CR2 stalls the core until the
//! end.
//!
//! With PRG or FPRG set, and its complement clear, the bytes of a block, 64
//! bytes on a low density chip and 128 on the others (table 5), are written
//! in order from its first, and the block is programmed after the last,
//! erased first with PRG, in tprog, and not with FPRG, in about half that, a
//! parameter of its own (section 4.6.4). With ERASE, writing 0x00 to the four
//! bytes of a word erases its block, in terase. The core loads a block from
//! RAM, and runs on from there, as "Block program operations to the main
//! program memory have to be executed totally from RAM", and so does loading a
//! block of the data EEPROM. The hardware masks interrupts while it programs
//! or erases a block. Then PRG, FPRG or ERASE is cleared, and its complement
//! set.
//!
//! While a memory is programmed the core cannot read the data EEPROM, nor
//! the program memory, unless the data EEPROM is programmed with
//! read-while-write: "Data memory cannot be read while writing to the
//! program memory" (section 4.6.1). Such a read faults (see
//! [`crate::chip`]).
// TODO: measure on hardware: the programming times; whether word programming of an erased word
// is faster, as section 4.6.2 says only of bytes; whether interrupts are
// masked while a block is loaded, or only while it is programmed, as the
// model has it; and whether HVOFF reads 1
// after reset, as RM0016 rev 14 section 4.8.8 says, or 0, as the datasheets'
// register maps say.
//!
//! # Option bytes
//!
//! At reset the FLASH loads the option bytes (section 4.4.6). UBC, OPT1,
//! gives the user boot code area, and goes to FLASH_FPR, and NUBC, NOPT1,
//! to FLASH_NFPR (sections 4.8.4 and 4.8.5). The area is the first UBC
//! pages of the program memory on a low density chip, from 0x80 the 128 of
//! 8 Kbytes, and the first UBC + 2 on the others, two for 0x01 (figures 9
//! to 11, and table 11 or 12 of the datasheets). A page is a block of 64
//! bytes on a low density chip and four of 128 on the others (section
//! 4.4.1). It "is always write protected": a write to it sets WR_PG_DIS
//! like one to a locked memory (section 4.4.3). OPT0, ROP, protects the
//! memories from SWIM alone, and the program runs as it would without it
//! (section 4.5.1).
//!
//! With OPT set in FLASH_CR2 and NOPT clear in FLASH_NCR2, and the data
//! EEPROM unlocked with DUL, the core writes an option byte as it writes a
//! byte of the data EEPROM (sections 4.5.3 and 4.6.5). It takes effect at
//! the next reset.
// TODO: measure on hardware whether an option byte takes tprog, as the model
// has it, or half that where its word is erased, as a byte of the data
// EEPROM does, and whether FLASH_FPR holds all of UBC, as the model has it,
// or its six low bits, WPB[5:0] of section 4.8.4.
//!
//! OPT2's AFR bits go to what the peripherals share, which pads carry their
//! alternate functions by: see [`crate::remap`]. The watchdogs read
//! IWDG_HW and WWDG_HW of OPT3 themselves, see [`crate::iwdg`] and
//! [`crate::wwdg`], and the WWDG WWDG_HALT too, which has HALT reset the
//! chip while it runs. The clock controller reads LSI_EN, which lets the
//! LSI be the master clock, see [`crate::clk`]. OPT3's last field, HSITRIM,
//! selects what faults whatever it is: it gives CLK_HSITRIMR 3 or 4 bits,
//! and trimming the HSI faults. OPT5's HSECNT goes to what the peripherals
//! share, for the HSE's stabilisation time, and a value the datasheet does
//! not give is undefined, and a fault. DS6120 rev 15 table 12, DS7147 rev
//! 10 table 13, DS5855 rev 16 table 12 and DS5839 rev 13 table 13. EXTCLK in
//! OPT4 goes there too, for what the HSE runs from.
//!
//! Not modelled, and a fault, at reset: an option byte and its complement
//! not complementary, which section 8.3.6 says causes an EMC reset; a value
//! of UBC that the datasheet reserves; AFR bits that [`crate::remap`] does
//! not cover; and OPT4 but for EXTCLK, OPT6, OPT7 and OPTBL, or their
//! complements, other than as shipped. Option bits that the datasheet reserves,
//! or forbids setting together, are undefined, and a fault. Not modelled, and a
//! fault, from the program: writing an option byte without OPT, other than a
//! byte at a time, or ROP, which the datasheets leave to SWIM; and writing the
//! flash or the data EEPROM with OPT set.
//!
//! Not modelled, and a fault: programming with FLASH_CR2 and FLASH_NCR2 not
//! complementary, or with more than one of their modes, a word or a block
//! written out of order, a block erased with a word other than 0x00000000,
//! fast block programming of a block that is not erased, whose contents
//! "are not guaranteed", writing either memory while one is being
//! programmed, reserved bits, and accesses wider than a byte. A reset while a
//! memory is programmed leaves it as it was, which the hardware need not.

use std::ops::Range;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::{Time, first};

use crate::clk;
use crate::description::{ModelledRegister, OptionByte};
use crate::remap::Remap;
use crate::shared::Shared;

const CR1: u32 = 0x00;
const CR2: u32 = 0x01;
const NCR2: u32 = 0x02;
const FPR: u32 = 0x03;
const NFPR: u32 = 0x04;
const IAPSR: u32 = 0x05;
const PUKR: u32 = 0x08;
const DUKR: u32 = 0x0A;

/// The registers the model implements, from RM0016 rev 14 table 7.
///
/// FLASH_IAPSR resets to 0x40 there and in section 4.8.8, with HVOFF set, and
/// to 0x00 in the register maps of DS6120 rev 15, DS7147 rev 10, DS5855 rev 16
/// and DS5839 rev 13.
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

/// How long this chip takes to program and to erase, by its parameters.
#[derive(Clone, Copy, Debug)]
pub struct Times {
    /// tprog of a byte, a word or a block, erase included.
    program: Time,
    /// tprog of fast block programming, the parameter `tprog(FPRG=1)`.
    fast: Time,
    /// terase, of a block.
    erase: Time,
}

impl Times {
    /// Those that `time` gives by their symbols.
    pub(crate) fn of(time: &dyn Fn(&str) -> Result<Time, String>) -> Result<Times, String> {
        let (program, fast) = (time("tprog")?, time("tprog(FPRG=1)")?);
        Ok(Times { program, fast, erase: time("terase")? })
    }

    /// Half tprog, for a byte whose word is erased. Section 4.8.1, FIX.
    fn half(self) -> Time {
        Time::from_ps(self.program.as_ps() / 2)
    }
}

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

    /// The bytes of a block. Table 5.
    fn block(self) -> u32 {
        match self {
            Density::Low => 64,
            Density::Medium | Density::High => 128,
        }
    }

    /// The bytes of a page, which the user boot code area is counted in.
    /// Section 4.4.1.
    fn page(self) -> u32 {
        match self {
            Density::Low => 64,
            Density::Medium | Density::High => 4 * 128,
        }
    }

    /// The pages of the user boot code area that `ubc` gives, unless the
    /// datasheet reserves it. RM0016 rev 14 figures 9 to 11, DS6120 rev 15
    /// and DS5855 rev 16 table 12, and DS7147 rev 10 and DS5839 rev 13
    /// table 13.
    fn ubc_pages(self, ubc: u8) -> Option<u32> {
        let ubc = u32::from(ubc);
        match self {
            // "Other values: Pages 0 to 127 defined as UBC".
            Density::Low => Some(ubc.min(128)),
            Density::Medium if ubc > 0x3E => None,
            Density::High if ubc == 0xFF => None,
            // "0x01: Pages 0 to 1 defined as UBC".
            Density::Medium | Density::High if ubc == 1 => Some(2),
            Density::Medium | Density::High if ubc == 0 => Some(0),
            Density::Medium | Density::High => Some(ubc + 2),
        }
    }
}

/// The memories the FLASH programs, and the option bytes it loads at reset.
#[derive(Clone, Debug)]
pub struct Memories {
    pub program: Range<u32>,
    pub data: Range<u32>,
    /// The memory the option bytes are in.
    pub option: Range<u32>,
    pub options: Vec<OptionByte>,
}

/// The memories the FLASH programs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Area {
    Program,
    Data,
    Option,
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

/// What an operation does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Byte,
    Word,
    /// Standard block programming, PRG.
    Block,
    /// Fast block programming, FPRG.
    FastBlock,
    /// Block erasing, ERASE.
    Erase,
}

impl Kind {
    /// Whether it is one of the block operations, which run from RAM.
    fn block(self) -> bool {
        matches!(self, Kind::Block | Kind::FastBlock | Kind::Erase)
    }
}

/// A write that is to be programmed.
#[derive(Clone, Debug)]
struct Operation {
    /// The bytes, each with its address.
    bytes: Vec<(u32, u8)>,
    kind: Kind,
    /// FIX was set.
    fix: bool,
}

/// What the core cannot do while the FLASH works.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Busy {
    /// Read the program memory.
    pub program: bool,
    /// Read the data EEPROM.
    pub data: bool,
    /// Take an interrupt.
    pub interrupts: bool,
    /// Load a block other than from RAM.
    pub loading: bool,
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
    times: Times,
    memories: Memories,
    /// Which pads OPT2's AFR bits give the alternate functions.
    remap: Remap,
    /// The user boot code area, which the option bytes give.
    boot: Range<u32>,
    /// FLASH_FPR and FLASH_NFPR, from the option bytes.
    fpr: u8,
    nfpr: u8,
    cr1: u8,
    cr2: u8,
    ncr2: u8,
    /// FLASH_IAPSR without HVOFF, which `busy` gives.
    iapsr: u8,
    pukr: Keys,
    dukr: Keys,
    /// The bytes of a word or a block written so far.
    latch: Vec<(u32, u8)>,
    /// A write that is to be timed and programmed.
    operation: Option<Operation>,
    /// The memory being programmed, and how.
    busy: Option<(Area, Kind)>,
    /// The access that waits for the end.
    waiting: Option<Waiting>,
    /// The cycle at which EOP or WR_PG_DIS was last set.
    raised_at: u64,
}

pub type Flash = Async<Regs>;

/// The FLASH at `base` of a chip of `density`, requesting IRQ `irq`, which
/// programs `memories`, and checks the AFR bits it loads with `remap`.
pub fn new(
    base: u32,
    density: Density,
    times: Times,
    irq: u32,
    memories: Memories,
    remap: Remap,
) -> Flash {
    let start = memories.program.start;
    let regs = Regs {
        base,
        irq,
        density,
        times,
        memories,
        remap,
        boot: start..start,
        fpr: 0x00,
        nfpr: 0xFF,
        cr1: 0,
        cr2: 0,
        ncr2: 0xFF,
        iapsr: 0,
        pukr: Keys::First,
        dukr: Keys::First,
        latch: Vec::new(),
        operation: None,
        busy: None,
        waiting: None,
        raised_at: 0,
    };
    Async::new(regs, behaviour)
}

/// Load the option bytes, and then program each write: time it, wait for
/// the time, write the memory, and answer the access that waits for the
/// end.
async fn behaviour(cx: Cx<Regs>) {
    if let Err(fault) = load(&cx).await {
        cx.fault(fault);
        return;
    }
    loop {
        let Some(operation) = cx.regs(|regs| regs.operation.take()) else {
            cx.written().await;
            continue;
        };
        let &(addr, _) = operation.bytes.first().expect("an operation programs bytes");
        let times = cx.regs(|regs| regs.times);
        let time = match operation.kind {
            // Section 4.6.2: "If the word (4 bytes) containing the byte to
            // be programmed is not empty, the whole word is automatically
            // erased before the program operation." Section 4.8.1, FIX:
            // "Standard programming time of (1/2 tprog) if the memory is
            // already erased and tprog otherwise."
            Kind::Byte
                if !operation.fix
                    && !cx.regs(|regs| regs.memories.option.contains(&addr))
                    && erased(&cx, addr & !3..(addr & !3) + 4).await =>
            {
                times.half()
            }
            Kind::Byte | Kind::Word | Kind::Block => times.program,
            Kind::FastBlock => {
                let block = addr..addr + operation.bytes.len() as u32;
                if !erased(&cx, block).await {
                    cx.fault(PeripheralFault::Undefined {
                        what: "fast block programming of a block that is not erased, whose \
                               contents RM0016 rev 14 section 4.6.4 does not guarantee",
                    });
                    return;
                }
                times.fast
            }
            Kind::Erase => times.erase,
        };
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
        let answer = cx.access(Regs::finish);
        if let Some(answer) = answer {
            let access = cx.deferred().await;
            cx.answer(access, answer);
        }
    }
}

/// OPT4's EXTCLK, and NOPT4's NEXTCLK: "External clock signal on OSCIN". DS6120
/// rev 15 table 12, DS7147 rev 10 table 13, DS5855 rev 16 table 12 and DS5839
/// rev 13 table 13.
const EXTCLK: u8 = 1 << 3;

/// Load the option bytes, as the chip does at reset.
async fn load(cx: &Cx<Regs>) -> Result<(), PeripheralFault> {
    let options = cx.regs(|regs| regs.memories.options.clone());
    let (mut ubc, mut nubc, mut afr, mut nafr) = (0x00, 0xFF, 0x00, 0xFF);
    let (mut opt3, mut nopt3) = (0x00, 0xFF);
    let (mut opt4, mut nopt4) = (0x00, 0xFF);
    let (mut hsecnt, mut nhsecnt) = (0x00, 0xFF);
    for option in options {
        let value = cx.bus_read(option.addr, Size::Byte).await;
        let value = value.expect("the FLASH reads the option bytes") as u8;
        if option.forbidden.iter().any(|&set| value & set == set) {
            return Err(PeripheralFault::Undefined {
                what: "option bits that the datasheet forbids setting together",
            });
        }
        match &option.name[..] {
            "OPT0" => {}
            "OPT1" => ubc = value,
            "NOPT1" => nubc = value,
            "OPT2" => afr = value,
            "NOPT2" => nafr = value,
            "OPT3" if value & !option.defined() != 0 => {
                return Err(PeripheralFault::Undefined {
                    what: "an option bit that the datasheet reserves",
                });
            }
            "OPT3" => opt3 = value,
            "NOPT3" => nopt3 = value,
            "OPT4" if (value ^ option.shipped) & !EXTCLK == 0 => opt4 = value,
            "NOPT4" if (value ^ option.shipped) & !EXTCLK == 0 => nopt4 = value,
            "OPT5" => hsecnt = value,
            "NOPT5" => nhsecnt = value,
            name if value != option.shipped => return Err(unshipped(name)),
            _ => {}
        }
    }
    complementary(ubc, nubc)?;
    complementary(afr, nafr)?;
    complementary(opt3, nopt3)?;
    complementary(opt4, nopt4)?;
    complementary(hsecnt, nhsecnt)?;
    if clk::stabilisation_halves(hsecnt).is_none() {
        return Err(PeripheralFault::Undefined {
            what: "a value of HSECNT that the datasheet reserves",
        });
    }
    cx.regs(|regs| regs.remap.check(afr))?;
    cx.access(|regs, bus| {
        let shared = bus.shared_mut::<Shared>();
        (shared.afr, shared.hsecnt, shared.extclk) = (afr, hsecnt, opt4 & EXTCLK != 0);
        regs.load(ubc, nubc)
    })
}

/// Check that an option byte, `value`, and its complement, `complement`,
/// are complementary.
fn complementary(value: u8, complement: u8) -> Result<(), PeripheralFault> {
    match value == !complement {
        true => Ok(()),
        false => Err(PeripheralFault::Unmodelled {
            what: "an option byte and its complement not complementary, which RM0016 rev 14 \
                   section 8.3.6 says causes an EMC reset",
        }),
    }
}

/// What an option byte called `name`, or its complement, other than as
/// shipped faults with.
fn unshipped(name: &str) -> PeripheralFault {
    let what = match name.strip_prefix('N').unwrap_or(name) {
        "OPT4" => "OPT4 or NOPT4 other than as shipped, but for EXTCLK",
        "OPT6" => "OPT6 or NOPT6 other than as shipped",
        "OPT7" => "OPT7 or NOPT7 other than as shipped",
        "OPTBL" => "the bootloader, which OPTBL and NOPTBL other than as shipped can enable",
        _ => "an option byte other than as shipped",
    };
    PeripheralFault::Unmodelled { what }
}

/// Whether the bytes at `addrs` are all erased, 0x00.
async fn erased(cx: &Cx<Regs>, addrs: Range<u32>) -> bool {
    let mut erased = true;
    for addr in addrs {
        let byte = cx.bus_read(addr, Size::Byte).await;
        erased &= byte.expect("the FLASH reads its own memories") == 0;
    }
    erased
}

impl Regs {
    /// Whether the flash stays in operating mode in Halt mode, FLASH_CR1's
    /// HALT, rather than in power-down. Section 4.8.1.
    pub fn operating_in_halt(&self) -> bool {
        self.cr1 & HALT != 0
    }

    /// Whether the flash stays in operating mode in Active-halt mode,
    /// FLASH_CR1's AHALT clear, rather than in power-down. Section 4.8.1.
    pub fn operating_in_active_halt(&self) -> bool {
        self.cr1 & AHALT == 0
    }

    /// What the core cannot do now. Sections 4.6.1 and 4.6.4.
    pub fn busy(&self) -> Busy {
        let loading = self.cr2 & (PRG | FPRG | ERASE) != 0;
        let Some((area, kind)) = self.busy else { return Busy { loading, ..Busy::default() } };
        let program = area == Area::Program || !self.density.read_while_write();
        Busy { program, data: true, interrupts: kind.block(), loading }
    }

    /// Take UBC and NUBC, the option bytes of the user boot code area.
    fn load(&mut self, ubc: u8, nubc: u8) -> Result<(), PeripheralFault> {
        let Some(pages) = self.density.ubc_pages(ubc) else {
            return Err(PeripheralFault::Undefined {
                what: "a value of UBC that the datasheet reserves",
            });
        };
        let program = &self.memories.program;
        let end = program.start + (pages * self.density.page()).min(program.len() as u32);
        self.boot = program.start..end;
        self.fpr = ubc;
        self.nfpr = nubc;
        Ok(())
    }

    /// The end of programming at `cx.cycle`: EOP is set, and so are WPRG
    /// and NWPRG back. The answer to the access that waits for it.
    fn finish(&mut self, cx: &mut BusCx) -> Option<Result<u32, PeripheralFault>> {
        self.busy = None;
        self.cr2 &= !MODES;
        self.ncr2 |= MODES;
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
        let memories = &self.memories;
        match addr {
            _ if memories.program.contains(&addr) => Some(Area::Program),
            _ if memories.data.contains(&addr) => Some(Area::Data),
            _ if memories.option.contains(&addr) => Some(Area::Option),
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

    /// Whether FLASH_CR2 and FLASH_NCR2 select the same mode, and which,
    /// with OPT.
    fn mode(&self) -> Result<u8, PeripheralFault> {
        let mode = self.cr2 & (OPT | MODES);
        if mode != !self.ncr2 & (OPT | MODES) {
            return Err(PeripheralFault::Unmodelled {
                what: "programming with FLASH_CR2 and FLASH_NCR2 not complementary",
            });
        }
        Ok(mode)
    }

    /// Whether a write of `area` at `addr` with `mode` is one the model
    /// has. Sections 4.4.6 and 4.6.5.
    fn check_option(&self, area: Area, addr: u32, mode: u8) -> Result<(), PeripheralFault> {
        let what = match (area, mode & OPT != 0) {
            (Area::Option, false) => "a write to the option bytes without OPT in FLASH_CR2",
            (Area::Option, true) if mode != OPT => {
                "programming the option bytes other than a byte at a time"
            }
            (Area::Option, true) if self.is_rop(addr) => {
                "a write to ROP by the program, which the datasheets leave to SWIM"
            }
            (Area::Program | Area::Data, true) => {
                "a write to the flash or the data EEPROM with OPT in FLASH_CR2"
            }
            _ => return Ok(()),
        };
        Err(PeripheralFault::Unmodelled { what })
    }

    /// Whether `addr` is OPT0, ROP.
    fn is_rop(&self, addr: u32) -> bool {
        self.memories.options.iter().any(|option| option.name == "OPT0" && option.addr == addr)
    }

    /// A write of `value` to `addr` in `area`, the memory: program it.
    fn write_memory(
        &mut self,
        area: Area,
        addr: u32,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.busy.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "a write to the flash or data EEPROM while one is being programmed",
            });
        }
        let mode = self.mode()?;
        self.check_option(area, addr, mode)?;
        let (kind, size) = match mode & MODES {
            0 => (Kind::Byte, 1),
            WPRG => (Kind::Word, 4),
            ERASE => (Kind::Erase, 4),
            FPRG => (Kind::FastBlock, self.density.block()),
            PRG => (Kind::Block, self.density.block()),
            _ => {
                return Err(PeripheralFault::Unmodelled {
                    what: "programming with more than one mode of FLASH_CR2 set",
                });
            }
        };
        // Table 6, note 5: "The option bytes are write protected (locked)
        // until the correct MASS key is written in the FLASH_DUKR".
        let unlocked = match area {
            Area::Program => PUL,
            Area::Data | Area::Option => DUL,
        };
        if self.iapsr & unlocked == 0 || self.boot.contains(&addr) {
            // Section 4.6.2: "WR_PG_DIS is set when the software has tried
            // to write to a protected page. In this case, the write
            // procedure is not performed."
            self.raise(WR_PG_DIS, cx.cycle);
            return Ok(());
        }
        // Section 4.6.3: "the 4 bytes of the word to be programmed must be
        // loaded starting with the first address", and section 4.6.4: "the
        // block of data to be programmed must be loaded sequentially".
        let next = self.latch.last().map_or(addr & !(size - 1), |&(last, _)| last + 1);
        if addr != next {
            return Err(PeripheralFault::Unmodelled {
                what: "a word or block of the flash written other than in order from its \
                       first byte",
            });
        }
        // Section 4.6.4: "The block is then erased by writing '0x00 00 00
        // 00' to any word inside the block."
        if kind == Kind::Erase && value != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "erasing a block of the flash with a word other than 0x00000000",
            });
        }
        self.latch.push((addr, value));
        if self.latch.len() < size as usize {
            return Ok(());
        }
        let mut bytes = std::mem::take(&mut self.latch);
        if kind == Kind::Erase {
            let block = addr & !(self.density.block() - 1);
            bytes = (block..block + self.density.block()).map(|addr| (addr, 0)).collect();
        }
        // Sections 4.6.2 and 4.6.3: the application stops while a byte or a
        // word of the program memory is programmed, and of the data EEPROM
        // without read-while-write. A block is loaded from RAM, which the
        // core runs on from.
        let stalls = area == Area::Program || !self.density.read_while_write();
        if !kind.block() && stalls {
            cx.defer()?;
            self.waiting = Some(Waiting::Memory);
        }
        // Section 4.8.8, EOP: "cleared ... when a new write/erase operation
        // starts".
        self.iapsr &= !EOP;
        self.busy = Some((area, kind));
        self.operation = Some(Operation { bytes, kind, fix: self.cr1 & FIX != 0 });
        Ok(())
    }

    /// Whether an access to the register at `offset` waits for the end of
    /// programming: "Any access to Flash control registers FLASH_CR1 and
    /// FLASH_CR2 while writing to the memory stalls the CPU" (section
    /// 4.6.1).
    fn stalls(&self, offset: u32) -> bool {
        self.busy.is_some() && matches!(offset, CR1 | CR2)
    }

    fn reserved(value: u8, bits: u8) -> Result<(), PeripheralFault> {
        match value & !bits {
            0 => Ok(()),
            _ => Err(PeripheralFault::Unmodelled { what: "setting a reserved bit of the FLASH" }),
        }
    }

    fn write_register(&mut self, offset: u32, value: u8) -> Result<(), PeripheralFault> {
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
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        }
        Ok(())
    }

    fn read_register(&mut self, offset: u32) -> Result<u8, PeripheralFault> {
        Ok(match offset {
            CR1 => self.cr1,
            CR2 => self.cr2,
            NCR2 => self.ncr2,
            FPR => self.fpr,
            NFPR => self.nfpr,
            IAPSR => {
                let hvoff = if self.busy.is_none() { HVOFF } else { 0 };
                let value = self.iapsr | hvoff;
                self.iapsr &= !(EOP | WR_PG_DIS);
                value
            }
            // "It returns 0x00 when read" (sections 4.8.6 and 4.8.7).
            PUKR | DUKR => 0x00,
            _ => return Err(PeripheralFault::BadDataAddress { addr: self.base + offset }),
        })
    }
}

/// What an access wider than a byte faults with.
const WIDE: &str = "an access to the FLASH wider than a byte";

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: WIDE });
        }
        // The core reads the memories directly.
        let offset = addr.checked_sub(self.base).ok_or(PeripheralFault::BadDataAddress { addr })?;
        if self.stalls(offset) {
            cx.defer()?;
            self.waiting = Some(Waiting::Read(offset));
            return Ok(0);
        }
        self.read_register(offset).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if size != Size::Byte {
            return Err(PeripheralFault::Unmodelled { what: WIDE });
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
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            self.cr1 & IE != 0 && self.iapsr & (EOP | WR_PG_DIS) != 0 && self.raised_at < cycle;
        if requested { 1 << self.irq } else { 0 }
    }

    /// Halt mode while a memory is programmed is not modelled.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.busy.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "Halt mode while a memory is programmed",
            });
        }
        Ok(false)
    }
}

#[cfg(test)]
mod tests;
