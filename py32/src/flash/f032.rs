//! The PY32F032's flash memory interface: PY32F032 Reference Manual (Chinese)
//! V0.3 ("RM") chapter 4.
//!
//! It works as the PY32F030's does (see [`crate::flash`]): pages of 128 bytes
//! that are programmed word by word, erases of a page, a sector of 4 KB and all
//! of the flash, the page of user data that 0xAA55 locks, and the option bytes
//! that firmware programs through registers. The registers are others:
//!
//! - LATENCY goes up to 3, which 72 MHz does not need (section 4.7.1).
//! - The timing is in cycles of an HSI of 4 MHz, whatever the HSI's frequency
//!   is, so firmware has nothing to copy from the factory's bytes. The
//!   registers ignore writes while LOCK is set (sections 4.7.11 to 4.7.19).
//! - EOP is set whether or not EOPIE is (section 4.7.4).
//! - The option bytes are six words, and FLASH_OPTR shows two of them. A write
//!   to 0x1FFF_0F80 programs them (section 4.3.2.1).
//! - There is no SDK area. FLASH_PCROPR has an area that the chip only runs
//!   code from, and FLASH_SECR one that SECPROT closes until the next power
//!   reset (section 4.5.3).
//!
//! # Read protection
//!
//! At level 1, firmware that the chip booted from the main flash can do all it
//! could without (section 4.5.1). Booting from the SRAM is a fault: see
//! [`crate::gpio`]. At level 2 the chip boots from the main flash alone, and
//! programming the option bytes sets WRPERR. Going from level 1 to 0 erases the
//! main flash.
//!
//! BOOT_LOCK has the chip boot from the main flash too, whatever BOOT0 is
//! (section 4.5.3.3). Clearing it "is only possible" at level 0 or on the way
//! to it.
//!
//! # As shipped
//!
//! The production values that section 4.3.1 prints for WRP, PCROP and SECR
//! would protect all of a new chip, or do not fit the words' own drawings. The
//! model has no protection as shipped, as sections 4.7.6 to 4.7.9 have the
//! registers.
// TODO: read the option bytes of a new chip.
//!
//! # Not modelled
//!
//! A fault: a PCROP area that is loaded, as the manual does not say what a read
//! of it gives, SECPROT with an area, whose size sections 4.5.3.2 and 4.7.9
//! have one page apart, clearing BOOT_LOCK at level 1, another timing than that
//! after reset, the flash's sleep (FLASH_LPCR SLEEP_EN), other
//! times for low-power run mode (LPRUN_ENTERT and LPRUN_EXITT), another WWDG_SW
//! or SWD_MODE than the chip was built with, and what the PY32F030's model
//! refuses.
// TODO: check on hardware what a read of the PCROP area gives, and the size of
// the secure area.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_stm32::rcc::lanes;
use microsim_stm32::reset::Thresholds;
use microsim_stm32::{
    BootMemory, Context, LoadedOptions, ModelledRegister, Names, PeripheralDescription, Shared,
};

use super::{
    BSY, EOP, EOPIE, ERRIE, KEYS, LOCK, MER, OBL_LAUNCH, OPTION_KEYS, OPTLOCK, OPTSTRT, OPTVERR,
    PER, PG, PGSTRT, SER, UNPROTECTED, UPGSTRT, USER_LOCK, USER_PAGE, WRPERR, brown_out_levels,
    key, refused, with_complement,
};
use crate::Description;
use crate::f0::nrst_mode;
use crate::pwr::HYSTERESIS;

pub mod reg {
    pub use crate::flash::reg::{ACR, CR, KEYR, OPTKEYR, OPTR, SR, TS0};
    pub const WRPR: u32 = 0x28;
    pub const PCROPR: u32 = 0x2C;
    pub const SECR: u32 = 0x30;
    pub const LPCR: u32 = 0x90;
}

// FLASH_SR, section 4.7.4, where it differs from the PY32F030's.
const RDERR: u32 = 1 << 11;
const USERLOCK: u32 = 1 << 28;

// FLASH_CR, section 4.7.5, the same.
const UPG: u32 = 1 << 4;
const UPER: u32 = 1 << 5;
const RDERRIE: u32 = 1 << 22;
const SECPROT: u32 = 1 << 28;
/// The bits that select an operation.
const MODES: u32 = PG | PER | MER | SER | UPG | UPER;
const STARTS: u32 = PGSTRT | UPGSTRT;
/// The bits that may change while a page is written, but for those that start
/// its operation.
const FREE: u32 = EOPIE | ERRIE | RDERRIE;
const CR_BITS: u32 = MODES | STARTS | OPTSTRT | FREE | OBL_LAUNCH | SECPROT | OPTLOCK | LOCK;

// FLASH_OPTR, section 4.7.6.
const RDP: u32 = 0xFF;
const LEVEL_2: u32 = 0xCC;
const NRST_MODE: u32 = 1 << 10;
const IWDG_STOP: u32 = 1 << 13;
const IWDG_SW: u32 = 1 << 14;
const WWDG_SW: u32 = 1 << 15;
const NBOOT1: u32 = 1 << 17;
const BOOT_LOCK: u32 = 1 << 20;
const BOR_EN: u32 = 1 << 21;
/// The shift of BOR_LEV, which this section calls BOR_OPCR.
const BOR_LEV: u32 = 22;
const SWD_MODE: u32 = 0b11 << 25;

/// Sections 4.1 and 4.5.2.
const PAGE: u32 = 128;
const SECTOR: u32 = 4096;
/// Section 4.2.1. A write to the option bytes' first word programs them.
const USER_DATA: u32 = 0x1FFF_0E00;
const OPTIONS: u32 = 0x1FFF_0F80;

/// FLASH_OPTR, FLASH_WRPR, FLASH_PCROPR and FLASH_SECR.
type Options = [u32; 4];
const USER: usize = 0;
const WRP: usize = 1;
const PCROP: usize = 2;
const SEC: usize = 3;
/// Their bits that are not reserved.
const OPTION_BITS: Options = [0x07F2_E4FF, 0xFFFF, 0x01FF_01FF, 0x01FF];

/// The registers of the timing, FLASH_TS0 to FLASH_ACLK2PW, after reset, and
/// their bits: sections 4.7.11 to 4.7.19.
const TIMING: [u32; 9] = [0x1E, 0x48, 0x1E, 0x120, 0x1E, 0x36B0, 0xFA0, 0x320, 0xD];

/// FLASH_LPCR after reset, section 4.7.10. The table under it has 6 for
/// LPRUN_EXITT and LPRUN_ENTERT, which the register's reset value has at 0.
const LPCR_RESET: u32 = 0x2800;
/// LPRUN_EXITT, LPRUN_ENTERT and SLEEP_TIME.
const LPCR_BITS: u32 = 0x0077_FF00;

/// The registers, with their reset values.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACR", offset: reg::ACR, reset: Some(0) },
    ModelledRegister { name: "KEYR", offset: reg::KEYR, reset: Some(0) },
    ModelledRegister { name: "OPTKEYR", offset: reg::OPTKEYR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(LOCK | OPTLOCK) },
    ModelledRegister { name: "OPTR", offset: reg::OPTR, reset: None },
    ModelledRegister { name: "WRPR", offset: reg::WRPR, reset: None },
    ModelledRegister { name: "PCROPR", offset: reg::PCROPR, reset: None },
    ModelledRegister { name: "SECR", offset: reg::SECR, reset: None },
    ModelledRegister { name: "LPCR", offset: reg::LPCR, reset: Some(LPCR_RESET) },
    ModelledRegister { name: "TS0", offset: 0x100, reset: Some(TIMING[0]) },
    ModelledRegister { name: "TS1", offset: 0x104, reset: Some(TIMING[1]) },
    ModelledRegister { name: "TS2P", offset: 0x108, reset: Some(TIMING[2]) },
    ModelledRegister { name: "TPS3", offset: 0x10C, reset: Some(TIMING[3]) },
    ModelledRegister { name: "TS3", offset: 0x110, reset: Some(TIMING[4]) },
    ModelledRegister { name: "ERSTPE", offset: 0x114, reset: Some(TIMING[5]) },
    ModelledRegister { name: "PRGTPE", offset: 0x118, reset: Some(TIMING[6]) },
    ModelledRegister { name: "PRETPE", offset: 0x11C, reset: Some(TIMING[7]) },
    ModelledRegister { name: "ACLK2PW", offset: 0x120, reset: Some(TIMING[8]) },
];

/// Add the flash memory interface, which programs the chip's flash.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[user, boot] = cx.options.as_slice() else { panic!("the options are two words") };
    let &[irq] = description.interrupts.as_slice() else { panic!("FLASH has one interrupt") };
    let loaded = [boot << 16 | user, 0xFFFF, 0x0000_01FF, 0];
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        flash: chip.flash,
        program_time: cx.time("tprog"),
        erase_time: cx.time("tERASE"),
        brown_out: brown_out_levels(cx),
        built: loaded,
        programmed: loaded,
        loaded,
        options: loaded,
        user: [u32::MAX; 32],
        user_is_locked: false,
        cr: LOCK | OPTLOCK,
        sr: 0,
        raised_at: 0,
        first_key: false,
        first_option_key: false,
        low_power: LPCR_RESET,
        timing: TIMING,
        written: None,
        operation: None,
        busy: false,
        waiting: false,
        interrupted: false,
    };
    cx.shared.loaded = regs.options_for_others();
    let last = description.base + description.size - 1;
    let peripheral = Async::new(regs, behaviour);
    let id = cx.builder.peripheral(&description.name, description.base, last, peripheral);
    cx.builder.programs(id, "flash");
    cx.builder.claim(id, OPTIONS, OPTIONS + (PAGE - 1));
    cx.builder.claim(id, USER_DATA, USER_DATA + (USER_PAGE - 1));
}

/// The words of the option bytes that hold `options`, and where they are in
/// their page, each with its complement: table 4-3.
fn option_page([user, wrp, pcrop, sec]: Options) -> [(u32, u32); 6] {
    let halves =
        [user & 0xFFFF, user >> 16, wrp, pcrop & 0xFFFF, pcrop >> 16, sec].map(with_complement);
    let offsets = [0x00, 0x04, 0x10, 0x14, 0x18, 0x1C];
    [0, 1, 2, 3, 4, 5].map(|word| (offsets[word], halves[word]))
}

async fn behaviour(cx: Cx<Regs>) {
    if cx.regs(|regs| regs.interrupted) {
        cx.fault(PeripheralFault::Undefined {
            what: "the flash's contents after a reset during a program or erase operation",
        });
    }
    if let Some(what) = cx.regs(|regs| regs.unmodelled_option()) {
        cx.fault(PeripheralFault::Unmodelled { what });
    }
    loop {
        if let Some(operation) = cx.regs(|regs| regs.operation.take()) {
            run(&cx, operation).await;
            continue;
        }
        // A flag requests the interrupt from the cycle after it rose.
        let request = cx.regs(|regs| regs.raised_at + 1);
        let request = (request > cx.now()).then(|| cx.until(request));
        first(std::iter::once(cx.written()).chain(request)).await;
    }
}

/// See an operation through, and answer the access that waited for its end.
async fn run(cx: &Cx<Regs>, operation: Operation) {
    if let Operation::Program { page, words } = &operation {
        for index in 0..words.len() {
            let addr = page + 4 * index as u32;
            // Section 4.2.3: the flash "only supports writing 0", and is 1 once
            // erased.
            let word = match cx.regs(|regs| is_user(addr).then(|| regs.user[index])) {
                Some(word) => word,
                None => cx.bus_read(addr, Size::Word).await.expect("the flash is open"),
            };
            if word != u32::MAX {
                return cx.fault(PeripheralFault::Undefined {
                    what: "programming a page of the flash that is not erased",
                });
            }
        }
    }
    let start = cx.access(|regs, bus| {
        bus.memory(MemoryRequest::Close(regs.flash.0));
        bus.clock.time_of_edge(bus.cycle)
    });
    let end = start + cx.regs(|regs| regs.duration(&operation));
    loop {
        let cycle = cx.nets(|_, clock| clock.edge_at_or_after(end));
        // Section 4.2.3: "the HSI has to be on".
        if cx.access(|_, bus| bus.shared::<Shared>().hsi).is_none() {
            return cx.fault(PeripheralFault::Undefined {
                what: "a program or erase operation while RCC switches the HSI off",
            });
        }
        if cx.access(|_, bus| bus.shared::<Shared>().low_power_run) {
            return cx.fault(PeripheralFault::Undefined {
                what: "a program or erase operation in low-power run mode",
            });
        }
        if cx.now() >= cycle {
            break;
        }
        first([cx.until(cycle), cx.clock_changed()]).await;
    }
    cx.access(|regs, bus| regs.finish(operation, bus));
    if !cx.regs(|regs| std::mem::take(&mut regs.waiting)) {
        return;
    }
    let access = cx.deferred().await;
    let answer = if cx.access(|regs, bus| regs.is_flash(access.addr, bus)) {
        Ok(cx.bus_read(access.addr, access.size).await.expect("the flash is open"))
    } else {
        cx.access(|regs, bus| regs.perform(&access, bus))
    };
    cx.answer(access, answer);
}

/// What the controller does to a memory.
#[derive(Clone, Debug)]
enum Operation {
    Program {
        page: u32,
        words: Vec<u32>,
    },
    Erase {
        first: u32,
        size: u32,
    },
    /// Program the option bytes, after erasing all of the flash if `erase`.
    Options {
        options: Options,
        erase: bool,
    },
}

/// The registers.
#[derive(Clone)]
struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    /// Where the main flash is, and its size.
    flash: (u32, u32),
    /// The chip's tprog and tERASE.
    program_time: Time,
    erase_time: Time,
    /// VBOR1 to VBOR8: what VCC has to rise above, by BOR_LEV.
    brown_out: [Voltage; 8],
    /// The options that the chip was built with, those that are programmed,
    /// those that were loaded last, and what the registers hold.
    built: Options,
    programmed: Options,
    loaded: Options,
    options: Options,
    /// The page of user data, and whether the last power reset locked it.
    user: [u32; 32],
    user_is_locked: bool,
    cr: u32,
    /// FLASH_SR without BSY and USERLOCK.
    sr: u32,
    /// The cycle at which a flag of FLASH_SR last rose.
    raised_at: u64,
    first_key: bool,
    first_option_key: bool,
    /// FLASH_LPCR.
    low_power: u32,
    timing: [u32; 9],
    /// The page that is being written, and its words so far.
    written: Option<(u32, Vec<u32>)>,
    /// The operation that was started, until the function takes it.
    operation: Option<Operation>,
    busy: bool,
    /// An access was deferred until the operation is over.
    waiting: bool,
    /// A reset came during an operation.
    interrupted: bool,
}

/// Whether `addr` is in the page of user data.
fn is_user(addr: u32) -> bool {
    (USER_DATA..USER_DATA + USER_PAGE).contains(&addr)
}

/// Whether there is a PCROP area: "PCROPSR > PCROPER: no PCROP area" (section
/// 4.5.3.1).
fn has_pcrop(options: Options) -> bool {
    options[PCROP] & 0x1FF <= options[PCROP] >> 16
}

impl Regs {
    /// Whether `addr` is in the main flash, or where it shows at 0.
    fn is_flash(&self, addr: u32, cx: &BusCx) -> bool {
        let (start, size) = self.flash;
        let shown = if cx.shared::<Shared>().at_zero == BootMemory::Flash { size } else { 0 };
        addr < shown || (start..start + size).contains(&addr)
    }

    /// The option that was loaded with a value that the model cannot follow.
    fn unmodelled_option(&self) -> Option<&'static str> {
        let changed = self.loaded[USER] ^ self.built[USER];
        if changed & WWDG_SW != 0 {
            return Some("a WWDG_SW that firmware changed (FLASH_OPTR)");
        }
        if changed & SWD_MODE != 0 {
            return Some("other pins for SWD that firmware chose (FLASH_OPTR SWD_MODE)");
        }
        has_pcrop(self.loaded).then_some("a PCROP area of the flash (FLASH_PCROPR)")
    }

    /// The level of the read protection that `options` have, section 4.5.1.
    fn level(options: Options) -> u32 {
        match options[USER] & RDP {
            UNPROTECTED => 0,
            LEVEL_2 => 2,
            _ => 1,
        }
    }

    /// The loaded options that others go by.
    fn options_for_others(&self) -> LoadedOptions {
        let user = self.loaded[USER];
        let nrst = u32::from(user & NRST_MODE != 0);
        let level = Regs::level(self.loaded);
        let brown_out = (user & BOR_EN != 0).then(|| {
            let rising = self.brown_out[(user >> BOR_LEV & 0b111) as usize];
            Thresholds { rising, falling: Voltage::from_uv(rising.as_uv() - HYSTERESIS.as_uv()) }
        });
        LoadedOptions {
            nrst_mode: nrst_mode(nrst).expect("both values have a mode"),
            hardware_watchdog: user & IWDG_SW == 0,
            watchdog_freezes: user & IWDG_STOP == 0,
            brown_out,
            nboot1: user & NBOOT1 != 0,
            boot: BootMemory::Flash,
            // Section 4.5.1: at level 2 the chip "can only boot from the main
            // flash".
            boot_is_locked: user & BOOT_LOCK != 0 || level == 2,
            read_protected: level != 0,
            standby_resets: false,
        }
    }

    fn duration(&self, operation: &Operation) -> Time {
        match operation {
            Operation::Program { .. } => self.program_time,
            Operation::Erase { .. } => self.erase_time,
            // Section 4.3.2.1: the hardware first erases the page of the option
            // bytes, and then programs it.
            Operation::Options { erase, .. } => {
                let flash = if *erase { self.erase_time } else { Time::ZERO };
                flash + self.erase_time + self.program_time
            }
        }
    }

    // ---- operations ----

    /// Start an operation, if the HSI and the timing registers allow it.
    fn start(&mut self, operation: Operation, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if cx.shared::<Shared>().hsi.is_none() {
            return refused("programming or erasing the flash with the HSI off (RCC_CR HSION)");
        }
        if self.timing != TIMING {
            return refused(
                "programming or erasing the flash with another timing in FLASH_TS0 to \
                 FLASH_ACLK2PW than after reset",
            );
        }
        self.operation = Some(operation);
        self.busy = true;
        Ok(())
    }

    /// An operation is over: change the memory, and open the flash again.
    fn finish(&mut self, operation: Operation, cx: &mut BusCx) {
        let erase = |(addr, size): (u32, u32), cx: &mut BusCx| {
            cx.memory(MemoryRequest::Program { addr, data: vec![0xFF; size as usize] });
        };
        match operation {
            Operation::Program { page, words } if is_user(page) => {
                self.user.copy_from_slice(&words);
            }
            Operation::Erase { first, .. } if is_user(first) => self.user.fill(u32::MAX),
            Operation::Program { page, words } => {
                let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
                cx.memory(MemoryRequest::Program { addr: page, data });
            }
            Operation::Erase { first, size } => erase((first, size), cx),
            Operation::Options { options, erase: all } => {
                if all {
                    erase(self.flash, cx);
                }
                self.programmed = options;
                // Section 4.3.2.2: the registers go on showing the options that
                // were loaded last.
                self.options = self.loaded;
            }
        }
        cx.memory(MemoryRequest::Open(self.flash.0));
        self.busy = false;
        self.cr &= !(STARTS | OPTSTRT);
        self.raise(EOP, cx);
    }

    fn raise(&mut self, flag: u32, cx: &BusCx) {
        self.sr |= flag;
        self.raised_at = cx.cycle;
    }

    /// Whether the write protection has any of `sectors`, a bit each, which
    /// sets WRPERR.
    fn protected(&mut self, sectors: u32, cx: &BusCx) -> bool {
        let protected = !self.loaded[WRP] & sectors != 0;
        if protected {
            self.refuse_write(cx);
        }
        protected
    }

    /// Set WRPERR in place of an operation.
    fn refuse_write(&mut self, cx: &BusCx) {
        self.raise(WRPERR, cx);
        self.cr &= !(STARTS | OPTSTRT);
    }

    /// The core writes a word to the flash or the user data, which FLASH_CR
    /// gives its meaning.
    fn flash_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if cx.outside() {
            return refused("a write to the flash by a debugger or a DMA");
        }
        if self.busy {
            return refused("a write to the flash while FLASH_SR's BSY is set");
        }
        if size != Size::Word {
            return refused("a write to the flash narrower than a word, which is a HardFault");
        }
        if self.cr & OPTSTRT != 0 {
            return refused("a write to the flash with FLASH_CR's OPTSTRT set");
        }
        if is_user(addr) {
            // Sections 4.7.4 and 4.7.5.
            return match self.cr & MODES {
                UPG => self.page_write(addr, value, 0, cx),
                UPER if self.user_is_locked => {
                    self.refuse_write(cx);
                    Ok(())
                }
                UPER => self.start(Operation::Erase { first: USER_DATA, size: USER_PAGE }, cx),
                _ => refused("a write to the user data without FLASH_CR's UPG or UPER alone"),
            };
        }
        let (start, flash_size) = self.flash;
        let Some(offset) = addr.checked_sub(start) else {
            return refused("a write to the flash through its addresses from 0");
        };
        let sector = 1 << (offset / SECTOR);
        let (first, size, sectors) = match self.cr & MODES {
            0 => return refused("a write to the flash with no operation selected in FLASH_CR"),
            PG => return self.page_write(addr, value, sector, cx),
            PER => (addr & !(PAGE - 1), PAGE, sector),
            SER => (addr & !(SECTOR - 1), SECTOR, sector),
            // Section 4.5.2: "even if only one area is set as write-protected,
            // the mass erase does not work".
            MER => (start, flash_size, OPTION_BITS[WRP]),
            _ => return refused("an operation in FLASH_CR that is not for the main flash alone"),
        };
        if self.protected(sectors, cx) {
            return Ok(());
        }
        self.start(Operation::Erase { first, size }, cx)
    }

    /// The core writes a word of a page that is to be programmed. The last one
    /// starts the operation: sections 4.2.3.3 and 4.4.2.
    fn page_write(
        &mut self,
        addr: u32,
        value: u32,
        sector: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (first, words) = self.written.get_or_insert((addr & !(PAGE - 1), vec![]));
        if addr != *first + 4 * words.len() as u32 {
            return refused(
                "a page of the flash that is not written word by word from its first to its last",
            );
        }
        words.push(value);
        if words.len() < (PAGE / 4) as usize {
            return Ok(());
        }
        let user = is_user(addr);
        if self.cr & if user { UPGSTRT } else { PGSTRT } == 0 {
            return refused(
                "the last word of a page of the flash without FLASH_CR's PGSTRT, or UPGSTRT for \
                 the user data",
            );
        }
        let (page, words) = self.written.take().expect("a word was written");
        if user && self.user_is_locked {
            self.refuse_write(cx);
            return Ok(());
        }
        if self.protected(sector, cx) {
            return Ok(());
        }
        self.start(Operation::Program { page, words }, cx)
    }

    /// Program the option bytes with what their registers hold, section
    /// 4.3.2.1.
    fn options_start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.busy {
            return refused("a write to the option bytes while FLASH_SR's BSY is set");
        }
        if self.cr & OPTSTRT == 0 {
            return refused("a write to the option bytes with FLASH_CR's OPTSTRT clear");
        }
        if self.cr & MODES != 0 {
            return refused("programming the option bytes with another operation in FLASH_CR");
        }
        let (new, loaded) = (self.options, self.loaded);
        let [from, to] = [loaded, new].map(Regs::level);
        // Section 4.5.1: "Trying to change the option bytes sets WRPERR".
        if from == 2 {
            self.refuse_write(cx);
            return Ok(());
        }
        if Regs::level(self.programmed) != from && Regs::level(self.programmed) != to {
            return refused(
                "taking back a read protection that was programmed but never loaded (FLASH_OPTR \
                 RDP)",
            );
        }
        if loaded[USER] & !new[USER] & BOOT_LOCK != 0 && from != 0 && to != 0 {
            return refused("clearing BOOT_LOCK with the read protection on (FLASH_OPTR)");
        }
        let erase = from == 1 && to == 0;
        if erase && loaded[WRP] != OPTION_BITS[WRP] {
            return refused(
                "the erase of the flash that comes with taking back its read protection, with \
                 sectors under write protection (FLASH_WRPR)",
            );
        }
        self.start(Operation::Options { options: new, erase }, cx)
    }

    // ---- registers ----

    fn register_read(&self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::ACR => cx.shared::<Shared>().clocks.flash_latency(),
            // "All register bits are write-only and read as 0."
            reg::KEYR | reg::OPTKEYR => 0,
            reg::SR => {
                let locked = if self.user_is_locked { USERLOCK } else { 0 };
                self.sr | locked | if self.busy { BSY } else { 0 }
            }
            reg::CR => self.cr,
            reg::OPTR => self.options[USER],
            reg::WRPR => self.options[WRP],
            reg::PCROPR => self.options[PCROP],
            reg::SECR => self.options[SEC],
            reg::LPCR => self.low_power,
            offset => self.timing[self.timing_index(offset)?],
        })
    }

    fn timing_index(&self, offset: u32) -> Result<usize, PeripheralFault> {
        let index = offset.checked_sub(reg::TS0).map(|offset| (offset / 4) as usize);
        index.filter(|&index| index < TIMING.len()).ok_or(self.names.no_model(offset))
    }

    /// Write FLASH_CR, section 4.7.5. It ignores writes while it is locked, and
    /// those to OPTSTRT while the option bytes are.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        // As on the PY32F030, whose manual says the same of the bit.
        if value & OBL_LAUNCH != 0 && self.cr & (LOCK | OPTLOCK) != 0 {
            return refused("setting FLASH_CR's OBL_LAUNCH while OPTLOCK is set");
        }
        if self.cr & LOCK != 0 {
            return Ok(());
        }
        if value & !CR_BITS != 0 {
            return refused("setting a reserved bit of FLASH_CR");
        }
        if value & SECPROT != 0 && self.loaded[SEC] != 0 {
            return refused("closing the secure area of the flash (FLASH_CR SECPROT)");
        }
        let settable = if self.cr & OPTLOCK == 0 { OPTSTRT } else { 0 };
        // LOCK, OPTLOCK and SECPROT can only be set.
        let mut cr = value & (MODES | STARTS | FREE | LOCK | settable)
            | (self.cr | value) & (OPTLOCK | SECPROT);
        if value & LOCK != 0 {
            cr |= OPTLOCK;
        }
        // Section 4.7.5: these "cannot be written in lprun mode".
        if cx.shared::<Shared>().low_power_run {
            let kept = MODES | STARTS | OPTSTRT;
            cr = cr & !kept | self.cr & kept;
        }
        let words = self.written.as_ref().map_or(0, |(_, words)| words.len());
        if words != 0 && (cr ^ self.cr) & !(FREE | STARTS) != 0 {
            return refused("a change of FLASH_CR's operation or lock with part of a page written");
        }
        let before_last = words + 1 == (PAGE / 4) as usize;
        let rises =
            |start, program| cr & !self.cr & start != 0 && !(before_last && cr & program != 0);
        if rises(PGSTRT, PG) || rises(UPGSTRT, UPG) {
            return refused(
                "setting FLASH_CR's PGSTRT or UPGSTRT other than before the last word of a page",
            );
        }
        self.cr = cr;
        if value & OBL_LAUNCH != 0 {
            cx.hold_in_reset(Reset::OptionBytes);
        }
        Ok(())
    }

    /// Write one of the option registers, which OPTLOCK protects (section
    /// 4.5.3).
    fn option_write(&mut self, word: usize, value: u32) -> Result<(), PeripheralFault> {
        // Puya's HAL sets the reserved half of FLASH_WRPR.
        let value = if word == WRP { value & 0xFFFF } else { value };
        if value & !OPTION_BITS[word] != 0 {
            return refused("setting a reserved bit of FLASH_OPTR, FLASH_PCROPR or FLASH_SECR");
        }
        // Section 4.7.9: SEC_SIZE only changes at level 0.
        let ignored = word == SEC && Regs::level(self.loaded) != 0;
        if self.cr & OPTLOCK == 0 && !ignored {
            self.options[word] = value;
        }
        Ok(())
    }

    /// Write a register, all of it.
    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        // Only these say what a write during an operation does.
        if self.busy && !matches!(offset, reg::SR | reg::CR) {
            return refused("a write to a register of FLASH while FLASH_SR's BSY is set");
        }
        match offset {
            reg::KEYR => {
                if self.cr & LOCK == 0 {
                    return refused("a key in FLASH_KEYR while FLASH_CR is not locked");
                }
                if key(value, KEYS, &mut self.first_key)? {
                    self.cr &= !LOCK;
                }
            }
            reg::OPTKEYR => {
                if self.cr & LOCK != 0 || self.cr & OPTLOCK == 0 {
                    return refused(
                        "a key in FLASH_OPTKEYR with FLASH_CR locked or the option bytes unlocked",
                    );
                }
                if key(value, OPTION_KEYS, &mut self.first_option_key)? {
                    self.cr &= !OPTLOCK;
                }
            }
            reg::SR if value & !(EOP | WRPERR | RDERR | OPTVERR | BSY | USERLOCK) != 0 => {
                return refused("setting a reserved bit of FLASH_SR");
            }
            reg::SR => self.sr &= !value,
            reg::CR => return self.cr_write(value, cx),
            reg::OPTR => return self.option_write(USER, value),
            reg::WRPR => return self.option_write(WRP, value),
            reg::PCROPR => return self.option_write(PCROP, value),
            reg::SECR => return self.option_write(SEC, value),
            reg::LPCR if value & !LPCR_BITS != 0 => {
                return refused("the flash's sleep, or a reserved bit (FLASH_LPCR SLEEP_EN)");
            }
            reg::LPCR => {
                for shift in [16, 20] {
                    // The table's reset value is 6, the register's 0.
                    if !matches!(value >> shift & 0b111, 0 | 6) {
                        return refused(
                            "another time into or out of low-power run mode (FLASH_LPCR \
                             LPRUN_ENTERT, LPRUN_EXITT)",
                        );
                    }
                }
                self.low_power = value;
            }
            offset => {
                let index = self.timing_index(offset)?;
                if self.cr & LOCK == 0 {
                    self.timing[index] = value;
                }
            }
        }
        Ok(())
    }

    /// Leave an access of the core until the operation is over.
    fn defer(&mut self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        self.waiting = true;
        Ok(0)
    }

    /// The access that waited, now that the operation is over.
    fn perform(&mut self, access: &Deferred, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match access.write {
            Some(value) => self.write(access.addr, access.size, value, cx).map(|()| 0),
            None => self.read(access.addr, access.size, cx),
        }
    }
}

impl MemoryMapped for Regs {
    /// The flash's memory answers itself, but not while an operation has it
    /// closed.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_flash(addr, cx) {
            return self.defer(cx);
        }
        // Another memory shows there, which ends before the flash would.
        if addr < self.flash.1 {
            return Err(PeripheralFault::BadDataAddress { addr });
        }
        let (mask, shift) = lanes(addr, size);
        let in_options = (OPTIONS..OPTIONS + PAGE).contains(&addr);
        if self.busy && (in_options || is_user(addr)) {
            return self.defer(cx);
        }
        let word = if in_options {
            let offset = (addr - OPTIONS) & !3;
            let words = option_page(self.programmed);
            let Some(&(_, word)) = words.iter().find(|&&(at, _)| at == offset) else {
                return refused("reading a reserved word of the option bytes");
            };
            word
        } else if is_user(addr) {
            self.user[((addr - USER_DATA) / 4) as usize]
        } else {
            self.register_read((addr - self.base) & !3, cx)?
        };
        Ok((word & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_flash(addr, cx) || is_user(addr) {
            return self.flash_write(addr, size, value, cx);
        }
        if addr < self.flash.1 {
            return Err(PeripheralFault::BadDataAddress { addr });
        }
        if (OPTIONS..OPTIONS + PAGE).contains(&addr) {
            if addr == OPTIONS && size == Size::Word {
                return self.options_start(cx);
            }
            return refused("a write to the option bytes but of a word to their first");
        }
        let offset = addr - self.base;
        if offset & !3 == reg::ACR {
            let (mask, shift) = lanes(offset, size);
            let value = self.register_read(reg::ACR, cx)? & !mask | value << shift & mask;
            if value > 0b11 {
                return refused("setting a reserved bit of FLASH_ACR");
            }
            return cx.shared_mut::<Shared>().clocks.flash_latency_set(value);
        }
        if size != Size::Word {
            return refused("a write to a register of FLASH narrower than a word");
        }
        // Section 4.2.3.1: a write to FLASH_CR "stalls the AHB until BSY is
        // cleared".
        if offset == reg::CR && self.busy {
            return self.defer(cx).map(|_| ());
        }
        self.register_write(offset, value, cx)
    }
}

impl Registers for Regs {
    /// Section 4.6, table 4-7.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = |flag, enable| self.sr & flag != 0 && self.cr & enable != 0;
        let requested = requests(EOP, EOPIE) || requests(WRPERR, ERRIE);
        if requested && self.raised_at < cycle { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.busy {
            return refused("Stop mode while FLASH_SR's BSY is set");
        }
        Ok(false)
    }

    /// A power reset and OBL_LAUNCH load the option bytes (section 4.3.2.2),
    /// and a power reset alone clears USERLOCK and SECPROT (sections 4.7.4 and
    /// 4.5.3.2).
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        let loaded = match cause {
            Reset::PowerOn | Reset::OptionBytes => self.programmed,
            _ => self.loaded,
        };
        let (user_is_locked, kept) = match cause {
            Reset::PowerOn => (self.user[0] & 0xFFFF == USER_LOCK, 0),
            _ => (self.user_is_locked, self.cr & SECPROT),
        };
        *self = Regs {
            programmed: self.programmed,
            loaded,
            options: loaded,
            user: self.user,
            user_is_locked,
            cr: initial.cr | kept,
            interrupted: self.busy,
            ..initial.clone()
        };
        // The chip has put back those it was built with.
        cx.shared_mut::<Shared>().options_load(self.options_for_others());
    }

    /// RCC's FLASHRST: see the PY32F030's.
    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.shared_mut::<Shared>().clocks.flash_latency_set(0)?;
        self.reset(initial, Reset::Software, cx);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
