//! The PY32L090's flash memory interface: PY32L090 Reference Manual (Chinese)
//! V0.2 ("RM") chapter 4, and PY32T090 Reference Manual V0.3 ("T090 RM")
//! chapter 4 for what that does not say.
//!
//! It works as the PY32F030's does (see [`crate::flash`]), with pages of 256
//! bytes, sectors of 8 KB and two banks of 128 KB, of which a part with up to
//! 128 KB has the first alone. What differs:
//!
//! - While a bank is programmed or erased, the core and the DMA read the other.
//!   An access of the busy one waits. Only one is programmed or erased at a
//!   time (section 4.1). The option bytes and the user data are of bank 0
//!   (section 4.9.5), and MER0 and MER1 each erase a bank.
//! - LATENCY goes up to 2. The switches of the prefetch buffer and the caches
//!   are kept, as the model does not have what a wait state costs (section
//!   4.9.1).
//! - The timing is in cycles of an HSI of 2 MHz, whatever the HSI's frequency
//!   is, so firmware has nothing to copy from the factory's bytes. The
//!   registers ignore writes while LOCK is set (sections 4.9.12 to 4.9.21).
//! - EOP is set whether or not EOPIE is (section 4.9.4).
//! - The option bytes are eight words, of which FLASH_OPTR shows two. A write
//!   to 0x1FFF_1D00 programs them (section 4.3.10.1).
//!
//! # Protection
//!
//! At level 1 of the read protection, firmware that the chip booted from the
//! main flash can do all it could without (section 4.7.2). There is no level 2.
//! Going from level 1 to 0 erases both banks. Booting from the SRAM is a fault
//! then: see [`crate::gpio`].
//!
//! FLASH_PCROPR0 and FLASH_PCROPR1 have an area of each bank that the chip only
//! runs code from (section 4.7.1). It is neither programmed nor erased, and
//! sets WRPERR instead. Once loaded, an area only grows, but that the way from
//! level 1 to 0 takes it away.
//!
//! BOOT_LOCK has the chip boot from the main flash, whatever BOOT0 is (section
//! 4.3.3).
//!
//! # ECC
//!
//! The model's flash has no bit errors, so ECCC and ECCD in FLASH_ECCR stay 0
//! whether ECC_EN is set or not.
//!
//! The brown-out reset on at the lowest level, BOR_LEV 000, is a finding, by
//! section 9 of Puya's application note AN1112 V1.1.
//!
//! # Not modelled
//!
//! A fault: a data read from a PCROP area, which sets RDERR0 or RDERR1, as the
//! manual does not say what it gives, an access to such an area while its bank
//! is busy, the erase of a bank while the other alone has a protected sector or
//! area, for which section 4.7.3 can be read either way, booting from bank 1
//! (BFB), another timing than that after reset, the flash's sleep (FLASH_LPCR
//! SLEEP_EN), other times for low-power run mode (LPRUN_ENTERT and
//! LPRUN_EXITT), another WWDG_SW or SWD_MODE than the chip was built with, and
//! what the PY32F030's model refuses.
// TODO: check on hardware what a data read of a PCROP area gives, and whether a
// protected sector of one bank keeps the other from being erased.

use std::ops::RangeInclusive;

use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{
    Allowed, Block, BusCx, MemoryMapped, MemoryRequest, Partition, Reset, Size,
};
use microsim_core::sim::{Time, first};
use microsim_core::units::Voltage;
use microsim_core::{Finding, PeripheralFault};
use microsim_stm32::rcc::lanes;
use microsim_stm32::reset::Thresholds;
use microsim_stm32::{
    BootMemory, Context, LoadedOptions, ModelledRegister, Names, PeripheralDescription, Shared,
};

use super::{
    EOP, EOPIE, ERRIE, KEYS, LOCK, OBL_LAUNCH, OPTION_KEYS, OPTLOCK, OPTSTRT, OPTVERR, PER, PG,
    PGSTRT, SER, UNPROTECTED, UPGSTRT, USER_LOCK, USRLOCK, WRPERR, brown_out_levels, key, refused,
    with_complement,
};
use crate::Description;
use crate::f0::nrst_mode;
use crate::pwr::HYSTERESIS;

pub mod reg {
    pub use crate::flash::reg::{ACR, CR, KEYR, OPTKEYR, OPTR, SR, TS0};
    pub const ECCR: u32 = 0x18;
    pub const WRPR: u32 = 0x28;
    pub const PCROPR0: u32 = 0x30;
    pub const PCROPR1: u32 = 0x34;
    pub const LPCR: u32 = 0x90;
}

// FLASH_ACR, section 4.9.1.
const LATENCY: u32 = 0b11;
/// PRFTEN, ICEN and DCEN.
const ACR_SWITCHES: u32 = 0b111 << 8;

// FLASH_SR, section 4.9.4, where it differs from the PY32F030's.
const RDERR: u32 = 0b11 << 11;
/// The shift of BSY0 and BSY1.
const BSY0: u32 = 16;

// FLASH_CR, section 4.9.5, the same.
const MER0: u32 = 1 << 2;
const MER1: u32 = 1 << 3;
const UPG: u32 = 1 << 4;
const UPER: u32 = 1 << 5;
const RDERRIE: u32 = 0b11 << 22;
/// The bits that select an operation.
const MODES: u32 = PG | PER | MER0 | MER1 | SER | UPG | UPER;
const STARTS: u32 = PGSTRT | UPGSTRT;
/// The bits that may change while a page is written, but for those that start
/// its operation.
const FREE: u32 = EOPIE | ERRIE | RDERRIE;
const CR_BITS: u32 = MODES | STARTS | OPTSTRT | FREE | OBL_LAUNCH | OPTLOCK | LOCK;

// FLASH_ECCR, section 4.9.6.
const ECCCIE: u32 = 1 << 24;
/// What a write clears, or leaves alone.
const ECC_FLAGS: u32 = 0b11 << 30 | 0b11 << 21 | 0x1_FFFF;

// FLASH_OPTR, section 4.9.7, and T090 RM section 4.9.7 for BOR_LEV and BOR_EN.
const RDP: u32 = 0xFF;
const NRST_STDBY: u32 = 1 << 8;
const NRST_STOP: u32 = 1 << 9;
const IWDG_STOP: u32 = 1 << 11;
const IWDG_SW: u32 = 1 << 12;
const WWDG_SW: u32 = 1 << 13;
const NRST_MODE: u32 = 1 << 14;
const NBOOT1: u32 = 1 << 15;
const BOR_EN: u32 = 1 << 16;
/// The shift of BOR_LEV.
const BOR_LEV: u32 = 17;
const SWD_MODE: u32 = 0b11 << 21;
const BFB: u32 = 1 << 23;
const BOOT_LOCK: u32 = 1 << 24;

/// Section 4.1.
const PAGE: u32 = 256;
const PAGE_WORDS: usize = 64;
const SECTOR: u32 = 8192;
const BANK: u32 = 128 * 1024;
/// Section 4.2.1. A write to the option bytes' first word programs them.
const USER_DATA: u32 = 0x1FFF_1A00;
const OPTIONS: u32 = 0x1FFF_1D00;

/// FLASH_OPTR, FLASH_WRPR, FLASH_PCROPR0 and FLASH_PCROPR1.
type Options = [u32; 4];
const USER: usize = 0;
const WRP: usize = 1;
/// The first of the two.
const PCROP: usize = 2;
/// Their bits that are not reserved.
const OPTION_BITS: Options = [0x03FF_FFFF, !0, 0x01FF_01FF, 0x01FF_01FF];
/// FLASH_PCROPR0 and FLASH_PCROPR1 as shipped, which have no area: T090 RM
/// sections 4.5.6 to 4.5.9.
const NO_AREA: u32 = 0x0000_01FF;

/// The registers of the timing, FLASH_TS0 to FLASH_TACLK2PW, after reset:
/// sections 4.9.12 to 4.9.21.
const TIMING: [u32; 10] = [0xF, 0x24, 0xF, 0x90, 0xF, 0x1B58, 0x1B58, 0x7D0, 0x190, 0x6];

/// FLASH_LPCR after reset, section 4.9.11. The table under it has 6 for
/// LPRUN_EXITT and LPRUN_ENTERT, which the register's reset value has at 0.
const LPCR_RESET: u32 = 0x2800;
/// LPRUN_EXITT, LPRUN_ENTERT and SLEEP_TIME.
const LPCR_BITS: u32 = 0x0077_FF00;

/// The registers, with their reset values.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACR", offset: reg::ACR, reset: Some(ACR_SWITCHES) },
    ModelledRegister { name: "KEYR", offset: reg::KEYR, reset: Some(0) },
    ModelledRegister { name: "OPTKEYR", offset: reg::OPTKEYR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(LOCK | OPTLOCK) },
    ModelledRegister { name: "ECCR", offset: reg::ECCR, reset: Some(0) },
    ModelledRegister { name: "OPTR", offset: reg::OPTR, reset: None },
    ModelledRegister { name: "WRPR", offset: reg::WRPR, reset: None },
    ModelledRegister { name: "PCROPR0", offset: reg::PCROPR0, reset: None },
    ModelledRegister { name: "PCROPR1", offset: reg::PCROPR1, reset: None },
    ModelledRegister { name: "LPCR", offset: reg::LPCR, reset: Some(LPCR_RESET) },
    ModelledRegister { name: "TS0", offset: 0x100, reset: Some(TIMING[0]) },
    ModelledRegister { name: "TS1", offset: 0x104, reset: Some(TIMING[1]) },
    ModelledRegister { name: "TS2P", offset: 0x108, reset: Some(TIMING[2]) },
    ModelledRegister { name: "TPS3", offset: 0x10C, reset: Some(TIMING[3]) },
    ModelledRegister { name: "TS3", offset: 0x110, reset: Some(TIMING[4]) },
    ModelledRegister { name: "PERTPE", offset: 0x114, reset: Some(TIMING[5]) },
    ModelledRegister { name: "SMERTPE", offset: 0x118, reset: Some(TIMING[6]) },
    ModelledRegister { name: "PRGTPE", offset: 0x11C, reset: Some(TIMING[7]) },
    ModelledRegister { name: "PRETPE", offset: 0x120, reset: Some(TIMING[8]) },
    ModelledRegister { name: "TACLK2PW", offset: 0x124, reset: Some(TIMING[9]) },
];

/// Add the flash memory interface, which programs the chip's flash.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[user, boot] = cx.options.as_slice() else { panic!("the options are two words") };
    let &[irq] = description.interrupts.as_slice() else { panic!("FLASH has one interrupt") };
    let loaded = [boot << 16 | user, !0, NO_AREA, NO_AREA];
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
        user: [u32::MAX; PAGE_WORDS],
        user_is_locked: false,
        switches: ACR_SWITCHES,
        cr: LOCK | OPTLOCK,
        sr: 0,
        eccr: 0,
        raised_at: 0,
        first_key: false,
        first_option_key: false,
        low_power: LPCR_RESET,
        timing: TIMING,
        written: None,
        operation: None,
        busy: 0,
        waiting: false,
        interrupted: false,
        reloads: false,
    };
    cx.shared.loaded = regs.options_for_others();
    let last = description.base + description.size - 1;
    let peripheral = Async::new(regs, behaviour);
    let id = cx.builder.peripheral(&description.name, description.base, last, peripheral);
    cx.builder.programs_in_banks(id, "flash", chip.flash.1.div_ceil(BANK) as usize);
    cx.builder.claim(id, OPTIONS, OPTIONS + (PAGE - 1));
    cx.builder.claim(id, USER_DATA, USER_DATA + (PAGE - 1));
}

/// The words of the option bytes that hold `options`, and where they are in
/// their page, each with its complement: table 4-3.
fn option_page([user, wrp, pcrop0, pcrop1]: Options) -> [(u32, u32); 8] {
    let halves = [user, user >> 16, wrp, wrp >> 16, pcrop0, pcrop0 >> 16, pcrop1, pcrop1 >> 16];
    let offsets = [0x00, 0x04, 0x10, 0x14, 0x18, 0x1C, 0x20, 0x24];
    std::array::from_fn(|word| (offsets[word], with_complement(halves[word] & 0xFFFF)))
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
    // AN1112 V1.1 section 9.
    if cx.regs(|regs| regs.loaded[USER] & (BOR_EN | 0b111 << BOR_LEV) == BOR_EN) {
        let by = "the brown-out reset on at its lowest level, BOR_LEV 000 (AN1112 section 9)";
        cx.access(|_, bus| bus.report(Finding::erratum(bus.time(), by)));
    }
    cx.access(|regs, bus| {
        bus.memory(MemoryRequest::Partition { addr: regs.flash.0, partition: regs.partition() });
    });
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
            // The note under section 4.2.4: the flash only takes zeros, and is
            // 1 once erased.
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
        regs.busy_banks().for_each(|bank| bus.memory(MemoryRequest::Close(bank)));
        bus.clock.time_of_edge(bus.cycle)
    });
    let end = start + cx.regs(|regs| regs.duration(&operation));
    loop {
        let cycle = cx.nets(|_, clock| clock.edge_at_or_after(end));
        // Section 4.2.4: the HSI has to be on.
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
    let reads = access.write.is_none();
    let answer = if reads && cx.access(|regs, bus| regs.flash_offset(access.addr, bus)).is_some() {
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
    user: [u32; PAGE_WORDS],
    user_is_locked: bool,
    /// FLASH_ACR without LATENCY.
    switches: u32,
    cr: u32,
    /// FLASH_SR without BSY0, BSY1 and USRLOCK.
    sr: u32,
    eccr: u32,
    /// The cycle at which a flag of FLASH_SR last rose.
    raised_at: u64,
    first_key: bool,
    first_option_key: bool,
    /// FLASH_LPCR.
    low_power: u32,
    timing: [u32; 10],
    /// The page that is being written, and its words so far.
    written: Option<(u32, Vec<u32>)>,
    /// The operation that was started, until the function takes it.
    operation: Option<Operation>,
    /// The banks that it keeps busy, a bit each.
    busy: u32,
    /// An access was deferred until the operation is over.
    waiting: bool,
    /// A reset came during an operation.
    interrupted: bool,
    /// The chip wakes from Standby mode with the option bytes loaded again.
    reloads: bool,
}

/// Whether `addr` is in the page of user data.
fn is_user(addr: u32) -> bool {
    (USER_DATA..USER_DATA + PAGE).contains(&addr)
}

/// The pages of `bank` that are a PCROP area, if it has one: table 4-6.
fn area(options: Options, bank: usize) -> Option<RangeInclusive<u32>> {
    let (first, last) = (options[PCROP + bank] & 0x1FF, options[PCROP + bank] >> 16);
    (first <= last).then_some(first..=last)
}

/// FLASH_PCROPR0 or FLASH_PCROPR1 as it is programmed, when `bank` has the area
/// of `loaded` and firmware asks for that of `new`: an area that would lose a
/// page stays as it is (section 4.7.1).
fn area_grown(loaded: Options, new: Options, bank: usize) -> u32 {
    let grows = match (area(loaded, bank), area(new, bank)) {
        (None, _) => true,
        (Some(_), None) => false,
        (Some(old), Some(new)) => new.contains(old.start()) && new.contains(old.end()),
    };
    if grows { new[PCROP + bank] } else { loaded[PCROP + bank] }
}

impl Regs {
    /// The offset of `addr` in the main flash, if that is there, also where it
    /// shows at 0.
    fn flash_offset(&self, addr: u32, cx: &BusCx) -> Option<u32> {
        let (start, size) = self.flash;
        let shown = if cx.shared::<Shared>().at_zero == BootMemory::Flash { size } else { 0 };
        if addr < shown {
            return Some(addr);
        }
        addr.checked_sub(start).filter(|&offset| offset < size)
    }

    /// Where the banks that are busy start, of those that the part has.
    fn busy_banks(&self) -> impl Iterator<Item = u32> + use<> {
        let ((start, size), busy) = (self.flash, self.busy);
        let banks = (start..start + size).step_by(BANK as usize).enumerate();
        banks.filter(move |(bank, _)| busy >> bank & 1 != 0).map(|(_, start)| start)
    }

    /// All the banks that the part has, a bit each.
    fn banks(&self) -> u32 {
        (1 << self.flash.1.div_ceil(BANK)) - 1
    }

    /// Whether the page at `offset` in the flash is in a PCROP area.
    fn is_private(&self, offset: u32) -> bool {
        let area = area(self.loaded, (offset / BANK) as usize);
        area.is_some_and(|area| area.contains(&(offset % BANK / PAGE)))
    }

    /// What keeps data accesses out of the PCROP areas, if there is one.
    fn partition(&self) -> Option<Partition> {
        area(self.loaded, 0).or(area(self.loaded, 1))?;
        let blocks = (0..self.flash.1).step_by(PAGE as usize).map(|offset| Block {
            data: Allowed::by(|_| !self.is_private(offset)),
            code: Allowed::by(|_| true),
        });
        Some(Partition { size: PAGE, blocks: blocks.collect() })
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
        (self.loaded[USER] & BFB != 0).then_some("booting from bank 1 (FLASH_OPTR BFB)")
    }

    /// Whether `options` have the read protection on: table 4-7.
    fn is_read_protected(options: Options) -> bool {
        options[USER] & RDP != UNPROTECTED
    }

    /// The loaded options that others go by.
    fn options_for_others(&self) -> LoadedOptions {
        let user = self.loaded[USER];
        let nrst = u32::from(user & NRST_MODE != 0);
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
            boot_is_locked: user & BOOT_LOCK != 0,
            read_protected: Regs::is_read_protected(self.loaded),
            standby_resets: false,
        }
    }

    fn duration(&self, operation: &Operation) -> Time {
        match operation {
            Operation::Program { .. } => self.program_time,
            Operation::Erase { .. } => self.erase_time,
            // Section 4.3.10.1: the hardware first erases the page of the
            // option bytes, and then programs it. The banks are erased one by
            // one (section 4.7.2).
            Operation::Options { erase, .. } => {
                let erases = if *erase { 1 + self.banks().count_ones() } else { 1 };
                (0..erases).fold(self.program_time, |time, _| time + self.erase_time)
            }
        }
    }

    // ---- operations ----

    /// Start an operation in `banks`, a bit each, if the HSI and the timing
    /// registers allow it.
    fn start(
        &mut self,
        operation: Operation,
        banks: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if cx.shared::<Shared>().hsi.is_none() {
            return refused("programming or erasing the flash with the HSI off (RCC_CR HSION)");
        }
        if self.timing != TIMING {
            return refused(
                "programming or erasing the flash with another timing in FLASH_TS0 to \
                 FLASH_TACLK2PW than after reset",
            );
        }
        self.operation = Some(operation);
        self.busy = banks;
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
                    // Section 28.3.4.1: the backup registers are erased too.
                    cx.shared_mut::<Shared>().backup_erases += 1;
                }
                self.programmed = options;
                // Section 4.3.10.2: the registers go on showing the options
                // that were loaded last.
                self.options = self.loaded;
            }
        }
        self.busy_banks().for_each(|bank| cx.memory(MemoryRequest::Open(bank)));
        self.busy = 0;
        self.cr &= !(STARTS | OPTSTRT);
        self.raise(EOP, cx);
    }

    fn raise(&mut self, flag: u32, cx: &BusCx) {
        self.sr |= flag;
        self.raised_at = cx.cycle;
    }

    /// Whether the write protection or a PCROP area has any of the `size` bytes
    /// at `offset` in the flash, which sets WRPERR.
    fn protected(&mut self, offset: u32, size: u32, cx: &BusCx) -> bool {
        let protected = self.has_protected(offset, size);
        if protected {
            self.refuse_write(cx);
        }
        protected
    }

    fn has_protected(&self, offset: u32, size: u32) -> bool {
        (offset..offset + size)
            .step_by(PAGE as usize)
            .any(|page| self.loaded[WRP] >> (page / SECTOR) & 1 == 0 || self.is_private(page))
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
        if self.busy != 0 {
            return refused("a write to the flash while FLASH_SR's BSY0 or BSY1 is set");
        }
        if size != Size::Word {
            return refused("a write to the flash narrower than a word, which is a HardFault");
        }
        if self.cr & OPTSTRT != 0 {
            return refused("a write to the flash with FLASH_CR's OPTSTRT set");
        }
        if is_user(addr) {
            // Sections 4.9.4 and 4.9.5.
            return match self.cr & MODES {
                UPG => self.page_write(addr, value, None, cx),
                UPER if self.user_is_locked => {
                    self.refuse_write(cx);
                    Ok(())
                }
                UPER => self.start(Operation::Erase { first: USER_DATA, size: PAGE }, 1, cx),
                _ => refused("a write to the user data without FLASH_CR's UPG or UPER alone"),
            };
        }
        let Some(offset) = addr.checked_sub(self.flash.0) else {
            return refused("a write to the flash through its addresses from 0");
        };
        let bank = offset / BANK;
        let size = match self.cr & MODES {
            0 => return refused("a write to the flash with no operation selected in FLASH_CR"),
            PG => return self.page_write(addr, value, Some(offset & !(PAGE - 1)), cx),
            PER => PAGE,
            SER => SECTOR,
            mode @ (MER0 | MER1) if (mode == MER1) != (bank == 1) => {
                return refused(
                    "the erase of a bank by a write to the other (FLASH_CR MER0, MER1)",
                );
            }
            MER0 | MER1 => BANK.min(self.flash.1),
            _ => return refused("an operation in FLASH_CR that is not for the main flash alone"),
        };
        let offset = offset & !(size - 1);
        if self.protected(offset, size, cx) {
            return Ok(());
        }
        if size == BANK && self.has_protected(0, self.flash.1) {
            return refused("the erase of a bank with a protected sector or area in the other");
        }
        self.start(Operation::Erase { first: self.flash.0 + offset, size }, 1 << bank, cx)
    }

    /// The core writes a word of a page that is to be programmed. The last one
    /// starts the operation: sections 4.2.4.3 and 4.6.2. The page is at
    /// `offset` in the main flash, or is that of the user data.
    fn page_write(
        &mut self,
        addr: u32,
        value: u32,
        offset: Option<u32>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let (first, words) = self.written.get_or_insert((addr & !(PAGE - 1), vec![]));
        if addr != *first + 4 * words.len() as u32 {
            return refused(
                "a page of the flash that is not written word by word from its first to its last",
            );
        }
        words.push(value);
        if words.len() < PAGE_WORDS {
            return Ok(());
        }
        if self.cr & if offset.is_none() { UPGSTRT } else { PGSTRT } == 0 {
            return refused(
                "the last word of a page of the flash without FLASH_CR's PGSTRT, or UPGSTRT for \
                 the user data",
            );
        }
        let (page, words) = self.written.take().expect("a word was written");
        let bank = match offset {
            None if self.user_is_locked => {
                self.refuse_write(cx);
                return Ok(());
            }
            None => 0,
            Some(offset) if self.protected(offset, PAGE, cx) => return Ok(()),
            Some(offset) => offset / BANK,
        };
        self.start(Operation::Program { page, words }, 1 << bank, cx)
    }

    /// Program the option bytes with what their registers hold, section
    /// 4.3.10.1.
    fn options_start(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.busy != 0 {
            return refused("a write to the option bytes while FLASH_SR's BSY0 or BSY1 is set");
        }
        if self.cr & OPTSTRT == 0 {
            return refused("a write to the option bytes with FLASH_CR's OPTSTRT clear");
        }
        if self.cr & MODES != 0 {
            return refused("programming the option bytes with another operation in FLASH_CR");
        }
        let (mut new, loaded) = (self.options, self.loaded);
        let [from, to] = [loaded, new].map(Regs::is_read_protected);
        let programmed = Regs::is_read_protected(self.programmed);
        if programmed != from && programmed != to {
            return refused(
                "taking back a read protection that was programmed but never loaded (FLASH_OPTR \
                 RDP)",
            );
        }
        let erase = from && !to;
        if erase && loaded[WRP] != OPTION_BITS[WRP] {
            return refused(
                "the erase of the flash that comes with taking back its read protection, with \
                 sectors under write protection (FLASH_WRPR)",
            );
        }
        for bank in 0..2 {
            let area = if erase { NO_AREA } else { area_grown(loaded, new, bank) };
            new[PCROP + bank] = area;
        }
        let banks = if erase { self.banks() } else { 1 };
        self.start(Operation::Options { options: new, erase }, banks, cx)
    }

    // ---- registers ----

    fn register_read(&self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(match offset {
            reg::ACR => self.switches | cx.shared::<Shared>().clocks.flash_latency(),
            // Sections 4.9.2 and 4.9.3: they are write-only, and read as 0.
            reg::KEYR | reg::OPTKEYR => 0,
            reg::SR => {
                let locked = if self.user_is_locked { USRLOCK } else { 0 };
                self.sr | locked | self.busy << BSY0
            }
            reg::CR => self.cr,
            reg::ECCR => self.eccr,
            reg::OPTR => self.options[USER],
            reg::WRPR => self.options[WRP],
            reg::PCROPR0 => self.options[PCROP],
            reg::PCROPR1 => self.options[PCROP + 1],
            reg::LPCR => self.low_power,
            offset => self.timing[self.timing_index(offset)?],
        })
    }

    fn timing_index(&self, offset: u32) -> Result<usize, PeripheralFault> {
        let index = offset.checked_sub(reg::TS0).map(|offset| (offset / 4) as usize);
        index.filter(|&index| index < TIMING.len()).ok_or(self.names.no_model(offset))
    }

    /// Write FLASH_CR, section 4.9.5. It ignores writes while it is locked, and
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
        let settable = if self.cr & OPTLOCK == 0 { OPTSTRT } else { 0 };
        // LOCK and OPTLOCK can only be set.
        let mut cr =
            value & (MODES | STARTS | FREE | LOCK | settable) | (self.cr | value) & OPTLOCK;
        if value & LOCK != 0 {
            cr |= OPTLOCK;
        }
        let words = self.written.as_ref().map_or(0, |(_, words)| words.len());
        if words != 0 && (cr ^ self.cr) & !(FREE | STARTS) != 0 {
            return refused("a change of FLASH_CR's operation or lock with part of a page written");
        }
        let before_last = words + 1 == PAGE_WORDS;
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

    /// Write one of the option registers, which OPTLOCK protects.
    fn option_write(&mut self, word: usize, value: u32) -> Result<(), PeripheralFault> {
        if value & !OPTION_BITS[word] != 0 {
            return refused("setting a reserved bit of FLASH_OPTR, FLASH_PCROPR0 or FLASH_PCROPR1");
        }
        if self.cr & OPTLOCK == 0 {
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
        if self.busy != 0 && !matches!(offset, reg::SR | reg::CR) {
            return refused("a write to a register of FLASH while FLASH_SR's BSY0 or BSY1 is set");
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
            reg::SR if value & !(EOP | WRPERR | RDERR | OPTVERR | 0b11 << BSY0 | USRLOCK) != 0 => {
                return refused("setting a reserved bit of FLASH_SR");
            }
            reg::SR => self.sr &= !value,
            reg::CR => return self.cr_write(value, cx),
            reg::OPTR => return self.option_write(USER, value),
            reg::WRPR => return self.option_write(WRP, value),
            reg::PCROPR0 => return self.option_write(PCROP, value),
            reg::PCROPR1 => return self.option_write(PCROP + 1, value),
            reg::ECCR if value & !(ECCCIE | ECC_FLAGS) != 0 => {
                return refused("setting a reserved bit of FLASH_ECCR");
            }
            reg::ECCR => self.eccr = value & ECCCIE,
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
        if let Some(offset) = self.flash_offset(addr, cx) {
            if self.is_private(offset) {
                return Err(PeripheralFault::Undefined {
                    what: "a data read from a PCROP area of the flash, or any while its bank is \
                           busy (FLASH_PCROPR0, FLASH_PCROPR1)",
                });
            }
            return self.defer(cx);
        }
        // Another memory shows there, which ends before the flash would.
        if addr < self.flash.1 {
            return Err(PeripheralFault::BadDataAddress { addr });
        }
        let (mask, shift) = lanes(addr, size);
        let in_options = (OPTIONS..OPTIONS + PAGE).contains(&addr);
        // Both are of bank 0.
        if self.busy & 1 != 0 && (in_options || is_user(addr)) {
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
        if self.flash_offset(addr, cx).is_some() || is_user(addr) {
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
            if value & !(ACR_SWITCHES | LATENCY) != 0 {
                return refused("setting a reserved bit of FLASH_ACR");
            }
            cx.shared_mut::<Shared>().clocks.flash_latency_set(value & LATENCY)?;
            self.switches = value & ACR_SWITCHES;
            return Ok(());
        }
        if size != Size::Word {
            return refused("a write to a register of FLASH narrower than a word");
        }
        // Section 4.2.4.1: a write to FLASH_CR stalls the AHB until then.
        if offset == reg::CR && self.busy != 0 {
            return self.defer(cx).map(|_| ());
        }
        self.register_write(offset, value, cx)
    }
}

impl Registers for Regs {
    /// Section 4.8, table 4-8.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = |flag, enable| self.sr & flag != 0 && self.cr & enable != 0;
        let requested = requests(EOP, EOPIE) || requests(WRPERR, ERRIE);
        if requested && self.raised_at < cycle { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_none() {
            return Ok(false);
        }
        if self.busy != 0 {
            return refused("a Stop mode or Standby mode while FLASH_SR's BSY0 or BSY1 is set");
        }
        let shared = cx.shared::<Shared>();
        let (option, what) = match shared.standby {
            None => {
                (NRST_STOP, "a Stop mode with the option NRST_STOP at 0, which resets the chip")
            }
            Some(_) => {
                (NRST_STDBY, "Standby mode with the option NRST_STDBY at 0, which resets the chip")
            }
        };
        if self.loaded[USER] & option == 0 {
            return refused(what);
        }
        self.reloads = shared.standby.is_some() && shared.standby_loads_options;
        Ok(false)
    }

    /// A power reset and OBL_LAUNCH load the option bytes (section 4.3.10.2),
    /// and a power reset alone clears USRLOCK (section 4.9.4). Waking from
    /// Standby mode loads them with PWR_CR3's LD_EN (section 5.4.3), which the
    /// model has happen on the way in, as nothing can change them there.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        let reloads = self.reloads && cause == Reset::Standby;
        let loaded = match cause {
            Reset::PowerOn | Reset::OptionBytes => self.programmed,
            _ if reloads => self.programmed,
            _ => self.loaded,
        };
        let user_is_locked = match cause {
            Reset::PowerOn => self.user[0] & 0xFFFF == USER_LOCK,
            _ => self.user_is_locked,
        };
        *self = Regs {
            programmed: self.programmed,
            loaded,
            options: loaded,
            user: self.user,
            user_is_locked,
            interrupted: self.busy != 0,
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
