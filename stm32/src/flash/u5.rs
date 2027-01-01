//! The flash memory interface of the STM32U5: RM0456 rev 7 chapter 7.
//!
//! An async peripheral, as that of the C0 and G0 in [`crate::flash`]: the
//! registers are [`Regs`], which take the writes to the flash too, and the
//! function runs each operation. It has the bank that the operation changes
//! closed meanwhile, so an access to that bank waits until the operation is
//! over, and the core reads the other bank as before (section 7.3.10).
//!
//! # Reading
//!
//! FLASH_ACR's LATENCY sets the wait states of a flash read, and its LPM the
//! low-power reads, which take longer. Both limit HCLK by the voltage range
//! (tables 54 and 55): see [`crate::clocks::FlashLimits::U5`]. The check works
//! both ways: RCC refuses to raise HCLK beyond what they allow, and FLASH
//! refuses to lower LATENCY or to set LPM below what HCLK needs. What wait
//! states cost in time is not modelled, nor what the prefetch saves.
//!
//! PRFTEN is kept. It "must be set only if at least one wait state is needed"
//! (section 7.3.3), but ST's HAL sets it as firmware starts, at 4 MHz without a
//! wait state. So the model takes it at any LATENCY.
// TODO: measure on hardware what a wait state costs with and without the
// prefetch and the ICACHE, and model it. RM0456 says that a new LATENCY or LPM
// is to be read back, but not how long that takes. The model makes it at once.
//!
//! # Programming and erasing
//!
//! The two keys in FLASH_NSKEYR unlock FLASH_NSCR (section 7.3.5), and LOCK
//! locks it again. A write to it while it is locked does nothing.
//!
//! With PG set the core programs a quad-word, with writes of its four words
//! from the first on, or with BWR set too, a burst of eight quad-words (section
//! 7.3.7). The first word sets WDW, and the last clears it and sets BSY. STRT
//! erases page PNB of bank BKER with PER set, or bank 1 with MER1, bank 2 with
//! MER2, or both (section 7.3.6). Each takes the chip's tprog, tERASE or tME
//! (DS14216 rev 5 table 88). Then EOP is set if EOPIE is, and STRT clears.
//!
//! An operation that the chip refuses sets an error flag at once, and OPERR if
//! ERRIE is set, and nothing changes in the flash (section 7.3.9):
//!
//! - PGSERR: a write to the flash without PG, PG with PER, MER1 or MER2, PER
//!   with MER1 or MER2, STRT with none of the three or while WDW is set, or an
//!   error flag of before that is still set
//! - SIZERR: a write of a byte or a half-word
//! - PGAERR: a first word not aligned to the quad-word or the burst, or a next
//!   word that is not of the same quad-word, or not the next of the burst
//! - PROGERR: a quad-word that is not erased, unless the new one is 0
//!
//! An error empties the write buffer and clears WDW, but for STRT while WDW is
//! set, which leaves it waiting for its next word (ES0587 rev 6 section 2.2.4).
//!
//! - WRPERR: a page under write protection, or a bank with one in a mass erase
//!
//! FLASH_OPSR reads 0, as no reset has interrupted an operation.
// TODO: measure on hardware when PROGERR and WRPERR rise: the model has them at
// the last word.
//!
//! The OTP area takes quad-words and bursts too, but each quad-word once: one
//! that is not erased sets PROGERR, also for 0 (table 71). A test can load it
//! with [`load`](microsim_arm::Mcu::load), as it loads a program.
//!
//! # Power-down
//!
//! With its two keys in FLASH_PDKEY1R or FLASH_PDKEY2R, PDREQ1 or PDREQ2 puts a
//! bank in power-down (section 7.3.4), once an operation or a read in it is
//! over. PD1 or PD2 shows it. A read or a valid write of the bank wakes it and
//! waits for 5 µs, "minimum" by the manual. An erase wakes its banks and
//! begins after that, and so do the option bytes with both.
//!
//! # Option bytes
//!
//! With OPTLOCK cleared by the two keys in FLASH_OPTKEYR, firmware writes the
//! option registers and sets OPTSTRT, which programs what they hold (section
//! 7.4.2). OBL_LAUNCH, a power-on reset and Standby or Shutdown load them, and
//! only then do they hold. The registers show those in force after any reset.
//! No document says how long OPTSTRT takes. In the model it is an erase of a
//! page and the programming of a quad-word, 1.6 ms typically, and both banks
//! can be read meanwhile.
//!
//! These options have an effect:
//!
//! - WRP1A to WRP2B, the pages under write protection (section 7.6.1). One
//!   whose UNLOCK is cleared cannot be changed, which sets OPTWERR
//! - RDP. Firmware that boots from the flash runs at each level as at level 0,
//!   and a test is not a debugger, so it reads the flash as it is. No option
//!   can change at level 2, which sets OPTWERR
//! - IWDG_SW: see [`crate::iwdg::u5`]
//!
//! - SECWM1_PSTRT to HDP2_PEND, the pages that are secure, and BOOT_LOCK, with
//!   TrustZone on
//!
//! The others have to stay as shipped.
//!
//! # Protection by page
//!
//! A bit of FLASH_PRIVBB1Rx or FLASH_PRIVBB2Rx closes a page to unprivileged
//! code, and NSPRIV in FLASH_PRIVCFGR the registers (sections 7.5.6 and 7.7).
//! A read that is not permitted gives 0, and a write or an erase sets WRPERR.
//!
//! With TrustZone on (see [`crate::trustzone`]), a page is secure if the option
//! bytes or FLASH_SECBB1Rx or FLASH_SECBB2Rx say so. Each Security state
//! reaches the pages of its own alone. Secure code programs and erases with
//! FLASH_SECKEYR, FLASH_SECCR and FLASH_SECSR, which request the interrupt
//! FLASH_S. HDP1_ACCDIS and HDP2_ACCDIS in FLASH_SECHDPCR close the area under
//! hide protection to all code until the next reset. With TrustZone off, the
//! registers of secure code read 0 and ignore writes (section 7.5.1).
// TODO: measure on hardware when the WRPERR of a page that the access is not
// permitted to rises: the model has it at the first word.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - a wrong key, which in FLASH_NSKEYR is a bus error, and a key for what is
//!   unlocked
//! - the words of a quad-word out of order, which section 7.3.7 does not
//!   describe, and a change of BWR while WDW is set
//! - a burst whose first quad-word is erased and a later one is not, as the
//!   manual does not say what is programmed of it
//! - a page beyond the bank in PNB
//! - programming another option than those above, and taking RDP back from
//!   level 1 to level 0, which erases the flash, the SRAMs and more
//! - the keys of RDP (FLASH_OEM1KEYR1 to FLASH_OEM2KEYR2)
//! - the power-down in Sleep mode (SLEEP_PD), and reserved bits
//! - a fetch from a page that the code is not permitted to read, of which some
//!   give 0 and others are a bus error (tables 68 and 73)
//! - a write by one Security state while words of the other wait (WDW)
//! - with TrustZone on, the readout protection of level 0.5, and firmware that
//!   changes TZEN or SECBOOTADD0
//! - a write to the flash by a debugger or a DMA, or with the flash interface's
//!   clock off in RCC
//! - a reset during an operation, after which the contents "are not guaranteed"
//!   (section 7.3.12)
//! - a low-power mode while BSY is set
//!
//! The flash has no errors that its ECC would find, so FLASH_ECCR has no flags,
//! only ECCIE.
//!
//! HSI16, which the chip turns on while PG or STRT is set (sections 7.3.6 and
//! 7.3.7), is not modelled: RCC does not show it running. The ICACHE does not
//! hold anything, so firmware that runs code it has erased reads what is in the
//! flash.

use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Rights, Size};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use self::areas::{Areas, BANKS, OTP, OTP_SIZE, OTP_START};
use self::options::{Options, Refusal};
use self::protection::Protection;
use super::{KEYS, OPTION_KEYS};
use crate::clocks::FlashLimits;
use crate::gate::Gate;
use crate::gtzc::{self, FLASH_MEMORY, FLASH_REGISTERS, Verdict};
use crate::rcc::lanes;
use crate::u5::Line;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, trustzone,
};

mod areas;
mod options;
mod pages;
mod protection;

/// The word of the option bytes that has SECBOOTADD0.
pub use options::SECBOOTADD0R;

pub mod reg {
    pub const ACR: u32 = 0x00;
    pub const NSKEYR: u32 = 0x08;
    pub const SECKEYR: u32 = 0x0C;
    pub const OPTKEYR: u32 = 0x10;
    pub const PDKEY1R: u32 = 0x18;
    pub const PDKEY2R: u32 = 0x1C;
    pub const NSSR: u32 = 0x20;
    pub const SECSR: u32 = 0x24;
    pub const NSCR: u32 = 0x28;
    pub const SECCR: u32 = 0x2C;
    pub const ECCR: u32 = 0x30;
    pub const OPSR: u32 = 0x34;
    /// The first of the option registers.
    pub const OPTR: u32 = 0x40;
    /// The first of each kind, with the bits of 32 pages.
    pub const SECBB1R1: u32 = 0x80;
    pub const SECBB2R1: u32 = 0xA0;
    pub const SECHDPCR: u32 = 0xC0;
    pub const PRIVCFGR: u32 = 0xC4;
    pub const PRIVBB1R1: u32 = 0xD0;
    pub const PRIVBB2R1: u32 = 0xF0;
}

/// Sections 7.9.5 and 7.9.6.
pub const POWER_DOWN_KEYS: [[u32; 2]; 2] = [[0x0415_2637, 0xFAFB_FCFD], [0x4051_6273, 0xAFBF_CFDF]];

// FLASH_ACR, section 7.9.1.
pub const LATENCY: u32 = 0b1111;
pub const PRFTEN: u32 = 1 << 8;
pub const LPM: u32 = 1 << 11;
pub const PDREQ1: u32 = 1 << 12;
pub const PDREQ2: u32 = 1 << 13;
pub const SLEEP_PD: u32 = 1 << 14;

// FLASH_NSSR, section 7.9.7.
pub const EOP: u32 = 1 << 0;
pub const OPERR: u32 = 1 << 1;
pub const PROGERR: u32 = 1 << 3;
pub const WRPERR: u32 = 1 << 4;
pub const PGAERR: u32 = 1 << 5;
pub const SIZERR: u32 = 1 << 6;
pub const PGSERR: u32 = 1 << 7;
pub const OPTWERR: u32 = 1 << 13;
pub const BSY: u32 = 1 << 16;
pub const WDW: u32 = 1 << 17;
pub const PD1: u32 = 1 << 20;
/// The programming errors, of which one that is still set gives PGSERR.
const ERRORS: u32 = PROGERR | WRPERR | PGAERR | SIZERR | PGSERR | OPTWERR;
/// The flags that writing 1 clears.
const CLEARED: u32 = EOP | OPERR | ERRORS;
/// The flags that only the hardware changes: BSY, WDW, OEM1LOCK, OEM2LOCK, PD1
/// and PD2.
const READ_ONLY: u32 = 0x3F << 16;

// FLASH_NSCR, section 7.9.9.
pub const PG: u32 = 1 << 0;
pub const PER: u32 = 1 << 1;
pub const MER1: u32 = 1 << 2;
pub const PNB: u32 = 0xFF << 3;
pub const BKER: u32 = 1 << 11;
pub const BWR: u32 = 1 << 14;
pub const MER2: u32 = 1 << 15;
pub const STRT: u32 = 1 << 16;
pub const OPTSTRT: u32 = 1 << 17;
pub const EOPIE: u32 = 1 << 24;
pub const ERRIE: u32 = 1 << 25;
pub const OBL_LAUNCH: u32 = 1 << 27;
pub const OPTLOCK: u32 = 1 << 30;
pub const LOCK: u32 = 1 << 31;
/// The bits that select an erase.
const ERASES: u32 = PER | MER1 | MER2;
/// The bits that the model has.
const CR_BITS: u32 =
    PG | ERASES | PNB | BKER | BWR | STRT | OPTSTRT | EOPIE | ERRIE | OBL_LAUNCH | OPTLOCK | LOCK;
/// The bits that can only be set, but by the hardware.
const SET_ONLY: u32 = LOCK | OPTLOCK;
const CR_RESET: u32 = LOCK | OPTLOCK;

// FLASH_SECSR and FLASH_SECCR, sections 7.9.8 and 7.9.10, have the bits of
// FLASH_NSSR and FLASH_NSCR but for those of the options and of the power-down.
pub const INV: u32 = 1 << 29;
const SECCR_BITS: u32 = PG | ERASES | PNB | BKER | BWR | STRT | EOPIE | ERRIE | INV | LOCK;
const SECCR_RESET: u32 = LOCK;
/// The flags of FLASH_SECSR that writing 1 clears.
const SECURE_CLEARED: u32 = CLEARED & !OPTWERR;

// FLASH_ECCR, section 7.9.11.
pub const ECCIE: u32 = 1 << 24;
/// The bits that nothing sets, as no quad-word has an ECC error: ECCD and ECCC,
/// which writing 1 clears, and the read-only SYSF_ECC, BK_ECC and ADDR_ECC.
const ECC_ERROR: u32 = 0b11 << 30 | 0x7F_FFFF;

/// A page of the flash, section 7.3.1.
const PAGE: u32 = 0x2000;
/// The bytes of a quad-word.
const QUAD: u32 = 16;
/// The bytes of a burst.
const BURST: u32 = 8 * QUAD;

/// The registers that the model implements.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACR", offset: reg::ACR, reset: Some(0) },
    ModelledRegister { name: "NSKEYR", offset: reg::NSKEYR, reset: Some(0) },
    ModelledRegister { name: "OPTKEYR", offset: reg::OPTKEYR, reset: Some(0) },
    ModelledRegister { name: "PDKEY1R", offset: reg::PDKEY1R, reset: Some(0) },
    ModelledRegister { name: "PDKEY2R", offset: reg::PDKEY2R, reset: Some(0) },
    ModelledRegister { name: "NSSR", offset: reg::NSSR, reset: None },
    ModelledRegister { name: "NSCR", offset: reg::NSCR, reset: Some(CR_RESET) },
    ModelledRegister { name: "ECCR", offset: reg::ECCR, reset: Some(0) },
    ModelledRegister { name: "OPSR", offset: reg::OPSR, reset: None },
    ModelledRegister { name: "OPTR", offset: 0x40, reset: None },
    ModelledRegister { name: "NSBOOTADD0R", offset: 0x44, reset: None },
    ModelledRegister { name: "NSBOOTADD1R", offset: 0x48, reset: None },
    ModelledRegister { name: "SECBOOTADD0R", offset: 0x4C, reset: None },
    ModelledRegister { name: "SECWM1R1", offset: 0x50, reset: None },
    ModelledRegister { name: "SECWM1R2", offset: 0x54, reset: None },
    ModelledRegister { name: "WRP1AR", offset: 0x58, reset: None },
    ModelledRegister { name: "WRP1BR", offset: 0x5C, reset: None },
    ModelledRegister { name: "SECWM2R1", offset: 0x60, reset: None },
    ModelledRegister { name: "SECWM2R2", offset: 0x64, reset: None },
    ModelledRegister { name: "WRP2AR", offset: 0x68, reset: None },
    ModelledRegister { name: "WRP2BR", offset: 0x6C, reset: None },
    ModelledRegister { name: "SECKEYR", offset: reg::SECKEYR, reset: Some(0) },
    ModelledRegister { name: "SECSR", offset: reg::SECSR, reset: Some(0) },
    ModelledRegister { name: "SECCR", offset: reg::SECCR, reset: Some(SECCR_RESET) },
    ModelledRegister { name: "SECBB1R1", offset: reg::SECBB1R1, reset: Some(0) },
    ModelledRegister { name: "SECBB2R1", offset: reg::SECBB2R1, reset: Some(0) },
    ModelledRegister { name: "SECHDPCR", offset: reg::SECHDPCR, reset: Some(0) },
    ModelledRegister { name: "PRIVCFGR", offset: reg::PRIVCFGR, reset: Some(0) },
    ModelledRegister { name: "PRIVBB1R1", offset: reg::PRIVBB1R1, reset: Some(0) },
    ModelledRegister { name: "PRIVBB2R1", offset: reg::PRIVBB2R1, reset: Some(0) },
];

/// Those of banks with more than 32 pages too, up to 128 with four of each and
/// up to 256 with all.
pub const LARGE_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SECBB1R2", offset: reg::SECBB1R1 + 4, reset: Some(0) },
    ModelledRegister { name: "SECBB1R3", offset: reg::SECBB1R1 + 8, reset: Some(0) },
    ModelledRegister { name: "SECBB1R4", offset: reg::SECBB1R1 + 12, reset: Some(0) },
    ModelledRegister { name: "SECBB1R5", offset: reg::SECBB1R1 + 16, reset: Some(0) },
    ModelledRegister { name: "SECBB1R6", offset: reg::SECBB1R1 + 20, reset: Some(0) },
    ModelledRegister { name: "SECBB1R7", offset: reg::SECBB1R1 + 24, reset: Some(0) },
    ModelledRegister { name: "SECBB1R8", offset: reg::SECBB1R1 + 28, reset: Some(0) },
    ModelledRegister { name: "SECBB2R2", offset: reg::SECBB2R1 + 4, reset: Some(0) },
    ModelledRegister { name: "SECBB2R3", offset: reg::SECBB2R1 + 8, reset: Some(0) },
    ModelledRegister { name: "SECBB2R4", offset: reg::SECBB2R1 + 12, reset: Some(0) },
    ModelledRegister { name: "SECBB2R5", offset: reg::SECBB2R1 + 16, reset: Some(0) },
    ModelledRegister { name: "SECBB2R6", offset: reg::SECBB2R1 + 20, reset: Some(0) },
    ModelledRegister { name: "SECBB2R7", offset: reg::SECBB2R1 + 24, reset: Some(0) },
    ModelledRegister { name: "SECBB2R8", offset: reg::SECBB2R1 + 28, reset: Some(0) },
    ModelledRegister { name: "PRIVBB1R2", offset: reg::PRIVBB1R1 + 4, reset: Some(0) },
    ModelledRegister { name: "PRIVBB1R3", offset: reg::PRIVBB1R1 + 8, reset: Some(0) },
    ModelledRegister { name: "PRIVBB1R4", offset: reg::PRIVBB1R1 + 12, reset: Some(0) },
    ModelledRegister { name: "PRIVBB1R5", offset: reg::PRIVBB1R1 + 16, reset: Some(0) },
    ModelledRegister { name: "PRIVBB1R6", offset: reg::PRIVBB1R1 + 20, reset: Some(0) },
    ModelledRegister { name: "PRIVBB1R7", offset: reg::PRIVBB1R1 + 24, reset: Some(0) },
    ModelledRegister { name: "PRIVBB1R8", offset: reg::PRIVBB1R1 + 28, reset: Some(0) },
    ModelledRegister { name: "PRIVBB2R2", offset: reg::PRIVBB2R1 + 4, reset: Some(0) },
    ModelledRegister { name: "PRIVBB2R3", offset: reg::PRIVBB2R1 + 8, reset: Some(0) },
    ModelledRegister { name: "PRIVBB2R4", offset: reg::PRIVBB2R1 + 12, reset: Some(0) },
    ModelledRegister { name: "PRIVBB2R5", offset: reg::PRIVBB2R1 + 16, reset: Some(0) },
    ModelledRegister { name: "PRIVBB2R6", offset: reg::PRIVBB2R1 + 20, reset: Some(0) },
    ModelledRegister { name: "PRIVBB2R7", offset: reg::PRIVBB2R1 + 24, reset: Some(0) },
    ModelledRegister { name: "PRIVBB2R8", offset: reg::PRIVBB2R1 + 28, reset: Some(0) },
];

/// Which of the option registers is at `offset`, if one is.
fn option_index(offset: u32) -> Option<usize> {
    let index = (offset.checked_sub(reg::OPTR)? / 4) as usize;
    (index < options::COUNT).then_some(index)
}

/// The pages of a bank of `chip`, which has two.
fn bank_pages(chip: &Description) -> u32 {
    chip.flash.1 / 2 / PAGE
}

/// How many registers each set of a bank's pages has: one on the STM32U535 and
/// STM32U545, four on the STM32U575 and STM32U585 (sections 7.9.29, 7.9.30,
/// 7.9.33 and 7.9.34), and all eight on the STM32U59x and STM32U5Ax.
fn bank_words(chip: &Description) -> u32 {
    match Line::of(chip) {
        Line::U545 => 1,
        Line::U585 => 4,
        Line::U595 => 8,
    }
}

/// Refuse the option bytes `words` if `chip` cannot start with them.
pub fn options_check(chip: &Description, words: &[u32]) -> Result<(), String> {
    if options::is_beyond_bank(words, options::number_mask(&chip.options), bank_pages(chip)) {
        return Err(format!("{} is not modelled", options::BEYOND_BANK));
    }
    if trustzone::is_on(chip, words) {
        let start = trustzone::alias(chip.flash.0).expect("the flash has a secure alias");
        let mask = options::number_mask(&chip.options);
        options::trustzone_check(words, start, mask, bank_pages(chip))?;
    }
    Ok(())
}

/// Add FLASH.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let irqs = ["global", "S"].map(|wanted| {
        let mut named = description.interrupts.iter().zip(&description.interrupt_names);
        let (&irq, _) = named.find(|(_, name)| *name == wanted).expect("FLASH has two interrupts");
        irq
    });
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        may_hang: cx.shared.u5.line != Line::U545 && cx.is_revision(&["X", "W"]),
        irqs,
        flash: chip.flash,
        times: Times {
            quad: cx.time("tprog"),
            burst_quad: cx.time("tprog(burst)"),
            page: cx.time("tERASE"),
            bank: cx.time("tME(bank)"),
            all: cx.time("tME"),
        },
        areas: Areas::new(chip.flash),
        options: Options::new(&cx.options, &chip.options, bank_pages(chip)),
        acr: 0,
        eccr: 0,
        sides: [Side::new(CR_RESET), Side::new(SECCR_RESET)],
        protection: Protection::new(cx.trustzone, bank_pages(chip), bank_words(chip)),
        first_option_key: false,
        first_power_down_key: [false; 2],
        power_down_unlocked: [false; 2],
        buffer: None,
        operation: None,
        by: NON_SECURE,
        end: None,
        waiting: None,
        interrupted: false,
    };
    cx.shared.loaded = regs.options.for_others(cx.shared.loaded);
    let last = description.base + description.size - 1;
    let id = cx.builder.peripheral(
        &description.name,
        description.base,
        last,
        Async::new(regs, behaviour),
    );
    cx.builder.programs_in_banks(id, "flash", 2);
    // Section 7.3.2: "512 bytes OTP (one-time programmable) bytes for user
    // data".
    cx.builder.memory("OTP", OTP_START, OTP_SIZE, false, 0xFF);
    cx.secure_alias("OTP", OTP_START);
    cx.builder.programs(id, "OTP");
}

/// FLASH's behaviour: it runs the operations that the registers start, wakes
/// the banks, and answers the accesses that wait for either.
async fn behaviour(cx: Cx<Regs>) {
    if cx.regs(|regs| regs.interrupted) {
        cx.fault(PeripheralFault::Undefined {
            what: "the flash's contents after a reset during a program or erase operation",
        });
    }
    loop {
        if let Some(operation) = cx.regs(|regs| regs.started()) {
            match refusal(&cx, &operation).await {
                Some(flag) => cx.access(|regs, bus| regs.refuse(flag, bus)),
                None => cx.access(|regs, bus| regs.begin(&operation, bus)),
            }
        }
        cx.access(Regs::settle);
        if cx.regs(|regs| regs.can_answer()) {
            // A write may have started an operation.
            answer(&cx).await;
            continue;
        }
        cx.access(Regs::power_down);
        wait(&cx).await;
    }
}

/// Wait for a write of a register, or for the time that something is over.
async fn wait(cx: &Cx<Regs>) {
    // A flag requests the interrupt from the cycle after it rose.
    let request = cx.regs(|regs| regs.sides.each_ref().map(|side| side.raised_at + 1));
    let request = request.into_iter().max().unwrap_or(0);
    let request = (request > cx.now()).then(|| cx.until(request));
    let end = cx.regs(|regs| regs.end.into_iter().chain(regs.areas.next()).min());
    let end = end.map(|end| cx.nets(|_, clock| clock.edge_at_or_after(end)));
    let end = end.into_iter().flat_map(|end| [cx.until(end), cx.clock_changed()]);
    first(std::iter::once(cx.written()).chain(request).chain(end)).await;
}

/// The error flag with which `operation` does not run, if it does not.
async fn refusal(cx: &Cx<Regs>, operation: &Operation) -> Option<u32> {
    let Operation::Program { addr, words } = operation else { return None };
    if cx.regs(|regs| regs.is_protected(*addr)) {
        return Some(WRPERR);
    }
    let is_otp = cx.regs(|regs| regs.areas.at(*addr) == OTP);
    let rights = cx.regs(|regs| regs.own_rights());
    for (index, quad) in words.chunks(4).enumerate() {
        let mut erased = true;
        for word in 0..4 {
            let addr = addr + QUAD * index as u32 + 4 * word;
            let old = cx.bus_read_as(rights, addr, Size::Word).await.expect("the flash is open");
            erased &= old == u32::MAX;
        }
        // Section 7.9.7: PROGERR is set when a quad-word "contains a value
        // different from all 1 before programming, except if the data to write
        // is all 0". Table 71: a write to the OTP area that is "not virgin" has
        // no effect and sets PROGERR.
        if erased || !is_otp && quad.iter().all(|&word| word == 0) {
            continue;
        }
        if index > 0 {
            cx.fault(PeripheralFault::Undefined {
                what: "a burst to the flash whose first quad-word is erased and a later one is not",
            });
        }
        return Some(PROGERR);
    }
    None
}

/// Answer the access that waited, now that nothing keeps it.
async fn answer(cx: &Cx<Regs>) {
    cx.regs(|regs| regs.waiting = None);
    let access = cx.deferred().await;
    let reads = access.write.is_none();
    let answer = if reads && cx.regs(|regs| regs.areas.at(access.addr) != 0) {
        {
            let read = cx.bus_read_as(access.rights, access.addr, access.size).await;
            Ok(read.expect("the flash is open"))
        }
    } else {
        cx.access(|regs, bus| regs.perform(&access, bus))
    };
    cx.answer(access, answer);
}

/// What the flash does while BSY is set.
#[derive(Clone, Debug)]
enum Operation {
    /// Program `words`, a quad-word or a burst, from `addr`.
    Program { addr: u32, words: Vec<u32> },
    /// Erase the page at `first`.
    Page { first: u32 },
    /// Erase the bank at `first`.
    Bank { first: u32 },
    /// Erase both banks.
    All,
    /// Program the option bytes with these.
    Options([u32; options::COUNT]),
}

/// How long the operations take: DS14216 rev 5 table 88.
#[derive(Clone)]
struct Times {
    /// Programming a quad-word.
    quad: Time,
    /// Programming a quad-word of a burst.
    burst_quad: Time,
    page: Time,
    bank: Time,
    all: Time,
}

/// The registers that Secure code has of its own, and those that all code has.
#[derive(Clone)]
struct Side {
    /// FLASH_NSCR or FLASH_SECCR.
    cr: u32,
    /// FLASH_NSSR or FLASH_SECSR, without BSY and WDW.
    sr: u32,
    /// The cycle at which a flag of `sr` last rose.
    raised_at: u64,
    /// The first key of the two was written.
    first_key: bool,
}

/// The indices of the sides. What the Non-secure side does, it does to
/// Non-secure pages, whoever writes its registers.
const NON_SECURE: usize = 0;
const SECURE: usize = 1;

impl Side {
    fn new(cr: u32) -> Side {
        Side { cr, sr: 0, raised_at: 0, first_key: false }
    }
}

/// The words that were written of a quad-word or a burst.
#[derive(Clone)]
struct Buffer {
    /// The side whose registers it goes by.
    by: usize,
    addr: u32,
    words: Vec<u32>,
    burst: bool,
}

/// The registers of FLASH.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    /// The chip has the erratum of the prefetch in the low-power modes.
    may_hang: bool,
    /// The interrupts of each side.
    irqs: [u32; 2],
    /// Where the flash is, and its size.
    flash: (u32, u32),
    times: Times,
    areas: Areas,
    options: Options,
    acr: u32,
    eccr: u32,
    sides: [Side; 2],
    protection: Protection,
    /// The first key of the two was written.
    first_option_key: bool,
    /// The same of FLASH_PDKEY1R and FLASH_PDKEY2R, and whether both keys were.
    first_power_down_key: [bool; 2],
    power_down_unlocked: [bool; 2],
    /// The write buffer, if it holds anything.
    buffer: Option<Buffer>,
    /// The operation under way, from the write that started it.
    operation: Option<Operation>,
    /// The side that started it.
    by: usize,
    /// When it is over, once it has begun.
    end: Option<Time>,
    /// The access that was deferred.
    waiting: Option<Waiting>,
    /// A reset came during an operation.
    interrupted: bool,
}

/// An access that waits for the flash.
#[derive(Clone, Copy)]
struct Waiting {
    by: usize,
    addr: u32,
    size: Size,
    writes: bool,
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

impl Regs {
    fn is_busy(&self) -> bool {
        self.operation.is_some()
    }

    /// The bank at `addr`, 0 or 1, and the offset in it, if that is in the main
    /// flash.
    fn bank_at(&self, addr: u32) -> Option<(usize, u32)> {
        let (start, size) = self.flash;
        let offset = addr.checked_sub(start).filter(|&offset| offset < size)?;
        Some(((offset / (size / 2)) as usize, offset % (size / 2)))
    }

    /// Whether `addr` is under write protection.
    fn is_protected(&self, addr: u32) -> bool {
        self.bank_at(addr).is_some_and(|(bank, offset)| self.options.is_protected(bank, offset))
    }

    fn gate_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return unmodelled("the flash interface with its clock disabled in RCC");
        }
        Ok(())
    }

    /// The side that an access is for.
    fn side(&self, cx: &BusCx) -> usize {
        if self.protection.is_secure(cx.rights()) { SECURE } else { NON_SECURE }
    }

    /// The rights with which the operation under way reads the flash.
    fn own_rights(&self) -> Rights {
        Rights { secure: self.by == SECURE, privileged: true }
    }

    /// What becomes of an access to the flash at `addr`, by the rules on pages.
    fn verdict(&self, addr: u32, writes: bool, rights: Rights) -> Verdict {
        match self.bank_at(addr) {
            Some((bank, offset)) => {
                self.protection.page(&self.options, bank, offset / PAGE, rights)
            }
            None if writes => self.protection.otp_write(rights),
            None => Verdict::Open,
        }
    }

    /// FLASH_NSSR or FLASH_SECSR as it reads. BSY and WDW are set in both "by a
    /// secure or nonsecure operation" (section 7.9.8).
    fn sr(&self, by: usize) -> u32 {
        let busy = if self.is_busy() { BSY } else { 0 };
        let waits = if self.buffer.is_some() { WDW } else { 0 };
        let down = if by == SECURE { 0 } else { self.areas.down() << PD1.trailing_zeros() };
        self.sides[by].sr | busy | waits | down
    }

    // ---- operations ----

    /// The operation that was started and has not begun.
    fn started(&self) -> Option<Operation> {
        self.operation.clone().filter(|_| self.end.is_none())
    }

    /// The areas that the operation under way changes.
    // TODO: measure on hardware which bank waits while the option bytes or the
    // OTP area are programmed. The manual does not say. In the model none does.
    fn changing(&self) -> areas::Set {
        match self.operation {
            None | Some(Operation::Options(_)) => 0,
            Some(
                Operation::Program { addr: at, .. }
                | Operation::Page { first: at }
                | Operation::Bank { first: at },
            ) => self.areas.at(at),
            Some(Operation::All) => BANKS,
        }
    }

    fn duration(&self, operation: &Operation) -> Time {
        match operation {
            Operation::Program { words, .. } if words.len() > 4 => (1..words.len() / 4)
                .fold(self.times.burst_quad, |time, _| time + self.times.burst_quad),
            Operation::Program { .. } => self.times.quad,
            Operation::Page { .. } => self.times.page,
            Operation::Bank { .. } => self.times.bank,
            Operation::All => self.times.all,
            // No document says how long the option bytes take. The model has
            // them take the erase of a page and the programming of a quad-word.
            // TODO: measure it on hardware.
            Operation::Options(_) => self.times.page + self.times.quad,
        }
    }

    fn start(&mut self, by: usize, operation: Operation) {
        self.operation = Some(operation);
        self.by = by;
    }

    /// Begin `operation`, with the banks it changes closed. Section 7.3.4: an
    /// erase wakes its banks, and "an option byte modification" both.
    fn begin(&mut self, operation: &Operation, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        let changing = self.changing();
        let needed = if changing == 0 { BANKS } else { changing };
        self.areas.wake(needed, now);
        let start = self.areas.awake_at(needed).unwrap_or(now);
        self.end = Some(start + self.duration(operation));
    }

    /// The operation that was started does not run, for the reason that `flag`
    /// gives.
    fn refuse(&mut self, flag: u32, cx: &BusCx) {
        self.operation = None;
        self.fail(self.by, flag, cx);
    }

    /// Do what is due: end the operation, and open the banks that are awake.
    fn settle(&mut self, cx: &mut BusCx) {
        let now = cx.clock.time_of_edge(cx.cycle);
        self.areas.settle(now);
        if self.end.is_some_and(|end| end <= now) {
            self.end = None;
            let operation = self.operation.take().expect("the operation has begun");
            self.finish(operation, cx);
        }
        self.areas.close(self.changing(), cx);
        self.protection.publish(&self.options, self.flash.0, cx);
        // Table 62.
        let is_inverted = self.sides[SECURE].cr & INV != 0;
        let is_secure = self.protection.has_secure_pages(&self.options) != is_inverted;
        if cx.shared::<Shared>().u5.aware.is_flash_secure != is_secure {
            cx.shared_mut::<Shared>().u5.aware.is_flash_secure = is_secure;
        }
    }

    /// Put the banks in power-down that FLASH_ACR requests, but one that is
    /// being accessed. Section 7.3.4: "the power-down request is delayed until
    /// the access is completed".
    fn power_down(&mut self, cx: &mut BusCx) {
        let requested = (self.acr & (PDREQ1 | PDREQ2)) >> PDREQ1.trailing_zeros();
        let accessed = self.waiting.map_or(0, |access| self.areas.at(access.addr));
        let banks = requested & !(accessed | self.changing());
        if banks == 0 {
            return;
        }
        self.areas.power_down(banks);
        self.areas.close(self.changing(), cx);
        // "PDREQx in FLASH_ACR is automatically reset, and the PDKEYxR is
        // locked."
        self.acr &= !(banks << PDREQ1.trailing_zeros());
        for (bank, unlocked) in self.power_down_unlocked.iter_mut().enumerate() {
            *unlocked &= banks & 1 << bank == 0;
        }
    }

    /// `operation` is over: change the memory.
    fn finish(&mut self, operation: Operation, cx: &mut BusCx) {
        let (start, size) = self.flash;
        let bank = size / 2;
        match operation {
            Operation::Program { addr, words } => {
                let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
                cx.memory(MemoryRequest::Program { addr, data });
            }
            Operation::Page { first } => cx.memory(MemoryRequest::Erase { addr: first, len: PAGE }),
            Operation::Bank { first } => cx.memory(MemoryRequest::Erase { addr: first, len: bank }),
            Operation::All => cx.memory(MemoryRequest::Erase { addr: start, len: size }),
            Operation::Options(words) => self.options.program(words),
        }
        // Section 7.9.9: STRT "is cleared when BSY is cleared in FLASH_NSSR",
        // and so is OPTSTRT.
        let by = self.by;
        self.sides[by].cr &= !(STRT | OPTSTRT);
        // Section 7.9.7: EOP "is set only if the nonsecure end of operation
        // interrupts are enabled".
        if self.sides[by].cr & EOPIE != 0 {
            self.raise(by, EOP, cx);
        }
    }

    fn raise(&mut self, by: usize, flags: u32, cx: &BusCx) {
        self.sides[by].sr |= flags;
        self.sides[by].raised_at = cx.cycle;
    }

    /// An operation does not run, for the reason that `flag` gives.
    fn error_raise(&mut self, by: usize, flag: u32, cx: &BusCx) {
        // Section 7.9.7: OPERR "is set only if nonsecure error interrupts are
        // enabled".
        let error = if self.sides[by].cr & ERRIE != 0 { OPERR } else { 0 };
        self.raise(by, flag | error, cx);
    }

    /// Programming does not run, for the reason that `flag` gives. "Any
    /// programming error flushes the write buffer" (section 7.3.9).
    fn fail(&mut self, by: usize, flag: u32, cx: &BusCx) {
        self.error_raise(by, flag, cx);
        self.buffer = None;
    }

    /// Whether an error of before, or the bits set in the control register of
    /// the side `by`, keep an operation from starting (section 7.3.9).
    fn is_out_of_sequence(&self, by: usize) -> bool {
        let Side { cr, sr, .. } = self.sides[by];
        let programs = cr & PG != 0 && cr & ERASES != 0;
        let mixed = cr & PER != 0 && cr & (MER1 | MER2) != 0;
        sr & ERRORS != 0 || programs || mixed
    }

    /// The core writes to the flash, or to the OTP area.
    fn flash_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if cx.outside() {
            return unmodelled("a write to the flash by a debugger or a DMA");
        }
        self.gate_check(cx)?;
        let by = self.side(cx);
        // Tables 68, 71 and 73: a write that the page does not take has no
        // effect and sets WRPERR.
        // TODO: measure on hardware whether it does without PG too, as here,
        // and what becomes of the words that were written before.
        if !gtzc::passes(self.verdict(addr, true, cx.rights()), FLASH_MEMORY, cx) {
            self.fail(by, WRPERR, cx);
            return Ok(());
        }
        // Section 7.3.10: "the user software must ensure to not stall C-Bus
        // with multiple consecutive writes".
        let access = Waiting { by, addr, size, writes: true };
        if self.is_kept(access) {
            return self.defer(access, cx).map(|_| ());
        }
        if self.sides[by].cr & PG == 0 || self.is_out_of_sequence(by) {
            self.fail(by, PGSERR, cx);
        } else if size != Size::Word {
            self.fail(by, SIZERR, cx);
        } else if !self.word_take(by, addr, value)? {
            self.fail(by, PGAERR, cx);
        }
        Ok(())
    }

    /// Take a word into the write buffer, and start programming once that is
    /// full. False if the word is not where the next has to be (section 7.3.7).
    fn word_take(&mut self, by: usize, addr: u32, value: u32) -> Result<bool, PeripheralFault> {
        let burst = self.sides[by].cr & BWR != 0;
        let bytes = if burst { BURST } else { QUAD };
        let mut buffer = match self.buffer.take() {
            None if !addr.is_multiple_of(bytes) => return Ok(false),
            None => Buffer { by, addr, words: Vec::new(), burst },
            Some(buffer) if buffer.by != by => {
                return undefined(
                    "a write to the flash by one Security state while words of the other wait (WDW)",
                );
            }
            Some(buffer) if buffer.burst != burst => {
                return undefined("a change of FLASH_NSCR's BWR while FLASH_NSSR's WDW is set");
            }
            Some(buffer) => buffer,
        };
        if addr != buffer.addr + 4 * buffer.words.len() as u32 {
            if !burst && addr & !(QUAD - 1) == buffer.addr {
                return undefined("the words of a quad-word written to the flash out of order");
            }
            return Ok(false);
        }
        buffer.words.push(value);
        if 4 * buffer.words.len() as u32 == bytes {
            self.start(by, Operation::Program { addr: buffer.addr, words: buffer.words });
        } else {
            self.buffer = Some(buffer);
        }
        Ok(true)
    }

    /// Whether the erase of `pages` of the side `by`, where a bank stands for
    /// all of its pages, does not start, which sets WRPERR: tables 68, 70, 73
    /// and 74.
    fn is_erase_denied(&self, by: usize, pages: &[(usize, Option<u32>)], cx: &mut BusCx) -> bool {
        // Whoever writes a register of a side, the operation is that side's.
        let rights = Rights { secure: by == SECURE, ..cx.rights() };
        let (protection, options) = (&self.protection, &self.options);
        let verdicts = pages.iter().map(|&(bank, page)| match page {
            Some(page) => protection.page(options, bank, page, rights),
            None => protection.bank(options, bank, rights),
        });
        let verdict = verdicts.max().unwrap_or(Verdict::Open);
        // Section 7.6.1: "a software mass erase cannot be performed if one area
        // is write-protected".
        let is_protected = pages.iter().any(|&(bank, page)| match page {
            Some(page) => options.is_protected(bank, page * PAGE),
            None => !options.protected(bank).is_empty(),
        });
        !gtzc::passes(verdict, FLASH_MEMORY, cx) || is_protected
    }

    /// STRT is set in the control register of the side `by`: start the erase
    /// that it selects.
    fn erase(&mut self, by: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let cr = self.sides[by].cr;
        if self.is_out_of_sequence(by) || cr & ERASES == 0 || self.buffer.is_some() {
            self.error_raise(by, PGSERR, cx);
            return Ok(());
        }
        let (start, bank) = (self.flash.0, self.flash.1 / 2);
        let (operation, pages): (_, &[_]) = match cr & ERASES {
            PER => {
                let offset = ((cr & PNB) >> 3) * PAGE;
                if offset >= bank {
                    return unmodelled("a page beyond the bank in FLASH_NSCR's PNB");
                }
                let index = usize::from(cr & BKER != 0);
                let first = start + index as u32 * bank + offset;
                (Operation::Page { first }, &[(index, Some(offset / PAGE))])
            }
            MER1 => (Operation::Bank { first: start }, &[(0, None)]),
            MER2 => (Operation::Bank { first: start + bank }, &[(1, None)]),
            _ => (Operation::All, &[(0, None), (1, None)]),
        };
        if self.is_erase_denied(by, pages, cx) {
            self.error_raise(by, WRPERR, cx);
            return Ok(());
        }
        self.start(by, operation);
        self.sides[by].cr |= STRT;
        Ok(())
    }

    /// OPTSTRT is set: program the option bytes with what their registers hold,
    /// section 7.4.2.
    fn options_program(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.sides[NON_SECURE].sr & ERRORS != 0 || self.buffer.is_some() {
            self.error_raise(NON_SECURE, PGSERR, cx);
            return Ok(());
        }
        match self.options.new_words(self.protection.hidden()) {
            Ok(words) => {
                self.start(NON_SECURE, Operation::Options(words));
                self.sides[NON_SECURE].cr |= OPTSTRT;
            }
            Err(Refusal::Invalid) => self.error_raise(NON_SECURE, OPTWERR, cx),
            Err(Refusal::Fault(fault)) => return Err(fault),
        }
        Ok(())
    }

    // ---- registers ----

    /// Take a new FLASH_ACR.
    fn acr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & SLEEP_PD != 0 {
            return unmodelled("the power-down of the flash in Sleep mode (FLASH_ACR SLEEP_PD)");
        }
        if value & !(LATENCY | PRFTEN | LPM | PDREQ1 | PDREQ2) != 0 {
            return unmodelled("a reserved bit of FLASH_ACR");
        }
        let limits = if value & LPM != 0 { FlashLimits::U5_LOW_POWER } else { FlashLimits::U5 };
        let now = cx.clock.time_of_edge(cx.cycle);
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        clocks.settle(now)?;
        clocks.flash_reads_set(limits, value & LATENCY)?;
        // Section 7.9.1: each PDREQ "is write-protected with" its key register,
        // and software can only set it.
        let mut requests = self.acr & (PDREQ1 | PDREQ2);
        for (bit, unlocked) in [PDREQ1, PDREQ2].into_iter().zip(self.power_down_unlocked) {
            requests |= if unlocked { value & bit } else { 0 };
        }
        self.acr = value & !(PDREQ1 | PDREQ2) | requests;
        Ok(())
    }

    /// Take a key for the control register of the side `by`, section 7.3.5.
    fn key_write(&mut self, by: usize, size: Size, value: u32) -> Result<(), PeripheralFault> {
        let either = |non_secure, secure| if by == SECURE { secure } else { non_secure };
        if size != Size::Word {
            return unmodelled(either(
                "a write to FLASH_NSKEYR that is not a word",
                "a write to FLASH_SECKEYR that is not a word",
            ));
        }
        let side = &mut self.sides[by];
        if side.cr & LOCK == 0 {
            return unmodelled(either(
                "a key in FLASH_NSKEYR while FLASH_NSCR is not locked",
                "a key in FLASH_SECKEYR while FLASH_SECCR is not locked",
            ));
        }
        let second = std::mem::replace(&mut side.first_key, true);
        if value != KEYS[usize::from(second)] {
            // "In the case of a wrong key sequence, a bus error is detected and
            // a HardFault interrupt is generated."
            return unmodelled(either(
                "a wrong key in FLASH_NSKEYR, which is a bus error,",
                "a wrong key in FLASH_SECKEYR, which is a bus error,",
            ));
        }
        if second {
            side.first_key = false;
            side.cr &= !LOCK;
        }
        Ok(())
    }

    /// Take a key for the bits of the options, section 7.4.2.
    fn option_key_write(&mut self, size: Size, value: u32) -> Result<(), PeripheralFault> {
        if size != Size::Word {
            return unmodelled("a write to FLASH_OPTKEYR that is not a word");
        }
        // Section 7.9.9: "LOCK bit in FLASH_NSCR must be cleared before doing
        // the unlock sequence for OPTLOCK bit."
        if self.sides[NON_SECURE].cr & LOCK != 0 {
            return undefined("a key in FLASH_OPTKEYR while FLASH_NSCR's LOCK is set");
        }
        if self.sides[NON_SECURE].cr & OPTLOCK == 0 {
            return unmodelled("a key in FLASH_OPTKEYR while FLASH_NSCR's OPTLOCK is clear");
        }
        let second = std::mem::replace(&mut self.first_option_key, true);
        if value != OPTION_KEYS[usize::from(second)] {
            return unmodelled("a wrong key in FLASH_OPTKEYR");
        }
        if second {
            self.first_option_key = false;
            self.sides[NON_SECURE].cr &= !OPTLOCK;
        }
        Ok(())
    }

    /// Take a key for the PDREQ of `bank`, 0 or 1: sections 7.9.5 and 7.9.6.
    fn power_down_key_write(
        &mut self,
        bank: usize,
        size: Size,
        value: u32,
    ) -> Result<(), PeripheralFault> {
        if size != Size::Word {
            return unmodelled("a write to FLASH_PDKEY1R or FLASH_PDKEY2R that is not a word");
        }
        if self.power_down_unlocked[bank] {
            return undefined("a key in FLASH_PDKEY1R or FLASH_PDKEY2R after both were taken");
        }
        let second = std::mem::replace(&mut self.first_power_down_key[bank], true);
        if value != POWER_DOWN_KEYS[bank][usize::from(second)] {
            return undefined("a wrong key in FLASH_PDKEY1R or FLASH_PDKEY2R");
        }
        if second {
            self.first_power_down_key[bank] = false;
            self.power_down_unlocked[bank] = true;
        }
        Ok(())
    }

    /// Write FLASH_NSCR, section 7.9.9. A write while it is locked does
    /// nothing.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let old = self.sides[NON_SECURE].cr;
        if old & LOCK != 0 {
            return Ok(());
        }
        if value & !CR_BITS != 0 {
            return unmodelled("a reserved bit of FLASH_NSCR");
        }
        // Neither OPTSTRT nor OBL_LAUNCH can be written "if OPTLOCK bit is
        // set".
        let options = if old & OPTLOCK == 0 { value & (OPTSTRT | OBL_LAUNCH) } else { 0 };
        if options != 0 && value & (LOCK | OPTLOCK) != 0 {
            return undefined("FLASH_NSCR's OPTSTRT or OBL_LAUNCH in the write that locks it");
        }
        if options & OBL_LAUNCH != 0 && value & (STRT | OPTSTRT) != 0 {
            return undefined("FLASH_NSCR's OBL_LAUNCH in the write that starts an operation");
        }
        // Section 7.4.2: "If LOCK in FLASH_NSCR is set by software, OPTLOCK is
        // automatically set too."
        let lock = if value & LOCK != 0 { OPTLOCK } else { 0 };
        self.sides[NON_SECURE].cr = value & !(STRT | OPTSTRT | OBL_LAUNCH) | old & SET_ONLY | lock;
        match (value & STRT != 0, options) {
            // Section 7.3.9: PGSERR "If STRT and OPTSTRT are set at the same
            // time".
            (true, OPTSTRT) => self.error_raise(NON_SECURE, PGSERR, cx),
            (true, _) => return self.erase(NON_SECURE, cx),
            (false, OPTSTRT) => return self.options_program(cx),
            (false, OBL_LAUNCH) => cx.hold_in_reset(Reset::OptionBytes),
            _ => {}
        }
        Ok(())
    }

    /// Write FLASH_SECCR, section 7.9.10. A write while it is locked does
    /// nothing. INV changes what RCC takes for the security of the flash.
    fn secure_cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let old = self.sides[SECURE].cr;
        if old & LOCK != 0 {
            return Ok(());
        }
        if value & !SECCR_BITS != 0 {
            return unmodelled("a reserved bit of FLASH_SECCR");
        }
        self.sides[SECURE].cr = value & !STRT;
        if value & STRT != 0 { self.erase(SECURE, cx) } else { Ok(()) }
    }

    /// Leave an access until nothing keeps it, and wake the banks that it
    /// needs.
    fn defer(&mut self, access: Waiting, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let Waiting { by, addr, size, writes } = access;
        cx.defer()?;
        if !writes || self.takes_word(by, size) {
            let now = cx.clock.time_of_edge(cx.cycle);
            self.areas.wake(self.areas.at(addr), now);
        }
        self.waiting = Some(access);
        Ok(0)
    }

    /// Whether the flash takes a write of `size` into its buffer. Section
    /// 7.3.4: "a valid write access" wakes the bank.
    fn takes_word(&self, by: usize, size: Size) -> bool {
        self.sides[by].cr & PG != 0 && !self.is_out_of_sequence(by) && size == Size::Word
    }

    /// Whether something keeps `access` from being answered.
    fn is_kept(&self, access: Waiting) -> bool {
        let Waiting { by, addr, size, writes } = access;
        let touched = self.areas.at(addr);
        if touched != 0 {
            let asleep = touched & self.areas.asleep() != 0;
            return if writes {
                self.is_busy() || asleep && self.takes_word(by, size)
            } else {
                asleep || touched & self.changing() != 0
            };
        }
        match (addr - self.base) & !3 {
            // Section 7.9.9: "the write access is stalled until BSY bits are
            // reset", and a read has "no wait state when no flash memory
            // operation is ongoing".
            reg::NSCR | reg::SECCR => self.is_busy(),
            // Section 7.9.13: "no wait state when no option bytes modification
            // is ongoing".
            offset if option_index(offset).is_some() => {
                matches!(self.operation, Some(Operation::Options(_)))
            }
            _ => false,
        }
    }

    /// Whether an access waits that nothing keeps any more.
    fn can_answer(&self) -> bool {
        self.waiting.is_some_and(|access| !self.is_kept(access))
    }

    /// The access that waited, now that nothing keeps it.
    fn perform(&mut self, access: &Deferred, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match access.write {
            Some(value) => self.write(access.addr, access.size, value, cx).map(|()| 0),
            None => self.read(access.addr, access.size, cx),
        }
    }
}

/// The registers take bytes, half-words and words, but the key registers words
/// only.
impl MemoryMapped for Regs {
    /// The flash's memory answers itself, but not from a bank that an operation
    /// has closed.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let is_memory = self.areas.at(addr) != 0;
        let offset = addr.wrapping_sub(self.base);
        // Tables 68, 72 and 73: a read that is not permitted gives 0.
        let (verdict, source) = match is_memory {
            true => (self.verdict(addr, false, cx.rights()), FLASH_MEMORY),
            false => (self.protection.register(offset & !3, cx.rights()), FLASH_REGISTERS),
        };
        if !gtzc::passes(verdict, source, cx) {
            self.gate_check(cx)?;
            return Ok(0);
        }
        let access = Waiting { by: self.side(cx), addr, size, writes: false };
        if is_memory || self.is_kept(access) {
            return self.defer(access, cx);
        }
        self.gate_check(cx)?;
        let value = match offset & !3 {
            reg::ACR => self.acr,
            // The key registers are write-only. Their reset value is 0. No
            // reset has interrupted an operation, or the run would have
            // stopped.
            reg::NSKEYR | reg::SECKEYR | reg::OPTKEYR | reg::PDKEY1R | reg::PDKEY2R | reg::OPSR => {
                0
            }
            reg::NSSR => self.sr(NON_SECURE),
            reg::SECSR => self.sr(SECURE),
            reg::NSCR => self.sides[NON_SECURE].cr,
            reg::SECCR => self.sides[SECURE].cr,
            reg::ECCR => self.eccr,
            register => {
                let option = option_index(register).map(|index| self.options.read(index));
                match option.or_else(|| self.protection.read(register)) {
                    Some(value) => value,
                    None => return Err(self.names.no_model(offset)),
                }
            }
        };
        let (mask, shift) = lanes(offset, size);
        Ok((value & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.areas.at(addr) != 0 {
            return self.flash_write(addr, size, value, cx);
        }
        self.gate_check(cx)?;
        let offset = addr - self.base;
        let verdict = self.protection.register(offset & !3, cx.rights());
        if !gtzc::passes(verdict, FLASH_REGISTERS, cx) {
            return Ok(());
        }
        let access = Waiting { by: self.side(cx), addr, size, writes: true };
        if self.is_kept(access) {
            return self.defer(access, cx).map(|_| ());
        }
        let (mask, shift) = lanes(offset, size);
        let written = value << shift & mask;
        match offset & !3 {
            reg::ACR => self.acr_write(self.acr & !mask | written, cx),
            reg::NSKEYR => self.key_write(NON_SECURE, size, value),
            reg::SECKEYR => self.key_write(SECURE, size, value),
            reg::NSSR if written & !(CLEARED | READ_ONLY) != 0 => {
                unmodelled("a reserved bit of FLASH_NSSR")
            }
            reg::NSSR => {
                self.sides[NON_SECURE].sr &= !written;
                Ok(())
            }
            reg::SECSR if written & !(SECURE_CLEARED | BSY | WDW) != 0 => {
                unmodelled("a reserved bit of FLASH_SECSR")
            }
            reg::SECSR => {
                self.sides[SECURE].sr &= !written;
                Ok(())
            }
            reg::NSCR => self.cr_write(self.sides[NON_SECURE].cr & !mask | written, cx),
            reg::SECCR => self.secure_cr_write(self.sides[SECURE].cr & !mask | written, cx),
            reg::ECCR if written & !(ECCIE | ECC_ERROR) != 0 => {
                unmodelled("a reserved bit of FLASH_ECCR")
            }
            reg::ECCR => {
                self.eccr = (self.eccr & !mask | written) & ECCIE;
                Ok(())
            }
            reg::OPTKEYR => self.option_key_write(size, value),
            reg::PDKEY1R => self.power_down_key_write(0, size, value),
            reg::PDKEY2R => self.power_down_key_write(1, size, value),
            reg::OPSR => unmodelled("a write to FLASH_OPSR, which is read-only"),
            register => {
                let Some(index) = option_index(register) else {
                    let Some(old) = self.protection.read(register) else {
                        return Err(self.names.no_model(offset));
                    };
                    let value = old & !mask | written;
                    return self.protection.write(register, value, cx.rights(), &self.options);
                };
                // Section 7.9.14: "This register can not be written if OPTLOCK
                // bit is set."
                if self.sides[NON_SECURE].cr & OPTLOCK == 0 {
                    self.options.write(index, self.options.read(index) & !mask | written);
                }
                Ok(())
            }
        }
    }
}

impl Registers for Regs {
    /// Section 7.8, table 78.
    fn interrupts(&self, cycle: u64) -> u64 {
        let sides = self.sides.iter().zip(self.irqs);
        let requested = sides.filter(|(side, _)| {
            let requests = |flag, enable| side.sr & flag != 0 && side.cr & enable != 0;
            (requests(EOP, EOPIE) || requests(OPERR, ERRIE)) && side.raised_at < cycle
        });
        requested.fold(0, |lines, (_, irq)| lines | 1 << irq)
    }

    /// ES0499 rev 12 section 2.2.26 and ES0553 rev 6 section 2.2.13, on
    /// revisions X and W: entering a low-power
    /// mode with the prefetch on and "Flash latency ≥ 5 wait-states" may hang
    /// the chip. At four it does not if the WFI is at the start of a line,
    /// which the flash does not know: the model reports nothing then.
    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.is_busy() {
            return unmodelled("a low-power mode while FLASH_NSSR's BSY is set");
        }
        let has_risk = self.may_hang && self.acr & PRFTEN != 0 && self.acr & LATENCY >= 5;
        if mode.is_some() && has_risk {
            let by = "a low-power mode with the flash's prefetch on and five wait states or more, \
                      which may hang the chip (ES0499 rev 12 section 2.2.26, ES0553 rev 6 \
                      section 2.2.13)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        Ok(false)
    }

    /// The registers go back to their reset values, and both banks are awake
    /// (section 7.3.4). What FLASH_ACR sets in the clock tree, the chip puts
    /// back itself.
    ///
    /// Section 7.4.2: the option bytes are loaded "when OBL_LAUNCH is set in
    /// FLASH_NSCR" and "after a power reset (BOR reset or exit from Standby or
    /// Shutdown mode)". The model loads them as the chip enters Standby or
    /// Shutdown, where nothing can read them.
    fn reset(&mut self, initial: &Self, cause: Reset, cx: &mut BusCx) {
        let loads =
            matches!(cause, Reset::PowerOn | Reset::OptionBytes | Reset::Standby | Reset::Shutdown);
        self.options.reset(loads);
        let (options, mut areas) = (self.options.clone(), self.areas.clone());
        areas.reset();
        let mut protection = self.protection.clone();
        protection.reset();
        *self = Regs { interrupted: self.is_busy(), options, areas, protection, ..initial.clone() };
        let shared = cx.shared_mut::<Shared>();
        // The chip has put back those it was built with.
        shared.options_load(self.options.for_others(shared.loaded));
    }
}

#[cfg(test)]
mod tests;
