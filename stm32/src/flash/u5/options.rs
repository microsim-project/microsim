//! The option bytes: RM0456 rev 7 section 7.4.
//!
//! Each is a register, from FLASH_OPTR on. There are three copies: what the
//! flash holds, what the last loading took from it, which the chip goes by, and
//! what the registers show, which firmware writes.

use microsim_core::PeripheralFault;

use super::PAGE;
use crate::{Fuse, LoadedOptions};

/// The option registers: FLASH_OPTR to FLASH_WRP2BR, sections 7.9.13 to 7.9.24.
pub const COUNT: usize = 12;
type Words = [u32; COUNT];

/// Why an area of write protection is refused that ends beyond its bank. A bank
/// has 8 pages with 128 Kbytes of flash and 16 with 256, but section 7.9.19
/// gives 5 bits for a page and does not say what the others do.
pub const BEYOND_BANK: &str = "an area of write protection (the options WRP1A, WRP1B, WRP2A and \
                               WRP2B) with pages that the bank does not have";

/// The indices of the registers, by their offsets from FLASH_OPTR.
const OPTR: usize = 0;
const NSBOOTADD0R: usize = 1;
const NSBOOTADD1R: usize = 2;
/// FLASH_WRP1AR and FLASH_WRP1BR, and FLASH_WRP2AR and FLASH_WRP2BR.
const WRP: [[usize; 2]; 2] = [[6, 7], [10, 11]];
/// FLASH_SECBOOTADD0R, and FLASH_SECWM1R1 to FLASH_SECWM2R2.
const SECURE: [usize; 5] = [3, 4, 5, 8, 9];

// FLASH_OPTR, section 7.9.13.
const RDP: u32 = 0xFF;
const IWDG_SW: u32 = 1 << 16;
/// RDP at the levels 0 and 2, table 64. Any other value is level 1.
const LEVEL_0: u32 = 0xAA;
const LEVEL_2: u32 = 0xCC;

/// The UNLOCK of a WRP register, section 7.9.19.
const UNLOCK: u32 = 1 << 31;

/// The options whose effect has no model: the register, the bits, and what they
/// do.
const UNMODELLED: [(usize, u32, &str); 13] = [
    (OPTR, 0b111 << 8, "another level of the brown-out reset (the option BOR_LEV)"),
    (
        OPTR,
        0b111 << 12,
        "a reset on entering a low-power mode (the options NRST_STOP, NRST_STDBY and NRST_SHDW)",
    ),
    (
        OPTR,
        1 << 15 | 1 << 25,
        "the erase of the SRAMs by a system reset (the options SRAM_RST and SRAM2_RST)",
    ),
    (
        OPTR,
        0b11 << 17,
        "a watchdog that is frozen in Stop or Standby mode (the options IWDG_STOP and IWDG_STDBY)",
    ),
    (OPTR, 1 << 19, "the hardware window watchdog (the option WWDG_SW)"),
    (OPTR, 1 << 20, "swapped flash banks (the option SWAP_BANK)"),
    (OPTR, 1 << 21, "a flash of one bank (the option DUALBANK)"),
    (
        OPTR,
        1 << 22 | 1 << 23 | 1 << 24,
        "the ECC of the SRAMs (the options BKPRAM_ECC, SRAM3_ECC and SRAM2_ECC)",
    ),
    (
        OPTR,
        0b11 << 26,
        "another choice of what the chip boots from (the options NSWBOOT0 and NBOOT0)",
    ),
    (OPTR, 0b111 << 28, "the option PA15_PUPEN, IO_VDD_HSLV or IO_VDDIO2_HSLV"),
    (OPTR, 1 << 31, "TrustZone (the option TZEN)"),
    (NSBOOTADD0R, u32::MAX, "another boot address (the option NSBOOTADD0)"),
    (NSBOOTADD1R, u32::MAX, "another boot address (the option NSBOOTADD1)"),
];

/// Why the option bytes are not programmed.
pub enum Refusal {
    /// The rules of section 7.4.2 do not allow it, which sets OPTWERR.
    Invalid,
    Fault(PeripheralFault),
}

/// The option bytes.
#[derive(Clone)]
pub struct Options {
    /// The bits of each register that can be written. The others are reserved.
    writable: Words,
    /// What the flash holds.
    programmed: Words,
    /// What the chip goes by.
    loaded: Words,
    /// What the registers hold.
    registers: Words,
    /// The pages of a bank.
    pages: u32,
}

/// The pages that the WRP register `area` protects, a bit each: section 7.6.1
/// and table 63.
fn area_pages(area: u32) -> u32 {
    let (first, last) = (area & 0x1F, area >> 16 & 0x1F);
    (first..=last).fold(0, |pages, page| pages | 1 << page)
}

/// Whether an area of the option bytes `words` has pages beyond a bank of
/// `pages`.
pub fn is_beyond_bank(words: &[u32], pages: u32) -> bool {
    let has = |area: usize| pages < 32 && area_pages(words[area]) >> pages != 0;
    WRP.into_iter().flatten().any(has)
}

impl Options {
    /// The option bytes `words`, which are described by `fuses`, of a flash
    /// with banks of `pages`.
    pub fn new(words: &[u32], fuses: &[Fuse], pages: u32) -> Options {
        let words: Words = words.try_into().expect("the options are 12 words");
        let mut writable = [0; COUNT];
        for (index, (fuse, writable)) in fuses.iter().zip(&mut writable).enumerate() {
            assert_eq!(fuse.address as usize, 4 * index, "{} is in its place", fuse.name);
            *writable = fuse.fields.iter().fold(0, |mask, field| mask | field.mask());
        }
        Options { writable, programmed: words, loaded: words, registers: words, pages }
    }

    /// What the register `index` reads. Section 7.5.1: with TrustZone off, "all
    /// secure registers are RAZ/WI".
    pub fn read(&self, index: usize) -> u32 {
        if SECURE.contains(&index) { 0 } else { self.registers[index] }
    }

    /// Write `value` to the register `index`. Its reserved bits stay as they
    /// are, and so does a secure register.
    pub fn write(&mut self, index: usize, value: u32) {
        if SECURE.contains(&index) {
            return;
        }
        let writable = self.writable[index];
        let register = &mut self.registers[index];
        *register = *register & !writable | value & writable;
    }

    /// What OPTSTRT programs, or why it does not: section 7.4.2.
    pub fn new_words(&self) -> Result<Words, Refusal> {
        let (new, old) = (self.registers, self.programmed);
        let changes = |index: usize| new[index] ^ old[index];
        let is_level_2 = self.level() == LEVEL_2;
        // The option SWAP_BANK alone can change at level 2, and has no model.
        const SWAP_BANK: u32 = 1 << 20;
        let others = (0..COUNT).any(|index| {
            let but = if index == OPTR { SWAP_BANK } else { 0 };
            changes(index) & !but != 0
        });
        if is_level_2 && others {
            return Err(Refusal::Invalid);
        }
        let mut areas = WRP.into_iter().flatten();
        if areas.any(|area| changes(area) != 0 && self.loaded[area] & UNLOCK == 0) {
            return Err(Refusal::Invalid);
        }
        let unmodelled = |what| Refusal::Fault(PeripheralFault::Unmodelled { what });
        if self.level() != LEVEL_0 && new[OPTR] & RDP == LEVEL_0 {
            return Err(unmodelled(
                "the erase of the flash, the SRAMs and the backup registers that comes with \
                 taking the readout protection back to level 0 (the option RDP)",
            ));
        }
        if is_beyond_bank(&new, self.pages) {
            return Err(unmodelled(BEYOND_BANK));
        }
        let found = UNMODELLED.iter().find(|&&(index, bits, _)| changes(index) & bits != 0);
        found.map_or(Ok(new), |&(.., what)| Err(unmodelled(what)))
    }

    /// The flash holds `words` from now on.
    pub fn program(&mut self, words: Words) {
        self.programmed = words;
    }

    /// The chip resets, which loads the option bytes if `loads`. The registers
    /// show what the chip goes by: "On system-reset rising, internal option
    /// registers are copied into option registers" (section 7.4.2).
    pub fn reset(&mut self, loads: bool) {
        if loads {
            self.loaded = self.programmed;
        }
        self.registers = self.loaded;
    }

    /// The options in force that others go by, in place of those in `others`.
    pub fn for_others(&self, others: LoadedOptions) -> LoadedOptions {
        LoadedOptions {
            hardware_watchdog: self.loaded[OPTR] & IWDG_SW == 0,
            read_protected: self.level() != LEVEL_0,
            ..others
        }
    }

    /// RDP as it is in force.
    fn level(&self) -> u32 {
        self.loaded[OPTR] & RDP
    }

    /// The pages of `bank`, 0 or 1, that are under write protection, a bit
    /// each.
    pub fn protected(&self, bank: usize) -> u32 {
        WRP[bank].into_iter().fold(0, |all, area| all | area_pages(self.loaded[area]))
    }

    /// Whether the page at `offset` of `bank` is under write protection.
    pub fn is_protected(&self, bank: usize, offset: u32) -> bool {
        self.protected(bank) & 1 << (offset / PAGE) != 0
    }
}
