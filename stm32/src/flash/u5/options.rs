//! The option bytes: RM0456 rev 7 section 7.4.
//!
//! Each is a register, from FLASH_OPTR on. There are three copies: what the
//! flash holds, what the last loading took from it, which the chip goes by, and
//! what the registers show, which firmware writes.

use microsim_core::PeripheralFault;

use super::PAGE;
use super::pages::Pages;
use crate::{Fuse, LoadedOptions};

/// The option registers: FLASH_OPTR to FLASH_WRP2BR, sections 7.9.13 to 7.9.24.
pub const COUNT: usize = 12;
type Words = [u32; COUNT];

/// Why an area of write protection is refused that ends beyond its bank. A bank
/// of the STM32U535 has 8 pages with 128 Kbytes of flash and 16 with 256, and
/// one of the STM32U575 64 with 1 Mbyte, as has one of the STM32U595 128 with 2
/// Mbytes, but section 7.9.19 gives more bits for
/// a page and does not say what the others do.
pub const BEYOND_BANK: &str = "an area of write protection (the options WRP1A, WRP1B, WRP2A and \
                               WRP2B) with pages that the bank does not have";

/// The indices of the registers, by their offsets from FLASH_OPTR.
const OPTR: usize = 0;
const NSBOOTADD0R: usize = 1;
const NSBOOTADD1R: usize = 2;
/// FLASH_WRP1AR and FLASH_WRP1BR, and FLASH_WRP2AR and FLASH_WRP2BR.
const WRP: [[usize; 2]; 2] = [[6, 7], [10, 11]];
pub const SECBOOTADD0R: usize = 3;
/// FLASH_SECWM1R1 and FLASH_SECWM1R2, and FLASH_SECWM2R1 and FLASH_SECWM2R2.
const SECWM: [[usize; 2]; 2] = [[4, 5], [8, 9]];

// FLASH_OPTR, section 7.9.13.
const RDP: u32 = 0xFF;
const IWDG_SW: u32 = 1 << 16;
/// RDP at the levels 0 and 2, table 64. Any other value is level 1.
const LEVEL_0: u32 = 0xAA;
const LEVEL_2: u32 = 0xCC;
/// The level 0.5 that table 66 adds with TrustZone on.
const LEVEL_0_5: u32 = 0x55;
const TZEN: u32 = 1 << 31;

/// FLASH_SECBOOTADD0R, section 7.9.16.
const BOOT_LOCK: u32 = 1 << 0;

/// HDPxEN of FLASH_SECWMxR2, section 7.9.18.
const HDPEN: u32 = 1 << 31;

/// The UNLOCK of a WRP register, section 7.9.19.
const UNLOCK: u32 = 1 << 31;

/// The options whose effect has no model: the register, the bits, and what they
/// do.
const UNMODELLED: [(usize, u32, &str); 14] = [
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
    (OPTR, TZEN, "TrustZone by firmware (the option TZEN), which only a test can switch"),
    (NSBOOTADD0R, u32::MAX, "another boot address (the option NSBOOTADD0)"),
    (NSBOOTADD1R, u32::MAX, "another boot address (the option NSBOOTADD1)"),
    (SECBOOTADD0R, !BOOT_LOCK, "another boot address (the option SECBOOTADD0)"),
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
    /// The pages of a bank, and the bits of their numbers.
    pages: u32,
    mask: u32,
}

/// The bits of a page's number in the option bytes described by `fuses`: 5 on
/// the STM32U535 and STM32U545, 7 on the STM32U575 and STM32U585, and 8 on the
/// STM32U59x and STM32U5Ax (sections 7.9.17 to 7.9.19).
pub fn number_mask(fuses: &[Fuse]) -> u32 {
    let fields = &fuses[WRP[0][0]].fields;
    let first = fields.iter().find(|field| field.name == "WRP1A_PSTRT");
    first.expect("a U5 has write protection").mask()
}

/// The pages that the WRP register `area` protects, with page numbers of
/// `mask`: section 7.6.1 and table 63.
fn area_pages(area: u32, mask: u32) -> Pages {
    Pages::of(area & mask..=area >> 16 & mask)
}

/// Whether an area of the option bytes `words`, with page numbers of `mask`,
/// has pages beyond a bank of `pages`.
pub fn is_beyond_bank(words: &[u32], mask: u32, pages: u32) -> bool {
    let has = |area: usize| area_pages(words[area], mask).is_beyond(pages);
    WRP.into_iter().flatten().any(has)
}

/// The pages of `bank` that the watermark in the option bytes `words`, with
/// page numbers of `mask`, makes secure: section 7.5.2 and table 59.
///
/// As shipped, the area ends at the last page that its bits can name, and "all
/// flash memory is secure" (section 7.5.1), so an area may go beyond the end of
/// a smaller bank.
fn secure_pages(words: &[u32], bank: usize, mask: u32) -> Pages {
    area_pages(words[SECWM[bank][0]], mask)
}

/// The same of the hide protection:
/// section 7.5.3 and table 60. None if the area is not in the secure one.
fn hide_area(words: &[u32], bank: usize, mask: u32) -> Option<Pages> {
    let [watermark, hide] = SECWM[bank].map(|index| words[index]);
    if hide & HDPEN == 0 {
        return Some(Pages::NONE);
    }
    let [first, last, end] = [watermark, watermark >> 16, hide >> 16].map(|page| page & mask);
    let area = area_pages(end << 16 | first, mask);
    (first <= end && end <= last).then_some(area)
}

/// Why the chip cannot start with TrustZone on and the option bytes `words`, if
/// so. They have page numbers of `mask`. The flash starts at `start` in its
/// secure alias, with banks of `pages`.
pub fn trustzone_check(words: &[u32], start: u32, mask: u32, pages: u32) -> Result<(), String> {
    if words[OPTR] & RDP == LEVEL_0_5 {
        return Err(LEVEL_0_5_UNMODELLED.into());
    }
    if (0..2).any(|bank| hide_area(words, bank, mask).is_none()) {
        return Err("the hide protection (the options HDP1_PEND and HDP2_PEND) has to end in the \
                    secure area of its bank"
            .into());
    }
    // Table 26: "The boot space must be in the secure area" [sic].
    let boot = words[SECBOOTADD0R] & !0x7F;
    let page = boot.checked_sub(start).map(|offset| offset / PAGE);
    let is_secure =
        |page: u32| secure_pages(words, (page / pages) as usize, mask).has(page % pages);
    match page.filter(|&page| page < 2 * pages) {
        Some(page) if is_secure(page) => Ok(()),
        _ => Err(format!(
            "the boot address {boot:#010x} (the option SECBOOTADD0) is not in a page of the flash \
             that the options SECWM1 and SECWM2 make secure, and no other is modelled"
        )),
    }
}

const LEVEL_0_5_UNMODELLED: &str = "the readout protection of level 0.5 (the option RDP)";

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
        Options {
            writable,
            programmed: words,
            loaded: words,
            registers: words,
            pages,
            mask: number_mask(fuses),
        }
    }

    /// Whether the register `index` is a secure one: FLASH_SECBOOTADD0R and
    /// those of the watermarks.
    pub fn is_secure(index: usize) -> bool {
        index == SECBOOTADD0R || SECWM.as_flattened().contains(&index)
    }

    /// What the register `index` reads.
    pub fn read(&self, index: usize) -> u32 {
        self.registers[index]
    }

    /// Write `value` to the register `index`. Its reserved bits stay as they
    /// are.
    pub fn write(&mut self, index: usize, value: u32) {
        let writable = self.writable[index];
        let register = &mut self.registers[index];
        *register = *register & !writable | value & writable;
    }

    /// What OPTSTRT programs, or why it does not: section 7.4.2. HDPx_ACCDIS is
    /// set for the banks that `hidden` has.
    pub fn new_words(&self, hidden: [bool; 2]) -> Result<Words, Refusal> {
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
        if self.breaks_secure_rules(&new, hidden) {
            return Err(Refusal::Invalid);
        }
        let unmodelled = |what| Refusal::Fault(PeripheralFault::Unmodelled { what });
        if self.level() != LEVEL_0 && new[OPTR] & RDP == LEVEL_0 {
            return Err(unmodelled(
                "the erase of the flash, the SRAMs and the backup registers that comes with \
                 taking the readout protection back to level 0 (the option RDP)",
            ));
        }
        if new[OPTR] & TZEN != 0 && new[OPTR] & RDP == LEVEL_0_5 {
            return Err(unmodelled(LEVEL_0_5_UNMODELLED));
        }
        if is_beyond_bank(&new, self.mask, self.pages) {
            return Err(unmodelled(BEYOND_BANK));
        }
        let found = UNMODELLED.iter().find(|&&(index, bits, _)| changes(index) & bits != 0);
        found.map_or(Ok(new), |&(.., what)| Err(unmodelled(what)))
    }

    /// Whether `new` breaks a rule of sections 7.4.2 and 7.5.3 for the options
    /// of TrustZone. While it is off, firmware cannot write them.
    fn breaks_secure_rules(&self, new: &Words, hidden: [bool; 2]) -> bool {
        let old = &self.programmed;
        let changes = |index: usize| new[index] ^ old[index];
        let boot = SECBOOTADD0R;
        let is_locked = old[boot] & BOOT_LOCK != 0;
        // BOOT_LOCK: "deactivation is only possible when RDP is level 0".
        // SECBOOTADD0: "cannot be modified when BOOT_LOCK option bit is set".
        let unlocks = is_locked && new[boot] & BOOT_LOCK == 0 && self.level() != LEVEL_0;
        let moves = is_locked && changes(boot) & !BOOT_LOCK != 0;
        let banks = SECWM.into_iter().zip(hidden).enumerate();
        let areas = |(bank, (indices, hidden)): (usize, ([usize; 2], bool))| {
            hidden && indices.into_iter().any(|index| changes(index) != 0)
                || hide_area(new, bank, self.mask).is_none()
        };
        unlocks || moves || banks.into_iter().any(areas)
    }

    /// The pages of `bank`, 0 or 1, that the watermark makes secure.
    pub fn secure_pages(&self, bank: usize) -> Pages {
        secure_pages(&self.loaded, bank, self.mask)
    }

    /// The pages of `bank`, 0 or 1, under hide protection.
    pub fn hide_pages(&self, bank: usize) -> Pages {
        hide_area(&self.loaded, bank, self.mask).unwrap_or_default()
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

    /// The pages of `bank`, 0 or 1, that are under write protection.
    pub fn protected(&self, bank: usize) -> Pages {
        let areas = WRP[bank].into_iter();
        areas.fold(Pages::NONE, |all, area| all | area_pages(self.loaded[area], self.mask))
    }

    /// Whether the page at `offset` of `bank` is under write protection.
    pub fn is_protected(&self, bank: usize, offset: u32) -> bool {
        self.protected(bank).has(offset / PAGE)
    }
}
