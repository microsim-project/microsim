//! The protected flash region at the end of the flash: UM11126 rev 2.8 chapter
//! 10, and figure 13 with the words of its pages.
//!
//! The customer's pages are memory that the flash controller erases and
//! programs, and that a test can load as it loads firmware: the scratch, ping
//! and pong pages of the CFPA, the CMPA page and the three pages of the key
//! store. They hold zeros on a new chip here: "Before the first use of the
//! device CFPA and CMPA pages are cleared" (section 7.5.4.1.1), a blank digest
//! is zero, and `FFR_Init` of NXP's SDK needs to read the ping and the pong
//! page, which it could not if they were erased.
//!
//! Of NXP's pages, the NMPA, there is the UUID (section 47.8). They are
//! "Reserved for NXP internal use only" (section 6.5), but the power library of
//! NXP's SDK reads the chip's trims there. Bit 0 of a trim says that it is
//! valid, and the library takes those of an average chip in place of one that
//! is not. The chip here has none of the trims that the library reads.
//!
//! # Updates of the CFPA
//!
//! If the scratch page has a higher version than the ping and the pong page,
//! the boot ROM erases the older of these and copies the scratch page there
//! (section 10.2.2), which [`crate::boot`] does before the program starts. Of
//! two pages with the same version it takes the ping page, as `FFR_Init` of
//! NXP's SDK then has the pong page as the active one. The manual does not say
//! what makes a scratch page "valid", or what the ROM does with one that is
//! not.
//!
//! # What is a fault
//!
//! - the start of a chip whose pages have [`SETTINGS`] that change it, such as
//!   secure boot or another boot speed, or are erased
//! - an update of the CFPA with a digest, with a counter that goes down, or
//!   with another VENDOR_USAGE, whose counter the ROM has wrong (erratum ROM.8)
//! - an erase or a program of a page that a digest seals. The digest of the
//!   CMPA seals all pages but the scratch page, as in "Tier 2 development" of
//!   table 274, and that of a ping or pong page itself. Table 274 has the pages
//!   open in "Tier 1 development", which has the digest too, but table 273 says
//!   "Once CMPA hash is programmed then fields in CMPA region are not
//!   changeable".
//! - the rest of the NMPA
//!
//! The debug settings of both pages, DCFG_CC_SOCU, and the settings for
//! in-system programming have no effect.
// TODO: measure on hardware, without a write to the region:
// - what the pages of a new chip hold
// TODO: measure on a chip that may be lost:
// - what the ROM checks of a scratch page, and which page it erases of two with
//   the same version

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::flash::PAGE;
use crate::{SECURE, security};

/// The pages, by their offsets.
pub(crate) const SCRATCH: u32 = 0;
const PING: u32 = PAGE;
const PONG: u32 = 2 * PAGE;
/// The words of a page of the CFPA: its version, the monotonic counters of the
/// firmware's versions and of the revoked image keys, and VENDOR_USAGE.
const VERSION: u32 = 0x04;
const COUNTERS: [u32; 3] = [0x08, 0x0C, 0x10];
const VENDOR_USAGE: u32 = 0x1C;
const CMPA: u32 = 3 * PAGE;

/// Where the digest of a page is, of 8 words.
const DIGEST: u32 = 0x1E0;

/// The UUID of a chip whose test chooses none: "IETF RFC4122 compliant
/// non-sequential" (section 47.8), which is its version 4.
pub(crate) const UUID: [u8; 16] = *b"SIM000\x40\0\x80\0\0\0\0\0\0\x01";

/// A word that the boot ROM starts the chip by.
pub(crate) struct Setting {
    pub offset: u32,
    /// The bits of which one that is set changes the start.
    bits: u32,
    what: &'static str,
}

const fn setting(offset: u32, bits: u32, what: &'static str) -> Setting {
    Setting { offset, bits, what }
}

const SPEED: &str = "a boot speed of 96 MHz, by BOOT_CFG of the CMPA";
const SECURE_BOOT: &str = "secure boot, by SEC_BOOT_EN of the CMPA";
const PRINCE: &str = "a flash that PRINCE encrypts, by the CMPA";
const REMAP: &str = "a remapped flash, by the CMPA";
const SEALED: &str = "starting a chip whose CMPA a digest seals";
const FA_MODE: &str = "a chip in its Returned state, by ENABLE_FA_MODE of the CFPA";
const IN_PROGRESS: &str = "a start with CMPA_PROG_IN_PROGRESS of the CFPA set";

/// The words of figure 13 that matter to the start of a program. First the
/// versions of the scratch, ping and pong pages.
pub(crate) const SETTINGS: [Setting; 24] = [
    setting(SCRATCH + VERSION, 0, ""),
    setting(PING + VERSION, 0, ""),
    setting(PONG + VERSION, 0, ""),
    setting(PING + 0x28, !0, FA_MODE),
    setting(PONG + 0x28, !0, FA_MODE),
    setting(PING + 0x2C, !0, IN_PROGRESS),
    setting(PONG + 0x2C, !0, IN_PROGRESS),
    // `fsl_iap_ffr.h` has the shift of 7.
    setting(CMPA, 3 << 7, SPEED),
    setting(CMPA + 0x1C, 3 << 30, SECURE_BOOT),
    setting(CMPA + 0x1C, 3 << 8, "a type of image by TZM_IMAGE_TYPE of the CMPA"),
    setting(CMPA + 0x20, !0, PRINCE),
    setting(CMPA + 0x24, !0, PRINCE),
    setting(CMPA + 0x28, !0, PRINCE),
    setting(CMPA + 0x2C, !0, PRINCE),
    setting(CMPA + 0x38, !0, REMAP),
    setting(CMPA + 0x3C, !0, REMAP),
    setting(CMPA + DIGEST, !0, SEALED),
    setting(CMPA + DIGEST + 0x04, !0, SEALED),
    setting(CMPA + DIGEST + 0x08, !0, SEALED),
    setting(CMPA + DIGEST + 0x0C, !0, SEALED),
    setting(CMPA + DIGEST + 0x10, !0, SEALED),
    setting(CMPA + DIGEST + 0x14, !0, SEALED),
    setting(CMPA + DIGEST + 0x18, !0, SEALED),
    setting(CMPA + DIGEST + 0x1C, !0, SEALED),
];

/// What a region of `size` holds on a new chip.
pub(crate) fn shipped(size: u32) -> Vec<u8> {
    vec![0; size as usize]
}

/// Whether the chip starts as it does without any settings, by the words of
/// [`SETTINGS`], which are `None` in an erased page.
pub(crate) fn check(words: [Option<u32>; SETTINGS.len()]) -> Result<(), PeripheralFault> {
    let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
    for (word, setting) in words.iter().zip(&SETTINGS) {
        match word {
            None => return unmodelled("starting a chip with an erased page of the CFPA or CMPA"),
            Some(word) if word & setting.bits != 0 => return unmodelled(setting.what),
            Some(_) => {}
        }
    }
    Ok(())
}

/// An update of the CFPA from its scratch page.
pub(crate) struct Update {
    /// The page that is active so far, and the older one, which takes the
    /// contents of the scratch page.
    pub active: u32,
    pub target: u32,
}

/// The update that the versions of the pages ask for, which are in the words of
/// [`SETTINGS`].
pub(crate) fn update(words: [Option<u32>; SETTINGS.len()]) -> Option<Update> {
    let [Some(scratch), Some(ping), Some(pong), ..] = words else { return None };
    let (active, target) = if ping > pong { (PING, PONG) } else { (PONG, PING) };
    (scratch > ping.max(pong)).then_some(Update { active, target })
}

/// Check that the ROM takes the scratch page with these words after the active
/// page with those.
pub(crate) fn update_check(scratch: &[u32], active: &[u32]) -> Result<(), PeripheralFault> {
    let word = |offset: u32| offset as usize / 4;
    let unmodelled = |what| Err(PeripheralFault::Unmodelled { what });
    if scratch[word(DIGEST)..].iter().any(|&word| word != 0) {
        return unmodelled("an update of the CFPA with a page that has a digest");
    }
    if COUNTERS.iter().any(|&counter| scratch[word(counter)] < active[word(counter)]) {
        return unmodelled("an update of the CFPA that has one of its counters go down");
    }
    if scratch[word(VENDOR_USAGE)] != active[word(VENDOR_USAGE)] {
        return unmodelled("an update of VENDOR_USAGE of the CFPA (erratum ROM.8)");
    }
    Ok(())
}

/// The words, by their offsets, of the digests that seal the page at `page`.
pub(crate) fn seals(page: u32) -> impl Iterator<Item = u32> {
    let sealing = match page {
        SCRATCH => [None, None],
        PING | PONG => [Some(CMPA), Some(page)],
        _ => [Some(CMPA), None],
    };
    let digests = sealing.into_iter().flatten().map(|page| page + DIGEST);
    digests.flat_map(|digest| (digest..digest + 32).step_by(4))
}

/// Where the UUID is (section 47.8).
const UUID_AT: u32 = 0x9_FC70;

/// The words of the trims, from `fsl_power.c` of the SDK: those of the DC-DC
/// converter, the LDO of the always-on domain and the frequencies of two ring
/// oscillators.
const TRIMS: [u32; 9] = [
    0x9_FCD8, 0x9_FCDC, 0x9_FCE0, 0x9_FCE4, 0x9_FCE8, 0x9_FCEC, // DC-DC converter
    0x9_FCF4, // LDO of the always-on domain in deep-sleep mode
    0x9_FD30, 0x9_FD40, // ring oscillators
];

const FAULT: PeripheralFault =
    PeripheralFault::Unmodelled { what: "NXP's part of the protected flash region," };

/// NXP's pages.
pub(crate) struct Nmpa {
    pub uuid: [u8; 16],
}

impl MemoryMapped for Nmpa {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        security::check(addr, false, cx)?;
        let addr = addr & !SECURE;
        if size == Size::Word && TRIMS.contains(&addr) {
            return Ok(0);
        }
        let offset = addr.checked_sub(UUID_AT).ok_or(FAULT)? as usize;
        let bytes = self.uuid.get(offset..offset + size.bytes() as usize).ok_or(FAULT)?;
        Ok(bytes.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        security::check(addr, true, cx)?;
        Err(FAULT)
    }
}

impl Peripheral for Nmpa {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
