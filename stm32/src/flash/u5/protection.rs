//! Who may reach which page and which register: RM0456 rev 7 sections 7.5 and
//! 7.7.
//!
//! A page is secure if a watermark of the option bytes has it, or its bit in
//! FLASH_SECBB1R1 or FLASH_SECBB2R1. It takes Secure accesses alone, and one
//! that is not secure takes Non-secure ones alone. A page whose bit is set in
//! FLASH_PRIVBB1R1 or FLASH_PRIVBB2R1 takes privileged accesses alone, with
//! TrustZone off too.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{Allowed, Block, BusCx, MemoryRequest, Partition, Rights};

use super::options::Options;
use super::{PAGE, reg};

/// FLASH_PRIVCFGR, section 7.9.32.
pub const SPRIV: u32 = 1 << 0;
pub const NSPRIV: u32 = 1 << 1;

/// What becomes of an access.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Verdict {
    /// It is made.
    Open,
    /// It reads 0 or changes nothing.
    Denied,
    /// The same, and it is an illegal access, of which the GTZC hears.
    Illegal,
}

/// The registers of the protection, and what they come to with the option
/// bytes.
#[derive(Clone)]
pub struct Protection {
    /// TZEN.
    trustzone: bool,
    /// The pages of a bank.
    pages: u32,
    /// FLASH_SECBB1R1 and FLASH_SECBB2R1.
    secure: [u32; 2],
    /// FLASH_PRIVBB1R1 and FLASH_PRIVBB2R1.
    privileged: [u32; 2],
    /// HDP1_ACCDIS and HDP2_ACCDIS of FLASH_SECHDPCR.
    hidden: [bool; 2],
    /// FLASH_PRIVCFGR.
    config: u32,
    /// The partition that the flash's memory has.
    told: Option<Partition>,
}

impl Protection {
    /// The protection of a flash with banks of `pages`, as after a reset.
    pub fn new(trustzone: bool, pages: u32) -> Protection {
        let (secure, privileged, hidden) = ([0; 2], [0; 2], [false; 2]);
        Protection { trustzone, pages, secure, privileged, hidden, config: 0, told: None }
    }

    /// Whether the access is for the secure registers and the secure pages.
    pub fn is_secure(&self, rights: Rights) -> bool {
        self.trustzone && rights.secure
    }

    /// Whether HDPx_ACCDIS is set for each bank.
    pub fn hidden(&self) -> [bool; 2] {
        self.hidden
    }

    /// The registers go back to their reset values. The memory keeps its
    /// partition until the next [`Protection::publish`].
    pub fn reset(&mut self) {
        *self =
            Protection { told: self.told.take(), ..Protection::new(self.trustzone, self.pages) };
    }

    // ---- pages ----

    /// The pages of `bank`, 0 or 1, that are secure, a bit each.
    fn secure_pages(&self, options: &Options, bank: usize) -> u32 {
        options.secure_pages(bank) | self.secure[bank]
    }

    /// What becomes of an access with `rights` to `page` of `bank`: tables 68
    /// and 73.
    pub fn page(&self, options: &Options, bank: usize, page: u32, rights: Rights) -> Verdict {
        let has = |pages: u32| pages >> page & 1 != 0;
        if self.trustzone {
            if has(self.secure_pages(options, bank)) != rights.secure {
                return Verdict::Illegal;
            }
            if self.hidden[bank] && has(options.hide_pages(bank)) {
                return Verdict::Denied;
            }
        }
        match has(self.privileged[bank]) && !rights.privileged {
            true => Verdict::Denied,
            false => Verdict::Open,
        }
    }

    /// What becomes of the erase of all of `bank` with `rights`: tables 70 and
    /// 74. Each page has to permit it.
    pub fn bank(&self, options: &Options, bank: usize, rights: Rights) -> Verdict {
        let pages = (0..self.pages).map(|page| self.page(options, bank, page, rights));
        pages.max().unwrap_or(Verdict::Open)
    }

    /// What becomes of a write to the OTP area: table 71.
    pub fn otp_write(&self, rights: Rights) -> Verdict {
        if self.is_secure(rights) { Verdict::Illegal } else { Verdict::Open }
    }

    /// Have the memory, which starts at `flash`, take the accesses that its
    /// pages do.
    pub fn publish(&mut self, options: &Options, flash: u32, cx: &mut BusCx) {
        let pages = (0..2).flat_map(|bank| (0..self.pages).map(move |page| (bank, page)));
        let blocks = pages.map(|(bank, page)| {
            let open = |rights| self.page(options, bank, page, rights) == Verdict::Open;
            Block { data: Allowed::by(open), code: Allowed::by(open) }
        });
        let is_open = !self.trustzone && self.privileged == [0; 2];
        let partition = (!is_open).then(|| Partition { size: PAGE, blocks: blocks.collect() });
        if self.told != partition {
            self.told.clone_from(&partition);
            cx.memory(MemoryRequest::Partition { addr: flash, partition });
        }
    }

    // ---- registers ----

    /// What becomes of an access with `rights` to the register at `offset`:
    /// table 72. The registers of the blocks and FLASH_PRIVCFGR have rules of
    /// their own.
    pub fn register(&self, offset: u32, rights: Rights) -> Verdict {
        let (is_privileged, is_secure) = match offset {
            reg::SECBB1R1 | reg::SECBB2R1 | reg::PRIVBB1R1 | reg::PRIVBB2R1 | reg::PRIVCFGR => {
                return Verdict::Open;
            }
            reg::SECKEYR | reg::SECSR | reg::SECCR | reg::SECHDPCR => (SPRIV, true),
            _ if super::option_index(offset).is_some_and(Options::is_secure) => (SPRIV, true),
            _ => (NSPRIV, false),
        };
        if is_secure && self.trustzone && !rights.secure {
            Verdict::Illegal
        } else if is_secure && !self.trustzone
            || self.config & is_privileged != 0 && !rights.privileged
        {
            // Section 7.5.1: with TrustZone off, "all secure registers are
            // RAZ/WI".
            Verdict::Denied
        } else {
            Verdict::Open
        }
    }

    /// Read the register at `offset`, if it is one of these. Tables 75 to 77:
    /// everybody may read those of the blocks.
    pub fn read(&self, offset: u32) -> Option<u32> {
        Some(match offset {
            reg::SECBB1R1 => self.secure[0],
            reg::SECBB2R1 => self.secure[1],
            reg::PRIVBB1R1 => self.privileged[0],
            reg::PRIVBB2R1 => self.privileged[1],
            reg::SECHDPCR => u32::from(self.hidden[0]) | u32::from(self.hidden[1]) << 1,
            reg::PRIVCFGR => self.config,
            _ => return None,
        })
    }

    /// Write `value` to the register at `offset`, which is one of these, with
    /// `rights`.
    pub fn write(
        &mut self,
        offset: u32,
        value: u32,
        rights: Rights,
        options: &Options,
    ) -> Result<(), PeripheralFault> {
        match offset {
            reg::SECBB1R1 => self.secure_write(0, value, rights),
            reg::SECBB2R1 => self.secure_write(1, value, rights),
            reg::PRIVBB1R1 => self.privileged_write(0, value, rights, options),
            reg::PRIVBB2R1 => self.privileged_write(1, value, rights, options),
            reg::SECHDPCR if value & !0b11 != 0 => {
                Err(PeripheralFault::Unmodelled { what: "a reserved bit of FLASH_SECHDPCR" })
            }
            // Section 7.9.31: "When set, this bit is only cleared by a system
            // reset."
            reg::SECHDPCR => {
                self.hidden[0] |= value & 1 != 0;
                self.hidden[1] |= value & 2 != 0;
                Ok(())
            }
            _ if value & !(SPRIV | NSPRIV) != 0 => {
                Err(PeripheralFault::Unmodelled { what: "a reserved bit of FLASH_PRIVCFGR" })
            }
            // Section 7.9.32: a privileged access writes NSPRIV, and SPRIV if
            // it is Secure.
            _ => {
                let secure = if self.is_secure(rights) { SPRIV } else { 0 };
                let writable = if rights.privileged { NSPRIV | secure } else { 0 };
                self.config = self.config & !writable | value & writable;
                Ok(())
            }
        }
    }

    fn pages_check(&self, value: u32) -> Result<(), PeripheralFault> {
        if self.pages < 32 && value >> self.pages != 0 {
            let what = "a page that the bank does not have in FLASH_SECBBxR1 or FLASH_PRIVBBxR1";
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }

    /// Write FLASH_SECBBxR1: table 75. Unprivileged code writes the bits of the
    /// pages that are not privileged.
    fn secure_write(
        &mut self,
        bank: usize,
        value: u32,
        rights: Rights,
    ) -> Result<(), PeripheralFault> {
        if !self.is_secure(rights) {
            return Ok(());
        }
        self.pages_check(value)?;
        let kept = if rights.privileged { 0 } else { self.privileged[bank] };
        self.secure[bank] = self.secure[bank] & kept | value & !kept;
        Ok(())
    }

    /// Write FLASH_PRIVBBxR1: tables 76 and 77. Non-secure code writes the bits
    /// of the pages that are not secure.
    fn privileged_write(
        &mut self,
        bank: usize,
        value: u32,
        rights: Rights,
        options: &Options,
    ) -> Result<(), PeripheralFault> {
        if !rights.privileged {
            return Ok(());
        }
        self.pages_check(value)?;
        let guarded = self.trustzone && !rights.secure;
        let kept = if guarded { self.secure_pages(options, bank) } else { 0 };
        self.privileged[bank] = self.privileged[bank] & kept | value & !kept;
        Ok(())
    }
}
