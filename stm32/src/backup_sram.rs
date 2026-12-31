//! The backup SRAM of the STM32U5, 2 Kbytes at 0x4003_6400: RM0456 rev 7
//! sections 6.3.1, 10.4.7 and 10.10.9.
//!
//! It runs on the clock that RCC_AHB1ENR's BKPSRAMEN gates, which is on after a
//! reset. Writes need PWR_DBPR's DBP, as for the rest of the backup domain.
//!
//! It holds what is written over a system reset and in Stop mode. In Standby
//! mode, PWR_BDCR1's BREN or PWR_CR1's RRSB1 or RRSB2 keeps it: see
//! [`crate::pwr::u5::standby`]. A backup domain reset by RCC_BDCR's BDRST
//! erases it, as a power-on reset does, after which it holds zeros.
//!
//! Its ECC, with RAMCFG_M5CR's ECCE, is in [`crate::ramcfg::ecc`]. A tamper and
//! RAMCFG erase it, and a tamper blocks it: see [`crate::ramcfg::access`].
//!
//! Not modelled, and a fault: an access without its clock or while BDRST is
//! set, and a write with DBP clear.
// TODO: measure on hardware: what a write without DBP does, how long the erase
// by BDRST takes, and what the memory holds after Standby without retention.

use crate::ramcfg::access::BACKUP;
use crate::ramcfg::ecc::Sram;
use crate::{Context, Description, Shared};

/// The name of its region, and of its peripheral in faults.
pub(crate) const NAME: &str = "BKPSRAM";

/// Add the backup SRAM, if `chip` has it.
pub(crate) fn add(chip: &Description, cx: &mut Context) {
    let Some((base, size)) = chip.backup_sram else { return };
    cx.builder.memory(NAME, base, size, true, 0);
    cx.secure_alias(NAME, base);
    Sram::add(NAME, BACKUP, &[(NAME, base, size)], 0, check, cx);
}

/// Why an access, which is a write or not, does not reach the memory, if so.
fn check(shared: &Shared, writes: bool) -> Option<&'static str> {
    if !shared.u5.backup_sram_clocked {
        Some("the backup SRAM with its clock disabled in RCC_AHB1ENR (BKPSRAMEN)")
    } else if shared.rtc.held {
        Some("an access to the backup SRAM while RCC_BDCR's BDRST holds its domain in reset")
    } else if writes && !shared.dbp {
        Some("a write to the backup SRAM while PWR_DBPR's DBP is clear")
    } else {
        None
    }
}

#[cfg(test)]
mod tests;
