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
//! Not modelled, and a fault: an access without its clock or while BDRST is
//! set, a write with DBP clear, its ECC (the option BKPRAM_ECC) and its erase
//! by RAMCFG. The tampers that would erase or block it are faults too: see
//! [`crate::tamp::u5`].
// TODO: measure on hardware: what a write without DBP does, how long the erase
// by BDRST takes, and what the memory holds after Standby without retention.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Peripheral, Reset, Size};

use crate::{Context, Description, Shared};

/// The name of its region, and of its peripheral in faults.
const NAME: &str = "BKPSRAM";

/// Add the backup SRAM, if `chip` has it. RCC closes the memory while it has no
/// clock or is held in reset, so that its reads come here only then.
pub(crate) fn add(chip: &Description, cx: &mut Context) {
    let Some((base, size)) = chip.backup_sram else { return };
    cx.builder.memory(NAME, base, size, true, 0);
    let id = cx.builder.unmapped(NAME, BackupSram);
    cx.builder.programs(id, NAME);
}

/// Have the backup SRAM at `base` hold zeros, `size` bytes.
pub(crate) fn erase((base, size): (u32, u32), cx: &mut BusCx) {
    cx.memory(MemoryRequest::Program { addr: base, data: vec![0; size as usize] });
}

/// What lets the writes to the backup SRAM through.
struct BackupSram;

/// Refuse an access that the backup SRAM does not take.
fn check(cx: &BusCx) -> Result<(), PeripheralFault> {
    let shared = cx.shared::<Shared>();
    let what = if !shared.backup_sram_clocked {
        "the backup SRAM with its clock disabled in RCC_AHB1ENR (BKPSRAMEN)"
    } else if shared.rtc.held {
        "an access to the backup SRAM while RCC_BDCR's BDRST holds its domain in reset"
    } else {
        return Ok(());
    };
    Err(PeripheralFault::Unmodelled { what })
}

impl MemoryMapped for BackupSram {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        check(cx)?;
        unreachable!("the memory answers while it is open")
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        check(cx)?;
        if !cx.shared::<Shared>().dbp {
            return Err(PeripheralFault::Unmodelled {
                what: "a write to the backup SRAM while PWR_DBPR's DBP is clear",
            });
        }
        let data = value.to_le_bytes()[..size.bytes() as usize].to_vec();
        cx.memory(MemoryRequest::Program { addr, data });
        Ok(())
    }
}

/// Nothing here changes over time.
impl Peripheral for BackupSram {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// RCC and PWR erase the memory.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

#[cfg(test)]
mod tests;
