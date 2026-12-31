//! The control register of the RP2350's XIP cache: RP2350 datasheet section
//! 4.4.5. The cache itself is in [`super::window`].
//!
//! The status register, the performance counters and the stream have no model,
//! and neither have writes to the external memory, SPLIT_WAYS and settings that
//! are for Non-secure accesses alone.

use microsim_core::peripheral::BusCx;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const CTRL: u32 = 0x00;

/// EN_SECURE: "When 1, enable the cache for Secure accesses."
pub(crate) const EN_SECURE: u32 = 1 << 0;
const EN_NONSECURE: u32 = 1 << 1;
/// POWER_DOWN: "When 1, the cache memories are powered down. They retain state,
/// but can not be accessed."
pub(crate) const POWER_DOWN: u32 = 1 << 3;
/// NO_UNCACHED_SEC: "When 1, Secure accesses to the uncached window" "will
/// generate a bus error".
pub(crate) const NO_UNCACHED_SEC: u32 = 1 << 4;
const NO_UNCACHED_NONSEC: u32 = 1 << 5;
/// NO_UNTRANSLATED_SEC: the same for the uncached, untranslated window.
pub(crate) const NO_UNTRANSLATED_SEC: u32 = 1 << 6;
const NO_UNTRANSLATED_NONSEC: u32 = 1 << 7;
const MAINT_NONSEC: u32 = 1 << 8;
const SPLIT_WAYS: u32 = 1 << 9;
const WRITABLE: u32 = 3 << 10;

/// CTRL after reset (table 450).
pub(crate) const RESET: u32 = EN_SECURE | EN_NONSECURE | NO_UNTRANSLATED_NONSEC;

/// The register the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] =
    &[Modelled { name: "CTRL", offset: CTRL, reset: Some(RESET) }];

/// CTRL, which the chip's peripherals share as `xip_ctrl`.
pub(crate) struct XipCtrl;

impl Block for XipCtrl {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        if offset == CTRL { Ok(cx.shared::<Shared>().xip_ctrl) } else { Err(Refused::NoModel) }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if offset != CTRL {
            return Err(Refused::NoModel);
        }
        if value & WRITABLE != 0 {
            return Err(Refused::Unmodelled("writes to the external memory (WRITABLE_M0 and M1)"));
        }
        if value & SPLIT_WAYS != 0 {
            return Err(Refused::Unmodelled("a way of the cache for each security (SPLIT_WAYS)"));
        }
        let differs = |secure, nonsecure| (value & secure != 0) != (value & nonsecure != 0);
        if differs(EN_SECURE, EN_NONSECURE)
            || differs(NO_UNCACHED_SEC, NO_UNCACHED_NONSEC)
            || value & (NO_UNTRANSLATED_NONSEC | MAINT_NONSEC) != NO_UNTRANSLATED_NONSEC
        {
            let what = "a setting of XIP_CTRL for Non-secure accesses alone";
            return Err(Refused::Unmodelled(what));
        }
        // "Writing 1 to this bit forces CTRL_EN_SECURE and CTRL_EN_NONSECURE to
        // 0, i.e. the cache cannot be enabled when powered down."
        let off = if value & POWER_DOWN != 0 { EN_SECURE | EN_NONSECURE } else { 0 };
        let held = RESET | POWER_DOWN | NO_UNCACHED_SEC | NO_UNCACHED_NONSEC | NO_UNTRANSLATED_SEC;
        cx.shared_mut::<Shared>().xip_ctrl = value & held & !off;
        Ok(())
    }

    /// RESETS has no reset for it, and the chip's puts back what its
    /// peripherals share.
    fn reset(&mut self) {}
}
