//! The chip-level reset subsystem's register, CHIP_RESET, which shares a
//! block with the voltage regulator: RP2040 datasheet sections 2.10.6 and
//! 2.12.
//!
//! The chip starts as from power-on, so CHIP_RESET says that the last
//! reset was a power-on reset. Nothing here can reset the chip another
//! way. The voltage regulator and the brown-out detector have no model.

use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};

const CHIP_RESET: u32 = 0x008;

/// HAD_POR: "Last reset was from the power-on reset or brown-out detection
/// blocks" (table 192).
const HAD_POR: u32 = 1 << 8;

/// The register the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] =
    &[Modelled { name: "CHIP_RESET", offset: CHIP_RESET, reset: Some(HAD_POR) }];

#[derive(Default)]
pub(crate) struct ChipReset;

impl Block for ChipReset {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            CHIP_RESET => Ok(HAD_POR),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        let _ = value;
        match offset {
            // The one bit a write can change is PSM_RESTART_FLAG, which a
            // 1 clears. Only the debugger sets it, so it is clear already.
            CHIP_RESET => Ok(()),
            _ => Err(Refused::NoModel),
        }
    }

    fn reset(&mut self) {}
}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::Size;

    use crate::rp2040;

    const CHIP_RESET: u32 = 0x4006_4008;

    /// RP2040-datasheet build 4c5ccacb2c2f section 2.12.7: "A one in the
    /// HAD_POR field indicates a power supply related reset", and "There
    /// should never be more than one field set to one". Table 192: HAD_POR
    /// is bit 8, and PSM_RESTART_FLAG, bit 24, "is set by psm_restart from
    /// the debugger".
    #[test]
    fn the_last_reset_was_a_power_on_reset() {
        let mut chip = rp2040::standalone(&crate::tests::rom()).unwrap();
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }

    /// Table 192: PSM_RESTART_FLAG is write-to-clear, and the other fields
    /// are read-only.
    #[test]
    fn a_write_changes_nothing_while_the_restart_flag_is_clear() {
        let mut chip = rp2040::standalone(&crate::tests::rom()).unwrap();
        assert_eq!(chip.write(CHIP_RESET, Size::Word, 0xFFFF_FFFF), Ok(()));
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }
}
