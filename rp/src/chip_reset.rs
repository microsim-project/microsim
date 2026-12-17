//! The voltage regulator and the chip-level reset subsystem, which share a
//! block of registers: RP2040 datasheet sections 2.10 and 2.12.
//!
//! CHIP_RESET says what reset the chip last: the supply, as the chip
//! starts from power-on, or the RUN pin.
//!
//! The regulator is as after reset and in regulation: enabled, and set to
//! 1.10 V. A chip that runs has its core supply, and the model takes it
//! that the regulator gives it. Another voltage, the high impedance mode
//! and disabling the regulator are faults. The brown-out detector has no
//! model.

use microsim_core::peripheral::{BusCx, Reset};

use crate::bus::{Block, Modelled, Refused};

const VREG: u32 = 0x000;
const CHIP_RESET: u32 = 0x008;

/// ROK: "regulation status", "1=in regulation" (table 190).
const ROK: u32 = 1 << 12;

/// The writable bits of VREG: VSEL, HIZ and EN (table 190).
const VREG_WRITABLE: u32 = 0xF3;

/// VREG after reset: a VSEL of 1011, "1.10V (default)", and EN (table
/// 190).
const VREG_RESET: u32 = 0xB1;

/// HAD_POR: "Last reset was from the power-on reset or brown-out detection
/// blocks" (table 192).
const HAD_POR: u32 = 1 << 8;

/// HAD_RUN: "Last reset was from the RUN pin" (table 192).
const HAD_RUN: u32 = 1 << 16;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "VREG", offset: VREG, reset: Some(VREG_RESET) },
    Modelled { name: "CHIP_RESET", offset: CHIP_RESET, reset: Some(HAD_POR) },
];

pub(crate) struct ChipReset {
    /// What reset the chip last.
    last: Reset,
}

impl Default for ChipReset {
    /// As after power-on.
    fn default() -> Self {
        ChipReset { last: Reset::PowerOn }
    }
}

impl Block for ChipReset {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            // "At power on, ROK remains low until the regulator has
            // started up" (section 2.10.4), which is before the core
            // runs.
            VREG => Ok(ROK | VREG_RESET),
            CHIP_RESET => match self.last {
                Reset::PowerOn => Ok(HAD_POR),
                Reset::External => Ok(HAD_RUN),
                Reset::Software => Err(Refused::Unmodelled("CHIP_RESET after a software reset")),
                Reset::Watchdog => Err(Refused::Unmodelled("CHIP_RESET after a watchdog reset")),
                Reset::WindowWatchdog => {
                    Err(Refused::Unmodelled("CHIP_RESET after a window watchdog reset"))
                }
            },
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        match offset {
            VREG if value & VREG_WRITABLE == VREG_RESET => Ok(()),
            VREG => Err(Refused::Unmodelled(
                "a setting of the voltage regulator other than the one after reset",
            )),
            // The one bit a write can change is PSM_RESTART_FLAG, which a
            // 1 clears. Only the debugger sets it, so it is clear already.
            CHIP_RESET => Ok(()),
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the block.
    fn reset(&mut self) {}

    fn chip_reset(&mut self, cause: Reset, _: &mut BusCx) {
        self.last = cause;
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::{Reset, Size};

    use microsim_core::{ComponentFault, PeripheralFault};

    use crate::tests::in_u1;

    const VREG: u32 = 0x4006_4000;
    const CHIP_RESET: u32 = 0x4006_4008;

    /// The voltage regulator is enabled and in regulation at 1.10 V.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 190: EN, bit 0 of VREG at
    /// offset 0x000, resets to 1, HIZ, bit 1, to 0 and VSEL, bits 7 to 4, to
    /// 1011, which is 1.10 V. ROK is bit 12. Section 2.10.4: "At power on, ROK
    /// remains low until the regulator has started up and the output
    /// voltage reaches the ROK assertion threshold". The regulator supplies the
    /// core that reads the register.
    #[test]
    fn the_regulator_is_enabled_and_in_regulation_at_1_10_volts() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(VREG, Size::Word), Ok(0x10B1));
    }

    /// Writing the regulator's setting after reset back to VREG changes
    /// nothing.
    ///
    /// Table 190: ROK is read-only.
    #[test]
    fn writing_the_regulators_setting_after_reset_changes_nothing() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.write(VREG, Size::Word, 0x10B1), Ok(()));
        assert_eq!(chip.read(VREG, Size::Word), Ok(0x10B1));
    }

    /// Another voltage, the high impedance mode and disabling the regulator are
    /// faults.
    ///
    /// Section 2.10.4: "adjusting the output voltage to a higher voltage will
    /// cause ROK to go low until the assertion threshold for the higher voltage
    /// is reached", and it goes low in the high impedance mode. Section
    /// 2.10.2.3: disabling a regulator that supplies the core resets
    /// or stops the chip. None of it has a model. Table 190: 1100 is 1.15 V.
    #[test]
    fn another_setting_of_the_regulator_is_not_modelled() {
        let unmodelled = Err(in_u1(ComponentFault::Peripheral {
            peripheral: "VREG_AND_CHIP_RESET".into(),
            fault: PeripheralFault::Unmodelled {
                what: "a setting of the voltage regulator other than the one after reset",
            },
        }));
        for value in [0xC1, 0xB3, 0xB0] {
            assert_eq!(crate::tests::chip().write(VREG, Size::Word, value), unmodelled);
        }
    }

    /// After power-on, CHIP_RESET says that the last reset was a power-on
    /// reset.
    ///
    /// Section 2.12.7: "A one in the HAD_POR field indicates a power supply
    /// related reset", and "There should never be more than one field set to
    /// one". Table 192: HAD_POR is bit 8, and PSM_RESTART_FLAG, bit 24, "is set
    /// by psm_restart from the debugger".
    #[test]
    fn the_last_reset_was_a_power_on_reset() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }

    /// After a reset by the RUN pin, CHIP_RESET says that the last reset was
    /// from the RUN pin.
    ///
    /// Section 2.12.7: "a one in the HAD_RUN field indicates the chip was last
    /// reset by the RUN pin". Table 192: HAD_RUN is bit 16.
    #[test]
    fn after_a_reset_by_the_run_pin_the_last_reset_was_from_the_run_pin() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.reset(Reset::External), Ok(()));
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 16));
        assert_eq!(chip.reset(Reset::PowerOn), Ok(()));
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }

    /// A write to CHIP_RESET changes nothing while PSM_RESTART_FLAG is clear.
    ///
    /// Table 192: PSM_RESTART_FLAG is write-to-clear, and the other fields are
    /// read-only.
    #[test]
    fn a_write_changes_nothing_while_the_restart_flag_is_clear() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.write(CHIP_RESET, Size::Word, 0xFFFF_FFFF), Ok(()));
        assert_eq!(chip.read(CHIP_RESET, Size::Word), Ok(1 << 8));
    }
}
