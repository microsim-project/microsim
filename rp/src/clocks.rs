//! The clocks block: RP2040 datasheet section 2.15.
//!
//! Only the wake enable registers, WAKE_EN0 and WAKE_EN1, are modelled,
//! and only with every clock enabled, as after reset. Disabling a clock
//! is a fault: nothing here can stop a peripheral's clock yet.

use microsim_core::Fault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Size};

use crate::bus::{Modelled, Names};

const WAKE_EN0: u32 = 0x0A0;
const WAKE_EN1: u32 = 0x0A4;

/// The clock enables of WAKE_EN0 (table 248): every bit.
const WAKE_EN0_CLOCKS: u32 = 0xFFFF_FFFF;
/// The clock enables of WAKE_EN1 (table 249): bits 14 to 0. The others
/// are reserved.
const WAKE_EN1_CLOCKS: u32 = 0x0000_7FFF;

/// The registers the model implements. The others are faults. Both reset
/// with every clock enabled (section 2.15.3.5).
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "WAKE_EN0", offset: WAKE_EN0, reset: Some(WAKE_EN0_CLOCKS) },
    Modelled { name: "WAKE_EN1", offset: WAKE_EN1, reset: Some(WAKE_EN1_CLOCKS) },
];

pub(crate) struct Clocks {
    base: u32,
    names: Names,
}

impl Clocks {
    pub(crate) fn new(base: u32, names: Names) -> Self {
        Clocks { base, names }
    }
}

impl MemoryMapped for Clocks {
    fn read(&mut self, address: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        // Every clock is enabled, as a write of anything else is refused.
        // The datasheet does not say what the reserved bits of WAKE_EN1
        // read. They read 0 here, as in the reset value that Raspberry
        // Pi's SVD gives.
        match address - self.base {
            WAKE_EN0 => Ok(WAKE_EN0_CLOCKS),
            WAKE_EN1 => Ok(WAKE_EN1_CLOCKS),
            _ => Err(self.names.no_model(address)),
        }
    }

    fn write(&mut self, address: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), Fault> {
        let clocks = match address - self.base {
            WAKE_EN0 => WAKE_EN0_CLOCKS,
            WAKE_EN1 => WAKE_EN1_CLOCKS,
            _ => return Err(self.names.no_model(address)),
        };
        if value & clocks != clocks {
            return Err(self
                .names
                .unmodelled("a clock disabled in wake mode (WAKE_EN0, WAKE_EN1)"));
        }
        Ok(())
    }
}

impl Peripheral for Clocks {
    fn poll(&mut self, _: &mut BusCx) {}
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::Fault;
    use microsim_core::peripheral::Size;

    use crate::rp2040;

    const WAKE_EN0: u32 = 0x4000_80A0;
    const WAKE_EN1: u32 = 0x4000_80A4;

    fn chip() -> Standalone {
        rp2040::standalone(&crate::tests::rom()).unwrap()
    }

    /// RP2040-datasheet build 4c5ccacb2c2f tables 248 and 249: every bit of
    /// WAKE_EN0, at offset 0x0a0, and bits 14 to 0 of WAKE_EN1, at 0x0a4,
    /// reset to 1. Section 2.15.3.5: "by default all clocks are enabled".
    #[test]
    fn every_clock_is_enabled_in_wake_mode_after_reset() {
        let mut chip = chip();
        assert_eq!(chip.read(WAKE_EN0, Size::Word), Ok(0xFFFF_FFFF));
        assert_eq!(chip.read(WAKE_EN1, Size::Word), Ok(0x0000_7FFF));
    }

    /// The boot ROM writes all ones to both registers. Table 249 has bits
    /// 31 to 15 of WAKE_EN1 as reserved.
    #[test]
    fn enabling_every_clock_again_changes_nothing() {
        let mut chip = chip();
        for register in [WAKE_EN0, WAKE_EN1] {
            assert_eq!(chip.write(register, Size::Word, 0xFFFF_FFFF), Ok(()));
        }
        assert_eq!(chip.read(WAKE_EN0, Size::Word), Ok(0xFFFF_FFFF));
        assert_eq!(chip.read(WAKE_EN1, Size::Word), Ok(0x0000_7FFF));
    }

    /// Section 2.15.3.5: the registers "enable the clocks when the system
    /// is awake". Stopping a peripheral's clock has no model.
    #[test]
    fn disabling_a_clock_is_not_modelled() {
        let unmodelled = Err(Fault::UnmodelledIn {
            peripheral: "CLOCKS".into(),
            what: "a clock disabled in wake mode (WAKE_EN0, WAKE_EN1)",
        });
        // CLK_SYS_SIO, and CLK_SYS_XOSC.
        assert_eq!(chip().write(WAKE_EN0, Size::Word, !(1 << 23)), unmodelled);
        assert_eq!(chip().write(WAKE_EN1, Size::Word, 0x3FFF), unmodelled);
    }
}
