//! The pad controls of the user bank, GPIO0 to GPIO29: RP2040 datasheet
//! section 2.19.6.3.
//!
//! The registers hold what is written to them. Nothing acts on it yet:
//! the pins of the user bank have no model, and the registers that would
//! use them, in IO_BANK0 and the SIO, are faults.
//!
//! VOLTAGE_SELECT and the pads of the debug port, SWCLK and SWD, have no
//! model.

use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};

/// GPIO0's register. The others follow, four bytes apart (table 344).
const GPIO0: u32 = 0x004;
const PADS: usize = 30;

/// A pad's control after reset (table 346): input enabled, 4 mA drive,
/// pulled down, with the Schmitt trigger.
const RESET: u8 = 0x56;

const NAMES: [&str; PADS] = [
    "GPIO0", "GPIO1", "GPIO2", "GPIO3", "GPIO4", "GPIO5", "GPIO6", "GPIO7", "GPIO8", "GPIO9",
    "GPIO10", "GPIO11", "GPIO12", "GPIO13", "GPIO14", "GPIO15", "GPIO16", "GPIO17", "GPIO18",
    "GPIO19", "GPIO20", "GPIO21", "GPIO22", "GPIO23", "GPIO24", "GPIO25", "GPIO26", "GPIO27",
    "GPIO28", "GPIO29",
];

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &{
    let mut registers = [Modelled { name: "", offset: 0, reset: None }; PADS];
    let mut pad = 0;
    while pad < PADS {
        let offset = GPIO0 + 4 * pad as u32;
        registers[pad] = Modelled { name: NAMES[pad], offset, reset: Some(RESET as u32) };
        pad += 1;
    }
    registers
};

pub(crate) struct PadsBank0 {
    /// Bits 7 to 0 of each pad's register. The others are reserved.
    pads: [u8; PADS],
}

impl Default for PadsBank0 {
    fn default() -> Self {
        PadsBank0 { pads: [RESET; PADS] }
    }
}

impl PadsBank0 {
    fn pad(&mut self, offset: u32) -> Result<&mut u8, Refused> {
        let pad = offset.checked_sub(GPIO0).ok_or(Refused::NoModel)? / 4;
        self.pads.get_mut(pad as usize).ok_or(Refused::NoModel)
    }
}

impl Block for PadsBank0 {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        Ok(u32::from(*self.pad(offset)?))
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        *self.pad(offset)? = value as u8;
        Ok(())
    }

    fn reset(&mut self) {
        self.pads = [RESET; PADS];
    }
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::Fault;
    use microsim_core::peripheral::Size;

    const PADS_BANK0: u32 = 0x4001_C000;
    const GPIO0: u32 = PADS_BANK0 + 0x04;
    const GPIO26: u32 = PADS_BANK0 + 0x6C;
    const GPIO29: u32 = PADS_BANK0 + 0x78;

    /// A chip with the pads out of reset.
    fn chip() -> Standalone {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "PADS_BANK0");
        chip
    }

    /// Each pad of the user bank resets to an input with 4 mA drive, a pull-down and the Schmitt
    /// trigger.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 346: the registers of GPIO0 to GPIO29, at offsets
    /// 0x004 to 0x078, reset with IE, bit 6, DRIVE, bits 5 and 4, at 1, PDE, bit 2, and SCHMITT,
    /// bit 1.
    #[test]
    fn a_pad_resets_to_an_input_with_a_pull_down() {
        let mut chip = chip();
        for pad in 0..30 {
            assert_eq!(chip.read(GPIO0 + 4 * pad, Size::Word), Ok(0x56), "GPIO{pad}");
        }
    }

    /// A pad's control register holds what is written to bits 7 to 0, also through the clear alias.
    ///
    /// Table 346: bits 7 to 0 can be read and written, and bits 31 to 8 are reserved. Section
    /// 2.1.2: "Addr + 0x3000 : atomic bitmask clear on write". The boot ROM clears IE of the pads
    /// that the ADC shares through that alias.
    #[test]
    fn a_pads_control_holds_what_is_written() {
        let mut chip = chip();
        chip.write(GPIO26 + 0x3000, Size::Word, 1 << 6).unwrap();
        assert_eq!(chip.read(GPIO26, Size::Word), Ok(0x16));
        chip.write(GPIO29, Size::Word, 0xFFFF_FFA9).unwrap();
        assert_eq!(chip.read(GPIO29, Size::Word), Ok(0xA9));
        assert_eq!(chip.read(GPIO0, Size::Word), Ok(0x56));
    }

    /// Putting the pads into reset and releasing them returns their registers to the reset values.
    ///
    /// Section 2.14.1: the reset controller resets the "IO and Pad registers". Table 203:
    /// PADS_BANK0 is bit 8 of RESET.
    #[test]
    fn the_pads_come_back_from_reset_with_their_reset_values() {
        let mut chip = chip();
        chip.write(GPIO26, Size::Word, 0).unwrap();
        chip.write(0x4000_C000 + 0x2000, Size::Word, 1 << 8).unwrap();
        crate::tests::release(&mut chip, "PADS_BANK0");
        assert_eq!(chip.read(GPIO26, Size::Word), Ok(0x56));
    }

    /// VOLTAGE_SELECT and the pads of SWCLK and SWD fault, naming the register.
    ///
    /// Table 344 has VOLTAGE_SELECT before the pads, at 0x000, and SWCLK and SWD after them, at
    /// 0x07c and 0x080.
    #[test]
    fn the_registers_around_the_pads_have_no_model() {
        let mut chip = chip();
        for (offset, name) in [(0x00, "VOLTAGE_SELECT"), (0x7C, "SWCLK"), (0x80, "SWD")] {
            assert_eq!(
                chip.read(PADS_BANK0 + offset, Size::Word),
                Err(Fault::NoModel {
                    peripheral: "PADS_BANK0".into(),
                    register: Some(name.into()),
                    offset
                })
            );
        }
    }
}
