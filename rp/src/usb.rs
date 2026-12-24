//! The USB controller: RP2040 datasheet section 4.1.
//!
//! Of its registers only SIE_CTRL is modelled, and of that only
//! TRANSCEIVER_PD, which powers the transceiver down. The pins are not driven
//! either way.
//!
//! The Pico SDK sets TRANSCEIVER_PD as firmware starts, while the reset
//! controller still holds the USB controller in reset, once it has read that
//! SIE_CTRL has its reset value (`runtime_init_usb_power_down` of its version
//! 2.3.1). So the register can be read in reset, and written. Whether the write
//! lasts until the reset is released is not known: after one, the register
//! faults until all of it is written.
// TODO: check on hardware whether TRANSCEIVER_PD written in reset is set after
// it.

use microsim_core::peripheral::{BusCx, Reset};

use crate::bus::{Block, Modelled, Refused};

const SIE_CTRL: u32 = 0x4C;

/// "Power down bus transceiver" (table 424).
const TRANSCEIVER_PD: u32 = 1 << 18;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] =
    &[Modelled { name: "SIE_CTRL", offset: SIE_CTRL, reset: Some(0) }];

#[derive(Default)]
pub(crate) struct Usb {
    sie_ctrl: u32,
    /// SIE_CTRL was written while the controller was in reset, and not
    /// since.
    written_in_reset: bool,
}

impl Block for Usb {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            SIE_CTRL if self.written_in_reset => {
                Err(Refused::Unmodelled("what SIE_CTRL holds after a write in reset"))
            }
            SIE_CTRL => Ok(self.sie_ctrl),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        match offset {
            SIE_CTRL if value & !TRANSCEIVER_PD != 0 => {
                Err(Refused::Unmodelled("a bit of SIE_CTRL other than TRANSCEIVER_PD"))
            }
            SIE_CTRL => {
                *self = Usb { sie_ctrl: value, written_in_reset: false };
                Ok(())
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn reset(&mut self) {
        self.sie_ctrl = 0;
    }

    fn chip_reset(&mut self, _: Reset, _: &mut BusCx) {
        *self = Usb::default();
    }

    fn reads_in_reset(&self) -> bool {
        true
    }

    fn write_in_reset(&mut self, offset: u32, value: u32) -> bool {
        let known = (offset, value) == (SIE_CTRL, TRANSCEIVER_PD);
        self.written_in_reset |= known;
        known
    }
}

/// Against the RP2040 datasheet, build 4c5ccacb2c2f.
#[cfg(test)]
mod tests {
    use microsim_core::peripheral::Size;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use super::*;
    use crate::tests::{chip, in_u1, release};

    const CTRL: u32 = 0x5011_0000 + SIE_CTRL;
    const SET: u32 = 0x2000;

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "USBCTRL_REGS".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// Table 424: TRANSCEIVER_PD, bit 18, is RW and resets to 0.
    #[test]
    fn the_transceiver_can_be_powered_down() {
        let mut chip = chip();
        release(&mut chip, "USBCTRL_REGS");
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0));
        chip.write(CTRL + SET, Size::Word, 1 << 18).unwrap();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(1 << 18));
        chip.write(CTRL, Size::Word, 0).unwrap();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0));
    }

    /// Table 424 has the other bits, such as PULLUP_EN, bit 16.
    #[test]
    fn the_other_bits_of_sie_ctrl_are_not_modelled() {
        let mut chip = chip();
        release(&mut chip, "USBCTRL_REGS");
        assert_eq!(
            chip.write(CTRL, Size::Word, 1 << 16),
            Err(unmodelled("a bit of SIE_CTRL other than TRANSCEIVER_PD"))
        );
    }

    /// The Pico SDK 2.3.1 does this as firmware starts: see the module.
    #[test]
    fn the_transceiver_can_be_powered_down_in_reset() {
        let mut chip = chip();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0));
        chip.write(CTRL + SET, Size::Word, 1 << 18).unwrap();
        release(&mut chip, "USBCTRL_REGS");
        let what = "what SIE_CTRL holds after a write in reset";
        assert_eq!(chip.read(CTRL, Size::Word), Err(unmodelled(what)));

        let mut chip = self::chip();
        chip.write(CTRL + SET, Size::Word, 1 << 18).unwrap();
        release(&mut chip, "USBCTRL_REGS");
        chip.write(CTRL, Size::Word, 0).unwrap();
        assert_eq!(chip.read(CTRL, Size::Word), Ok(0));
    }

    /// Any other write in reset faults, as for the other peripherals.
    #[test]
    fn no_other_bit_of_sie_ctrl_can_be_written_in_reset() {
        assert_eq!(
            chip().write(CTRL, Size::Word, 1 << 16),
            Err(unmodelled("a write that changes a register while RESETS holds it in reset"))
        );
    }
}
