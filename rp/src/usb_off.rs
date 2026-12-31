//! The registers of the RP2350's USB controller, which has no model but for
//! being off: RP2350 datasheet section 12.7.
//!
//! Of SIE_CTRL only TRANSCEIVER_PD can change, "Power down bus transceiver"
//! (table 1312), which the Pico SDK sets as it starts. No pin that has a model
//! depends on it. Its other bits and the other registers are faults.

use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};

const SIE_CTRL: u32 = 0x04C;
const TRANSCEIVER_PD: u32 = 1 << 18;
/// PULLDOWN_EN, "Host: Enable pull down resistors".
const RESET: u32 = 1 << 15;

pub(crate) const REGISTERS: &[Modelled] =
    &[Modelled { name: "SIE_CTRL", offset: SIE_CTRL, reset: Some(RESET) }];

pub(crate) struct UsbOff {
    sie_ctrl: u32,
}

impl Default for UsbOff {
    fn default() -> UsbOff {
        UsbOff { sie_ctrl: RESET }
    }
}

impl Block for UsbOff {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        if offset == SIE_CTRL { Ok(self.sie_ctrl) } else { Err(Refused::NoModel) }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        match offset {
            SIE_CTRL if value & !TRANSCEIVER_PD == RESET => self.sie_ctrl = value,
            SIE_CTRL => {
                let what = "a use of the USB controller other than to power its transceiver down";
                return Err(Refused::Unmodelled(what));
            }
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }

    fn reset(&mut self) {
        *self = UsbOff::default();
    }
}
