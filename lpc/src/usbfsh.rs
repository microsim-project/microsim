//! USBFSH, the full-speed USB host: UM11126 rev 2.8 chapter 41.
//!
//! Only PORTMODE has a model, by which the port is the host's or the device's.
//! The device, [`crate::usb`], needs it, and keeps it with the clock of the
//! host off again (section 40.3).
//!
//! Not modelled, and faults: the rest of the host, and the pull-up of the ID
//! pin.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const PORTMODE: u32 = 0x5C;

/// PORTMODE (table 789).
const DEV_ENABLE: u32 = 1 << 16;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] =
    &[Modelled { name: "PORTMODE", offset: PORTMODE, reset: Some(0) }];

pub(crate) struct Usbfsh;

impl Block for Usbfsh {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            PORTMODE if cx.shared::<Shared>().usb0_is_device => Ok(DEV_ENABLE),
            PORTMODE => Ok(0),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            PORTMODE if value & !DEV_ENABLE != 0 => {
                Err(Refused::Unmodelled("a PORTMODE with more than DEV_ENABLE"))
            }
            PORTMODE => {
                cx.shared_mut::<Shared>().usb0_is_device = value != 0;
                Ok(())
            }
            _ => Err(Refused::NoModel),
        }
    }

    /// The chip puts back what its peripherals share.
    fn reset(&mut self, _: Reset, _: &mut BusCx) {}

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        cx.shared_mut::<Shared>().usb0_is_device = false;
        Ok(())
    }
}
