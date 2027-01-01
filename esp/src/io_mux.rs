//! The registers of the IO MUX. TRM 1.4 sections 5.14.2 and 5.15.2.
//!
//! The pins are in [`crate::pads`]. PIN_CTRL only says which clock the signals
//! CLK_OUT_out1 to CLK_OUT_out3 of the GPIO matrix are, which have no model.

use microsim_core::peripheral::{BusCx, Signal};

use crate::Shared;
use crate::block::{Model, Refused, WAKE};
use crate::pads::{self, PINS};

const PIN_CTRL: u32 = 0x00;
const GPIO0: u32 = 0x04;
const GPIO_LAST: u32 = GPIO0 + 4 * (PINS as u32 - 1);
const DATE: u32 = 0xFC;

#[derive(Clone)]
pub(crate) struct IoMux {
    /// The address of the GPIO, which looks at the pins again after a change.
    gpio: u32,
    pin_ctrl: u32,
    date: u32,
}

impl IoMux {
    pub fn new(gpio: u32) -> IoMux {
        IoMux { gpio, pin_ctrl: 0x7FF, date: 0x0200_6050 }
    }
}

impl Model for IoMux {
    fn read(&mut self, offset: u32, bus: &mut BusCx) -> Result<u32, Refused> {
        Ok(match offset {
            PIN_CTRL => self.pin_ctrl,
            GPIO0..=GPIO_LAST => {
                bus.shared::<Shared>().pads.pins()[(offset - GPIO0) as usize / 4].mux
            }
            DATE => self.date,
            _ => return Err(Refused::NoModel),
        })
    }

    fn write(&mut self, offset: u32, value: u32, bus: &mut BusCx) -> Result<(), Refused> {
        match offset {
            PIN_CTRL => self.pin_ctrl = value & 0xFFF,
            GPIO0..=GPIO_LAST => {
                pads::mux_set(bus, (offset - GPIO0) as usize / 4, value)?;
                bus.peripheral_signal(self.gpio, Signal { number: WAKE, data: [0; 2] });
            }
            DATE => self.date = value & 0x0FFF_FFFF,
            _ => return Err(Refused::NoModel),
        }
        Ok(())
    }
}
