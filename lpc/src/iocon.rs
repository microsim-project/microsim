//! IOCON, the configuration of the pins: UM11126 rev 2.8 chapter 15.
//!
//! What its registers do is in [`crate::pads`]. "Registers for pins that are
//! not available on a specific package are reserved" (section 15.1), and
//! faults.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::pads::{NAMES, iocon_reset, iocon_write, pin_change, pins_reset};

/// The registers, one for each pin (table 333).
pub(crate) const REGISTERS: &[Modelled] = &{
    let mut registers = [Modelled { name: "", offset: 0, reset: None }; NAMES.len()];
    let mut pin = 0;
    while pin < NAMES.len() {
        let (offset, reset) = (4 * pin as u32, Some(iocon_reset(pin)));
        registers[pin] = Modelled { name: NAMES[pin], offset, reset };
        pin += 1;
    }
    registers
};

pub(crate) struct Iocon;

/// The pin whose register is at `offset`.
fn pin(offset: u32, cx: &BusCx) -> Result<usize, Refused> {
    let pin = offset as usize / 4;
    if pin >= NAMES.len() {
        return Err(Refused::NoModel);
    }
    match cx.shared::<Shared>().pads.pin(pin).is_bonded() {
        true => Ok(pin),
        false => Err(Refused::Unmodelled("a pin that the package does not have")),
    }
}

impl Block for Iocon {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        Ok(cx.shared::<Shared>().pads.pin(pin(offset, cx)?).iocon)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        iocon_write(cx, pin(offset, cx)?, value)
    }

    fn reset(&mut self, _: Reset, cx: &mut BusCx) {
        pins_reset(cx);
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        for number in 0..NAMES.len() {
            pin_change(cx, number, |pin| pin.iocon = iocon_reset(number));
        }
        Ok(())
    }
}
