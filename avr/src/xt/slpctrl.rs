//! The sleep controller, which says what SLEEP does. DS40002204A chapter 11.
//!
//! How the chip sleeps and wakes is in [`super::chip`].

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::description::ModelledRegister;

pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "CTRLA", offset: 0, reset: Some(0) }];

/// SMODE. Section 11.5.1.
const SMODE_SHIFT: u8 = 1;
const SMODE: u8 = 0b11 << SMODE_SHIFT;
/// SEN: SLEEP makes the chip sleep.
const SEN: u8 = 1 << 0;

/// A sleep mode. Section 11.3.2.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// The CPU stops, and nothing else does.
    Idle,
    /// The clock of the peripherals stops, but for those told to run.
    Standby,
    /// As standby, but only the BOD, the WDT and the PIT can run.
    PowerDown,
}

impl Mode {
    /// How the chip tells it its peripherals.
    pub fn code(self) -> u32 {
        self as u32
    }
}

/// The sleep controller.
#[derive(Clone, Debug)]
pub struct Slpctrl {
    ctrla: u8,
}

impl Slpctrl {
    pub fn new() -> Slpctrl {
        Slpctrl { ctrla: 0 }
    }

    /// The mode that SLEEP enters, if it is enabled.
    pub fn mode(&self) -> Result<Option<Mode>, PeripheralFault> {
        if self.ctrla & SEN == 0 {
            return Ok(None);
        }
        match (self.ctrla & SMODE) >> SMODE_SHIFT {
            0 => Ok(Some(Mode::Idle)),
            1 => Ok(Some(Mode::Standby)),
            2 => Ok(Some(Mode::PowerDown)),
            _ => Err(PeripheralFault::Undefined {
                what: "SLEEP with a reserved sleep mode (SLPCTRL.CTRLA.SMODE)",
            }),
        }
    }
}

impl MemoryMapped for Slpctrl {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.ctrla.into())
    }

    fn write(&mut self, _: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.ctrla = value as u8 & (SMODE | SEN);
        Ok(())
    }
}

impl Peripheral for Slpctrl {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.ctrla = 0;
        Ok(())
    }
}
