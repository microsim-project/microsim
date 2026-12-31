//! USBFSH and USBHSH, the full-speed and the high-speed USB host: UM11126 rev
//! 2.8 chapters 41 and 42.
//!
//! Only their PORTMODE has a model, by which the port is the host's or the
//! device's. The devices, [`crate::usb`], need it, and keep it with the clock
//! of the host off again (sections 40.3 and 43.3).
//!
//! Not modelled, and faults: the rest of the hosts, and the pull-up of USB0's
//! ID pin.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const FULL_SPEED: u32 = 0x5C;
const HIGH_SPEED: u32 = 0x50;

/// PORTMODE (tables 789 and 810), of which the high-speed host has the last
/// two.
const DEV_ENABLE: u32 = 1 << 16;
const SW_CTRL_PDCOM: u32 = 1 << 18;
const SW_PDCOM: u32 = 1 << 19;

/// The registers the model implements. The others are faults.
pub(crate) const FULL_SPEED_REGISTERS: &[Modelled] =
    &[Modelled { name: "PORTMODE", offset: FULL_SPEED, reset: Some(0) }];
pub(crate) const HIGH_SPEED_REGISTERS: &[Modelled] =
    &[Modelled { name: "PORTMODE", offset: HIGH_SPEED, reset: Some(SW_CTRL_PDCOM) }];

/// The PORTMODE of both hosts.
#[derive(Clone, Copy)]
pub(crate) struct Ports {
    full_speed: u32,
    high_speed: u32,
}

impl Ports {
    /// As after reset.
    pub const RESET: Ports = Ports { full_speed: 0, high_speed: SW_CTRL_PDCOM };

    /// USB0 is a device.
    pub fn is_usb0_device(self) -> bool {
        self.full_speed & DEV_ENABLE != 0
    }

    /// USB1 is one.
    pub fn is_usb1_device(self) -> bool {
        self.high_speed & DEV_ENABLE != 0
    }

    /// Software has the PHY of USB1 powered down.
    pub fn is_phy_down(self) -> bool {
        self.high_speed & (SW_CTRL_PDCOM | SW_PDCOM) == SW_CTRL_PDCOM | SW_PDCOM
    }
}

pub(crate) struct Host {
    /// It is the high-speed one.
    pub is_high_speed: bool,
}

impl Host {
    /// Its PORTMODE, if that is at `offset`.
    fn port<'a>(&self, offset: u32, cx: &'a mut BusCx) -> Result<&'a mut u32, Refused> {
        let ports = &mut cx.shared_mut::<Shared>().ports;
        match offset {
            HIGH_SPEED if self.is_high_speed => Ok(&mut ports.high_speed),
            FULL_SPEED if !self.is_high_speed => Ok(&mut ports.full_speed),
            _ => Err(Refused::NoModel),
        }
    }
}

impl Block for Host {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.port(offset, cx).copied()
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let port = self.port(offset, cx)?;
        let known = match offset {
            HIGH_SPEED => DEV_ENABLE | SW_CTRL_PDCOM | SW_PDCOM,
            _ => DEV_ENABLE,
        };
        if value & !known != 0 {
            return Err(Refused::Unmodelled("a PORTMODE with more than a device needs"));
        }
        *port = value;
        Ok(())
    }

    /// The chip puts back what its peripherals share.
    fn reset(&mut self, _: Reset, _: &mut BusCx) {}

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), &'static str> {
        let ports = &mut cx.shared_mut::<Shared>().ports;
        match self.is_high_speed {
            true => ports.high_speed = Ports::RESET.high_speed,
            false => ports.full_speed = Ports::RESET.full_speed,
        }
        Ok(())
    }
}
