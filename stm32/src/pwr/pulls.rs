//! PWR's own pulls on the pads, which PWR_PUCRx and PWR_PDCRx select while APC
//! is set.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::net::{Drive, DriverId};

use crate::{Context, Description};

/// PWR's pull on a pad.
#[derive(Clone, Debug)]
struct Pull {
    /// The port, from 0 for A, and the pin.
    port: usize,
    pin: usize,
    driver: DriverId,
    driven: Drive,
}

/// The pull registers of a port.
#[derive(Clone, Copy, Debug, Default)]
struct Registers {
    /// The bits that are not reserved, of the pull-ups and the pull-downs. 0
    /// for a port that the chip lacks.
    bits: [u32; 2],
    /// PWR_PUCRx and PWR_PDCRx.
    values: [u32; 2],
}

/// The pull registers, in the order of their offsets, and the pulls.
#[derive(Clone)]
pub struct Pulls {
    ports: Vec<Registers>,
    pads: Vec<Pull>,
}

impl Pulls {
    /// The registers of the ports from A to `last` that `chip` has. `reserved`
    /// gives the bits of a port's PWR_PUCRx and PWR_PDCRx that are reserved
    /// although the chip has the pads.
    pub fn new(
        last: char,
        reserved: impl Fn(char) -> [u32; 2],
        chip: &Description,
        cx: &mut Context,
    ) -> Pulls {
        let (mut ports, mut pads) = (Vec::new(), Vec::new());
        for (port, letter) in ('A'..=last).enumerate() {
            let gpios = chip.ports.get(&letter).copied().unwrap_or(0);
            let bits = reserved(letter).map(|reserved| gpios & !reserved);
            ports.push(Registers { bits, values: [0; 2] });
            for pin in (0..16).filter(|pin| (bits[0] | bits[1]) >> pin & 1 != 0) {
                let net = cx.shared.inputs[&letter].pads[pin].net;
                let electrical = cx.pad_drivers.of(&format!("P{letter}{pin}"));
                let driver = cx.sim.driver_add(net, electrical);
                pads.push(Pull { port, pin, driver, driven: Drive::HighZ });
            }
        }
        Pulls { ports, pads }
    }

    /// The bits that are not reserved of the register at `offset` from
    /// PWR_PUCRA, if the chip has it.
    pub fn bits(&self, offset: u32) -> Option<u32> {
        let port = self.ports.get(offset as usize / 8)?;
        (port.bits != [0; 2]).then_some(port.bits[offset as usize / 4 % 2])
    }

    /// The register at `offset` from PWR_PUCRA. Panics for one that the chip
    /// does not have.
    pub fn value(&self, offset: u32) -> u32 {
        self.ports[offset as usize / 8].values[offset as usize / 4 % 2]
    }

    /// Give the register at `offset` from PWR_PUCRA a new value. Panics for one
    /// that the chip does not have.
    pub fn value_set(&mut self, offset: u32, value: u32) {
        self.ports[offset as usize / 8].values[offset as usize / 4 % 2] = value;
    }

    /// The pins of `port` with a pull, one bit each.
    #[cfg(feature = "stm32u5")]
    pub fn on(&self, port: char) -> u32 {
        let port = self.ports.get(port as usize - 'A' as usize);
        port.map_or(0, |port| port.values[0] | port.values[1])
    }

    pub fn clear(&mut self) {
        self.ports.iter_mut().for_each(|port| port.values = [0; 2]);
    }

    /// Pull the pads as the registers say, if `applied`.
    ///
    /// RM0490 rev 6 sections 5.4.8 to 5.4.17, and RM0456 rev 7 sections
    /// 10.10.21 to 10.10.40: a pull-up acts only while the pin's bit for the
    /// pull-down is clear, and a pull-down whatever the other bit is.
    pub fn apply(&mut self, applied: bool, cx: &mut BusCx) {
        for Pull { port, pin, driver, driven } in &mut self.pads {
            let [up, down] =
                self.ports[*port].values.map(|value| applied && value >> *pin & 1 != 0);
            let drive = match (up, down) {
                (_, true) => Drive::PullDown,
                (true, false) => Drive::PullUp,
                (false, false) => Drive::HighZ,
            };
            if drive != *driven {
                *driven = drive;
                cx.drive(*driver, drive);
            }
        }
    }
}
