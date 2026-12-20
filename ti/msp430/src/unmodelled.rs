//! A peripheral without a model: touching it stops the run with a fault
//! that names the register.

use microsim_chipdesc::Peripheral as Description;
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

/// A peripheral whose kind has no model, on the bus at its registers.
#[derive(Clone, Debug)]
pub struct Unmodelled {
    /// The address, size in bytes and name of each register.
    registers: Vec<(u32, u32, String)>,
    base: u32,
}

impl Unmodelled {
    pub fn new(description: &Description) -> Unmodelled {
        let registers = description.registers.iter();
        let registers = registers.map(|r| (r.address, r.size / 8, r.name.clone())).collect();
        Unmodelled { registers, base: description.base.unwrap_or(0) }
    }

    /// The fault for an access at `addr`, naming the register there. The
    /// chip maps only the registers to the peripheral, and some are below
    /// its base, so the offset wraps for them.
    fn fault(&self, addr: u32) -> PeripheralFault {
        let register =
            self.registers.iter().find(|(start, size, _)| (*start..start + size).contains(&addr));
        PeripheralFault::NoModel {
            register: register.map(|(_, _, name)| name.clone()),
            offset: addr.wrapping_sub(self.base),
        }
    }
}

impl MemoryMapped for Unmodelled {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(self.fault(addr))
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(self.fault(addr))
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
