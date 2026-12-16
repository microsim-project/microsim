//! A peripheral without a model: touching it stops the run with a fault
//! that names the register.

use microsim_core::Fault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::description::PeripheralDescription;

/// A peripheral whose kind has no model, on the bus at its registers.
#[derive(Clone, Debug)]
pub struct Unmodelled {
    peripheral: String,
    /// The address, size in bytes and name of each register.
    registers: Vec<(u32, u32, String)>,
    base: u32,
}

impl Unmodelled {
    pub fn new(description: &PeripheralDescription) -> Unmodelled {
        let registers = description.registers.iter();
        let registers = registers.map(|r| (r.address, r.size / 8, r.name.clone())).collect();
        Unmodelled { peripheral: description.name.clone(), registers, base: description.base }
    }

    /// The fault for an access at `addr`, naming the register there if the
    /// description has one.
    fn fault(&self, addr: u32) -> Fault {
        let register =
            self.registers.iter().find(|(start, size, _)| (*start..start + size).contains(&addr));
        Fault::NoModel {
            peripheral: self.peripheral.clone(),
            register: register.map(|(_, _, name)| name.clone()),
            offset: addr - self.base,
        }
    }
}

impl MemoryMapped for Unmodelled {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        Err(self.fault(addr))
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), Fault> {
        Err(self.fault(addr))
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), Fault> {
        Ok(())
    }
}
