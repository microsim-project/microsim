//! A peripheral without a model: touching it stops the run with a fault that
//! names the register.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::description::PeripheralDescription;

/// A peripheral whose kind has no model, on the bus at its registers.
#[derive(Clone, Debug)]
pub struct Unmodelled {
    /// The address, size in bytes and name of each register.
    registers: Vec<(u32, u32, String)>,
    base: u32,
}

impl Unmodelled {
    pub fn new(description: &PeripheralDescription) -> Unmodelled {
        let registers = description.registers.iter();
        let registers = registers.map(|r| (r.address, r.size / 8, r.name.clone())).collect();
        Unmodelled { registers, base: description.base.into() }
    }

    /// The fault for an access at `addr`, naming the register there if the
    /// description has one.
    fn fault(&self, addr: u32) -> PeripheralFault {
        let has = |(start, size, _): &&(u32, u32, String)| (*start..start + size).contains(&addr);
        let register = self.registers.iter().find(has).map(|(_, _, name)| name.clone());
        PeripheralFault::NoModel { register, offset: addr - self.base }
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::attiny1614;

    #[test]
    fn the_fault_names_the_register_that_the_program_touches() {
        let unmodelled = Unmodelled::new(attiny1614::device().peripheral("tcd").unwrap());
        let names = |offset, register: Option<&str>| {
            let register = register.map(str::to_owned);
            assert_eq!(
                unmodelled.fault(0xA80 + offset),
                PeripheralFault::NoModel { register, offset }
            );
        };
        names(0x02, Some("CTRLC"));
        // The high byte of a register of 16 bits.
        names(0x29, Some("CMPASET"));
        names(0x05, None);
    }
}
