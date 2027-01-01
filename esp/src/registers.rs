//! Registers that hold what is written to them.

use std::collections::BTreeMap;

use microsim_desc::Peripheral as Description;

use crate::block::Refused;

/// The registers of a peripheral, by their offsets, with the reset values of
/// the chip's description.
#[derive(Clone)]
pub(crate) struct Registers {
    values: BTreeMap<u32, u32>,
    resets: BTreeMap<u32, u32>,
}

impl Registers {
    pub fn new(peripheral: &Description) -> Registers {
        let base = peripheral.base.unwrap_or_default();
        let registers = peripheral.registers.iter();
        let resets = registers.map(|register| (register.address - base, register.reset.value));
        let resets: BTreeMap<_, _> = resets.collect();
        Registers { values: resets.clone(), resets }
    }

    /// Return every register to its reset value.
    pub fn reset(&mut self) {
        self.values.clone_from(&self.resets);
    }

    pub fn get(&self, offset: u32) -> Result<u32, Refused> {
        self.values.get(&offset).copied().ok_or(Refused::NoModel)
    }

    /// The value of a register that the description has.
    pub fn of(&self, offset: u32) -> u32 {
        self.values[&offset]
    }

    pub fn set(&mut self, offset: u32, value: u32) -> Result<(), Refused> {
        *self.values.get_mut(&offset).ok_or(Refused::NoModel)? = value;
        Ok(())
    }
}
