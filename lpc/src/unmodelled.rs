//! Peripherals without a model: touching one stops the run with a fault that
//! names the register.
//!
//! The functions of a Flexcomm interface share its addresses, of which a
//! program selects one in PSELID (UM11126 rev 2.8 section 31.7). They are one
//! peripheral on the bus, named after all of them.

use std::collections::BTreeMap;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_desc::Peripheral as Description;

use crate::SECURE;

/// The peripherals that share a base address, or one that shares none.
pub(crate) struct Group<'a> {
    pub first: u32,
    pub last: u32,
    peripherals: Vec<&'a Description>,
}

impl Group<'_> {
    /// Its name on the bus: those of its peripherals, with slashes between.
    pub fn name(&self) -> String {
        joined(self.peripherals.iter().map(|peripheral| &peripheral.name[..]))
    }

    /// Its registers. One that the peripherals call by different names has
    /// them all, with slashes between.
    fn registers(&self) -> BTreeMap<u32, String> {
        let mut names: BTreeMap<u32, Vec<&str>> = BTreeMap::new();
        for register in self.peripherals.iter().flat_map(|peripheral| &peripheral.registers) {
            let names = names.entry(register.address).or_default();
            if !names.contains(&&register.name[..]) {
                names.push(&register.name);
            }
        }
        names.into_iter().map(|(at, names)| (at, joined(names.into_iter()))).collect()
    }
}

fn joined<'a>(names: impl Iterator<Item = &'a str>) -> String {
    names.collect::<Vec<_>>().join("/")
}

/// The groups that `peripherals` make, in the order of their addresses.
pub(crate) fn groups(peripherals: &[Description]) -> Result<Vec<Group<'_>>, String> {
    let mut by_base: BTreeMap<u32, Group> = BTreeMap::new();
    for peripheral in peripherals {
        let (Some(first), Some(size)) = (peripheral.base, peripheral.size) else {
            return Err(format!("its {} has no base or no size", peripheral.name));
        };
        let last = first + (size - 1);
        let group = by_base.entry(first).or_insert(Group { first, last, peripherals: Vec::new() });
        group.last = group.last.max(last);
        group.peripherals.push(peripheral);
    }
    Ok(by_base.into_values().collect())
}

/// A group whose peripherals have no model.
pub(crate) struct Unmodelled {
    base: u32,
    /// By address.
    names: BTreeMap<u32, String>,
}

impl Unmodelled {
    pub fn new(group: &Group) -> Unmodelled {
        Unmodelled { base: group.first, names: group.registers() }
    }

    /// The fault for an access at `addr`, naming the register there. Those of
    /// less than a word, such as the GPIO's byte pin registers, are looked for
    /// first.
    fn no_model(&self, addr: u32) -> PeripheralFault {
        let addr = addr & !SECURE;
        let register = self.names.get(&addr).or_else(|| self.names.get(&(addr & !3)));
        PeripheralFault::NoModel { register: register.cloned(), offset: addr - self.base }
    }
}

impl MemoryMapped for Unmodelled {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(self.no_model(addr))
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(self.no_model(addr))
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

/// Addresses that stop the run when they are touched, with what is there.
pub(crate) struct Area(pub &'static str);

impl MemoryMapped for Area {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: self.0 })
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: self.0 })
    }
}

impl Peripheral for Area {
    fn poll(&mut self, _: &mut BusCx) {}

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
