//! Peripherals without a model: touching one stops the run with a fault that
//! names the register.
//!
//! Peripherals that share an ID are one block of addresses, and often have
//! registers at the same ones (4413_417 v1.11 section 6.1.2). Such a block is
//! one peripheral on the bus, named after all of them, such as `UART0/UARTE0`.

use std::collections::BTreeMap;
use std::sync::Arc;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};
use microsim_desc::Peripheral as Description;

use crate::interface::TASK;

/// The size of a peripheral's block of addresses (4413_417 v1.11 section
/// 6.1.1).
const BLOCK: u32 = 0x1000;

/// The names of the registers of the peripherals that share a base address.
#[derive(Clone)]
pub(crate) struct Registers {
    pub base: u32,
    /// By address. All registers have 32 bits.
    names: Arc<BTreeMap<u32, String>>,
}

impl Registers {
    /// The name of the register at `offset`, if there is one.
    pub fn name(&self, offset: u32) -> Option<&str> {
        self.names.get(&(self.base + offset)).map(|name| &name[..])
    }

    /// The fault for an access at `addr`, naming the register there.
    pub fn no_model(&self, addr: u32) -> PeripheralFault {
        let register = self.names.get(&(addr & !3)).cloned();
        PeripheralFault::NoModel { register, offset: addr - self.base }
    }
}

/// The peripherals that share a base address, or one that shares none.
pub(crate) struct Group<'a> {
    pub base: u32,
    /// The addresses it has on the bus.
    pub first: u32,
    pub last: u32,
    pub peripherals: Vec<&'a Description>,
}

impl Group<'_> {
    /// Its name on the bus: those of its peripherals, with slashes between.
    pub fn name(&self) -> String {
        joined(self.peripherals.iter().map(|peripheral| &peripheral.name[..]))
    }

    /// The kinds of its peripherals, in the order of their names in the
    /// alphabet.
    pub fn kinds(&self) -> Vec<&str> {
        let mut kinds: Vec<&str> =
            self.peripherals.iter().map(|peripheral| &peripheral.kind[..]).collect();
        kinds.sort_unstable();
        kinds
    }

    /// The number of its interrupt, which follows the ID, so that peripherals
    /// that share one have the same (4413_417 v1.11 section 6.1.8).
    pub fn irq(&self) -> Option<u32> {
        let interrupts = self.peripherals.iter().flat_map(|peripheral| &peripheral.interrupts);
        interrupts.map(|interrupt| interrupt.number).next()
    }

    /// The number of its compare registers.
    pub fn compares(&self) -> usize {
        let registers = self.peripherals.iter().flat_map(|peripheral| &peripheral.registers);
        registers.filter(|register| register.name.starts_with("EVENTS_COMPARE")).count()
    }

    /// Its registers. One that the peripherals call by different names has
    /// them all, with slashes between.
    pub fn registers(&self) -> Registers {
        let mut names: BTreeMap<u32, Vec<&str>> = BTreeMap::new();
        for register in self.peripherals.iter().flat_map(|peripheral| &peripheral.registers) {
            let names = names.entry(register.address).or_default();
            if !names.contains(&&register.name[..]) {
                names.push(&register.name);
            }
        }
        let names = names.into_iter().map(|(at, names)| (at, joined(names.into_iter())));
        Registers { base: self.base, names: Arc::new(names.collect()) }
    }
}

fn joined<'a>(names: impl Iterator<Item = &'a str>) -> String {
    names.collect::<Vec<_>>().join("/")
}

/// The groups that `peripherals` make, in the order of their addresses.
///
/// Each has the rest of its block, up to the next group. P1 lies in P0's
/// block, at a base below P0's registers: there P1 starts at its first
/// register.
pub(crate) fn groups(peripherals: &[Description]) -> Vec<Group<'_>> {
    let mut by_base: BTreeMap<u32, Vec<&Description>> = BTreeMap::new();
    for peripheral in peripherals {
        let base = peripheral.base.expect("every peripheral of the nRF52 has a base");
        by_base.entry(base).or_default().push(peripheral);
    }
    let mut groups: Vec<Group> = Vec::new();
    for (base, peripherals) in by_base {
        let mut first = base;
        if let Some(before) = groups.last_mut().filter(|before| before.last >= base) {
            let registers = peripherals.iter().flat_map(|peripheral| &peripheral.registers);
            first = registers.map(|register| register.address).min().unwrap_or(base);
            before.last = first - 1;
        }
        let last = base | (BLOCK - 1);
        groups.push(Group { base, first, last, peripherals });
    }
    groups
}

/// A group whose peripherals have no model.
pub(crate) struct Unmodelled(pub Registers);

impl MemoryMapped for Unmodelled {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(self.0.no_model(addr))
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(self.0.no_model(addr))
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}

    /// The PPI triggers a task.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        assert_eq!(signal.number, TASK, "a peripheral is told only of tasks");
        Err(self.0.no_model(signal.data[0]))
    }

    /// It has no state to reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
