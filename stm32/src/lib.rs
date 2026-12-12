//! STM32 microcontrollers for Microsim.
//!
//! A chip is built from a [`Description`]: its memories, its core's
//! configuration, and its peripherals, each with a name, a kind and an
//! address range. Each kind of peripheral has a model, registered in
//! [`model`]; a peripheral whose kind has none is still on the bus, and
//! touching it stops the run with a fault naming it.
//!
//! Descriptions are written by hand for now ([`c0::STM32C031`]). The plan
//! is to read them from SVD files, so that every variant of a family works
//! once its peripherals' kinds have models.
//!
//! Sources: the reference manual RM0490 (STM32C0 series, revision 6) and
//! the STM32C031 datasheet DS13867 (revision 4).

use std::collections::HashMap;

use microsim_arm::Config;
use microsim_arm::mcu::{Builder, Mcu, Standalone};
use microsim_core::Fault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Size};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Id, Sim};

pub mod c0;
pub mod clocks;
pub mod flash;
pub mod gate;
pub mod gpio;
pub mod rcc;
pub mod usart;

use clocks::Clocks;
use gate::{Gate, Gates};

/// What an STM32's peripherals share, owned by the chip and reached
/// through [`BusCx::shared`]: the clock tree, and the clock gates that RCC
/// opens and closes.
#[derive(Clone, Debug)]
pub struct Shared {
    pub clocks: Clocks,
    pub gates: Gates,
}

impl Shared {
    /// The clock tree as after reset, with HCLK at `hclk`, and no gates.
    pub fn new(hclk: u64) -> Shared {
        Shared { clocks: Clocks::new(hclk), gates: Gates::default() }
    }
}

/// A chip: what a model of it is built from.
pub struct Description {
    pub name: &'static str,
    pub core: Config,
    /// The core clock after reset.
    pub reset_hz: u64,
    pub flash: (u32, u32),
    pub ram: (u32, u32),
    pub peripherals: &'static [PeripheralDescription],
    /// Every clock enable bit in RCC, whether or not its peripheral has a
    /// model.
    pub gates: &'static [GateDescription],
    /// Which pins can carry which peripheral signals. Only signals that a
    /// model uses are listed.
    pub routes: &'static [Route],
}

/// An RCC clock enable bit.
#[derive(Clone, Copy, Debug)]
pub struct GateDescription {
    /// The offset of the enable register in RCC.
    pub register: u32,
    pub bit: u8,
    /// The peripheral it clocks.
    pub peripheral: &'static str,
    /// Whether the clock is on after reset.
    pub reset: bool,
}

/// A peripheral signal that a pin can carry, from the datasheet's
/// alternate-function tables.
#[derive(Clone, Copy, Debug)]
pub struct Route {
    /// Such as `"PA2"`.
    pub pin: &'static str,
    /// The alternate function number that selects it, 0 to 15.
    pub af: u8,
    /// Such as `"USART2_TX"`.
    pub signal: &'static str,
    pub direction: Direction,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// From the peripheral to the pin.
    Out,
    /// From the pin to the peripheral.
    In,
}

/// One peripheral of a chip.
#[derive(Clone, Copy, Debug)]
pub struct PeripheralDescription {
    pub name: &'static str,
    /// Which model fits: the family and the kind of block, such as
    /// `"GPIO"`. ST reuses names across incompatible versions of a block,
    /// so the family is part of the key.
    pub kind: Kind,
    pub base: u32,
    pub size: u32,
    /// Its interrupt numbers in the NVIC.
    pub interrupts: &'static [u32],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Kind {
    pub family: Family,
    pub block: &'static str,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Family {
    C0,
}

/// What a model's constructor gets: the simulation, for nets, the chip
/// being built, what its peripherals will share, and the nets of
/// peripheral signals.
pub struct Context<'a> {
    pub sim: &'a mut Sim,
    pub builder: &'a mut Builder,
    /// What the chip's peripherals will share, as after reset.
    pub shared: Shared,
    gates: HashMap<&'static str, Gate>,
    signals: HashMap<&'static str, NetId>,
}

impl<'a> Context<'a> {
    /// A context with the gates of `gates`, each in its reset state, and
    /// the clock tree as after reset, with HCLK at the builder's frequency.
    pub fn new(sim: &'a mut Sim, builder: &'a mut Builder, gates: &[GateDescription]) -> Self {
        let mut shared = Shared::new(builder.hz());
        let gates =
            gates.iter().map(|gate| (gate.peripheral, shared.gates.add(gate.reset))).collect();
        Context { sim, builder, shared, gates, signals: HashMap::new() }
    }

    /// The clock gate of a peripheral. A peripheral without one is always
    /// clocked.
    pub fn gate(&self, name: &str) -> Gate {
        self.gates.get(name).copied().unwrap_or(Gate::ALWAYS_ON)
    }

    /// The net of a peripheral signal, such as `"USART2_TX"`, between the
    /// peripheral and the GPIO ports that route it to pins. Made on first
    /// use, by whichever side comes first.
    pub fn signal(&mut self, name: &'static str) -> NetId {
        *self.signals.entry(name).or_insert_with(|| self.sim.add_net(name))
    }
}

/// Adds one peripheral to the chip being built.
pub type Constructor = fn(&PeripheralDescription, &Description, &mut Context);

/// The model for a kind of peripheral, if there is one.
pub fn model(kind: Kind) -> Option<Constructor> {
    match (kind.family, kind.block) {
        (Family::C0, "FLASH") => Some(flash::add),
        (Family::C0, "GPIO") => Some(gpio::add),
        (Family::C0, "RCC") => Some(rcc::add),
        (Family::C0, "USART" | "USART basic") => Some(usart::add),
        _ => None,
    }
}

/// Add a chip to a simulation.
pub fn add_to(sim: &mut Sim, chip: &Description) -> Id<Mcu> {
    describe(sim, chip).add_to(sim)
}

/// A chip in a simulation of its own.
pub fn standalone(chip: &Description) -> Standalone {
    Standalone::new_with(Builder::new(chip.core, chip.reset_hz), |sim, builder| {
        *builder = describe(sim, chip);
    })
}

fn describe(sim: &mut Sim, chip: &Description) -> Builder {
    let mut builder = Builder::new(chip.core, chip.reset_hz);
    let (flash, flash_size) = chip.flash;
    let (ram, ram_size) = chip.ram;
    // Booting from main flash shows it at address 0 too.
    // TODO: other boot modes (system memory, SRAM), chosen by BOOT0 and
    // the option bytes.
    builder
        .memory("flash", flash, flash_size, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", ram, ram_size, true, 0);
    let mut cx = Context::new(sim, &mut builder, chip.gates);
    for peripheral in chip.peripherals {
        match model(peripheral.kind) {
            Some(add) => add(peripheral, chip, &mut cx),
            None => {
                let last = peripheral.base + peripheral.size - 1;
                cx.builder.peripheral(
                    peripheral.name,
                    peripheral.base,
                    last,
                    Unmodelled { name: peripheral.name },
                );
            }
        }
    }
    let shared = cx.shared;
    builder.shared(shared);
    builder
}

/// A peripheral without a model: touching it stops the run.
struct Unmodelled {
    name: &'static str,
}

impl MemoryMapped for Unmodelled {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        Err(Fault::Unmodelled { what: self.name })
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), Fault> {
        Err(Fault::Unmodelled { what: self.name })
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}
}

#[cfg(test)]
mod tests {
    use microsim_core::Fault;
    use microsim_loader::Segment;

    use super::*;

    /// A program that loads a word from the address in r0.
    fn load_from(mcu: &mut Standalone, addr: u32) -> Result<(), Fault> {
        let mut image = vec![];
        image.extend(0x2000_1000u32.to_le_bytes());
        image.extend(0x0800_0009u32.to_le_bytes());
        image.extend([0x01, 0x68, 0xFE, 0xE7]); // LDR r1, [r0]; B .
        mcu.load(&[Segment { addr: 0x0800_0000, data: image }]).unwrap();
        mcu.cpu.r[0] = addr;
        mcu.step()
    }

    /// A chip can move to another thread. This test fails to compile if
    /// not.
    #[test]
    fn the_chip_is_send() {
        fn send<T: Send>() {}
        send::<Mcu>();
    }

    #[test]
    fn a_peripheral_without_a_model_names_itself() {
        let mut mcu = standalone(&c0::STM32C031);
        assert_eq!(load_from(&mut mcu, 0x4001_2C00), Err(Fault::Unmodelled { what: "TIM1" }));
    }

    #[test]
    fn rcc_iopenr_switches_the_gpio_clocks() {
        let mut mcu = standalone(&c0::STM32C031);
        assert!(load_from(&mut mcu, 0x5000_0400).is_err(), "GPIOB is not clocked after reset");
        let mut mcu = standalone(&c0::STM32C031);
        // STR r2, [r3] to RCC_IOPENR, LDR r1, [r0] from GPIOB, LDR r4, [r5]
        // from GPIOA.
        let mut image = vec![];
        image.extend(0x2000_1000u32.to_le_bytes());
        image.extend(0x0800_0009u32.to_le_bytes());
        image.extend([0x1A, 0x60, 0x01, 0x68, 0x2C, 0x68, 0xFE, 0xE7]);
        mcu.load(&[Segment { addr: 0x0800_0000, data: image }]).unwrap();
        (mcu.cpu.r[0], mcu.cpu.r[2], mcu.cpu.r[3], mcu.cpu.r[5]) =
            (0x5000_0400, 0b10, 0x4002_1034, 0x5000_0000);
        mcu.step().unwrap();
        mcu.step().unwrap();
        assert_eq!(mcu.cpu.r[1], 0xFFFF_FFFF, "GPIOB_MODER after reset");
        assert_eq!(
            mcu.step(),
            Err(Fault::Unmodelled { what: "a GPIO port with its clock disabled in RCC_IOPENR" }),
            "GPIOA's bit was left clear"
        );
    }
}
