//! What every peripheral of an RP2040 has in common on the bus.

use std::task::Waker;

use microsim_chipdesc::Peripheral as Described;
use microsim_core::Fault;
use microsim_core::chip::BuildError;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Size};

/// The names of a peripheral and of its registers, for the faults it
/// raises.
#[derive(Clone, Debug)]
pub(crate) struct Names {
    peripheral: String,
    base: u32,
    /// The offset, size in bytes and name of each register.
    registers: Vec<(u32, u32, String)>,
}

impl Names {
    pub(crate) fn new(peripheral: &Described, base: u32) -> Self {
        let registers = peripheral
            .registers
            .iter()
            .map(|register| (register.address - base, register.size / 8, register.name.clone()))
            .collect();
        Names { peripheral: peripheral.name.clone(), base, registers }
    }

    /// The fault for an access at `address` that has no model, naming the
    /// register the description has there. At an alias for atomic access
    /// it names the register the alias is of.
    pub(crate) fn no_model(&self, address: u32) -> Fault {
        let offset = address - self.base;
        let register = self
            .registers
            .iter()
            .find(|(start, size, _)| (*start..start + size).contains(&(offset % crate::BLOCK)))
            .map(|(_, _, name)| name.clone());
        Fault::NoModel { peripheral: self.peripheral.clone(), register, offset }
    }

    /// The fault for something of this peripheral that has no model.
    pub(crate) fn unmodelled(&self, what: &'static str) -> Fault {
        Fault::UnmodelledIn { peripheral: self.peripheral.clone(), what }
    }
}

/// A register that a model implements. The peripheral's description has to
/// have it, checked, at the same offset.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Modelled {
    pub name: &'static str,
    pub offset: u32,
    /// Its value after reset, which has to agree with the bits the
    /// description defines. None where the model supplies a value the
    /// datasheet leaves undefined.
    pub reset: Option<u32>,
}

/// Check that the description of `peripheral`, at `base`, has each of a
/// model's `registers` as the model has it, and checked against the
/// datasheet.
pub(crate) fn check(
    peripheral: &Described,
    base: u32,
    registers: &[Modelled],
) -> Result<(), BuildError> {
    let name = &peripheral.name;
    let error = |why: String| Err(BuildError::Config { chip: "RP2040".into(), why });
    if !peripheral.checked {
        return error(format!("{name} has a model, but its description is not checked"));
    }
    for modelled in registers {
        let register = modelled.name;
        let Some(described) = peripheral.registers.iter().find(|other| other.name == register)
        else {
            return error(format!("{name} has no {register}, which its model implements"));
        };
        if !described.checked {
            return error(format!("{name}.{register} has a model, but is not checked"));
        }
        let offset = described.address - base;
        if offset != modelled.offset {
            return error(format!(
                "{name}.{register} is at offset {offset:#x}, but its model has it at {:#x}",
                modelled.offset
            ));
        }
        let reset = described.reset;
        if let Some(value) = modelled.reset
            && (value ^ reset.value) & reset.defined != 0
        {
            return error(format!(
                "{name}.{register} resets to {:#010x}, but its model to {value:#010x}",
                reset.value
            ));
        }
    }
    Ok(())
}

/// A peripheral behind the RP2040's bus, where registers "ignore the width
/// of bus read/write accesses" (section 2.1.4).
///
/// The peripheral inside sees only whole registers: reads and writes of 32
/// bits at addresses that are multiples of four. A narrow read picks its
/// bytes out of the register. A narrow write writes the whole register,
/// with the data repeated across it, as "the Cortex-M0+ and DMA on RP2040
/// will always replicate narrow data across the bus".
pub(crate) struct Bus<P>(pub P);

impl<P: MemoryMapped> MemoryMapped for Bus<P> {
    fn read(&mut self, address: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        let register = self.0.read(address & !3, Size::Word, cx)?;
        let lanes = register >> (8 * (address & 3));
        Ok(match size {
            Size::Byte => lanes & 0xFF,
            Size::Half => lanes & 0xFFFF,
            Size::Word => lanes,
        })
    }

    fn write(&mut self, address: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        let replicated = match size {
            Size::Byte => (value & 0xFF) * 0x0101_0101,
            Size::Half => (value & 0xFFFF) * 0x0001_0001,
            Size::Word => value,
        };
        self.0.write(address & !3, Size::Word, replicated, cx)
    }
}

impl<P: Peripheral> Peripheral for Bus<P> {
    fn poll(&mut self, cx: &mut BusCx) {
        self.0.poll(cx)
    }

    fn interrupts(&self, cycle: u64) -> u32 {
        self.0.interrupts(cycle)
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) {
        self.0.acknowledge(vector, cx)
    }

    fn set_waker(&mut self, waker: Waker) {
        self.0.set_waker(waker)
    }
}

/// A peripheral without a model: touching it stops the run, naming the
/// register.
pub(crate) struct Unmodelled(pub Names);

impl MemoryMapped for Unmodelled {
    fn read(&mut self, address: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        Err(self.0.no_model(address))
    }

    fn write(&mut self, address: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), Fault> {
        Err(self.0.no_model(address))
    }
}

impl Peripheral for Unmodelled {
    fn poll(&mut self, _: &mut BusCx) {}
}

#[cfg(test)]
mod tests {
    use microsim_arm::Config;
    use microsim_arm::mcu::{Builder, Standalone};

    use super::*;

    const BASE: u32 = 0x4000_0000;

    /// Two registers that hold what was last written to them, and count
    /// the accesses that were not of a whole register.
    #[derive(Default)]
    struct Plain {
        registers: [u32; 2],
    }

    impl MemoryMapped for Plain {
        fn read(&mut self, address: u32, size: Size, _: &mut BusCx) -> Result<u32, Fault> {
            assert_eq!((address % 4, size), (0, Size::Word), "not a whole register");
            Ok(self.registers[((address - BASE) / 4) as usize])
        }

        fn write(
            &mut self,
            address: u32,
            size: Size,
            value: u32,
            _: &mut BusCx,
        ) -> Result<(), Fault> {
            assert_eq!((address % 4, size), (0, Size::Word), "not a whole register");
            self.registers[((address - BASE) / 4) as usize] = value;
            Ok(())
        }
    }

    impl Peripheral for Plain {
        fn poll(&mut self, _: &mut BusCx) {}
    }

    fn chip() -> Standalone {
        let mut builder = Builder::new("SAMPLE", Config::cortex_m0plus(), 1_000_000);
        builder.memory("ram", 0, 0x100, true, 0);
        builder.peripheral("PLAIN", BASE, BASE + 7, Bus(Plain::default()));
        Standalone::new(builder).unwrap()
    }

    /// RP2040-datasheet build 4c5ccacb2c2f section 2.1.4: "IO registers
    /// treat this as a 32 bit read, and the processor/DMA will pick out the
    /// correct byte lanes based on transfer size and address LSBs". Its
    /// example reads 0xdeadbeef back as the bytes ef, be, ad, de.
    #[test]
    fn a_narrow_read_picks_its_bytes_out_of_the_register() {
        let mut chip = chip();
        chip.write(BASE + 4, Size::Word, 0xDEAD_BEEF).unwrap();
        let bytes = [0, 1, 2, 3].map(|byte| chip.read(BASE + 4 + byte, Size::Byte).unwrap());
        assert_eq!(bytes, [0xEF, 0xBE, 0xAD, 0xDE]);
        assert_eq!(chip.read(BASE + 4, Size::Half), Ok(0xBEEF));
        assert_eq!(chip.read(BASE + 6, Size::Half), Ok(0xDEAD));
        assert_eq!(chip.read(BASE, Size::Word), Ok(0));
    }

    /// RP2040-datasheet build 4c5ccacb2c2f section 2.1.4: "any write to an
    /// address where the 30 address MSBs match the register address will
    /// affect the contents of the entire register", and the core "will
    /// always replicate narrow data across the bus".
    #[test]
    fn a_narrow_write_writes_the_whole_register_with_its_data_repeated() {
        let mut chip = chip();
        chip.write(BASE + 4, Size::Word, 0xDEAD_BEEF).unwrap();
        chip.write(BASE + 5, Size::Byte, 0xA5).unwrap();
        assert_eq!(chip.read(BASE + 4, Size::Word), Ok(0xA5A5_A5A5));
        chip.write(BASE + 6, Size::Half, 0x1234).unwrap();
        assert_eq!(chip.read(BASE + 4, Size::Word), Ok(0x1234_1234));
        assert_eq!(chip.read(BASE, Size::Word), Ok(0));
    }
}
