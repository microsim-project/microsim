//! The debug module, DM: the two of its registers that firmware reaches.
//!
//! QingKeV2_Processor_Manual V1.3 chapter 6. A debugger has them as data0 and
//! data1, and firmware as two words of memory. They only store what either
//! writes, and ch32fun prints through them: the firmware writes up to seven
//! characters and sets a flag, which the debugger clears once it has them.
//!
//! No document says what they do before a debugger activates the module. Here
//! they store then too: by its documentation, ch32fun's first print without a
//! debugger waits until a timeout, which it only does if its flag stays.
// TODO: measure on hardware what they do without a debugger, what a write
// narrower than a word does, and which resets clear them.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers of tables 6-2 and 6-3.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "DATA0", offset: 0x00, reset: Some(0) },
    ModelledRegister { name: "DATA1", offset: 0x04, reset: Some(0) },
];

/// Add the debug module.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let base = description.base;
    let last = base + description.size - 1;
    cx.builder.peripheral(&description.name, base, last, Regs { base, data: [Some(0); 2] });
}

struct Regs {
    base: u32,
    /// DATA0 and DATA1. After a reset other than a power-on reset, what they
    /// have is not known until a write.
    data: [Option<u32>; 2],
}

impl Regs {
    /// The register at `addr`, and the bit of it that the address starts at.
    fn place(&self, addr: u32) -> (usize, u32) {
        let offset = addr - self.base;
        ((offset / 4) as usize, offset % 4 * 8)
    }
}

impl MemoryMapped for Regs {
    /// Reads take bytes too, which ch32fun has its handle_debug_input() do.
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let (register, shift) = self.place(addr);
        let what = ["DATA0 after a reset", "DATA1 after a reset"][register];
        let value = self.data[register].ok_or(PeripheralFault::Undefined { what })?;
        Ok(value >> shift & u32::MAX >> (32 - 8 * size.bytes()))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if size != Size::Word {
            let what = "a write narrower than a word to the debug module's data registers";
            return Err(PeripheralFault::Unmodelled { what });
        }
        self.data[self.place(addr).0] = Some(value);
        Ok(())
    }
}

impl Peripheral for Regs {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    fn reset(&mut self, cause: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.data = [(cause == Reset::PowerOn).then_some(0); 2];
        Ok(())
    }
}

#[cfg(test)]
mod tests;
