//! The three General Purpose I/O Registers, GPIOR0 to GPIOR2.
//!
//! DS40002061B section 8.5.1: they "can be used for storing any
//! information". Plain storage is the whole model.

use super::Fault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Size};

const GPIOR0: u16 = 0x3E;
const GPIOR1: u16 = 0x4A;
const GPIOR2: u16 = 0x4B;

#[derive(Default)]
pub struct Gpior {
    regs: [u8; 3],
}

impl Gpior {
    /// The data-space addresses of the registers.
    pub const RANGES: [(u16, u16); 2] = [(GPIOR0, GPIOR0), (GPIOR1, GPIOR2)];

    fn reg(&mut self, addr: u32) -> &mut u8 {
        match addr as u16 {
            GPIOR0 => &mut self.regs[0],
            GPIOR1 => &mut self.regs[1],
            GPIOR2 => &mut self.regs[2],
            _ => unreachable!("not a GPIOR: {addr:#x}"),
        }
    }
}

impl MemoryMapped for Gpior {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(*self.reg(addr)))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, _: &mut BusCx) -> Result<(), Fault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        *self.reg(addr) = value as u8;
        Ok(())
    }
}

impl Peripheral for Gpior {
    fn poll(&mut self, _: &mut BusCx) {}
}
