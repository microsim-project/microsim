//! The three General Purpose I/O Registers, GPIOR0 to GPIOR2.
//!
//! DS40002061B section 8.5.1: they "can be used for storing any
//! information". Plain storage is the whole model.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::layout::{Layout, ModelledRegister};

const GPIOR0: u16 = 0x3E;
const GPIOR1: u16 = 0x4A;
const GPIOR2: u16 = 0x4B;

/// The registers, as on the ATmega328P by default.
#[derive(Default)]
pub struct Gpior {
    regs: [u8; 3],
    layout: Layout,
}

impl Gpior {
    /// The registers the model implements.
    pub const REGISTERS: [ModelledRegister; 3] = [
        ModelledRegister { name: "GPIOR0", bytes: &[GPIOR0], reset: Some(0) },
        ModelledRegister { name: "GPIOR1", bytes: &[GPIOR1], reset: Some(0) },
        ModelledRegister { name: "GPIOR2", bytes: &[GPIOR2], reset: Some(0) },
    ];

    /// The registers where a device has them.
    pub fn placed(layout: Layout) -> Self {
        Gpior { regs: [0; 3], layout }
    }

    fn reg(&mut self, addr: u32) -> &mut u8 {
        match self.layout.model(addr as u16) {
            GPIOR0 => &mut self.regs[0],
            GPIOR1 => &mut self.regs[1],
            GPIOR2 => &mut self.regs[2],
            _ => unreachable!("not a GPIOR: {addr:#x}"),
        }
    }
}

impl MemoryMapped for Gpior {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Ok(u32::from(*self.reg(addr)))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        *self.reg(addr) = value as u8;
        Ok(())
    }
}

impl Peripheral for Gpior {
    fn poll(&mut self, _: &mut BusCx) {}

    /// DS40002061B sections 8.6.4 to 8.6.6: each initial value is 0.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.regs = [0; 3];
        Ok(())
    }
}
