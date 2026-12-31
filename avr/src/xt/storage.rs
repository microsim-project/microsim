//! Registers that hold what is written to them, for the core or for other
//! peripherals to read: the general purpose I/O registers and the port
//! multiplexer.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::description::ModelledRegister;

/// The general purpose I/O registers, which do nothing. DS40002204A section
/// 6.8.
pub const GPIOR: &[ModelledRegister] = &[
    ModelledRegister { name: "GPIOR0", offset: 0, reset: Some(0) },
    ModelledRegister { name: "GPIOR1", offset: 1, reset: Some(0) },
    ModelledRegister { name: "GPIOR2", offset: 2, reset: Some(0) },
    ModelledRegister { name: "GPIOR3", offset: 3, reset: Some(0) },
];

/// The port multiplexer, which says which pins a peripheral has. DS40002204A
/// section 15.2.
pub const PORTMUX: &[ModelledRegister] = &[
    ModelledRegister { name: "CTRLA", offset: 0, reset: Some(0) },
    ModelledRegister { name: "CTRLB", offset: 1, reset: Some(0) },
    ModelledRegister { name: "CTRLC", offset: 2, reset: Some(0) },
    ModelledRegister { name: "CTRLD", offset: 3, reset: Some(0) },
];

/// EVOUT0 to EVOUT2 of PORTMUX.CTRLA, which put an event channel on a pin.
/// DS40002204A section 15.3.1.
const EVOUT: u8 = 0b111;

/// Registers that hold what is written to them.
#[derive(Clone, Debug)]
pub struct Storage {
    base: u32,
    /// The bits of each register that there are. The others read as 0.
    bits: &'static [u8],
    /// Those of the first register that nothing models yet, and what they do.
    unmodelled: Option<(u8, &'static str)>,
    values: Vec<u8>,
}

impl Storage {
    /// GPIOR0 to GPIOR3, from `base`.
    pub fn gpior(base: u16) -> Storage {
        Storage::new(base, &[0xFF; 4], None)
    }

    /// The port multiplexer at `base`. DS40002204A sections 15.3.1 to 15.3.4.
    pub fn portmux(base: u16) -> Storage {
        let event_output = "an event output on a pin (PORTMUX.CTRLA.EVOUTn)";
        Storage::new(base, &[0x37, 0x15, 0x3F, 0x03], Some((EVOUT, event_output)))
    }

    fn new(base: u16, bits: &'static [u8], unmodelled: Option<(u8, &'static str)>) -> Storage {
        Storage { base: base.into(), bits, unmodelled, values: vec![0; bits.len()] }
    }
}

impl MemoryMapped for Storage {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.values[(addr - self.base) as usize].into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = (addr - self.base) as usize;
        let value = value as u8 & self.bits[register];
        if let Some((bits, what)) = self.unmodelled
            && register == 0
            && value & bits != 0
        {
            return Err(PeripheralFault::Unmodelled { what });
        }
        self.values[register] = value;
        Ok(())
    }
}

impl Peripheral for Storage {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.values.fill(0);
        Ok(())
    }
}
