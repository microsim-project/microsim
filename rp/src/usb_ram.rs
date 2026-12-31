//! The RAM of the RP2350's USB controller, which has no model itself: RP2350
//! datasheet section 12.7.
//!
//! "When the controller is disabled, all 4 kB of DPRAM is available" for data.
//! The boot ROM has its work space there. An access takes the core one cycle,
//! where on the chip "Reads complete in two cycles".

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::Shared;

pub(crate) struct UsbRam {
    start: u32,
    ram: Vec<u8>,
    /// The bit of the USB controller in RESETS, as a mask.
    reset: u32,
}

impl UsbRam {
    /// The RAM of `size` bytes from `start` on.
    pub(crate) fn new(start: u32, size: u32, reset: u32) -> UsbRam {
        UsbRam { start, ram: vec![0; size as usize], reset }
    }

    /// The bytes at `address`. "Before accessing the DPRAM, you must take the
    /// USB controller out of reset."
    fn bytes(
        &mut self,
        address: u32,
        size: Size,
        cx: &BusCx,
    ) -> Result<&mut [u8], PeripheralFault> {
        if cx.shared::<Shared>().held & self.reset != 0 {
            let what = "an access to the USB controller's RAM while RESETS holds it in reset";
            return Err(PeripheralFault::Unmodelled { what });
        }
        let at = (address - self.start) as usize;
        Ok(&mut self.ram[at..at + size.bytes() as usize])
    }
}

impl MemoryMapped for UsbRam {
    fn read(&mut self, address: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let bytes = self.bytes(address, size, cx)?.iter().rev();
        Ok(bytes.fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }

    fn write(
        &mut self,
        address: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        for (byte, value) in self.bytes(address, size, cx)?.iter_mut().zip(value.to_le_bytes()) {
            *byte = value;
        }
        Ok(())
    }
}

impl Peripheral for UsbRam {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// It keeps what it holds, but for a loss of power.
    fn reset(&mut self, cause: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if cause == Reset::PowerOn {
            self.ram.fill(0);
        }
        Ok(())
    }
}
