//! The interrupt of the core's floating-point unit, which has no registers.
//!
//! 4413_417 v1.11 section 4.1.1: exceptions of the FPU, "e.g. overflow or
//! underflow", trigger the interrupt, and "to clear the IRQ (interrupt request)
//! line when an exception has occurred, the relevant exception bit within the
//! floating-point status and control register (FPSCR) needs to be cleared".
//! 4413_679 v1.4 section 3.7 has all six bits do so, as its workaround for a
//! wake by this interrupt clears 0x9F, and says that the peripheral has no
//! registers to enable or disable the interrupt.

use microsim_arm::fp_flags::{FLAGS, FP_FLAGS};
use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Signal, Size};

use crate::unmodelled::Registers;

/// The interrupt of the FPU, requested while one of FPSCR's exception flags is
/// set.
pub(crate) struct Fpu {
    /// Its block, which is empty.
    registers: Registers,
    irq: u32,
    /// FPSCR's flags, as the core told them.
    flags: u32,
}

impl Fpu {
    pub fn new(registers: Registers, irq: u32) -> Fpu {
        Fpu { registers, irq, flags: 0 }
    }
}

impl MemoryMapped for Fpu {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(self.registers.no_model(addr))
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(self.registers.no_model(addr))
    }
}

impl Peripheral for Fpu {
    fn poll(&mut self, _: &mut BusCx) {}

    fn interrupts(&self, _: u64) -> u64 {
        if self.flags & FLAGS == 0 { 0 } else { 1 << self.irq }
    }

    /// The core tells FPSCR's flags.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal.number != FP_FLAGS {
            let what = "a signal to the FPU's interrupt other than FPSCR's flags";
            return Err(PeripheralFault::Unmodelled { what });
        }
        self.flags = signal.data[0];
        Ok(())
    }

    /// The core clears FPSCR in a reset.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.flags = 0;
        Ok(())
    }
}
