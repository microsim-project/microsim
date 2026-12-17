//! The global configuration register, CFG_GCR. RM0016 rev 14, section
//! 1.3.
//!
//! AL, the activation level, decides what IRET does in an interrupt that
//! woke the core: the core reads it before each step, see [`crate::chip`].
//! SWD disables SWIM, which frees its pin for the GPIO port: the ports
//! take it from what the peripherals share. Giving the pin back to SWIM by
//! clearing SWD again is not modelled, and faults.
//!
//! The register only holds a value: nothing happens over time.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::description::ModelledRegister;
use crate::shared::Shared;

/// The register the model implements. RM0016 rev 14, table 3.
pub const REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "GCR", offset: 0, reset: Some(0x00) }];

/// AL, the activation level. RM0016 rev 14, section 1.3.3.
const AL: u8 = 1 << 1;
/// SWD, SWIM disable. RM0016 rev 14, section 1.3.3.
const SWD: u8 = 1 << 0;

/// The global configuration register.
#[derive(Clone, Debug, Default)]
pub struct Cfg {
    gcr: u8,
}

impl Cfg {
    /// The register as after reset, 0x00.
    pub fn new() -> Cfg {
        Cfg::default()
    }

    /// The AL bit: IRET from an interrupt that woke the core goes back to
    /// sleep.
    pub fn al(&self) -> bool {
        self.gcr & AL != 0
    }

    /// The SWD bit: SWIM is disabled.
    pub fn swd(&self) -> bool {
        self.gcr & SWD != 0
    }
}

/// An access wider than a byte.
const WIDE: PeripheralFault =
    PeripheralFault::Unmodelled { what: "an access to CFG_GCR wider than a byte" };

impl MemoryMapped for Cfg {
    fn read(&mut self, _: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        if size != Size::Byte {
            return Err(WIDE);
        }
        Ok(self.gcr.into())
    }

    /// Bits 7:2 are reserved, RM0016 rev 14, section 1.3.3: setting one
    /// faults.
    fn write(
        &mut self,
        _: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if size != Size::Byte {
            return Err(WIDE);
        }
        let value = value as u8;
        if value & !(AL | SWD) != 0 {
            return Err(PeripheralFault::Unmodelled { what: "setting a reserved bit of CFG_GCR" });
        }
        match (self.swd(), value & SWD != 0) {
            (false, true) => cx.shared_mut::<Shared>().swim_disabled = true,
            (true, false) => {
                return Err(PeripheralFault::Unmodelled {
                    what: "giving the SWIM pin back to SWIM (clearing CFG_GCR.SWD)",
                });
            }
            _ => {}
        }
        self.gcr = value;
        Ok(())
    }
}

impl Peripheral for Cfg {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.gcr = 0;
        Ok(())
    }
}
