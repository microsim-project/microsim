//! The registers that Raspberry Pi adds to the private peripheral bus of the
//! RP2350's Cortex-M33, the EPPB: RP2350 datasheet section 3.7.5.1.
//!
//! NMI_MASK0 and NMI_MASK1 have a model. SLEEPCTRL has none, and is a fault.
//!
//! "These addresses are only accessible to Arm processors: RISC-V processors
//! will return a bus fault" (section 2.2.7).

use std::sync::Arc;

use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};
use crate::processor::{Architecture, Socket};

const NMI_MASK0: u32 = 0x0;
const NMI_MASK1: u32 = 0x4;

/// The bits of NMI_MASK1, for IRQ 32 to 51 (table 370).
const MASK1_BITS: u32 = 0xF_FFFF;

/// How many bytes the registers take. What is after them belongs to the
/// processor's other private peripherals, if to anything.
pub(crate) const SIZE: u32 = 0xC;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "NMI_MASK0", offset: NMI_MASK0, reset: Some(0) },
    Modelled { name: "NMI_MASK1", offset: NMI_MASK1, reset: Some(0) },
];

/// The registers of both cores, of which each reaches its own. What they hold
/// is in the socket, as the processor's reset clears them.
pub(crate) struct Eppb(pub(crate) Arc<Socket>);

impl Eppb {
    fn check(&self, core: usize) -> Result<(), Refused> {
        match self.0.architecture(core) {
            Architecture::Arm => Ok(()),
            Architecture::RiscV => Err(Refused::BusError),
        }
    }
}

impl Block for Eppb {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        self.check(cx.core())?;
        let mask = self.0.nmi_mask(cx.core());
        match offset {
            NMI_MASK0 => Ok(mask as u32),
            NMI_MASK1 => Ok((mask >> 32) as u32),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        self.check(cx.core())?;
        let mask = self.0.nmi_mask(cx.core());
        let mask = match offset {
            NMI_MASK0 => mask >> 32 << 32 | u64::from(value),
            NMI_MASK1 => mask & 0xFFFF_FFFF | u64::from(value & MASK1_BITS) << 32,
            _ => return Err(Refused::NoModel),
        };
        self.0.nmi_mask_set(cx.core(), mask);
        Ok(())
    }

    /// The processor's reset clears the masks.
    fn reset(&mut self) {}
}
