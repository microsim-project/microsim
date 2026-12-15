//! The system configuration block: RP2040 datasheet section 2.21.
//!
//! Only the NMI masks, PROC0_NMI_MASK and PROC1_NMI_MASK, are modelled,
//! and only with every bit clear, as after reset. Routing an interrupt to
//! the NMI (section 2.3.2) is a fault.

use microsim_core::Fault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Size};

use crate::bus::{Modelled, Names};

const PROC0_NMI_MASK: u32 = 0x000;
const PROC1_NMI_MASK: u32 = 0x004;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "PROC0_NMI_MASK", offset: PROC0_NMI_MASK, reset: Some(0) },
    Modelled { name: "PROC1_NMI_MASK", offset: PROC1_NMI_MASK, reset: Some(0) },
];

pub(crate) struct Syscfg {
    base: u32,
    names: Names,
}

impl Syscfg {
    pub(crate) fn new(base: u32, names: Names) -> Self {
        Syscfg { base, names }
    }
}

impl MemoryMapped for Syscfg {
    fn read(&mut self, address: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
        match address - self.base {
            // No interrupt is routed to the NMI, as a write of anything
            // else is refused.
            PROC0_NMI_MASK | PROC1_NMI_MASK => Ok(0),
            _ => Err(self.names.no_model(address)),
        }
    }

    fn write(&mut self, address: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), Fault> {
        match address - self.base {
            PROC0_NMI_MASK | PROC1_NMI_MASK if value == 0 => Ok(()),
            PROC0_NMI_MASK | PROC1_NMI_MASK => {
                Err(self.names.unmodelled("an interrupt routed to the NMI (PROC0_NMI_MASK)"))
            }
            _ => Err(self.names.no_model(address)),
        }
    }
}

impl Peripheral for Syscfg {
    fn poll(&mut self, _: &mut BusCx) {}
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::Fault;
    use microsim_core::peripheral::Size;

    use crate::rp2040;

    const PROC0_NMI_MASK: u32 = 0x4000_4000;
    const PROC1_NMI_MASK: u32 = 0x4000_4004;

    fn chip() -> Standalone {
        rp2040::standalone(&crate::tests::rom()).unwrap()
    }

    /// RP2040-datasheet build 4c5ccacb2c2f tables 362 and 363: the NMI
    /// masks, at offsets 0x000 and 0x004, reset to 0. The boot ROM clears
    /// both.
    #[test]
    fn no_interrupt_is_routed_to_the_nmi_after_reset() {
        let mut chip = chip();
        for mask in [PROC0_NMI_MASK, PROC1_NMI_MASK] {
            assert_eq!(chip.read(mask, Size::Word), Ok(0));
            assert_eq!(chip.write(mask, Size::Word, 0), Ok(()));
            assert_eq!(chip.read(mask, Size::Word), Ok(0));
        }
    }

    /// Section 2.3.2: "each core's NMI is asserted if a system interrupt
    /// is asserted and the corresponding NMI mask bit is set for that
    /// core". That has no model.
    #[test]
    fn routing_an_interrupt_to_the_nmi_is_not_modelled() {
        for mask in [PROC0_NMI_MASK, PROC1_NMI_MASK] {
            assert_eq!(
                chip().write(mask, Size::Word, 1 << 20),
                Err(Fault::UnmodelledIn {
                    peripheral: "SYSCFG".into(),
                    what: "an interrupt routed to the NMI (PROC0_NMI_MASK)"
                })
            );
        }
    }
}
