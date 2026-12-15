//! The SIO, the single-cycle IO block: RP2040 datasheet section 2.3.1.
//!
//! Only CPUID is modelled. The chip has one processor here, core 0, so
//! CPUID reads 0. On the chip, core 1 sleeps in the boot ROM until core 0
//! wakes it through the SIO's FIFOs, which have no model.

use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};

const CPUID: u32 = 0x000;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[Modelled { name: "CPUID", offset: CPUID, reset: None }];

#[derive(Default)]
pub(crate) struct Sio;

impl Block for Sio {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            // "Value is 0 when read from processor core 0" (table 18).
            CPUID => Ok(0),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        let _ = value;
        match offset {
            // Read-only in table 18, which does not say what a write does.
            CPUID => Err(Refused::Unmodelled("a write to the read-only CPUID")),
            _ => Err(Refused::NoModel),
        }
    }

    fn reset(&mut self) {}
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::Fault;
    use microsim_core::peripheral::Size;

    use crate::rp2040;

    const SIO: u32 = 0xD000_0000;

    fn chip() -> Standalone {
        rp2040::standalone(&crate::tests::rom()).unwrap()
    }

    /// RP2040-datasheet build 4c5ccacb2c2f table 18: CPUID, at offset 0,
    /// reads 0 "from processor core 0".
    #[test]
    fn cpuid_reads_0_on_the_only_core() {
        assert_eq!(chip().read(SIO, Size::Word), Ok(0));
    }

    /// Table 18 has CPUID as read-only and does not say what a write does.
    #[test]
    fn a_write_to_cpuid_is_not_modelled() {
        assert_eq!(
            chip().write(SIO, Size::Word, 1),
            Err(Fault::UnmodelledIn {
                peripheral: "SIO".into(),
                what: "a write to the read-only CPUID"
            })
        );
    }
}
