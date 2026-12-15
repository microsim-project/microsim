//! The watchdog: RP2040 datasheet section 4.7.
//!
//! Only the scratch registers, SCRATCH0 to SCRATCH7, are modelled: they
//! hold what is written to them. The boot ROM looks in the last four for
//! a magic number that sends it to code elsewhere, and finds none after
//! power-on. The watchdog itself, and its tick generator, have no model.

use microsim_core::peripheral::BusCx;

use crate::bus::{Block, Modelled, Refused};

/// SCRATCH0. The others follow, four bytes apart (table 566).
const SCRATCH0: u32 = 0x00C;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "SCRATCH0", offset: SCRATCH0, reset: Some(0) },
    Modelled { name: "SCRATCH1", offset: SCRATCH0 + 4, reset: Some(0) },
    Modelled { name: "SCRATCH2", offset: SCRATCH0 + 8, reset: Some(0) },
    Modelled { name: "SCRATCH3", offset: SCRATCH0 + 12, reset: Some(0) },
    Modelled { name: "SCRATCH4", offset: SCRATCH0 + 16, reset: Some(0) },
    Modelled { name: "SCRATCH5", offset: SCRATCH0 + 20, reset: Some(0) },
    Modelled { name: "SCRATCH6", offset: SCRATCH0 + 24, reset: Some(0) },
    Modelled { name: "SCRATCH7", offset: SCRATCH0 + 28, reset: Some(0) },
];

#[derive(Default)]
pub(crate) struct Watchdog {
    scratch: [u32; 8],
}

impl Watchdog {
    fn scratch(&mut self, offset: u32) -> Result<&mut u32, Refused> {
        let register = offset.checked_sub(SCRATCH0).ok_or(Refused::NoModel)? / 4;
        self.scratch.get_mut(register as usize).ok_or(Refused::NoModel)
    }
}

impl Block for Watchdog {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        Ok(*self.scratch(offset)?)
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        *self.scratch(offset)? = value;
        Ok(())
    }

    // The reset controller cannot reset the watchdog (table 203).
    fn reset(&mut self) {}
}

#[cfg(test)]
mod tests {
    use microsim_core::Fault;
    use microsim_core::peripheral::Size;

    use crate::rp2040;

    const WATCHDOG: u32 = 0x4005_8000;

    /// RP2040-datasheet build 4c5ccacb2c2f table 570: SCRATCH0 to SCRATCH7,
    /// at offsets 0x00c to 0x028, can be read and written and reset to 0.
    #[test]
    fn a_scratch_register_holds_what_is_written() {
        let mut chip = rp2040::standalone(&crate::tests::rom()).unwrap();
        for register in 0..8 {
            let address = WATCHDOG + 0x0C + 4 * register;
            assert_eq!(chip.read(address, Size::Word), Ok(0), "SCRATCH{register}");
            chip.write(address, Size::Word, 0xB007_C0D3 + register).unwrap();
        }
        for register in 0..8 {
            let address = WATCHDOG + 0x0C + 4 * register;
            assert_eq!(chip.read(address, Size::Word), Ok(0xB007_C0D3 + register));
        }
    }

    /// Table 566 has REASON before the scratch registers and TICK after
    /// them.
    #[test]
    fn the_registers_around_the_scratch_registers_have_no_model() {
        let mut chip = rp2040::standalone(&crate::tests::rom()).unwrap();
        for (offset, name) in [(0x08, "REASON"), (0x2C, "TICK")] {
            assert_eq!(
                chip.read(WATCHDOG + offset, Size::Word),
                Err(Fault::NoModel {
                    peripheral: "WATCHDOG".into(),
                    register: Some(name.into()),
                    offset
                })
            );
        }
    }
}
