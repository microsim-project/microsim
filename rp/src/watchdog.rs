//! The watchdog: RP2040 datasheet section 4.7.
//!
//! The scratch registers, SCRATCH0 to SCRATCH7, hold what is written to
//! them. The boot ROM looks in the last four for a magic number that
//! sends it to code elsewhere, and finds none after power-on.
//!
//! TICK sets up the tick generator, which divides `clk_ref` down "to
//! generate a tick (nominally 1 μs)" (section 4.7.2) for the watchdog and
//! the timer. The register holds its setting. Nothing counts the ticks
//! yet, as the watchdog's counter and the timer have no model. A read of
//! TICK is a fault, as its COUNT field is the generator's running count.

use microsim_core::peripheral::{BusCx, Reset};

use crate::bus::{Block, Modelled, Refused};

/// SCRATCH0. The others follow, four bytes apart (table 566).
const SCRATCH0: u32 = 0x00C;

const TICK: u32 = 0x02C;

/// TICK (table 571): ENABLE, "start / stop tick generation", in bit 9,
/// and CYCLES, the "Total number of clk_tick cycles before the next
/// tick", in bits 8 to 0. The other fields are read-only.
const TICK_ENABLE: u32 = 1 << 9;
const TICK_CYCLES: u32 = 0x1FF;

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
    // A read is a fault.
    Modelled { name: "TICK", offset: TICK, reset: None },
];

pub(crate) struct Watchdog {
    scratch: [u32; 8],
    /// ENABLE and CYCLES of TICK.
    tick: u32,
}

impl Default for Watchdog {
    fn default() -> Self {
        Watchdog { scratch: [0; 8], tick: TICK_ENABLE }
    }
}

impl Watchdog {
    fn scratch(&mut self, offset: u32) -> Result<&mut u32, Refused> {
        let register = offset.checked_sub(SCRATCH0).ok_or(Refused::NoModel)? / 4;
        self.scratch.get_mut(register as usize).ok_or(Refused::NoModel)
    }
}

impl Block for Watchdog {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        if offset == TICK {
            return Err(Refused::Unmodelled("a read of TICK, whose COUNT is the running count"));
        }
        Ok(*self.scratch(offset)?)
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        if offset == TICK {
            self.tick = value & (TICK_ENABLE | TICK_CYCLES);
            return Ok(());
        }
        *self.scratch(offset)? = value;
        Ok(())
    }

    // The reset controller cannot reset the watchdog (table 203).
    fn reset(&mut self) {}

    /// The scratch registers keep their values, and the tick generator
    /// is as after reset.
    fn chip_reset(&mut self, _: Reset, _: &mut BusCx) {
        self.tick = TICK_ENABLE;
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::Fault;
    use microsim_core::peripheral::Size;

    const WATCHDOG: u32 = 0x4005_8000;

    /// A scratch register holds what is written to it.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 570: SCRATCH0 to SCRATCH7, at offsets 0x00c to
    /// 0x028, can be read and written and reset to 0.
    #[test]
    fn a_scratch_register_holds_what_is_written() {
        let mut chip = crate::tests::chip();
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

    /// The tick generator takes the setting written to TICK.
    ///
    /// Table 571: ENABLE is bit 9 of TICK, at offset 0x02c, and CYCLES bits 8 to 0. Section 4.7.2:
    /// the tick is "nominally 1 μs", so with clk_ref from a 12 MHz crystal it takes 12 cycles.
    #[test]
    fn the_tick_generator_takes_its_setting() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.write(WATCHDOG + 0x2C, Size::Word, 1 << 9 | 12), Ok(()));
    }

    /// A read of TICK is a fault, as nothing counts its ticks.
    ///
    /// Table 571: COUNT, bits 19 to 11 of TICK, is "the remaining number clk_tick cycles before the
    /// next tick is generated", and RUNNING is bit 10. Their reset values are "undef".
    #[test]
    fn the_tick_generators_running_count_is_not_modelled() {
        let mut chip = crate::tests::chip();
        let what = "a read of TICK, whose COUNT is the running count";
        assert_eq!(
            chip.read(WATCHDOG + 0x2C, Size::Word),
            Err(Fault::UnmodelledIn { peripheral: "WATCHDOG".into(), what })
        );
    }

    /// A read of CTRL, LOAD or REASON is a fault naming the register.
    ///
    /// Table 566 has CTRL, LOAD and REASON at offsets 0x000 to 0x008, before the scratch registers.
    #[test]
    fn the_watchdogs_own_registers_have_no_model() {
        let mut chip = crate::tests::chip();
        for (offset, name) in [(0x00, "CTRL"), (0x04, "LOAD"), (0x08, "REASON")] {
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
