//! The power-on state machine: RP2040 datasheet section 2.13.
//!
//! The machine takes the chip's blocks out of reset one after the other
//! at power-on, the processors last. Its registers "can be used to
//! override and see the status of the power-on state machine", which
//! "allows hardware blocks in the power-on state machine to be reset by
//! software" (section 2.13.3). The chip here starts with the sequence
//! over.
//!
//! One override is modelled, the one that firmware uses to reset the SIO
//! at start-up: FRCE_OFF with SIO, and with or without PROC1, while
//! FRCE_ON has PROC0. The SIO's registers then return to their reset
//! values, which releases its spinlocks. Processor 1 has no model, so its reset
//! does nothing here.
//!
//! The datasheet does not say how the overrides combine. The model takes
//! Raspberry Pi's word as embassy-rp's start-up code quotes it: a block
//! is in reset if its FRCE_OFF bit is set, or if the block before it in
//! the sequence is in reset and its own FRCE_ON bit is clear. So FRCE_ON
//! for PROC0 keeps the processor that runs the firmware out of the reset
//! of the SIO before it. Without it the processor would reset itself,
//! which has no model, like forcing off any other block.
//!
//! WDSEL has no model, as the watchdog's reset has none.

use microsim_core::peripheral::BusCx;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const FRCE_ON: u32 = 0x000;
const FRCE_OFF: u32 = 0x004;
const DONE: u32 = 0x00C;

/// The blocks of tables 198 to 201, one bit each, in the order of the
/// sequence.
const BLOCKS: u32 = 0x1_FFFF;
const SIO: u32 = 1 << 14;
const PROC1: u32 = 1 << 16;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "FRCE_ON", offset: FRCE_ON, reset: Some(0) },
    Modelled { name: "FRCE_OFF", offset: FRCE_OFF, reset: Some(0) },
    // Table 201 has a reset value of 0, which is the value before the
    // sequence has run.
    Modelled { name: "DONE", offset: DONE, reset: None },
];

#[derive(Default)]
pub(crate) struct Psm {
    on: u32,
    off: u32,
}

impl Psm {
    /// The blocks that would be in reset with these overrides.
    fn in_reset(on: u32, off: u32) -> u32 {
        let mut held = 0;
        for block in 0..17 {
            let bit = 1 << block;
            let before = block > 0 && held & bit >> 1 != 0;
            if off & bit != 0 || before && on & bit == 0 {
                held |= bit;
            }
        }
        held
    }

    /// Put the overrides in place, if the model has what they do.
    fn force(&mut self, on: u32, off: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let (on, off) = (on & BLOCKS, off & BLOCKS);
        let held = Psm::in_reset(on, off);
        if held & !(SIO | PROC1) != 0 {
            return Err(Refused::Unmodelled("a reset of a block other than the SIO and PROC1"));
        }
        (self.on, self.off) = (on, off);
        let shared = cx.shared_mut::<Shared>();
        shared.sio_held = held & SIO != 0;
        if shared.sio_held {
            shared.sio_resets += 1;
            // The SIO's output and output enable registers are 0 after
            // reset.
            for pad in shared.qspi.iter_mut().chain(&mut shared.bank0) {
                (pad.out, pad.oe) = (false, false);
            }
            Shared::settle(cx);
        }
        Ok(())
    }
}

impl Block for Psm {
    fn read(&mut self, offset: u32, _: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            FRCE_ON => Ok(self.on),
            FRCE_OFF => Ok(self.off),
            DONE => Ok(BLOCKS & !Psm::in_reset(self.on, self.off)),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            FRCE_ON => self.force(value, self.off, cx),
            FRCE_OFF => self.force(self.on, value, cx),
            // Read-only in table 201, which does not say what a write does.
            DONE => Err(Refused::Unmodelled("a write to the read-only DONE")),
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the power-on state machine.
    fn reset(&mut self) {}

    fn chip_reset(&mut self, _: microsim_core::peripheral::Reset, _: &mut BusCx) {
        *self = Psm::default();
    }
}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::Size;
    use microsim_core::sim::net::Level;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use super::{PROC1, SIO};
    use crate::tests::{chip, in_u1, release};

    const PSM: u32 = 0x4001_0000;
    const PROC0: u32 = 1 << 15;
    const FRCE_ON: u32 = PSM;
    const FRCE_OFF: u32 = PSM + 0x4;
    const WDSEL: u32 = PSM + 0x8;
    const DONE: u32 = PSM + 0xC;
    const GPIO_OUT: u32 = 0xD000_0010;
    const GPIO_OE: u32 = 0xD000_0020;
    const GPIO_HI_OUT: u32 = 0xD000_0030;
    const GPIO_HI_OE: u32 = 0xD000_0040;

    fn unmodelled(peripheral: &str, what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: peripheral.into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// After power-on every block is done, and no block is forced on or off.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 198, 199 and 201: FRCE_ON,
    /// FRCE_OFF and DONE have a bit for each of 17 blocks, bits 16 to 0, and
    /// bits 31 to 17 are reserved. DONE "Indicates the peripheral's registers
    /// are ready to access", which after the power-on sequence of section 2.13.
    /// 2 all are.
    #[test]
    fn after_power_on_every_block_is_done_and_nothing_is_forced() {
        let mut chip = chip();
        assert_eq!(chip.read(FRCE_ON, Size::Word), Ok(0));
        assert_eq!(chip.read(FRCE_OFF, Size::Word), Ok(0));
        assert_eq!(chip.read(DONE, Size::Word), Ok(0x1_FFFF));
        chip.write(FRCE_ON, Size::Word, 0xFFFF_FFFF).unwrap();
        assert_eq!(chip.read(FRCE_ON, Size::Word), Ok(0x1_FFFF));
    }

    /// Forcing the SIO off while processor 0 is forced on returns the SIO to
    /// its reset values.
    ///
    /// Table 199: FRCE_OFF is "Force into reset (i.e. power it off)", and table
    /// 198: FRCE_ON is "Force block out of reset". Tables 21, 25, 29, 33 and
    /// 40: the SIO's output and output enable registers and SPINLOCK_ST reset
    /// to 0.
    ///
    /// That a block follows the one before it into reset unless it is forced on
    /// is Raspberry Pi's word, see the model.
    #[test]
    fn forcing_the_sio_off_resets_it_while_processor_0_is_forced_on() {
        let mut chip = chip();
        release(&mut chip, "IO_QSPI");
        release(&mut chip, "PADS_QSPI");
        // QSPI_SD3 gets the SIO as its function, and drives high.
        chip.write(0x4001_8000 + 0x2C, Size::Word, 5).unwrap();
        chip.write(GPIO_HI_OUT, Size::Word, 1 << 5).unwrap();
        chip.write(GPIO_HI_OE, Size::Word, 1 << 5).unwrap();
        chip.write(GPIO_OUT, Size::Word, 1 << 25).unwrap();
        chip.write(GPIO_OE, Size::Word, 1 << 25).unwrap();
        let sd3 = chip.pad("QSPI_SD3").unwrap();
        chip.run(2).unwrap();
        assert_eq!(chip.nets().level(sd3), Level::High);

        // A spinlock is claimed.
        assert_eq!(chip.read(0xD000_017C, Size::Word), Ok(1 << 31));

        chip.write(FRCE_ON, Size::Word, PROC0).unwrap();
        chip.write(FRCE_OFF, Size::Word, SIO | PROC1).unwrap();
        assert_eq!(chip.read(FRCE_OFF, Size::Word), Ok(SIO | PROC1));
        assert_eq!(chip.read(DONE, Size::Word), Ok(0x1_FFFF & !(SIO | PROC1)));
        let held =
            unmodelled("SIO", "an access while the power-on state machine holds it in reset");
        assert_eq!(chip.read(GPIO_HI_OUT, Size::Word), Err(held));
        chip.write(FRCE_OFF, Size::Word, 0).unwrap();
        chip.write(FRCE_ON, Size::Word, 0).unwrap();
        assert_eq!(chip.read(DONE, Size::Word), Ok(0x1_FFFF));
        assert_eq!(chip.read(GPIO_HI_OUT, Size::Word), Ok(0));
        assert_eq!(chip.read(GPIO_HI_OE, Size::Word), Ok(0));
        assert_eq!(chip.read(GPIO_OUT, Size::Word), Ok(0));
        assert_eq!(chip.read(GPIO_OE, Size::Word), Ok(0));
        assert_eq!(chip.read(0xD000_005C, Size::Word), Ok(0));
        chip.run(2).unwrap();
        // Nothing drives the pin any more, and its pad has no pull.
        assert_eq!(chip.nets().level(sd3), Level::Floating);
    }

    /// Forcing off any block but the SIO and processor 1, or the SIO without
    /// processor 0 forced on, is a fault.
    ///
    /// Section 2.13.4 says of a block that WDSEL selects: "every peripheral
    /// after it in the power-on sequence will also be reset because the
    /// rst_done of the selected peripheral will be deasserted". The model takes
    /// FRCE_OFF to act the same. With the SIO off and nothing forced
    /// on, that is the processor that runs the firmware.
    #[test]
    fn a_reset_that_takes_more_than_the_sio_and_processor_1_is_not_modelled() {
        let what = "a reset of a block other than the SIO and PROC1";
        let mut chip = chip();
        assert_eq!(chip.write(FRCE_OFF, Size::Word, SIO), Err(unmodelled("PSM", what)));
        assert_eq!(chip.write(FRCE_OFF, Size::Word, 1 << 12), Err(unmodelled("PSM", what)));
        assert_eq!(chip.read(FRCE_OFF, Size::Word), Ok(0));
        // Processor 1 has no model, so its reset alone changes nothing.
        chip.write(FRCE_OFF, Size::Word, PROC1).unwrap();
        assert_eq!(chip.read(DONE, Size::Word), Ok(0xFFFF));
    }

    /// A read of WDSEL and a write to DONE are faults.
    ///
    /// Table 200 has WDSEL at offset 0x008, and table 201 has DONE as
    /// read-only.
    #[test]
    fn the_watchdog_selection_has_no_model_and_done_cannot_be_written() {
        let mut chip = chip();
        let register = Some("WDSEL".into());
        assert_eq!(
            chip.read(WDSEL, Size::Word),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "PSM".into(),
                fault: PeripheralFault::NoModel { register, offset: 8 }
            }))
        );
        assert_eq!(
            chip.write(DONE, Size::Word, 0),
            Err(unmodelled("PSM", "a write to the read-only DONE"))
        );
    }
}
