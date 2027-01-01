//! The power-on state machine: RP2040 datasheet section 2.13, and RP2350
//! datasheet section 7.4.
//!
//! The machine takes the chip's blocks out of reset one after the other
//! at power-on, the processors last. Its registers "can be used to
//! override and see the status of the power-on state machine", which
//! "allows hardware blocks in the power-on state machine to be reset by
//! software" (section 2.13.3). The chip here starts with the sequence
//! over.
//!
//! Two overrides are modelled. FRCE_OFF with PROC1 holds processor 1 alone in
//! reset, and it starts in the boot ROM once the bit is clear again. That is
//! how firmware gets it back to where it waits to be launched (section 2.8.2).
//! FRCE_OFF with SIO, and with or without PROC1, while FRCE_ON has PROC0, is
//! what firmware uses to reset the SIO at start-up. The SIO's registers then
//! return to their reset values, which releases its spinlocks.
//!
//! The datasheet does not say how the overrides combine. The model takes
//! Raspberry Pi's word as embassy-rp's start-up code quotes it: a block
//! is in reset if its FRCE_OFF bit is set, or if the block before it in
//! the sequence is in reset and its own FRCE_ON bit is clear. So FRCE_ON
//! for PROC0 keeps the processor that runs the firmware out of the reset
//! of the SIO before it. Without it the processor would reset itself,
//! which has no model, like forcing off any other block.
//!
//! On the RP2350, FRCE_ON is "a development feature that does nothing in
//! production devices" (section 7.4.2). So only PROC1, the last of the
//! sequence, can be forced off there without a reset of the processor that does
//! it.
//!
//! WDSEL chooses what a [watchdog](crate::watchdog) reset resets: each block
//! that it selects, and "every peripheral after it in the power-on sequence"
//! (section 2.13.4). The state machine itself is taken out of reset by the
//! chip-level reset (section 2.13.1), so its registers keep what they hold over
//! a watchdog reset.

use microsim_core::peripheral::{BusCx, Reset};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const FRCE_ON: u32 = 0x000;
const FRCE_OFF: u32 = 0x004;
const WDSEL: u32 = 0x008;
const DONE: u32 = 0x00C;

/// What a [watchdog](crate::watchdog) reset resets, of what can keep running
/// over one.
#[derive(Clone, Copy, Default)]
pub(crate) struct WatchdogResets {
    /// Anything at all.
    pub(crate) any: bool,
    /// The RP2350's OTP, which has its place in the sequence before the
    /// oscillators.
    pub(crate) otp: bool,
    pub(crate) rosc: bool,
    pub(crate) xosc: bool,
    /// The clock generators and RESETS, and so all that comes after them.
    pub(crate) rest: bool,
}

/// The blocks that a chip's machine takes out of reset, one bit each, in the
/// order of the sequence.
pub(crate) struct Variant {
    blocks: u32,
    /// The OTP, if it is one of them.
    otp: u32,
    rosc: u32,
    xosc: u32,
    /// Whichever of CLOCKS and RESETS is first. If the other alone is reset,
    /// the first keeps running.
    clocks_and_resets: u32,
    sio: u32,
    proc1: u32,
    /// The model has processor 1. If not, holding it in reset changes nothing.
    core_1: bool,
    /// The fault of a write to FRCE_ON, if that does nothing.
    no_frce_on: Option<&'static str>,
    /// The blocks that can be held in reset here, and the fault of another.
    can_hold: (u32, &'static str),
}

/// Tables 198 to 201.
pub(crate) const RP2040: Variant = Variant {
    blocks: 0x1_FFFF,
    otp: 0,
    rosc: 1 << 0,
    xosc: 1 << 1,
    clocks_and_resets: 1 << 2,
    sio: 1 << 14,
    proc1: 1 << 16,
    core_1: true,
    no_frce_on: None,
    can_hold: (1 << 14 | 1 << 16, "a reset of a block other than the SIO and PROC1"),
};

/// The RP2350 datasheet's tables 562 to 565.
pub(crate) const RP2350: Variant = Variant {
    blocks: 0x1FF_FFFF,
    otp: 1 << 1,
    rosc: 1 << 2,
    xosc: 1 << 3,
    clocks_and_resets: 1 << 4,
    sio: 1 << 21,
    proc1: 1 << 24,
    core_1: false,
    no_frce_on: Some("FRCE_ON, which does nothing in production devices"),
    can_hold: (1 << 24, "a reset of a block other than PROC1"),
};

impl Variant {
    /// The blocks that would be in reset with these overrides.
    fn in_reset(&self, on: u32, off: u32) -> u32 {
        let mut held = 0;
        for block in 0..self.blocks.count_ones() {
            let bit = 1 << block;
            let before = block > 0 && held & bit >> 1 != 0;
            if off & bit != 0 || before && on & bit == 0 {
                held |= bit;
            }
        }
        held
    }

    /// What a watchdog reset with `wdsel` in WDSEL resets.
    fn watchdog_resets(&self, wdsel: u32) -> WatchdogResets {
        let resets = self.in_reset(0, wdsel);
        WatchdogResets {
            any: resets != 0,
            otp: resets & self.otp != 0,
            rosc: resets & self.rosc != 0,
            xosc: resets & self.xosc != 0,
            rest: resets & self.clocks_and_resets != 0,
        }
    }
}

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "FRCE_ON", offset: FRCE_ON, reset: Some(0) },
    Modelled { name: "FRCE_OFF", offset: FRCE_OFF, reset: Some(0) },
    Modelled { name: "WDSEL", offset: WDSEL, reset: Some(0) },
    // Table 201 has a reset value of 0, which is the value before the
    // sequence has run.
    Modelled { name: "DONE", offset: DONE, reset: None },
];

pub(crate) struct Psm {
    variant: &'static Variant,
    on: u32,
    off: u32,
    wdsel: u32,
}

impl Psm {
    pub(crate) fn new(variant: &'static Variant) -> Psm {
        Psm { variant, on: 0, off: 0, wdsel: 0 }
    }

    /// The blocks that would be in reset with these overrides.
    fn in_reset(&self, on: u32, off: u32) -> u32 {
        self.variant.in_reset(on, off)
    }

    /// Put the overrides in place, if the model has what they do.
    fn force(&mut self, on: u32, off: u32, cx: &mut BusCx) -> Result<(), Refused> {
        let Variant { blocks, sio, proc1, core_1, no_frce_on, can_hold, .. } = *self.variant;
        let (on, off) = (on & blocks, off & blocks);
        if let (Some(what), 1..) = (no_frce_on, on) {
            return Err(Refused::Unmodelled(what));
        }
        let held = self.in_reset(on, off);
        if held & !can_hold.0 != 0 {
            return Err(Refused::Unmodelled(can_hold.1));
        }
        let before = self.in_reset(self.on, self.off);
        if core_1 && (before ^ held) & proc1 != 0 {
            cx.core_reset(1, held & proc1 != 0);
            let shared = cx.shared_mut::<Shared>();
            shared.core_1_held = held & proc1 != 0;
            shared.core_1_resets += u32::from(shared.core_1_held);
        }
        (self.on, self.off) = (on, off);
        let shared = cx.shared_mut::<Shared>();
        shared.sio_held = held & sio != 0;
        if shared.sio_held {
            shared.sio_resets += 1;
            // The SIO's output and output enable registers are 0 after
            // reset.
            for pad in shared.qspi.iter_mut().chain(&mut shared.bank0[..]) {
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
            WDSEL => Ok(self.wdsel),
            DONE => Ok(self.variant.blocks & !self.in_reset(self.on, self.off)),
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            FRCE_ON => self.force(value, self.off, cx),
            FRCE_OFF => self.force(self.on, value, cx),
            WDSEL => {
                self.wdsel = value & self.variant.blocks;
                let resets = self.variant.watchdog_resets(self.wdsel);
                cx.shared_mut::<Shared>().watchdog_resets = resets;
                Ok(())
            }
            // Read-only in table 201, which does not say what a write does.
            DONE => Err(Refused::Unmodelled("a write to the read-only DONE")),
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the power-on state machine.
    fn reset(&mut self) {}

    fn chip_reset(&mut self, cause: Reset, cx: &mut BusCx) {
        let Variant { sio, proc1, core_1, .. } = *self.variant;
        if cause == Reset::Watchdog {
            let shared = cx.shared_mut::<Shared>();
            shared.watchdog_resets = self.variant.watchdog_resets(self.wdsel);
            let held = self.in_reset(self.on, self.off);
            shared.sio_held = held & sio != 0;
            shared.core_1_held = core_1 && held & proc1 != 0;
            return;
        }
        if core_1 && self.in_reset(self.on, self.off) & proc1 != 0 {
            cx.core_reset(1, false);
        }
        *self = Psm::new(self.variant);
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::net::Level;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use super::RP2040;
    use crate::tests::{both_running, chip, in_u1, release};

    const PSM: u32 = 0x4001_0000;
    const SIO: u32 = RP2040.sio;
    const PROC0: u32 = 1 << 15;
    const PROC1: u32 = RP2040.proc1;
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
    }

    /// Forcing processor 1 off holds it alone in reset, and it starts from the
    /// boot ROM again when it is let out.
    ///
    /// Table 199: PROC1 is bit 16 of FRCE_OFF, "Force into reset (i.e. power it
    /// off)". Table 201: DONE has its bit too. Section 2.8.2 has
    /// processor 1 reset "either by system reset, or explicitly resetting just
    /// processor core 1".
    #[test]
    fn forcing_processor_1_off_resets_it_alone() {
        // Each counts in r7 for ever.
        let mut chip = both_running(&[0x01, 0x37, 0xFD, 0xE7]);
        chip.run(300).unwrap();
        let counted = |chip: &Standalone| [0, 1].map(|core| chip.core(core).r[7]);
        let [first, second] = counted(&chip);
        assert_eq!(first, second);
        assert!(first > 50);

        chip.write(FRCE_OFF, Size::Word, PROC1).unwrap();
        assert_eq!(chip.read(DONE, Size::Word), Ok(0xFFFF));
        chip.run(300).unwrap();
        assert!(counted(&chip)[0] > first + 50);
        let held = counted(&chip)[1];
        chip.run(300).unwrap();
        assert_eq!(counted(&chip)[1], held);

        chip.core_mut(1).r[7] = 0;
        chip.write(FRCE_OFF, Size::Word, 0).unwrap();
        assert_eq!(chip.read(DONE, Size::Word), Ok(0x1_FFFF));
        chip.run(300).unwrap();
        assert!((50..=first).contains(&counted(&chip)[1]));
    }

    /// A reset of the chip lets processor 1 out of the reset that FRCE_OFF
    /// holds it in.
    ///
    /// Table 199: PROC1 of FRCE_OFF resets to 0.
    #[test]
    fn a_reset_of_the_chip_lets_processor_1_out() {
        let mut chip = both_running(&[0x01, 0x37, 0xFD, 0xE7]);
        chip.write(FRCE_OFF, Size::Word, PROC1).unwrap();
        chip.run(30).unwrap();
        chip.reset(Reset::External).unwrap();
        chip.core_mut(1).r[7] = 0;
        chip.run(300).unwrap();
        assert!(chip.core(1).r[7] > 50);
    }

    /// WDSEL holds a bit for each of the 17 blocks.
    ///
    /// Table 200: WDSEL, at offset 0x008, has bits 16 to 0, which can be read
    /// and written and reset to 0. Bits 31 to 17 are reserved.
    #[test]
    fn the_watchdog_selection_holds_a_bit_for_each_block() {
        let mut chip = chip();
        assert_eq!(chip.read(WDSEL, Size::Word), Ok(0));
        chip.write(WDSEL, Size::Word, 0xFFFF_FFFC).unwrap();
        assert_eq!(chip.read(WDSEL, Size::Word), Ok(0x1_FFFC));
        chip.reset(Reset::External).unwrap();
        assert_eq!(chip.read(WDSEL, Size::Word), Ok(0));
    }

    /// A write to DONE is a fault. Table 201 has it as read-only.
    #[test]
    fn done_cannot_be_written() {
        let mut chip = chip();
        assert_eq!(
            chip.write(DONE, Size::Word, 0),
            Err(unmodelled("PSM", "a write to the read-only DONE"))
        );
    }
}
