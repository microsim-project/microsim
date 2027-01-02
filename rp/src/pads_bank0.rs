//! The pad controls of the user bank: RP2040 datasheet section 2.19.6.3, for
//! GPIO0 to GPIO29, and section 9.11.3 of the RP2350's, for GPIO0 to GPIO47.
//!
//! The registers are those of the pads the peripherals share, see
//! [`crate::pad`]. A write changes what the pin is driven to at once.
//!
//! The die has the pads that the package has no pins for all the same. Their
//! registers read as after reset, and a write that changes them is a fault: it
//! is of firmware for another package. The RP2350's boot ROM sets ISO of all
//! 48, which is set after reset.
//!
//! On the RP2350 the pads hold what they do while the power manager has the
//! switched core off, and after it until ISO is cleared.
//!
//! VOLTAGE_SELECT is in [`crate::voltage_select`]. The pads of the debug port,
//! SWCLK and SWD, have no model.

use microsim_core::peripheral::{BusCx, Reset, Signal};

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};
use crate::pad::{self, GPIOS};
use crate::voltage_select::{self, Bank, VOLTAGE_SELECT};

/// GPIO0's register. The others follow, four bytes apart (table 344).
const GPIO0: u32 = 0x004;

/// How many pins the RP2040's bank has.
const RP2040_PINS: usize = 30;

/// Tells IO_BANK0 that the input of a pad was enabled or disabled.
pub(crate) const INPUTS_CHANGED: Signal = Signal { number: 0, data: [0; 2] };

/// The registers of the RP2040's that the model implements. The others are
/// faults.
pub(crate) const RP2040_REGISTERS: &[Modelled] = &registers::<{ 1 + RP2040_PINS }>(&pad::RP2040);

/// Those of the RP2350's.
pub(crate) const RP2350_REGISTERS: &[Modelled] = &registers::<{ 1 + GPIOS.len() }>(&pad::RP2350);

/// VOLTAGE_SELECT and the registers of the pads, `COUNT` in all.
const fn registers<const COUNT: usize>(variant: &pad::Variant) -> [Modelled; COUNT] {
    let mut registers = [voltage_select::REGISTER; COUNT];
    let mut pad = 0;
    while 1 + pad < COUNT {
        let offset = GPIO0 + 4 * pad as u32;
        let reset = Some(variant.gpio_reset as u32);
        registers[1 + pad] = Modelled { name: GPIOS[pad], offset, reset };
        pad += 1;
    }
    registers
}

pub(crate) struct PadsBank0 {
    /// How many pads have a register, on the largest package.
    pads: usize,
    /// What each has after reset.
    reset: u32,
    /// The address of IO_BANK0, which passes the pins on to the peripherals.
    io_bank0: u32,
}

impl PadsBank0 {
    pub(crate) fn rp2040(io_bank0: u32) -> PadsBank0 {
        PadsBank0 { pads: RP2040_PINS, reset: pad::RP2040.gpio_reset.into(), io_bank0 }
    }

    pub(crate) fn rp2350(io_bank0: u32) -> PadsBank0 {
        PadsBank0 { pads: GPIOS.len(), reset: pad::RP2350.gpio_reset.into(), io_bank0 }
    }

    /// The place of the pad whose register is at `offset`, or `None` if the
    /// package has no pin for it.
    fn pad(&self, offset: u32, cx: &BusCx) -> Result<Option<usize>, Refused> {
        let pad = (offset.checked_sub(GPIO0).ok_or(Refused::NoModel)? / 4) as usize;
        if pad >= self.pads {
            return Err(Refused::NoModel);
        }
        Ok(Some(pad).filter(|&pad| pad < cx.shared::<Shared>().bank0.len()))
    }
}

impl Block for PadsBank0 {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        if offset == VOLTAGE_SELECT {
            return Ok(voltage_select::read(Bank::Bank0, cx));
        }
        let pad = self.pad(offset, cx)?;
        Ok(pad.map_or(self.reset, |pad| cx.shared::<Shared>().bank0[pad].control()))
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if offset == VOLTAGE_SELECT {
            voltage_select::write(Bank::Bank0, value, cx);
            return Ok(());
        }
        let Some(index) = self.pad(offset, cx)? else {
            if value == self.reset {
                return Ok(());
            }
            return Err(Refused::Unmodelled("a pin that the chip's package does not have"));
        };
        let mut pad = cx.shared::<Shared>().bank0[index];
        let enabled = pad.input_enabled();
        pad.control_set(value, cx.nets, cx.time())?;
        cx.shared_mut::<Shared>().bank0[index] = pad;
        pad.settle(cx);
        if pad.input_enabled() != enabled {
            cx.peripheral_signal(self.io_bank0, INPUTS_CHANGED);
        }
        Ok(())
    }

    /// The pads are the chip's, which resets them. See [`Shared::hold`].
    fn reset(&mut self) {}

    /// Have the pads of both banks pull their pins as after reset.
    ///
    /// The chip has reset the pads and what the SIO, IO_BANK0 and IO_QSPI give
    /// them before it resets the peripherals. If the switched core goes off
    /// they hold what they did, which the [power manager](crate::powman) sees to.
    fn chip_reset(&mut self, cause: Reset, cx: &mut BusCx) {
        if matches!(cause, Reset::Standby | Reset::Shutdown) {
            return;
        }
        Shared::settle_all(cx);
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::Size;
    use microsim_core::sim::net::Level;
    use microsim_core::{ComponentFault, PeripheralFault};

    use crate::tests::in_u1;

    const PADS_BANK0: u32 = 0x4001_C000;
    const GPIO0: u32 = PADS_BANK0 + 0x04;
    const GPIO26: u32 = PADS_BANK0 + 0x6C;
    const GPIO29: u32 = PADS_BANK0 + 0x78;

    /// A chip with the pads out of reset.
    fn chip() -> Standalone {
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "PADS_BANK0");
        chip
    }

    /// Each pad of the user bank resets to an input with 4 mA drive, a
    /// pull-down and the Schmitt trigger.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 346: the registers of GPIO0 to
    /// GPIO29, at offsets 0x004 to 0x078, reset with IE, bit 6, DRIVE, bits 5
    /// and 4, at 1, PDE, bit 2, and SCHMITT, bit 1.
    #[test]
    fn a_pad_resets_to_an_input_with_a_pull_down() {
        let mut chip = chip();
        for pad in 0..30 {
            assert_eq!(chip.read(GPIO0 + 4 * pad, Size::Word), Ok(0x56), "GPIO{pad}");
        }
    }

    /// A pad of the user bank pulls its pin down after reset, and as its
    /// control says once that is written.
    ///
    /// Table 346: PDE, bit 2, resets to 1 and PUE, bit 3, to 0. Section 2.19.4:
    /// "A pull-up or pull-down can be enabled".
    #[test]
    fn a_pad_pulls_its_pin_as_its_control_says() {
        let mut chip = chip();
        let level = |chip: &Standalone, pin| chip.nets().level(chip.pad(pin).unwrap());
        for pin in crate::rp2040::GPIOS {
            assert_eq!(level(&chip, pin), Level::Low, "{pin}");
        }
        chip.write(GPIO0, Size::Word, 0x5A).unwrap();
        chip.write(GPIO29, Size::Word, 0x52).unwrap();
        assert_eq!(level(&chip, "GPIO0"), Level::High);
        assert_eq!(level(&chip, "GPIO29"), Level::Floating);
        assert_eq!(level(&chip, "GPIO1"), Level::Low);
    }

    /// Enabling both pulls of a pad, bus keeper mode, faults and leaves the
    /// register as it was.
    ///
    /// Section 2.19.4.1: "if you set both the GPIO0.PDE and GPIO0.PUE bits
    /// simultaneously then you enable bus keeper mode".
    #[test]
    fn bus_keeper_mode_is_not_modelled() {
        let mut chip = chip();
        let what = "a pad's bus keeper mode, with both pulls enabled";
        assert_eq!(
            chip.write(GPIO0, Size::Word, 0x5E),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "PADS_BANK0".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
        assert_eq!(chip.read(GPIO0, Size::Word), Ok(0x56));
    }

    /// A pad's control register holds what is written to bits 7 to 0, also
    /// through the clear alias.
    ///
    /// Table 346: bits 7 to 0 can be read and written, and bits 31 to 8 are
    /// reserved. Section 2.1.2: "Addr + 0x3000 : atomic bitmask clear on
    /// write". The boot ROM clears IE of the pads that the ADC shares through
    /// that alias.
    #[test]
    fn a_pads_control_holds_what_is_written() {
        let mut chip = chip();
        chip.write(GPIO26 + 0x3000, Size::Word, 1 << 6).unwrap();
        assert_eq!(chip.read(GPIO26, Size::Word), Ok(0x16));
        chip.write(GPIO29, Size::Word, 0xFFFF_FFA9).unwrap();
        assert_eq!(chip.read(GPIO29, Size::Word), Ok(0xA9));
        assert_eq!(chip.read(GPIO0, Size::Word), Ok(0x56));
    }

    /// Pads put into reset pull their pins as after reset, and come out of it
    /// with the reset values.
    ///
    /// Section 2.14.1: the reset controller resets the "IO and Pad registers".
    /// Table 203: PADS_BANK0 is bit 8 of RESET.
    #[test]
    fn the_pads_come_back_from_reset_with_their_reset_values() {
        let mut chip = chip();
        chip.write(GPIO26, Size::Word, 0).unwrap();
        let pin = chip.pad("GPIO26").unwrap();
        assert_eq!(chip.nets().level(pin), Level::Floating);
        chip.write(0x4000_C000 + 0x2000, Size::Word, 1 << 8).unwrap();
        assert_eq!(chip.nets().level(pin), Level::Low);
        crate::tests::release(&mut chip, "PADS_BANK0");
        assert_eq!(chip.read(GPIO26, Size::Word), Ok(0x56));
    }

    /// The pads of SWCLK and SWD fault, naming the register.
    ///
    /// Table 344 has them after the other pads, at 0x07c and 0x080.
    #[test]
    fn the_pads_of_the_debug_port_have_no_model() {
        let mut chip = chip();
        for (offset, name) in [(0x7C, "SWCLK"), (0x80, "SWD")] {
            assert_eq!(
                chip.read(PADS_BANK0 + offset, Size::Word),
                Err(in_u1(ComponentFault::Peripheral {
                    peripheral: "PADS_BANK0".into(),
                    fault: PeripheralFault::NoModel { register: Some(name.into()), offset }
                }))
            );
        }
    }
}
