//! The pad controls of the QSPI bank: RP2040 datasheet section 2.19.6.4, and
//! section 9.11.4 of the RP2350's.
//!
//! The controls are those of the pads the peripherals share, see
//! [`crate::pad`]. A write changes the pin's pull at once.
//!
//! An `async` function, [`follow`], has the pins follow the outputs of the
//! RP2040's SSI or the RP2350's QMI.
//!
//! VOLTAGE_SELECT is in [`crate::voltage_select`].

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::NetId;

use crate::bus::{Block, Bus, Modelled, Refused};
use crate::voltage_select::{self, Bank, VOLTAGE_SELECT};
use crate::{Shared, pad};

/// The first pad's register. The others follow, four bytes apart (table
/// 349).
const FIRST: u32 = 0x004;

/// The registers in the order of table 349, and of table 935 of the RP2350's
/// datasheet, each with its pad's place in the order the peripherals share the
/// pads in.
const PADS: [(&str, usize); 6] = [
    ("GPIO_QSPI_SCLK", 0),
    ("GPIO_QSPI_SD0", 2),
    ("GPIO_QSPI_SD1", 3),
    ("GPIO_QSPI_SD2", 4),
    ("GPIO_QSPI_SD3", 5),
    ("GPIO_QSPI_SS", 1),
];

/// The registers of the RP2040's that the model implements. The others are
/// faults.
pub(crate) const RP2040_REGISTERS: &[Modelled] = &{
    let mut all = [voltage_select::REGISTER; 1 + PADS.len()];
    let pads = registers(&pad::RP2040);
    let mut pad = 0;
    while pad < pads.len() {
        all[1 + pad] = pads[pad];
        pad += 1;
    }
    all
};

/// Those of the RP2350's.
pub(crate) const RP2350_REGISTERS: &[Modelled] = &registers(&pad::RP2350);

const fn registers(variant: &pad::Variant) -> [Modelled; PADS.len()] {
    let mut registers = [Modelled { name: "", offset: 0, reset: None }; PADS.len()];
    let mut register = 0;
    while register < PADS.len() {
        let (name, pad) = PADS[register];
        let offset = FIRST + 4 * register as u32;
        let reset = Some(variant.qspi_reset[pad] as u32);
        registers[register] = Modelled { name, offset, reset };
        register += 1;
    }
    registers
}

#[derive(Clone, Default)]
pub(crate) struct PadsQspi;

/// Drive the pins as the pads say, and again whenever one of the nets
/// `xip` changes, the outputs of the SSI or the QMI.
///
/// The first time, and so after a reset of the chip, every pin is driven
/// anew, whatever it was driven with before.
pub(crate) async fn follow(cx: Cx<Bus<PadsQspi>>, xip: [NetId; 6]) {
    cx.access(|_, bus| {
        for pin in 0..xip.len() {
            let pad = bus.shared::<Shared>().qspi[pin];
            for (driver, drive) in pad.drives(bus.nets) {
                bus.drive(driver, drive);
            }
        }
    });
    loop {
        first(xip.map(|net| cx.changed(net))).await;
        cx.access(|_, bus| {
            for pin in 0..xip.len() {
                let pad = bus.shared::<Shared>().qspi[pin];
                pad.settle(bus);
            }
        });
    }
}

/// The place of the pad whose register is at `offset`.
fn pad(offset: u32) -> Result<usize, Refused> {
    let register = offset.checked_sub(FIRST).ok_or(Refused::NoModel)? / 4;
    PADS.get(register as usize).map(|&(_, pad)| pad).ok_or(Refused::NoModel)
}

impl Block for PadsQspi {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        if offset == VOLTAGE_SELECT && voltage_select::is_modelled(cx) {
            return Ok(voltage_select::read(Bank::Qspi, cx));
        }
        Ok(cx.shared::<Shared>().qspi[pad(offset)?].control())
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if offset == VOLTAGE_SELECT && voltage_select::is_modelled(cx) {
            voltage_select::write(Bank::Qspi, value, cx);
            return Ok(());
        }
        let index = pad(offset)?;
        let mut pad = cx.shared::<Shared>().qspi[index];
        pad.control_set(value, cx.nets, cx.time())?;
        cx.shared_mut::<Shared>().qspi[index] = pad;
        pad.settle(cx);
        Ok(())
    }

    /// The pads are the chip's, which resets them. See [`Shared::hold`].
    fn reset(&mut self) {}
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::net::Level;
    use microsim_core::{ComponentFault, PeripheralFault};

    use crate::tests::{in_u1, release};

    const PADS_QSPI: u32 = 0x4002_0000;
    const SCLK: u32 = PADS_QSPI + 0x04;
    const SD0: u32 = PADS_QSPI + 0x08;
    const SS: u32 = PADS_QSPI + 0x18;
    const RESET_SET: u32 = 0x4000_C000 + 0x2000;

    /// The levels of SCLK, SS and SD0 to SD3.
    fn levels(chip: &Standalone) -> [Level; 6] {
        crate::pad::QSPI.map(|pin| chip.nets().level(chip.pad(pin).unwrap()))
    }

    /// The levels with the pulls of reset.
    const AFTER_RESET: [Level; 6] = [
        Level::Low,
        Level::High,
        Level::Floating,
        Level::Floating,
        Level::Floating,
        Level::Floating,
    ];

    /// After reset the QSPI clock is pulled down, the chip select up, and the
    /// data pins not at all.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 351 to 356: after reset
    /// GPIO_QSPI_SCLK has PDE set, GPIO_QSPI_SS has PUE set, and GPIO_QSPI_SD0
    /// to SD3 have neither.
    #[test]
    fn after_reset_the_clock_is_pulled_down_and_the_chip_select_up() {
        let mut chip = crate::tests::chip();
        assert_eq!(levels(&chip), AFTER_RESET);
        release(&mut chip, "PADS_QSPI");
        assert_eq!(chip.read(SCLK, Size::Word), Ok(0x56));
        assert_eq!(chip.read(SS, Size::Word), Ok(0x5A));
        for register in 0..4 {
            assert_eq!(chip.read(SD0 + 4 * register, Size::Word), Ok(0x52), "SD{register}");
        }
    }

    /// A write to a pad's control register pulls its pin up, down or not at
    /// all, at once.
    ///
    /// Section 2.19.4: "A pull-up or pull-down can be enabled". Tables 351 to
    /// 356: PUE is bit 3 and PDE bit 2, and bits 31 to 8 are reserved.
    #[test]
    fn a_pad_pulls_its_pin_as_its_control_says() {
        let mut chip = crate::tests::chip();
        release(&mut chip, "PADS_QSPI");
        chip.write(SD0, Size::Word, 0xFFFF_FF00 | 0x5A).unwrap();
        chip.write(SD0 + 4, Size::Word, 0x56).unwrap();
        chip.write(SS, Size::Word, 0x52).unwrap();
        assert_eq!(chip.read(SD0, Size::Word), Ok(0x5A));
        let [_, ss, sd0, sd1, ..] = levels(&chip);
        assert_eq!((ss, sd0, sd1), (Level::Floating, Level::High, Level::Low));
    }

    /// Enabling both pulls of a pad, bus keeper mode, faults and leaves the
    /// register as it was.
    ///
    /// Section 2.19.4.1: "if you set both the GPIO0.PDE and GPIO0.PUE bits
    /// simultaneously then you enable bus keeper mode".
    #[test]
    fn bus_keeper_mode_is_not_modelled() {
        let mut chip = crate::tests::chip();
        release(&mut chip, "PADS_QSPI");
        let what = "a pad's bus keeper mode, with both pulls enabled";
        assert_eq!(
            chip.write(SD0, Size::Word, 0x5E),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "PADS_QSPI".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
        assert_eq!(chip.read(SD0, Size::Word), Ok(0x52));
    }

    /// Pads put into reset pull their pins as after reset, and come out of it
    /// with the reset values.
    ///
    /// Section 2.14.3, table 202: a set bit of RESET "means the peripheral is
    /// in reset". Table 203: PADS_QSPI is bit 9. Tables 351 and 356 give the
    /// pads' pulls after reset.
    #[test]
    fn pads_put_into_reset_pull_as_after_reset() {
        let mut chip = crate::tests::chip();
        release(&mut chip, "PADS_QSPI");
        chip.write(SCLK, Size::Word, 0x5A).unwrap();
        chip.write(SS, Size::Word, 0x56).unwrap();
        assert_eq!(levels(&chip)[..2], [Level::High, Level::Low]);
        chip.write(RESET_SET, Size::Word, 1 << 9).unwrap();
        assert_eq!(levels(&chip), AFTER_RESET);
        release(&mut chip, "PADS_QSPI");
        assert_eq!(chip.read(SCLK, Size::Word), Ok(0x56));
    }

    /// A reset of the whole chip returns the pads' pulls to those of reset.
    ///
    /// Section 2.12.5: "The chip can also be reset by taking its RUN pin low".
    #[test]
    fn a_reset_of_the_chip_returns_the_pulls_of_reset() {
        let mut chip = crate::tests::chip();
        release(&mut chip, "PADS_QSPI");
        chip.write(SCLK, Size::Word, 0x5A).unwrap();
        chip.write(SD0, Size::Word, 0x5A).unwrap();
        chip.reset(Reset::External).unwrap();
        assert_eq!(levels(&chip), AFTER_RESET);
    }

    /// The offsets past the last pad fault.
    ///
    /// Table 349: the last register, GPIO_QSPI_SS, is at 0x18.
    #[test]
    fn the_offsets_past_the_pads_have_no_model() {
        let mut chip = crate::tests::chip();
        release(&mut chip, "PADS_QSPI");
        let fault = PeripheralFault::NoModel { register: None, offset: 0x1C };
        let fault = ComponentFault::Peripheral { peripheral: "PADS_QSPI".into(), fault };
        assert_eq!(chip.read(PADS_QSPI + 0x1C, Size::Word), Err(in_u1(fault)));
    }
}
