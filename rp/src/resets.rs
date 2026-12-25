//! The reset controller: RP2040 datasheet section 2.14.
//!
//! RESET has a bit for each peripheral that software can reset, and holds
//! the peripheral in reset while the bit is set. "Every peripheral reset
//! by the reset controller is held in reset at power-up." What that does
//! to a peripheral is with [`Bus`](crate::bus::Bus).
//!
//! RESET_DONE has the bit of a peripheral set "once the peripheral is out
//! of reset". The datasheet does not say how long that takes.
// TODO: measure on hardware how long a peripheral takes to report that its
// reset is done. Here it is at once.
//!
//! WDSEL, which picks what the watchdog resets, has no model.

use microsim_core::peripheral::BusCx;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const RESET: u32 = 0x000;
const RESET_DONE: u32 = 0x008;

/// The peripherals' bits in RESET and RESET_DONE (tables 203 and 205), by
/// the name the reset controller has for each.
pub(crate) const BITS: [&str; 25] = [
    "ADC",
    "BUSCTRL",
    "DMA",
    "I2C0",
    "I2C1",
    "IO_BANK0",
    "IO_QSPI",
    "JTAG",
    "PADS_BANK0",
    "PADS_QSPI",
    "PIO0",
    "PIO1",
    "PLL_SYS",
    "PLL_USB",
    "PWM",
    "RTC",
    "SPI0",
    "SPI1",
    "SYSCFG",
    "SYSINFO",
    "TBMAN",
    "TIMER",
    "UART0",
    "UART1",
    "USBCTRL",
];

/// Every peripheral's bit.
pub(crate) const ALL: u32 = (1 << BITS.len()) - 1;

/// The bit of the peripheral called `name` in the chip's description, as a
/// mask, if the reset controller can reset it.
pub(crate) fn bit(name: &str) -> Option<u32> {
    // The USB controller's registers are the one block that the address
    // map has under another name than the reset controller.
    let name = if name == "USBCTRL_REGS" { "USBCTRL" } else { name };
    BITS.iter().position(|&other| other == name).map(|bit| 1 << bit)
}

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "RESET", offset: RESET, reset: Some(ALL) },
    Modelled { name: "RESET_DONE", offset: RESET_DONE, reset: Some(0) },
];

#[derive(Default)]
pub(crate) struct Resets;

impl Block for Resets {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        let held = cx.shared::<Shared>().held;
        match offset {
            RESET => Ok(held),
            RESET_DONE => Ok(!held & ALL),
            _ => Err(Refused::NoModel),
        }
    }

    #[expect(clippy::too_many_lines, reason = "what a reset does to each peripheral, one by one")]
    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        match offset {
            RESET => {
                // A PLL in reset gives no clock.
                cx.shared::<Shared>().clocks.without_plls(value).set(cx)?;
                let now = cx.clock.time_of_edge(cx.cycle);
                let timer = bit("TIMER").expect("RESETS has the timer");
                let shared = cx.shared_mut::<Shared>();
                // The timer counts from 0 once it is out of reset.
                if shared.held & !value & timer != 0 {
                    shared.timer_zero = shared.clocks.tick_count(now);
                }
                if !shared.held & value & timer != 0 {
                    shared.timer_armed = false;
                    shared.timer_resets += 1;
                }
                // The RTC in reset needs no clock.
                if !shared.held & value & bit("RTC").expect("RESETS has the RTC") != 0 {
                    shared.rtc_resets += 1;
                    shared.rtc_free_from = Some(microsim_core::sim::Time::ZERO);
                }
                // A UART in reset requests no DMA transfers.
                let mut quiet_uarts = Vec::new();
                for (uart, name) in ["UART0", "UART1"].into_iter().enumerate() {
                    if !shared.held & value & bit(name).expect("RESETS has the UARTs") != 0 {
                        shared.uarts_enabled &= !(1 << uart);
                        shared.uart_resets[uart] += 1;
                        quiet_uarts.push(shared.uart[uart]);
                    }
                }
                // A PIO block in reset drives nothing.
                let (mut quiet, mut quiet_spis) = (Vec::new(), Vec::new());
                for (pio, name) in ["PIO0", "PIO1"].into_iter().enumerate() {
                    if !shared.held & value & bit(name).expect("RESETS has the PIO blocks") != 0 {
                        shared.pio_resets[pio] += 1;
                        quiet.push(shared.pio[pio]);
                    }
                }
                // An SPI in reset has its outputs idle, as after reset.
                for (spi, name) in ["SPI0", "SPI1"].into_iter().enumerate() {
                    if !shared.held & value & bit(name).expect("RESETS has the SPIs") != 0 {
                        shared.spis_enabled &= !(1 << spi);
                        shared.spi_resets[spi] += 1;
                        quiet_spis.push(shared.spi[spi]);
                    }
                }
                // An I2C in reset releases its lines, as after reset.
                let mut quiet_i2cs = Vec::new();
                for (i2c, name) in ["I2C0", "I2C1"].into_iter().enumerate() {
                    if !shared.held & value & bit(name).expect("RESETS has the I2Cs") != 0 {
                        shared.i2c_resets[i2c] += 1;
                        quiet_i2cs.push(shared.i2c[i2c]);
                    }
                }
                if !shared.held & value & bit("DMA").expect("RESETS has the DMA") != 0 {
                    shared.dma_resets += 1;
                }
                // The PWM in reset has its outputs and DREQs low, as after
                // reset.
                let pwm = (!shared.held & value & bit("PWM").expect("RESETS has the PWM") != 0)
                    .then(|| {
                        shared.pwm_resets += 1;
                        shared.pwm
                    });
                let usb = bit("USBCTRL").expect("RESETS has the USB controller");
                if !shared.held & value & usb != 0 {
                    shared.usb_attached = false;
                    shared.usb_resets += 1;
                }
                let usb_held = (shared.held ^ value) & usb != 0;
                let usb_held = usb_held.then_some((shared.usb, value & usb != 0));
                // The ADC in reset requests no DMA transfers, and needs no
                // clock.
                let adc = (!shared.held & value & bit("ADC").expect("RESETS has the ADC") != 0)
                    .then(|| {
                        shared.adc_enabled = false;
                        shared.adc_resets += 1;
                        shared.adc
                    });
                // The pins' edges count from when IO_BANK0 leaves reset.
                if shared.held & !value & bit("IO_BANK0").expect("RESETS has IO_BANK0") != 0 {
                    shared.bank0_released = now;
                }
                shared.hold(value & ALL);
                for outputs in quiet {
                    outputs.drive(0, 0, cx);
                }
                if let Some(pwm) = pwm {
                    pwm.quiet(cx);
                }
                for outputs in quiet_spis {
                    outputs.quiet(cx);
                }
                for outputs in quiet_uarts {
                    outputs.quiet(cx);
                }
                for outputs in quiet_i2cs {
                    outputs.quiet(cx);
                }
                if let Some(adc) = adc {
                    adc.quiet(cx);
                }
                if let Some((net, held)) = usb_held {
                    net.drive(held, cx);
                }
                // Pads that are now in reset act as after reset.
                Shared::settle(cx);
                Ok(())
            }
            // Read-only in table 205, which does not say what a write does.
            RESET_DONE => Err(Refused::Unmodelled("a write to the read-only RESET_DONE")),
            _ => Err(Refused::NoModel),
        }
    }

    fn reset(&mut self) {}
}

#[cfg(test)]
mod tests {
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::{ComponentFault, PeripheralFault};

    use super::*;
    use crate::rp2040;
    use crate::tests::in_u1;

    const RESET: u32 = 0x4000_C000;
    const RESET_DONE: u32 = 0x4000_C008;

    /// Every peripheral of the reset controller is held in reset at power-up,
    /// and none reports done.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f section 2.14.1: "Every peripheral
    /// reset by the reset controller is held in reset at power-up." Tables 203
    /// and 205: bits 24 to 0 of RESET reset to 1, and those of RESET_DONE to 0.
    #[test]
    fn every_peripheral_is_held_in_reset_at_power_up() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF));
        assert_eq!(chip.read(RESET_DONE, Size::Word), Ok(0));
    }

    /// A peripheral whose reset is deasserted reports in RESET_DONE that it is
    /// out of reset.
    ///
    /// Section 2.14.2: "If the bit is cleared then the reset is deasserted",
    /// and RESET_DONE has "a bit for each peripheral, that gets set once the
    /// peripheral is out of reset". Tables 203 and 205: PADS_BANK0 is bit 8 and
    /// IO_QSPI bit 6.
    #[test]
    fn a_peripheral_whose_reset_is_deasserted_reports_that_it_is_done() {
        let mut chip = crate::tests::chip();
        // As the boot ROM does it: through the alias that clears bits.
        chip.write(RESET + 0x3000, Size::Word, 1 << 8 | 1 << 6).unwrap();
        assert_eq!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF & !(1 << 8 | 1 << 6)));
        assert_eq!(chip.read(RESET_DONE, Size::Word), Ok(1 << 8 | 1 << 6));
        chip.write(RESET + 0x2000, Size::Word, 1 << 6).unwrap();
        assert_eq!(chip.read(RESET_DONE, Size::Word), Ok(1 << 8));
    }

    /// A reset of the chip holds every peripheral in reset again, and returns
    /// their registers to their reset values.
    ///
    /// Section 2.12.5: "The chip can also be reset by taking its RUN pin low".
    /// Tables 203 and 346: RESET resets to hold every peripheral, and a pad's
    /// control to 0x56.
    #[test]
    fn a_reset_of_the_chip_holds_every_peripheral_in_reset_again() {
        const GPIO0: u32 = 0x4001_C004;
        let mut chip = crate::tests::chip();
        crate::tests::release(&mut chip, "PADS_BANK0");
        chip.write(GPIO0, Size::Word, 0x16).unwrap();
        assert_eq!(chip.reset(Reset::External), Ok(()));
        assert_eq!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF));
        assert_eq!(chip.read(RESET_DONE, Size::Word), Ok(0));
        crate::tests::release(&mut chip, "PADS_BANK0");
        assert_eq!(chip.read(GPIO0, Size::Word), Ok(0x56));
    }

    /// The reserved bits of RESET stay clear when written.
    ///
    /// Table 203: bits 31 to 25 of RESET are reserved.
    #[test]
    fn the_reserved_bits_of_reset_stay_clear() {
        let mut chip = crate::tests::chip();
        chip.write(RESET, Size::Word, 0xFFFF_FFFF).unwrap();
        assert_eq!(chip.read(RESET, Size::Word), Ok(0x01FF_FFFF));
    }

    /// Each peripheral of the reset controller has its bit of RESET and
    /// RESET_DONE.
    ///
    /// Table 203 gives each peripheral its bit, from ADC in bit 0 to USBCTRL in
    /// bit 24, with SYSCFG in bit 18 and TIMER in bit 21. The SIO is not one of
    /// them.
    #[test]
    fn each_peripheral_has_its_bit_of_the_reset_tables() {
        assert_eq!(bit("ADC"), Some(1 << 0));
        assert_eq!(bit("IO_QSPI"), Some(1 << 6));
        assert_eq!(bit("PADS_BANK0"), Some(1 << 8));
        assert_eq!(bit("PADS_QSPI"), Some(1 << 9));
        assert_eq!(bit("SYSCFG"), Some(1 << 18));
        assert_eq!(bit("TIMER"), Some(1 << 21));
        assert_eq!(bit("USBCTRL_REGS"), Some(1 << 24));
        assert_eq!(bit("SIO"), None);
        // Each name but JTAG's, which has no registers, is a peripheral of
        // the chip's description.
        let chip = rp2040::device();
        for name in BITS {
            let described =
                chip.peripherals.iter().any(|peripheral| bit(&peripheral.name) == bit(name));
            assert_eq!(described, name != "JTAG", "{name}");
        }
    }

    /// A read of SYSCFG while the reset controller holds it in reset is a
    /// fault.
    ///
    /// Table 205: RESET_DONE "indicates that the peripheral's registers are
    /// ready to be accessed". The boot ROM's write to the NMI masks goes
    /// through only because it writes what they hold.
    #[test]
    fn syscfg_is_not_ready_until_its_reset_is_deasserted() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.write(0x4000_4000, Size::Word, 0), Ok(()));
        assert_eq!(
            chip.read(0x4000_4000, Size::Word),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "SYSCFG".into(),
                fault: PeripheralFault::Unmodelled {
                    what: "a read while RESETS holds it in reset"
                }
            }))
        );
        crate::tests::release(&mut chip, "SYSCFG");
        assert_eq!(chip.read(0x4000_4000, Size::Word), Ok(0));
    }

    /// A PLL in reset is powered down, and a reset of the PLL that the system
    /// clock runs from is a fault.
    ///
    /// Table 203: PLL_SYS is bit 12 of RESET. A PLL in reset is powered down,
    /// as its PWR resets to (table 277), and its registers are as after reset
    /// when it comes out. The clock that runs from it would stop.
    #[test]
    fn a_pll_in_reset_is_off_and_one_that_the_system_clock_runs_from_cannot_be_reset() {
        let mut chip = crate::tests::chip_with_xosc();
        // 12 MHz * 125 / 6 / 2 is 125 MHz.
        chip.write(0x4002_8008, Size::Word, 125).unwrap();
        chip.write(0x4002_800C, Size::Word, 6 << 16 | 2 << 12).unwrap();
        chip.write(0x4002_8004, Size::Word, 0x04).unwrap();
        chip.write(0x4000_803C, Size::Word, 1).unwrap();
        let what = "a clock from a PLL that has no output";
        assert_eq!(
            chip.write(RESET + 0x2000, Size::Word, 1 << 12),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "RESETS".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
        chip.write(0x4000_803C, Size::Word, 0).unwrap();
        chip.write(RESET + 0x2000, Size::Word, 1 << 12).unwrap();
        chip.write(RESET + 0x3000, Size::Word, 1 << 12).unwrap();
        // Not locked, and powered down.
        assert_eq!(chip.read(0x4002_8000, Size::Word), Ok(1));
        assert_eq!(chip.read(0x4002_8004, Size::Word), Ok(0x2D));
        assert_eq!(
            chip.write(0x4000_803C, Size::Word, 1),
            Err(in_u1(ComponentFault::Peripheral {
                peripheral: "CLOCKS".into(),
                fault: PeripheralFault::Unmodelled { what }
            }))
        );
    }
}
