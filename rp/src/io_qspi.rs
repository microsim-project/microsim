//! IO_QSPI, the QSPI bank's pins: the registers of the RP2040's (datasheet
//! section 2.19.6.2) and of the RP2350's (section 9.11.2 of its datasheet).
//!
//! The registers are in [`crate::io_bank`].
//!
//! The RP2040's status registers and its pins' interrupts have no model. The
//! RP2350 has the USB controller's DP and DM in this bank too, before the
//! others. They have no model, so using their registers or their interrupts is
//! a fault, and so is reading INTR, which has their levels.

use crate::bus::Modelled;
use crate::io_bank::{FIRST_CTRL, Interrupts, Variant};
use crate::pad::IO_RESET;

/// The pins' control registers, in the order the peripherals share the pads in
/// (table 327).
const NAMES: [&str; 6] = [
    "GPIO_QSPI_SCLK_CTRL",
    "GPIO_QSPI_SS_CTRL",
    "GPIO_QSPI_SD0_CTRL",
    "GPIO_QSPI_SD1_CTRL",
    "GPIO_QSPI_SD2_CTRL",
    "GPIO_QSPI_SD3_CTRL",
];

pub(crate) static RP2040: Variant = Variant {
    bank: |shared| (&shared.qspi, shared.qspi_released),
    pad: |shared, pin| &mut shared.qspi[pin],
    first_ctrl: FIRST_CTRL,
    pads: 6,
    interrupts: None,
};

/// Where the control register of the RP2350's SCLK is, after those of DP and DM
/// (table 850 of its datasheet).
const RP2350_FIRST: u32 = FIRST_CTRL + 2 * 8;

pub(crate) static RP2350: Variant = Variant {
    bank: |shared| (&shared.qspi, shared.qspi_released),
    pad: |shared, pin| &mut shared.qspi[pin],
    first_ctrl: RP2350_FIRST,
    pads: 6,
    interrupts: Some(Interrupts {
        by: "IO_QSPI's interrupts",
        intr: 0x218,
        pins: 8,
        first_pin: 2,
        // And the wake from the DORMANT state.
        processors: 3,
        summary: Some(0x200),
        disabled_measured: false,
        wake_bit: 2,
    }),
};

/// The registers of the RP2040's that the model implements. The others are
/// faults.
pub(crate) const RP2040_REGISTERS: &[Modelled] = &controls(FIRST_CTRL);

/// Those of the RP2350's.
pub(crate) const RP2350_REGISTERS: &[Modelled] = &{
    let [sclk, ss, sd0, sd1, sd2, sd3] = controls(RP2350_FIRST);
    [
        sclk,
        ss,
        sd0,
        sd1,
        sd2,
        sd3,
        Modelled { name: "IRQSUMMARY_PROC0_SECURE", offset: 0x200, reset: None },
        Modelled { name: "IRQSUMMARY_PROC0_NONSECURE", offset: 0x204, reset: None },
        Modelled { name: "IRQSUMMARY_PROC1_SECURE", offset: 0x208, reset: None },
        Modelled { name: "IRQSUMMARY_PROC1_NONSECURE", offset: 0x20C, reset: None },
        Modelled { name: "IRQSUMMARY_DORMANT_WAKE_SECURE", offset: 0x210, reset: None },
        Modelled { name: "IRQSUMMARY_DORMANT_WAKE_NONSECURE", offset: 0x214, reset: None },
        Modelled { name: "INTR", offset: 0x218, reset: None },
        Modelled { name: "PROC0_INTE", offset: 0x21C, reset: Some(0) },
        Modelled { name: "PROC0_INTF", offset: 0x220, reset: Some(0) },
        Modelled { name: "PROC0_INTS", offset: 0x224, reset: None },
        Modelled { name: "PROC1_INTE", offset: 0x228, reset: Some(0) },
        Modelled { name: "PROC1_INTF", offset: 0x22C, reset: Some(0) },
        Modelled { name: "PROC1_INTS", offset: 0x230, reset: None },
        Modelled { name: "DORMANT_WAKE_INTE", offset: 0x234, reset: Some(0) },
        Modelled { name: "DORMANT_WAKE_INTF", offset: 0x238, reset: Some(0) },
        Modelled { name: "DORMANT_WAKE_INTS", offset: 0x23C, reset: None },
    ]
};

/// The pins' control registers, eight bytes apart from `first` on.
const fn controls(first: u32) -> [Modelled; NAMES.len()] {
    let mut registers = [Modelled { name: "", offset: 0, reset: None }; NAMES.len()];
    let mut pin = 0;
    while pin < NAMES.len() {
        let offset = first + 8 * pin as u32;
        registers[pin] = Modelled { name: NAMES[pin], offset, reset: Some(IO_RESET) };
        pin += 1;
    }
    registers
}

#[cfg(all(test, feature = "rp2040"))]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::net::Level;
    use microsim_core::{ComponentFault, Fault, PeripheralFault};

    use crate::tests::{in_u1, release};

    const IO_QSPI: u32 = 0x4001_8000;
    const SCLK_CTRL: u32 = IO_QSPI + 0x04;
    const SD0_CTRL: u32 = IO_QSPI + 0x14;
    const SD0_PAD: u32 = 0x4002_0008;
    const GPIO_HI_OUT: u32 = 0xD000_0030;
    const GPIO_HI_OE: u32 = 0xD000_0040;
    const RESET_SET: u32 = 0x4000_C000 + 0x2000;

    /// SD0's bit in the SIO's registers (table 20).
    const SD0: u32 = 1 << 2;
    const SIO: u32 = 5;
    const NULL: u32 = 31;
    const OUTOVER: u32 = 8;
    const OEOVER: u32 = 12;

    /// A chip with the QSPI bank's pads out of reset.
    fn chip() -> Standalone {
        let mut chip = crate::tests::chip();
        release(&mut chip, "IO_QSPI");
        release(&mut chip, "PADS_QSPI");
        chip
    }

    fn level(chip: &Standalone, pin: &str) -> Level {
        chip.nets().level(chip.pad(pin).unwrap())
    }

    fn unmodelled(what: &'static str) -> Fault {
        in_u1(ComponentFault::Peripheral {
            peripheral: "IO_QSPI".into(),
            fault: PeripheralFault::Unmodelled { what },
        })
    }

    /// After reset every pin of the QSPI bank has the null function and no
    /// override.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f tables 329, 331 and 333 to 336:
    /// FUNCSEL resets to 0x1f, "null", and the overrides to 0.
    #[test]
    fn after_reset_no_pin_has_a_function() {
        let mut chip = chip();
        for pad in 0..6 {
            assert_eq!(chip.read(SCLK_CTRL + 8 * pad, Size::Word), Ok(0x1F), "pad {pad}");
        }
    }

    /// The SIO drives a pin of the QSPI bank only while the pin has the SIO as
    /// its function.
    ///
    /// Section 2.3.1.2: "To drive a pin with the SIO's GPIO registers, the GPIO
    /// multiplexer for this pin must first be configured to select the SIO GPIO
    /// function", and the output enable is "0 for high-impedance, 1 for drive
    /// high/low based on" the output register. Table 333: SIO is function 5 of
    /// SD0.
    #[test]
    fn the_sio_drives_a_pin_that_has_it_as_its_function() {
        let mut chip = chip();
        chip.write(GPIO_HI_OUT, Size::Word, SD0).unwrap();
        chip.write(GPIO_HI_OE, Size::Word, SD0).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::Floating, "no function");
        chip.write(SD0_CTRL, Size::Word, SIO).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::High);
        chip.write(GPIO_HI_OUT, Size::Word, 0).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::Low);
        chip.write(GPIO_HI_OE, Size::Word, 0).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::Floating);
        assert_eq!(level(&chip, "QSPI_SD1"), Level::Floating, "another pin");
    }

    /// OUTOVER passes the function's output through, inverts it, or forces it
    /// low or high.
    ///
    /// Table 333: OUTOVER, bits 9 and 8, is 0 to "drive output from peripheral
    /// signal selected by funcsel", 1 for its inverse, 2 to "drive output low"
    /// and 3 to "drive output high".
    #[test]
    fn the_output_can_be_inverted_or_forced() {
        let mut chip = chip();
        chip.write(GPIO_HI_OE, Size::Word, SD0).unwrap();
        for (out, outover, expected) in [
            (0, 0, Level::Low),
            (SD0, 0, Level::High),
            (0, 1, Level::High),
            (SD0, 1, Level::Low),
            (SD0, 2, Level::Low),
            (0, 3, Level::High),
        ] {
            chip.write(GPIO_HI_OUT, Size::Word, out).unwrap();
            chip.write(SD0_CTRL, Size::Word, outover << OUTOVER | SIO).unwrap();
            assert_eq!(level(&chip, "QSPI_SD0"), expected, "OUTOVER {outover}, out {out}");
        }
    }

    /// OEOVER passes the function's output enable through, inverts it, or
    /// forces it off or on.
    ///
    /// Table 333: OEOVER, bits 13 and 12, is 0 to "drive output enable from
    /// peripheral signal selected by funcsel", 1 for its inverse, 2 to "disable
    /// output" and 3 to "enable output".
    #[test]
    fn the_output_enable_can_be_inverted_or_forced() {
        let mut chip = chip();
        chip.write(GPIO_HI_OUT, Size::Word, SD0).unwrap();
        for (oe, oeover, expected) in [
            (0, 0, Level::Floating),
            (SD0, 0, Level::High),
            (0, 1, Level::High),
            (SD0, 1, Level::Floating),
            (SD0, 2, Level::Floating),
            (0, 3, Level::High),
        ] {
            chip.write(GPIO_HI_OE, Size::Word, oe).unwrap();
            chip.write(SD0_CTRL, Size::Word, oeover << OEOVER | SIO).unwrap();
            assert_eq!(level(&chip, "QSPI_SD0"), expected, "OEOVER {oeover}, oe {oe}");
        }
    }

    /// A pin with the null function and its output forced on drives an unknown
    /// level.
    ///
    /// The datasheet gives no output level for the null function. The level is
    /// known only when the output is forced too.
    #[test]
    fn a_pin_without_a_function_forced_to_drive_has_an_unknown_level() {
        let mut chip = chip();
        chip.write(SD0_CTRL, Size::Word, 3 << OEOVER | NULL).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::Unknown);
        chip.write(SD0_CTRL, Size::Word, 3 << OEOVER | 2 << OUTOVER | NULL).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::Low);
    }

    /// A pad with its output disabled only pulls its pin, whatever the function
    /// drives.
    ///
    /// Table 352: OD, bit 7 of the pad's control, is "Output disable. Has
    /// priority over output enable from peripherals". Section 2.19.4: a pull
    /// sets "the output signal level when the output driver is disabled".
    #[test]
    fn a_pad_with_its_output_disabled_only_pulls() {
        let mut chip = chip();
        chip.write(SD0_CTRL, Size::Word, 3 << OEOVER | 3 << OUTOVER | SIO).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::High);
        chip.write(SD0_PAD, Size::Word, 0x80 | 0x56).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::Low);
        chip.write(SD0_PAD, Size::Word, 0x56).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::High);
    }

    /// The reserved bits of a pin's control register read as 0 whatever is
    /// written.
    ///
    /// Table 333: bits 31, 30, 27 to 18, 15, 14, 11, 10 and 7 to 5 are
    /// reserved, and IRQOVER is bits 29 and 28.
    #[test]
    fn the_reserved_bits_of_a_control_register_stay_clear() {
        let mut chip = chip();
        chip.write(SD0_CTRL, Size::Word, 0xFFFC_FFFF).unwrap();
        assert_eq!(chip.read(SD0_CTRL, Size::Word), Ok(0x3000_331F));
    }

    /// A pin with the XIP function follows the SSI's output, through the pin's
    /// overrides.
    ///
    /// Table 329: XIP is function 0 of SCLK, "xip_sclk". Section 4.10.2.1:
    /// QSPI_SCLK is "Connected to output clock sclk_out", which "is held in an
    /// inactive state" while no transfer is in progress (section 4.10.4).
    /// Section 4.10.10.1: SCPOL "determines whether the inactive state
    /// of the serial clock is high or low". Table 604: SCPOL is bit 7 of the
    /// SSI's CTRLR0.
    #[test]
    fn a_pin_with_the_xip_function_follows_the_ssi() {
        const SSI_CTRLR0: u32 = 0x1800_0000;
        let mut chip = chip();
        chip.write(SSI_CTRLR0, Size::Word, 1 << 7).unwrap();
        assert_eq!(level(&chip, "QSPI_SCLK"), Level::Low, "no function, and pulled down");
        chip.write(SCLK_CTRL, Size::Word, 0).unwrap();
        assert_eq!(level(&chip, "QSPI_SCLK"), Level::High);
        chip.write(SSI_CTRLR0, Size::Word, 0).unwrap();
        assert_eq!(level(&chip, "QSPI_SCLK"), Level::Low);
        chip.write(SCLK_CTRL, Size::Word, 1 << OUTOVER).unwrap();
        assert_eq!(level(&chip, "QSPI_SCLK"), Level::High, "inverted");
    }

    /// Selecting a function that a pin of the QSPI bank does not have faults.
    ///
    /// Table 282: a pin of the QSPI bank has the functions XIP, 0, and SIO, 5.
    #[test]
    fn a_function_that_a_pin_lacks_is_not_modelled() {
        let mut chip = chip();
        for function in (1..31).filter(|&function| function != SIO) {
            assert_eq!(
                chip.write(SD0_CTRL, Size::Word, function),
                Err(unmodelled("a function that the pin does not have")),
                "function {function}"
            );
        }
        assert_eq!(chip.read(SD0_CTRL, Size::Word), Ok(0x1F));
    }

    /// An override of a pin's input faults.
    ///
    /// Table 333: INOVER, bits 17 and 16, inverts or forces "the peri input".
    /// Whether the SIO's input register is behind it, the datasheet does not
    /// say.
    #[test]
    fn an_override_of_the_input_is_not_modelled() {
        let mut chip = chip();
        assert_eq!(
            chip.write(SD0_CTRL, Size::Word, 1 << 16 | NULL),
            Err(unmodelled("an override of a pin's input"))
        );
    }

    /// Pins stop driving while IO_QSPI is in reset, and come out of it with the
    /// reset values.
    ///
    /// Section 2.14.3, table 202: a set bit of RESET "means the peripheral is
    /// in reset". Table 203: IO_QSPI is bit 6. Table 333 gives the register
    /// after reset.
    #[test]
    fn pins_whose_function_select_is_put_into_reset_stop_driving() {
        let mut chip = chip();
        chip.write(SD0_CTRL, Size::Word, 3 << OEOVER | 3 << OUTOVER | SIO).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::High);
        chip.write(RESET_SET, Size::Word, 1 << 6).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::Floating);
        release(&mut chip, "IO_QSPI");
        assert_eq!(chip.read(SD0_CTRL, Size::Word), Ok(0x1F));
    }

    /// A reset of the whole chip stops the pins of the QSPI bank driving.
    ///
    /// Section 2.12.5: "The chip can also be reset by taking its RUN pin low".
    /// Tables 29, 33 and 333 give the registers after reset.
    #[test]
    fn a_reset_of_the_chip_stops_the_pins_driving() {
        let mut chip = chip();
        chip.write(GPIO_HI_OUT, Size::Word, SD0).unwrap();
        chip.write(GPIO_HI_OE, Size::Word, SD0).unwrap();
        chip.write(SD0_CTRL, Size::Word, SIO).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::High);
        chip.reset(Reset::External).unwrap();
        assert_eq!(level(&chip, "QSPI_SD0"), Level::Floating);
        assert_eq!(chip.read(GPIO_HI_OUT, Size::Word), Ok(0));
        assert_eq!(chip.read(GPIO_HI_OE, Size::Word), Ok(0));
    }

    /// The pins' status registers and the interrupt registers fault, naming the
    /// register.
    ///
    /// Table 327: each pin's status register is before its control register,
    /// and INTR follows the last.
    #[test]
    fn the_status_and_interrupt_registers_have_no_model() {
        let mut chip = chip();
        for (offset, name) in [(0x00, "GPIO_QSPI_SCLK_STATUS"), (0x30, "INTR")] {
            let register = Some(name.into());
            assert_eq!(
                chip.read(IO_QSPI + offset, Size::Word),
                Err(in_u1(ComponentFault::Peripheral {
                    peripheral: "IO_QSPI".into(),
                    fault: PeripheralFault::NoModel { register, offset }
                }))
            );
        }
    }
}
