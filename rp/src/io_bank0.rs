//! The function select and overrides of the user bank's pins: RP2040
//! datasheet section 2.19.6.1.
//!
//! The registers are those of the pads the peripherals share, see
//! [`crate::pad`]. A write changes what the pin is driven to at once.
//!
//! An `async` function, [`follow`], passes the signals between the pins
//! and the UARTs: a pin that is a UART's transmit data follows the UART's
//! output, and a UART's receive data follows the pin that has the
//! function. "If the same peripheral input is connected to multiple
//! GPIOs, the peripheral sees the logical OR of these GPIO inputs"
//! (section 2.19.2). With no pin, nothing drives the receive data.
//!
//! The status registers and the pins' interrupts have no model.

use microsim_core::peripheral::BusCx;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, DriverId, NetId};

use crate::Shared;
use crate::bus::{Block, Bus, Modelled, Refused};
use crate::pad::{GPIOS, IO_BITS, IO_RESET};

/// GPIO0's control register. The others follow, eight bytes apart (table
/// 284).
const GPIO0_CTRL: u32 = 0x004;

const NAMES: [&str; GPIOS.len()] = [
    "GPIO0_CTRL",
    "GPIO1_CTRL",
    "GPIO2_CTRL",
    "GPIO3_CTRL",
    "GPIO4_CTRL",
    "GPIO5_CTRL",
    "GPIO6_CTRL",
    "GPIO7_CTRL",
    "GPIO8_CTRL",
    "GPIO9_CTRL",
    "GPIO10_CTRL",
    "GPIO11_CTRL",
    "GPIO12_CTRL",
    "GPIO13_CTRL",
    "GPIO14_CTRL",
    "GPIO15_CTRL",
    "GPIO16_CTRL",
    "GPIO17_CTRL",
    "GPIO18_CTRL",
    "GPIO19_CTRL",
    "GPIO20_CTRL",
    "GPIO21_CTRL",
    "GPIO22_CTRL",
    "GPIO23_CTRL",
    "GPIO24_CTRL",
    "GPIO25_CTRL",
    "GPIO26_CTRL",
    "GPIO27_CTRL",
    "GPIO28_CTRL",
    "GPIO29_CTRL",
];

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &{
    let mut registers = [Modelled { name: "", offset: 0, reset: None }; NAMES.len()];
    let mut pad = 0;
    while pad < NAMES.len() {
        let offset = GPIO0_CTRL + 8 * pad as u32;
        registers[pad] = Modelled { name: NAMES[pad], offset, reset: Some(IO_RESET) };
        pad += 1;
    }
    registers
};

#[derive(Clone, Default)]
pub(crate) struct IoBank0 {
    /// What a pin met that has no model.
    failed: Option<&'static str>,
}

impl IoBank0 {
    /// Have the pins and the UARTs' receive data, which `rx` drive, as the
    /// function selects say. Returns the pins that are receive data.
    fn route(&mut self, rx: [DriverId; 2], cx: &mut BusCx) -> Vec<NetId> {
        let (mut levels, mut inputs) = ([None; 2], Vec::new());
        for pad in cx.shared::<Shared>().bank0 {
            pad.settle(cx);
            let Some(uart) = pad.receives_for() else { continue };
            inputs.push(pad.net);
            let by = ["UART0's receive data", "UART1's receive data"][uart];
            let level = pad.input(by, cx).unwrap_or_else(|_| {
                self.failed = Some("a UART's receive data from a pad with its input disabled");
                false
            });
            levels[uart] = Some(levels[uart].unwrap_or(false) | level);
        }
        for (driver, level) in rx.into_iter().zip(levels) {
            let drive = match level {
                Some(true) => Drive::High,
                Some(false) => Drive::Low,
                None => Drive::HighZ,
            };
            if cx.nets.drive_of(driver) != drive {
                cx.drive(driver, drive);
            }
        }
        inputs
    }
}

/// Pass the signals between the pins and the UARTs, and again whenever a
/// function select is written, a UART's output, one of the nets `tx`,
/// changes, or a pin that is receive data does. `rx` drive the UARTs'
/// receive data.
pub(crate) async fn follow(cx: Cx<Bus<IoBank0>>, tx: [NetId; 2], rx: [DriverId; 2]) {
    loop {
        let inputs = cx.access(|bank, bus| bank.block.route(rx, bus));
        let mut waits: Vec<_> = inputs.into_iter().chain(tx).map(|net| cx.changed(net)).collect();
        waits.push(cx.written());
        first(waits).await;
    }
}

/// The place of the pad whose control register is at `offset`.
fn pad(offset: u32) -> Result<usize, Refused> {
    let from_first = offset.checked_sub(GPIO0_CTRL).ok_or(Refused::NoModel)?;
    match (from_first % 8, (from_first / 8) as usize) {
        (0, pad) if pad < NAMES.len() => Ok(pad),
        _ => Err(Refused::NoModel),
    }
}

impl Block for IoBank0 {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        Ok(cx.shared::<Shared>().bank0[pad(offset)?].io)
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        if let Some(what) = self.failed {
            return Err(Refused::Unmodelled(what));
        }
        let pad = pad(offset)?;
        let io = value & IO_BITS;
        cx.shared::<Shared>().bank0[pad].check_io(io)?;
        let pad = &mut cx.shared_mut::<Shared>().bank0[pad];
        pad.io = io;
        let pad = *pad;
        pad.settle(cx);
        Ok(())
    }

    /// The pads are the chip's, which resets them. See [`Shared::hold`].
    fn reset(&mut self) {
        self.failed = None;
    }
}

#[cfg(test)]
mod tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::Fault;
    use microsim_core::peripheral::{Reset, Size};
    use microsim_core::sim::net::Level;

    use crate::tests::release;

    const IO_BANK0: u32 = 0x4001_4000;
    const GPIO0_CTRL: u32 = IO_BANK0 + 0x04;
    const GPIO25_CTRL: u32 = IO_BANK0 + 0xCC;
    const GPIO25_PAD: u32 = 0x4001_C068;
    const GPIO_OUT: u32 = 0xD000_0010;
    const GPIO_OE: u32 = 0xD000_0020;
    const RESET_SET: u32 = 0x4000_C000 + 0x2000;

    /// GPIO25's bit in the SIO's registers (table 21).
    const GPIO25: u32 = 1 << 25;
    const SIO: u32 = 5;
    const NULL: u32 = 31;
    const OUTOVER: u32 = 8;
    const OEOVER: u32 = 12;

    /// A chip with the user bank's pads out of reset, and GPIO25 without
    /// its pull.
    fn chip() -> Standalone {
        let mut chip = crate::tests::chip();
        release(&mut chip, "IO_BANK0");
        release(&mut chip, "PADS_BANK0");
        chip.write(GPIO25_PAD, Size::Word, 0x52).unwrap();
        chip
    }

    fn level(chip: &Standalone, pin: &str) -> Level {
        chip.nets().level(chip.pin(pin).unwrap())
    }

    fn unmodelled(what: &'static str) -> Fault {
        Fault::UnmodelledIn { peripheral: "IO_BANK0".into(), what }
    }

    /// After reset every pin of the user bank has the null function and no override.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 286: the registers of GPIO0 to GPIO29, at offsets
    /// 0x004 to 0x0ec (table 284), reset with FUNCSEL at 0x1f, "null", and the overrides at 0.
    #[test]
    fn after_reset_no_pin_has_a_function() {
        let mut chip = chip();
        for pad in 0..30 {
            assert_eq!(chip.read(GPIO0_CTRL + 8 * pad, Size::Word), Ok(0x1F), "GPIO{pad}");
        }
    }

    /// The SIO drives a pin of the user bank only while the pin has the SIO as its function.
    ///
    /// Section 2.3.1.2: "To drive a pin with the SIO's GPIO registers, the GPIO multiplexer for
    /// this pin must first be configured to select the SIO GPIO function", and the output enable is
    /// "0 for high-impedance, 1 for drive high/low based on" the output register. Table 280: SIO is
    /// function 5 of every pin of the user bank.
    #[test]
    fn the_sio_drives_a_pin_that_has_it_as_its_function() {
        let mut chip = chip();
        chip.write(GPIO_OUT, Size::Word, GPIO25).unwrap();
        chip.write(GPIO_OE, Size::Word, GPIO25).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Floating, "no function");
        chip.write(GPIO25_CTRL, Size::Word, SIO).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
        chip.write(GPIO_OUT, Size::Word, 0).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Low);
        chip.write(GPIO_OE, Size::Word, 0).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Floating);
    }

    /// Each pin of the user bank is driven from its own bit of the SIO's registers.
    ///
    /// Tables 21 and 25: bits 29 to 0 of GPIO_OUT and GPIO_OE are for "GPIO0...29".
    #[test]
    fn each_pin_is_driven_from_its_own_bit() {
        let mut chip = chip();
        for pad in 0..30 {
            chip.write(GPIO0_CTRL + 8 * pad, Size::Word, SIO).unwrap();
        }
        chip.write(GPIO_OE, Size::Word, 0x3FFF_FFFF).unwrap();
        for (bit, name) in crate::rp2040::GPIOS.into_iter().enumerate() {
            chip.write(GPIO_OUT, Size::Word, 1 << bit).unwrap();
            for (other, other_name) in crate::rp2040::GPIOS.into_iter().enumerate() {
                let expected = if other == bit { Level::High } else { Level::Low };
                assert_eq!(level(&chip, other_name), expected, "{other_name} with {name} high");
            }
        }
    }

    /// OUTOVER passes the function's output through, inverts it, or forces it low or high.
    ///
    /// Table 286: OUTOVER, bits 9 and 8, is 0 to "drive output from peripheral signal selected by
    /// funcsel", 1 for its inverse, 2 to "drive output low" and 3 to "drive output high".
    #[test]
    fn the_output_can_be_inverted_or_forced() {
        let mut chip = chip();
        chip.write(GPIO_OE, Size::Word, GPIO25).unwrap();
        for (out, outover, expected) in [
            (0, 0, Level::Low),
            (GPIO25, 0, Level::High),
            (0, 1, Level::High),
            (GPIO25, 1, Level::Low),
            (GPIO25, 2, Level::Low),
            (0, 3, Level::High),
        ] {
            chip.write(GPIO_OUT, Size::Word, out).unwrap();
            chip.write(GPIO25_CTRL, Size::Word, outover << OUTOVER | SIO).unwrap();
            assert_eq!(level(&chip, "GPIO25"), expected, "OUTOVER {outover}, out {out}");
        }
    }

    /// OEOVER passes the function's output enable through, inverts it, or forces it off or on.
    ///
    /// Table 286: OEOVER, bits 13 and 12, is 0 to "drive output enable from peripheral signal
    /// selected by funcsel", 1 for its inverse, 2 to "disable output" and 3 to "enable output".
    #[test]
    fn the_output_enable_can_be_inverted_or_forced() {
        let mut chip = chip();
        chip.write(GPIO_OUT, Size::Word, GPIO25).unwrap();
        for (oe, oeover, expected) in [
            (0, 0, Level::Floating),
            (GPIO25, 0, Level::High),
            (0, 1, Level::High),
            (GPIO25, 1, Level::Floating),
            (GPIO25, 2, Level::Floating),
            (0, 3, Level::High),
        ] {
            chip.write(GPIO_OE, Size::Word, oe).unwrap();
            chip.write(GPIO25_CTRL, Size::Word, oeover << OEOVER | SIO).unwrap();
            assert_eq!(level(&chip, "GPIO25"), expected, "OEOVER {oeover}, oe {oe}");
        }
    }

    /// A pad with its output disabled only pulls its pin, whatever the function drives.
    ///
    /// Table 346: OD, bit 7 of the pad's control, is "Output disable. Has priority over output
    /// enable from peripherals". Section 2.19.4: a pull sets "the output signal level when the
    /// output driver is disabled".
    #[test]
    fn a_pad_with_its_output_disabled_only_pulls() {
        let mut chip = chip();
        chip.write(GPIO25_CTRL, Size::Word, 3 << OEOVER | 3 << OUTOVER | SIO).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
        chip.write(GPIO25_PAD, Size::Word, 0x80 | 0x56).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Low);
        chip.write(GPIO25_PAD, Size::Word, 0x56).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
    }

    /// The reserved bits of a pin's control register read as 0 whatever is written.
    ///
    /// Table 286: bits 31, 30, 27 to 18, 15, 14, 11, 10 and 7 to 5 are reserved, and IRQOVER is
    /// bits 29 and 28.
    #[test]
    fn the_reserved_bits_of_a_control_register_stay_clear() {
        let mut chip = chip();
        chip.write(GPIO25_CTRL, Size::Word, 0xFFFC_FFFF).unwrap();
        assert_eq!(chip.read(GPIO25_CTRL, Size::Word), Ok(0x3000_331F));
    }

    /// A pin with a UART's transmit data as its function is driven with it, and one with its
    /// receive data is not driven.
    ///
    /// Table 280: function 2 of GPIO0 is UART0 TX, and of GPIO1 UART0 RX. A UART that sends
    /// nothing has its transmit data high, the marking state. That it is so in reset too is the
    /// model's.
    #[test]
    fn a_pin_with_a_uart_as_its_function_is_its_transmit_or_receive_data() {
        let mut chip = chip();
        chip.write(IO_BANK0 + 0x04, Size::Word, 2).unwrap();
        chip.write(IO_BANK0 + 0x0C, Size::Word, 2).unwrap();
        assert_eq!(level(&chip, "GPIO0"), Level::High);
        assert_eq!(level(&chip, "GPIO1"), Level::Low, "pulled down");
        chip.write(IO_BANK0 + 0x04, Size::Word, 1 << OUTOVER | 2).unwrap();
        assert_eq!(level(&chip, "GPIO0"), Level::Low, "inverted");
        chip.write(IO_BANK0 + 0x04, Size::Word, NULL).unwrap();
        assert_eq!(level(&chip, "GPIO0"), Level::Low, "pulled down");
    }

    /// Selecting a UART on a pin that is its CTS or RTS faults.
    ///
    /// Table 280: function 2 of GPIO2 is UART0 CTS and of GPIO3 UART0 RTS. Hardware flow control
    /// has no model.
    #[test]
    fn a_pin_for_hardware_flow_control_is_not_modelled() {
        let mut chip = chip();
        for pin in [2, 3, 6, 7, 26, 27] {
            assert_eq!(
                chip.write(GPIO0_CTRL + 8 * pin, Size::Word, 2),
                Err(unmodelled("a pin for a UART's hardware flow control")),
                "GPIO{pin}"
            );
        }
    }

    /// A UART's receive data from a pad whose input is disabled faults at the next access.
    ///
    /// Table 346: IE, bit 6 of a pad's control, is "Input enable". What a peripheral gets from a
    /// pad without it, the datasheet does not say.
    #[test]
    fn receive_data_from_a_pad_with_its_input_disabled_is_not_modelled() {
        let mut chip = chip();
        chip.write(0x4001_C008, Size::Word, 0x16).unwrap();
        chip.write(IO_BANK0 + 0x0C, Size::Word, 2).unwrap();
        let what = "a UART's receive data from a pad with its input disabled";
        assert_eq!(chip.read(IO_BANK0 + 0x0C, Size::Word), Err(unmodelled(what)));
    }

    /// Selecting a function other than the SIO, a UART and none faults.
    ///
    /// Table 280 has the functions of the user bank's pins: SPI, I2C, PWM, PIO, the clocks and USB
    /// besides the UART, function 2, and the SIO, function 5. Table 286 has function 0 as JTAG.
    #[test]
    fn a_function_other_than_the_sio_and_a_uart_is_not_modelled() {
        let mut chip = chip();
        for function in (0..31).filter(|&function| function != SIO && function != 2) {
            assert_eq!(
                chip.write(GPIO25_CTRL, Size::Word, function),
                Err(unmodelled("a function of a pin other than the SIO and a UART")),
                "function {function}"
            );
        }
        assert_eq!(chip.read(GPIO25_CTRL, Size::Word), Ok(0x1F));
    }

    /// An override of a pin's input faults.
    ///
    /// Table 286: INOVER, bits 17 and 16, inverts or forces "the peri input". Whether the SIO's
    /// input register is behind it, the datasheet does not say.
    #[test]
    fn an_override_of_the_input_is_not_modelled() {
        let mut chip = chip();
        assert_eq!(
            chip.write(GPIO25_CTRL, Size::Word, 1 << 16 | NULL),
            Err(unmodelled("an override of a pin's input"))
        );
    }

    /// Pins stop driving while IO_BANK0 is in reset, and come out of it with the reset values.
    ///
    /// Section 2.14.3, table 202: a set bit of RESET "means the peripheral is in reset". Table 203:
    /// IO_BANK0 is bit 5. Table 286 gives the register after reset.
    #[test]
    fn pins_whose_function_select_is_put_into_reset_stop_driving() {
        let mut chip = chip();
        chip.write(GPIO25_CTRL, Size::Word, 3 << OEOVER | 3 << OUTOVER | SIO).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
        chip.write(RESET_SET, Size::Word, 1 << 5).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Floating);
        release(&mut chip, "IO_BANK0");
        assert_eq!(chip.read(GPIO25_CTRL, Size::Word), Ok(0x1F));
    }

    /// A reset of the whole chip stops the pins of the user bank driving.
    ///
    /// Section 2.12.5: "The chip can also be reset by taking its RUN pin low". Tables 21, 25, 286
    /// and 346 give the registers after reset, with the pad pulling down.
    #[test]
    fn a_reset_of_the_chip_stops_the_pins_driving() {
        let mut chip = chip();
        chip.write(GPIO_OUT, Size::Word, GPIO25).unwrap();
        chip.write(GPIO_OE, Size::Word, GPIO25).unwrap();
        chip.write(GPIO25_CTRL, Size::Word, SIO).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::High);
        chip.reset(Reset::External).unwrap();
        assert_eq!(level(&chip, "GPIO25"), Level::Low);
        assert_eq!(chip.read(GPIO_OUT, Size::Word), Ok(0));
        assert_eq!(chip.read(GPIO_OE, Size::Word), Ok(0));
    }

    /// The pins' status registers and the interrupt registers fault, naming the register.
    ///
    /// Table 284: each pin's status register is before its control register, and INTR0 follows
    /// the last, at 0x0f0.
    #[test]
    fn the_status_and_interrupt_registers_have_no_model() {
        let mut chip = chip();
        for (offset, name) in [(0x00, "GPIO0_STATUS"), (0xF0, "INTR0")] {
            let register = Some(name.into());
            assert_eq!(
                chip.read(IO_BANK0 + offset, Size::Word),
                Err(Fault::NoModel { peripheral: "IO_BANK0".into(), register, offset })
            );
        }
    }
}
