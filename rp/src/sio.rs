//! The SIO, the single-cycle IO block: RP2040 datasheet section 2.3.1.
//!
//! CPUID and GPIO_HI_IN are modelled. The chip has one processor here,
//! core 0, so CPUID reads 0. On the chip, core 1 sleeps in the boot ROM
//! until core 0 wakes it through the SIO's FIFOs, which have no model.
//!
//! GPIO_HI_IN reads the pins of the QSPI bank through their pads, see
//! [`crate::pad`]: "the input is always connected, so software can check
//! the state of GPIOs at any time" (table 283). The SIO cannot drive them
//! yet.

use microsim_core::peripheral::BusCx;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const CPUID: u32 = 0x000;
const GPIO_HI_IN: u32 = 0x008;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CPUID", offset: CPUID, reset: None },
    Modelled { name: "GPIO_HI_IN", offset: GPIO_HI_IN, reset: None },
];

#[derive(Default)]
pub(crate) struct Sio;

impl Block for Sio {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        match offset {
            // "Value is 0 when read from processor core 0" (table 18).
            CPUID => Ok(0),
            // "Input value on QSPI IO in order 0..5: SCLK, SSn, SD0, SD1,
            // SD2, SD3" (table 20).
            GPIO_HI_IN => {
                let mut value = 0;
                for (bit, pad) in cx.shared::<Shared>().qspi.into_iter().enumerate() {
                    value |= u32::from(pad.input("the SIO's GPIO_HI_IN", cx)?) << bit;
                }
                Ok(value)
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, _: &mut BusCx) -> Result<(), Refused> {
        let _ = value;
        match offset {
            // Read-only in table 18, which does not say what a write does.
            CPUID => Err(Refused::Unmodelled("a write to the read-only CPUID")),
            // Read-only in table 20, likewise.
            GPIO_HI_IN => Err(Refused::Unmodelled("a write to the read-only GPIO_HI_IN")),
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

    const SIO: u32 = 0xD000_0000;

    fn chip() -> Standalone {
        crate::tests::chip()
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

/// GPIO_HI_IN, at the pins.
#[cfg(test)]
mod pin_tests {
    use microsim_arm::mcu::Standalone;
    use microsim_core::chip::BuildError;
    use microsim_core::peripheral::Size;
    use microsim_core::sim::net::{Drive, DriverId};
    use microsim_core::sim::{Sim, Time};
    use microsim_core::{Fault, FindingKind};

    use crate::rp2040::{self, Config};
    use crate::tests::{release, rom};

    const GPIO_HI_IN: u32 = 0xD000_0008;
    const PADS_QSPI: u32 = 0x4002_0000;

    /// A chip with a part of the board on its pin `name`.
    fn wired(name: &str) -> (Standalone, DriverId) {
        let mut sim = Sim::new();
        let wire = sim.add_net("WIRE");
        let other = sim.add_driver(wire);
        let id = rp2040::add_to(&mut sim, Config::new(&rom()).pin(name, wire)).unwrap();
        (Standalone { sim, id }, other)
    }

    fn drive(chip: &mut Standalone, driver: DriverId, drive: Drive) {
        let now = chip.sim.now();
        chip.schedule_drive(driver, drive, now + Time::from_us(1));
        chip.sim.run_to(now + Time::from_us(2)).unwrap();
    }

    /// RP2040-datasheet build 4c5ccacb2c2f table 20: "Input value on QSPI
    /// IO in order 0..5: SCLK, SSn, SD0, SD1, SD2, SD3". After reset SS is
    /// pulled up and SCLK down (tables 351 and 356), and the pins that
    /// float, with nothing connected, read as 0.
    #[test]
    fn with_nothing_connected_only_the_chip_select_reads_high() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(GPIO_HI_IN, Size::Word), Ok(0b00_0010));
        assert_eq!(chip.sim.findings(), []);
    }

    /// Table 20, bit by bit. The boot ROM reads the chip select pin this
    /// way, section 2.8.1: "Check if SPI CS pin is tied low".
    #[test]
    fn each_pin_reads_in_its_bit() {
        for (bit, name) in rp2040::PINS.into_iter().enumerate() {
            let (mut chip, other) = wired(name);
            drive(&mut chip, other, Drive::High);
            assert_eq!(chip.read(GPIO_HI_IN, Size::Word), Ok(0b00_0010 | 1 << bit), "{name}");
            drive(&mut chip, other, Drive::Low);
            assert_eq!(chip.read(GPIO_HI_IN, Size::Word), Ok(0b00_0010 & !(1 << bit)), "{name}");
        }
    }

    /// A floating input is noise on hardware. SD0 has no pull after reset
    /// (table 352).
    #[test]
    fn reading_a_floating_pin_that_something_is_connected_to_is_a_finding() {
        let (mut chip, _) = wired("QSPI_SD0");
        assert_eq!(
            chip.read(GPIO_HI_IN, Size::Word),
            Err(Fault::Finding {
                kind: FindingKind::FloatingInput,
                net: "WIRE".into(),
                time: Time::ZERO,
                by: "the SIO's GPIO_HI_IN"
            })
        );
    }

    /// Tables 351 to 356: IE, bit 6, is "Input enable". What the SIO reads
    /// of a pad without it, the datasheet does not say.
    #[test]
    fn reading_a_pin_whose_input_is_disabled_is_not_modelled() {
        let mut chip = crate::tests::chip();
        release(&mut chip, "PADS_QSPI");
        chip.write(PADS_QSPI + 0x08, Size::Word, 0x12).unwrap();
        let what = "a read of a pin whose pad has its input disabled";
        assert_eq!(
            chip.read(GPIO_HI_IN, Size::Word),
            Err(Fault::UnmodelledIn { peripheral: "SIO".into(), what })
        );
    }

    /// Table 20: GPIO_HI_IN is read-only.
    #[test]
    fn a_write_to_the_input_register_is_not_modelled() {
        let mut chip = crate::tests::chip();
        let what = "a write to the read-only GPIO_HI_IN";
        assert_eq!(
            chip.write(GPIO_HI_IN, Size::Word, 0),
            Err(Fault::UnmodelledIn { peripheral: "SIO".into(), what })
        );
    }

    /// A board cannot wire a pin the chip does not have.
    #[test]
    fn a_board_cannot_wire_a_pin_the_chip_lacks() {
        let mut sim = Sim::new();
        let wire = sim.add_net("WIRE");
        let config = Config::new(&rom()).pin("QSPI_SD4", wire);
        let Err(BuildError::NoSuchPin(error)) = rp2040::add_to(&mut sim, config) else {
            panic!("the chip was built");
        };
        assert_eq!((&error.chip[..], &error.pin[..]), ("RP2040", "QSPI_SD4"));
        assert_eq!(error.pins, rp2040::PINS);
    }
}
