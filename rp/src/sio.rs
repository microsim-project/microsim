//! The SIO, the single-cycle IO block: RP2040 datasheet section 2.3.1.
//!
//! CPUID, the registers of the QSPI bank's pins and the spinlocks are
//! modelled. The chip has one processor here, core 0, so CPUID reads 0.
//! On the chip, core 1 sleeps in the boot ROM until core 0 wakes it
//! through the SIO's FIFOs, which have no model.
//!
//! GPIO_HI_IN reads the pins of the QSPI bank through their pads, see
//! [`crate::pad`]: "the input is always connected, so software can check
//! the state of GPIOs at any time" (table 283). GPIO_HI_OUT and GPIO_HI_OE
//! give the pins their output levels and output enables, which reach a pin
//! that has the SIO as its function (section 2.3.1.2).
//!
//! A spinlock is claimed by a read and released by a write (section
//! 2.3.1.3). With one processor, a claim only fails for a lock that the
//! firmware holds already.

use microsim_core::peripheral::BusCx;

use crate::Shared;
use crate::bus::{Block, Modelled, Refused};

const CPUID: u32 = 0x000;
const GPIO_HI_IN: u32 = 0x008;
/// GPIO_HI_OUT, then its aliases that set, clear and toggle bits (table
/// 17). GPIO_HI_OE and its aliases follow in the same order.
const GPIO_HI_OUT: u32 = 0x030;
const GPIO_HI_OE: u32 = 0x040;
const GPIO_HI_OE_XOR: u32 = 0x04C;
const SPINLOCK_ST: u32 = 0x05C;
const SPINLOCK0: u32 = 0x100;
const SPINLOCK31: u32 = 0x17C;

/// The QSPI bank's pins, one bit each.
const PINS: u32 = 0x3F;

/// The registers the model implements. The others are faults.
pub(crate) const REGISTERS: &[Modelled] = &[
    Modelled { name: "CPUID", offset: CPUID, reset: None },
    Modelled { name: "GPIO_HI_IN", offset: GPIO_HI_IN, reset: None },
    Modelled { name: "GPIO_HI_OUT", offset: 0x030, reset: Some(0) },
    Modelled { name: "GPIO_HI_OUT_SET", offset: 0x034, reset: None },
    Modelled { name: "GPIO_HI_OUT_CLR", offset: 0x038, reset: None },
    Modelled { name: "GPIO_HI_OUT_XOR", offset: 0x03C, reset: None },
    Modelled { name: "GPIO_HI_OE", offset: 0x040, reset: Some(0) },
    Modelled { name: "GPIO_HI_OE_SET", offset: 0x044, reset: None },
    Modelled { name: "GPIO_HI_OE_CLR", offset: 0x048, reset: None },
    Modelled { name: "GPIO_HI_OE_XOR", offset: 0x04C, reset: None },
    Modelled { name: "SPINLOCK_ST", offset: SPINLOCK_ST, reset: Some(0) },
    Modelled { name: "SPINLOCK0", offset: 0x100, reset: Some(0) },
    Modelled { name: "SPINLOCK1", offset: 0x104, reset: Some(0) },
    Modelled { name: "SPINLOCK2", offset: 0x108, reset: Some(0) },
    Modelled { name: "SPINLOCK3", offset: 0x10c, reset: Some(0) },
    Modelled { name: "SPINLOCK4", offset: 0x110, reset: Some(0) },
    Modelled { name: "SPINLOCK5", offset: 0x114, reset: Some(0) },
    Modelled { name: "SPINLOCK6", offset: 0x118, reset: Some(0) },
    Modelled { name: "SPINLOCK7", offset: 0x11c, reset: Some(0) },
    Modelled { name: "SPINLOCK8", offset: 0x120, reset: Some(0) },
    Modelled { name: "SPINLOCK9", offset: 0x124, reset: Some(0) },
    Modelled { name: "SPINLOCK10", offset: 0x128, reset: Some(0) },
    Modelled { name: "SPINLOCK11", offset: 0x12c, reset: Some(0) },
    Modelled { name: "SPINLOCK12", offset: 0x130, reset: Some(0) },
    Modelled { name: "SPINLOCK13", offset: 0x134, reset: Some(0) },
    Modelled { name: "SPINLOCK14", offset: 0x138, reset: Some(0) },
    Modelled { name: "SPINLOCK15", offset: 0x13c, reset: Some(0) },
    Modelled { name: "SPINLOCK16", offset: 0x140, reset: Some(0) },
    Modelled { name: "SPINLOCK17", offset: 0x144, reset: Some(0) },
    Modelled { name: "SPINLOCK18", offset: 0x148, reset: Some(0) },
    Modelled { name: "SPINLOCK19", offset: 0x14c, reset: Some(0) },
    Modelled { name: "SPINLOCK20", offset: 0x150, reset: Some(0) },
    Modelled { name: "SPINLOCK21", offset: 0x154, reset: Some(0) },
    Modelled { name: "SPINLOCK22", offset: 0x158, reset: Some(0) },
    Modelled { name: "SPINLOCK23", offset: 0x15c, reset: Some(0) },
    Modelled { name: "SPINLOCK24", offset: 0x160, reset: Some(0) },
    Modelled { name: "SPINLOCK25", offset: 0x164, reset: Some(0) },
    Modelled { name: "SPINLOCK26", offset: 0x168, reset: Some(0) },
    Modelled { name: "SPINLOCK27", offset: 0x16c, reset: Some(0) },
    Modelled { name: "SPINLOCK28", offset: 0x170, reset: Some(0) },
    Modelled { name: "SPINLOCK29", offset: 0x174, reset: Some(0) },
    Modelled { name: "SPINLOCK30", offset: 0x178, reset: Some(0) },
    Modelled { name: "SPINLOCK31", offset: 0x17c, reset: Some(0) },
];

/// The SIO's output levels and output enables for the QSPI bank's pins,
/// one bit each.
fn outputs(cx: &BusCx) -> (u32, u32) {
    let bits = |of: fn(&crate::pad::Pad) -> bool| {
        let pads = cx.shared::<Shared>().qspi.iter().enumerate();
        pads.fold(0, |bits, (bit, pad)| bits | u32::from(of(pad)) << bit)
    };
    (bits(|pad| pad.out), bits(|pad| pad.oe))
}

#[derive(Default)]
pub(crate) struct Sio {
    /// The spinlocks that are claimed, one bit each.
    locks: u32,
    /// How often the power-on state machine had reset the SIO when the
    /// spinlocks were last looked at.
    resets: u32,
}

/// What the datasheet does not describe: an access while the SIO is in
/// reset. See [`crate::psm`].
fn held(cx: &BusCx) -> Result<(), Refused> {
    match cx.shared::<Shared>().sio_held {
        true => {
            Err(Refused::Unmodelled("an access while the power-on state machine holds it in reset"))
        }
        false => Ok(()),
    }
}

impl Sio {
    /// The spinlocks, released if the power-on state machine has reset
    /// the SIO since they were last looked at.
    fn locks(&mut self, cx: &BusCx) -> &mut u32 {
        let resets = cx.shared::<Shared>().sio_resets;
        if resets != self.resets {
            (self.resets, self.locks) = (resets, 0);
        }
        &mut self.locks
    }
}

impl Block for Sio {
    fn read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, Refused> {
        held(cx)?;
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
            // "Reading back gives the last value written, NOT the input
            // value from the pins" (table 29), and likewise table 33.
            GPIO_HI_OUT => Ok(outputs(cx).0),
            GPIO_HI_OE => Ok(outputs(cx).1),
            // "A bitmap containing the state of all 32 spinlocks
            // (1=locked)" (table 40).
            SPINLOCK_ST => Ok(*self.locks(cx)),
            // "Return 0 if lock is already locked", "Otherwise return
            // nonzero, and simultaneously claim the lock", and "The value
            // returned on success is 0x1 << lock number" (table 80).
            SPINLOCK0..=SPINLOCK31 => {
                let (lock, locks) = (1 << ((offset - SPINLOCK0) / 4), self.locks(cx));
                let free = *locks & lock == 0;
                *locks |= lock;
                Ok(if free { lock } else { 0 })
            }
            // Write-only in tables 30 to 32 and 34 to 36, which do not
            // say what a read returns.
            0x034 | 0x038 | 0x03C | 0x044 | 0x048 | 0x04C => {
                Err(Refused::Unmodelled("a read of a write-only register"))
            }
            _ => Err(Refused::NoModel),
        }
    }

    fn write(&mut self, offset: u32, value: u32, cx: &mut BusCx) -> Result<(), Refused> {
        held(cx)?;
        match offset {
            // Read-only in table 18, which does not say what a write does.
            CPUID => Err(Refused::Unmodelled("a write to the read-only CPUID")),
            // Read-only in table 20, likewise.
            GPIO_HI_IN => Err(Refused::Unmodelled("a write to the read-only GPIO_HI_IN")),
            // Read-only in table 40, likewise.
            SPINLOCK_ST => Err(Refused::Unmodelled("a write to the read-only SPINLOCK_ST")),
            // "Writing (any value) releases the lock" (table 80).
            SPINLOCK0..=SPINLOCK31 => {
                *self.locks(cx) &= !(1 << ((offset - SPINLOCK0) / 4));
                Ok(())
            }
            GPIO_HI_OUT..=GPIO_HI_OE_XOR => {
                let (out, oe) = outputs(cx);
                let enables = offset >= GPIO_HI_OE;
                let old = if enables { oe } else { out };
                // The register, and "an atomic bit-set", "bit-clear" and
                // "bitwise XOR" on it (tables 30 to 32).
                let new = PINS
                    & match offset & 0xC {
                        0x0 => value,
                        0x4 => old | value,
                        0x8 => old & !value,
                        _ => old ^ value,
                    };
                for bit in 0..6 {
                    let pad = &mut cx.shared_mut::<Shared>().qspi[bit];
                    let level = new >> bit & 1 != 0;
                    *(if enables { &mut pad.oe } else { &mut pad.out }) = level;
                    let pad = *pad;
                    pad.settle(cx);
                }
                Ok(())
            }
            _ => Err(Refused::NoModel),
        }
    }

    /// RESETS has no reset for the SIO. A reset of the chip releases the
    /// spinlocks.
    fn reset(&mut self) {
        self.locks = 0;
    }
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

    /// CPUID reads 0, as the only processor is core 0.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 18: CPUID, at offset 0 (table 17), reads 0 "from
    /// processor core 0".
    #[test]
    fn cpuid_reads_0_on_the_only_core() {
        assert_eq!(chip().read(SIO, Size::Word), Ok(0));
    }

    /// A write to CPUID faults as not modelled.
    ///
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

    /// A spinlock is claimed by a read, which returns its bit, and released by a write.
    ///
    /// Section 2.3.1.3: "Read: attempt to claim the lock. Read value is nonzero if the lock was
    /// successfully claimed, or zero if the lock had already been claimed by a previous read", and
    /// "Write (any value): release the lock". Table 80: "The value returned on success is 0x1 <<
    /// lock number". Table 40: SPINLOCK_ST is "A bitmap containing the state of all 32 spinlocks
    /// (1=locked)". Table 17 has SPINLOCK_ST at 0x05c and the spinlocks at 0x100 to 0x17c.
    #[test]
    fn a_spinlock_is_claimed_by_a_read_and_released_by_a_write() {
        let mut chip = chip();
        let (first, last, state) = (SIO + 0x100, SIO + 0x17C, SIO + 0x05C);
        assert_eq!(chip.read(state, Size::Word), Ok(0));
        assert_eq!(chip.read(last, Size::Word), Ok(1 << 31));
        assert_eq!(chip.read(last, Size::Word), Ok(0));
        assert_eq!(chip.read(first, Size::Word), Ok(1));
        assert_eq!(chip.read(state, Size::Word), Ok(1 << 31 | 1));
        chip.write(last, Size::Word, 0).unwrap();
        assert_eq!(chip.read(state, Size::Word), Ok(1));
        assert_eq!(chip.read(last, Size::Word), Ok(1 << 31));
        assert_eq!(chip.read(first, Size::Word), Ok(0));
    }

    /// A write to SPINLOCK_ST faults as not modelled.
    ///
    /// Table 40 has SPINLOCK_ST as read-only and does not say what a write does.
    #[test]
    fn a_write_to_the_state_of_the_spinlocks_is_not_modelled() {
        let what = "a write to the read-only SPINLOCK_ST";
        assert_eq!(
            chip().write(SIO + 0x05C, Size::Word, 0),
            Err(Fault::UnmodelledIn { peripheral: "SIO".into(), what })
        );
    }

    /// A reset of the chip releases the spinlocks.
    ///
    /// Tables 40 and 80: SPINLOCK_ST and the spinlocks reset to 0x00000000, so all are free.
    #[test]
    fn a_reset_of_the_chip_releases_the_spinlocks() {
        let mut chip = chip();
        assert_eq!(chip.read(SIO + 0x104, Size::Word), Ok(2));
        chip.reset(microsim_core::peripheral::Reset::External).unwrap();
        assert_eq!(chip.read(SIO + 0x05C, Size::Word), Ok(0));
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

    /// With nothing connected, GPIO_HI_IN reads only the chip select high.
    ///
    /// RP2040-datasheet build 4c5ccacb2c2f table 20: "Input value on QSPI IO in order 0..5: SCLK,
    /// SSn, SD0, SD1, SD2, SD3". After reset SS is pulled up and SCLK down (tables 351 and 356).
    /// The pins that float read as 0: with nothing connected, nothing on the board can tell.
    #[test]
    fn with_nothing_connected_only_the_chip_select_reads_high() {
        let mut chip = crate::tests::chip();
        assert_eq!(chip.read(GPIO_HI_IN, Size::Word), Ok(0b00_0010));
        assert_eq!(chip.sim.findings(), []);
    }

    /// Each pin of the QSPI bank reads in its own bit of GPIO_HI_IN.
    ///
    /// Table 20, bit by bit. The boot ROM reads the chip select pin this way, section 2.8.1: "Check
    /// if SPI CS pin is tied low".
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

    /// Reading a floating pin that something is connected to is a finding.
    ///
    /// A floating input is noise on hardware. SD0 has no pull after reset (table 352).
    #[test]
    fn reading_a_floating_pin_that_something_is_connected_to_is_a_finding() {
        let (mut chip, _) = wired("QSPI_SD0");
        assert_eq!(
            chip.read(GPIO_HI_IN, Size::Word),
            Err(Fault::Finding {
                kind: FindingKind::FloatingInput,
                net: Some("WIRE".into()),
                time: Time::ZERO,
                by: "the SIO's GPIO_HI_IN"
            })
        );
    }

    /// Reading a pin whose pad has its input disabled faults as not modelled.
    ///
    /// Tables 351 to 356: IE, bit 6, is "Input enable". What the SIO reads of a pad without it, the
    /// datasheet does not say.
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

    /// A write to GPIO_HI_IN faults as not modelled.
    ///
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

    /// GPIO_HI_OUT and GPIO_HI_OE hold bits 5 to 0 and have aliases that set, clear and toggle
    /// them.
    ///
    /// Tables 29 to 36: GPIO_HI_OUT and GPIO_HI_OE have bits 5 to 0, read back "the last value
    /// written", and each has aliases at the next three registers for "an atomic bit-set",
    /// "bit-clear" and "bitwise XOR". Table 17 has GPIO_HI_OUT at 0x030 and GPIO_HI_OE at 0x040.
    #[test]
    fn the_output_registers_have_aliases_that_set_clear_and_toggle_bits() {
        let mut chip = crate::tests::chip();
        for register in [0xD000_0030, 0xD000_0040] {
            chip.write(register, Size::Word, 0xFFFF_FFC5).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0b00_0101));
            chip.write(register + 4, Size::Word, 0b01_0001).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0b01_0101), "set");
            chip.write(register + 8, Size::Word, 0b00_0110).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0b01_0001), "clear");
            chip.write(register + 12, Size::Word, 0b11_0000).unwrap();
            assert_eq!(chip.read(register, Size::Word), Ok(0b10_0001), "toggle");
        }
        // The two registers are apart.
        chip.write(0xD000_0030, Size::Word, 0).unwrap();
        assert_eq!(chip.read(0xD000_0040, Size::Word), Ok(0b10_0001));
    }

    /// A read of an alias of GPIO_HI_OUT or GPIO_HI_OE faults as not modelled.
    ///
    /// Tables 30 to 32 and 34 to 36: the aliases are write-only. What a read returns, the datasheet
    /// does not say.
    #[test]
    fn a_read_of_an_alias_of_an_output_register_is_not_modelled() {
        let mut chip = crate::tests::chip();
        let what = "a read of a write-only register";
        for alias in [0x34, 0x38, 0x3C, 0x44, 0x48, 0x4C] {
            assert_eq!(
                chip.read(0xD000_0000 + alias, Size::Word),
                Err(Fault::UnmodelledIn { peripheral: "SIO".into(), what }),
                "{alias:#x}"
            );
        }
    }

    /// Building the chip fails for a board that wires a pin the chip lacks, and the error lists the
    /// pins it has.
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
