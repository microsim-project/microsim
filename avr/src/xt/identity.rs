//! What a chip says of itself: the silicon revision in SYSCFG, and the
//! signature row, with the device ID, the serial number and what production
//! measured. DS40002204A sections 6.10.2 and 7.3.
//!
//! What production measured differs from chip to chip, so a read of it faults,
//! but for the calibration of the temperature sensor, which is made up
//! ([`sensor::CALIBRATION`]).
//! No document says what a write to any of this does, so that faults too.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use super::description::{ModelledRegister, PeripheralDescription};
use super::sensor;

/// The revision ID. Section 7.3.2.1.
pub const SYSCFG: &[ModelledRegister] =
    &[ModelledRegister { name: "REVID", offset: 1, reset: None }];

const fn at(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: None }
}

/// The signature row. Section 6.10.1, and section 7.9.1 of DS40002234B, whose
/// chips have OSCCAL16M0 to OSCCAL20M1 in place of OSC16ERR3V to OSC20ERR5V.
pub const SIGROW: &[ModelledRegister] = &[
    at("DEVICEID0", 0x00),
    at("DEVICEID1", 0x01),
    at("DEVICEID2", 0x02),
    at("SERNUM0", 0x03),
    at("SERNUM1", 0x04),
    at("SERNUM2", 0x05),
    at("SERNUM3", 0x06),
    at("SERNUM4", 0x07),
    at("SERNUM5", 0x08),
    at("SERNUM6", 0x09),
    at("SERNUM7", 0x0A),
    at("SERNUM8", 0x0B),
    at("SERNUM9", 0x0C),
    at("OSCCAL16M0", 0x18),
    at("OSCCAL16M1", 0x19),
    at("OSCCAL20M0", 0x1A),
    at("OSCCAL20M1", 0x1B),
    at("TEMPSENSE0", TEMPSENSE),
    at("TEMPSENSE1", TEMPSENSE + 1),
    at("OSC16ERR3V", 0x22),
    at("OSC16ERR5V", 0x23),
    at("OSC20ERR3V", 0x24),
    at("OSC20ERR5V", 0x25),
];

const TEMPSENSE: u32 = 0x20;

/// The bytes of a serial number, SERNUM0 to SERNUM9. Section 6.10.2.2.
pub const SERIAL_NUMBER: usize = 10;

/// Bytes that can only be read.
#[derive(Clone, Debug)]
pub struct Identity {
    base: u32,
    /// What the addresses from the base read as, where it is known.
    bytes: Vec<Option<u8>>,
    /// What a read of another is, if there is a register.
    other: Option<&'static str>,
}

impl Identity {
    /// SYSCFG as `description` has it, of a chip whose REVID reads `revision`.
    pub fn syscfg(description: &PeripheralDescription, revision: u8) -> Identity {
        let base = description.base.into();
        Identity { base, bytes: vec![None, Some(revision)], other: None }
    }

    /// The signature row as `description` has it, with the device ID
    /// `signature` and the serial number `serial`.
    pub fn sigrow(
        description: &PeripheralDescription,
        signature: [u8; 3],
        serial: [u8; SERIAL_NUMBER],
    ) -> Identity {
        let mut bytes: Vec<_> = signature.into_iter().chain(serial).map(Some).collect();
        bytes.resize(TEMPSENSE as usize, None);
        bytes.extend(sensor::CALIBRATION.map(Some));
        let other = "a read of the signature row past the serial number, where it has what \
                     production measured of the chip";
        Identity { base: description.base.into(), bytes, other: Some(other) }
    }
}

impl MemoryMapped for Identity {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        match (self.bytes.get((addr - self.base) as usize), self.other) {
            (Some(&Some(byte)), _) => Ok(byte.into()),
            (_, Some(what)) => Err(PeripheralFault::Unmodelled { what }),
            (_, None) => Err(PeripheralFault::BadDataAddress { addr }),
        }
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Undefined { what: "a write to a byte that can only be read" })
    }
}

impl Peripheral for Identity {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
