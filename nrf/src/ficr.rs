//! FICR, what production wrote about the chip.
//!
//! 4413_417 v1.11 section 4.4. It is the same in every run. A test can choose
//! a register's contents with [`Config::ficr`](crate::nrf52840::Config::ficr).
//!
//! The sizes and the package are the part's. What differs from chip to chip is
//! made up: the device's ID and address, the roots of its keys and the header
//! of its NFC tag. The coefficients of the temperature sensor are those that
//! the TEMP has after reset (section 6.28.1).
//!
//! The build code of INFO.VARIANT is F0, of a revision 3 with the production
//! configuration 0 (section 10.4).
//!
//! The calibration of the random number generator for NIST 800-90B, TRNG90B,
//! has no contents, as no document gives any, so that reading it is a fault.
//!
//! So is reading a word that no document has, but for two, at 0x130 and 0x134.
//! Nordic's start-up code and nrfx read them to tell the chip and its revision,
//! so that no firmware built with nrfx runs without them. They hold what
//! `nrf52_erratas.h` of nrfx v4.7.1 has for revision 3 of the nRF52840, which
//! is not confirmed on hardware. A test can choose them, and give others, with
//! [`Config::ficr_word`](crate::nrf52840::Config::ficr_word).

use std::collections::BTreeMap;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_desc::{Chip, Part};

use crate::nvmc::PAGE;
use crate::temp::COEFFICIENTS;
use crate::unmodelled::Registers;

/// The registers' contents, by name.
pub(crate) type Contents = BTreeMap<String, u32>;

/// Words that no document has, by offset.
pub(crate) type Words = BTreeMap<u32, u32>;

/// The words from which Nordic's code tells an nRF52840, and its revision 3.
pub(crate) const UNDOCUMENTED: [(u32, u32); 2] = [(0x130, 8), (0x134, 3)];

/// "Production tests done".
const DONE: u32 = 0xBB42_319F;

/// What the FICR of a `part` of `chip` holds, which has `flash` and `ram`
/// bytes. `None` if the package of the part has no code.
pub(crate) fn contents(chip: &Chip, part: &Part, flash: u32, ram: u32) -> Option<Contents> {
    // Section 4.4.1.16.3, and the function variant code in the part's name.
    let (_, code) = part.name.split_once('-')?;
    let package = match code.get(..2)? {
        "QI" => 0x2004,
        "QF" => 0x2000,
        "CK" => 0x2005,
        _ => return None,
    };
    let [first, second] = *code.get(2..4)?.as_bytes() else { return None };
    let mut contents: Contents = [
        ("CODEPAGESIZE", PAGE),
        ("CODESIZE", flash / PAGE),
        ("DEVICEID0", 0x5349_4D00),
        ("DEVICEID1", 0x0005_2840),
        ("ER0", 0x4552_0000),
        ("ER1", 0x4552_0001),
        ("ER2", 0x4552_0002),
        ("ER3", 0x4552_0003),
        ("IR0", 0x4952_0000),
        ("IR1", 0x4952_0001),
        ("IR2", 0x4952_0002),
        ("IR3", 0x4952_0003),
        // Random.
        ("DEVICEADDRTYPE", 1),
        ("DEVICEADDR0", 0x5349_4D00),
        ("DEVICEADDR1", 0x0000_2840),
        ("INFO_PART", 0x0005_2840),
        ("INFO_VARIANT", u32::from_be_bytes([first, second, b'F', b'0'])),
        ("INFO_PACKAGE", package),
        ("INFO_RAM", ram / 1024),
        ("INFO_FLASH", flash / 1024),
        ("PRODTEST0", DONE),
        ("PRODTEST1", DONE),
        ("PRODTEST2", DONE),
        // 0x5F is Nordic.
        ("NFC_TAGHEADER0", 0x4D49_535F),
        ("NFC_TAGHEADER1", 0x0028_4000),
        ("NFC_TAGHEADER2", 0),
        ("NFC_TAGHEADER3", 0),
    ]
    .map(|(name, value)| (name.to_owned(), value))
    .into();
    let temp = chip.peripherals.iter().find(|peripheral| peripheral.kind == "temp")?;
    // The FICR has them as TEMP_A0 and so on.
    for (_, name, _) in COEFFICIENTS {
        let register = temp.registers.iter().find(|register| register.name == name)?;
        contents.insert(format!("TEMP_{name}"), register.reset.value);
    }
    Some(contents)
}

pub(crate) struct Ficr {
    registers: Registers,
    contents: Contents,
    words: Words,
}

impl Ficr {
    pub fn new(registers: Registers, contents: Contents, words: Words) -> Ficr {
        Ficr { registers, contents, words }
    }
}

impl MemoryMapped for Ficr {
    fn read(&mut self, address: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = (address - self.registers.base) & !3;
        let word = match self.registers.name(offset) {
            Some(name) => self.contents.get(name),
            None => self.words.get(&offset),
        };
        let word = *word.ok_or_else(|| self.registers.no_model(address))?;
        // Section 4.4.1: the device address and the header of the NFC tag are
        // made of bytes, which firmware may copy.
        let mask = u32::MAX >> (32 - 8 * size.bytes());
        Ok(word >> (8 * (address & 3)) & mask)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Undefined { what: "a write to the FICR" })
    }
}

impl Peripheral for Ficr {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
