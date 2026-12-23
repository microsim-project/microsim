//! The device descriptors, a tag-length-value structure at 1A00h. SLAU445I
//! section 1.13, SLASE59F tables 6-21 and 6-22.
//!
//! The description gives the structure's fields, and the values that every
//! unit has as their reset values: the information block's lengths, the device
//! ID, and the tags and lengths of the die record and of the reference and DCO
//! calibration. Its Info length gives its size: 2^Info_length 32-bit words,
//! SLAU445I equation 1. The hardware revision is the silicon revision's, as
//! SLAZ664S section 5.3 gives it: see [`crate::fr2xx::chip::Config::revision`].
//!
//! SLASE59F gives the rest as "Per unit", so a chip is built with them, as
//! [`Descriptors`]: see [`crate::fr2xx::chip::Config::descriptors`]. A value
//! it is not built with holds nothing known. SLASE59F gives the ADC
//! calibration's tag and length as "Per unit" too. A chip built with an ADC
//! calibration has the tag ADCCAL, 11h, of SLAU445I table 1-6, and the
//! length 08h of the four words that SLASE59F table 6-22 has after them.
//!
//! The CRC value covers 1A04h to 1AF5h, note (1) of table 6-22, which takes
//! in the bytes after the last descriptor that SLASE59F does not give. So it
//! is a value per unit too, which firmware cannot check without reading
//! those bytes.
//!
//! A fault, as undefined: a read of a byte that holds nothing known, a read of
//! a byte that SLASE59F does not give, and a write, as SLASE59F table 6-23
//! does not say what memory holds the descriptors. A fetch from them faults
//! in the chip.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_desc::Peripheral as Description;

/// The ADC's calibration, by the descriptions of SLASE59F table 6-22.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdcCalibration {
    /// ADC gain factor.
    pub gain_factor: u16,
    /// ADC offset.
    pub offset: u16,
    /// ADC 1.5-V reference temperature 30°C.
    pub t30: u16,
    /// ADC 1.5-V reference temperature 85°C.
    pub t85: u16,
}

/// The reference's and the DCO's calibration, by the descriptions of
/// SLASE59F table 6-22.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReferenceCalibration {
    /// 1.5-V reference factor.
    pub factor: u16,
    /// DCO tap setting for 16 MHz, temperature 30°C.
    pub dco_16mhz: u16,
}

/// The values of the device descriptors that differ from unit to unit:
/// `None` for one that holds nothing known.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Descriptors {
    pub crc: Option<u16>,
    pub firmware_revision: Option<u8>,
    pub lot_wafer_id: Option<u32>,
    pub die_x: Option<u16>,
    pub die_y: Option<u16>,
    pub test_result: Option<u16>,
    pub adc: Option<AdcCalibration>,
    pub reference: Option<ReferenceCalibration>,
}

/// SLAU445I table 1-6's ADCCAL.
const ADCCAL: u8 = 0x11;

/// The length of the ADC calibration's value: four words.
const ADC_CAL_LENGTH: u8 = 0x08;

/// The device descriptors, byte by byte from their base.
#[derive(Clone, Debug)]
pub struct Tlv {
    base: u32,
    /// Each byte, `None` where it holds nothing known.
    bytes: Vec<Option<u8>>,
    /// The bytes that a field of the description has.
    given: Vec<bool>,
}

impl Tlv {
    /// The descriptors `description`, of a chip of the hardware revision
    /// `revision`, if it has one, and with the values per unit `unit`.
    pub fn new(
        description: &Description,
        revision: Option<u32>,
        unit: &Descriptors,
    ) -> Result<Tlv, String> {
        let base = description.base.unwrap_or(0);
        let field = |name: &str| description.registers.iter().find(|r| r.name == name);
        let info = field("INFO_LENGTH").filter(|r| r.reset.defined == 0xFF);
        let Some(info) = info else { return Err("its descriptors have no Info length".into()) };
        let size = 4 << info.reset.value;
        let mut tlv = Tlv { base, bytes: vec![None; size], given: vec![false; size] };
        for register in &description.registers {
            let bytes = register.size / 8;
            let offset = register.address - base;
            if offset + bytes > size as u32 {
                return Err(format!("its descriptor {} is past their end", register.name));
            }
            let all = u32::MAX >> (32 - register.size);
            let value = (register.reset.defined == all).then_some(register.reset.value);
            for n in 0..bytes {
                tlv.given[(offset + n) as usize] = true;
            }
            tlv.set(offset, bytes, value);
        }
        let set = |tlv: &mut Tlv, name: &str, value: Option<u32>| {
            let register = field(name).ok_or(format!("its descriptors have no {name}"))?;
            tlv.set(register.address - base, register.size / 8, value);
            Ok::<_, String>(())
        };
        let lot = unit.lot_wafer_id;
        let adc = unit.adc;
        let reference = unit.reference;
        set(&mut tlv, "HW_REVISION", revision)?;
        set(&mut tlv, "CRC_VALUE", unit.crc.map(u32::from))?;
        set(&mut tlv, "FW_REVISION", unit.firmware_revision.map(u32::from))?;
        set(&mut tlv, "LOT_WAFER_ID_L", lot.map(|id| id & 0xFFFF))?;
        set(&mut tlv, "LOT_WAFER_ID_H", lot.map(|id| id >> 16))?;
        set(&mut tlv, "DIE_X", unit.die_x.map(u32::from))?;
        set(&mut tlv, "DIE_Y", unit.die_y.map(u32::from))?;
        set(&mut tlv, "TEST_RESULT", unit.test_result.map(u32::from))?;
        set(&mut tlv, "ADC_CAL_TAG", adc.map(|_| ADCCAL.into()))?;
        set(&mut tlv, "ADC_CAL_LENGTH", adc.map(|_| ADC_CAL_LENGTH.into()))?;
        set(&mut tlv, "ADC_GAIN_FACTOR", adc.map(|adc| adc.gain_factor.into()))?;
        set(&mut tlv, "ADC_OFFSET", adc.map(|adc| adc.offset.into()))?;
        set(&mut tlv, "ADC_15VREF_T30", adc.map(|adc| adc.t30.into()))?;
        set(&mut tlv, "ADC_15VREF_T85", adc.map(|adc| adc.t85.into()))?;
        set(&mut tlv, "REF_15V_FACTOR", reference.map(|r| r.factor.into()))?;
        set(&mut tlv, "DCO_16MHZ_TAP", reference.map(|r| r.dco_16mhz.into()))?;
        Ok(tlv)
    }

    /// The bytes from `base` that the chip maps the descriptors to.
    pub fn range(&self) -> std::ops::Range<u32> {
        self.base..self.base + self.bytes.len() as u32
    }

    /// Put `value`, little-endian, in the `bytes` bytes from `offset`.
    fn set(&mut self, offset: u32, bytes: u32, value: Option<u32>) {
        for n in 0..bytes {
            let byte = value.map(|value| (value >> (8 * n)) as u8);
            self.bytes[(offset + n) as usize] = byte;
        }
    }
}

impl MemoryMapped for Tlv {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let offset = (addr - self.base) as usize;
        let mut value = 0;
        for n in 0..size.bytes() as usize {
            let Some(byte) = self.bytes[offset + n] else {
                return Err(PeripheralFault::Undefined {
                    what: if self.given[offset + n] {
                        "a value of the device descriptors that differs from unit to unit, which \
                         the chip was built without"
                    } else {
                        "a byte of the device descriptors that SLASE59F table 6-22 does not give"
                    },
                });
            };
            value |= u32::from(byte) << (8 * n);
        }
        Ok(value)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Undefined {
            what: "a write to the device descriptors, which SLASE59F does not say can be written",
        })
    }
}

impl Peripheral for Tlv {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}
