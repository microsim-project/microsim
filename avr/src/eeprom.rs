//! The EEPROM, DS40002061B sections 8.4 and 8.6: reads, and the EEPROM Ready
//! interrupt. A write faults until it is modelled.
//!
//! Writing EERE reads the byte at EEAR into EEDR at once, and halts the CPU
//! for four cycles before the next instruction (section 8.6.3). EEAR keeps
//! only the bits the EEPROM's size needs. Microchip's simulator core agrees
//! with both, and with the rest of what this model does.
//!
//! The datasheet leaves EEAR undefined until it is written. Microchip's
//! core starts it at 0, but firmware that relies on that could read any
//! address on the chip, so a read of EEAR or of the EEPROM before then is a
//! fault.
//!
//! The EEPROM Ready interrupt "generates a constant interrupt when EEPE is
//! cleared". With no writes, EEPE always is, so it is requested whenever
//! EERIE is set.
//!
//! Erased EEPROM reads as 0xFF. Firmware can bring contents of its own in
//! an ELF `.eeprom` section, and a test can set them with
//! [`Eeprom::contents_mut`].
// TODO: confirm the read's timing on hardware.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};

use crate::layout::{Layout, ModelledRegister};

const EECR: u16 = 0x3F;
const EEDR: u16 = 0x40;
const EEARL: u16 = 0x41;
const EEARH: u16 = 0x42;

/// EEPROM Programming Mode, EEPROM Ready Interrupt Enable, EEPROM Master
/// Write Enable, EEPROM Write Enable and EEPROM Read Enable.
const EEPM: u8 = 0x30;
const EERIE: u8 = 0x08;
const EEMPE: u8 = 0x04;
const EERE: u8 = 0x01;

/// Section 8.6.3: "When the EEPROM is read, the CPU is halted for four
/// cycles before the next instruction is executed."
const READ_HALT: u64 = 4;

/// Where an ELF file has the EEPROM's contents: avr-gcc links the
/// `.eeprom` section at this address.
pub const ELF_ADDRESS: u32 = 0x81_0000;

/// The EEPROM and its registers, as on the ATmega328P by default.
pub struct Eeprom {
    contents: Vec<u8>,
    eear: u16,
    /// The bits of EEAR that can be written. The others read as zero.
    eear_bits: u16,
    /// The bits of EEAR written since reset. The rest are undefined.
    eear_written: u16,
    eedr: u8,
    /// EEPM and EERIE. The other bits read as zero.
    eecr: u8,
    /// EERIE before the last write to EECR, and the edge of that write.
    eerie_before: bool,
    written_at: u64,
    layout: Layout,
    vector: u32,
}

impl Eeprom {
    /// The registers the model implements. EEAR has no value until it is
    /// written: reading it before is a fault.
    pub const REGISTERS: [ModelledRegister; 3] = [
        ModelledRegister { name: "EEAR", bytes: &[EEARL, EEARH], reset: None },
        ModelledRegister { name: "EEDR", bytes: &[EEDR], reset: Some(0) },
        ModelledRegister { name: "EECR", bytes: &[EECR], reset: Some(0) },
    ];

    /// An erased EEPROM of `size` bytes, a power of two that EEAR's 16 bits
    /// address, with its registers where a device has them, and the EEPROM
    /// Ready interrupt at `vector`.
    pub fn placed(size: usize, layout: Layout, vector: u32) -> Self {
        assert!(size.is_power_of_two() && size <= 0x1_0000, "an EEPROM of {size} bytes");
        Eeprom {
            contents: vec![0xFF; size],
            eear: 0,
            eear_bits: (size - 1) as u16,
            eear_written: 0,
            eedr: 0,
            eecr: 0,
            eerie_before: false,
            written_at: 0,
            layout,
            vector,
        }
    }

    /// The same, with `bits` the bits of EEAR that can be written, where
    /// EEAR has more than address the EEPROM, as on the ATmega32U4
    /// (Atmel-7766J section 5.3.2).
    ///
    /// Panics if `bits` do not cover the EEPROM's addresses.
    pub fn with_eear_bits(mut self, bits: u16) -> Self {
        let size = self.contents.len();
        assert_eq!(bits & self.mask(), self.mask(), "EEAR bits {bits:#x} for {size} bytes");
        self.eear_bits = bits;
        self
    }

    /// What the EEPROM holds.
    pub fn contents(&self) -> &[u8] {
        &self.contents
    }

    /// What the EEPROM holds, to change from outside, as a programmer does.
    pub fn contents_mut(&mut self) -> &mut [u8] {
        &mut self.contents
    }

    /// The bits of EEAR that address the EEPROM.
    fn mask(&self) -> u16 {
        (self.contents.len() - 1) as u16
    }

    /// EEAR, if all of `bits` that address the EEPROM have been written.
    fn eear(&self, bits: u16, what: &'static str) -> Result<u16, PeripheralFault> {
        if bits & self.mask() & !self.eear_written != 0 {
            return Err(PeripheralFault::Undefined { what });
        }
        Ok(self.eear)
    }

    fn read(&self, addr: u16) -> Result<u8, PeripheralFault> {
        Ok(match self.layout.model(addr) {
            EEARL => self.eear(0x00FF, "a read of EEARL before it was written")? as u8,
            EEARH => (self.eear(0xFF00, "a read of EEARH before it was written")? >> 8) as u8,
            EEDR => self.eedr,
            EECR => self.eecr,
            _ => unreachable!("not an EEPROM register: {addr:#x}"),
        })
    }

    fn write(&mut self, addr: u16, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match self.layout.model(addr) {
            EEARL => {
                self.eear = self.eear & 0xFF00 | u16::from(value);
                self.eear_written |= 0x00FF;
            }
            EEARH => {
                self.eear = (self.eear & 0x00FF | u16::from(value) << 8) & self.eear_bits;
                self.eear_written |= 0xFF00;
            }
            EEDR => self.eedr = value,
            EECR => {
                // Section 8.6.3: setting EEPE without EEMPE has no effect.
                if value & EEMPE != 0 {
                    return Err(PeripheralFault::Unmodelled { what: "writing the EEPROM" });
                }
                self.eerie_before = self.eerie(cx.cycle);
                self.written_at = cx.cycle;
                self.eecr = value & (EEPM | EERIE);
                if value & EERE != 0 {
                    let what = "an EEPROM read before EEARL and EEARH were written";
                    let address = self.eear(0xFFFF, what)?;
                    // Atmel-7766J section 5.3.2 does not say what a read
                    // past the end of the EEPROM does.
                    let Some(&byte) = self.contents.get(usize::from(address)) else {
                        return Err(PeripheralFault::Unmodelled {
                            what: "an EEPROM read past its end",
                        });
                    };
                    self.eedr = byte;
                    cx.halt_core(READ_HALT);
                }
            }
            _ => unreachable!("not an EEPROM register: {addr:#x}"),
        }
        Ok(())
    }

    /// Whether EERIE is set at the edge `cycle`.
    fn eerie(&self, cycle: u64) -> bool {
        if cycle > self.written_at { self.eecr & EERIE != 0 } else { self.eerie_before }
    }
}

impl MemoryMapped for Eeprom {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Eeprom::read(self, addr as u16).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        Eeprom::write(self, addr as u16, value as u8, cx)
    }
}

impl Peripheral for Eeprom {
    fn poll(&mut self, _: &mut BusCx) {}

    /// EEPROM Ready, while EERIE is set: no write is ever in progress.
    fn interrupts(&self, cycle: u64) -> u64 {
        if self.eerie(cycle) { 1 << self.vector } else { 0 }
    }

    /// The registers as built, EEAR undefined again. The EEPROM keeps what
    /// it holds: it is non-volatile.
    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        let contents = std::mem::take(&mut self.contents);
        let eear_bits = self.eear_bits;
        *self = Eeprom::placed(contents.len(), self.layout.clone(), self.vector);
        self.contents = contents;
        self.eear_bits = eear_bits;
        Ok(())
    }
}

#[cfg(test)]
mod tests;
