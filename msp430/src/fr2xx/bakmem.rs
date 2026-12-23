//! The backup memory, BAKMEM: words that keep their values through every
//! reset but a brownout. SLAU445I chapter 7.
//!
//! SLAU445I table 7-1 gives each word's value after reset as "Undefined",
//! and section 7.1 has the memory work "from AM to LPM3.5", in which only
//! the RTC's supply stays: so it keeps what is written to it through any
//! reset that leaves the supply on, and holds nothing known after power-on.
//! It keeps it in LPM3.5, and loses it in LPM4.5, as SLASE59F table 6-1 has
//! the backup memory on in LPM3.5 and off in LPM4.5.
//! A read of a byte that nothing has written since faults.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset, Size};
use microsim_desc::Peripheral as Description;

/// What a read of a byte that nothing has written since power-on faults
/// with.
const UNWRITTEN: PeripheralFault = PeripheralFault::Undefined {
    what: "a read of backup memory that nothing has written since power-on",
};

/// The backup memory.
#[derive(Clone, Debug)]
pub struct Bakmem {
    base: u32,
    /// Each byte, if it was written since power-on.
    bytes: Vec<Option<u8>>,
}

impl Bakmem {
    /// The backup memory of `description`, a byte for each of the bytes of
    /// its registers.
    pub fn new(description: &Description) -> Result<Bakmem, String> {
        let Some(base) = description.base else { return Err("its BAKMEM has no base".to_owned()) };
        let end = description.registers.iter().map(|r| r.address + r.size / 8).max();
        let Some(end) = end else { return Err("its BAKMEM has no registers".to_owned()) };
        Ok(Bakmem { base, bytes: vec![None; (end - base) as usize] })
    }

    /// The bytes that an access of `size` at `addr` covers.
    fn span(&self, addr: u32, size: Size) -> Result<std::ops::Range<usize>, PeripheralFault> {
        let offset = (addr - self.base) as usize;
        let end = offset + size.bytes() as usize;
        match end <= self.bytes.len() {
            true => Ok(offset..end),
            false => Err(PeripheralFault::NoModel { register: None, offset: addr - self.base }),
        }
    }
}

impl MemoryMapped for Bakmem {
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let span = self.span(addr, size)?;
        let mut value = 0;
        for (n, byte) in self.bytes[span].iter().enumerate() {
            value |= u32::from(byte.ok_or(UNWRITTEN)?) << (8 * n);
        }
        Ok(value)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let span = self.span(addr, size)?;
        for (n, byte) in self.bytes[span].iter_mut().enumerate() {
            *byte = Some((value >> (8 * n)) as u8);
        }
        Ok(())
    }
}

impl Peripheral for Bakmem {
    fn poll(&mut self, _: &mut BusCx) {}

    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// Only power-on and LPM4.5 lose what it holds.
    fn reset(&mut self, cause: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if matches!(cause, Reset::PowerOn | Reset::Shutdown) {
            self.bytes.fill(None);
        }
        Ok(())
    }
}
