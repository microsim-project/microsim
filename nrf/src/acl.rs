//! ACL, the access control lists, which protect regions of the flash from
//! writes and erases until the next reset.
//!
//! 4413_417 v1.11 section 6.3. It shares its addresses with the NVMC, whose
//! model has this one.
//!
//! A write to a protected region is a fault here, where the chip has a bus
//! fault. So is an erase of one. On an nRF52840-QIAA-D that is a bus fault too,
//! an imprecise one (IMPRECISERR of BFSR), and the page stays as it was.
//! Protection from reads has no model, and faults.

use microsim_core::PeripheralFault;

use crate::nvmc::{Area, PAGE};

/// The registers of the first region. Those of each follow after 0x10.
const ADDR: u32 = 0x800;
const SIZE: u32 = 0x804;
const PERM: u32 = 0x808;
const STEP: u32 = 0x10;

const REGIONS: usize = 8;

/// WRITE and READ of PERM.
const WRITE: u32 = 1 << 1;
const READ: u32 = 1 << 2;

/// "This goes into effect two CPU clock cycles after the ADDR, SIZE, and PERM
/// registers for an ACL instance are written successfully."
const DELAY: u64 = 2;

/// The registers of a region, once they are written.
#[derive(Clone, Copy, Default)]
struct Region {
    addr: Option<u32>,
    size: Option<u32>,
    perm: Option<u32>,
    /// The cycle from which on it is protected, if all are written.
    from: u64,
}

impl Region {
    /// The flash that it protects at `cycle`.
    fn area(&self, cycle: u64) -> Option<Area> {
        let area = (self.addr?, self.size?);
        (self.perm.is_some() && cycle >= self.from).then_some(area)
    }
}

#[derive(Clone, Default)]
pub(crate) struct Acl([Region; REGIONS]);

impl Acl {
    /// The register at `offset`, by its region and its offset in the first, if
    /// there is one.
    fn register(offset: u32) -> Option<(usize, u32)> {
        let region = offset.checked_sub(ADDR)? / STEP;
        let register = offset - region * STEP;
        let is_one = region < REGIONS as u32 && matches!(register, ADDR | SIZE | PERM);
        is_one.then_some((region as usize, register))
    }

    /// Read the register at `offset`, if there is one.
    pub fn read(&self, offset: u32) -> Option<u32> {
        let (region, register) = Acl::register(offset)?;
        let region = &self.0[region];
        let written = match register {
            ADDR => region.addr,
            SIZE => region.size,
            _ => region.perm,
        };
        Some(written.unwrap_or(0))
    }

    /// Write the register at `offset`, if there is one, in `cycle`.
    pub fn write(
        &mut self,
        offset: u32,
        value: u32,
        flash: Area,
        cycle: u64,
    ) -> Option<Result<(), PeripheralFault>> {
        let (region, register) = Acl::register(offset)?;
        Some(self.0[region].write(register, value, flash, cycle))
    }

    /// The fault of a write or an erase of any of `area` in `cycle`, if it is
    /// protected.
    pub fn check(&self, area: Area, cycle: u64) -> Result<(), PeripheralFault> {
        let overlaps = |(first, size): Area| first < area.0 + area.1 && area.0 < first + size;
        if self.0.iter().filter_map(|region| region.area(cycle)).any(overlaps) {
            let what = "a write or an erase of flash that the ACL protects, a bus fault,";
            return Err(PeripheralFault::Unmodelled { what });
        }
        Ok(())
    }
}

impl Region {
    fn write(
        &mut self,
        register: u32,
        value: u32,
        flash: Area,
        cycle: u64,
    ) -> Result<(), PeripheralFault> {
        let undefined = |what| Err(PeripheralFault::Undefined { what });
        // Read-write-once: "Any subsequent write will be ignored" (section
        // 2.3.2). Of SIZE and PERM: "Writing a '0' has no effect."
        match register {
            ADDR if self.addr.is_some() => return Ok(()),
            SIZE if self.size.is_some() || value == 0 => return Ok(()),
            PERM if self.perm.is_some() || value == 0 => return Ok(()),
            ADDR if !value.is_multiple_of(PAGE) || value >= flash.1 => {
                return undefined("an ADDR of the ACL that is not the address of a page");
            }
            // "The maximum region is limited to half the flash size."
            SIZE if !value.is_multiple_of(PAGE) || value > flash.1 / 2 => {
                return undefined("a SIZE of the ACL that is not whole pages of half the flash");
            }
            PERM if value & !(WRITE | READ) != 0 => {
                return undefined("a write of 1 to a reserved bit of the ACL's PERM");
            }
            PERM if value & READ != 0 => {
                let what = "the protection of the flash from reads by the ACL";
                return Err(PeripheralFault::Unmodelled { what });
            }
            ADDR => self.addr = Some(value),
            SIZE => self.size = Some(value),
            _ => self.perm = Some(value),
        }
        self.from = cycle + DELAY;
        if let (Some(addr), Some(size)) = (self.addr, self.size)
            && addr + size > flash.1
        {
            return undefined("a region of the ACL that reaches beyond the flash");
        }
        Ok(())
    }
}
