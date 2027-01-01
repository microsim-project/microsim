//! The memories of a tinyAVR 0-, 1- or 2-series chip, which share one data
//! space: DS40002204A chapter 6.
//!
//! SRAM holds no known value at power-on, so a read of a byte that nothing has
//! written is a finding. Flash and EEPROM are erased to 0xFF, and so is the
//! user row. The program reads the fuses at their addresses, and the lock byte
//! after them. A read of a reserved one faults.
//!
//! A store to flash, the EEPROM or the user row goes to the page buffer of
//! NVMCTRL, which then has these memories erased and programmed. While it does
//! that to the EEPROM or the user row, a load from them waits: both close. The
//! program cannot write the fuses.
//!
//! With BOOTLOCK set, "a read from the boot section will return '0'", and a
//! fetch too (section 9.5.2). So the memory then holds zeros there, and what it
//! held comes back with a reset.

use microsim_core::ComponentFault;
use microsim_core::chip::{Io, Memory as CoreMemory};
use microsim_core::peripheral::{MemoryRequest, Size};
use microsim_loader::{LoadError, Segment};

use super::cpu::{Answer, Bus};
use super::description::Description;
use super::fuses::{self, Place};
use crate::signature::signature_check;

/// The registers and memories that an access takes one more cycle to: those of
/// NVMCTRL, the signature row, the fuses, the user row and the EEPROM. Beside
/// them, flash. DS40002204A figure 6-1.
const NVM_START: u16 = 0x1000;

/// The memories of a chip.
#[derive(Clone, Debug)]
pub struct Memory {
    device: &'static Description,
    flash: Vec<u16>,
    sram: Vec<u8>,
    /// Which bytes of SRAM something has written since power-on.
    written: Vec<bool>,
    eeprom: Vec<u8>,
    user_row: Vec<u8>,
    /// The fuses and the lock byte by their addresses, but for the reserved
    /// ones.
    fuses: Vec<Option<u8>>,
    /// The EEPROM and the user row are erased or programmed.
    closed: bool,
    /// What the boot section holds while it is locked.
    locked: Vec<u16>,
}

impl Memory {
    /// The memories of a `device` as it is shipped, with the fuse bytes
    /// `fuses`, in the order of its description's.
    pub fn new(device: &'static Description, fuses: &[u8]) -> Memory {
        let memories = &device.memories;
        let mut bytes = vec![None; memories.fuses.size.into()];
        for (fuse, &byte) in device.fuses.iter().zip(fuses) {
            bytes[fuse.address as usize] = Some(byte);
        }
        bytes[device.lock.address as usize] = Some(device.lock.shipped as u8);
        Memory {
            device,
            flash: vec![0xFFFF; usize::from(memories.flash.size) / 2],
            sram: vec![0; memories.sram.size.into()],
            written: vec![false; memories.sram.size.into()],
            eeprom: vec![0xFF; memories.eeprom.size.into()],
            user_row: vec![0xFF; memories.user_row.size.into()],
            fuses: bytes,
            closed: false,
            locked: Vec::new(),
        }
    }

    /// Read a memory without side effects, for tests and debuggers, at its
    /// address in the data space. None where there is none.
    pub fn peek(&self, addr: u16) -> Option<u8> {
        let memories = &self.device.memories;
        if let Some(offset) = memories.sram.offset(addr) {
            return Some(self.sram[offset]);
        }
        if let Some(offset) = memories.flash.offset(addr) {
            return Some(self.flash_byte(offset));
        }
        let eeprom = memories.eeprom.offset(addr).map(|offset| self.eeprom[offset]);
        let user_row = || memories.user_row.offset(addr).map(|offset| self.user_row[offset]);
        let fuse = || memories.fuses.offset(addr).and_then(|offset| self.fuses[offset]);
        eeprom.or_else(user_row).or_else(fuse)
    }

    fn flash_byte(&self, offset: usize) -> u8 {
        self.flash[offset / 2].to_le_bytes()[offset % 2]
    }

    /// The first `words` words of flash, unless BOOTLOCK hides some of them.
    pub(super) fn flash_start(&self, words: u32) -> Option<&[u16]> {
        if self.locked.is_empty() { self.flash.get(..words as usize) } else { None }
    }

    /// Whether `addr` is in SRAM.
    pub(super) fn is_sram(&self, addr: u16) -> bool {
        self.device.memories.sram.offset(addr).is_some()
    }

    /// Whether `addr` is in the EEPROM or the user row.
    pub(super) fn is_eeprom(&self, addr: u16) -> bool {
        let memories = &self.device.memories;
        memories.eeprom.offset(addr).or_else(|| memories.user_row.offset(addr)).is_some()
    }

    /// Have the first `words` words of flash, the boot section, read as 0.
    pub(super) fn boot_lock(&mut self, words: u32) {
        if self.locked.is_empty() {
            let boot = &mut self.flash[..words as usize];
            self.locked = boot.to_vec();
            boot.fill(0);
        }
    }

    /// Undo what NVMCTRL's registers have done: the chip is reset.
    pub(super) fn reset(&mut self) {
        self.closed = false;
        let locked = std::mem::take(&mut self.locked);
        self.flash[..locked.len()].copy_from_slice(&locked);
    }

    /// The `len` bytes of the EEPROM or the user row at `addr`.
    fn eeprom_bytes(&mut self, addr: u16, len: usize) -> Option<&mut [u8]> {
        let memories = &self.device.memories;
        let (memory, offset) = match memories.eeprom.offset(addr) {
            Some(offset) => (&mut self.eeprom, offset),
            None => (&mut self.user_row, memories.user_row.offset(addr)?),
        };
        memory.get_mut(offset..offset + len)
    }

    /// Put `data` into flash from the byte address `start`.
    fn flash_load(&mut self, start: u32, data: &[u8]) -> Result<(), LoadError> {
        let out = LoadError::OutOfRange { addr: start, len: data.len() };
        if start as usize + data.len() > self.flash.len() * 2 {
            return Err(out);
        }
        for (addr, &byte) in (start as usize..).zip(data) {
            let mut bytes = self.flash[addr / 2].to_le_bytes();
            bytes[addr % 2] = byte;
            self.flash[addr / 2] = u16::from_le_bytes(bytes);
        }
        Ok(())
    }
}

impl Bus for Memory {
    fn fetch(&mut self, word_addr: u32) -> Result<u16, ComponentFault> {
        let word = self.flash.get(word_addr as usize).copied();
        word.ok_or(ComponentFault::BadProgramAddress { word_addr })
    }

    /// A read of SRAM that nothing has written is left to the chip too, which
    /// reports it.
    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        let memories = &self.device.memories;
        if let Some(offset) = memories.sram.offset(addr) {
            let known = self.written[offset];
            return Ok(if known { Answer::Now(self.sram[offset]) } else { Answer::Io });
        }
        if let Some(offset) = memories.flash.offset(addr) {
            return Ok(Answer::Now(self.flash_byte(offset)));
        }
        match self.peek(addr) {
            // NVMCTRL answers once it is done.
            Some(_) if self.closed && self.is_eeprom(addr) => Ok(Answer::Io),
            Some(value) => Ok(Answer::Now(value)),
            None if memories.fuses.offset(addr).is_some() => {
                Err(ComponentFault::Undefined { what: "a read of a reserved fuse" })
            }
            None => Ok(Answer::Io),
        }
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault> {
        let memories = &self.device.memories;
        if let Some(offset) = memories.sram.offset(addr) {
            self.sram[offset] = value;
            self.written[offset] = true;
            return Ok(Answer::Now(()));
        }
        if memories.fuses.offset(addr).is_some() {
            // DS40002204A section 6.10.3: the fuses "can be read by the CPU
            // or the UPDI, but can only be programmed or cleared by the UPDI".
            return Err(ComponentFault::Undefined { what: "a write to a fuse by the program" });
        }
        Ok(Answer::Io)
    }

    fn is_nvm(&self, addr: u16) -> bool {
        let memories = &self.device.memories;
        (NVM_START..memories.sram.start).contains(&addr) || addr >= memories.flash.start
    }
}

impl CoreMemory for Memory {
    /// Put the segments into flash, the EEPROM and the user row, and set the
    /// lock byte. The `.fuse` and `.signature` sections are checked before
    /// anything is loaded.
    fn load(&mut self, segments: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        let device = self.device;
        let ours: Vec<u8> =
            device.fuses.iter().filter_map(|fuse| self.fuses[fuse.address as usize]).collect();
        for Segment { addr, data } in segments {
            match Place::of(*addr, data.len())? {
                Place::Fuses(offset) => fuses::check(device, &ours, offset, data)?,
                Place::Signature(offset) => {
                    signature_check(&device.name, &device.signature, offset, data)?;
                }
                _ => {}
            }
        }
        for Segment { addr, data } in segments {
            let lock = device.lock.address as usize;
            let (memory, offset) = match Place::of(*addr, data.len())? {
                Place::Flash(start) => {
                    self.flash_load(start, data)?;
                    continue;
                }
                Place::Lock(0) if data.len() == 1 => {
                    self.fuses[lock] = Some(data[0]);
                    continue;
                }
                Place::Lock(_) => {
                    return Err(LoadError::OutOfRange { addr: *addr, len: data.len() });
                }
                Place::Fuses(_) | Place::Signature(_) => continue,
                Place::Eeprom(offset) => (&mut self.eeprom, offset as usize),
                Place::UserRow(offset) => (&mut self.user_row, offset as usize),
            };
            let bytes = memory.get_mut(offset..offset + data.len());
            let out = LoadError::OutOfRange { addr: *addr, len: data.len() };
            bytes.ok_or(out)?.copy_from_slice(data);
        }
        Ok(())
    }

    /// The data space, little-endian for accesses wider than a byte.
    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        (0..size.bytes()).rev().try_fold(0, |value, index| {
            let byte = self.peek(u16::try_from(addr.checked_add(index)?).ok()?)?;
            Some(value << 8 | u32::from(byte))
        })
    }

    /// A debugger writes SRAM alone.
    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.debug_read(addr, size)?;
        for (index, byte) in (0u32..size.bytes()).zip(value.to_le_bytes()) {
            let sram = self.device.memories.sram.offset((addr + index) as u16);
            let Some(offset) = sram else {
                return Some(Err(ComponentFault::Unmodelled {
                    what: "a debugger's write to a memory other than SRAM",
                }));
            };
            (self.sram[offset], self.written[offset]) = (byte, true);
        }
        Some(Ok(()))
    }

    fn request(&mut self, request: MemoryRequest) -> Result<(), ComponentFault> {
        let flash = self.device.memories.flash;
        match request {
            MemoryRequest::Close(_) => self.closed = true,
            MemoryRequest::Open(_) => self.closed = false,
            MemoryRequest::Erase { addr, len } => {
                if let Some(offset) = flash.offset(addr as u16) {
                    self.flash[offset / 2..(offset + len as usize) / 2].fill(0xFFFF);
                } else if let Some(bytes) = self.eeprom_bytes(addr as u16, len as usize) {
                    bytes.fill(0xFF);
                }
            }
            MemoryRequest::Program { addr, data } => {
                let undefined = Err(ComponentFault::Undefined {
                    what: "a write of a page that is not erased, which corrupts it",
                });
                if let Some(offset) = flash.offset(addr as u16) {
                    let page = &mut self.flash[offset / 2..(offset + data.len()) / 2];
                    if page.iter().any(|&word| word != 0xFFFF) {
                        return undefined;
                    }
                    for (word, bytes) in page.iter_mut().zip(data.chunks(2)) {
                        *word = u16::from_le_bytes([bytes[0], bytes[1]]);
                    }
                } else if let Some(bytes) = self.eeprom_bytes(addr as u16, data.len()) {
                    if bytes.iter().any(|&byte| byte != 0xFF) {
                        return undefined;
                    }
                    bytes.copy_from_slice(&data);
                }
            }
            _ => return Err(ComponentFault::Unmodelled { what: "a request to this memory" }),
        }
        Ok(())
    }

    /// Nothing has written SRAM. The other memories keep what they hold.
    fn power_off(&mut self) {
        self.sram.fill(0);
        self.written.fill(false);
    }
}
