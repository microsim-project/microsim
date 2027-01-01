//! The check of the flash by its CRC-16-CCITT. DS40002204A chapter 27.
//!
//! A scan starts with the first instruction that begins three cycles after the
//! write of ENABLE, or later, and halts the CPU for three cycles for each word
//! of flash. The core has the flash, so it works out the checksum: see
//! [`super::chip`]. BUSY is set from the write on, as in Microchip's simulator.
//!
//! If the CPU goes to sleep first, the scan comes once it is awake again,
//! before the handler of the interrupt that woke it (section 27.3.4).
//!
//! With [`Erratum::CrcscanPart`] a scan of a part of the flash faults.
//!
//! # Not modelled
//!
//! The scan before the program starts, which the fuse CRCSRC asks for, and a
//! scan while BOOTLOCK hides the boot section, of which no document says what
//! the scan reads. The latter faults.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};

use super::cpuint;
use super::description::{Description, ModelledRegister};
use super::errata::{Errata, Erratum};
use super::nvmctrl::Sections;

pub const CTRLA: u32 = 0;
const CTRLB: u32 = 1;
const STATUS: u32 = 2;

pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTRLA", offset: CTRLA, reset: Some(0) },
    ModelledRegister { name: "CTRLB", offset: CTRLB, reset: Some(0) },
    ModelledRegister { name: "STATUS", offset: STATUS, reset: Some(OK) },
];

/// The bits of CTRLA. Section 27.5.1.
const RESET: u8 = 1 << 7;
const NMIEN: u8 = 1 << 1;
pub const ENABLE: u8 = 1 << 0;

/// The bits of CTRLB. Section 27.5.2.
const MODE: u8 = 0b11 << 4;
const SRC: u8 = 0b11;

/// The bits of STATUS. Section 27.5.3.
const OK: u8 = 1 << 1;
const BUSY: u8 = 1 << 0;

/// The cycles from the write of ENABLE to the scan. Section 27.3.1.
const START_CYCLES: u64 = 3;

/// The cycles that a word takes. Section 27.3.2.
const WORD_CYCLES: u64 = 3;

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    /// How many bytes of flash there are to check, by SRC.
    lengths: [u32; 3],
    errata: Errata,
    ctrla: u8,
    source: u8,
    ok: bool,
    /// From which cycle the scan that ENABLE asked for begins.
    begins: Option<u64>,
    /// Until which cycle the scan takes, and whether it is a success.
    scan: Option<(u64, bool)>,
}

pub type Crcscan = Async<Regs>;

/// The CRCSCAN at `base` of the flash of `device`, which is in `sections`.
pub fn new(base: u16, device: &Description, sections: Sections, errata: Errata) -> Crcscan {
    let regs = Regs {
        base: base.into(),
        lengths: [device.memories.flash.size.into(), sections.code, sections.boot],
        errata,
        ctrla: 0,
        source: 0,
        ok: true,
        begins: None,
        scan: None,
    };
    Async::new(regs, |cx| async move {
        loop {
            if let Some((ends, ok)) = cx.regs(|regs| regs.scan) {
                cx.until(ends).await;
                cx.regs(|regs| (regs.scan, regs.ok) = (None, ok));
            } else {
                cx.written().await;
            }
        }
    })
}

/// What tells the CRCSCAN that its scan begins, and whether it is a success.
pub fn begun(ok: bool) -> Signal {
    Signal { number: 0, data: [ok.into(), 0] }
}

/// The checksum of `words`, low bytes first, whose last word holds the one of
/// those before it, high byte first. It is 0 if they agree. Sections 27.2 and
/// 27.3.2.1.
pub fn checksum(words: &[u16]) -> u16 {
    let bytes = words.iter().flat_map(|word| word.to_le_bytes());
    bytes.fold(0xFFFF, |sum, byte| {
        (0..8).fold(sum ^ u16::from(byte) << 8, |sum, _| {
            sum << 1 ^ if sum >> 15 != 0 { 0x1021 } else { 0 }
        })
    })
}

impl Regs {
    /// From which cycle a scan begins, if one is asked for, and how many bytes
    /// of flash it reads.
    pub fn begins(&self) -> Option<(u64, u32)> {
        Some((self.begins?, self.lengths[usize::from(self.source)]))
    }

    fn is_busy(&self) -> bool {
        self.begins.is_some() || self.scan.is_some()
    }

    /// The request, which "remains active until a System Reset" (section
    /// 27.3.3).
    fn has_failed(&self) -> bool {
        !self.is_busy() && !self.ok && self.ctrla & NMIEN != 0
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        let ok = if self.ok { OK } else { 0 };
        Ok(match addr - self.base {
            CTRLA => self.ctrla,
            CTRLB => self.source,
            _ => ok | if self.is_busy() { BUSY } else { 0 },
        }
        .into())
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let value = value as u8;
        // Neither is writable then: sections 27.5.1 and 27.5.2.
        if self.has_failed() {
            return Ok(());
        }
        match addr - self.base {
            CTRLA if value & RESET != 0 => {
                if self.ctrla & NMIEN == 0 || !self.is_busy() {
                    (self.source, self.ok, self.begins) = (0, true, None);
                    self.ctrla &= NMIEN;
                }
            }
            CTRLA if !self.is_busy() => {
                self.ctrla |= value & (NMIEN | ENABLE);
                if value & ENABLE != 0 {
                    let is_part = self.lengths[usize::from(self.source)] != self.lengths[0];
                    if is_part && self.errata.has(Erratum::CrcscanPart) {
                        return Err(PeripheralFault::Undefined {
                            what: "a scan of a part of the flash, which an erratum has not \
                                   working (CRCSCAN.CTRLB.SRC)",
                        });
                    }
                    self.begins = Some(cx.cycle + START_CYCLES);
                    self.ok = true;
                }
            }
            CTRLB if !self.is_busy() => {
                if value & MODE != 0 || value & SRC == SRC {
                    return Err(PeripheralFault::Undefined {
                        what: "a reserved mode or source of a scan (CRCSCAN.CTRLB)",
                    });
                }
                self.source = value & SRC;
            }
            _ => {}
        }
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.has_failed()) << cpuint::NMI
    }

    /// The scan begins: see [`begun`].
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some((_, bytes)) = self.begins() {
            let cycles = u64::from(bytes) / 2 * WORD_CYCLES;
            cx.core_halt(cycles);
            (self.begins, self.scan) = (None, Some((cx.cycle + cycles, signal.data[0] != 0)));
        }
        Ok(())
    }

    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        self.clone_from(initial);
    }
}

#[cfg(test)]
mod tests;
