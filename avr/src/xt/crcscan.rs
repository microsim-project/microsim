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
//! # Before the program starts
//!
//! With the fuse CRCSRC the chip checks the flash at the end of each reset,
//! which lasts as much longer as the scan takes, on the clock that the chip
//! starts with (section 12.3.2.2). If the check fails, the CPU runs no code
//! until the next reset (section 27.3.1), which is a finding. [`super::chip`]
//! does that, and the peripherals run on.
//!
//! MODE of CTRLB "will read out non-zero" then, and has to be 0 for a scan by
//! the program (section 27.5.2), which faults before. No document gives its
//! value: the model has the 2 of Microchip's simulator, and a read of it is a
//! finding.
//!
//! # Not modelled
//!
//! A scan while BOOTLOCK hides the boot section, of which no document says what
//! it reads. It faults.

use microsim_core::peripheral::task::{Async, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Signal, Size};
use microsim_core::{Finding, PeripheralFault};

use super::cpuint;
use super::description::{Description, ModelledRegister};
use super::errata::{Errata, Erratum};
use super::fuses::Selected;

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
/// What MODE reads after the check before the program starts.
const MODE_AT_START: u8 = 2 << 4;

/// The bits of STATUS. Section 27.5.3.
const OK: u8 = 1 << 1;
const BUSY: u8 = 1 << 0;

/// The cycles from the write of ENABLE to the scan. Section 27.3.1.
const START_CYCLES: u64 = 3;

/// The cycles that a word takes. Section 27.3.2.
const WORD_CYCLES: u64 = 3;

/// The check of the flash before the program starts, which the fuse CRCSRC
/// selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AtStart {
    /// What SRC of CTRLB reads after it.
    pub source: u8,
    /// How many bytes of flash it reads.
    pub bytes: u32,
}

impl AtStart {
    /// For how many cycles of the clock that the chip starts with the reset is
    /// longer.
    pub fn cycles(self) -> u64 {
        scan_cycles(self.bytes)
    }
}

/// How many cycles a scan of `bytes` of flash takes.
fn scan_cycles(bytes: u32) -> u64 {
    u64::from(bytes) / 2 * WORD_CYCLES
}

/// The registers.
#[derive(Clone, Debug)]
pub struct Regs {
    base: u32,
    /// How many bytes of flash there are to check, by SRC.
    lengths: [u32; 3],
    errata: Errata,
    ctrla: u8,
    source: u8,
    /// MODE, at its place in CTRLB.
    mode: u8,
    ok: bool,
    /// From which cycle the scan that ENABLE asked for begins.
    begins: Option<u64>,
    /// Until which cycle the scan takes, and whether it is a success.
    scan: Option<(u64, bool)>,
}

pub type Crcscan = Async<Regs>;

/// The CRCSCAN at `base` of the flash of `device`, whose sections the fuses
/// have `selected`, and its check before the program starts.
pub fn new(base: u16, device: &Description, selected: &Selected, errata: Errata) -> Crcscan {
    let Selected { sections, check, .. } = selected;
    let regs = Regs {
        base: base.into(),
        lengths: [device.memories.flash.size.into(), sections.code, sections.boot],
        errata,
        ctrla: if check.is_some() { ENABLE } else { 0 },
        source: check.map_or(0, |check| check.source),
        mode: if check.is_some() { MODE_AT_START } else { 0 },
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

/// What the core tells the CRCSCAN: that its scan begins, and that the one
/// before the program starts is over.
const BEGUN: u32 = 0;
const CHECKED: u32 = 1;

/// What tells the CRCSCAN that its scan begins, and whether it is a success.
pub fn begun(ok: bool) -> Signal {
    Signal { number: BEGUN, data: [ok.into(), 0] }
}

/// What tells the CRCSCAN whether the check before the program starts is a
/// success.
pub fn checked(ok: bool) -> Signal {
    Signal { number: CHECKED, data: [ok.into(), 0] }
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
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        let ok = if self.ok { OK } else { 0 };
        Ok(match addr - self.base {
            CTRLA => self.ctrla,
            CTRLB => {
                if self.mode != 0 {
                    let by = "MODE after the check of the flash before the program started \
                              (CRCSCAN.CTRLB)";
                    cx.report(Finding::undefined_register(cx.time(), by));
                }
                self.mode | self.source
            }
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
                    (self.source, self.mode) = (0, 0);
                    (self.ok, self.begins) = (true, None);
                    self.ctrla &= NMIEN;
                }
            }
            CTRLA if !self.is_busy() => {
                self.ctrla |= value & (NMIEN | ENABLE);
                if value & ENABLE != 0 {
                    if self.mode != 0 {
                        return Err(PeripheralFault::Undefined {
                            what: "a scan with MODE as the check of the flash before the program \
                                   started has left it, which has to be 0 (CRCSCAN.CTRLB)",
                        });
                    }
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
                (self.source, self.mode) = (value & SRC, 0);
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

    /// The scan begins, or the check before the program starts is over: see
    /// [`begun`] and [`checked`].
    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if signal.number == CHECKED {
            self.ok = signal.data[0] != 0;
        } else if let Some((_, bytes)) = self.begins() {
            let cycles = scan_cycles(bytes);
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
