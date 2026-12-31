//! The IDMA of an SDMMC, with a single buffer: section 31.5.6 of RM0456 rev 7.

use std::ops::Range;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::Size;
use microsim_core::peripheral::task::Cx;

use super::bus::when;
use super::{FIFO, FIFORST, Regs, Work};

/// "The IDMA is enabled by the IDMAEN bit and supports burst transfers of 8
/// beats."
const BURST: usize = 8;

/// Where the IDMA's bus goes, section 2.1.10: "internal flash memory, internal
/// SRAMs (SRAM1, SRAM2, SRAM3, SRAM5, and SRAM6) and external memories through
/// FSMC, HSPI1, or OCTOSPIs".
const TARGETS: [Range<u32>; 3] =
    [0x0800_0000..0x0A00_0000, 0x2000_0000..0x2800_0000, 0x6000_0000..0xB000_0000];

/// The transfer that the IDMA makes.
#[derive(Clone, Debug)]
pub(super) struct Idma {
    address: u32,
    /// The bytes that it has yet to move.
    left: u32,
    /// The bytes of the last word that it has yet to store.
    rest: Option<u32>,
    /// It is on the bus.
    is_busy: bool,
}

impl Idma {
    pub fn new(address: u32, bytes: u32) -> Self {
        Idma { address, left: bytes, rest: None, is_busy: false }
    }
}

/// An access of the IDMA, a read without a value.
struct Beat {
    address: u32,
    size: Size,
    value: Option<u32>,
}

impl Regs {
    /// Whether the IDMA still has something to store, or is on the bus.
    pub(super) fn is_mastering(&self) -> bool {
        self.idma.as_ref().is_some_and(|idma| idma.is_busy || idma.rest.is_some())
    }

    /// Whether nothing is left in the FIFO after a transfer that failed: "when
    /// the FIFO is empty and when IDMAEN = 0 reset with FIFORST".
    pub(super) fn is_flushed(&self) -> bool {
        if !self.has_idma() {
            return self.dctrl & FIFORST != 0;
        }
        let receives = matches!(self.data, Some(Work::Transfer { receives: true, .. }));
        !self.is_mastering() && !(receives && !self.fifo.is_empty())
    }

    /// How many accesses the IDMA makes next, without a break.
    fn burst(&self) -> usize {
        let (Some(idma), Some(Work::Transfer { receives, .. })) = (&self.idma, self.data) else {
            return 0;
        };
        let words = self.fifo.len();
        let is_last = idma.left < 4 * BURST as u32;
        if receives {
            match words {
                _ if idma.rest.is_some() => 1,
                BURST.. => BURST,
                1.. if is_last || self.is_over => 1,
                _ => 0,
            }
        } else if self.is_over || idma.left == 0 {
            0
        } else if is_last {
            usize::from(words < FIFO)
        } else if words + BURST <= FIFO {
            BURST
        } else {
            0
        }
    }

    /// Begin the next access.
    fn beat(&mut self) -> Option<Beat> {
        let Some(Work::Transfer { receives, .. }) = self.data else { return None };
        if !receives && self.is_over {
            return None;
        }
        let idma = self.idma.as_mut()?;
        let address = idma.address;
        let (size, value) = if receives {
            let value = match idma.rest.take() {
                Some(value) => value,
                None => self.fifo.pop_front()?,
            };
            // "the last remaining data (1, 2 or 3 bytes) are stored with
            // halfword and or byte transfers."
            let size = match idma.left {
                1 => Size::Byte,
                2 | 3 => Size::Half,
                _ => Size::Word,
            };
            if idma.left == 3 {
                idma.rest = Some(value >> 16);
            }
            (size, Some(value))
        } else {
            (Size::Word, None)
        };
        let bytes = match size {
            Size::Byte => 1,
            Size::Half => 2,
            _ => 4,
        };
        idma.address = address.wrapping_add(bytes);
        idma.left = idma.left.saturating_sub(bytes);
        idma.is_busy = true;
        Some(Beat { address, size, value })
    }
}

/// Move the data between the FIFO and the memory, an access for each cycle of
/// the kernel clock.
pub(super) async fn run(cx: &Cx<Regs>) {
    loop {
        when(cx, |regs| regs.burst() > 0).await;
        for _ in 0..cx.regs(|regs| regs.burst()) {
            cx.until(cx.now() + 1).await;
            let Some(Beat { address, size, value }) = cx.regs(Regs::beat) else { break };
            let answer = if !TARGETS.iter().any(|target| target.contains(&address)) {
                None
            } else if let Some(value) = value {
                cx.bus_write(address, size, value).await.ok().map(|()| 0)
            } else {
                cx.bus_read(address, size).await.ok()
            };
            cx.access(|regs, bus| {
                let Some(answer) = answer else {
                    bus.fault(PeripheralFault::Unmodelled {
                        what: "a transfer error of an SDMMC's IDMA (SDMMC_STAR IDMATE)",
                    });
                    return;
                };
                if let Some(idma) = &mut regs.idma {
                    idma.is_busy = false;
                }
                if value.is_none() && !regs.is_over {
                    regs.fifo.push_back(answer);
                }
            });
        }
    }
}
