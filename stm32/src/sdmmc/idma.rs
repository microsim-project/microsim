//! The IDMA of an SDMMC: section 31.5.6 of RM0456 rev 7.

use std::ops::Range;

use microsim_core::PeripheralFault;
use microsim_core::peripheral::Size;
use microsim_core::peripheral::task::Cx;

use super::bus::when;
use super::{ABR, FIFO, FIFORST, IDMABNDT, IDMABTC, IDMALA, Regs, ULA, ULS, Work, undefined};
use crate::{Shared, trustzone};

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
    /// The bytes that its buffer has yet to give or take, with a linked list.
    buffer: Option<u32>,
    /// The bytes of the last word that it has yet to store.
    rest: Option<u32>,
    /// It is on the bus.
    is_busy: bool,
    /// It has met an error, and makes no more accesses.
    has_failed: bool,
    /// No flag has shown the error yet.
    is_untold: bool,
}

impl Idma {
    /// A transfer of `bytes` from or to `address`, with a linked list if the
    /// buffer has a size.
    pub fn new(address: u32, bytes: u32, buffer: Option<u32>) -> Self {
        Idma {
            address,
            left: bytes,
            buffer,
            rest: None,
            is_busy: false,
            has_failed: false,
            is_untold: false,
        }
    }

    /// Whether it has a linked list of buffers.
    fn is_list(&self) -> bool {
        self.buffer.is_some()
    }

    /// Whether there was an error, for the flag that shows it.
    pub fn error_take(&mut self) -> bool {
        std::mem::take(&mut self.is_untold)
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

    /// Whether the IDMA of this transfer has met an error.
    pub(super) fn has_failed(&self) -> bool {
        self.idma.as_ref().is_some_and(|idma| idma.has_failed)
    }

    /// Whether all that was received has left the FIFO, or never will as the
    /// IDMA has failed.
    pub(super) fn is_stored(&self) -> bool {
        match &self.idma {
            Some(idma) if idma.has_failed => !idma.is_busy,
            _ => self.fifo.is_empty() && !self.is_mastering(),
        }
    }

    /// Whether nothing is left in the FIFO of a reception that is held: "the
    /// receive FIFO is empty and when IDMAEN = 0 reset with FIFORST".
    pub(super) fn is_drained(&self) -> bool {
        if self.has_idma() { self.is_stored() } else { self.is_flushed() }
    }

    /// Whether nothing is left in the FIFO after a transfer that failed: "when
    /// the FIFO is empty and when IDMAEN = 0 reset with FIFORST".
    pub(super) fn is_flushed(&self) -> bool {
        if !self.has_idma() {
            return self.dctrl & FIFORST != 0;
        }
        let receives = matches!(self.data, Some(Work::Transfer { receives: true, .. }));
        if let Some(idma) = self.idma.as_ref().filter(|idma| idma.has_failed || idma.is_list()) {
            // "The IDMA linked list is stopped and the FIFO is flushed/reset."
            return !idma.is_busy;
        }
        !self.is_mastering() && !(receives && !self.fifo.is_empty())
    }

    /// How many accesses the IDMA makes next, without a break.
    fn burst(&self) -> usize {
        let (Some(idma), Some(Work::Transfer { receives, .. })) = (&self.idma, self.data) else {
            return 0;
        };
        let is_stopped = idma.is_list() && (self.is_over || idma.buffer == Some(0));
        if idma.has_failed || is_stopped {
            return 0;
        }
        let words = self.fifo.len();
        // The size of a buffer is a multiple of a burst.
        let is_last = idma.left < 4 * BURST as u32;
        if receives {
            match words {
                _ if idma.rest.is_some() => 1,
                BURST.. => BURST,
                1.. if is_last || self.is_over || self.is_held => 1,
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
        if let Some(buffer) = &mut idma.buffer {
            *buffer = buffer.saturating_sub(bytes);
        }
        idma.is_busy = true;
        Some(Beat { address, size, value })
    }

    /// The access is over, with what was read.
    fn beat_end(&mut self, answer: Option<u32>, receives: bool) {
        let Some(answer) = answer else { return self.idma_fail() };
        let Some(idma) = &mut self.idma else { return };
        idma.is_busy = false;
        let (is_empty, is_done) = (idma.buffer == Some(0), idma.left == 0);
        if !receives && !self.is_over {
            self.fifo.push_back(answer);
        }
        if is_empty && self.idmalar & ULA != 0 {
            self.flags |= IDMABTC;
        } else if is_empty && !is_done {
            // "The linked list ends with ULA = 0", and not the data.
            self.idma_fail();
        }
    }

    /// The IDMA makes no more accesses.
    fn idma_fail(&mut self) {
        if let Some(idma) = &mut self.idma {
            idma.is_busy = false;
            idma.has_failed = true;
            idma.is_untold = true;
        }
    }

    /// Whether the IDMA has to load the next item of its linked list.
    fn needs_item(&self) -> bool {
        self.idma
            .as_ref()
            .is_some_and(|idma| idma.buffer == Some(0) && idma.left > 0 && !idma.has_failed)
    }

    /// Go on with an item of the linked list: its SDMMC_IDMALAR,
    /// SDMMC_IDMABASER and SDMMC_IDMABSIZER, the last if ULS is set.
    fn item_take(&mut self, item: &[u32]) -> Result<(), PeripheralFault> {
        self.idmalar = item[0] & (ULA | ULS | ABR | IDMALA);
        self.idmabaser = item[1] & !0b11;
        if let Some(size) = item.get(2) {
            self.idmabsizer = size & IDMABNDT;
        }
        if self.idmalar & ABR == 0 {
            self.idma_fail();
            return Ok(());
        }
        if self.idmabsizer == 0 {
            return undefined("a buffer without a size for an SDMMC's IDMA (IDMABNDT)");
        }
        if let Some(idma) = &mut self.idma {
            idma.is_busy = false;
            idma.address = self.idmabaser;
            idma.buffer = Some(self.idmabsizer);
        }
        Ok(())
    }
}

/// Move the data between the FIFO and the memory, an access for each cycle of
/// the kernel clock.
pub(super) async fn run(cx: &Cx<Regs>) {
    loop {
        when(cx, |regs| regs.burst() > 0 || regs.needs_item()).await;
        if cx.regs(|regs| regs.needs_item()) {
            item_load(cx).await;
            continue;
        }
        for _ in 0..cx.regs(|regs| regs.burst()) {
            cx.until(cx.now() + 1).await;
            let Some(beat) = cx.regs(Regs::beat) else { break };
            let answer = access(cx, &beat).await;
            cx.regs(|regs| regs.beat_end(answer, beat.value.is_some()));
        }
    }
}

/// The address outside the secure aliases, which a chip with TrustZone on has.
fn target_of(address: u32, cx: &Cx<Regs>) -> u32 {
    let has_aliases = cx.access(|_, bus| bus.shared::<Shared>().u5.gtzc.has_trustzone());
    if has_aliases { trustzone::canonical(address) } else { address }
}

/// Make an access. Returns what was read, or `None` for "a reserved address
/// space".
async fn access(cx: &Cx<Regs>, &Beat { address, size, value }: &Beat) -> Option<u32> {
    if !TARGETS.iter().any(|target| target.contains(&target_of(address, cx))) {
        return None;
    }
    // Section 3.5.4: the GTZC gives them their rights.
    let rights = cx.access(|regs, bus| bus.shared::<Shared>().u5.gtzc.master(regs.source));
    match value {
        Some(value) => cx.bus_write_as(rights, address, size, value).await.ok().map(|()| 0),
        None => cx.bus_read_as(rights, address, size).await.ok(),
    }
}

/// Load the next item of the linked list, and go on with its buffer.
async fn item_load(cx: &Cx<Regs>) {
    let (start, words) = cx.regs(|regs| {
        if let Some(idma) = &mut regs.idma {
            idma.is_busy = true;
        }
        let words = if regs.idmalar & ULS != 0 { 3 } else { 2 };
        (regs.idmabar.wrapping_add(regs.idmalar & IDMALA), words)
    });
    let mut item = vec![];
    for index in 0..words {
        cx.until(cx.now() + 1).await;
        let address = start.wrapping_add(4 * index);
        let Some(word) = access(cx, &Beat { address, size: Size::Word, value: None }).await else {
            return cx.regs(Regs::idma_fail);
        };
        item.push(word);
    }
    if let Err(fault) = cx.regs(|regs| regs.item_take(&item)) {
        cx.fault(fault);
    }
}
