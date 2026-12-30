//! What the Rx handler does: the acceptance filters and the Rx FIFOs, in RM0456
//! rev 7 sections 70.3.6 to 70.3.8, 70.3.11 and 70.3.12.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_proto::can::{Fragment, Frame, Id};

use super::memory::{self, ELEMENT, EXTENDED_FILTERS, STANDARD_FILTERS};
use super::{
    ANFE, ANFS, F0OM, F1OM, HPM, LSE, LSS, PXE, RBRS, REDL, RESI, RF0F, RF0L, RF0N, RRFE, RRFS,
    Regs, field, reg, undefined,
};

/// The elements of an Rx FIFO, and of the Tx event FIFO.
pub const ELEMENTS: u32 = 3;

/// XTD and RTR in the first word of an element.
pub const XTD: u32 = 1 << 30;
pub const RTR: u32 = 1 << 29;

/// ESI in the first word, and FDF and BRS in the second.
pub const ESI: u32 = 1 << 31;
pub const FDF: u32 = 1 << 21;
pub const BRS: u32 = 1 << 20;

/// The indices of an Rx FIFO or of the Tx event FIFO.
#[derive(Clone, Copy, Debug, Default)]
pub struct Fifo {
    get: u32,
    pub fill: u32,
    /// The acknowledge index, as it was written last.
    pub acknowledged: u32,
}

impl Fifo {
    pub fn put(&self) -> u32 {
        (self.get + self.fill) % ELEMENTS
    }

    pub fn is_full(&self) -> bool {
        self.fill == ELEMENTS
    }

    /// Add an element at the put index, over the oldest if it is full.
    pub fn add(&mut self) {
        if self.is_full() {
            self.get = (self.get + 1) % ELEMENTS;
        } else {
            self.fill += 1;
        }
    }

    /// FDCAN_RXFnS or FDCAN_TXEFS.
    pub fn status(&self, is_lost: bool) -> u32 {
        let flags = u32::from(is_lost) << 25 | u32::from(self.is_full()) << 24;
        flags | self.put() << 16 | self.get << 8 | self.fill
    }

    /// Release the elements up to that with the index `index` (section 70.3.7).
    pub fn acknowledge(&mut self, index: u32) -> Result<(), PeripheralFault> {
        let released = (index + ELEMENTS - self.get) % ELEMENTS + 1;
        if index >= ELEMENTS || released > self.fill {
            // "The FDCAN does not check for erroneous values."
            return undefined("an FDCAN's FIFO acknowledge index of an element that is not in it");
        }
        (self.get, self.acknowledged) = ((index + 1) % ELEMENTS, index);
        self.fill -= released;
        Ok(())
    }
}

/// What the filters make of a frame.
#[derive(Clone, Copy, Debug)]
struct Verdict {
    /// The FIFO to store it in, unless it is rejected.
    fifo: Option<usize>,
    /// The index of the element that it matched.
    index: Option<u32>,
    is_priority: bool,
}

/// The first word of an element for a frame with `id`.
fn first_word(id: Id, remote: bool) -> u32 {
    let id = match id {
        Id::Standard(id) => u32::from(id) << 18,
        Id::Extended(id) => XTD | id,
    };
    id | if remote { RTR } else { 0 }
}

/// FDF and BRS of the second word.
pub fn format_bits(is_flexible: bool, switches_rate: bool) -> u32 {
    let fdf = if is_flexible { FDF } else { 0 };
    fdf | if switches_rate { BRS } else { 0 }
}

/// Whether `id` matches a filter of the type `kind`, an EFT or an SFT but 11.
fn matches(kind: u32, id: u32, first: u32, second: u32) -> bool {
    match kind {
        0b01 => id == first || id == second,
        // "Only the bits of the received message ID where the corresponding
        // mask bits are 1 are relevant".
        0b10 => id & second == first & second,
        _ => (first..=second).contains(&id),
    }
}

impl Regs {
    /// Pass a frame through the filters, unless it is rejected before (figures
    /// 889 and 890).
    ///
    /// RRFS and RRFE reject remote frames, by section 70.4.19 and ST's HAL. The
    /// figures have them the other way around.
    fn verdict(&self, id: Id, remote: bool, cx: &mut BusCx) -> Verdict {
        let rxgfc = self.get(reg::RXGFC);
        let (rejects, others, matched) = match id {
            Id::Standard(id) => (RRFS, ANFS, self.standard_match(id.into(), cx)),
            Id::Extended(id) => (RRFE, ANFE, self.extended_match(id, cx)),
        };
        if remote && rxgfc & rejects != 0 {
            return Verdict { fifo: None, index: None, is_priority: false };
        }
        let Some((index, action)) = matched else {
            let others = field(rxgfc, others) as usize;
            let fifo = Some(others).filter(|&fifo| fifo < 2);
            return Verdict { fifo, index: None, is_priority: false };
        };
        let fifo = match action & 0b11 {
            0b01 => Some(0),
            0b10 => Some(1),
            // To set the priority, or to reject it.
            _ => None,
        };
        Verdict { fifo, index: Some(index), is_priority: action >= 0b100 }
    }

    /// The first filter that a standard identifier matches, with its SFEC
    /// (section 70.3.11).
    fn standard_match(&self, id: u32, cx: &mut BusCx) -> Option<(u32, u32)> {
        let count = field(self.get(reg::RXGFC), LSS).min(28);
        for index in 0..count {
            let element = self.filter_read(STANDARD_FILTERS + index, cx);
            let (kind, action) = (element >> 30, element >> 27 & 0b111);
            let (first, second) = (element >> 16 & 0x7FF, element & 0x7FF);
            let is_enabled = kind != 0b11 && !matches!(action, 0 | 0b111);
            if is_enabled && matches(kind, id, first, second) {
                return Some((index, action));
            }
        }
        None
    }

    /// The same for an extended one, with its EFEC (section 70.3.12).
    fn extended_match(&self, id: u32, cx: &mut BusCx) -> Option<(u32, u32)> {
        let count = field(self.get(reg::RXGFC), LSE).min(8);
        for index in 0..count {
            let at = EXTENDED_FILTERS + 2 * index;
            let [first, second] = [at, at + 1].map(|word| self.filter_read(word, cx));
            let (kind, action) = (second >> 30, first >> 29);
            // "XIDAM mask not applied".
            let mask = if kind == 0b11 { u32::MAX } else { self.get(reg::XIDAM) };
            let [first, second] = [first, second].map(|word| word & 0x1FFF_FFFF);
            let is_enabled = !matches!(action, 0 | 0b111);
            if is_enabled && matches(kind, id & mask, first, second) {
                return Some((index, action));
            }
        }
        None
    }

    fn filter_read(&self, word: u32, cx: &mut BusCx) -> u32 {
        self.memory.read(word, "an FDCAN's acceptance filter", cx)
    }

    /// A frame was received without an error, or the controller has sent it to
    /// itself.
    pub(super) fn received(&mut self, frame: &Frame, cx: &mut BusCx) {
        if frame.is_flexible() {
            let brs = if frame.switches_rate() { RBRS } else { 0 };
            let esi = if frame.is_sender_passive() { RESI } else { 0 };
            // PXE stays until it is read.
            self.last_flexible = self.last_flexible & PXE | REDL | brs | esi;
        }
        self.store(&(*frame).into(), cx);
    }

    fn store(&mut self, frame: &Fragment, cx: &mut BusCx) {
        let (Some(id), Some((remote, _))) = (frame.id(), frame.control()) else { return };
        let verdict = self.verdict(id, remote, cx);
        // MSI and BIDX of FDCAN_HPMS (section 70.4.21).
        let mut stored = 0;
        if let Some(fifo) = verdict.fifo {
            // The flags of FIFO 1 are three bits above those of FIFO 0.
            let flag = |flag: u32| flag << (3 * fifo);
            if self.is_blocked(fifo) {
                self.ir |= flag(RF0L);
                stored = 0b01 << 6;
            } else {
                let put = self.received[fifo].put();
                stored = (0b10 | fifo as u32) << 6 | put;
                self.element_write(fifo, frame, verdict);
                let was_full = self.received[fifo].is_full();
                self.received[fifo].add();
                self.ir |= flag(RF0N);
                if self.received[fifo].is_full() && !was_full {
                    self.ir |= flag(RF0F);
                }
            }
        }
        if verdict.is_priority {
            let list = u32::from(matches!(id, Id::Extended(_)));
            self.hpms = list << 15 | verdict.index.unwrap_or(0) << 8 | stored;
            self.ir |= HPM;
        }
    }

    /// Store what arrived of a frame that ended in an error: "The put index of
    /// the matching Rx FIFO is not updated, but the related Rx FIFO element is
    /// partly overwritten" (section 70.3.6).
    pub(super) fn damaged(&mut self, frame: &Fragment, cx: &mut BusCx) {
        let (Some(id), Some((remote, _))) = (frame.id(), frame.control()) else { return };
        let verdict = self.verdict(id, remote, cx);
        if let Some(fifo) = verdict.fifo
            && !self.is_blocked(fifo)
        {
            self.element_write(fifo, frame, verdict);
        }
    }

    /// Whether an Rx FIFO takes no frame: it is full, and in blocking mode.
    fn is_blocked(&self, fifo: usize) -> bool {
        let overwrites = self.get(reg::RXGFC) & [F0OM, F1OM][fifo] != 0;
        self.received[fifo].is_full() && !overwrites
    }

    /// Write a frame to the element at the put index of an Rx FIFO (section
    /// 70.3.8).
    fn element_write(&mut self, fifo: usize, frame: &Fragment, verdict: Verdict) {
        let (Some(id), Some((remote, dlc))) = (frame.id(), frame.control()) else { return };
        let at = memory::RECEIVED[fifo] + ELEMENT * self.received[fifo].put();
        let filter = verdict.index.map_or(1 << 31, |index| index << 24);
        let stamp = u32::from(self.time.captured);
        let esi = if frame.is_sender_passive() { ESI } else { 0 };
        let format = format_bits(frame.is_flexible(), frame.switches_rate());
        self.memory.write(at, esi | first_word(id, remote));
        self.memory.write(at + 1, filter | format | u32::from(dlc) << 16 | stamp);
        for (word, bytes) in (at + 2..).zip(frame.bytes().chunks(4)) {
            let mut data = [0; 4];
            data[..bytes.len()].copy_from_slice(bytes);
            self.memory.write(word, u32::from_le_bytes(data));
        }
    }
}
