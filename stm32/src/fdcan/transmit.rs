//! What the Tx handler does: the Tx FIFO or queue and the Tx event FIFO, in
//! RM0456 rev 7 sections 70.3.4, 70.3.6, 70.3.9, 70.3.10 and 70.4.26 to
//! 70.4.36.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;
use microsim_proto::can::{Frame, Id};

use super::memory::{self, ELEMENT};
use super::receive::{BRS, ESI, FDF, RTR, XTD, format_bits};
use super::{
    ASM, BRSE, DAR, FDOE, Regs, TC, TCF, TEFF, TEFL, TEFN, TFE, TFQM, refused, reg, undefined,
};

/// The Tx buffers.
const COUNT: u32 = 3;

/// EFC in the second word of a Tx buffer, and ET in that of a Tx event.
const EFC: u32 = 1 << 23;
const ET_SENT: u32 = 0b01 << 22;
const ET_CANCELLED: u32 = 0b10 << 22;
/// MM and DLC in both.
const MM_DLC: u32 = 0xFF << 24 | 0xF << 16;

/// The frame that is going out.
#[derive(Clone, Copy, Debug)]
struct Current {
    buffer: u32,
    /// The first two words of its Tx buffer.
    header: [u32; 2],
    frame: Frame,
    /// Whether the node was error passive as the frame started.
    is_passive: bool,
}

/// The requests. Each register has a bit for each Tx buffer.
#[derive(Clone, Copy, Debug, Default)]
pub struct Transmit {
    /// FDCAN_TXBRP.
    pub pending: u32,
    /// FDCAN_TXBCR.
    pub cancelling: u32,
    /// FDCAN_TXBTO.
    pub occurred: u32,
    /// FDCAN_TXBCF.
    pub cancelled: u32,
    /// The put index.
    put: u32,
    /// The get index of the FIFO, and how many buffers from it on it holds.
    get: u32,
    held: u32,
    current: Option<Current>,
}

impl Transmit {
    /// FDCAN_TXFQS (section 70.4.27).
    pub fn status(&self, is_queue: bool) -> u32 {
        if is_queue {
            let is_full = self.pending == super::BUFFERS;
            return u32::from(is_full) << 21 | self.next_free() << 16;
        }
        u32::from(self.held == COUNT) << 21 | self.put << 16 | self.get << 8 | (COUNT - self.held)
    }

    /// The first buffer without a request from the put index on.
    fn next_free(&self) -> u32 {
        let mut buffers = (0..COUNT).map(|n| (self.put + n) % COUNT);
        buffers.find(|buffer| self.pending >> buffer & 1 == 0).unwrap_or(self.put)
    }

    /// Whether the word `word` of the message RAM is in a buffer with a
    /// request.
    pub fn is_pending_at(&self, word: u32) -> bool {
        let buffer = word.checked_sub(memory::BUFFERS).map(|word| word / ELEMENT);
        buffer.is_some_and(|buffer| self.pending >> buffer & 1 != 0)
    }
}

/// What a frame goes by in the queue, "with the lowest message ID (highest
/// priority)" first. "the standard message IDs are compared to bits [28:18] of
/// extended message IDs."
fn priority(header: u32) -> (u32, u32) {
    let id = header & 0x1FFF_FFFF;
    (id >> 18, if header & XTD != 0 { 1 + (id & 0x3_FFFF) } else { 0 })
}

impl Regs {
    pub(super) fn is_queue(&self) -> bool {
        self.get(reg::TXBC) & TFQM != 0
    }

    /// FDCAN_TXBAR (section 70.4.29).
    pub(super) fn transmissions_add(&mut self, requests: u32) -> Result<(), PeripheralFault> {
        if self.is_monitoring() {
            return Ok(());
        }
        // "If an add request is applied for a Tx buffer with pending
        // transmission request [...], the request is ignored."
        let added = requests & !self.transmit.pending;
        let is_queue = self.is_queue();
        let transmit = &mut self.transmit;
        if !is_queue {
            let (count, put) = (added.count_ones(), transmit.put);
            let expected: u32 = (0..count).map(|n| 1 << ((put + n) % COUNT)).sum();
            // With the FIFO full, that is a buffer with a request already.
            if added != expected {
                return undefined(
                    "a request for a Tx buffer that is not at the put index of an FDCAN's Tx FIFO",
                );
            }
            transmit.put = (put + count) % COUNT;
            transmit.held += count;
        }
        transmit.pending |= added;
        transmit.occurred &= !added;
        transmit.cancelled &= !added;
        if is_queue {
            transmit.put = transmit.next_free();
        }
        Ok(())
    }

    /// FDCAN_TXBCR (section 70.4.30).
    pub(super) fn transmissions_cancel(&mut self, requests: u32) {
        for buffer in (0..COUNT).filter(|buffer| requests >> buffer & 1 != 0) {
            if self.transmit.current.is_some_and(|current| current.buffer == buffer) {
                self.transmit.cancelling |= 1 << buffer;
            } else {
                self.transmission_drop(buffer);
            }
        }
    }

    /// The request for `buffer` is over.
    fn request_end(&mut self, buffer: u32) {
        let is_queue = self.is_queue();
        let transmit = &mut self.transmit;
        transmit.pending &= !(1 << buffer);
        transmit.cancelling &= !(1 << buffer);
        if is_queue || transmit.held == 0 {
            return;
        }
        // The get index goes on "to the next Tx buffer with a transmission
        // request is pending".
        while transmit.held > 0 && transmit.pending >> transmit.get & 1 == 0 {
            transmit.get = (transmit.get + 1) % COUNT;
            transmit.held -= 1;
        }
        if transmit.held == 0 {
            self.ir |= TFE;
        }
    }

    /// The request for `buffer` ends as cancelled.
    fn transmission_drop(&mut self, buffer: u32) {
        self.request_end(buffer);
        self.transmit.cancelled |= 1 << buffer;
        if self.get(reg::TXBCIE) >> buffer & 1 != 0 {
            self.ir |= TCF;
        }
    }

    /// Choose the frame to send next, which starts with the next bit.
    pub(super) fn transmission_start(
        &mut self,
        cx: &mut BusCx,
    ) -> Result<Option<Frame>, PeripheralFault> {
        let Transmit { pending, get, .. } = self.transmit;
        if pending == 0 {
            return Ok(None);
        }
        if self.cccr & ASM != 0 {
            return refused("a transmission of an FDCAN in restricted operation mode");
        }
        let mut read = |buffer: u32, word: u32| {
            let at = memory::BUFFERS + ELEMENT * buffer + word;
            self.memory.read(at, "an FDCAN's Tx buffer", cx)
        };
        let buffer = if self.is_queue() {
            let buffers = (0..COUNT).filter(|buffer| pending >> buffer & 1 != 0);
            // The first of those with the lowest.
            buffers.min_by_key(|&buffer| priority(read(buffer, 0))).unwrap_or(0)
        } else {
            get
        };
        let header = [0, 1].map(|word| read(buffer, word));
        let id = match header[0] & 0x1FFF_FFFF {
            id if header[0] & XTD != 0 => Id::Extended(id),
            id => Id::Standard((id >> 18) as u16),
        };
        let dlc = (header[1] >> 16 & 0xF) as u8;
        // Table 720.
        let is_flexible = self.cccr & FDOE != 0 && header[1] & FDF != 0;
        let frame = if header[0] & RTR != 0 {
            Frame::remote(id, dlc)
        } else {
            let with_code = if is_flexible { Frame::flexible_with_code } else { Frame::with_code };
            let words = with_code(id, dlc, &[]).bytes().len().div_ceil(4) as u32;
            let data = (0..words).flat_map(|word| read(buffer, 2 + word).to_le_bytes());
            let mut frame = with_code(id, dlc, &data.collect::<Vec<_>>());
            if is_flexible && self.cccr & BRSE != 0 && header[1] & BRS != 0 {
                frame = frame.with_rate_switch();
            }
            // "The ESI bit of the transmit buffer is OR-ed with the error
            // passive flag" (table 724), which the node does.
            if is_flexible && header[0] & ESI != 0 {
                frame = frame.with_passive_sender();
            }
            frame
        };
        let is_passive = self.counters.is_passive();
        self.transmit.current = Some(Current { buffer, header, frame, is_passive });
        Ok(Some(frame))
    }

    /// The frame that was going out, if there was one, is through, or has lost
    /// arbitration or met an error, after which it is sent again unless it is
    /// cancelled or DAR is set (sections 70.3.4 and 70.4.28).
    pub(super) fn transmission_end(&mut self, is_sent: bool) -> Option<Frame> {
        let Current { buffer, header, frame, is_passive } = self.transmit.current.take()?;
        let is_cancelled = self.transmit.cancelling >> buffer & 1 != 0;
        if !is_sent {
            if is_cancelled || self.cccr & DAR != 0 {
                self.transmission_drop(buffer);
            }
            return None;
        }
        if is_cancelled {
            self.transmission_drop(buffer);
        } else {
            self.request_end(buffer);
        }
        self.transmit.occurred |= 1 << buffer;
        if self.get(reg::TXBTIE) >> buffer & 1 != 0 {
            self.ir |= TC;
        }
        if header[1] & EFC != 0 {
            // ET is "always set for transmissions in DAR mode".
            let is_cancelled = is_cancelled || self.cccr & DAR != 0;
            let kind = if is_cancelled { ET_CANCELLED } else { ET_SENT };
            let format = format_bits(frame.is_flexible(), frame.switches_rate());
            self.event_store(header, u32::from(is_passive) << 31, kind | format);
        }
        // As the node has sent it.
        Some(if is_passive && frame.is_flexible() { frame.with_passive_sender() } else { frame })
    }

    /// Store a Tx event (section 70.3.10), with `esi` in its first word and
    /// `bits` in the second.
    fn event_store(&mut self, header: [u32; 2], esi: u32, bits: u32) {
        if self.events.is_full() {
            self.ir |= TEFL;
            return;
        }
        let at = memory::EVENTS + 2 * self.events.put();
        self.memory.write(at, esi | header[0] & !(1 << 31));
        let stamp = u32::from(self.time.captured);
        self.memory.write(at + 1, header[1] & MM_DLC | bits | stamp);
        self.events.add();
        self.ir |= TEFN;
        if self.events.is_full() {
            self.ir |= TEFF;
        }
    }
}
