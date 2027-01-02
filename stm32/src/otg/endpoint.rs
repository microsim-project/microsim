//! One direction of an endpoint: RM0456 rev 7 sections 72.15.43 to 72.15.53.

use super::fifo::Transmit;

// OTG_DIEPCTLx and OTG_DOEPCTLx.
pub const EPENA: u32 = 1 << 31;
pub const EPDIS: u32 = 1 << 30;
/// SODDFRM, or SD1PID, which is an OUT endpoint's alone.
pub const SET_ODD: u32 = 1 << 29;
/// SEVNFRM, or SD0PID.
pub const SET_EVEN: u32 = 1 << 28;
pub const SNAK: u32 = 1 << 27;
pub const CNAK: u32 = 1 << 26;
pub const TXFNUM: u32 = 0b1111 << 22;
pub const STALL: u32 = 1 << 21;
pub const SNPM: u32 = 1 << 20;
pub const EPTYP: u32 = 0b11 << 18;
pub const NAKSTS: u32 = 1 << 17;
/// EONUM, or DPID.
pub const ODD: u32 = 1 << 16;
pub const USBAEP: u32 = 1 << 15;
pub const MPSIZ: u32 = 0x7FF;

/// EPTYP of an isochronous endpoint.
pub const ISOCHRONOUS: u32 = 0b01 << 18;

/// That of an interrupt endpoint.
const INTERRUPT: u32 = 0b11 << 18;

// OTG_DIEPINTx and OTG_DOEPINTx, whose masks have the same places.
pub const XFRC: u32 = 1 << 0;
pub const EPDISD: u32 = 1 << 1;
/// STUP of an OUT endpoint, and TOC of an IN endpoint.
pub const STUP: u32 = 1 << 3;
pub const TOC: u32 = 1 << 3;
/// OTEPDIS of an OUT endpoint, and ITTXFE of an IN endpoint.
pub const OTEPDIS: u32 = 1 << 4;
pub const ITTXFE: u32 = 1 << 4;
pub const INEPNE: u32 = 1 << 6;
/// Of OUT endpoint 0 of the OTG_HS.
pub const B2BSTUP: u32 = 1 << 6;
/// Of every endpoint of the OTG_HS, with its DMA.
pub const AHBERR: u32 = 1 << 2;
pub const TXFE: u32 = 1 << 7;
pub const BERR: u32 = 1 << 12;
pub const NAK: u32 = 1 << 13;
/// Of an OUT endpoint of the OTG_HS.
pub const NYET: u32 = 1 << 14;
/// Of OUT endpoint 0 of the OTG_HS, with its DMA.
pub const STPKTRX: u32 = 1 << 15;

/// The way of its data, from the host's point of view.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    In,
    Out,
}

/// One direction of an endpoint.
#[derive(Clone, Copy, Debug, Default)]
pub struct Endpoint {
    /// TXFNUM, EPTYP, USBAEP and MPSIZ.
    pub config: u32,
    pub is_enabled: bool,
    /// CNAK was set without EPENA while it was not enabled.
    pub is_opened_alone: bool,
    /// EPDIS is set, and waits for the end of a transaction.
    pub is_disabling: bool,
    pub naks: bool,
    pub stalls: bool,
    /// The next data is DATA1, or the transfer is for the odd frames.
    pub odd: bool,
    /// Its interrupt flags.
    pub flags: u32,
    /// PKTCNT: the packets still to send or to receive.
    pub packets: u32,
    /// XFRSIZ: the bytes still to write to the transmit FIFO, or those that
    /// the transfer still has room for when the application has read the
    /// packets in the receive FIFO.
    pub bytes: u32,
    /// MCNT, STUPCNT or RXDPID.
    pub count: u32,
    /// What is left of `bytes` with the packets that are still in the receive
    /// FIFO.
    pub room: u32,
    /// A zero-length packet is to be sent.
    pub sends_empty: bool,
    /// Its transfer is over by a SETUP or a reset of the USB, which do not
    /// clear EPENA: see the docs of [`otg`](super).
    pub is_stale: bool,
    /// The frame that a part of its isochronous transfer has gone in, which the
    /// rest has to be in too.
    pub part_in: Option<u16>,
    /// OTG_DIEPDMAx or OTG_DOEPDMAx.
    pub dma: u32,
    /// The cycle at which it was enabled.
    pub enabled_at: u64,
}

impl Endpoint {
    pub fn is_isochronous(&self) -> bool {
        self.config & EPTYP == ISOCHRONOUS
    }

    pub fn is_interrupt(&self) -> bool {
        self.config & EPTYP == INTERRUPT
    }

    /// The maximum packet size in bytes, for endpoint `n`.
    pub fn most(&self, n: usize) -> u32 {
        if n == 0 { 64 >> (self.config & 0b11) } else { self.config & MPSIZ }
    }

    /// The transmit FIFO of an IN endpoint.
    pub fn fifo(&self) -> usize {
        ((self.config & TXFNUM) >> TXFNUM.trailing_zeros()) as usize
    }

    /// OTG_DIEPCTLx or OTG_DOEPCTLx.
    pub fn control(&self) -> u32 {
        let bit = |is_set, bit| if is_set { bit } else { 0 };
        self.config
            | bit(self.is_enabled, EPENA)
            | bit(self.is_disabling, EPDIS)
            | bit(self.stalls, STALL)
            | bit(self.naks, NAKSTS)
            | bit(self.odd, ODD)
    }

    /// OTG_DIEPTSIZx or OTG_DOEPTSIZx.
    pub fn size(&self) -> u32 {
        self.count << 29 | self.packets << 19 | self.bytes
    }

    /// Take a write of that register, of an IN endpoint with its FIFO, in which
    /// there may be packets of a transfer that goes on.
    pub fn size_set(&mut self, value: u32, masks: [u32; 3], fifo: Option<&Transmit>) {
        let [counts, packets, bytes] = masks;
        self.count = value >> 29 & counts;
        self.packets = value >> 19 & packets;
        self.bytes = value & bytes;
        self.part_in = None;
        if let Some(fifo) = fifo
            && self.is_enabled
            && !self.is_stale
        {
            let (held, _) = fifo.held();
            self.bytes = self.bytes.saturating_sub(held as u32);
            self.sends_empty = self.bytes == 0 && held == 0;
        }
    }

    /// Whether the transfer of an isochronous endpoint is for frame `number`.
    pub fn is_for_frame(&self, number: u16) -> bool {
        self.odd != number.is_multiple_of(2) && self.part_in.is_none_or(|part| part == number)
    }

    /// Whether it depends on the core if an OUT endpoint takes a packet: see
    /// the docs of [`otg`](super).
    pub fn is_undecided(&self) -> bool {
        self.is_opened_alone && !self.is_enabled && !self.naks && !self.stalls
    }

    /// End its transfer, and say why by `flag`.
    pub fn finish(&mut self, flag: u32) {
        (self.is_enabled, self.is_disabling) = (false, false);
        (self.is_stale, self.sends_empty, self.part_in) = (false, false, None);
        self.flags |= flag;
    }
}
