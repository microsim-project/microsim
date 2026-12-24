//! The CRC of the STM32U5's SPI: section 68.5.3 of RM0456 rev 7.
//!
//! It takes the bits of the data as they go over the line, the highest first.
//! The polynomial has its highest bit in SPI_CRCPOLY, or CRC33_17 for one of 33
//! or 17 bits. After TSIZE frames a frame of CRCSIZE + 1 bits follows, with the
//! highest bits of the CRC, or with zeros after it if the CRC is shorter.

/// The polynomial and the two calculators.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Crc {
    polynomial: u64,
    sent: u64,
    received: u64,
}

impl Crc {
    /// The CRCs before the first bit: all ones or zeros, as TCRCINI and RCRCINI
    /// have them.
    pub(super) fn new(polynomial: u64, sent_ones: bool, received_ones: bool) -> Self {
        let crc = Crc { polynomial, sent: 0, received: 0 };
        let initial = |ones: bool| if ones { crc.mask() } else { 0 };
        Crc { sent: initial(sent_ones), received: initial(received_ones), ..crc }
    }

    /// The bits of the CRC: one less than the polynomial's.
    pub(super) fn degree(&self) -> u32 {
        self.polynomial.checked_ilog2().unwrap_or(0)
    }

    fn mask(&self) -> u64 {
        (1 << self.degree()) - 1
    }

    /// SPI_TXCRC and SPI_RXCRC.
    pub(super) fn sent(&self) -> u32 {
        self.sent as u32
    }

    pub(super) fn received(&self) -> u32 {
        self.received as u32
    }

    /// Take a frame of `bits` that went out, and one that came in.
    pub(super) fn add(&mut self, sent: Option<u32>, received: Option<u32>, bits: u32) {
        if let Some(sent) = sent {
            self.sent = self.after(self.sent, sent, bits);
        }
        if let Some(received) = received {
            self.received = self.after(self.received, received, bits);
        }
    }

    fn after(&self, crc: u64, frame: u32, bits: u32) -> u64 {
        (0..bits).rev().fold(crc, |crc, shift| {
            let out = crc >> (self.degree() - 1) & 1;
            let by = if out != u64::from(frame >> shift & 1) { self.polynomial } else { 0 };
            (crc << 1 ^ by) & self.mask()
        })
    }

    /// What the CRC's frame of `bits` sends, and what it should bring.
    pub(super) fn outgoing(&self, bits: u32) -> u32 {
        self.highest(self.sent, bits)
    }

    pub(super) fn expected(&self, bits: u32) -> u32 {
        self.highest(self.received, bits)
    }

    fn highest(&self, crc: u64, bits: u32) -> u32 {
        (crc << bits >> self.degree()) as u32
    }
}
