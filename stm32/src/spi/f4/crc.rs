//! The CRC of the frames: PY32F040 Reference Manual V0.2 section 29.3.13.
//!
//! With CRCEN, each data frame goes into SPI_TXCRCR as it goes out, and into
//! SPI_RXCRCR as it comes in, with the polynomial in SPI_CRCPR. Frames of 8
//! bits make a CRC of 8 bits with the low half of the polynomial, and frames of
//! 16 bits one of 16. Both start at 0 as CRCEN is set.
//!
//! With CRCNEXT, SPI_TXCRCR goes out in a frame after those in TXFIFO. The
//! frame that comes in meanwhile is not part of the CRC. It goes to RXFIFO, and
//! CRCERR is set if it is not what SPI_RXCRCR has. A DMA channel that writes
//! the last of its items to SPI_DR has the same done (section 29.3.13.3).
//!
//! On the STM32F4 it works in the receive-only modes and the bidirectional ones
//! too, and an SCK that runs while a target is not enabled disturbs its CRC
//! (RM0383 rev 4 section 20.3.6). The frame after that is a fault, unless CRCEN
//! is cleared and set before it. The section has it so with NSS high too, but
//! on an STM32F411RET6 a frame that an enabled target was not selected for left
//! its CRC alone.
//!
//! The model clears CRCNEXT as the CRC's frame starts, which the manual does
//! not say. On that chip it was clear within a bit of the start. Section
//! 29.3.13.2 has the CRC follow the frame "currently processed", and section
//! 29.5.1 has CRCNEXT set after "the last data is written". They agree with
//! TXFIFO empty.
//!
//! A fault: CRCEN with LSBFIRST, of which the section does not say what order
//! it gives the CRC, and on the PY32F040 an even polynomial, and CRCEN with
//! BIDIMODE or RXONLY, as it "can only be used in full duplex mode". A read of
//! the CRC with BSY set is a finding, as it "will likely read an incorrect
//! value".
// TODO: check on hardware what the CRC is with LSBFIRST.

use microsim_core::sim::Time;

/// The CRCs and what is to become of them.
#[derive(Clone)]
pub(super) struct Crc {
    /// SPI_CRCPR.
    pub(super) polynomial: u16,
    /// SPI_TXCRCR and SPI_RXCRCR.
    pub(super) sent: u16,
    pub(super) received: u16,
    /// The flag CRCERR.
    pub(super) error: bool,
    /// The DMA has written its last item, so the CRC follows.
    pub(super) after_dma: bool,
    /// The frame under way is the CRC's.
    pub(super) in_frame: bool,
    /// SCK has disturbed the CRC of a target without SPE, on the STM32F4, and
    /// up to when that has been looked for.
    pub(super) disturbed: bool,
    pub(super) watched: Time,
}

impl Crc {
    pub(super) const RESET: Crc = Crc {
        polynomial: 0x0007,
        sent: 0,
        received: 0,
        error: false,
        after_dma: false,
        in_frame: false,
        disturbed: false,
        watched: Time::ZERO,
    };

    /// Take CRCEN being set at `time`.
    pub(super) fn restart(&mut self, time: Time) {
        (self.disturbed, self.watched) = (false, time);
        (self.sent, self.received) = (0, 0);
        self.after_dma = false;
    }

    /// Take the frame `data` of `bits` bits that goes out.
    pub(super) fn send(&mut self, data: u16, bits: u32) {
        self.sent = step(self.sent, data, bits, self.polynomial);
    }

    /// Take the frame `data` of `bits` bits that has come in, which the CRC's
    /// frame is checked with.
    pub(super) fn receive(&mut self, data: u16, bits: u32) {
        if self.in_frame {
            self.error |= data != self.received;
        } else {
            self.received = step(self.received, data, bits, self.polynomial);
        }
    }
}

/// `crc` with the frame `data` of `bits` bits added, MSB first.
pub(in crate::spi) fn step(crc: u16, data: u16, bits: u32, polynomial: u16) -> u16 {
    let mask = u16::MAX >> (16 - bits);
    let mut crc = (crc ^ data) & mask;
    for _ in 0..bits {
        let carry = crc >> (bits - 1) & 1 != 0;
        crc = crc << 1 & mask;
        if carry {
            crc ^= polynomial & mask;
        }
    }
    crc
}
