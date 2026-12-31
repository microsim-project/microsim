//! The frames of a USART: a start bit, data bits, a parity bit if any, and stop
//! bits.

/// The bits of a frame besides its start bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Format {
    /// How many data bits there are, 5 to 9.
    pub(crate) data: u8,
    pub(crate) parity: Option<Parity>,
    /// How many stop bits the transmitter sends. The receiver looks at the
    /// first only.
    pub(crate) stop: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Parity {
    Even,
    Odd,
}

impl Format {
    /// The parity bit that goes with `data`: DS40002061B section 20.4.1, the
    /// exclusive-or of all data bits, inverted for odd parity.
    fn parity(self, data: u16) -> Option<bool> {
        self.parity.map(|parity| data.count_ones().is_multiple_of(2) == (parity == Parity::Odd))
    }

    /// The number of the first stop bit in a frame, whose start bit is 0.
    pub(crate) fn stop_bit(self) -> u64 {
        1 + u64::from(self.data) + u64::from(self.parity.is_some())
    }

    /// The frame whose bits, from its start bit on, `bit` gives by number.
    pub(crate) fn received(self, bit: impl Fn(u64) -> bool) -> Received {
        let bits = u64::from(self.data);
        let data = (0..bits).fold(0, |data, n| data | u16::from(bit(n + 1)) << n);
        Received {
            data,
            frame_error: !bit(self.stop_bit()),
            parity_error: self.parity(data).is_some_and(|parity| bit(bits + 1) != parity),
        }
    }

    /// The bits of a frame in the order they are sent.
    pub(crate) fn frame(self, data: u16) -> impl Iterator<Item = bool> {
        std::iter::once(false)
            .chain((0..self.data).map(move |bit| data >> bit & 1 != 0))
            .chain(self.parity(data & ((1 << self.data) - 1)))
            .chain((0..self.stop).map(|_| true))
    }
}

/// A frame in the receive buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Received {
    pub(crate) data: u16,
    pub(crate) frame_error: bool,
    pub(crate) parity_error: bool,
}
