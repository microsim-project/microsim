//! What a UART does on its line: a transmitter and a receiver, which count
//! sixteenths of a cycle of the UART's core clock. TRM 1.4 sections 26.4.3 and
//! 26.4.4.
//!
//! Both are state machines, as they follow the registers and each other: a
//! loopback connects them, and the clock of each can stop in the middle of a
//! frame.

/// The format of a frame, by UART_CONF0_REG and UART_CLKDIV_REG.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Format {
    /// The length of a bit in sixteenths of a cycle: 16 CLKDIV + FRAG.
    pub bit: u64,
    pub data_bits: u32,
    /// Whether the parity bit, if there is one, makes the number of ones odd.
    pub parity_is_odd: Option<bool>,
    /// The length of the stop bits in halves of a bit.
    pub stop_halves: u64,
}

impl Format {
    fn parity(self, byte: u8) -> Option<bool> {
        self.parity_is_odd.map(|is_odd| byte.count_ones().is_multiple_of(2) == is_odd)
    }

    /// The bits of the data, as far as the frame has them.
    fn data(self, byte: u8) -> u8 {
        byte & (0xFF >> (8 - self.data_bits))
    }

    /// The bits of a frame up to its stop bits, the first at the lowest place,
    /// and their number.
    fn bits(self, byte: u8) -> (u32, u32) {
        let byte = self.data(byte);
        let parity = self.parity(byte);
        let bits =
            u32::from(byte) << 1 | u32::from(parity.unwrap_or(false)) << (1 + self.data_bits);
        (bits, 1 + self.data_bits + u32::from(parity.is_some()))
    }
}

/// What the line does next, when the transmitter is at the end of something.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Next {
    /// Send this byte.
    Byte(u8),
    /// Hold the line low for a number of bits.
    Break(u32),
    Nothing,
}

/// What has ended on the line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Ended {
    Frame,
    Break,
    /// The time between two frames.
    Space,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Sending {
    #[default]
    Nothing,
    /// The bits of a frame that are left, and their number.
    Bits(u32, u32),
    Stop,
    Break,
    /// The line is high after a break, for as long as the stop bits of a frame.
    Mark,
    Space,
}

/// The transmitter.
#[derive(Clone, Debug, Default)]
pub(super) struct Transmitter {
    sending: Sending,
    /// When what it does ends.
    ends: u64,
}

impl Transmitter {
    /// The level of the line, before it is inverted.
    pub fn level(&self) -> bool {
        match self.sending {
            Sending::Bits(bits, _) => bits & 1 != 0,
            Sending::Break => false,
            _ => true,
        }
    }

    pub fn is_busy(&self) -> bool {
        !matches!(self.sending, Sending::Nothing | Sending::Space)
    }

    /// When something changes, if anything does.
    pub fn due(&self) -> Option<u64> {
        (self.sending != Sending::Nothing).then_some(self.ends)
    }

    /// Whether it waits for something to send.
    pub fn is_idle(&self) -> bool {
        self.sending == Sending::Nothing
    }

    /// Start with `next` at the time `at`, which may be still to come.
    pub fn start(&mut self, next: Next, at: u64, format: Format) {
        (self.sending, self.ends) = match next {
            Next::Byte(byte) => {
                // The line stays high up to then.
                let (bits, count) = format.bits(byte);
                (Sending::Bits(bits << 1 | 1, count + 1), at)
            }
            Next::Break(bits) => (Sending::Break, at + u64::from(bits) * format.bit),
            Next::Nothing => (Sending::Nothing, at),
        };
    }

    /// Go on to what follows, at the time that [`Transmitter::due`] gives.
    /// `space` is the number of bits that have to be between two frames.
    /// Returns what has ended. The transmitter is idle after the last of it.
    pub fn step(&mut self, format: Format, space: u64) -> Option<Ended> {
        let stop = format.stop_halves * format.bit / 2;
        let (sending, lasts, ended) = match self.sending {
            Sending::Bits(bits, count) if count > 1 => {
                (Sending::Bits(bits >> 1, count - 1), format.bit, None)
            }
            Sending::Bits(..) => (Sending::Stop, stop, None),
            Sending::Break => (Sending::Mark, stop, None),
            Sending::Stop => (Sending::Space, space * format.bit, Some(Ended::Frame)),
            Sending::Mark => (Sending::Space, space * format.bit, Some(Ended::Break)),
            Sending::Space | Sending::Nothing => (Sending::Nothing, 0, Some(Ended::Space)),
        };
        self.sending = sending;
        self.ends += lasts;
        ended
    }
}

/// A frame that the receiver has taken from its line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Received {
    pub byte: u8,
    pub parity_is_wrong: bool,
    /// The line was low at the first stop bit.
    pub has_no_stop: bool,
    /// The line was low at every bit.
    pub is_break: bool,
}

/// What a sample of the line says.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Sampled {
    Bit,
    /// The line is high in the middle of the start bit.
    Glitch,
    Frame(Received),
}

/// The receiver, which takes a sample of its line in the middle of each bit.
#[derive(Clone, Debug)]
pub(super) struct Receiver {
    /// The level of the line.
    level: bool,
    /// The samples so far and their number, while a frame comes in.
    samples: Option<(u32, u32)>,
    /// When the next sample comes.
    due: u64,
}

impl Receiver {
    /// A receiver whose line was high, so that one that is low is a start bit.
    pub const fn new() -> Receiver {
        Receiver { level: true, samples: None, due: 0 }
    }

    pub fn is_busy(&self) -> bool {
        self.samples.is_some()
    }

    /// When the next sample comes, if one does.
    pub fn due(&self) -> Option<u64> {
        self.samples.map(|_| self.due)
    }

    /// The line is at `level` from the time `at` on. Returns whether that
    /// starts a frame.
    pub fn level_set(&mut self, level: bool, at: u64, format: Format) -> bool {
        let falls = self.level && !level;
        self.level = level;
        let starts = falls && self.samples.is_none();
        if starts {
            (self.samples, self.due) = (Some((0, 0)), at + format.bit / 2);
        }
        starts
    }

    /// Take the sample that is due.
    pub fn sample(&mut self, format: Format) -> Sampled {
        let (samples, count) = self.samples.expect("a sample is only due in a frame");
        if count == 0 && self.level {
            self.samples = None;
            return Sampled::Glitch;
        }
        let samples = samples | u32::from(self.level) << count;
        let before_stop = 1 + format.data_bits + u32::from(format.parity_is_odd.is_some());
        if count < before_stop {
            (self.samples, self.due) = (Some((samples, count + 1)), self.due + format.bit);
            return Sampled::Bit;
        }
        self.samples = None;
        let byte = format.data((samples >> 1) as u8);
        let parity = samples >> (1 + format.data_bits) & 1 != 0;
        Sampled::Frame(Received {
            byte,
            parity_is_wrong: format.parity(byte).is_some_and(|expected| expected != parity),
            has_no_stop: !self.level,
            is_break: samples == 0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FORMAT: Format = Format { bit: 160, data_bits: 8, parity_is_odd: None, stop_halves: 2 };

    /// The levels that `byte` gives the line, and how long each bit lasts.
    fn sent(format: Format, byte: u8) -> Vec<(bool, u64)> {
        let mut transmitter = Transmitter::default();
        transmitter.start(Next::Byte(byte), 0, format);
        transmitter.step(format, 0);
        let (mut line, mut at) = (Vec::new(), 0);
        loop {
            let (level, due) = (transmitter.level(), transmitter.due().unwrap());
            line.push((level, due - at));
            at = due;
            if transmitter.step(format, 0) == Some(Ended::Frame) {
                return line;
            }
        }
    }

    /// What a receiver makes of the levels `line`, each for a bit.
    fn received(format: Format, line: &[bool]) -> Sampled {
        let mut receiver = Receiver::new();
        for (bit, &level) in (0..).zip(line) {
            receiver.level_set(level, bit * format.bit, format);
            if let Some(due) = receiver.due() {
                assert_eq!(due, bit * format.bit + format.bit / 2);
                match receiver.sample(format) {
                    Sampled::Bit => {}
                    sampled => return sampled,
                }
            }
        }
        panic!("the line has no whole frame");
    }

    fn levels(line: &[(bool, u64)]) -> String {
        line.iter().map(|(level, _)| if *level { '1' } else { '0' }).collect()
    }

    /// Section 26.4.4: a low start bit, 5 to 8 bits of data, a parity bit and
    /// high stop bits.
    #[test]
    fn a_frame_has_its_start_data_parity_and_stop_bits() {
        assert_eq!(levels(&sent(FORMAT, 0x53)), "0110010101");
        let five = Format { data_bits: 5, ..FORMAT };
        assert_eq!(levels(&sent(five, 0xF3)), "0110011");
        // 0x53 has four ones.
        let even = Format { parity_is_odd: Some(false), ..FORMAT };
        assert_eq!(levels(&sent(even, 0x53)), "01100101001");
        let odd = Format { parity_is_odd: Some(true), ..FORMAT };
        assert_eq!(levels(&sent(odd, 0x53)), "01100101011");
    }

    /// Section 26.4.4: "STOP bits which can be 1, 1.5, or 2 bits long".
    #[test]
    fn the_stop_bits_last_1_or_1_5_or_2_bits() {
        for (stop_halves, length) in [(2, 160), (3, 240), (4, 320)] {
            let line = sent(Format { stop_halves, ..FORMAT }, 0);
            assert_eq!(line.last(), Some(&(true, length)));
        }
    }

    #[test]
    fn every_format_is_received_as_it_is_sent() {
        for data_bits in 5..=8 {
            for parity_is_odd in [None, Some(false), Some(true)] {
                let format = Format { data_bits, parity_is_odd, ..FORMAT };
                for byte in 0..=255 {
                    let line: Vec<_> = sent(format, byte).iter().map(|(level, _)| *level).collect();
                    let frame = Received {
                        byte: format.data(byte),
                        parity_is_wrong: false,
                        has_no_stop: false,
                        is_break: false,
                    };
                    assert_eq!(received(format, &line), Sampled::Frame(frame));
                }
            }
        }
    }

    #[test]
    fn a_receiver_tells_a_wrong_parity_a_missing_stop_bit_and_a_break() {
        let line = |text: &str| text.chars().map(|level| level == '1').collect::<Vec<_>>();
        let frame = |format, text| match received(format, &line(text)) {
            Sampled::Frame(Received { byte, parity_is_wrong, has_no_stop, is_break }) => {
                (byte, parity_is_wrong, has_no_stop, is_break)
            }
            sampled => panic!("{sampled:?}"),
        };
        let even = Format { parity_is_odd: Some(false), ..FORMAT };
        assert_eq!(frame(even, "01100101011"), (0x53, true, false, false));
        assert_eq!(frame(FORMAT, "0110010100"), (0x53, false, true, false));
        assert_eq!(frame(FORMAT, "0000000000"), (0, false, true, true));
        assert_eq!(frame(FORMAT, "0000000001"), (0, false, false, false));
    }

    #[test]
    fn a_line_that_is_high_in_the_middle_of_the_start_bit_is_a_glitch() {
        let mut receiver = Receiver::new();
        assert!(receiver.level_set(false, 0, FORMAT));
        receiver.level_set(true, 79, FORMAT);
        assert_eq!((receiver.due(), receiver.sample(FORMAT)), (Some(80), Sampled::Glitch));
        assert!(!receiver.is_busy());
    }
}
