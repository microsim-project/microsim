//! Data and remote frames, from their fields to the bits they are sent as.

/// The identifier of a frame, which is its priority too: the lowest wins.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Id {
    /// 11 bits, the Standard Format of CAN 2.0A.
    Standard(u16),
    /// 29 bits, the Extended Format of CAN 2.0B.
    Extended(u32),
}

/// A data frame or a remote frame (part B, sections 3.2.1 and 3.2.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Frame {
    id: Id,
    remote: bool,
    dlc: u8,
    data: [u8; 8],
}

/// The generator polynomial of the CRC without its highest power (part B,
/// section 3.2.1).
const POLYNOMIAL: u16 = 0x4599;

const CRC_BITS: usize = 15;

/// The bits from SOF to the end of the data length code, in both formats.
const STANDARD_HEADER: usize = 19;
const EXTENDED_HEADER: usize = 39;

/// The places of the IDE bit, and of the RTR bit in both formats. SOF is at 0.
const IDE: usize = 13;
const STANDARD_RTR: usize = 12;
const EXTENDED_RTR: usize = 32;

impl Frame {
    /// A data frame.
    ///
    /// # Panics
    ///
    /// If `id` is too large for its format, or there are more than eight bytes.
    pub fn data(id: Id, data: &[u8]) -> Frame {
        assert!(data.len() <= 8, "a CAN frame has at most eight bytes");
        Frame::with_code(id, data.len() as u8, data)
    }

    /// A data frame whose data length code is `dlc`, from 0 to 15. Those above
    /// 8 stand for eight bytes too: the specification has controllers not send
    /// them, but not what a receiver makes of one. The bytes that `data` lacks
    /// are 0, and those beyond the code are left out.
    ///
    /// # Panics
    ///
    /// If `id` is too large for its format, or `dlc` is above 15.
    pub fn with_code(id: Id, dlc: u8, data: &[u8]) -> Frame {
        let mut frame = Frame { data: [0; 8], ..Frame::remote(id, dlc) };
        frame.remote = false;
        let len = frame.len();
        for (byte, &value) in frame.data[..len].iter_mut().zip(data) {
            *byte = value;
        }
        frame
    }

    /// A remote frame, which asks for the data frame with the same identifier
    /// and data length code.
    ///
    /// # Panics
    ///
    /// If `id` is too large for its format, or `dlc` is above 15.
    pub fn remote(id: Id, dlc: u8) -> Frame {
        let fits = match id {
            Id::Standard(id) => id < 1 << 11,
            Id::Extended(id) => id < 1 << 29,
        };
        assert!(fits, "an identifier has 11 or 29 bits");
        assert!(dlc < 16, "a data length code has four bits");
        Frame { id, remote: true, dlc, data: [0; 8] }
    }

    pub fn id(&self) -> Id {
        self.id
    }

    pub fn is_remote(&self) -> bool {
        self.remote
    }

    /// The data length code as it is sent, which in a remote frame says nothing
    /// of the frame's own length.
    pub fn code(&self) -> u8 {
        self.dlc
    }

    /// The bytes of a data frame. A remote frame has none.
    pub fn bytes(&self) -> &[u8] {
        &self.data[..self.len()]
    }

    fn len(&self) -> usize {
        if self.remote { 0 } else { usize::from(self.dlc.min(8)) }
    }

    /// The bits from SOF to the end of the CRC sequence, without stuff bits. A
    /// recessive bit is a 1.
    pub(super) fn bits(&self) -> Vec<bool> {
        let mut bits = vec![false];
        let mut push = |value: u32, count: u32| {
            bits.extend((0..count).rev().map(|bit| value >> bit & 1 != 0));
        };
        match self.id {
            Id::Standard(id) => {
                push(id.into(), 11);
                push(self.remote.into(), 1);
                // IDE and r0.
                push(0, 2);
            }
            Id::Extended(id) => {
                push(id >> 18, 11);
                // SRR and IDE.
                push(0b11, 2);
                push(id, 18);
                push(self.remote.into(), 1);
                // r1 and r0.
                push(0, 2);
            }
        }
        push(self.dlc.into(), 4);
        self.bytes().iter().for_each(|&byte| push(byte.into(), 8));
        let crc = crc(&bits);
        bits.extend((0..CRC_BITS).rev().map(|bit| crc >> bit & 1 != 0));
        bits
    }

    /// The frame whose bits, from SOF to the end of the CRC sequence, are
    /// `bits`, or `None` if the CRC sequence is another.
    pub(super) fn from_bits(bits: &[bool]) -> Option<Frame> {
        let (covered, sequence) = bits.split_at(bits.len() - CRC_BITS);
        if value(sequence) != crc(covered).into() {
            return None;
        }
        let id = id(bits)?;
        let header = header(bits);
        let dlc = value(&bits[header - 4..header]) as u8;
        if is_remote(bits) {
            return Some(Frame::remote(id, dlc));
        }
        let data: Vec<u8> = covered[header..].chunks(8).map(|byte| value(byte) as u8).collect();
        Some(Frame::with_code(id, dlc, &data))
    }
}

/// What is known of a frame that ended in an error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Fragment {
    id: Option<Id>,
    control: Option<(bool, u8)>,
    data: Vec<u8>,
}

impl Fragment {
    /// The fields that arrived whole in `bits`, which are those from SOF on.
    pub(super) fn of(bits: &[bool]) -> Fragment {
        let control = (bits.len() > IDE).then(|| header(bits)).filter(|&end| bits.len() >= end);
        let data = control.map(|start| {
            let end = (length(bits) - CRC_BITS).min(bits.len());
            bits[start..end].as_chunks::<8>().0.iter().map(|byte| value(byte) as u8).collect()
        });
        Fragment {
            id: id(bits),
            control: control.map(|end| (is_remote(bits), value(&bits[end - 4..end]) as u8)),
            data: data.unwrap_or_default(),
        }
    }

    pub fn id(&self) -> Option<Id> {
        self.id
    }

    /// Whether it is a remote frame, and its data length code.
    pub fn control(&self) -> Option<(bool, u8)> {
        self.control
    }

    /// The bytes that arrived, of as many as the data length code says.
    pub fn bytes(&self) -> &[u8] {
        &self.data
    }
}

impl From<Frame> for Fragment {
    fn from(frame: Frame) -> Fragment {
        Fragment {
            id: Some(frame.id),
            control: Some((frame.remote, frame.dlc)),
            data: frame.bytes().to_vec(),
        }
    }
}

/// How many bits a frame that starts with `bits` has from SOF to the end of the
/// CRC sequence, or, while they do not say, how many have to be there to know
/// more.
pub(super) fn length(bits: &[bool]) -> usize {
    if bits.len() <= IDE {
        return IDE + 1;
    }
    let header = header(bits);
    if bits.len() < header {
        return header;
    }
    let bytes = if is_remote(bits) { 0 } else { value(&bits[header - 4..header]).min(8) as usize };
    header + 8 * bytes + CRC_BITS
}

/// Whether the bit after `bits` is in the arbitration field.
pub(super) fn arbitrates(bits: &[bool]) -> bool {
    let place = bits.len();
    // The IDE bit is in the control field of a standard frame, but it is there
    // that an extended frame loses against one.
    1 <= place && (place <= IDE || bits[IDE] && place <= EXTENDED_RTR)
}

/// The identifier of the frame that starts with `bits`, if they have all of it
/// and the bit that says so.
fn id(bits: &[bool]) -> Option<Id> {
    let base = value(bits.get(1..12)?);
    match bits.get(IDE)? {
        false => Some(Id::Standard(base as u16)),
        true => Some(Id::Extended(base << 18 | value(bits.get(14..32)?))),
    }
}

fn header(bits: &[bool]) -> usize {
    if bits[IDE] { EXTENDED_HEADER } else { STANDARD_HEADER }
}

fn is_remote(bits: &[bool]) -> bool {
    bits[if bits[IDE] { EXTENDED_RTR } else { STANDARD_RTR }]
}

/// The number whose bits are `bits`, the most significant first.
fn value(bits: &[bool]) -> u32 {
    bits.iter().fold(0, |value, &bit| value << 1 | u32::from(bit))
}

/// The CRC sequence for `bits`, as section 3.2.1 of part B computes it.
fn crc(bits: &[bool]) -> u16 {
    bits.iter().fold(0, |crc, &bit| {
        let next = bit != (crc >> 14 & 1 != 0);
        let shifted = crc << 1 & 0x7FFF;
        if next { shifted ^ POLYNOMIAL } else { shifted }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn text(bits: &[bool]) -> String {
        bits.iter().map(|&bit| if bit { '1' } else { '0' }).collect()
    }

    /// CAN Specification 2.0 part B section 3.2.1: SOF, the identifier from
    /// ID-28 on, RTR, IDE and r0 dominant, the data length code, and the data
    /// with its most significant bit first.
    #[test]
    fn a_standard_data_frame_has_the_fields_of_the_specification() {
        let bits = Frame::data(Id::Standard(0x523), &[0x81]).bits();
        assert_eq!(text(&bits[..27]), "0 10100100011 0 0 0 0001 10000001".replace(' ', ""));
        assert_eq!(bits.len(), 27 + 15);
        assert_eq!(length(&bits), bits.len());
    }

    /// The same: the base identifier, SRR and IDE recessive, the extended
    /// identifier, RTR, r1 and r0.
    #[test]
    fn an_extended_remote_frame_has_the_fields_of_the_specification() {
        let id = 0b101_0010_0011 << 18 | 0b10_0000_0000_0000_0001;
        let bits = Frame::remote(Id::Extended(id), 3).bits();
        let fields = "0 10100100011 1 1 100000000000000001 1 0 0 0011";
        assert_eq!(text(&bits[..39]), fields.replace(' ', ""));
        // A remote frame has no data, whatever its code (section 3.2.2).
        assert_eq!(bits.len(), 39 + 15);
        assert_eq!(length(&bits), bits.len());
    }

    /// Section 3.2.1: the sequence is the remainder of the bits, with 15 zeroes
    /// after them, divided by X15 + X14 + X10 + X8 + X7 + X4 + X3 + 1.
    #[test]
    fn the_crc_sequence_is_the_remainder_of_the_division() {
        let bits = Frame::data(Id::Standard(0x7A5), &[0xFF, 0x00, 0x3C]).bits();
        let covered = &bits[..bits.len() - 15];
        let mut dividend = covered.to_vec();
        dividend.extend([false; 15]);
        let powers = [15, 14, 10, 8, 7, 4, 3, 0];
        for at in 0..covered.len() {
            if dividend[at] {
                powers.iter().for_each(|power| dividend[at + 15 - power] ^= true);
            }
        }
        assert_eq!(bits[covered.len()..], dividend[covered.len()..]);
    }

    #[test]
    fn every_frame_is_read_back_from_its_bits() {
        let ids = [
            Id::Standard(0),
            Id::Standard(0x7FF),
            Id::Extended(0),
            Id::Extended(0x1FFF_FFFF),
            Id::Extended(0x1234_5678),
        ];
        let data = [0x01, 0x80, 0xFF, 0x00, 0x55, 0xAA, 0x7E, 0x3C];
        for id in ids {
            for dlc in 0..16 {
                for frame in [Frame::with_code(id, dlc, &data), Frame::remote(id, dlc)] {
                    let mut bits = frame.bits();
                    assert_eq!(Frame::from_bits(&bits), Some(frame));
                    let end = bits.len() - 1;
                    bits[end] ^= true;
                    assert_eq!(Frame::from_bits(&bits), None);
                }
            }
        }
        assert_eq!(Frame::with_code(Id::Standard(1), 12, &data).bytes(), data);
    }

    #[test]
    fn a_fragment_has_the_fields_that_arrived_whole() {
        let frame = Frame::data(Id::Standard(0x523), &[0x81, 0x42]);
        let bits = frame.bits();
        let known = |count: usize| {
            let fragment = Fragment::of(&bits[..count]);
            (fragment.id(), fragment.control(), fragment.bytes().to_vec())
        };
        let (id, control) = (Some(frame.id()), Some((false, 2)));
        assert_eq!(known(1), (None, None, vec![]));
        assert_eq!(known(13), (None, None, vec![]));
        assert_eq!(known(14), (id, None, vec![]));
        assert_eq!(known(18), (id, None, vec![]));
        assert_eq!(known(19), (id, control, vec![]));
        assert_eq!(known(34), (id, control, vec![0x81]));
        assert_eq!(known(35), (id, control, vec![0x81, 0x42]));
        assert_eq!(Fragment::of(&bits), Fragment::from(frame));

        let bits = Frame::remote(Id::Extended(0x1234_5678), 3).bits();
        assert_eq!(Fragment::of(&bits[..31]).id(), None);
        assert_eq!(Fragment::of(&bits[..32]).id(), Some(Id::Extended(0x1234_5678)));
        let whole = Fragment::of(&bits);
        assert_eq!((whole.control(), whole.bytes()), (Some((true, 3)), &[][..]));
    }

    #[test]
    #[should_panic(expected = "an identifier has 11 or 29 bits")]
    fn an_identifier_beyond_its_format_is_refused() {
        let _ = Frame::data(Id::Standard(0x800), &[]);
    }
}
