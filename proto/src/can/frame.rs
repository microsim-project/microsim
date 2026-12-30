//! Data and remote frames, from their fields to the bits they are sent as.
//!
//! CAN FD is Bosch's CAN with Flexible Data-Rate, version 1.0 of April 17th,
//! 2012. The bits that it names EDL and r0 are FDF and res here, as in ISO
//! 11898-1 and the manuals of chips.

/// The identifier of a frame, which is its priority too: the lowest wins.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Id {
    /// 11 bits, the Standard Format of CAN 2.0A.
    Standard(u16),
    /// 29 bits, the Extended Format of CAN 2.0B.
    Extended(u32),
}

/// A data frame or a remote frame (part B, sections 3.2.1 and 3.2.2), or a data
/// frame of CAN FD (CAN FD section 3.2.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Frame {
    id: Id,
    remote: bool,
    /// The bits BRS and ESI, in a frame of CAN FD.
    flexible: Option<Flags>,
    dlc: u8,
    data: [u8; MOST_BYTES],
}

/// The bits that a frame of CAN FD has more.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
struct Flags {
    /// BRS.
    switches_rate: bool,
    /// ESI.
    is_sender_passive: bool,
}

/// The most bytes of a frame, which CAN FD allows.
const MOST_BYTES: usize = 64;

/// The bytes for the data length codes from 9 on in CAN FD (CAN FD section
/// 3.2.1).
const LONG: [usize; 7] = [12, 16, 20, 24, 32, 48, MOST_BYTES];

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

/// The places of FDF in both formats, which a classic frame has reserved, and
/// those of the bits after it.
const STANDARD_FDF: usize = 14;
const EXTENDED_FDF: usize = 33;
const RES: usize = 1;
const BRS: usize = 2;
const ESI: usize = 3;

/// The bits from FDF to the end of the data length code in a frame of CAN FD.
const FLEXIBLE_CONTROL: usize = 8;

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
        Frame { remote: false, ..Frame::remote(id, dlc) }.filled(data)
    }

    /// A frame of CAN FD, at one bit rate.
    ///
    /// # Panics
    ///
    /// If `id` is too large for its format, or no data length code stands for
    /// as many bytes as `data` has: 0 to 8, 12, 16, 20, 24, 32, 48 or 64.
    pub fn flexible(id: Id, data: &[u8]) -> Frame {
        let dlc = (0..16).find(|&dlc| length_of(dlc, true) == data.len());
        let dlc = dlc.expect("a CAN FD frame has a length that it has a code for");
        Frame::flexible_with_code(id, dlc, data)
    }

    /// A frame of CAN FD, at one bit rate, whose data length code is `dlc`. The
    /// bytes that `data` lacks are 0, and those beyond the code are left out.
    ///
    /// # Panics
    ///
    /// If `id` is too large for its format, or `dlc` is above 15.
    pub fn flexible_with_code(id: Id, dlc: u8, data: &[u8]) -> Frame {
        let flexible = Some(Flags::default());
        Frame { remote: false, flexible, ..Frame::remote(id, dlc) }.filled(data)
    }

    /// The same frame of CAN FD, but with its data phase at the higher bit
    /// rate: BRS is recessive.
    ///
    /// # Panics
    ///
    /// If it is not of CAN FD.
    #[must_use]
    pub fn with_rate_switch(mut self) -> Frame {
        self.flags_mut().switches_rate = true;
        self
    }

    /// The same frame of CAN FD, but from a node that is error passive: ESI is
    /// recessive. A node that is so sends each of its frames like that.
    ///
    /// # Panics
    ///
    /// If it is not of CAN FD.
    #[must_use]
    pub fn with_passive_sender(mut self) -> Frame {
        self.flags_mut().is_sender_passive = true;
        self
    }

    fn flags_mut(&mut self) -> &mut Flags {
        self.flexible.as_mut().expect("a frame of CAN FD")
    }

    fn filled(mut self, data: &[u8]) -> Frame {
        let len = self.len();
        for (byte, &value) in self.data[..len].iter_mut().zip(data) {
            *byte = value;
        }
        self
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
        Frame { id, remote: true, flexible: None, dlc, data: [0; MOST_BYTES] }
    }

    pub fn id(&self) -> Id {
        self.id
    }

    pub fn is_remote(&self) -> bool {
        self.remote
    }

    /// Whether it is a frame of CAN FD.
    pub fn is_flexible(&self) -> bool {
        self.flexible.is_some()
    }

    /// Whether its data phase is at the higher bit rate: BRS of a frame of CAN
    /// FD.
    pub fn switches_rate(&self) -> bool {
        self.flexible.is_some_and(|flags| flags.switches_rate)
    }

    /// Whether its sender says that it is error passive: ESI of a frame of CAN
    /// FD.
    pub fn is_sender_passive(&self) -> bool {
        self.flexible.is_some_and(|flags| flags.is_sender_passive)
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
        if self.remote { 0 } else { length_of(self.dlc, self.is_flexible()) }
    }

    /// The bits that bit stuffing applies to, without stuff bits: those from
    /// SOF to the end of the CRC sequence, or, in a frame of CAN FD, to the end
    /// of the data. A recessive bit is a 1.
    pub(super) fn bits(&self) -> Vec<bool> {
        let mut bits = vec![false];
        let mut push = |value: u32, count: u32| {
            bits.extend((0..count).rev().map(|bit| value >> bit & 1 != 0));
        };
        match self.id {
            Id::Standard(id) => {
                push(id.into(), 11);
                push(self.remote.into(), 1);
                // IDE.
                push(0, 1);
            }
            Id::Extended(id) => {
                push(id >> 18, 11);
                // SRR and IDE.
                push(0b11, 2);
                push(id, 18);
                push(self.remote.into(), 1);
            }
        }
        match (self.flexible, self.id) {
            (Some(flags), _) => {
                // FDF and res.
                push(0b10, 2);
                push(flags.switches_rate.into(), 1);
                push(flags.is_sender_passive.into(), 1);
            }
            // r0.
            (None, Id::Standard(_)) => push(0, 1),
            // r1 and r0.
            (None, Id::Extended(_)) => push(0, 2),
        }
        push(self.dlc.into(), 4);
        self.bytes().iter().for_each(|&byte| push(byte.into(), 8));
        if self.is_flexible() {
            return bits;
        }
        let crc = crc(&bits);
        bits.extend((0..CRC_BITS).rev().map(|bit| crc >> bit & 1 != 0));
        bits
    }
}

/// What is known of a frame that ended in an error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Fragment {
    id: Option<Id>,
    control: Option<(bool, u8)>,
    flexible: Option<Flags>,
    data: Vec<u8>,
}

impl Fragment {
    pub fn id(&self) -> Option<Id> {
        self.id
    }

    /// Whether it is a remote frame, and its data length code.
    pub fn control(&self) -> Option<(bool, u8)> {
        self.control
    }

    /// Whether it is a frame of CAN FD whose control field arrived whole.
    pub fn is_flexible(&self) -> bool {
        self.flexible.is_some()
    }

    /// As [`Frame::switches_rate`].
    pub fn switches_rate(&self) -> bool {
        self.flexible.is_some_and(|flags| flags.switches_rate)
    }

    /// As [`Frame::is_sender_passive`].
    pub fn is_sender_passive(&self) -> bool {
        self.flexible.is_some_and(|flags| flags.is_sender_passive)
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
            flexible: frame.flexible,
            data: frame.bytes().to_vec(),
        }
    }
}

/// The bits of a frame from SOF on, as far as they are there, without stuff
/// bits.
#[derive(Clone, Copy)]
pub(super) struct Bits<'a> {
    pub bits: &'a [bool],
    /// Whether FDF tells a frame of CAN FD. It is a reserved bit that does not
    /// matter otherwise.
    pub has_flexible: bool,
}

impl Bits<'_> {
    /// How many bits the part of the frame with bit stuffing has: that from SOF
    /// to the end of the CRC sequence, or, in a frame of CAN FD, to the end of
    /// the data. While the bits do not say, how many have to be there to know
    /// more.
    pub fn stuffed_length(self) -> usize {
        let end = self.data_end();
        let is_known = self.header().is_some_and(|header| self.bits.len() >= header);
        if is_known && !self.is_flexible() { end + CRC_BITS } else { end }
    }

    /// The end of the data, or how many bits there have to be to know more.
    fn data_end(self) -> usize {
        let Some(header) = self.header() else {
            // The next bit that says more.
            let is_extended = self.bits.get(IDE) == Some(&true);
            let last = if self.bits.len() <= IDE { IDE } else { fdf(is_extended) };
            return last + 1;
        };
        match self.control() {
            Some((false, dlc)) => header + 8 * length_of(dlc, self.is_flexible()),
            _ => header,
        }
    }

    /// Whether the next bit is in the arbitration field.
    pub fn arbitrates(self) -> bool {
        let place = self.bits.len();
        // The IDE bit is in the control field of a standard frame, but it is
        // there that an extended frame loses against one.
        1 <= place && (place <= IDE || self.bits[IDE] && place <= EXTENDED_RTR)
    }

    /// Whether it is known to be a frame of CAN FD.
    pub fn is_flexible(self) -> bool {
        self.fdf().is_some_and(|fdf| self.bits[fdf])
    }

    /// The place of FDF, once the bit is there and means something.
    fn fdf(self) -> Option<usize> {
        let fdf = fdf(*self.bits.get(IDE)?);
        (self.has_flexible && self.bits.len() > fdf).then_some(fdf)
    }

    /// The last bit, if it is the one at `offset` from FDF in a frame of CAN
    /// FD.
    fn last_at(self, offset: usize) -> Option<bool> {
        let fdf = self.fdf().filter(|_| self.is_flexible())?;
        (self.bits.len() == fdf + offset + 1).then(|| self.bits[fdf + offset])
    }

    /// Whether the last bit is an FDF that says CAN FD, so that res follows.
    pub fn ends_with_fdf(self) -> bool {
        self.last_at(0).is_some()
    }

    /// The bit res, if it is the last.
    pub fn last_res(self) -> Option<bool> {
        self.last_at(RES)
    }

    /// The bit BRS, if it is the last.
    pub fn last_brs(self) -> Option<bool> {
        self.last_at(BRS)
    }

    /// Where the data length code ends, once that is known.
    fn header(self) -> Option<usize> {
        let classic = if *self.bits.get(IDE)? { EXTENDED_HEADER } else { STANDARD_HEADER };
        if !self.has_flexible {
            return Some(classic);
        }
        let fdf = self.fdf()?;
        Some(if self.bits[fdf] { fdf + FLEXIBLE_CONTROL } else { classic })
    }

    /// The identifier, if all of it is there and the bit that says so.
    fn id(self) -> Option<Id> {
        let base = value(self.bits.get(1..12)?);
        match self.bits.get(IDE)? {
            false => Some(Id::Standard(base as u16)),
            true => Some(Id::Extended(base << 18 | value(self.bits.get(14..32)?))),
        }
    }

    /// Whether it is a remote frame, and its data length code. A frame of CAN
    /// FD is none, whatever is in the place of RTR.
    fn control(self) -> Option<(bool, u8)> {
        let code = self.bits.get(..self.header()?)?.last_chunk::<4>()?;
        let rtr = if self.bits[IDE] { EXTENDED_RTR } else { STANDARD_RTR };
        Some((self.bits[rtr] && !self.is_flexible(), value(code) as u8))
    }

    /// The fields that arrived whole.
    pub fn fragment(self) -> Fragment {
        let control = self.control();
        let data = control.and(self.header()).map(|start| {
            let end = self.data_end().min(self.bits.len());
            self.bits[start..end].as_chunks::<8>().0.iter().map(|byte| value(byte) as u8).collect()
        });
        let flexible = control.and(self.fdf()).filter(|_| self.is_flexible()).map(|fdf| Flags {
            switches_rate: self.bits[fdf + BRS],
            is_sender_passive: self.bits[fdf + ESI],
        });
        Fragment { id: self.id(), control, flexible, data: data.unwrap_or_default() }
    }

    /// The frame that is there whole, or `None` if a classic one has another
    /// CRC sequence. That of CAN FD does not have it among these bits.
    pub fn frame(self) -> Option<Frame> {
        if !self.is_flexible() {
            let (covered, sequence) = self.bits.split_at(self.bits.len() - CRC_BITS);
            if value(sequence) != crc(covered).into() {
                return None;
            }
        }
        let Fragment { id, control, flexible, data } = self.fragment();
        let (remote, dlc) = control?;
        Some(Frame { remote, flexible, ..Frame::remote(id?, dlc) }.filled(&data))
    }
}

/// The place of FDF.
fn fdf(is_extended: bool) -> usize {
    if is_extended { EXTENDED_FDF } else { STANDARD_FDF }
}

/// The bytes that a data length code stands for in a data frame, classic or of
/// CAN FD.
fn length_of(dlc: u8, is_flexible: bool) -> usize {
    match usize::from(dlc).checked_sub(9) {
        Some(long) if is_flexible => LONG[long],
        Some(_) => 8,
        None => dlc.into(),
    }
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

    fn classic(bits: &[bool]) -> Bits<'_> {
        Bits { bits, has_flexible: false }
    }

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
        assert_eq!(classic(&bits).stuffed_length(), bits.len());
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
        assert_eq!(classic(&bits).stuffed_length(), bits.len());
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
                    assert_eq!(classic(&bits).frame(), Some(frame));
                    let end = bits.len() - 1;
                    bits[end] ^= true;
                    assert_eq!(classic(&bits).frame(), None);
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
            let fragment = classic(&bits[..count]).fragment();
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
        assert_eq!(classic(&bits).fragment(), Fragment::from(frame));

        let bits = Frame::remote(Id::Extended(0x1234_5678), 3).bits();
        assert_eq!(classic(&bits[..31]).fragment().id(), None);
        assert_eq!(classic(&bits[..32]).fragment().id(), Some(Id::Extended(0x1234_5678)));
        let whole = classic(&bits).fragment();
        assert_eq!((whole.control(), whole.bytes()), (Some((true, 3)), &[][..]));
    }

    #[test]
    #[should_panic(expected = "an identifier has 11 or 29 bits")]
    fn an_identifier_beyond_its_format_is_refused() {
        let _ = Frame::data(Id::Standard(0x800), &[]);
    }
}
