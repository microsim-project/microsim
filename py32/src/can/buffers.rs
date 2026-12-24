//! The messages that wait to be sent and to be read, and the filters: RM
//! sections 33.3.4 to 33.3.10.

use microsim_core::PeripheralFault;
use microsim_proto::can::{Frame, Id};

use super::{
    RESERVED, TPA, TPE, TSA, TSALL, TSFF, TSNEXT, TSONE, TSSTAT, llc, undefined, unmodelled,
};

// The FORMAT of a message (section 33.3.7). The DLC is at bit 0.
pub const LBF: u32 = 1 << 28;
pub const RMF: u32 = 1 << 20;
pub const FDF: u32 = 1 << 17;
pub const IDE: u32 = 1 << 16;
const DLC: u32 = 0x7FF;
/// The bits of a message that the manual describes, but for KOER, which has a
/// meaning with RBALL alone.
const ID_BITS: u32 = 0x1FFF_FFFF;

/// The slots of the STB.
const SLOTS: usize = 3;

/// What RBUF has beyond the data of a message.
const GARBAGE: u8 = 0xA5;

/// The ID and FORMAT of a frame, as section 33.3.7 lays them out.
pub fn header(frame: &Frame) -> (u32, u32) {
    let (id, ide) = match frame.id() {
        Id::Standard(id) => (u32::from(id) << 18, 0),
        Id::Extended(id) => (id, IDE),
    };
    let rmf = if frame.is_remote() { RMF } else { 0 };
    (id, ide | rmf | u32::from(frame.code()))
}

/// A message in the receive buffer.
#[derive(Clone, Copy, Debug)]
pub struct Received {
    pub frame: Frame,
    /// The controller sent it itself, in a loopback mode.
    pub own: bool,
}

impl Received {
    /// The word at `offset` in CAN_RBUF.
    pub fn read(&self, offset: u32) -> Result<u32, PeripheralFault> {
        let (id, format) = header(&self.frame);
        Ok(match offset {
            llc::ID => id,
            llc::FORMAT => format | if self.own { LBF } else { 0 },
            llc::DATA.. => {
                let bytes = self.frame.bytes();
                let first = (offset - llc::DATA) as usize;
                let byte = |n: usize| bytes.get(first + n).copied().unwrap_or(GARBAGE);
                u32::from_le_bytes([0, 1, 2, 3].map(byte))
            }
            llc::TYPE => return undefined("the HANDLE of a received CAN message"),
            llc::CYCLE_TIME => return unmodelled("the time stamp of a received CAN message"),
            _ => return Err(RESERVED),
        })
    }
}

/// The words of a message or a filter that firmware has written.
#[derive(Clone, Copy, Debug, Default)]
pub struct Words {
    id: Option<u32>,
    format: Option<u32>,
    kind: Option<u32>,
    acceptance: Option<u32>,
}

impl Words {
    fn word(&mut self, offset: u32) -> Result<&mut Option<u32>, PeripheralFault> {
        Ok(match offset {
            llc::ID => &mut self.id,
            llc::FORMAT => &mut self.format,
            llc::TYPE => &mut self.kind,
            llc::ACCEPTANCE => &mut self.acceptance,
            _ => return Err(RESERVED),
        })
    }

    pub fn read(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        self.word(offset)?.map_or_else(|| undefined("a read of a CAN buffer not written"), Ok)
    }

    pub fn write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        *self.word(offset)? = Some(value);
        Ok(())
    }
}

/// A filter: CAN_ACFC and CAN_ACFM. Neither has a value after a reset.
#[derive(Clone, Copy, Debug, Default)]
pub struct Filter {
    pub code: Words,
    pub mask: Words,
}

impl Filter {
    /// Whether it lets `frame` through. A bit of the mask that is 1 has it
    /// ignore the bit of the code (section 33.3.6).
    ///
    /// It is a fault if that depends on a word that firmware has not written,
    /// or on a bit that means nothing in the frame.
    pub fn passes(&self, frame: &Frame) -> Result<bool, PeripheralFault> {
        let (id, format) = header(frame);
        let id_bits = if format & IDE != 0 { ID_BITS } else { 0x7FF << 18 };
        let words = [
            (self.code.id, self.mask.id, id, id_bits),
            (self.code.format, self.mask.format, format, 0xF | IDE | FDF | RMF),
            (self.code.kind, self.mask.kind, 0, 0),
        ];
        let mut depends = false;
        for (code, mask, value, known) in words {
            let (Some(mask), code) = (mask, code) else {
                depends = true;
                continue;
            };
            match code {
                Some(code) if (code ^ value) & !mask & known != 0 => return Ok(false),
                Some(_) => depends |= !mask & !known != 0,
                None => depends |= mask != u32::MAX,
            }
        }
        if depends {
            return undefined("a CAN filter that compares what was not written, or reserved bits");
        }
        Ok(true)
    }
}

/// A message in CAN_TBUF, as far as firmware has written it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Written {
    header: Words,
    data: [Option<u32>; 2],
}

impl Written {
    fn word(&mut self, offset: u32) -> Result<&mut Option<u32>, PeripheralFault> {
        match offset {
            llc::ID | llc::FORMAT | llc::TYPE => self.header.word(offset),
            llc::DATA.. => Ok(&mut self.data[(offset - llc::DATA) as usize / 4]),
            _ => Err(RESERVED),
        }
    }

    pub fn read(&mut self, offset: u32) -> Result<u32, PeripheralFault> {
        self.word(offset)?.map_or_else(|| undefined("a read of a CAN buffer not written"), Ok)
    }

    /// The message to send.
    fn slot(&self) -> Result<Slot, PeripheralFault> {
        const UNWRITTEN: &str = "sending a CAN message that was not written whole";
        let (Some(id), Some(format)) = (self.header.id, self.header.format) else {
            return undefined(UNWRITTEN);
        };
        if id & !ID_BITS != 0 || format & !(DLC | IDE | FDF | RMF) != 0 {
            return Err(RESERVED);
        }
        if format & FDF != 0 {
            return unmodelled("a CAN FD message, by FDF in CAN_TBUF");
        }
        if format & DLC > 0xF {
            return unmodelled("a DLC above 15 in CAN_TBUF");
        }
        // "Standard format: ID(28:18)"
        let id = if format & IDE != 0 { Id::Extended(id) } else { Id::Standard((id >> 18) as u16) };
        let code = (format & 0xF) as u8;
        let frame = if format & RMF != 0 {
            Frame::remote(id, code)
        } else {
            let words = usize::from(code.min(8)).div_ceil(4);
            if self.data[..words].iter().any(Option::is_none) {
                return undefined(UNWRITTEN);
            }
            let [low, high] = self.data.map(|word| u64::from(word.unwrap_or(0)));
            Frame::with_code(id, code, &(high << 32 | low).to_le_bytes())
        };
        let handle = self.header.kind.map(|kind| (kind >> 24) as u8);
        Ok(Slot { frame, handle, errors: 0, losses: 0 })
    }
}

/// A message to send.
#[derive(Clone, Copy, Debug)]
pub struct Slot {
    frame: Frame,
    /// HANDLE, if firmware has written it.
    handle: Option<u8>,
    /// How often it has met an error, and lost arbitration.
    errors: u32,
    losses: u32,
}

impl Slot {
    /// What the priority mode goes by. Of a standard and an extended message
    /// with the same first 11 bits, the standard one would win arbitration.
    fn priority(&self) -> (u32, u32) {
        let (id, format) = header(&self.frame);
        (id, format & IDE)
    }
}

/// How a message fares: TSTAT_L and TSTAT_H, whose codes are those of Puya's
/// HAL.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Status {
    Idle = 0,
    Ongoing = 1,
    LostArbitration = 2,
    Transmitted = 3,
    Aborted = 4,
    Disturbed = 5,
}

/// The status of a message, and its HANDLE.
type Report = (Status, Option<u8>);

const NOTHING: Report = (Status::Idle, Some(0));

/// Which messages of the STB are to be sent.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Request {
    #[default]
    None,
    /// TSONE.
    One,
    /// TSALL.
    All,
}

/// Where the message that is being sent is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    Primary,
    Secondary(usize),
}

/// What sending a message has come to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Outcome {
    /// The PTB's message was sent, or the last that was asked for of the STB.
    pub primary: bool,
    pub secondary: bool,
    /// One that was to be cancelled was.
    pub aborted: bool,
}

/// The transmit buffers.
#[derive(Clone, Debug)]
pub struct Transmit {
    /// What is written to the PTB, and to the next slot of the STB.
    primary: Written,
    next: Written,
    /// The PTB's message once it is to be sent: TPE.
    sends: Option<Slot>,
    /// The STB's, oldest first.
    slots: Vec<Slot>,
    request: Request,
    /// TPA and TSA.
    aborts_primary: bool,
    aborts_secondary: bool,
    /// The one being sent.
    current: Option<Place>,
    /// TSMODE.
    pub by_priority: bool,
    /// The attempts that RETLIM and REALIM allow.
    pub most_errors: Option<u32>,
    pub most_losses: Option<u32>,
    /// CAN_TSR: the message that is being sent, and the last.
    now: Report,
    last: Report,
}

impl Default for Transmit {
    fn default() -> Self {
        Transmit {
            primary: Written::default(),
            next: Written::default(),
            sends: None,
            slots: vec![],
            request: Request::None,
            aborts_primary: false,
            aborts_secondary: false,
            current: None,
            by_priority: false,
            most_errors: None,
            most_losses: None,
            now: NOTHING,
            last: NOTHING,
        }
    }
}

impl Transmit {
    /// CAN_MCR's RESET is set: the STB is empty, and nothing is to be sent.
    pub fn reset(&mut self) {
        self.withdraw();
        self.slots.clear();
        self.next = Written::default();
        self.now = NOTHING;
    }

    /// Take back what is to be sent, without cancelling it.
    pub fn withdraw(&mut self) {
        (self.sends, self.request, self.current) = (None, Request::None, None);
        (self.aborts_primary, self.aborts_secondary) = (false, false);
    }

    /// Whether the STB is empty.
    pub fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }

    pub fn is_requested(&self) -> bool {
        self.sends.is_some() || self.request != Request::None
    }

    /// Its bits in CAN_MCR.
    pub fn bits(&self) -> u32 {
        let flag = |set: bool, bit: u32| if set { bit } else { 0 };
        // Empty, up to half full, more than that, and full.
        (self.slots.len() as u32) << TSSTAT
            // "After all STB SLOTs have been filled, TSNEXT remains at 1 until
            // an STB SLOT is released."
            | flag(self.slots.len() == SLOTS, TSFF | TSNEXT)
            | flag(self.sends.is_some(), TPE)
            | flag(self.request == Request::One, TSONE)
            | flag(self.request == Request::All, TSALL)
            | flag(self.aborts_primary, TPA)
            | flag(self.aborts_secondary, TSA)
    }

    /// CAN_TSR.
    pub fn status(&self) -> Result<u32, PeripheralFault> {
        let half = |(status, handle): Report| match handle {
            Some(handle) => Ok((status as u32) << 8 | u32::from(handle)),
            None => undefined("a read of CAN_TSR with a HANDLE that was not written"),
        };
        Ok(half(self.last)? << 16 | half(self.now)?)
    }

    /// The message in CAN_TBUF, with TBSEL as `secondary`.
    pub fn written(&mut self, secondary: bool) -> &mut Written {
        if secondary { &mut self.next } else { &mut self.primary }
    }

    pub fn write(
        &mut self,
        secondary: bool,
        offset: u32,
        value: u32,
    ) -> Result<(), PeripheralFault> {
        if !secondary && self.sends.is_some() {
            return undefined("a write of the PTB through CAN_TBUF with TPE set");
        }
        if secondary && self.slots.len() == SLOTS {
            return undefined("a write of the STB through CAN_TBUF while it is full");
        }
        *self.written(secondary).word(offset)? = Some(value);
        Ok(())
    }

    /// TSNEXT is written as 1. It reads so while the STB is full, when a write
    /// back does nothing.
    pub fn fill(&mut self, secondary: bool) -> Result<(), PeripheralFault> {
        if self.slots.len() == SLOTS {
            return Ok(());
        }
        if !secondary {
            return undefined("setting CAN_MCR's TSNEXT with TBSEL clear");
        }
        self.slots.push(self.next.slot()?);
        self.next = Written::default();
        Ok(())
    }

    /// Set TPE, TSONE and TSALL as `mcr` has them. Writing 0 leaves them.
    pub fn request(&mut self, mcr: u32) -> Result<(), PeripheralFault> {
        if mcr & TPE != 0 && self.sends.is_none() {
            if mcr & TPA != 0 {
                return undefined("setting CAN_MCR's TPE and TPA at once");
            }
            self.sends = Some(self.primary.slot()?);
        }
        let request = match (mcr & TSONE != 0, mcr & TSALL != 0) {
            (false, false) => return Ok(()),
            (true, false) => Request::One,
            (false, true) => Request::All,
            (true, true) => return undefined("CAN_MCR's TSONE and TSALL at once"),
        };
        if self.request == request {
            return Ok(());
        }
        if self.request != Request::None {
            return undefined("CAN_MCR's TSONE and TSALL at once");
        }
        if mcr & TSA != 0 {
            return undefined("setting CAN_MCR's TSONE or TSALL and TSA at once");
        }
        if self.slots.is_empty() {
            return undefined("CAN_MCR's TSONE or TSALL with an empty STB");
        }
        self.request = request;
        Ok(())
    }

    /// Cancel what `mcr` says, and tell whether a message was. One that is
    /// being sent waits for how that goes (section 33.3.10).
    pub fn abort(&mut self, mcr: u32) -> bool {
        let mut aborted = false;
        if mcr & TPA != 0
            && let Some(slot) = self.sends
        {
            if self.current == Some(Place::Primary) {
                self.aborts_primary = true;
            } else {
                self.sends = None;
                self.last = (Status::Aborted, slot.handle);
                aborted = true;
            }
        }
        if mcr & TSA != 0 && self.request != Request::None {
            let keeps = match self.current {
                Some(Place::Secondary(n)) => Some(n),
                _ => None,
            };
            let next = self.next_slot();
            let count = self.slots.len();
            for n in (0..count).rev() {
                let goes = match self.request {
                    Request::All => keeps != Some(n),
                    // The one it would have sent.
                    _ => keeps.is_none() && next == Some(n),
                };
                if goes {
                    self.last = (Status::Aborted, self.slots.remove(n).handle);
                    aborted = true;
                }
            }
            if keeps.is_some() {
                self.aborts_secondary = true;
                if self.request == Request::All {
                    self.current = Some(Place::Secondary(0));
                }
            } else {
                self.request = Request::None;
            }
        }
        aborted
    }

    /// The slot of the STB to send next.
    fn next_slot(&self) -> Option<usize> {
        if self.by_priority {
            // The first of equal ones.
            (0..self.slots.len()).min_by_key(|&n| self.slots[n].priority())
        } else {
            (!self.slots.is_empty()).then_some(0)
        }
    }

    /// Start to send a message, if there is one.
    pub fn start(&mut self) -> Option<Frame> {
        let place = if self.sends.is_some() {
            Place::Primary
        } else if self.request == Request::None {
            return None;
        } else {
            Place::Secondary(self.next_slot()?)
        };
        self.current = Some(place);
        let slot = *self.slot(place)?;
        self.now = (Status::Ongoing, slot.handle);
        Some(slot.frame)
    }

    fn slot(&mut self, place: Place) -> Option<&mut Slot> {
        match place {
            Place::Primary => self.sends.as_mut(),
            Place::Secondary(n) => self.slots.get_mut(n),
        }
    }

    /// The message that is being sent has come to `status`. Returns what that
    /// ends, and the message if it was sent.
    pub fn ended(&mut self, status: Status) -> (Outcome, Option<Frame>) {
        let nothing = (Outcome::default(), None);
        let Some(place) = self.current.take() else { return nothing };
        let (most_errors, most_losses) = (self.most_errors, self.most_losses);
        let Some(slot) = self.slot(place) else { return nothing };
        let is_over = match status {
            Status::Transmitted => true,
            Status::LostArbitration => {
                slot.losses += 1;
                most_losses.is_some_and(|most| slot.losses >= most)
            }
            _ => {
                slot.errors += 1;
                most_errors.is_some_and(|most| slot.errors >= most)
            }
        };
        let slot = *slot;
        let sent = status == Status::Transmitted;
        let aborts = match place {
            Place::Primary => std::mem::take(&mut self.aborts_primary),
            Place::Secondary(_) => std::mem::take(&mut self.aborts_secondary),
        };
        let aborted = aborts && !sent;
        if !is_over && !aborted {
            self.now = (status, slot.handle);
            return nothing;
        }
        self.now = NOTHING;
        self.last = (if aborted { Status::Aborted } else { status }, slot.handle);
        match place {
            Place::Primary => self.sends = None,
            Place::Secondary(n) => {
                self.slots.remove(n);
                if self.request == Request::One || self.slots.is_empty() || aborts {
                    self.request = Request::None;
                }
            }
        }
        let secondary = place != Place::Primary && self.request == Request::None;
        let outcome = Outcome {
            primary: sent && place == Place::Primary,
            secondary: sent && secondary,
            aborted,
        };
        (outcome, sent.then_some(slot.frame))
    }
}
