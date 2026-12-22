//! The packets of USB at full speed, from their fields to the J and K
//! states they are sent as.
//!
//! Written from the USB 2.0 specification, sections 7.1.8 to 7.1.10 and
//! 8.1 to 8.4. A packet is a PID, the packet identifier, and the fields
//! that its kind has, each sent least significant bit first: see
//! [`Packet`]. Tokens and data packets end with a CRC, which
//! [`Packet::to_bytes`] adds and [`Packet::from_bytes`] checks.
//!
//! On the bus, a packet starts with a SYNC field and is bit stuffed and
//! NRZI encoded: [`encode`] turns its bytes into the [`Symbol`]s of its
//! bit times and [`decode`] does the opposite. Neither has the end of
//! packet, which is no J or K but SE0.
//!
//! The bytes are the raw interface: what [`Packet::to_bytes`] would not
//! make, such as a wrong CRC, [`encode`] sends all the same.

use std::fmt;

#[cfg(test)]
mod tests;

/// The highest function address, of 7 bits (section 8.3.2.1).
pub const MAX_ADDRESS: u8 = 0x7F;

/// The highest endpoint number, of 4 bits (section 8.3.2.2).
pub const MAX_ENDPOINT: u8 = 0xF;

/// The highest frame number, of 11 bits (section 8.3.3).
pub const MAX_FRAME: u16 = 0x7FF;

/// The most bytes a data packet carries at full speed (section 8.4.4).
pub const MAX_DATA: usize = 1023;

/// The SYNC field, as the byte that is sent least significant bit first:
/// seven zeros and a one, KJKJKJKK on the bus (section 7.1.10).
const SYNC: u8 = 0x80;

/// The generator polynomial of the CRC of tokens, x⁵ + x² + 1, and what
/// the CRC leaves when it runs over a token's fields and their CRC without
/// error (section 8.3.5.1).
const CRC5: Crc = Crc { width: 5, polynomial: 0b00101, residual: 0b01100 };

/// The generator polynomial of the CRC of data, x¹⁶ + x¹⁵ + x² + 1, and its
/// residual (section 8.3.5.2).
const CRC16: Crc = Crc { width: 16, polynomial: 0x8005, residual: 0x800D };

/// One bit time of a packet on the bus: one of the two data states.
///
/// At full speed, J is D+ high and D− low and K is the opposite. The idle
/// bus reads as J (section 7.1.7.1, table 7-2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Symbol {
    J,
    K,
}

impl Symbol {
    fn other(self) -> Symbol {
        match self {
            Symbol::J => Symbol::K,
            Symbol::K => Symbol::J,
        }
    }
}

/// The packet identifiers (section 8.3.1, table 8-1).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Pid {
    Out,
    In,
    Sof,
    Setup,
    Data0,
    Data1,
    Data2,
    MData,
    Ack,
    Nak,
    Stall,
    Nyet,
    /// PRE as a token, and ERR as a handshake: the two share a code.
    Pre,
    Split,
    Ping,
}

impl Pid {
    const ALL: [Pid; 15] = [
        Pid::Out,
        Pid::In,
        Pid::Sof,
        Pid::Setup,
        Pid::Data0,
        Pid::Data1,
        Pid::Data2,
        Pid::MData,
        Pid::Ack,
        Pid::Nak,
        Pid::Stall,
        Pid::Nyet,
        Pid::Pre,
        Pid::Split,
        Pid::Ping,
    ];

    /// The packet type, PID<3:0>.
    pub const fn code(self) -> u8 {
        match self {
            Pid::Out => 0b0001,
            Pid::In => 0b1001,
            Pid::Sof => 0b0101,
            Pid::Setup => 0b1101,
            Pid::Data0 => 0b0011,
            Pid::Data1 => 0b1011,
            Pid::Data2 => 0b0111,
            Pid::MData => 0b1111,
            Pid::Ack => 0b0010,
            Pid::Nak => 0b1010,
            Pid::Stall => 0b1110,
            Pid::Nyet => 0b0110,
            Pid::Pre => 0b1100,
            Pid::Split => 0b1000,
            Pid::Ping => 0b0100,
        }
    }

    /// The PID field: the packet type in the low four bits and its ones'
    /// complement, the check field, in the high four.
    pub const fn byte(self) -> u8 {
        self.code() | (!self.code() & 0xF) << 4
    }

    /// The PID that a PID field names.
    ///
    /// Fails with [`PacketError::Pid`] if the check field is not the
    /// complement of the packet type, or the type is the reserved 0000B.
    pub fn from_byte(byte: u8) -> Result<Pid, PacketError> {
        if byte >> 4 != !byte & 0xF {
            return Err(PacketError::Pid);
        }
        Pid::ALL.into_iter().find(|pid| pid.code() == byte & 0xF).ok_or(PacketError::Pid)
    }

    /// What a PID that full speed has no use for is, for a fault: the
    /// high-speed PIDs, and PRE, which only hubs take to reach low-speed
    /// devices.
    fn unmodelled(self) -> Option<&'static str> {
        Some(match self {
            Pid::Data2 => "a USB DATA2 packet, which only high speed uses",
            Pid::MData => "a USB MDATA packet, which only high speed uses",
            Pid::Nyet => "a USB NYET handshake, which only high speed uses",
            Pid::Pre => "a USB PRE packet or ERR handshake, for low-speed devices or high speed",
            Pid::Split => "a USB SPLIT token, which only high speed uses",
            Pid::Ping => "a USB PING token, which only high speed uses",
            _ => return None,
        })
    }
}

/// The PIDs of tokens that start a transaction.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TokenPid {
    Out,
    In,
    Setup,
}

impl TokenPid {
    pub fn pid(self) -> Pid {
        match self {
            TokenPid::Out => Pid::Out,
            TokenPid::In => Pid::In,
            TokenPid::Setup => Pid::Setup,
        }
    }
}

/// The PIDs of data packets at full speed: the two values of the data
/// toggle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DataPid {
    Data0,
    Data1,
}

impl DataPid {
    /// The other value of the toggle.
    pub fn other(self) -> DataPid {
        match self {
            DataPid::Data0 => DataPid::Data1,
            DataPid::Data1 => DataPid::Data0,
        }
    }

    pub fn pid(self) -> Pid {
        match self {
            DataPid::Data0 => Pid::Data0,
            DataPid::Data1 => Pid::Data1,
        }
    }
}

/// The PIDs of handshakes at full speed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum HandshakePid {
    Ack,
    Nak,
    Stall,
}

impl HandshakePid {
    pub fn pid(self) -> Pid {
        match self {
            HandshakePid::Ack => Pid::Ack,
            HandshakePid::Nak => Pid::Nak,
            HandshakePid::Stall => Pid::Stall,
        }
    }
}

/// A packet that full speed uses, by its fields (section 8.4).
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum Packet {
    /// An OUT, IN or SETUP token, to an endpoint of a function.
    Token {
        pid: TokenPid,
        address: u8,
        endpoint: u8,
    },
    /// A start-of-frame packet.
    Sof {
        frame: u16,
    },
    Data {
        pid: DataPid,
        data: Vec<u8>,
    },
    Handshake(HandshakePid),
}

impl Packet {
    pub fn pid(&self) -> Pid {
        match self {
            Packet::Token { pid, .. } => pid.pid(),
            Packet::Sof { .. } => Pid::Sof,
            Packet::Data { pid, .. } => pid.pid(),
            Packet::Handshake(pid) => pid.pid(),
        }
    }

    /// The packet's bytes, from its PID to its CRC.
    ///
    /// # Panics
    ///
    /// If a field does not fit: an address over [`MAX_ADDRESS`], an
    /// endpoint over [`MAX_ENDPOINT`], a frame over [`MAX_FRAME`], or more
    /// than [`MAX_DATA`] bytes of data.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut bytes = vec![self.pid().byte()];
        match self {
            Packet::Token { address, endpoint, .. } => {
                assert!(*address <= MAX_ADDRESS, "a USB address has 7 bits");
                assert!(*endpoint <= MAX_ENDPOINT, "a USB endpoint number has 4 bits");
                push_token_fields(&mut bytes, u16::from(*address) | u16::from(*endpoint) << 7);
            }
            Packet::Sof { frame } => {
                assert!(*frame <= MAX_FRAME, "a USB frame number has 11 bits");
                push_token_fields(&mut bytes, *frame);
            }
            Packet::Data { data, .. } => {
                assert!(
                    data.len() <= MAX_DATA,
                    "a full-speed USB data packet has 1023 bytes at most"
                );
                bytes.extend_from_slice(data);
                let crc = CRC16.generate(bits(data));
                bytes.extend_from_slice(&crc.to_le_bytes()[..2]);
            }
            Packet::Handshake(_) => {}
        }
        bytes
    }

    /// The packet that `bytes` are, from its PID to its CRC.
    ///
    /// Fails if the PID is not one, if the packet is not as long as its
    /// kind is (section 8.4), or if its CRC finds an error. Table 8-8 has
    /// what a receiver does with each. A PID that full speed has no use for
    /// is [`PacketError::Unmodelled`].
    pub fn from_bytes(bytes: &[u8]) -> Result<Packet, PacketError> {
        let (&first, fields) = bytes.split_first().ok_or(PacketError::Length)?;
        let pid = Pid::from_byte(first)?;
        if let Some(what) = pid.unmodelled() {
            return Err(PacketError::Unmodelled(what));
        }
        let token = |fields: &[u8]| {
            let &[low, high] = fields else { return Err(PacketError::Length) };
            CRC5.check(bits(fields))?;
            Ok(u16::from_le_bytes([low, high]) & 0x7FF)
        };
        Ok(match pid {
            Pid::Out | Pid::In | Pid::Setup => {
                let field = token(fields)?;
                let pid = match pid {
                    Pid::Out => TokenPid::Out,
                    Pid::In => TokenPid::In,
                    _ => TokenPid::Setup,
                };
                Packet::Token { pid, address: (field & 0x7F) as u8, endpoint: (field >> 7) as u8 }
            }
            Pid::Sof => Packet::Sof { frame: token(fields)? },
            Pid::Data0 | Pid::Data1 => {
                let Some(length) = fields.len().checked_sub(2).filter(|&n| n <= MAX_DATA) else {
                    return Err(PacketError::Length);
                };
                CRC16.check(bits(fields))?;
                let pid = if pid == Pid::Data0 { DataPid::Data0 } else { DataPid::Data1 };
                Packet::Data { pid, data: fields[..length].to_vec() }
            }
            _ => {
                if !fields.is_empty() {
                    return Err(PacketError::Length);
                }
                Packet::Handshake(match pid {
                    Pid::Ack => HandshakePid::Ack,
                    Pid::Nak => HandshakePid::Nak,
                    _ => HandshakePid::Stall,
                })
            }
        })
    }
}

/// Push the 11 bits of a token's or SOF's fields, and their CRC5.
fn push_token_fields(bytes: &mut Vec<u8>, field: u16) {
    let crc = CRC5.generate(bits(&field.to_le_bytes()).take(11));
    let fields = field | (crc as u16) << 11;
    bytes.extend_from_slice(&fields.to_le_bytes());
}

/// What is wrong with a packet, so that its receiver ignores it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PacketError {
    /// It does not start with the SYNC field, KJKJKJKK (section 7.1.10).
    Sync,
    /// Seven ones in a row: a bit stuffing error (section 7.1.9.1).
    BitStuff,
    /// It is not a whole number of bytes (section 8.3.4).
    Bytes,
    /// Its PID's check field is not the complement of its packet type, or
    /// the type is reserved (section 8.3.1).
    Pid,
    /// It is not as long as its kind is: a token not three bytes, a
    /// handshake not one, a data packet without its CRC or with more than
    /// [`MAX_DATA`] bytes (sections 8.4.1, 8.4.4 and 8.4.5).
    Length,
    /// Its CRC found an error (section 8.3.5).
    Crc,
    /// It does not end with SE0 and then J (section 7.1.7.4.1).
    Eop,
    /// It has an SE1, which full-speed drivers never send (section 7.1.1).
    Se1,
    /// A PID that full speed has no use for, which is not modelled.
    Unmodelled(&'static str),
}

impl PacketError {
    /// What the error is, as a finding names it.
    pub fn describe(self) -> &'static str {
        match self {
            PacketError::Sync => "a USB packet without its SYNC field",
            PacketError::BitStuff => "a USB packet with a bit stuffing error",
            PacketError::Bytes => "a USB packet of part of a byte",
            PacketError::Pid => "a USB packet whose PID fails its check",
            PacketError::Length => "a USB packet of the wrong length for its PID",
            PacketError::Crc => "a USB packet whose CRC finds an error",
            PacketError::Eop => "a USB packet that does not end with SE0 and then J",
            PacketError::Se1 => "a USB packet with an SE1",
            PacketError::Unmodelled(what) => what,
        }
    }
}

impl fmt::Display for PacketError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.describe())
    }
}

impl std::error::Error for PacketError {}

/// The symbols of a packet on the bus, from the first bit time of its SYNC
/// field to its last before the end of packet.
///
/// `bytes` follow the SYNC field, least significant bit first. A zero is
/// stuffed after six ones in a row, counting from the one at the end of
/// SYNC and even at the end of the packet (section 7.1.9). Then a zero is
/// a change of state and a one no change, starting from the idle J
/// (section 7.1.8).
pub fn encode(bytes: &[u8]) -> Vec<Symbol> {
    let mut symbols = Vec::new();
    let mut state = Symbol::J;
    let mut send = |bit: bool| {
        if !bit {
            state = state.other();
        }
        symbols.push(state);
    };
    let mut ones = 0;
    for bit in bits(&[SYNC]).chain(bits(bytes)) {
        send(bit);
        ones = if bit { ones + 1 } else { 0 };
        if ones == 6 {
            send(false);
            ones = 0;
        }
    }
    symbols
}

/// The bytes that the symbols of a packet carry, from the first bit time of
/// its SYNC field to its last before the end of packet.
///
/// Undoes what [`encode`] does, and fails if the symbols do not start with
/// SYNC, have seven ones in a row, or do not make whole bytes. One more
/// one at the end is dropped: dribble, which the receiver must accept
/// (section 7.1.9.1, figure 7-33).
pub fn decode(symbols: &[Symbol]) -> Result<Vec<u8>, PacketError> {
    let mut received = Vec::with_capacity(symbols.len());
    let mut state = Symbol::J;
    let mut ones = 0;
    for &symbol in symbols {
        let bit = symbol == state;
        state = symbol;
        if ones == 6 {
            if bit {
                return Err(PacketError::BitStuff);
            }
            ones = 0;
            continue;
        }
        ones = if bit { ones + 1 } else { 0 };
        received.push(bit);
    }
    let sync: Vec<bool> = bits(&[SYNC]).collect();
    let Some(rest) = received.strip_prefix(&sync[..]) else {
        return Err(PacketError::Sync);
    };
    let rest = match rest {
        [whole @ .., true] if whole.len() % 8 == 0 => whole,
        _ => rest,
    };
    if rest.len() % 8 != 0 {
        return Err(PacketError::Bytes);
    }
    Ok(rest
        .chunks(8)
        .map(|byte| byte.iter().rev().fold(0, |value, &bit| value << 1 | u8::from(bit)))
        .collect())
}

/// The bits of `bytes` in the order they are sent: each byte least
/// significant bit first (section 8.1).
fn bits(bytes: &[u8]) -> impl Iterator<Item = bool> + '_ {
    bytes.iter().flat_map(|&byte| (0..8).map(move |bit| byte >> bit & 1 != 0))
}

/// A CRC of USB, as section 8.3.5 describes it.
struct Crc {
    width: u32,
    polynomial: u32,
    residual: u32,
}

impl Crc {
    /// The remainder after `bits`, from all ones.
    ///
    /// For each bit, the high bit of the remainder is XORed with it and the
    /// remainder shifted left. If the XOR was a one, the remainder is XORed
    /// with the polynomial.
    fn remainder(&self, bits: impl Iterator<Item = bool>) -> u32 {
        let mask = (1 << self.width) - 1;
        let mut remainder = mask;
        for bit in bits {
            let xor = (remainder >> (self.width - 1) & 1 != 0) ^ bit;
            remainder = remainder << 1 & mask;
            if xor {
                remainder ^= self.polynomial;
            }
        }
        remainder
    }

    /// The CRC of `bits`, as the value that is sent least significant bit
    /// first: the inverted remainder, sent most significant bit first.
    fn generate(&self, bits: impl Iterator<Item = bool>) -> u32 {
        let inverted = !self.remainder(bits) & ((1 << self.width) - 1);
        inverted.reverse_bits() >> (32 - self.width)
    }

    /// Check fields followed by their CRC: what remains must be the
    /// residual.
    fn check(&self, bits: impl Iterator<Item = bool>) -> Result<(), PacketError> {
        if self.remainder(bits) == self.residual { Ok(()) } else { Err(PacketError::Crc) }
    }
}
