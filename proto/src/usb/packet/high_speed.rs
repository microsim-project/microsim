//! The symbols of packets at high speed (USB 2.0 sections 7.1.9.2, 7.1.10 and
//! 7.1.13.2.2).
//!
//! They differ from those of full speed at both ends. SYNC has 32 bits. The end
//! of packet is no state of its own: it is a zero and then ones without bit
//! stuffing, seven of them, or 39 after a start-of-frame packet. The receiver
//! knows it by the bit stuffing error. After it the bus is idle, with both
//! lines low, which is no symbol.

use super::{PacketError, Pid, Symbol, bits, bytes_of, encode_bits};

#[cfg(test)]
mod tests;

/// The SYNC field: 31 zeros and a one, 15 times KJ and then KK on the bus.
const SYNC: [u8; 4] = [0, 0, 0, 0x80];

/// The symbols of an end of packet, and of that of a start-of-frame packet.
const EOP: usize = 8;
const SOF_EOP: usize = 40;

/// The symbols of a packet, from the first bit time of its SYNC field to the
/// last of its end of packet.
pub fn encode(bytes: &[u8]) -> Vec<Symbol> {
    let mut symbols = encode_bits(bits(&SYNC).chain(bits(bytes)));
    let last = symbols.last().expect("SYNC has symbols").other();
    let eop = if bytes.first() == Some(&Pid::Sof.byte()) { SOF_EOP } else { EOP };
    symbols.extend(std::iter::repeat_n(last, eop));
    symbols
}

/// The bytes that the symbols of a packet carry, from the first bit time of its
/// SYNC field to where the bus goes idle.
///
/// Undoes what [`encode`] does. A packet without a bit stuffing error has no
/// end of packet, and one of the wrong length is an error too, as no hub is
/// there to have added to it.
pub fn decode(symbols: &[Symbol]) -> Result<Vec<u8>, PacketError> {
    let mut received = Vec::with_capacity(symbols.len());
    let mut state = Symbol::J;
    let mut ones = 0;
    let mut symbols = symbols.iter();
    loop {
        let Some(&symbol) = symbols.next() else { return Err(PacketError::HighSpeedEop) };
        let bit = symbol == state;
        state = symbol;
        if ones == 6 {
            if bit {
                break;
            }
            ones = 0;
            continue;
        }
        ones = if bit { ones + 1 } else { 0 };
        received.push(bit);
    }
    // A zero and six ones of the end of packet are among the bits.
    received.truncate(received.len().saturating_sub(EOP - 1));
    let sync: Vec<bool> = bits(&SYNC).collect();
    let bytes = bytes_of(received.strip_prefix(&sync[..]).ok_or(PacketError::Sync)?)?;
    let rest = if bytes.first() == Some(&Pid::Sof.byte()) { SOF_EOP - EOP } else { 0 };
    if symbols.len() != rest || symbols.any(|&symbol| symbol != state) {
        return Err(PacketError::HighSpeedEop);
    }
    Ok(bytes)
}
