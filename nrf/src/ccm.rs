//! CCM, which encrypts and decrypts the packets of Bluetooth Low Energy.
//!
//! 4413_417 v1.11 section 6.4, and the Bluetooth Core Specification, volume 6
//! part E, for what the document leaves to it: the nonce, and that the header
//! goes into the MIC with NESN, SN and MD as 0.
//!
//! KSGEN makes the keystream from the data structure at CNFPTR and stores it in
//! the scratch area. CRYPT then takes a packet from INPTR, uses the keystream
//! once and puts the packet at OUTPTR. A decrypted packet is there also if its
//! MIC is wrong.
//!
//! The document does not say how the scratch area is laid out. On an
//! nRF52840-QIAA-D it has the 4 bytes of the keystream for the MIC first, the
//! MIC that CRYPT calculates after them, and the keystream for the payload from
//! byte 16 on. The rest is left as it was. Whether a decryption puts its MIC
//! there has not been measured, so that it does not here.
//!
//! # Packets with no more than a MIC
//!
//! Decrypting an empty packet "will always pass the MIC check" (section 6.4.3).
//! On that chip MICSTATUS was 0 after one, as for those of 1 to 4 bytes. The
//! length of those wraps as it loses the MIC, and nothing follows it.
//!
//! # Timing
//!
//! The times are those of that chip, which are not in the document. A keystream
//! takes 2.8 µs and 2.5 µs for each block, where tkgen is 50 µs at most. So
//! does an encryption, at each data rate, a time for the packet, for its blocks
//! and for its bytes: see [`encryption_time`].
//!
//! A decryption takes as long as its packet on the air at the data rate of
//! MODE, which it is "synchronous with", and some µs more: see
//! [`decryption_time`]. It was measured at 1 Mbit/s.
//!
//! The whole packet is read as CRYPT is triggered and written as it ends, so
//! that a packet cannot be encrypted as the RADIO sends it.
// TODO: measure on hardware a decryption at the other data rates, and one of an
// empty packet after one that passed.
//!
//! # What is a fault
//!
//! What has no model: the RATEOVERRIDE task.
//!
//! What the document does not define or allow:
//!
//! - a CRYPT without a keystream of its own, or one that is shorter than the
//!   payload
//! - another data structure at CRYPT than at KSGEN
//! - a LENGTH of more than the 5 bits that the default mode has
//! - a direction bit that is not padded with zeros

use crate::aes::{array_read, buffer_check, bytes_read, bytes_write, encrypt};
use crate::ccm_aar::{CcmAar, CcmAarCx, US, end, refuse};
use crate::interface::Refused;
use crate::nvmc::Area;

pub(crate) const KSGEN: u32 = 0x000;
pub(crate) const CRYPT: u32 = 0x004;
pub(crate) const RATEOVERRIDE: u32 = 0x00C;
pub(crate) const ENDKSGEN: u32 = 0x100;
const ENDCRYPT: u32 = 0x104;

// MODE.
const DECRYPTION: u32 = 1;
const DATARATE: u32 = 16;
const EXTENDED: u32 = 1 << 24;
const MODE_BITS: u32 = DECRYPTION | 3 << DATARATE | EXTENDED;

/// The size of the CCM data structure.
const CONFIGURATION_SIZE: u32 = 33;
/// The size of a packet's header, length and RFU.
const HEADER_SIZE: u32 = 3;
const MIC_SIZE: usize = 4;
const BLOCK_SIZE: u32 = 16;
/// Where the scratch area has the MIC.
const SCRATCH_MIC: u32 = 4;

/// The payload that the default mode has a keystream for, and the greatest
/// LENGTH.
const DEFAULT_SIZE: u32 = 27;
const DEFAULT_LENGTH: u8 = 0x1F;

/// The cycles that a keystream takes, and those of each of its blocks.
const GENERATION: u64 = 180;
const GENERATION_BLOCK: u64 = 160;

/// The cycles of a byte on the air: at 1 and 2 Mbit/s, 125 and 500 kbit/s.
const BYTE: [u64; 4] = [8 * US, 4 * US, 64 * US, 16 * US];

/// The cycles that an encryption of `length` bytes takes.
fn encryption_time(length: u8) -> u64 {
    match u64::from(length) {
        0 => 156,
        length => 712 + 224 * length.div_ceil(BLOCK_SIZE.into()) + 16 * length,
    }
}

/// The cycles that a decryption of a packet of `length` bytes in `mode` takes.
/// One without a payload takes as long as an empty one.
fn decryption_time(length: u8, mode: u32) -> u64 {
    let byte = BYTE[(mode >> DATARATE & 3) as usize];
    // The header and the length are on the air too, but not RFU.
    match u64::from(length) {
        0..=4 => 2 * byte + 416,
        length => (2 + length) * byte + 608,
    }
}

/// The bits of the header that go into the MIC: all but NESN, SN and MD.
const HEADER_MASK: u8 = 0xE3;

/// The key and the nonce, from the CCM data structure.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Configuration {
    key: [u8; 16],
    nonce: [u8; 13],
}

impl Configuration {
    fn new(bytes: [u8; CONFIGURATION_SIZE as usize]) -> Result<Configuration, Refused> {
        let direction = bytes[24];
        if direction > 1 {
            return Err(Refused::Undefined("a direction bit of the CCM that has others with it"));
        }
        let (mut key, mut nonce) = ([0; 16], [0; 13]);
        key.copy_from_slice(&bytes[..16]);
        nonce[..4].copy_from_slice(&bytes[16..20]);
        nonce[4] = bytes[20] & 0x7F | direction << 7;
        nonce[5..].copy_from_slice(&bytes[25..]);
        Ok(Configuration { key, nonce })
    }

    /// The block that starts with `flags` and ends with `count`, which RFC 3610
    /// has around the nonce.
    fn block(&self, flags: u8, count: u8) -> [u8; 16] {
        let mut block = [0; 16];
        (block[0], block[15]) = (flags, count);
        block[1..14].copy_from_slice(&self.nonce);
        block
    }

    /// The block with the number `n` of the keystream.
    fn keystream(&self, n: u8) -> [u8; 16] {
        encrypt(&self.key, self.block(0x01, n))
    }

    /// The MIC of a packet before it is encrypted.
    fn mic(&self, header: u8, payload: &[u8]) -> [u8; MIC_SIZE] {
        // At most 251, and there is a header to authenticate, a MIC of 4 bytes
        // and a length of 2.
        let first = encrypt(&self.key, self.block(0x49, payload.len() as u8));
        let mut associated = [0; 16];
        associated[1..3].copy_from_slice(&[1, header & HEADER_MASK]);
        let chain = |mut state: [u8; 16], block: &[u8]| {
            state.iter_mut().zip(block).for_each(|(state, byte)| *state ^= byte);
            encrypt(&self.key, state)
        };
        let state = payload.chunks(16).fold(chain(first, &associated), chain);
        [state[0], state[1], state[2], state[3]]
    }
}

/// A keystream in the scratch area.
#[derive(Clone, Copy)]
pub(crate) struct Keystream {
    configuration: Configuration,
    /// The payload that it is for.
    size: u32,
    scratch: u32,
}

/// The value of MODE, if it has no reserved bit.
fn mode_check(registers: &CcmAar) -> Result<u32, Refused> {
    let mode = registers.nirk_mode;
    if mode & !MODE_BITS != 0 {
        return Err(Refused::Undefined("a reserved bit of the CCM's MODE"));
    }
    Ok(mode)
}

/// What a KSGEN has the CCM do.
#[derive(Clone, Copy)]
pub(crate) struct Generation {
    configuration: u32,
    scratch: u32,
    size: u32,
}

impl Generation {
    pub fn new(registers: &CcmAar, ram: Area) -> Result<Generation, Refused> {
        let is_extended = mode_check(registers)? & EXTENDED != 0;
        let size = if is_extended { registers.maxpacketsize } else { DEFAULT_SIZE };
        if !(0x1B..=0xFB).contains(&size) {
            return Err(Refused::Undefined("a reserved value of MAXPACKETSIZE"));
        }
        let (configuration, scratch) = (registers.irkptr_cnfptr, registers.scratchptr);
        buffer_check(ram, configuration, CONFIGURATION_SIZE)?;
        buffer_check(ram, scratch, BLOCK_SIZE + size)?;
        Ok(Generation { configuration, scratch, size })
    }
}

/// Generate a keystream.
pub(crate) async fn generate(cx: &CcmAarCx, generation: Generation, start: u64) {
    let bytes = array_read(cx, generation.configuration).await;
    let configuration = match Configuration::new(bytes) {
        Ok(configuration) => configuration,
        Err(refused) => return refuse(cx, refused),
    };
    let Generation { scratch, size, .. } = generation;
    let blocks = 1 + size.div_ceil(BLOCK_SIZE);
    cx.until(start + GENERATION + GENERATION_BLOCK * u64::from(blocks)).await;
    let mut keystream: Vec<u8> =
        (0..blocks as u8).flat_map(|n| configuration.keystream(n)).collect();
    keystream.truncate((BLOCK_SIZE + size) as usize);
    bytes_write(cx, scratch, &keystream[..MIC_SIZE]).await;
    bytes_write(cx, scratch + BLOCK_SIZE, &keystream[BLOCK_SIZE as usize..]).await;
    end(cx, |registers, io| {
        registers.keystream = Some(Keystream { configuration, size, scratch });
        io.event(ENDKSGEN);
    });
}

/// What a CRYPT has the CCM do.
#[derive(Clone, Copy)]
pub(crate) struct Crypt {
    ram: Area,
    configuration: u32,
    keystream: Keystream,
    mode: u32,
    from: u32,
    to: u32,
}

impl Crypt {
    pub fn new(registers: &mut CcmAar, ram: Area) -> Result<Crypt, Refused> {
        let mode = mode_check(registers)?;
        let keystream = registers.keystream.take();
        let keystream = keystream
            .ok_or(Refused::Undefined("a CRYPT without a KSGEN for its packet before it"))?;
        let (from, to) = (registers.inptr, registers.addrptr_outptr);
        let configuration = registers.irkptr_cnfptr;
        buffer_check(ram, configuration, CONFIGURATION_SIZE)?;
        buffer_check(ram, from, HEADER_SIZE)?;
        Ok(Crypt { ram, configuration, keystream, mode, from, to })
    }

    /// Refuse a packet with the length `length` that the CCM has no room or no
    /// keystream for.
    fn check(&self, length: u8) -> Result<(), Refused> {
        let is_decrypted = self.mode & DECRYPTION != 0;
        if self.mode & EXTENDED == 0 && length > DEFAULT_LENGTH {
            return Err(Refused::Undefined("a LENGTH of more than 5 bits in the default mode"));
        }
        let length = u32::from(length);
        let payload = if is_decrypted { length.saturating_sub(MIC_SIZE as u32) } else { length };
        if payload > self.keystream.size {
            return Err(Refused::Undefined("a payload that is longer than the CCM's keystream"));
        }
        let encrypted = if length == 0 { 0 } else { payload + MIC_SIZE as u32 };
        let (read, written) = if is_decrypted { (length, payload) } else { (length, encrypted) };
        buffer_check(self.ram, self.from, HEADER_SIZE + read)?;
        buffer_check(self.ram, self.to, HEADER_SIZE + written)
    }
}

/// Encrypt or decrypt a packet.
pub(crate) async fn crypt(cx: &CcmAarCx, crypt: Crypt, start: u64) {
    let Crypt { keystream, mode, .. } = crypt;
    let configuration = Configuration::new(array_read(cx, crypt.configuration).await);
    if configuration.ok() != Some(keystream.configuration) {
        let what = "another data structure of the CCM at CRYPT than at KSGEN";
        return refuse(cx, Refused::Undefined(what));
    }
    let [header, length, rfu] = array_read(cx, crypt.from).await;
    if let Err(refused) = crypt.check(length) {
        return refuse(cx, refused);
    }
    let mut data = vec![0; length.into()];
    bytes_read(cx, crypt.from + HEADER_SIZE, &mut data).await;
    let mut stream = vec![0; (BLOCK_SIZE + keystream.size) as usize];
    bytes_read(cx, keystream.scratch, &mut stream).await;
    let (mic_stream, stream) = stream.split_at(BLOCK_SIZE as usize);
    let apply = |data: &mut [u8], stream: &[u8]| {
        data.iter_mut().zip(stream).for_each(|(data, byte)| *data ^= byte);
    };

    let is_decrypted = mode & DECRYPTION != 0;
    let time = if is_decrypted { decryption_time(length, mode) } else { encryption_time(length) };
    let mut is_authentic = false;
    // Of what is written. It has the MIC in an encrypted packet, and fits (see
    // `check`).
    let length = match (length, is_decrypted) {
        (0, _) => 0,
        (_, false) => {
            let mut mic = keystream.configuration.mic(header, &data);
            bytes_write(cx, keystream.scratch + SCRATCH_MIC, &mic).await;
            apply(&mut mic, mic_stream);
            apply(&mut data, stream);
            data.extend(mic);
            data.len() as u8
        }
        // "CCM will therefore generate a MIC error for packets where the length
        // field is set to 1, 2, 3, or 4."
        (1..=4, true) => {
            data.clear();
            length.wrapping_sub(MIC_SIZE as u8)
        }
        (_, true) => {
            let mut mic = data.split_off(data.len() - MIC_SIZE);
            apply(&mut mic, mic_stream);
            apply(&mut data, stream);
            is_authentic = mic == keystream.configuration.mic(header, &data);
            data.len() as u8
        }
    };
    cx.until(start + time).await;
    bytes_write(cx, crypt.to, &[header, length, rfu]).await;
    bytes_write(cx, crypt.to + HEADER_SIZE, &data).await;
    end(cx, |registers, io| {
        if is_decrypted {
            registers.status = is_authentic.into();
        }
        io.event(ENDCRYPT);
    });
}
