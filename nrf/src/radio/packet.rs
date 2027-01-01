//! The RADIO's packets: their fields, their CRC and their whitening.
//!
//! 4413_417 v1.11 sections 6.20.1 to 6.20.4. Bits are in the order in which
//! they are on the air, the first lowest.

use microsim_core::sim::air::{Carrier, Modulation};
use microsim_core::units::Frequency;

use crate::interface::Refused;

/// PCNF0.
const LFLEN: u32 = 0;
const S0LEN: u32 = 8;
const S1LEN: u32 = 16;
const S1INCL: u32 = 20;
const PLEN: u32 = 24;
const CRCINC: u32 = 26;
/// PCNF1.
const STATLEN: u32 = 8;
const BALEN: u32 = 16;
const ENDIAN: u32 = 24;
const WHITEEN: u32 = 25;
/// CRCCNF.
const SKIPADDR: u32 = 8;
/// FREQUENCY.
const MAP: u32 = 8;

/// The values of MODE that have a model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Mode {
    Nrf1M,
    Nrf2M,
    Ble1M,
    Ble2M,
}

impl Mode {
    /// The mode that `value` in MODE is.
    pub fn new(value: u32) -> Result<Mode, Refused> {
        Ok(match value {
            0 => Mode::Nrf1M,
            1 => Mode::Nrf2M,
            3 => Mode::Ble1M,
            4 => Mode::Ble2M,
            5 | 6 => return Err(Refused::Unmodelled("the long range modes of the RADIO")),
            _ => return Err(Refused::Unmodelled("the IEEE 802.15.4 mode of the RADIO")),
        })
    }

    /// The bits in a second, in MHz.
    pub fn rate(self) -> u64 {
        match self {
            Mode::Nrf1M | Mode::Ble1M => 1,
            Mode::Nrf2M | Mode::Ble2M => 2,
        }
    }

    /// The cycles of a bit.
    pub fn bit(self) -> u64 {
        super::US / self.rate()
    }

    /// Section 6.20.15.1: the frequency deviation.
    fn modulation(self) -> Modulation {
        let khz = match self {
            Mode::Nrf1M => 170,
            Mode::Nrf2M => 320,
            Mode::Ble1M => 250,
            Mode::Ble2M => 500,
        };
        Modulation::Gfsk { deviation: Frequency::from_khz(khz) }
    }
}

/// The registers that say what a packet is like, as they are written.
#[derive(Clone, Copy)]
pub(super) struct Registers {
    pub packetptr: u32,
    pub frequency: u32,
    pub txpower: u32,
    pub mode: u32,
    pub pcnf0: u32,
    pub pcnf1: u32,
    pub base: [u32; 2],
    pub prefix: [u32; 2],
    pub txaddress: u32,
    pub rxaddresses: u32,
    pub crccnf: u32,
    pub crcpoly: u32,
    pub crcinit: u32,
    pub datawhiteiv: u32,
}

impl Registers {
    /// What the RADIO sends on, in `mode`.
    pub fn carrier(&self, mode: Mode) -> Carrier {
        let start = if self.frequency >> MAP & 1 == 0 { 2_400 } else { 2_360 };
        // 0xE2 is a deprecated name of -40 dBm.
        let power = if self.txpower == 0xE2 { -40 } else { i32::from(self.txpower as u8 as i8) };
        Carrier {
            frequency: Frequency::from_mhz(start + u64::from(self.frequency & 0x7F)),
            power,
            modulation: mode.modulation(),
            rate: Frequency::from_mhz(mode.rate()),
        }
    }
}

/// The address of a packet: its bits on the air, and how many there are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Address {
    pub bits: u64,
    pub count: u32,
}

/// The packets of a START.
#[derive(Clone, Copy)]
pub(super) struct Format {
    pub mode: Mode,
    registers: Registers,
    /// The bits of the preamble.
    pub preamble: u32,
    /// The bits of S0, LENGTH and S1 on the air.
    pub s0: u32,
    pub length: u32,
    pub s1: u32,
    /// Whether the RAM has a byte for S1.
    pub has_s1: bool,
}

impl Format {
    /// The packets that `registers` say, in `mode`.
    pub fn new(registers: Registers, mode: Mode) -> Result<Format, Refused> {
        let Registers { pcnf0, pcnf1, crccnf, .. } = registers;
        let (length, s1) = (pcnf0 >> LFLEN & 0xF, pcnf0 >> S1LEN & 0xF);
        if length > 8 || s1 > 8 {
            // Section 6.20.1 has each field as a byte in the RAM, and the
            // registers take up to 15 bits.
            return Err(Refused::Undefined("a LENGTH or an S1 of more than 8 bits"));
        }
        let preamble = match (pcnf0 >> PLEN & 3, mode) {
            (0, Mode::Nrf1M | Mode::Nrf2M | Mode::Ble1M) => 8,
            (1, Mode::Ble2M) => 16,
            _ => return Err(Refused::Undefined("a PLEN that is not the one of the RADIO's MODE")),
        };
        if !(2..=4).contains(&(pcnf1 >> BALEN & 7)) {
            return Err(Refused::Undefined("a base address of other than 2 to 4 bytes"));
        }
        match crccnf >> SKIPADDR & 3 {
            0 | 1 => {}
            2 => return Err(Refused::Unmodelled("the RADIO's CRC by IEEE 802.15.4")),
            _ => return Err(Refused::Undefined("a reserved value of SKIPADDR")),
        }
        Ok(Format {
            mode,
            registers,
            preamble,
            s0: 8 * (pcnf0 >> S0LEN & 1),
            length,
            s1,
            has_s1: s1 > 0 || pcnf0 >> S1INCL & 1 == 1,
        })
    }

    /// Whether a device address can be found in the packets. It "only works
    /// [...] as long as RADIO is configured for little endian", and needs the
    /// TxAdd bit in S0.
    pub fn can_match_devices(&self) -> bool {
        self.s0 > 0 && self.registers.pcnf1 >> ENDIAN & 1 == 0
    }

    /// Where the packet is in the RAM.
    pub fn pointer(&self) -> u32 {
        self.registers.packetptr
    }

    pub fn carrier(&self) -> Carrier {
        self.registers.carrier(self.mode)
    }

    /// The logical address to send to.
    pub fn sent_to(&self) -> u32 {
        self.registers.txaddress
    }

    /// The logical addresses to listen to.
    pub fn listens_to(&self) -> impl Iterator<Item = u32> + use<> {
        let enabled = self.registers.rxaddresses;
        (0..8).filter(move |logical| enabled >> logical & 1 == 1)
    }

    /// The logical address `logical`, by table 35: the base address and then
    /// the prefix, the least significant byte and bit first.
    pub fn address(&self, logical: u32) -> Address {
        let Registers { base, prefix, pcnf1, .. } = self.registers;
        // "The base address is truncated from the least significant byte if the
        // BALEN is less than 4."
        let base_bits = 8 * (pcnf1 >> BALEN & 7);
        let base = base[usize::from(logical != 0)] >> (32 - base_bits);
        let prefix = prefix[logical as usize / 4] >> (8 * (logical % 4)) & 0xFF;
        Address { bits: u64::from(base) | u64::from(prefix) << base_bits, count: base_bits + 8 }
    }

    /// The preamble before `address`: "If the first bit of the ADDRESS is 0 the
    /// preamble will be set to 0xAA otherwise the PREAMBLE will be set to
    /// 0x55."
    pub fn preamble_bits(&self, address: Address) -> u64 {
        let bits = if address.bits & 1 == 0 { 0xAAAA } else { 0x5555 };
        bits & ((1 << self.preamble) - 1)
    }

    /// The bits on the air of a field of `count` bits with this value, and the
    /// value of one with these bits.
    pub fn ordered(&self, field: u8, count: u32) -> u8 {
        let field = field & low(count);
        match self.registers.pcnf1 >> ENDIAN & 1 {
            0 => field,
            _ if count == 0 => 0,
            _ => field.reverse_bits() >> (8 - count),
        }
    }

    /// How many bytes of payload a packet has whose LENGTH is `length`, and
    /// whether it would have more than MAXLEN.
    pub fn payload(&self, length: u8) -> (u32, bool) {
        let Registers { pcnf0, pcnf1, .. } = self.registers;
        let crc = if pcnf0 >> CRCINC & 1 == 1 { self.crc_bytes() } else { 0 };
        let all = u32::from(length).saturating_sub(crc) + (pcnf1 >> STATLEN & 0xFF);
        let most = pcnf1 & 0xFF;
        (all.min(most), all > most)
    }

    /// Whether LENGTH has the CRC in it, but is too short for that.
    pub fn is_too_short(&self, length: u8) -> bool {
        self.registers.pcnf0 >> CRCINC & 1 == 1 && u32::from(length) < self.crc_bytes()
    }

    pub fn crc_bytes(&self) -> u32 {
        self.registers.crccnf & 3
    }

    pub fn is_whitened(&self) -> bool {
        self.registers.pcnf1 >> WHITEEN & 1 == 1
    }

    /// Whether the CRC is over the address too.
    pub fn crc_has_address(&self) -> bool {
        self.registers.crccnf >> SKIPADDR & 3 == 0
    }

    /// What the bits after `address` go through.
    pub fn coder(&self, address: Address) -> Coder {
        let Registers { crcinit, crcpoly, datawhiteiv, .. } = self.registers;
        let mut coder = Coder {
            crc: Crc::new(8 * self.crc_bytes(), crcpoly, crcinit),
            whitening: self.is_whitened().then_some(datawhiteiv as u8),
        };
        if self.crc_has_address() {
            (0..address.count).for_each(|bit| coder.crc.add(address.bits >> bit & 1 == 1));
        }
        coder
    }
}

/// A byte whose lowest `count` bits are set.
fn low(count: u32) -> u8 {
    ((1_u16 << count) - 1) as u8
}

/// The CRC and the whitening of a packet on its way.
#[derive(Clone, Copy)]
pub(super) struct Coder {
    pub crc: Crc,
    /// The linear feedback shift register of figure 114, with position 6 at
    /// bit 0, as DATAWHITEIV has it.
    whitening: Option<u8>,
}

impl Coder {
    /// `bit` with the next bit of the whitening, or without it.
    pub fn whiten(&mut self, bit: bool) -> bool {
        let Some(shift) = &mut self.whitening else { return bit };
        let out = *shift & 1 == 1;
        *shift >>= 1;
        if out {
            // Positions 0 and 4.
            *shift ^= 0x44;
        }
        bit != out
    }

    /// The bits on the air of the lowest `count` of `bits`, which belong to the
    /// CRC's data if `is_data`.
    pub fn encode(&mut self, bits: u8, count: u32, is_data: bool) -> u8 {
        (0..count).fold(0, |sent, place| {
            let bit = bits >> place & 1 == 1;
            if is_data {
                self.crc.add(bit);
            }
            sent | u8::from(self.whiten(bit)) << place
        })
    }
}

/// The CRC generator of figure 115.
#[derive(Clone, Copy)]
pub(super) struct Crc {
    pub value: u32,
    polynomial: u32,
    /// How many bits it has: none if it is disabled.
    count: u32,
}

impl Crc {
    fn new(count: u32, polynomial: u32, initial: u32) -> Crc {
        let mask = (1 << count) - 1;
        // "The least significant term/bit is hard-wired internally to 1".
        Crc { value: initial & mask, polynomial: (polynomial | 1) & mask, count }
    }

    pub fn add(&mut self, bit: bool) {
        if self.count == 0 {
            return;
        }
        let feeds_back = (self.value >> (self.count - 1) & 1 == 1) != bit;
        self.value = self.value << 1 & ((1 << self.count) - 1);
        if feeds_back {
            self.value ^= self.polynomial;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const REGISTERS: Registers = Registers {
        packetptr: 0,
        frequency: 2,
        txpower: 0,
        mode: 3,
        pcnf0: 8 | 1 << S0LEN,
        pcnf1: 37 | 3 << BALEN | 1 << WHITEEN,
        base: [0x89BE_D600, 0x1234_5678],
        prefix: [0x0302_018E, 0x0706_0504],
        txaddress: 0,
        rxaddresses: 1,
        crccnf: 3 | 1 << SKIPADDR,
        crcpoly: 0x00065B,
        crcinit: 0x555555,
        datawhiteiv: 0x40 | 37,
    };

    fn format(change: impl FnOnce(&mut Registers)) -> Result<Format, Refused> {
        let mut registers = REGISTERS;
        change(&mut registers);
        Format::new(registers, Mode::new(registers.mode)?)
    }

    fn crc(count: u32, polynomial: u32, initial: u32, is_low_first: bool) -> u32 {
        let mut crc = Crc::new(count, polynomial, initial);
        for byte in b"123456789" {
            let byte = if is_low_first { *byte } else { byte.reverse_bits() };
            (0..8).for_each(|bit| crc.add(byte >> bit & 1 == 1));
        }
        crc.value
    }

    /// 4413_417 v1.11 section 6.20.4. The values are those of CRC-24/BLE,
    /// CRC-16/IBM-3740 and CRC-8/SMBUS over "123456789" in the catalogue of
    /// CRCs at reveng.sourceforge.io. That of the first has its bits the other
    /// way round.
    #[test]
    fn a_crc_is_the_remainder_of_its_polynomial() {
        assert_eq!(crc(24, 0x00_065B, 0x55_5555, true).reverse_bits() >> 8, 0xC2_5A56);
        assert_eq!(crc(16, 0x1021, 0xFFFF, false), 0x29B1);
        assert_eq!(crc(8, 0x07, 0, false), 0xF4);
    }

    /// Section 6.20.14.58: "bit number 0 of the register content is ignored by
    /// the hardware", and is 1.
    #[test]
    fn the_lowest_bit_of_the_polynomial_is_always_set() {
        assert_eq!(crc(16, 0x1020, 0xFFFF, false), 0x29B1);
    }

    /// Section 6.20.3. The sequence of x^7 + x^4 + 1 has all 127 states but 0.
    #[test]
    fn whitening_is_undone_by_whitening() {
        let coder = format(|_| ()).unwrap().coder(Address { bits: 0, count: 0 });
        let (mut sender, mut receiver) = (coder, coder);
        let mut ones = 0;
        for n in 0..127 {
            let sent = sender.whiten(n % 3 == 0);
            ones += u32::from(sent != (n % 3 == 0));
            assert_eq!(receiver.whiten(sent), n % 3 == 0);
        }
        assert_eq!(ones, 64);
        assert_eq!(sender.whitening, coder.whitening);
    }

    /// Section 6.20.14.63: "Bit 0 corresponds to Position 6 of the LSFR, Bit 1
    /// to Position 5". The first bits out are positions 6, 5 and 4, before the
    /// feedback has come there.
    #[test]
    fn whitening_starts_with_the_initial_value() {
        let format = format(|registers| registers.datawhiteiv = 0x40 | 0b110).unwrap();
        let mut coder = format.coder(Address { bits: 0, count: 0 });
        assert_eq!([(); 3].map(|()| coder.whiten(false)), [false, true, true]);
    }

    /// Section 6.20.2 and table 35.
    #[test]
    fn a_logical_address_is_a_base_and_a_prefix() {
        let of = |logical, bytes: u32| {
            let format = format(|registers| {
                registers.pcnf1 = bytes << BALEN;
            });
            format.unwrap().address(logical)
        };
        // The advertising address of Bluetooth Low Energy, 0x8E89BED6.
        assert_eq!(of(0, 3), Address { bits: 0x8E89_BED6, count: 32 });
        assert_eq!(of(3, 4), Address { bits: 0x03_1234_5678, count: 40 });
        assert_eq!(of(7, 2), Address { bits: 0x07_1234, count: 24 });
    }

    /// Section 6.20.1: the first bit of the address decides, so that the bits
    /// alternate up to it.
    #[test]
    fn the_preamble_follows_from_the_first_bit_of_the_address() {
        let one = format(|_| ()).unwrap();
        let two = format(|registers| {
            registers.mode = 4;
            registers.pcnf0 |= 1 << PLEN;
        });
        let two = two.unwrap();
        let [zero, set] = [0, 1].map(|bits| Address { bits, count: 32 });
        assert_eq!(
            (one.preamble, one.preamble_bits(zero), one.preamble_bits(set)),
            (8, 0xAA, 0x55)
        );
        assert_eq!(
            (two.preamble, two.preamble_bits(zero), two.preamble_bits(set)),
            (16, 0xAAAA, 0x5555)
        );
    }

    /// Sections 6.20.14.49 and 6.20.14.50.
    #[test]
    fn the_payload_has_the_static_length_too_and_ends_at_maxlen() {
        let of = |pcnf0, pcnf1: u32, length| {
            let format = format(|registers| {
                registers.pcnf0 |= pcnf0;
                registers.pcnf1 = pcnf1 | 4 << BALEN;
            });
            format.unwrap().payload(length)
        };
        assert_eq!(of(0, 10, 10), (10, false));
        assert_eq!(of(0, 10, 11), (10, true));
        assert_eq!(of(0, 10 | 4 << STATLEN, 6), (10, false));
        assert_eq!(of(0, 10 | 4 << STATLEN, 7), (10, true));
        // LENGTH with the three bytes of the CRC in it.
        assert_eq!(of(1 << CRCINC, 10, 13), (10, false));
    }

    /// Section 6.20.1: "the least significant bits of the fields are used", in
    /// the order of ENDIAN.
    #[test]
    fn a_field_is_sent_from_either_end() {
        let little = format(|_| ()).unwrap();
        let big = format(|registers| registers.pcnf1 |= 1 << ENDIAN).unwrap();
        assert_eq!((little.ordered(0xF1, 6), big.ordered(0xF1, 6)), (0b11_0001, 0b10_0011));
        assert_eq!((little.ordered(0xFF, 0), big.ordered(0xFF, 0)), (0, 0));
        assert_eq!(big.ordered(big.ordered(0x2D, 6), 6), 0x2D);
    }

    #[test]
    fn what_the_document_does_not_define_is_refused() {
        let refused: [fn(&mut Registers); 8] = [
            |registers| registers.pcnf0 |= 9,
            |registers| registers.pcnf0 |= 9 << S1LEN,
            |registers| registers.pcnf0 |= 1 << PLEN,
            |registers| registers.pcnf1 = 1 << BALEN,
            |registers| registers.pcnf1 = 5 << BALEN,
            |registers| registers.crccnf = 2 << SKIPADDR,
            |registers| registers.crccnf = 3 << SKIPADDR,
            // Ble_2Mbit with a preamble of 8 bits.
            |registers| registers.mode = 4,
        ];
        for (n, change) in refused.into_iter().enumerate() {
            assert!(format(change).is_err(), "{n}");
        }
    }
}
