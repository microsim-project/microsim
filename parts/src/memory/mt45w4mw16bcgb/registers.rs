//! The chip's registers.

use std::ops::Range;

use microsim_core::sim::Time;

use super::{Requirements, WORDS};

/// The DIDR, table 9: rows of 128 words, the first version, 64 Mbit,
/// CellularRAM 1.5, Micron.
pub const IDENTIFICATION: u16 = 0b010 << 8 | 0b010 << 5 | 0b00011;

/// A register, by A\[19:18\] with CRE high (page 18).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Register {
    Bus,
    Refresh,
    Identification,
}

impl Register {
    /// The register that A\[19:18\] select.
    pub fn of(select: u32) -> Option<Register> {
        match select {
            0b10 => Some(Register::Bus),
            0b00 => Some(Register::Refresh),
            0b01 => Some(Register::Identification),
            _ => None,
        }
    }

    /// The register that the third access of the software sequence names (page
    /// 23).
    pub fn named(data: u16) -> Option<Register> {
        match data {
            0 => Some(Register::Refresh),
            1 => Some(Register::Bus),
            2 => Some(Register::Identification),
            _ => None,
        }
    }
}

/// The BCR, figure 18.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bus(pub u16);

impl Bus {
    /// As at power-up: asynchronous, a variable latency of 3, WAIT active high
    /// and one clock early, and continuous bursts.
    pub const RESET: Bus = Bus(0x9D1F);

    /// The register with `value`, unless that is reserved.
    pub fn new(value: u32) -> Option<Bus> {
        // Bits 17, 16, 9 and 7 "must be set to 0". Bits 19 and 18 are the
        // register's.
        if value & 0x33_0280 != 0 || value >> 4 & 0b11 == 0b11 {
            return None;
        }
        let bus = Bus((value & 0xFFFF) as u16);
        let has_latency = match bus.code() {
            2..=4 => true,
            0 | 5 | 6 => bus.is_fixed(),
            _ => false,
        };
        (has_latency && matches!(value & 0b111, 1..=4 | 7)).then_some(bus)
    }

    fn code(self) -> u16 {
        self.0 >> 11 & 0b111
    }

    pub fn is_burst(self) -> bool {
        self.0 & 1 << 15 == 0
    }

    pub fn is_fixed(self) -> bool {
        self.0 & 1 << 14 != 0
    }

    /// The latency in clocks: tables 6 and 7.
    pub fn latency(self) -> u32 {
        match self.code() {
            0 => 8,
            code => u32::from(code),
        }
    }

    /// Whether the latency is the longest, at which the fastest grade has its
    /// shortest tACLK.
    pub fn is_longest(self) -> bool {
        self.latency() == if self.is_fixed() { 8 } else { 4 }
    }

    /// The level of WAIT while it is asserted.
    pub fn wait_level(self) -> bool {
        self.0 & 1 << 10 != 0
    }

    /// How many clocks WAIT comes before the data that it speaks of.
    pub fn wait_lead(self) -> u32 {
        u32::from(self.0 >> 8 & 1)
    }

    /// The words that a burst wraps in, if it does.
    pub fn group(self) -> Option<usize> {
        let length = match self.0 & 0b111 {
            7 => return None,
            code => 2 << code,
        };
        (self.0 & 1 << 3 == 0).then_some(length)
    }

    /// The least period of CLK at the latency: tables 6 and 7.
    pub fn period(self, required: &Requirements) -> Time {
        let least = match (self.is_fixed(), self.latency()) {
            (false, 2) => required.clock_period_variable_2,
            (true, 2) => Time::from_ns(30),
            (true, 3) => Time::from_ps(19_200),
            (true, 4) => Time::from_ns(15),
            (true, 5) => Time::from_ps(13_300),
            (false, 3) | (true, 6) => Time::from_ps(9_620),
            _ => Time::ZERO,
        };
        least.max(required.clock_period)
    }
}

/// The RCR, figure 24.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Refreshing(pub u16);

impl Refreshing {
    /// As at power-up: the full array, without page mode or deep power-down.
    pub const RESET: Refreshing = Refreshing(0x0010);
    const AWAKE: u16 = 1 << 4;

    /// The register with `value`, unless that is reserved: bits 17 to 8 and bit
    /// 3 "must be set to 0".
    pub fn new(value: u32) -> Option<Refreshing> {
        (value & 0x33_FF08 == 0).then_some(Refreshing((value & 0xFFFF) as u16))
    }

    pub fn has_pages(self) -> bool {
        self.0 & 1 << 7 != 0
    }

    /// Whether the chip goes into deep power-down as CE# rises.
    pub fn is_sleepy(self) -> bool {
        self.0 & Refreshing::AWAKE == 0
    }

    pub fn awake(self) -> Refreshing {
        Refreshing(self.0 | Refreshing::AWAKE)
    }

    /// The words that are refreshed: table 8.
    pub fn section(self) -> Range<usize> {
        match self.0 & 0b111 {
            0b000 => 0..WORDS,
            0b100 => 0..0,
            code => {
                let size = WORDS >> (code & 0b11);
                if code & 0b100 == 0 { 0..size } else { WORDS - size..WORDS }
            }
        }
    }
}
