//! Bits of registers, each of which may not be known.

use microsim_core::sim::net::Drive;

/// How an output that shows `bit` is driven: to a level nobody knows if
/// nobody knows the bit.
pub fn drive(bit: Option<bool>) -> Drive {
    match bit {
        None => Drive::Unknown,
        Some(false) => Drive::Low,
        Some(true) => Drive::High,
    }
}

/// Eight bits of a register, each of which may not be known. Bit 0 is
/// stage A.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bits {
    value: u8,
    known: u8,
}

impl Bits {
    /// Bits nobody knows, as after power-up.
    pub const UNKNOWN: Bits = Bits { value: 0, known: 0 };
    /// Bits known to be 0, as after a clear.
    pub const CLEAR: Bits = Bits { value: 0, known: 0xff };

    /// The bits of stages A to H.
    pub fn new(stages: [Option<bool>; 8]) -> Bits {
        stages.iter().rev().fold(Bits::UNKNOWN, |bits, &bit| bits.shift(bit))
    }

    /// Shift towards stage H, with `bit` into stage A, if anyone knows it.
    pub fn shift(self, bit: Option<bool>) -> Bits {
        Bits {
            value: self.value << 1 | u8::from(bit == Some(true)),
            known: self.known << 1 | u8::from(bit.is_some()),
        }
    }

    /// The bit of a stage, if anyone knows it.
    pub fn bit(self, stage: usize) -> Option<bool> {
        (self.known >> stage & 1 != 0).then_some(self.value >> stage & 1 != 0)
    }

    /// How an output that shows a stage is driven.
    pub fn drive(self, stage: usize) -> Drive {
        drive(self.bit(stage))
    }
}
