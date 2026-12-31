//! The temporary register through which the CPU accesses a 16-bit register of a
//! peripheral a byte at a time. DS40002204A section 8.5.6.

/// TEMP of a peripheral.
#[derive(Clone, Copy, Debug, Default)]
pub struct Temp(pub u8);

impl Temp {
    /// What a read of a register that holds `value` gives: its low byte, which
    /// keeps the high one in TEMP, or that, if `high`.
    pub fn read(&mut self, value: u16, high: bool) -> u8 {
        let [low, top] = value.to_le_bytes();
        if high {
            return self.0;
        }
        self.0 = top;
        low
    }

    /// What a write of `byte` puts into a register, if it is to the high byte:
    /// the low one waits in TEMP until then.
    pub fn write(&mut self, byte: u8, high: bool) -> Option<u16> {
        if high {
            return Some(u16::from_le_bytes([self.0, byte]));
        }
        self.0 = byte;
        None
    }
}
