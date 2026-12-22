//! RCC's peripheral reset registers, RCC_IOPRSTR, RCC_AHBRSTR, RCC_APBRSTR1 and
//! RCC_APBRSTR2: RM0490 rev 6 sections 6.4.8 to 6.4.11 and RM0444 rev 6
//! sections 5.4.9 to 5.4.12.
//!
//! A bit that is set holds a peripheral in reset: its registers at their reset
//! values, and its pins and requests released. The manuals do not say what an
//! access to one in reset does, so that is a fault. Each bit has the place of
//! the peripheral's bit in the clock enable registers. The WWDG and the RTC
//! have none, and FLASHRST "can only be set when the flash memory is in power
//! down mode", so it stays 0.
//!
//! Setting a reserved bit is a fault, but for a write that sets all 32, as the
//! `HAL_DeInit` of the vendors' HALs does to reset every peripheral.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;

use crate::Description;

pub const IOPRSTR: u32 = 0x24;
pub const AHBRSTR: u32 = 0x28;
pub const APBRSTR1: u32 = 0x2C;
pub const APBRSTR2: u32 = 0x30;

/// How far after a reset register its peripherals' enable register is.
const ENABLES: u32 = 0x10;

/// RCC_AHBRSTR's FLASHRST.
const FLASHRST: u32 = 1 << 8;

/// The registers, each with the bits that do not reset the peripheral which the
/// enable register clocks by them: FLASHRST, and in RCC_APBRSTR1 those of
/// RTCAPBEN and WWDGEN.
const REGISTERS: [(u32, u32); 4] =
    [(IOPRSTR, 0), (AHBRSTR, FLASHRST), (APBRSTR1, 0b11 << 10), (APBRSTR2, 0)];

/// The peripheral reset registers of a chip.
pub struct PeripheralResets([Register; 4]);

/// One register, with the base address of the peripheral behind each bit.
struct Register {
    offset: u32,
    value: u32,
    peripherals: Vec<(u32, u32)>,
    /// Bits that can be written and stay 0.
    ignored: u32,
}

impl PeripheralResets {
    /// The registers of `chip`, as after reset.
    pub fn new(chip: &Description) -> PeripheralResets {
        PeripheralResets(REGISTERS.map(|(offset, without)| {
            let gates = chip.gates.iter().filter(|gate| gate.register == offset + ENABLES);
            let gates: Vec<_> = gates.map(|gate| (1 << gate.bit, &gate.peripheral)).collect();
            let has = |bit: u32| gates.iter().any(|&(gate, _)| gate == bit);
            let ignored = if offset == AHBRSTR && has(FLASHRST) { FLASHRST } else { 0 };
            let peripherals = gates.into_iter().filter(|&(bit, _)| without & bit == 0);
            let peripherals = peripherals.map(|(bit, name)| {
                let peripheral = chip.peripheral(name).expect("a gate's peripheral is described");
                (bit, peripheral.base)
            });
            Register { offset, value: 0, peripherals: peripherals.collect(), ignored }
        }))
    }

    /// The value of the register at `offset` in RCC, if it is one of them.
    pub fn read(&self, offset: u32) -> Option<u32> {
        self.0.iter().find(|register| register.offset == offset).map(|register| register.value)
    }

    /// Take a new value of the register at `offset`, one of them: put
    /// peripherals in reset, and let others out.
    pub fn write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let register = self.0.iter_mut().find(|register| register.offset == offset);
        let register = register.expect("the caller knows the register");
        let mask = register.peripherals.iter().fold(0, |mask, (bit, _)| mask | bit);
        if value & !(mask | register.ignored) != 0 && value != u32::MAX {
            return Err(PeripheralFault::Unmodelled {
                what: "setting a reserved bit in a peripheral reset register of RCC",
            });
        }
        for &(bit, peripheral) in &register.peripherals {
            if (register.value ^ value) & bit != 0 {
                cx.reset_peripheral(peripheral, value & bit != 0);
            }
        }
        register.value = value & mask;
        Ok(())
    }

    /// The base addresses of the peripherals behind `bits` of the register at
    /// `offset`, one of them.
    pub fn behind(&self, offset: u32, bits: u32) -> impl Iterator<Item = u32> {
        let registers = self.0.iter().filter(move |register| register.offset == offset);
        let peripherals = registers.flat_map(|register| &register.peripherals);
        peripherals.filter(move |(bit, _)| bits & bit != 0).map(|&(_, base)| base)
    }

    /// The registers after a reset of the chip, which lets go of the
    /// peripherals itself.
    pub fn reset(&mut self) {
        self.0.iter_mut().for_each(|register| register.value = 0);
    }
}

#[cfg(test)]
mod tests;
