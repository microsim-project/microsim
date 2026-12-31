//! RCC's peripheral reset registers, which hold peripherals in reset.
//!
//! They are RCC_IOPRSTR, RCC_AHBRSTR, RCC_APBRSTR1 and RCC_APBRSTR2 on the C0
//! and the G0 (RM0490 rev 6 sections 6.4.8 to 6.4.11, RM0444 rev 6 sections
//! 5.4.9 to 5.4.12), and RCC_APB2RSTR, RCC_APB1RSTR and RCC_AHBRSTR on the F3
//! (RM0316 rev 10 sections 9.4.4, 9.4.5 and 9.4.11). The F4 has
//! RCC_AHB1RSTR, RCC_AHB2RSTR, RCC_APB1RSTR and RCC_APB2RSTR (RM0383 rev 4
//! sections 6.3.5 to 6.3.8), and the U5 the eight of [`U5`].
//!
//! A bit that is set holds a peripheral in reset: its registers at their reset
//! values, and its pins and requests released. The manuals do not say what an
//! access to one in reset does, so that is a fault. Each bit has the place of
//! the peripheral's bit in a clock enable register, which [`ResetRegister`]
//! names. On the C0 and the G0, the WWDG and the RTC have none, and FLASHRST
//! "can only be set when the flash memory is in power down mode", so it stays
//! 0. On the F3, the DMAs and CRC have none.
//!
//! Setting a reserved bit is a fault, but for what the `HAL_DeInit` of the
//! vendors' HALs writes to reset every peripheral: all 32 bits, or on the U5
//! the bits of every chip of the series.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::BusCx;

use crate::Description;

pub const IOPRSTR: u32 = 0x24;
pub const AHBRSTR: u32 = 0x28;
pub const APBRSTR1: u32 = 0x2C;
pub const APBRSTR2: u32 = 0x30;

/// RCC_AHBRSTR's FLASHRST on the C0 and the G0.
const FLASHRST: u32 = 1 << 8;

/// A peripheral reset register, as a family has it.
#[derive(Clone, Copy, Debug)]
pub struct ResetRegister {
    /// Its offset in RCC.
    pub offset: u32,
    /// The offset of the enable register whose bits are in the same places.
    pub enables: u32,
    /// The bits of the enable register that reset nothing.
    pub without: u32,
    /// Of those, the bits that can be written, and stay 0, if they clock a
    /// peripheral.
    pub ignored: u32,
    /// What the `HAL_DeInit` of the vendor's HAL writes to reset every
    /// peripheral, with reserved bits set, which stay 0.
    pub all: u32,
}

/// The C0's and the G0's: each 0x10 before its enable register. RCC_AHBRSTR
/// has no FLASHRST to speak of, and RCC_APBRSTR1 nothing for RTCAPBEN and
/// WWDGEN.
pub const C0: [ResetRegister; 4] = [
    ResetRegister {
        offset: IOPRSTR,
        enables: IOPRSTR + 0x10,
        without: 0,
        ignored: 0,
        all: u32::MAX,
    },
    ResetRegister {
        offset: AHBRSTR,
        enables: AHBRSTR + 0x10,
        without: FLASHRST,
        ignored: FLASHRST,
        all: u32::MAX,
    },
    ResetRegister {
        offset: APBRSTR1,
        enables: APBRSTR1 + 0x10,
        without: 0b11 << 10,
        ignored: 0,
        all: u32::MAX,
    },
    ResetRegister {
        offset: APBRSTR2,
        enables: APBRSTR2 + 0x10,
        without: 0,
        ignored: 0,
        all: u32::MAX,
    },
];

/// The F3's, RM0316 rev 10 sections 9.4.4 to 9.4.8 and 9.4.11. RCC_AHBRSTR has
/// nothing for DMA1EN, DMA2EN and CRCEN of RCC_AHBENR, and is reserved there.
pub const F3: [ResetRegister; 3] = [
    ResetRegister { offset: 0x0C, enables: 0x18, without: 0, ignored: 0, all: u32::MAX },
    ResetRegister { offset: 0x10, enables: 0x1C, without: 0, ignored: 0, all: u32::MAX },
    ResetRegister { offset: 0x28, enables: 0x14, without: 0b100_0011, ignored: 0, all: u32::MAX },
];

/// The F4's, RM0383 rev 4 sections 6.3.5 to 6.3.12: each 0x20 before its enable
/// register.
pub const F4: [ResetRegister; 4] = [
    ResetRegister { offset: 0x10, enables: 0x30, without: 0, ignored: 0, all: u32::MAX },
    ResetRegister { offset: 0x14, enables: 0x34, without: 0, ignored: 0, all: u32::MAX },
    ResetRegister { offset: 0x20, enables: 0x40, without: 0, ignored: 0, all: u32::MAX },
    ResetRegister { offset: 0x24, enables: 0x44, without: 0, ignored: 0, all: u32::MAX },
];

/// The U5's, RM0456 rev 7 sections 11.8.21 to 11.8.36: each 0x28 before its
/// enable register. FLASH, GTZC1 and DCACHE1 have no reset, nor do PWR, GTZC2,
/// the WWDG and the RTC.
pub const U5: [ResetRegister; 8] = [
    ResetRegister {
        offset: 0x60,
        enables: 0x88,
        without: 1 << 8 | 1 << 24 | 1 << 30,
        ignored: 0,
        all: 0x0007_100F,
    },
    ResetRegister { offset: 0x64, enables: 0x8C, without: 0, ignored: 0, all: 0x19BF_55FF },
    ResetRegister { offset: 0x68, enables: 0x90, without: 0, ignored: 0, all: 0x0000_0111 },
    ResetRegister {
        offset: 0x6C,
        enables: 0x94,
        without: 1 << 2 | 1 << 12,
        ignored: 0,
        all: 0x0000_0661,
    },
    ResetRegister { offset: 0x74, enables: 0x9C, without: 1 << 11, ignored: 0, all: 0x027E_403F },
    ResetRegister { offset: 0x78, enables: 0xA0, without: 0, ignored: 0, all: 0x0080_0222 },
    ResetRegister { offset: 0x7C, enables: 0xA4, without: 0, ignored: 0, all: 0x0067_7800 },
    ResetRegister { offset: 0x80, enables: 0xA8, without: 1 << 21, ignored: 0, all: 0x0010_F8E2 },
];

/// The peripheral reset registers of a chip.
pub struct PeripheralResets(Vec<Register>);

/// One register, with the base address of the peripheral behind each bit.
struct Register {
    offset: u32,
    value: u32,
    peripherals: Vec<(u32, u32)>,
    /// Bits that can be written and stay 0.
    ignored: u32,
    /// See [`ResetRegister::all`].
    all: u32,
}

impl Register {
    /// The register `register` of `chip`, as after reset.
    fn of(chip: &Description, register: &ResetRegister) -> Register {
        let gates = chip.gates.iter().filter(|gate| gate.register == register.enables);
        let gates: Vec<_> = gates.map(|gate| (1 << gate.bit, &gate.peripheral)).collect();
        let gated = gates.iter().fold(0, |bits, &(bit, _)| bits | bit);
        let peripherals = gates.into_iter().filter(|&(bit, _)| register.without & bit == 0);
        let peripherals = peripherals.map(|(bit, name)| {
            let peripheral = chip.peripheral(name).expect("a gate's peripheral is described");
            (bit, peripheral.base)
        });
        let (offset, peripherals) = (register.offset, peripherals.collect());
        Register {
            offset,
            value: 0,
            peripherals,
            ignored: register.ignored & gated,
            all: register.all,
        }
    }
}

impl PeripheralResets {
    /// The registers of `chip`, a C0 or a G0, as after reset.
    pub fn new(chip: &Description) -> PeripheralResets {
        PeripheralResets::with(chip, &C0)
    }

    /// The registers `registers` of `chip`, as after reset.
    pub fn with(chip: &Description, registers: &[ResetRegister]) -> PeripheralResets {
        PeripheralResets(registers.iter().map(|register| Register::of(chip, register)).collect())
    }

    /// Add the reset of the peripheral at `base`, which has no enable bit that
    /// is a gate: `bits` of the register at `offset`, one of them.
    pub fn add(&mut self, offset: u32, bits: u32, base: u32) {
        let register = self.0.iter_mut().find(|register| register.offset == offset);
        register.expect("one of the registers").peripherals.push((bits, base));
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
        if value & !(mask | register.ignored) != 0 && value != register.all {
            return Err(PeripheralFault::Unmodelled {
                what: "setting a reserved bit in a peripheral reset register of RCC",
            });
        }
        for &(bit, peripheral) in &register.peripherals {
            if (register.value ^ value) & bit != 0 {
                cx.peripheral_reset(peripheral, value & bit != 0);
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

#[cfg(all(test, feature = "stm32c0", feature = "stm32g0"))]
mod tests;
